/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * NitroSketch forwarding mode for DPDK testpmd.
 *
 * Performs NitroSketch Count-Min Sketch (CMS) telemetry on forwarded packets.
 * Per-packet: increment pkt_count, probabilistically update CMS (~1% of pkts),
 * then macswap and forward.
 *
 * Two modes, selected at compile-time via USE_M2FUNC (match E1000_DPDK_MODE):
 *   0 = Ring Buffer (E1000_DPDK_MODE 13):
 *     CMS + macswap fused inside driver via rte_eth_tx_burst_with_cms().
 *   3 = NTX (E1000_DPDK_MODE == 10):
 *     rte_eth_tx_burst_with_cms() passes CMS state to driver.
 *     All processing (CMS + macswap + MMIO) fused in em_rxtx.c.
 */

#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <stdint.h>
#include <stdbool.h>
#include <unistd.h>
#include <inttypes.h>

#include <sys/queue.h>
#include <sys/stat.h>

#include <rte_common.h>
#include <rte_byteorder.h>
#include <rte_log.h>
#include <rte_debug.h>
#include <rte_cycles.h>
#include <rte_memory.h>
#include <rte_memcpy.h>
#include <rte_launch.h>
#include <rte_eal.h>
#include <rte_per_lcore.h>
#include <rte_lcore.h>
#include <rte_atomic.h>
#include <rte_branch_prediction.h>
#include <rte_mempool.h>
#include <rte_mbuf.h>
#include <rte_interrupts.h>
#include <rte_pci.h>
#include <rte_ether.h>
#include <rte_ethdev.h>
#include <rte_ip.h>
#include <rte_string_fns.h>
#include <rte_flow.h>

#include "testpmd.h"
#include <rte_nitrosketch_cms.h>

/*
 * TX path selection. Match E1000_DPDK_MODE in e1000_ethdev.h.
 *   0 = Ring Buffer          (E1000_DPDK_MODE 13): CMS + macswap fused inside driver via tx_burst_with_cms
 *   3 = NTX                  (E1000_DPDK_MODE 10): rte_eth_tx_burst_with_cms()
 */
#define USE_M2FUNC 0
// #define USE_M2FUNC 3

#if !defined(__ARM_NEON)
#error "NitroSketch currently only supports ARM NEON"
#endif

/*
 * if RETRY_UNLIMIT is 1, retry tx unlimited times until all packets are sent. If 0, retry up to burst_tx_retry_num times.
 */
#define RETRY_UNLIMIT 0
// #define RETRY_UNLIMIT 1

/* ============================================================
 * Per-Core CMS State (indexed by queue_id, pre-allocated,
 * cache-line aligned — same pattern as reduce_scatter.c)
 * ============================================================ */

#define NS_MAX_QUEUES 4

static cms_state_t ns_cms[NS_MAX_QUEUES] __rte_cache_aligned;

/* ============================================================
 * Initialization (port_fwd_begin callback)
 * ============================================================ */

static void
nitrosketch_fwd_begin(portid_t pi)
{
	static int global_init_done = 0;

	(void)pi;

	if (global_init_done)
		return;
	global_init_done = 1;

	printf("[nitrosketch] USE_M2FUNC=%d  Initializing CMS (indexed by queue_id)...\n",
	       USE_M2FUNC);
	for (uint32_t qid = 0; qid < NS_MAX_QUEUES; qid++)
		cms_init(&ns_cms[qid]);
	printf("[nitrosketch] Initialization complete.\n");
	fflush(stdout);
}

/* ============================================================
 * Ring Buffer + CMS Fused Forwarding (USE_M2FUNC == 0)
 * CMS + macswap done inside driver via rte_eth_tx_burst_with_cms().
 * Matches E1000_DPDK_MODE == 13.
 * ============================================================ */

#if USE_M2FUNC == 0

static void
pkt_burst_nitrosketch_rb_fuse(struct fwd_stream *fs)
{
	struct rte_mbuf *pkts_burst[MAX_PKT_BURST];
	uint16_t nb_rx, nb_tx;
	uint64_t start_tsc = 0;
	uint32_t retry;
	cms_state_t *cms = &ns_cms[fs->rx_queue];

	get_start_cycles(&start_tsc);

	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue,
				 pkts_burst, nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	fs->rx_packets += nb_rx;

	/* CMS + macswap fused inside driver */
	nb_tx = rte_eth_tx_burst_with_cms(fs->tx_port, fs->tx_queue,
					  pkts_burst, nb_rx,
					  (void *)cms);

	#if RETRY_UNLIMIT == 0
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			nb_tx += rte_eth_tx_burst_with_cms(fs->tx_port,
					fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx,
					(void *)cms);
		}
	}
	#elif RETRY_UNLIMIT == 1
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst_with_cms(fs->tx_port,
					fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx,
					(void *)cms);
		}
	}
	#endif

	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

#endif /* USE_M2FUNC == 0 */

/* ============================================================
 * NTX (M2FUNC) Forwarding Function (USE_M2FUNC == 3)
 * ============================================================ */

#if USE_M2FUNC == 3

static void
pkt_burst_nitrosketch_m2func(struct fwd_stream *fs)
{
	struct rte_mbuf *pkts_burst[MAX_PKT_BURST];
	uint16_t nb_rx, nb_tx;
	uint64_t start_tsc = 0;
	uint32_t retry;
	cms_state_t *cms = &ns_cms[fs->rx_queue];

	get_start_cycles(&start_tsc);

	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue,
				 pkts_burst, nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	fs->rx_packets += nb_rx;

	/* Pass CMS pointer to driver NTX function */
	nb_tx = rte_eth_tx_burst_with_cms(fs->tx_port, fs->tx_queue,
					  pkts_burst, nb_rx,
					  (void *)cms);
	
	/*
	 * Retry if necessary
	 */
	#if RETRY_UNLIMIT == 0
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			nb_tx += rte_eth_tx_burst_with_cms(fs->tx_port,
					fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx,
					(void *)cms);
		}
	}
	#elif RETRY_UNLIMIT == 1
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst_with_cms(fs->tx_port,
					fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx,
					(void *)cms);
		}
	}
	#endif
	
	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

#endif /* USE_M2FUNC == 3 */

/* ============================================================
 * Engine Registration
 * ============================================================ */

struct fwd_engine nitrosketch_engine = {
	.fwd_mode_name  = "nitrosketch",
	.port_fwd_begin = nitrosketch_fwd_begin,
	.port_fwd_end   = NULL,
#if USE_M2FUNC == 0
	.packet_fwd     = pkt_burst_nitrosketch_rb_fuse,
#elif USE_M2FUNC == 3
	.packet_fwd     = pkt_burst_nitrosketch_m2func,
#endif
};
