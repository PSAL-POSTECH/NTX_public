/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright 2014-2020 Mellanox Technologies, Ltd
 */

#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <stdint.h>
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
#if defined(RTE_ARCH_X86)
#include "macswap_sse.h"
#elif defined(__ARM_NEON)
#include "macswap_neon.h"
#else
#include "macswap.h"
#endif

#include <arm_sve.h>

#define TOUCH_ENSO 1 // If 0, use original touch code, if 1, use Enso_eval/dpdk_echo/src/dpdk_echo.cpp's touch code

#define LOOP_UNROLL 1 // If 0, use original touch code, if 1, use Enso_eval/dpdk_echo/src/dpdk_echo.cpp like touch code

#define DO_COMPARE 1 // If 1, compare the touched data with the original data

volatile char flag_touch;
volatile uint64_t matched_count = 0;
/*
 * MAC swap forwarding mode: Swap the source and the destination Ethernet
 * addresses of packets before forwarding them.
 */
static void
pkt_burst_touch(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
	struct rte_mbuf  *mb;
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	#if LOOP_UNROLL == 0
	for (int i = 0; i < nb_rx; i++) {
		if (likely(i < nb_rx - 1)) 
			rte_prefetch0(rte_pktmbuf_mtod(pkts_burst[i + 1], void *));

		#if TOUCH_ENSO == 0
		char *pkt_data;

		mb = pkts_burst[i];
		pkt_data = rte_pktmbuf_mtod(mb, char *);
		
		for (uint j = 0; j < mb->pkt_len; j++)
		{
			// Do something with data here
			if (pkt_data[j] == 255)
				flag_touch = pkt_data[j];
		}
		#elif TOUCH_ENSO == 1
		uint8_t * buf = rte_pktmbuf_mtod_offset(pkts_burst[i], uint8_t *, 60);
		++(*buf);
		#endif
	}
	#elif LOOP_UNROLL == 1

	#if DO_COMPARE == 1
	const uint64_t target_value = 0x12345678; // Example target value for comparison
	svuint64_t target_sv = svdup_u64(target_value);
	svbool_t pg = svptrue_b64();
	#endif
	int idx = 0;
	
	while (nb_rx - idx >= 4) {
		if (likely(nb_rx - idx >= 8)) {
			rte_prefetch0(rte_pktmbuf_mtod(pkts_burst[idx + 4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkts_burst[idx + 5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkts_burst[idx + 6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkts_burst[idx + 7], void *));
		}

		struct rte_mbuf *mb0 = pkts_burst[idx];
		struct rte_mbuf *mb1 = pkts_burst[idx + 1];
		struct rte_mbuf *mb2 = pkts_burst[idx + 2];
		struct rte_mbuf *mb3 = pkts_burst[idx + 3];

		uint8_t * pkt_data0 = rte_pktmbuf_mtod(mb0, uint8_t *);
		uint8_t * pkt_data1 = rte_pktmbuf_mtod(mb1, uint8_t *);
		uint8_t * pkt_data2 = rte_pktmbuf_mtod(mb2, uint8_t *);
		uint8_t * pkt_data3 = rte_pktmbuf_mtod(mb3, uint8_t *);

		uint32_t pkt_len0 = mb0->pkt_len;
		uint32_t pkt_len1 = mb1->pkt_len;
		uint32_t pkt_len2 = mb2->pkt_len;
		uint32_t pkt_len3 = mb3->pkt_len;

		#if DO_COMPARE == 0
		// Touch data
		for (uint32_t l = 0; l < ((pkt_len0 + 63) / 64); l++) {
			volatile uint32_t d = *(uint32_t *)(pkt_data0 + l * 64);
			(void)d; // Prevent unused variable warning
		}
		for (uint32_t l = 0; l < ((pkt_len1 + 63) / 64); l++) {
			volatile uint32_t d = *(uint32_t *)(pkt_data1 + l * 64);
			(void)d; // Prevent unused variable warning
		}
		for (uint32_t l = 0; l < ((pkt_len2 + 63) / 64); l++) {
			volatile uint32_t d = *(uint32_t *)(pkt_data2 + l * 64);
			(void)d; // Prevent unused variable warning
		}
		for (uint32_t l = 0; l < ((pkt_len3 + 63) / 64); l++) {
			volatile uint32_t d = *(uint32_t *)(pkt_data3 + l * 64);
			(void)d; // Prevent unused variable warning
		}
		#elif DO_COMPARE == 1
		uint64_t matched_count_0 = 0;
		uint64_t matched_count_1 = 0;
		uint64_t matched_count_2 = 0;
		uint64_t matched_count_3 = 0;
		// Touch & compare data
		for (uint32_t l = 0; l < ((pkt_len0 + 63) / 64); l++) {
			svuint64_t data_sv = svld1(pg, (const uint64_t *)(pkt_data0 + l * 64));
			svbool_t match_pg = svcmpeq_u64(pg, data_sv, target_sv);
			matched_count_0 += svcntp_b64(pg, match_pg);
		}
		for (uint32_t l = 0; l < ((pkt_len1 + 63) / 64); l++) {
			svuint64_t data_sv = svld1(pg, (const uint64_t *)(pkt_data1 + l * 64));
			svbool_t match_pg = svcmpeq_u64(pg, data_sv, target_sv);
			matched_count_1 += svcntp_b64(pg, match_pg);
		}
		for (uint32_t l = 0; l < ((pkt_len2 + 63) / 64); l++) {
			svuint64_t data_sv = svld1(pg, (const uint64_t *)(pkt_data2 + l * 64));
			svbool_t match_pg = svcmpeq_u64(pg, data_sv, target_sv);
			matched_count_2 += svcntp_b64(pg, match_pg);
		}
		for (uint32_t l = 0; l < ((pkt_len3 + 63) / 64); l++) {
			svuint64_t data_sv = svld1(pg, (const uint64_t *)(pkt_data3 + l * 64));
			svbool_t match_pg = svcmpeq_u64(pg, data_sv, target_sv);
			matched_count_3 += svcntp_b64(pg, match_pg);
		}
		matched_count += matched_count_0 + matched_count_1 + matched_count_2 + matched_count_3;
		#endif

		idx += 4;
	}

	// Do the remaining packets
	for ( ; idx < nb_rx; idx++) {
		if (idx < nb_rx - 1)
			rte_prefetch0(rte_pktmbuf_mtod(pkts_burst[idx + 1], void *));
		struct rte_mbuf *mb = pkts_burst[idx];
		uint8_t * pkt_data = rte_pktmbuf_mtod(mb, uint8_t *);
		uint32_t pkt_len = mb->pkt_len;
		#if DO_COMPARE == 0
		for (uint32_t l = 0; l < ((pkt_len + 63) / 64); l++) {
			volatile uint32_t d = *(uint32_t *)(pkt_data + l * 64);
			(void)d; // Prevent unused variable warning
		}
		#endif
		#if DO_COMPARE == 1
		uint64_t matched_count_local = 0;
		for (uint32_t l = 0; l < ((pkt_len + 63) / 64); l++) {
			svuint64_t data_sv = svld1(pg, (const uint64_t *)(pkt_data + l * 64));
			svbool_t match_pg = svcmpeq_u64(pg, data_sv, target_sv);
			matched_count_local += svcntp_b64(pg, match_pg);
		}
		matched_count += matched_count_local;
		#endif
		
	}
	#endif

	fs->rx_packets += nb_rx;
	txp = &ports[fs->tx_port];

	do_macswap(pkts_burst, nb_rx, txp);

	nb_tx = rte_eth_tx_burst(fs->tx_port, fs->tx_queue, pkts_burst, nb_rx);
	/*
	 * Retry if necessary
	 */
	/*
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
	*/
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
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

static void
pkt_burst_touch_m2func(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
	struct rte_mbuf  *mb;
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	fs->rx_packets += nb_rx;
	// This don't need to call do_macswap. rte_eth_tx_burst will do it & send it using m2func

	nb_tx = rte_eth_tx_burst(fs->tx_port, fs->tx_queue, pkts_burst, nb_rx);
	/*
	 * Retry if necessary
	 */
	/*
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
	*/
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		printf("========pkt_burst_touchfwd_m2func[%u]: dropping %d packets========\n", fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_touch_ring_fuse(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
	struct rte_mbuf  *mb;
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	fs->rx_packets += nb_rx;
	// This don't need to call do_macswap. rte_eth_tx_burst will do it & send it using m2func

	nb_tx = rte_eth_tx_burst(fs->tx_port, fs->tx_queue, pkts_burst, nb_rx);
	/*
	 * Retry if necessary
	 */
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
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

struct fwd_engine touch_fwd_engine = {
	.fwd_mode_name  = "touchfwd",
	.port_fwd_begin = NULL,
	.port_fwd_end   = NULL,
	.packet_fwd     = pkt_burst_touch,
};

// struct fwd_engine touch_fwd_engine = {
// 	.fwd_mode_name  = "touchfwd",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_touch_m2func, // This will use m2func to store macswapped results
// };

// struct fwd_engine touch_fwd_engine = {
// 	.fwd_mode_name  = "touchfwd",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_touch_ring_fuse, // ring buffer, but fuse macswap & write descriptor
// };
