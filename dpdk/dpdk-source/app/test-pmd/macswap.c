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

#include <gem5/m5ops.h>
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

/*
 * MAC swap forwarding mode: Swap the source and the destination Ethernet
 * addresses of packets before forwarding them.
 */
static void
pkt_burst_mac_swap(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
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
	if (unlikely(nb_rx == 0)) {
		return;
	}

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
		printf("========pkt_burst_mac_swap_ring_buffer[%u]: dropping %d packets========\n", fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_mac_swap_offload(struct fwd_stream *fs)
{
	uint16_t nb_success;
	uint32_t retry;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	// printf("========pkt_burst_mac_swap_offload========\n");
	// fflush(stdout);
	nb_success = rte_eth_rx_tx_burst(fs->rx_port, fs->tx_port,
			fs->rx_queue, fs->tx_queue, nb_pkt_per_burst);
	
	if (unlikely(nb_success == 0)) {
		return;
	}
	inc_rx_burst_stats(fs, nb_success);
	fs->rx_packets += nb_success;
	fs->tx_packets += nb_success;
	inc_tx_burst_stats(fs, nb_success);
	
	get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_mac_swap_m2func(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint32_t tx_retry_num = 100;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0)) {
		return;
	}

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
	
	/*
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
	*/
	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		printf("========pkt_burst_mac_swap_m2func[%u]: dropping %d packets========\n", fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_mac_swap_m2func_contiguous(struct fwd_stream *fs)
{
	void *pkts_burst[MAX_PKT_BURST];
	struct rte_mbuf *metadata_ptr = NULL;
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint64_t start_tsc = 0;

	// get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	printf("========pkt_burst_mac_swap_m2func_contiguous========\n");
	nb_rx = rte_eth_rx_burst_contiguous(fs->rx_port, fs->rx_queue, pkts_burst, &metadata_ptr,
				 nb_pkt_per_burst);
	// inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0)) {
		printf("========pkt_burst_mac_swap_m2func_contiguous: no packets received========\n");
		return;
	}
	// if (metadata_ptr == NULL) {
	// 	printf("========pkt_burst_mac_swap_m2func_contiguous: metadata_ptr is NULL, this is not expected!========\n");
	// 	fflush(stdout);
	// 	return;
	// }
	printf("========pkt_burst_mac_swap_m2func_contiguous: received %d packets, metadata_ptr: %p, pkts_burst[0]: %p, pkts_burst[1]: %p, .., pkts_burst[%d]: %p========\n",
			nb_rx, metadata_ptr, pkts_burst[0], pkts_burst[1], nb_rx - 1, pkts_burst[nb_rx - 1]);
	fflush(stdout);

	fs->rx_packets += nb_rx;
	// This don't need to call do_macswap. rte_eth_tx_burst will do it & send it using m2func

	nb_tx = rte_eth_tx_burst_contiguous(fs->rx_port, fs->tx_port,
			fs->rx_queue, fs->tx_queue,
			pkts_burst, metadata_ptr, nb_rx);
	printf("========pkt_burst_mac_swap_m2func_contiguous: sent %d packets========\n", nb_tx);
	fflush(stdout);
	/*
	 * Retry if necessary
	 */
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			// printf("========pkt_burst_mac_swap_m2func_contiguous: retrying, nb_tx: %d, nb_rx: %d, retry: %d========\n", nb_tx, nb_rx, retry);
			// fflush(stdout);
			nb_tx += rte_eth_tx_burst_contiguous(fs->rx_port, fs->tx_port,
					fs->rx_queue, fs->tx_queue,
					&pkts_burst[nb_tx], &metadata_ptr[nb_tx], nb_rx - nb_tx);
		}
	}
	fs->tx_packets += nb_tx;
	// inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		fs->fwd_dropped += (nb_rx - nb_tx);
	}
	// get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_mac_swap_m2func_contiguous_no_meta(struct fwd_stream *fs)
{
	void *pkts_burst[MAX_PKT_BURST];
	uint64_t pkt_len = 0;
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint64_t start_tsc = 0;

	// get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	// printf("========pkt_burst_mac_swap_m2func_contiguous_no_meta========\n");
	nb_rx = rte_eth_rx_burst_contiguous_no_meta(fs->rx_port, fs->rx_queue, pkts_burst, &pkt_len,
				 nb_pkt_per_burst);

	// inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0)) {
		// printf("========pkt_burst_mac_swap_m2func_contiguous: no packets received========\n");
		return;
	}

	printf("========pkt_burst_mac_swap_m2func_contiguous: received %d packets, pkt_len :%lu, pkts_burst[0]: %p, pkts_burst[1]: %p, .., pkts_burst[%d]: %p========\n",
			nb_rx, pkt_len, pkts_burst[0], pkts_burst[1], nb_rx - 1, pkts_burst[nb_rx - 1]);
	fflush(stdout);

	fs->rx_packets += nb_rx;
	// This don't need to call do_macswap. rte_eth_tx_burst will do it & send it using m2func

	nb_tx = rte_eth_tx_burst_contiguous_no_meta(fs->rx_port, fs->tx_port,
			fs->rx_queue, fs->tx_queue,
			pkts_burst, pkt_len, nb_rx);
	// printf("========pkt_burst_mac_swap_m2func_contiguous: sent %d packets========\n", nb_tx);
	// fflush(stdout);
	/*
	 * Retry if necessary
	 */
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			// printf("========pkt_burst_mac_swap_m2func_contiguous: retrying, nb_tx: %d, nb_rx: %d, retry: %d========\n", nb_tx, nb_rx, retry);
			// fflush(stdout);
			nb_tx += rte_eth_tx_burst_contiguous_no_meta(fs->rx_port, fs->tx_port,
					fs->rx_queue, fs->tx_queue,
					&pkts_burst[nb_tx], pkt_len, nb_rx - nb_tx);
		}
	}
	fs->tx_packets += nb_tx;
	// inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		fs->fwd_dropped += (nb_rx - nb_tx);
	}
	// get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_mac_swap_m2func_contiguous_no_meta_pktlen(struct fwd_stream *fs)
{
	void *pkts_burst[MAX_PKT_BURST];
	uint64_t *pktlen_ring_ptr = NULL;
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint64_t start_tsc = 0;

	// get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	// printf("========pkt_burst_mac_swap_m2func_contiguous_no_meta========\n");
	nb_rx = rte_eth_rx_burst_contiguous_no_meta_pktlen(fs->rx_port, fs->rx_queue, pkts_burst, &pktlen_ring_ptr,
				 nb_pkt_per_burst);

	// inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0)) {
		// printf("========pkt_burst_mac_swap_m2func_contiguous: no packets received========\n");
		return;
	}

	// printf("========pkt_burst_mac_swap_m2func_contiguous: received %d packets, pktlen_ring_ptr: %p, pkts_burst[0]: %p, pkts_burst[1]: %p, .., pkts_burst[%d]: %p========\n",
	// 		nb_rx, pktlen_ring_ptr, pkts_burst[0], pkts_burst[1], nb_rx - 1, pkts_burst[nb_rx - 1]);
	// fflush(stdout);

	fs->rx_packets += nb_rx;
	// This don't need to call do_macswap. rte_eth_tx_burst will do it & send it using m2func

	nb_tx = rte_eth_tx_burst_contiguous_no_meta_pktlen(fs->rx_port, fs->tx_port,
			fs->rx_queue, fs->tx_queue,
			pkts_burst, pktlen_ring_ptr, nb_rx);
	// printf("========pkt_burst_mac_swap_m2func_contiguous: sent %d packets========\n", nb_tx);
	// fflush(stdout);
	/*
	 * Retry if necessary
	 */
	if (unlikely(nb_tx < nb_rx) && fs->retry_enabled) {
		retry = 0;
		while (nb_tx < nb_rx && retry++ < burst_tx_retry_num) {
			rte_delay_us(burst_tx_delay_time);
			// printf("========pkt_burst_mac_swap_m2func_contiguous: retrying, nb_tx: %d, nb_rx: %d, retry: %d========\n", nb_tx, nb_rx, retry);
			// fflush(stdout);
			nb_tx += rte_eth_tx_burst_contiguous_no_meta_pktlen(fs->rx_port, fs->tx_port,
					fs->rx_queue, fs->tx_queue,
					&pkts_burst[nb_tx], &pktlen_ring_ptr[nb_tx], nb_rx - nb_tx);
		}
	}
	fs->tx_packets += nb_tx;
	// inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		fs->fwd_dropped += (nb_rx - nb_tx);
	}
	// get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_mac_swap_blueflame(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	uint16_t nb_rx;
	uint16_t nb_tx;
	uint32_t retry;
	uint32_t tx_retry_num = 100;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	/*
	 * Receive a burst of packets and forward them.
	 */
	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0)) {
		return;
	}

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
		printf("========pkt_burst_mac_swap_blueflame[%u]: dropping %d packets========\n", fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}


static void
pkt_burst_copy_loopback(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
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
	if (unlikely(nb_rx == 0)) {
		return;
	}

	fs->rx_packets += nb_rx;
	txp = &ports[fs->tx_port];

	/* Allocate new TX mbufs and copy packet data */
	struct rte_mempool *pool = pkts_burst[0]->pool;
	struct rte_mbuf *tx_burst[nb_pkt_per_burst];
	if (unlikely(rte_pktmbuf_alloc_bulk(pool, tx_burst, nb_rx) != 0)) {
		for (int j = 0; j < nb_rx; j++)
			rte_pktmbuf_free(pkts_burst[j]);
		printf("========pkt_burst_copy_loopback[%u]: failed to allocate TX mbufs, dropping %d packets========\n", fs->tx_port, nb_rx);
		fflush(stdout);
		return;
	}

	for (int i = 0; i < nb_rx; i++) {
		/* Copy entire packet data from RX to TX mbuf */
		rte_memcpy_sve512(rte_pktmbuf_mtod(tx_burst[i], void *),
			rte_pktmbuf_mtod(pkts_burst[i], void *),
			pkts_burst[i]->pkt_len);
		tx_burst[i]->data_len = pkts_burst[i]->data_len;
		tx_burst[i]->pkt_len  = pkts_burst[i]->pkt_len;
	}

	/* Free original RX mbufs */
	for (int j = 0; j < nb_rx; j++)
		rte_pktmbuf_free(pkts_burst[j]);

	nb_tx = rte_eth_tx_burst(fs->tx_port, fs->tx_queue, tx_burst, nb_rx);
	
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&tx_burst[nb_tx], nb_rx - nb_tx);
		}
	}
	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		printf("========pkt_burst_copy_loopback[%u]: dropping %d packets========\n", fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(tx_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

static void
pkt_burst_zerocopy_loopback(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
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
	if (unlikely(nb_rx == 0)) {
		return;
	}

	fs->rx_packets += nb_rx;
	txp = &ports[fs->tx_port];

	nb_tx = rte_eth_tx_burst(fs->tx_port, fs->tx_queue, pkts_burst, nb_rx);
	
	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
			nb_tx += rte_eth_tx_burst(fs->tx_port, fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx);
		}
	}
	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	if (unlikely(nb_tx < nb_rx)) {
		printf("========pkt_burst_zerocopy_loopback[%u]: dropping %d packets========\n", fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_mac_swap,
// };

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_mac_swap_offload,
// };

struct fwd_engine mac_swap_engine = {
	.fwd_mode_name  = "macswap",
	.port_fwd_begin = NULL,
	.port_fwd_end   = NULL,
	.packet_fwd     = pkt_burst_mac_swap_m2func, // This will use m2func to store macswapped results
};

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_mac_swap_m2func_contiguous, // This will use m2func to store macswapped results
// };

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_mac_swap_m2func_contiguous_no_meta, // This will use m2func to store macswapped results
// };

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_mac_swap_m2func_contiguous_no_meta_pktlen, // This will use m2func to store macswapped results
// };

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_mac_swap_blueflame, // Do macswap at tx path
// };

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_copy_loopback, // This will do copy loopback without macswap - Ring buffer
// };

// struct fwd_engine mac_swap_engine = {
// 	.fwd_mode_name  = "macswap",
// 	.port_fwd_begin = NULL,
// 	.port_fwd_end   = NULL,
// 	.packet_fwd     = pkt_burst_zerocopy_loopback, // This will loopback without macswap - Ring buffer
// };