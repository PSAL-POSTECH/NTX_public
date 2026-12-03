/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * reduce_scatter forwarding mode for DPDK testpmd.
 *
 * Performs ring all-reduce reduce-scatter operation on packet payloads:
 *   dst[j] = src[j] + local_grad[j]   (float add via NEON registers)
 *
 * Packet layout:
 *   [ Eth(14B) | IPv4(20B) | UDP(8B) | 6B pad | float payload... ]
 *   Header = 48B, Payload starts at offset 48 (16B aligned).
 *
 * Three modes, selected at compile-time via USE_M2FUNC (match E1000_DPDK_MODE):
 *   0 = Ring Buffer (E1000_DPDK_MODE 0~2):
 *     SVE 64B MAC swap → NEON reduce → stack buf → SVE copy-back to rx mbuf → rte_eth_tx_burst()
 *   2 = DESC_ONLY_MMIO (E1000_DPDK_MODE == 3):
 *     Same testpmd-side code as mode 0; driver sends desc-only MMIO + DTA DMA-fetches mbuf data.
 *   3 = NTX (E1000_DPDK_MODE == 6 or 9):
 *     Thin wrapper: RX → rte_eth_tx_burst() → stats.
 *     All processing (macswap + reduce + MMIO + mbuf free) in em_rxtx.c inline.
 *     Mode 9: per-pkt descriptor embedded in first 64B MMIO (txM2funcMode 4).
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
#include <rte_udp.h>
#include <rte_string_fns.h>
#include <rte_flow.h>

#include "testpmd.h"
#include "macswap_common.h"

/*
 * TX path selection. Edit to match E1000_DPDK_MODE in
 * drivers/net/e1000/e1000_ethdev.h (cannot include that header here).
 *   0 = Ring Buffer          (E1000_DPDK_MODE 0~2): rte_eth_tx_burst()
 *   2 = DESC_ONLY_MMIO       (E1000_DPDK_MODE == 3): same testpmd code as 0,
 *                             driver does desc-only MMIO + DTA DMA-fetch from mbuf
 *   3 = NTX (E1000_DPDK_MODE == 6 or 9): thin wrapper calling rte_eth_tx_burst().
 *       All processing (macswap + reduce + MMIO + mbuf free) in
 *       eth_em_xmit_pkts_m2func_reduce_scatter() in em_rxtx.c.
 */
#define USE_M2FUNC 0
// #define USE_M2FUNC 2
// #define USE_M2FUNC 3

#include <arm_neon.h>
#include <arm_sve.h>

/* REDUCE_HDR_SIZE now defined in rte_ethdev.h */

#define MAX_GRAD_FLOATS  ((RTE_ETHER_MAX_LEN - REDUCE_HDR_SIZE) / sizeof(float))

/* Match macswap setting (0 = use metadata) */
#define RING_NO_METADATA 0

/*
 * Debug logging control.
 * Set REDUCE_SCATTER_DEBUG_LOG = 1 to enable periodic progress logs.
 * RS_LOG_INTERVAL: print every N non-empty RX bursts (default 10000).
 * Use 0 for production/checkpoint without logging overhead.
 */
#define REDUCE_SCATTER_DEBUG_LOG 0
#define RS_LOG_INTERVAL          100

#if REDUCE_SCATTER_DEBUG_LOG
#define RS_LOG(fmt, ...) do { printf(fmt, ##__VA_ARGS__); fflush(stdout); } while (0)
#else
#define RS_LOG(fmt, ...) do { } while (0)
#endif

/* ============================================================
 * Per-Core State
 * ============================================================ */

struct reduce_scatter_state {
	float local_grad[GRAD_ARRAY_FLOATS] __rte_aligned(16);
	uint32_t lg_float_offset;   /* current offset into local_grad (in floats) */
	uint64_t chunks_reduced;  /* total packets processed */
	uint64_t burst_count;     /* non-empty RX bursts (for debug logging) */
	int initialized;
} __rte_cache_aligned;

#define RS_MAX_QUEUES 4  /* gem5 uses 1-2 queues; keep small to save memory */

/* Index by queue_id (avoids rte_lcore_id() overhead in gem5). */
static struct reduce_scatter_state
	rs_state[RS_MAX_QUEUES] __rte_cache_aligned;

/* ============================================================
 * Initialization (port_fwd_begin callback)
 * ============================================================ */

static void
reduce_scatter_begin(portid_t pi)
{
	uint32_t i;
	static int global_init_done = 0;

	(void)pi;

	if (global_init_done)
		return;
	global_init_done = 1;

	printf("[reduce_scatter] USE_M2FUNC=%d  mode=%s\n",
	       USE_M2FUNC,
#if USE_M2FUNC == 3
	       "NTX_MMIO"
#elif USE_M2FUNC == 2
	       "DESC_ONLY_MMIO(ring-buf style)"
#else
	       "RING_BUFFER"
#endif
	       );
	printf("[reduce_scatter] REDUCE_DATA_SIZE=%d  REDUCE_PKT_SIZE=%d  TOTAL_GRAD_FLOATS=%u\n",
	       REDUCE_DATA_SIZE, REDUCE_PKT_SIZE, (unsigned)TOTAL_GRAD_FLOATS);
	printf("[reduce_scatter] Initializing local gradients (indexed by queue_id)...\n");
	for (uint32_t qid = 0; qid < RS_MAX_QUEUES; qid++) {
		struct reduce_scatter_state *s = &rs_state[qid];
		for (i = 0; i < GRAD_ARRAY_FLOATS; i++)
			s->local_grad[i] = (float)(qid + 1) * 0.001f
					  + (float)i * 0.00001f;
		s->lg_float_offset = 0;
		s->chunks_reduced = 0;
		s->burst_count = 0;
		s->initialized = 1;
	}
	printf("[reduce_scatter] Initialization complete.\n");
	fflush(stdout);
}

/* ============================================================
 * SVE Swap Index Map & Helpers
 * ============================================================ */

/*
 * SVE 64B MAC swap index map.
 * Shuffles bytes 0-5 <-> 6-11 (dst/src MAC), leaves bytes 12-63 unchanged.
 */
static const uint8_t swap_idx64[64] = {
	/*  0- 5 */  6,  7,  8,  9, 10, 11,
	/*  6-11 */  0,  1,  2,  3,  4,  5,
	/* 12-63 */ 12, 13, 14, 15, 16, 17, 18, 19,
	             20, 21, 22, 23, 24, 25, 26, 27,
	             28, 29, 30, 31, 32, 33, 34, 35,
	             36, 37, 38, 39, 40, 41, 42, 43,
	             44, 45, 46, 47, 48, 49, 50, 51,
	             52, 53, 54, 55, 56, 57, 58, 59,
	             60, 61, 62, 63
};


/*
 * Get the local_grad pointer for the current packet, and advance the offset.
 * Wrap-around uses bitmask (TOTAL_GRAD_FLOATS must be power of 2).
 */
static inline const float *
rs_get_lg_and_advance(struct reduce_scatter_state *s)
{
#if REDUCE_DATA_SIZE > 0
	const float *lg = &s->local_grad[s->lg_float_offset];
	s->lg_float_offset = (s->lg_float_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
	return lg;
#else
	return s->local_grad;
#endif
}

/*
 * reduce_scatter_one_pkt(): Ring buffer per-packet processing.
 *   First 64B: SVE macswap → temp[64] → NEON reduce bytes 48-63 → copy back to rx
 *   Subsequent 64B chunks: SVE float reduce directly to rx mbuf (no temp buffer)
 */
static inline void
reduce_scatter_one_pkt(uint8_t *rx, uint16_t pkt_len,
		       const float *lg,
		       svbool_t pg_8, svbool_t pg_32, svbool_t pg_64,
		       svuint8_t idx_map)
{
	/* First 64B: temp buffer needed for MAC swap + reduce bytes 48-63 */
	uint8_t temp[64] __attribute__((aligned(64)));
	svuint8_t d = svld1_u8(pg_8, rx);
	d = svtbl_u8(d, idx_map);
	svst1_u8(pg_8, temp, d);
	if (pkt_len > REDUCE_HDR_SIZE) {
		float32x4_t pv = vld1q_f32((float *)(rx + 48));
		float32x4_t gv = vld1q_f32(&lg[0]);
		pv = vaddq_f32(pv, gv);
		vst1q_f32((float *)(temp + 48), pv);
	}
	svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
	svst1_u64(pg_64, (uint64_t *)rx, v);

	/* Subsequent 64B: SVE reduce directly to rx mbuf */
	uint32_t lg_off = 4;
	for (uint32_t off = 64; off < pkt_len; off += 64) {
		svfloat32_t sv = svld1_f32(pg_32, (float *)(rx + off));
		svfloat32_t gv_f = svld1_f32(pg_32, &lg[lg_off]);
		sv = svadd_f32_x(pg_32, sv, gv_f);
		svst1_u64(pg_64, (uint64_t *)(rx + off),
			  svreinterpret_u64_f32(sv));
		lg_off += 16;
	}
}

/* ============================================================
 * Ring Buffer version: do_reduce_scatter()
 * Used by USE_M2FUNC == 0 (Ring Buffer) and USE_M2FUNC == 2 (DESC_ONLY_MMIO).
 * Both call rte_eth_tx_burst(); the driver handles DTA internally for mode 2.
 * ============================================================ */

#if USE_M2FUNC == 0 || USE_M2FUNC == 2

static inline void
do_reduce_scatter(struct rte_mbuf *pkts[], uint16_t nb,
		  struct rte_port *txp, uint16_t queue_id)
{
	struct reduce_scatter_state *s = &rs_state[queue_id];

	struct rte_mbuf *mb[4];
	uint8_t *rx[4];
	uint64_t ol_flags;
	int i, r;

	svbool_t pg_8 = svptrue_b8();
	svbool_t pg_32 = svptrue_b32();
	svbool_t pg_64 = svptrue_b64();
	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64);

	ol_flags = ol_flags_init(txp->dev_conf.txmode.offloads);
	vlan_qinq_set(pkts, nb, ol_flags,
		      txp->tx_vlan_id, txp->tx_vlan_id_outer);

	i = 0;
	r = nb;

	/* ---- Main loop: 4 packets at a time ---- */
	while (r >= 4) {
		if (r >= 8) {
			rte_prefetch0(rte_pktmbuf_mtod(pkts[i + 4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkts[i + 5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkts[i + 6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkts[i + 7], void *));
		}

		mb[0] = pkts[i++]; rx[0] = rte_pktmbuf_mtod(mb[0], uint8_t *);
		mb[1] = pkts[i++]; rx[1] = rte_pktmbuf_mtod(mb[1], uint8_t *);
		mb[2] = pkts[i++]; rx[2] = rte_pktmbuf_mtod(mb[2], uint8_t *);
		mb[3] = pkts[i++]; rx[3] = rte_pktmbuf_mtod(mb[3], uint8_t *);

		const float *lg0 = rs_get_lg_and_advance(s);
		const float *lg1 = rs_get_lg_and_advance(s);
		const float *lg2 = rs_get_lg_and_advance(s);
		const float *lg3 = rs_get_lg_and_advance(s);

		reduce_scatter_one_pkt(rx[0], mb[0]->data_len, lg0,
				       pg_8, pg_32, pg_64, idx_map);
		reduce_scatter_one_pkt(rx[1], mb[1]->data_len, lg1,
				       pg_8, pg_32, pg_64, idx_map);
		reduce_scatter_one_pkt(rx[2], mb[2]->data_len, lg2,
				       pg_8, pg_32, pg_64, idx_map);
		reduce_scatter_one_pkt(rx[3], mb[3]->data_len, lg3,
				       pg_8, pg_32, pg_64, idx_map);

		mbuf_field_set(mb[0], ol_flags);
		mbuf_field_set(mb[1], ol_flags);
		mbuf_field_set(mb[2], ol_flags);
		mbuf_field_set(mb[3], ol_flags);

		s->chunks_reduced += 4;
		r -= 4;
	}

	/* ---- Tail: 1-3 packets ---- */
	for ( ; i < nb; i++) {
		if (i < nb - 1)
			rte_prefetch0(rte_pktmbuf_mtod(pkts[i + 1], void *));

		mb[0] = pkts[i];
		rx[0] = rte_pktmbuf_mtod(mb[0], uint8_t *);

		const float *lg_tail = rs_get_lg_and_advance(s);
		reduce_scatter_one_pkt(rx[0], mb[0]->data_len, lg_tail,
				       pg_8, pg_32, pg_64, idx_map);
		mbuf_field_set(mb[0], ol_flags);

		s->chunks_reduced++;
	}
}

/* ============================================================
 * Ring Buffer Forwarding Function
 * ============================================================ */

static void
pkt_burst_reduce_scatter(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	struct rte_port  *txp;
	uint16_t nb_rx, nb_tx;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	fs->rx_packets += nb_rx;
	txp = &ports[fs->tx_port];

	/* ---- Debug logging (ring buffer mode) ---- */
	{
		struct reduce_scatter_state *s = &rs_state[fs->rx_queue];
		s->burst_count++;
		if (s->burst_count == 1) {
			RS_LOG("[RS-RING] START port=%u->%u queue=%u "
			       "nb_rx=%u pkt_len=%u mode="
#if USE_M2FUNC == 2
			       "DESC_ONLY_MMIO"
#else
			       "RING_BUFFER"
#endif
			       "\n",
			       fs->rx_port, fs->tx_port, fs->rx_queue,
			       nb_rx, pkts_burst[0]->data_len);
		} else if (s->burst_count % RS_LOG_INTERVAL == 0) {
			RS_LOG("[RS-RING] port=%u->%u queue=%u "
			       "burst#%"PRIu64" nb_rx=%u "
			       "chunks=%"PRIu64" pkt_len=%u\n",
			       fs->rx_port, fs->tx_port, fs->rx_queue,
			       s->burst_count, nb_rx, s->chunks_reduced,
			       pkts_burst[0]->data_len);
		}
	}

	do_reduce_scatter(pkts_burst, nb_rx, txp, fs->rx_queue);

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
		printf("========pkt_burst_reduce_scatter[%u]: dropping %d packets========\n",
		       fs->tx_port, nb_rx - nb_tx);
		fflush(stdout);
		fs->fwd_dropped += (nb_rx - nb_tx);
		do {
			rte_pktmbuf_free(pkts_burst[nb_tx]);
		} while (++nb_tx < nb_rx);
	}
	get_end_cycles(fs, start_tsc);
}

#endif /* USE_M2FUNC == 0 || USE_M2FUNC == 2 */

/* ============================================================
 * NTX (M2FUNC) Forwarding Function — Version 3 (Thin Wrapper)
 *
 * All processing (macswap + reduce + MMIO + mbuf free) happens inside
 * rte_eth_tx_burst_with_arg() → eth_em_xmit_pkts_m2func_reduce_scatter()
 *
 * This function passes local_grad as arg to the driver TX function.
 * ============================================================ */

#if USE_M2FUNC == 3

static void
pkt_burst_reduce_scatter_m2func(struct fwd_stream *fs)
{
	struct rte_mbuf  *pkts_burst[MAX_PKT_BURST];
	uint16_t nb_rx, nb_tx;
	uint64_t start_tsc = 0;

	get_start_cycles(&start_tsc);

	nb_rx = rte_eth_rx_burst(fs->rx_port, fs->rx_queue, pkts_burst,
				 nb_pkt_per_burst);
	inc_rx_burst_stats(fs, nb_rx);
	if (unlikely(nb_rx == 0))
		return;

	fs->rx_packets += nb_rx;

	/* Pass local_grad base and offset to the driver TX function */
	struct reduce_scatter_state *s = &rs_state[fs->rx_queue];

	nb_tx = rte_eth_tx_burst_with_arg(fs->tx_port, fs->tx_queue,
					  pkts_burst, nb_rx,
					  s->local_grad, s->lg_float_offset);

	if (unlikely(nb_tx < nb_rx)) {
		while (nb_tx < nb_rx) {
#if REDUCE_DATA_SIZE > 0
			uint32_t retry_offset = (s->lg_float_offset + nb_tx * REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#else
			uint32_t retry_offset = 0;
#endif
			uint16_t ret = rte_eth_tx_burst_with_arg(fs->tx_port,
					fs->tx_queue,
					&pkts_burst[nb_tx], nb_rx - nb_tx,
					s->local_grad, retry_offset);
			nb_tx += ret;
		}
	}

#if REDUCE_DATA_SIZE > 0
	/* Final offset update: O(1) */
	s->lg_float_offset = (s->lg_float_offset + nb_tx * REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#endif

	fs->tx_packets += nb_tx;
	inc_tx_burst_stats(fs, nb_tx);
	get_end_cycles(fs, start_tsc);
}

#endif /* USE_M2FUNC == 3 */

/* ============================================================
 * Engine Registration
 * ============================================================ */

struct fwd_engine reduce_scatter_engine = {
	.fwd_mode_name  = "reduce_scatter",
	.port_fwd_begin = reduce_scatter_begin,
	.port_fwd_end   = NULL,
#if USE_M2FUNC == 0 || USE_M2FUNC == 2
	.packet_fwd     = pkt_burst_reduce_scatter,
#elif USE_M2FUNC == 3
	.packet_fwd     = pkt_burst_reduce_scatter_m2func,
#endif
};
