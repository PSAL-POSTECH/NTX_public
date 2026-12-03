/* SPDX-License-Identifier: BSD-3-Clause
 *
 * NitroSketch Count-Min Sketch (CMS) header.
 * Single source of truth for CMS logic — included by both testpmd and em_rxtx.c.
 *
 * Uses XXH64 in header-only (static inline) mode via XXH_PRIVATE_API.
 * Geometric distribution sampling for probabilistic updates.
 */

#ifndef _RTE_NITROSKETCH_CMS_H_
#define _RTE_NITROSKETCH_CMS_H_

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <stdio.h>

#include <rte_common.h>

/* ============================================================
 * XXH64 — header-only mode
 * ============================================================ */
#define XXH_FORCE_MEMORY_ACCESS 1
#define XXH_PRIVATE_API
#include "xxhash.h"

/* ============================================================
 * CMS Configuration
 * ============================================================ */
#define CMS_ROW_NO          5
//   10000  = 200 KB sketch  (original NitroSketch paper)
// 102400  = 2 MB sketch   (original Enso NitroSketch case)
#define CMS_COL_NO          10000
// #define CMS_COL_NO          102400
#define CMS_PROB            0.01
#define CMS_GEO_TABLE_SIZE  (1 << 16)

/* ============================================================
 * Debug Logging
 *   Define CMS_DEBUG_LOG to 1 to enable verbose CMS debug prints.
 *   CMS_DEBUG_LOG_INTERVAL: print every N-th CMS update (default 100).
 * ============================================================ */
 // #define CMS_DEBUG_LOG          1
#define CMS_DEBUG_LOG_INTERVAL 100

#if CMS_DEBUG_LOG
static uint64_t cms_debug_update_count = 0;
static uint64_t cms_debug_pkt_total = 0;
#define CMS_DLOG(fmt, ...) do { printf(fmt, ##__VA_ARGS__); fflush(stdout); } while (0)
#else
#define CMS_DLOG(fmt, ...) do { } while (0)
#endif


/* ============================================================
 * Geometric Distribution Sampling
 * ============================================================ */

static uint32_t cms_geo_table[CMS_GEO_TABLE_SIZE] __rte_cache_aligned;
static uint16_t cms_geo_idx = 0;
static int cms_geo_table_initialized = 0;

static inline unsigned int
cms_ran_geometric(double p)
{
	double u = (double)rand() / RAND_MAX;
	unsigned int k;

	if (p == 1.0)
		k = 1;
	else
		k = (unsigned int)(log(u) / log(1.0 - p) + 1);
	return k;
}

static inline void
cms_geo_table_init(double p)
{
	if (cms_geo_table_initialized)
		return;
	cms_geo_table_initialized = 1;
	for (int j = 0; j < CMS_GEO_TABLE_SIZE; ++j)
		cms_geo_table[j] = cms_ran_geometric(p);
}

/* ============================================================
 * CMS State
 * ============================================================ */

typedef struct cms_state {
	/* --- Hot fields (accessed every packet) — first cache line --- */
	uint32_t pkt_count;
	uint32_t nextUpdate;
	uint32_t line_to_update;
	int32_t  gap;
	uint32_t seed[CMS_ROW_NO];         /* 16 + 20 = 36 bytes */
	/* --- Sketch array — cache-line aligned, accessed ~1% of packets --- */
	int32_t  sketch[CMS_ROW_NO][CMS_COL_NO] __rte_aligned(64);
} __rte_cache_aligned cms_state_t;

/* ============================================================
 * CMS Init
 * ============================================================ */

static inline void
cms_init(cms_state_t *cms)
{
	srand((unsigned int)time(NULL));
	cms_geo_table_init(CMS_PROB);

	memset(cms->sketch, 0, sizeof(cms->sketch));

	cms->gap = (int32_t)(1.0 / CMS_PROB);
	cms->pkt_count = 0;

	for (uint32_t j = 0; j < CMS_ROW_NO; ++j)
		cms->seed[j] = (uint32_t)rand();

	uint32_t initial = cms_geo_table[++cms_geo_idx];
	cms->nextUpdate = initial / CMS_ROW_NO;
	cms->line_to_update = initial % CMS_ROW_NO;

	printf("NitroSketch CMS initialized: %d rows x %d cols, prob=%.4f, gap=%d\n",
	       CMS_ROW_NO, CMS_COL_NO, CMS_PROB, cms->gap);
	fflush(stdout);
}

/* ============================================================
 * CMS Process — called when pkt_count >= nextUpdate
 * ============================================================ */

static __attribute__((noinline)) void
cms_process(cms_state_t *cms, uint64_t flow_key)
{
	uint32_t line = cms->line_to_update;

	uint32_t col = (uint32_t)(XXH64(&flow_key, sizeof(flow_key),
				  cms->seed[line]) % (uint32_t)CMS_COL_NO);
	

	cms->sketch[line][col] += cms->gap;

#if CMS_DEBUG_LOG
	cms_debug_update_count++;
	if (cms_debug_update_count <= 5 ||
	    (cms_debug_update_count % CMS_DEBUG_LOG_INTERVAL) == 0) {
		uint32_t src_ip = (uint32_t)(flow_key & 0xFFFFFFFF);
		uint32_t dst_ip = (uint32_t)(flow_key >> 32);
		CMS_DLOG("[CMS] update #%lu: pkt_count=%u line=%u col=%u "
			 "sketch[%u][%u]=%d gap=%d "
			 "flow_key=0x%lx (src=%u.%u.%u.%u dst=%u.%u.%u.%u)\n",
			 (unsigned long)cms_debug_update_count,
			 cms->pkt_count, line, col,
			 line, col, cms->sketch[line][col], cms->gap,
			 (unsigned long)flow_key,
			 src_ip & 0xFF, (src_ip >> 8) & 0xFF,
			 (src_ip >> 16) & 0xFF, (src_ip >> 24) & 0xFF,
			 dst_ip & 0xFF, (dst_ip >> 8) & 0xFF,
			 (dst_ip >> 16) & 0xFF, (dst_ip >> 24) & 0xFF);
	}
#endif

	/* Advance to next update point */
	line += cms_geo_table[++cms_geo_idx];
	cms->nextUpdate += line / CMS_ROW_NO;
	cms->line_to_update = line % CMS_ROW_NO;

#if CMS_DEBUG_LOG
	if (cms_debug_update_count <= 5 ||
	    (cms_debug_update_count % CMS_DEBUG_LOG_INTERVAL) == 0) {
		CMS_DLOG("[CMS]   -> next: nextUpdate=%u line_to_update=%u\n",
			 cms->nextUpdate, cms->line_to_update);
	}
#endif
}

#endif /* _RTE_NITROSKETCH_CMS_H_ */
