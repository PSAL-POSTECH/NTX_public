/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright(c) 2010-2016 Intel Corporation
 */

#include <sys/queue.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <stdint.h>
#include <stdarg.h>
#include <inttypes.h>

#ifdef RTE_ARM_USE_SVE

#include <arm_sve.h>
#include <arm_neon.h>

#endif

#include <rte_interrupts.h>
#include <rte_byteorder.h>
#include <rte_common.h>
#include <rte_log.h>
#include <rte_debug.h>
#include <rte_pci.h>
#include <rte_bus_pci.h>
#include <rte_memory.h>
#include <rte_memcpy.h>
#include <rte_memzone.h>
#include <rte_launch.h>
#include <rte_eal.h>
#include <rte_per_lcore.h>
#include <rte_lcore.h>
#include <rte_atomic.h>
#include <rte_branch_prediction.h>
#include <rte_mempool.h>
#include <rte_malloc.h>
#include <rte_mbuf.h>
#include <rte_ether.h>
#include <rte_ethdev_driver.h>
#include <rte_prefetch.h>
#include <rte_ip.h>
#include <rte_udp.h>
#include <rte_tcp.h>
#include <rte_sctp.h>
#include <rte_net.h>
#include <rte_string_fns.h>
#include <rte_nitrosketch_cms.h>

#include "e1000_logs.h"
#include "base/e1000_api.h"
#include "e1000_ethdev.h"
#include "base/e1000_osdep.h"

#define	E1000_TXD_VLAN_SHIFT	16

#define E1000_RXDCTL_GRAN	0x01000000 /* RXDCTL Granularity */

#define E1000_TX_OFFLOAD_MASK ( \
		PKT_TX_IPV6 |           \
		PKT_TX_IPV4 |           \
		PKT_TX_IP_CKSUM |       \
		PKT_TX_L4_MASK |        \
		PKT_TX_TCP_SEG |		 \
		PKT_TX_VLAN_PKT)

#define E1000_TX_OFFLOAD_NOTSUP_MASK \
		(PKT_TX_OFFLOAD_MASK ^ E1000_TX_OFFLOAD_MASK)

/* PCI offset for querying configuration status register */
#define PCI_CFG_STATUS_REG                 0x06
#define FLUSH_DESC_REQUIRED               0x100

// BURST CONFIG
// #define EM_RXQ_REARM_THRESH 4
// #define EM_RXQ_REARM_THRESH 8
// #define EM_RXQ_REARM_THRESH 16
// #define EM_RXQ_REARM_THRESH 32
#define EM_RXQ_REARM_THRESH 64
// #define EM_RXQ_REARM_THRESH 128
// #define EM_RXQ_REARM_THRESH 256

#define M2FUNC_DTA_FLIT_SIZE 64
#define M2FUNC_DTA_FLIT_ARRAY_SIZE (M2FUNC_DTA_FLIT_SIZE / sizeof(uint64_t))
#define M2FUNC_DTA_CACHLINE_SIZE 64  // 64B cacheline size

#define M2FUNC_DTA_TX_JOB_FLIT_METADATA_SIZE 24  // 24B job flit metadata size (8B descriptor addr + 8B completion addr + 8B num packets)
#define M2FUNC_DTA_TX_FIRST_FLIT_BATCH_SIZE ((M2FUNC_DTA_FLIT_SIZE - M2FUNC_DTA_TX_JOB_FLIT_METADATA_SIZE) / sizeof(uint64_t)) // 6 mbuf addresses in the first flit
#define M2FUNC_DTA_TX_REST_FLIT_BATCH_SIZE (M2FUNC_DTA_FLIT_SIZE / sizeof(uint64_t)) // 8 mbuf addresses in the remaining flits

#define DTA_COMPLETION_ARRAY_SIZE 16
#define DTA_COMPLETION_ARRAY_REARM_THRESH 3
#define DTA_RXQ_REARM_THRESH EM_RXQ_REARM_THRESH

// DTA Macswap pack enable or not
#define DTA_MACSWAP_PACK_ENABLE 0
// #define DTA_MACSWAP_PACK_ENABLE 1

// DTA Touch enable or not
#define DTA_TOUCH_ENABLE 0
// #define DTA_TOUCH_ENABLE 1
// DTA Touch & compare enable or not
// #define DTA_TOUCH_COMPARE_ENABLE 0
#define DTA_TOUCH_COMPARE_ENABLE 1

// DTA multiple buffer

// #define DTA_RX_COMPLETION_RING_USE 0
#define DTA_RX_COMPLETION_RING_USE 1

// #define DTA_RING_NUM_DESC 16
// #define DTA_RING_NUM_DESC 32 // number of descriptors in RX/TX ring
// #define DTA_RING_NUM_DESC 64 // number of descriptors in RX/TX ring
// #define DTA_RING_NUM_DESC 128 // number of descriptors in RX/TX ring
// #define DTA_RING_NUM_DESC 192 // number of descriptors in RX/TX ring
#define DTA_RING_NUM_DESC 256 // number of descriptors in RX/TX ring
// #define DTA_RING_NUM_DESC 512 // number of descriptors in RX/TX ring
// #define DTA_RING_NUM_DESC 1024 // number of descriptors in RX/TX ring

// BURST CONFIG
// #define DTA_MULTI_BUFFER_THRESH 4 // number of descriptors to poll RX/TX ring
// #define DTA_MULTI_BUFFER_THRESH 8 // number of descriptors to poll RX/TX ring
// #define DTA_MULTI_BUFFER_THRESH 16 // number of descriptors to poll RX/TX ring
// #define DTA_MULTI_BUFFER_THRESH 32 // number of descriptors to poll RX/TX ring
#define DTA_MULTI_BUFFER_THRESH 64 // number of descriptors to poll RX/TX ring
// #define DTA_MULTI_BUFFER_THRESH 128 // number of descriptors to poll RX/TX ring
// #define DTA_MULTI_BUFFER_THRESH 192 // number of descriptors to poll RX/TX ring
// #define DTA_MULTI_BUFFER_THRESH 256 // number of descriptors to poll RX/TX ring

#define DTA_RX_RING_POLL_THRESH DTA_MULTI_BUFFER_THRESH // number of descriptors to poll RX ring
#define DTA_TX_RING_NUM_COMP_INFO (DTA_RING_NUM_DESC/EM_RXQ_REARM_THRESH) // number of completion info entries
#define DTA_TX_COMP_RING_FREE_THRESH DTA_MULTI_BUFFER_THRESH // number of packets to free in TX ring
#define DTA_RX_PIPE_SIZE DTA_RING_NUM_DESC * 1600 // RX pipe size in bytes (256 * 1600 = 409600B = 400KB)

// DTA - contiguous data buffer
#define DTA_CONTIGUOUS_DATA_BUFFER (E1000_DPDK_MODE == 12) // 1 means contiguous data buffer (E1000_DPDK_MODE 12), 0 means non-contiguous data buffer
#define DTA_PKT_LEN_FROM_DESC 1 // 1 means get packet length from descriptor, 0 means get packet length from completion entry
#define DTA_RX_TX_COPY 0 // 1 means copy RX to TX data (but using m2func to write to TX ring), 0 means no copy RX to TX data

#define DTA_NO_METADATA 0 // 0 means metadata is used, 1 means no metadata overhead - This is used only when DTA_CONTIGUOUS_DATA_BUFFER is 0

// Ring buffer no metadata
#define RING_NO_METADATA 0 // 0 means metadata is used, 1 means no metadata overhead - This is used only when DTA_CONTIGUOUS_DATA_BUFFER is 0

// MICA
#define MICA_ENABLE 0 // 1 means MICA is enabled, 0 means MICA is not enabled

// Ring buffer polling flexible
#define RING_POLL_FLEXIBLE 0 // 0 means fixed, 2 means do RX process evem when 1 packet is completed (use only 2 for flexible!)

// Strict MMIO space limiting for Method 2 (Multi-MMIO Direct)
// When enabled, TX setup_burst returns false unless a completion is consumed (or it's the first burst).
// This caps max outstanding MMIO data to DEFAULT_TX_FREE_THRESH * max_pkt_size.
// #define DTA_TX_STRICT_MMIO_LIMIT 0
#define DTA_TX_STRICT_MMIO_LIMIT 1

#define EM_PACKET_TYPE_IPV4              0X01
#define EM_PACKET_TYPE_IPV4_TCP          0X11
#define EM_PACKET_TYPE_IPV4_UDP          0X21
#define EM_PACKET_TYPE_IPV4_SCTP         0X41
#define EM_PACKET_TYPE_IPV4_EXT          0X03
#define EM_PACKET_TYPE_IPV4_EXT_SCTP     0X43
#define EM_PACKET_TYPE_IPV6              0X04
#define EM_PACKET_TYPE_IPV6_TCP          0X14
#define EM_PACKET_TYPE_IPV6_UDP          0X24
#define EM_PACKET_TYPE_IPV6_EXT          0X0C
#define EM_PACKET_TYPE_IPV6_EXT_TCP      0X1C
#define EM_PACKET_TYPE_IPV6_EXT_UDP      0X2C
#define EM_PACKET_TYPE_IPV4_IPV6         0X05
#define EM_PACKET_TYPE_IPV4_IPV6_TCP     0X15
#define EM_PACKET_TYPE_IPV4_IPV6_UDP     0X25
#define EM_PACKET_TYPE_IPV4_IPV6_EXT     0X0D
#define EM_PACKET_TYPE_IPV4_IPV6_EXT_TCP 0X1D
#define EM_PACKET_TYPE_IPV4_IPV6_EXT_UDP 0X2D
#define EM_PACKET_TYPE_MAX               0X80
#define EM_PACKET_TYPE_MASK              0X7F
#define EM_PACKET_TYPE_SHIFT             0X04

#define E1000_PCI_REG_WRITE64B(reg, value)		\
	rte_write64B(value, reg)

#define E1000_PCI_REG_WRITE64B_RELAXED(reg, value)		\
	rte_write64B_relaxed(value, reg)

#define E1000_PCI_REG_READ64B(addr, packet_buffer)  \
	rte_read64B(addr, packet_buffer)

static __rte_always_inline void
rte_write64B(const void *packet, volatile void *addr)
{
    rte_io_wmb();  // Ensure memory writes happen in order before the I/O operation

	svbool_t pg = svptrue_b64();
	svuint64_t val = svld1_u64(pg, (uint64_t *)packet);
	svst1_u64(pg, (uint64_t *)addr, val);

}

static __rte_always_inline void
rte_write64B_relaxed(const void *packet, volatile void *addr)
{
	svbool_t pg = svptrue_b64();
	svuint64_t val = svld1_u64(pg, (uint64_t *)packet);
	svst1_u64(pg, (uint64_t *)addr, val);

}

static __rte_always_inline void
rte_read64B(const volatile void *addr, void *packet_buffer)
{	
	// #ifdef RTE_ARM_USE_SVE
    // asm volatile (
    //     "ptrue p0.d\n\t"               // Predicate register to select all elements in the vector
    //     "ld1d {z0.d}, p0/z, [%x[addr]]\n\t"  // Load 64 bytes from addr into z0 register
    //     "st1d {z0.d}, p0, [%x[packet_buffer]]\n\t" // Store 64 bytes from z0 register into packet_buffer
    //     :
    //     : [addr] "r"(addr), [packet_buffer] "r"(packet_buffer)
    //     : "memory", "p0", "z0"
    // );
	// #endif
	
	// Intrinsics
	svbool_t pg = svptrue_b64();
	svuint64_t val = svld1_u64(pg, (uint64_t *)addr);
	svst1_u64(pg, (uint64_t *)packet_buffer, val);

    rte_io_rmb();  // Memory barrier to ensure proper memory ordering after read
}


/**
 * Structure associated with each descriptor of the RX ring of a RX queue.
 */
struct em_rx_entry {
	struct rte_mbuf *mbuf; /**< mbuf associated with RX descriptor. */
};

/**
 * Structure associated with each descriptor of the TX ring of a TX queue.
 */
struct em_tx_entry {
	struct rte_mbuf *mbuf; /**< mbuf associated with TX desc, if any. */
	uint16_t next_id; /**< Index of next descriptor in ring. */
	uint16_t last_id; /**< Index of last scattered descriptor. */
};

struct em_vec_tx_entry {
	struct rte_mbuf *mbuf; /**< mbuf associated with TX desc, if any. */
};

struct completion_info_entry {
	int64_t nb_completed; /**< Number of completed packets. */ // -1 means not starting eth packet sending from load gen
	uint64_t nb_needed_mbuf; /**< Number of needed mbufs. Asked from DTA */
	uint64_t rsv;
	uint64_t rsv2;
}; // Total 32B

struct rx_completion_info_entry {
	int64_t nb_completed; /**< Number of completed packets. */ // -1 means not starting eth packet sending from load gen
	int64_t pkt_size;
	int64_t rsv2;
	int64_t rsv3;
	int64_t rsv4;
	int64_t rsv5;
	int64_t rsv6;
	int64_t rsv7;
}; // Total 64B

/**
 * Structure associated with each RX queue.
 */
struct em_rx_queue {
	struct rte_mempool  *mb_pool;   /**< mbuf pool to populate RX ring. */
	// volatile struct e1000_rx_desc *rx_ring; /**< RX ring virtual address. */
	volatile union e1000_adv_rx_desc *rx_ring; /**< RX ring virtual address. */
	uint64_t            rx_ring_phys_addr; /**< RX ring DMA address. */
	volatile uint32_t   *rdt_reg_addr; /**< RDT register address. */
	volatile uint32_t   *rdh_reg_addr; /**< RDH register address. */
	volatile uint32_t   *rx_m2func_reg_addr; /**< Address of M2FUNC register. */
	volatile uint64_t   *dta_job_submit_reg_addr; /**< Address of DTA job submit register. */
	rte_iova_t			completion_addr; /**< Address of completion array. */
	volatile int64_t            *completion_buffer; /**< Completion buffer. */
	
	bool				started; /**< For DTA with two comp buffers, we have to check load_gen is started at gem5 */
	int8_t   		    completion_buffer_index; /**< Completion buffer index. - To enable double buffer*/				
	uint64_t			   job_packet[M2FUNC_DTA_FLIT_ARRAY_SIZE]; /**< For DTA with two comp buffers, we have to check load_gen is started at gem5 */
	struct em_rx_entry *mbuf_array;
	uint64_t			mbuf_addr_array[1024];
	struct em_rx_entry *sw_ring;   /**< address of RX software ring. */
	struct rte_mbuf *pkt_first_seg; /**< First segment of current packet. */
	struct rte_mbuf *pkt_last_seg;  /**< Last segment of current packet. */
	uint64_t	    offloads;   /**< Offloads of DEV_RX_OFFLOAD_* */
	uint16_t            nb_rx_desc; /**< number of RX descriptors. */
	uint16_t            rx_tail;    /**< current value of RDT register. */
	uint16_t            nb_rx_hold; /**< number of held free RX desc. */
	uint16_t            rx_free_thresh; /**< max free RX desc to hold. */
	uint16_t            queue_id;   /**< RX queue index. */
	uint16_t            port_id;    /**< Device port identifier. */
	uint8_t             pthresh;    /**< Prefetch threshold register. */
	uint8_t             hthresh;    /**< Host threshold register. */
	uint8_t             wthresh;    /**< Write-back threshold register. */
	uint8_t             crc_len;    /**< 0 if CRC stripped, 4 otherwise. */
	uint32_t			flags;      /**< RX flags. */

	rte_iova_t          local_cache_addr; /**< Address of local cache. */
	volatile struct completion_info_entry *dta_completion_ring; /**< completion entry ring. */
	rte_iova_t          dta_completion_ring_base_iova; /**< Address of completion ring. */
	uint16_t            nb_dta_completion_ring; /**< Number of completion ring entries. */
	uint16_t            nb_dta_completion_ring_head; /**< Head of completion ring. */
	uint16_t            nb_dta_completion_ring_rearm_start; /**< Start of completion ring rearm. */
	uint16_t            nb_dta_completion_ring_rearm; /**< Number of completion ring rearm. */
	uint64_t            dta_full_offload_job_packet[M2FUNC_DTA_FLIT_ARRAY_SIZE]; /**< DTA full offload job. */

	volatile struct rx_completion_info_entry *dta_rx_completion_ring; /**< completion entry ring. */
	rte_iova_t		  dta_rx_completion_ring_base_iova; /**< Address of completion ring. */
	uint16_t			nb_dta_rx_ring_head; /**< Head of RX ring. */
	uint16_t			nb_dta_rx_ring_tail; /**< Tail of RX ring. - Place to polling */
	uint16_t			nb_dta_rx_ring_free; /**< Number of RX desc free. - That NIC can use*/

	// For flexible polling
	#if RING_POLL_FLEXIBLE == 2
	uint16_t			prev_completion_nb_pkts; /**< Previous completion number of packets. */
	#endif

	// For contiguous data 
	volatile uint8_t *dta_rx_contiguous_data; /**<Contiguous data pointer> */ 
	uint64_t		  dta_rx_contiguous_data_iova; /**<Contiguous data iova> */ 
	struct rte_mbuf *dta_rx_metadata_ring; /**< Metadata ring for RX. Store mbuf metadata contiguously */ 
	volatile uint64_t *dta_rx_pkt_len_ring; /**< Packet length ring for RX. Store packet length contiguously */
	uint64_t           dta_rx_pkt_len_ring_iova; /**< Packet length ring iova for RX. Store packet length contiguously */
	uint16_t nb_dta_rx_tx_pipe_desc_free; /** Number of RX descriptor, NIC is free to use. Decrease when TX polling success */
	uint16_t nb_dta_rx_pipe_tail; /**< Tail of RX pipe. - Place to polling RX*/

	struct rte_mbuf fake_mbuf; /**< dummy mbuf */
	uint16_t rxrearm_nb;	/**< number of remaining to be re-armed */
	uint16_t rxrearm_nb2; /**< number of remaining to be re-armed */
	uint16_t rxrearm_start;	/**< the idx we start the re-arming from */
	uint64_t mbuf_initializer; /**< value to init mbufs */
	uint32_t ptype_tbl[EM_PACKET_TYPE_MAX] __rte_cache_aligned;
	uint8_t offset_table[32]; /* offset_table: used for vector, to solve execute re-order problem - from hns3. maybe prevent read rxd before check valid bit.*/
};

/**
 * Hardware context number
 */
enum {
	EM_CTX_0    = 0, /**< CTX0 */
	EM_CTX_NUM  = 1, /**< CTX NUM */
};

/** Offload features */
union em_vlan_macip {
	uint64_t data;
	struct {
		uint64_t l3_len:9; /**< L3 (IP) Header Length. */
		uint64_t l2_len:7; /**< L2 (MAC) Header Length. */
		uint64_t vlan_tci:16;
		/**< VLAN Tag Control Identifier (CPU order). */
		uint64_t l4_len:8; /**< L4 (TCP/UDP) Header Length. */
		uint64_t tso_segsz:16; /**< TCP TSO segment size. */
	} f;
};

/*
 * Compare mask for vlan_macip_len.data,
 * should be in sync with em_vlan_macip.f layout.
 * */
#define TX_VLAN_CMP_MASK        0xFFFF0000  /**< VLAN length - 16-bits. */
#define TX_MAC_LEN_CMP_MASK     0x0000FE00  /**< MAC length - 7-bits. */
#define TX_IP_LEN_CMP_MASK      0x000001FF  /**< IP  length - 9-bits. */
/** MAC+IP  length. */
#define TX_MACIP_LEN_CMP_MASK   (TX_MAC_LEN_CMP_MASK | TX_IP_LEN_CMP_MASK) /**< L2L3 header mask. */

#define TX_TCP_LEN_CMP_MASK		0x000000FF00000000ULL /**< TCP header mask. */
#define TX_TSO_MSS_CMP_MASK		0x00FFFF0000000000ULL /**< TSO segsz mask. */
/** Mac + IP + TCP + Mss mask. */
#define TX_TSO_CMP_MASK	\
	(TX_MACIP_LEN_CMP_MASK | TX_TCP_LEN_CMP_MASK | TX_TSO_MSS_CMP_MASK)

/**
 * Structure to check if new context need be built
 */
struct em_ctx_info {
	uint64_t flags;              /**< ol_flags related to context build. */
	uint32_t cmp_mask;           /**< compare mask */
	union em_vlan_macip hdrlen;  /**< L2 and L3 header lenghts */
};

struct em_advctx_info {
	uint64_t flags;           /**< ol_flags related to context build. */
	/** tx offload: vlan, tso, l2-l3-l4 lengths. */
	union em_vlan_macip tx_offload; // it works as a hdrlen of legacy ctx
	/** compare mask for tx offload. */
	union em_vlan_macip tx_offload_mask;
};

struct tx_completion_info_entry {
	int64_t nb_completed; /**< Number of completed packets. */ // -1 means not starting eth packet sending from load gen
	int64_t rsv;
	int64_t rsv2;
	int64_t rsv3;
	int64_t rsv4;
	int64_t rsv5;
	int64_t rsv6;
	int64_t rsv7;
}; // Total 64B

/**
 * Structure associated with each TX queue.
 */
struct em_tx_queue {
	// volatile struct e1000_data_desc *tx_ring; /**< TX ring address */
	volatile union e1000_adv_tx_desc *tx_ring; /**< TX ring address */
	#if NICMEM_MODE == 1
	volatile union e1000_nicmem_tx_desc *nicmem_tx_ring; /**< NicMem TX ring (32B descriptors) */
	#endif
	uint64_t               tx_ring_phys_addr; /**< TX ring DMA address. */
	#ifdef EM_SVE_512
	struct em_vec_tx_entry *sw_ring; /**< virtual address of SW ring for vector */
	#else
	struct em_tx_entry    *sw_ring; /**< virtual address of SW ring */
	#endif
	volatile uint32_t      *tdt_reg_addr; /**< Address of TDT register. */
	volatile uint32_t      *tx_m2func_reg_addr; /**< Address of M2FUNC register. */
	volatile uint64_t      *dta_job_submit_reg_addr; /**< Address of DTA job submit register. */
	rte_iova_t			   completion_addr; /**< Address of completion array. */
	volatile int64_t            	   *completion_buffer; /**< Completion buffer. */
	rte_iova_t			   descriptor_addr; /**< Address of descriptor array. */
	struct e1000_adv_tx_desc_m2func *descriptor_buffer; /**< Descriptor buffer. */
	bool				started; /**< For DTA with two comp buffers, we have to check load_gen is started at gem5 */
	int8_t   		    completion_buffer_index; /**< Completion buffer index. - To enable double buffer*/		
	uint64_t			   zero_copy_job_packet[M2FUNC_DTA_FLIT_ARRAY_SIZE]; /**< Zero copy job packet. */
	uint32_t               txd_type;      /**< Device-specific TXD type */
	uint16_t               nb_tx_desc;    /**< number of TX descriptors. */
	uint16_t               tx_tail;  /**< Current value of TDT register. */
	/**< Start freeing TX buffers if there are less free descriptors than
	     this value. */
	uint16_t               tx_free_thresh;
	/**< Number of TX descriptors to use before RS bit is set. */
	uint16_t               tx_rs_thresh;
	/** Number of TX descriptors used since RS bit was set. */
	uint16_t               nb_tx_used;
	/** Index to last TX descriptor to have been cleaned. */
	uint16_t	       last_desc_cleaned;
	/** Total number of TX descriptors ready to be allocated. */
	uint16_t               nb_tx_free;
	uint16_t tx_next_dd; /**< next desc to scan for DD bit */
	uint16_t tx_next_rs; /**< next desc to set RS bit */
	uint16_t               queue_id; /**< TX queue index. */
	uint16_t               port_id;  /**< Device port identifier. */
	uint8_t                pthresh;  /**< Prefetch threshold register. */
	uint8_t                hthresh;  /**< Host threshold register. */
	uint8_t                wthresh;  /**< Write-back threshold register. */
	// struct em_ctx_info ctx_cache;
	struct em_advctx_info ctx_cache;
	/**< Hardware context history.*/
	uint64_t	       offloads; /**< offloads of DEV_TX_OFFLOAD_* */
	uint16_t           nb_sve_pkts; /** <numer of pkts to process in one loop */

	volatile struct tx_completion_info_entry *dta_tx_completion_ring; /**< completion entry ring. */
	rte_iova_t		  dta_tx_completion_ring_base_iova; /**< Address of completion ring. */
	uint16_t			nb_dta_tx_ring_head; /**< Head of TX SW ring. */
	uint16_t			nb_dta_tx_comp_ring_tail; /**< Tail of TX completion ring. - Place to polling. Increased by 1 */
	uint16_t			nb_dta_tx_ring_free; /**< Number of TX desc free. - That NIC can use*/
};

#if 1
#define RTE_PMD_USE_PREFETCH
#endif

#ifdef RTE_PMD_USE_PREFETCH
#define rte_em_prefetch(p)	rte_prefetch0(p)
#else
#define rte_em_prefetch(p)	do {} while(0)
#endif

#ifdef RTE_PMD_PACKET_PREFETCH
#define rte_packet_prefetch(p) rte_prefetch1(p)
#else
#define rte_packet_prefetch(p)	do {} while(0)
#endif

// BURST CONFIG
#ifndef DEFAULT_TX_FREE_THRESH
// #define DEFAULT_TX_FREE_THRESH 4
// #define DEFAULT_TX_FREE_THRESH 8
// #define DEFAULT_TX_FREE_THRESH  16
// #define DEFAULT_TX_FREE_THRESH  32
#define DEFAULT_TX_FREE_THRESH  64
#endif /* DEFAULT_TX_FREE_THRESH */

// BURST CONFIG
#ifndef DEFAULT_TX_RS_THRESH
// #define DEFAULT_TX_RS_THRESH 4
// #define DEFAULT_TX_RS_THRESH 8
// #define DEFAULT_TX_RS_THRESH  16
// #define DEFAULT_TX_RS_THRESH  32
#define DEFAULT_TX_RS_THRESH  64
#endif /* DEFAULT_TX_RS_THRESH */

#define EM_TSO_MAX_HDRLEN			(512)
#define EM_TSO_MAX_MSS				(9216)


/*********************************************************************
 *
 *  TX function
 *
 **********************************************************************/
/*
 *There're some limitations in hardware for TCP segmentation offload. We
 *should check whether the parameters are valid.
 */
static inline uint64_t
check_tso_para(uint64_t ol_req, union em_vlan_macip ol_para)
{
	if (!(ol_req & PKT_TX_TCP_SEG))
		return ol_req;
	if ((ol_para.f.tso_segsz > EM_TSO_MAX_MSS) || (ol_para.f.l2_len +
			ol_para.f.l3_len + ol_para.f.l4_len > EM_TSO_MAX_HDRLEN)) {
		ol_req &= ~PKT_TX_TCP_SEG;
		ol_req |= PKT_TX_TCP_CKSUM;
	}
	return ol_req;
}

/*
 * Populates TX context descriptor.
 */
static inline void
em_set_xmit_ctx(struct em_tx_queue* txq,
		// volatile struct e1000_context_desc *ctx_txd,
		volatile struct e1000_adv_tx_context_desc *ctx_txd,
		uint64_t ol_flags,
		union em_vlan_macip hdrlen)
{
	// uint32_t cmp_mask, cmd_len;
	// uint16_t ipcse, l2len;
	// // struct e1000_context_desc ctx;

	// cmp_mask = 0;
	// cmd_len = E1000_TXD_CMD_DEXT | E1000_TXD_DTYP_C;

	// l2len = hdrlen.f.l2_len;
	// ipcse = (uint16_t)(l2len + hdrlen.f.l3_len);

	// /* setup IPCS* fields */
	// ctx.lower_setup.ip_fields.ipcss = (uint8_t)l2len;
	// ctx.lower_setup.ip_fields.ipcso = (uint8_t)(l2len +
	// 		offsetof(struct rte_ipv4_hdr, hdr_checksum));

	// /*
	//  * When doing checksum or TCP segmentation with IPv6 headers,
	//  * IPCSE field should be set t0 0.
	//  */
	// if (flags & PKT_TX_IP_CKSUM) {
	// 	ctx.lower_setup.ip_fields.ipcse =
	// 		(uint16_t)rte_cpu_to_le_16(ipcse - 1);
	// 	cmd_len |= E1000_TXD_CMD_IP;
	// 	cmp_mask |= TX_MACIP_LEN_CMP_MASK;
	// } else {
	// 	ctx.lower_setup.ip_fields.ipcse = 0;
	// }

	// /* setup TUCS* fields */
	// ctx.upper_setup.tcp_fields.tucss = (uint8_t)ipcse;
	// ctx.upper_setup.tcp_fields.tucse = 0;

	// switch (flags & PKT_TX_L4_MASK) {
	// case PKT_TX_UDP_CKSUM:
	// 	ctx.upper_setup.tcp_fields.tucso = (uint8_t)(ipcse +
	// 			offsetof(struct rte_udp_hdr, dgram_cksum));
	// 	cmp_mask |= TX_MACIP_LEN_CMP_MASK;
	// 	break;
	// case PKT_TX_TCP_CKSUM:
	// 	ctx.upper_setup.tcp_fields.tucso = (uint8_t)(ipcse +
	// 			offsetof(struct rte_tcp_hdr, cksum));
	// 	cmd_len |= E1000_TXD_CMD_TCP;
	// 	cmp_mask |= TX_MACIP_LEN_CMP_MASK;
	// 	break;
	// default:
	// 	ctx.upper_setup.tcp_fields.tucso = 0;
	// }

	// ctx.cmd_and_length = rte_cpu_to_le_32(cmd_len);
	// ctx.tcp_seg_setup.data = 0;

	// *ctx_txd = ctx;

	uint32_t type_tucmd_mlhl;
	uint32_t mss_l4len_idx;
	uint32_t ctx_idx, ctx_curr;
	uint32_t vlan_macip_lens;
	union em_vlan_macip tx_offload_mask;

	// ctx_idx = ctx_curr + txq->ctx_start;
	ctx_idx = 0;

	tx_offload_mask.data = 0;
	type_tucmd_mlhl = 0;

	/* Specify which HW CTX to upload. */
	mss_l4len_idx = (ctx_idx << E1000_ADVTXD_IDX_SHIFT);

	if (ol_flags & PKT_TX_VLAN_PKT)
		tx_offload_mask.data |= TX_VLAN_CMP_MASK;

	/* check if TCP segmentation required for this packet */
	if (ol_flags & PKT_TX_TCP_SEG) {
		/* implies IP cksum in IPv4 */
		if (ol_flags & PKT_TX_IP_CKSUM)
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV4 |
				E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
		else
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV6 |
				E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;

		tx_offload_mask.data |= TX_TSO_CMP_MASK;
		mss_l4len_idx |= hdrlen.f.tso_segsz << E1000_ADVTXD_MSS_SHIFT;
		mss_l4len_idx |= hdrlen.f.l4_len << E1000_ADVTXD_L4LEN_SHIFT;
	} else { /* no TSO, check if hardware checksum is needed */
		if (ol_flags & (PKT_TX_IP_CKSUM | PKT_TX_L4_MASK))
			tx_offload_mask.data |= TX_MACIP_LEN_CMP_MASK;

		if (ol_flags & PKT_TX_IP_CKSUM)
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV4;

		switch (ol_flags & PKT_TX_L4_MASK) {
		case PKT_TX_UDP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_UDP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_udp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		case PKT_TX_TCP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_tcp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		case PKT_TX_SCTP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_SCTP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_sctp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		default:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_RSV |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			break;
		}
	}

	txq->ctx_cache.flags = ol_flags;
	txq->ctx_cache.tx_offload.data =
		tx_offload_mask.data & hdrlen.data;
	txq->ctx_cache.tx_offload_mask = tx_offload_mask;

	ctx_txd->type_tucmd_mlhl = rte_cpu_to_le_32(type_tucmd_mlhl);
	vlan_macip_lens = (uint32_t)hdrlen.data;
	ctx_txd->vlan_macip_lens = rte_cpu_to_le_32(vlan_macip_lens);
	ctx_txd->mss_l4len_idx = rte_cpu_to_le_32(mss_l4len_idx);
	ctx_txd->u.seqnum_seed = 0;

	// txq->ctx_cache.flags = flags;
	// txq->ctx_cache.cmp_mask = cmp_mask;
	// txq->ctx_cache.hdrlen = hdrlen;
}

/*
 * Populates TX context descriptor.
 */
static inline void
em_set_xmit_ctx_m2func(struct em_tx_queue* txq,
		uint64_t ol_flags,
		union em_vlan_macip hdrlen)
{
	struct e1000_adv_tx_context_desc ctx_txd;

	uint32_t type_tucmd_mlhl;
	uint32_t mss_l4len_idx;
	uint32_t ctx_idx, ctx_curr;
	uint32_t vlan_macip_lens;
	union em_vlan_macip tx_offload_mask;

	// ctx_idx = ctx_curr + txq->ctx_start;
	ctx_idx = 0;

	tx_offload_mask.data = 0;
	type_tucmd_mlhl = 0;

	/* Specify which HW CTX to upload. */
	mss_l4len_idx = (ctx_idx << E1000_ADVTXD_IDX_SHIFT);

	if (ol_flags & PKT_TX_VLAN_PKT)
		tx_offload_mask.data |= TX_VLAN_CMP_MASK;

	/* check if TCP segmentation required for this packet */
	if (ol_flags & PKT_TX_TCP_SEG) {
		/* implies IP cksum in IPv4 */
		if (ol_flags & PKT_TX_IP_CKSUM)
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV4 |
				E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
		else
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV6 |
				E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;

		tx_offload_mask.data |= TX_TSO_CMP_MASK;
		mss_l4len_idx |= hdrlen.f.tso_segsz << E1000_ADVTXD_MSS_SHIFT;
		mss_l4len_idx |= hdrlen.f.l4_len << E1000_ADVTXD_L4LEN_SHIFT;
	} else { /* no TSO, check if hardware checksum is needed */
		if (ol_flags & (PKT_TX_IP_CKSUM | PKT_TX_L4_MASK))
			tx_offload_mask.data |= TX_MACIP_LEN_CMP_MASK;

		if (ol_flags & PKT_TX_IP_CKSUM)
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV4;

		switch (ol_flags & PKT_TX_L4_MASK) {
		case PKT_TX_UDP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_UDP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_udp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		case PKT_TX_TCP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_tcp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		case PKT_TX_SCTP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_SCTP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_sctp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		default:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_RSV |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			break;
		}
	}

	txq->ctx_cache.flags = ol_flags;
	txq->ctx_cache.tx_offload.data =
		tx_offload_mask.data & hdrlen.data;
	txq->ctx_cache.tx_offload_mask = tx_offload_mask;

	vlan_macip_lens = (uint32_t)hdrlen.data;
	// Write the context descriptor to the descriptor ring
	uint64_t ctx_buffer[8];

	// Pack the first and second halves of the context descriptor
	//for CXL, place d2 part at first and d1 part at second - to match with not context case
	ctx_buffer[1] = rte_cpu_to_le_32(((uint64_t)vlan_macip_lens << 32)) | 0;
	ctx_buffer[0] = rte_cpu_to_le_32(((uint64_t)type_tucmd_mlhl << 32)) | rte_cpu_to_le_32(mss_l4len_idx);

	// Fill the remaining 48B with 0 (NULL) for padding
	for (int i = 2; i < 8; i++) {
		ctx_buffer[i] = 0;
	}

	// Send each 64-bit portion using E1000_PCI_REG_WRITE64B
	E1000_PCI_REG_WRITE64B(txq->tx_m2func_reg_addr, ctx_buffer);

}

/*
 * Populates TX context descriptor.
 */
static inline void
em_set_xmit_ctx_m2func_dta(struct em_tx_queue* txq,
		volatile struct e1000_adv_tx_context_desc *ctx_txd,
		uint64_t ol_flags,
		union em_vlan_macip hdrlen)
{
	uint32_t type_tucmd_mlhl;
	uint32_t mss_l4len_idx;
	uint32_t ctx_idx, ctx_curr;
	uint32_t vlan_macip_lens;
	union em_vlan_macip tx_offload_mask;

	// ctx_idx = ctx_curr + txq->ctx_start;
	ctx_idx = 0;

	tx_offload_mask.data = 0;
	type_tucmd_mlhl = 0;

	/* Specify which HW CTX to upload. */
	mss_l4len_idx = (ctx_idx << E1000_ADVTXD_IDX_SHIFT);

	if (ol_flags & PKT_TX_VLAN_PKT)
		tx_offload_mask.data |= TX_VLAN_CMP_MASK;

	/* check if TCP segmentation required for this packet */
	if (ol_flags & PKT_TX_TCP_SEG) {
		/* implies IP cksum in IPv4 */
		if (ol_flags & PKT_TX_IP_CKSUM)
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV4 |
				E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
		else
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV6 |
				E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;

		tx_offload_mask.data |= TX_TSO_CMP_MASK;
		mss_l4len_idx |= hdrlen.f.tso_segsz << E1000_ADVTXD_MSS_SHIFT;
		mss_l4len_idx |= hdrlen.f.l4_len << E1000_ADVTXD_L4LEN_SHIFT;
	} else { /* no TSO, check if hardware checksum is needed */
		if (ol_flags & (PKT_TX_IP_CKSUM | PKT_TX_L4_MASK))
			tx_offload_mask.data |= TX_MACIP_LEN_CMP_MASK;

		if (ol_flags & PKT_TX_IP_CKSUM)
			type_tucmd_mlhl = E1000_ADVTXD_TUCMD_IPV4;

		switch (ol_flags & PKT_TX_L4_MASK) {
		case PKT_TX_UDP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_UDP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_udp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		case PKT_TX_TCP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_TCP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_tcp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		case PKT_TX_SCTP_CKSUM:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_SCTP |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			mss_l4len_idx |= sizeof(struct rte_sctp_hdr)
				<< E1000_ADVTXD_L4LEN_SHIFT;
			break;
		default:
			type_tucmd_mlhl |= E1000_ADVTXD_TUCMD_L4T_RSV |
				E1000_ADVTXD_DTYP_CTXT | E1000_ADVTXD_DCMD_DEXT;
			break;
		}
	}

	txq->ctx_cache.flags = ol_flags;
	txq->ctx_cache.tx_offload.data =
		tx_offload_mask.data & hdrlen.data;
	txq->ctx_cache.tx_offload_mask = tx_offload_mask;

	ctx_txd->type_tucmd_mlhl = rte_cpu_to_le_32(type_tucmd_mlhl);
	vlan_macip_lens = (uint32_t)hdrlen.data;
	ctx_txd->vlan_macip_lens = rte_cpu_to_le_32(vlan_macip_lens);
	ctx_txd->mss_l4len_idx = rte_cpu_to_le_32(mss_l4len_idx);
	ctx_txd->u.seqnum_seed = 0;

	// txq->ctx_cache.flags = flags;
	// txq->ctx_cache.cmp_mask = cmp_mask;
	// txq->ctx_cache.hdrlen = hdrlen;
}

/*
 * Check which hardware context can be used. Use the existing match
 * or create a new context descriptor.
 */
static inline uint32_t
what_ctx_update(struct em_tx_queue *txq, uint64_t flags,
		union em_vlan_macip hdrlen)
{
	/* If match with the current context */
	if (likely (txq->ctx_cache.flags == flags &&
			(txq->ctx_cache.tx_offload.data ==
			(txq->ctx_cache.tx_offload_mask.data & hdrlen.data))))
			// ((txq->ctx_cache.hdrlen.data ^ hdrlen.data) &
			// txq->ctx_cache.cmp_mask) == 0))
		return EM_CTX_0;

	/* Mismatch */
	return EM_CTX_NUM;
}

/* Reset transmit descriptors after they have been used */
static inline int
em_xmit_cleanup(struct em_tx_queue *txq)
{
	struct em_tx_entry *sw_ring = (struct em_tx_entry *)txq->sw_ring;
	// volatile struct e1000_data_desc *txr = txq->tx_ring;
	volatile union e1000_adv_tx_desc *txr = txq->tx_ring;
	uint16_t last_desc_cleaned = txq->last_desc_cleaned;
	uint16_t nb_tx_desc = txq->nb_tx_desc;
	uint16_t desc_to_clean_to;
	uint16_t nb_tx_to_clean;

	/* Determine the last descriptor needing to be cleaned */
	desc_to_clean_to = (uint16_t)(last_desc_cleaned + txq->tx_rs_thresh);
	if (desc_to_clean_to >= nb_tx_desc)
		desc_to_clean_to = (uint16_t)(desc_to_clean_to - nb_tx_desc);

	/* Check to make sure the last descriptor to clean is done */
	#ifndef EM_SVE_512
	desc_to_clean_to = sw_ring[desc_to_clean_to].last_id;
	#endif
	// if (! (txr[desc_to_clean_to].upper.fields.status & E1000_TXD_STAT_DD))
	if (! (txr[desc_to_clean_to].wb.status & E1000_TXD_STAT_DD))
	{
		PMD_TX_FREE_LOG(DEBUG,
				"TX descriptor %4u is not done"
				"(port=%d queue=%d)", desc_to_clean_to,
				txq->port_id, txq->queue_id);
		/* Failed to clean any descriptors, better luck next time */
		return -(1);
	}

	/* Figure out how many descriptors will be cleaned */
	if (last_desc_cleaned > desc_to_clean_to)
		nb_tx_to_clean = (uint16_t)((nb_tx_desc - last_desc_cleaned) +
							desc_to_clean_to);
	else
		nb_tx_to_clean = (uint16_t)(desc_to_clean_to -
						last_desc_cleaned);

	PMD_TX_FREE_LOG(DEBUG,
			"Cleaning %4u TX descriptors: %4u to %4u "
			"(port=%d queue=%d)", nb_tx_to_clean,
			last_desc_cleaned, desc_to_clean_to, txq->port_id,
			txq->queue_id);

	/*
	 * The last descriptor to clean is done, so that means all the
	 * descriptors from the last descriptor that was cleaned
	 * up to the last descriptor with the RS bit set
	 * are done. Only reset the threshold descriptor.
	 */
	// txr[desc_to_clean_to].upper.fields.status = 0;
	txr[desc_to_clean_to].wb.status = 0;

	/* Update the txq to reflect the last descriptor that was cleaned */
	txq->last_desc_cleaned = desc_to_clean_to;
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + nb_tx_to_clean);

	/* No Error */
	return 0;
}


/* Reset transmit descriptors after they have been used */
static inline int
em_xmit_cleanup_m2func(struct em_tx_queue *txq)
{
	struct em_tx_entry *sw_ring = (struct em_tx_entry *)txq->sw_ring;
	volatile union e1000_adv_tx_desc *txr = txq->tx_ring; // NIC TX ring
	uint16_t last_desc_cleaned = txq->last_desc_cleaned;
	uint16_t nb_tx_desc = txq->nb_tx_desc;
	uint16_t desc_to_clean_to;
	uint16_t nb_tx_to_clean;
	uint16_t nb_tx_to_clean_goal;
	uint8_t bitmask[64];  // 512-bit (64-byte) bitmask, byte-level array
	uint64_t bitmask_len = 512; // 512-bit (64-byte) bitmask
	int bit_idx = 0;
	uint16_t desc_idx;

	/* Read the 512-bit bitmask from the NIC's device register */
    E1000_PCI_REG_READ64B(txq->tx_m2func_reg_addr, bitmask);  // Function to read 64B from NIC register

	/* Determine the last descriptor needing to be cleaned */
	desc_to_clean_to = (uint16_t)(last_desc_cleaned + txq->tx_rs_thresh);
	if (desc_to_clean_to >= nb_tx_desc)
		desc_to_clean_to = (uint16_t)(desc_to_clean_to - nb_tx_desc);

	/* Check to make sure the last descriptor to clean is done */
	#ifndef EM_SVE_512
	desc_to_clean_to = sw_ring[desc_to_clean_to].last_id;
	#endif

	/* Iterate over the bitmask to clean descriptors */
	nb_tx_to_clean = 0;
	for (desc_idx = last_desc_cleaned; desc_idx != desc_to_clean_to; desc_idx = (desc_idx + 1) % nb_tx_desc) {
        /* Check if the corresponding bit in the bitmask is set (indicating DD = 1) */
		if (bit_idx >= bitmask_len) {
			PMD_TX_FREE_LOG(ERROR,
			"At TX descriptor %4u, bit_idx is over 512 (port=%d queue=%d), bit_idx=%d. So break", desc_idx,
			txq->port_id, txq->queue_id, bit_idx);
			return -(1);
		}
		if (bitmask[bit_idx / 8] & (1ULL << (bit_idx % 8))) { // 8-bit mask
			/* Descriptor is done, reset the status */
			nb_tx_to_clean++;
			txr[desc_idx].wb.status = 0; 
			PMD_TX_FREE_LOG(WARNING,
			"TX descriptor %4u is done (port=%d queue=%d), bit_idx=%d", desc_idx,
			txq->port_id, txq->queue_id, bit_idx);
		} else {
			/* Descriptor is not done, break out of the loop */
			PMD_TX_FREE_LOG(WARNING,
			"TX descriptor %4u is not done (port=%d queue=%d), bit_idx=%d. So break", desc_idx,
			txq->port_id, txq->queue_id, bit_idx);

			break;
		}
		bit_idx++;
    }

	if (nb_tx_to_clean == 0) {
		/* Failed to clean any descriptors, better luck next time */
		PMD_TX_FREE_LOG(WARNING,
				"TX descriptor nb_tx_to_clean=%d, last_desc_cleaned=%d, desc_to_clean_to=%d, cannot clean any descriptors (port=%d queue=%d)", 
				nb_tx_to_clean, last_desc_cleaned, desc_to_clean_to, txq->port_id, txq->queue_id);
		return -(1);
	}

	/* Figure out how many descriptors will be cleaned */
	if (last_desc_cleaned > desc_to_clean_to)
		nb_tx_to_clean_goal = (uint16_t)((nb_tx_desc - last_desc_cleaned) +
							desc_to_clean_to);
	else
		nb_tx_to_clean_goal = (uint16_t)(desc_to_clean_to -
						last_desc_cleaned);

	PMD_TX_FREE_LOG(WARNING,
			"Cleaning GOAL: %4u TX descriptors: %4u to %4u, RESULTS: %4u TX descriptors: %4u to %4u "
			"(port=%d queue=%d)", nb_tx_to_clean_goal, last_desc_cleaned, desc_to_clean_to, 
			nb_tx_to_clean, last_desc_cleaned, desc_idx, txq->port_id, txq->queue_id);	

	/* Update the txq to reflect the last descriptor that was cleaned */
	txq->last_desc_cleaned = desc_idx; // start index to look for next time
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + nb_tx_to_clean);

	/* No Error */
	return 0;
}

static inline uint32_t
tx_desc_cksum_flags_to_upper(uint64_t ol_flags)
{
	static const uint32_t l4_olinfo[2] = {0, E1000_TXD_POPTS_TXSM << 8};
	static const uint32_t l3_olinfo[2] = {0, E1000_TXD_POPTS_IXSM << 8};
	uint32_t tmp;

	tmp = l4_olinfo[(ol_flags & PKT_TX_L4_MASK) != PKT_TX_L4_NO_CKSUM];
	tmp |= l3_olinfo[(ol_flags & PKT_TX_IP_CKSUM) != 0];
	return tmp;
}

static inline uint32_t
tx_desc_cksum_flags_to_olinfo(uint64_t ol_flags)
{
	static const uint32_t l4_olinfo[2] = {0, E1000_ADVTXD_POPTS_TXSM};
	static const uint32_t l3_olinfo[2] = {0, E1000_ADVTXD_POPTS_IXSM};
	uint32_t tmp;

	tmp  = l4_olinfo[(ol_flags & PKT_TX_L4_MASK)  != PKT_TX_L4_NO_CKSUM];
	tmp |= l3_olinfo[(ol_flags & PKT_TX_IP_CKSUM) != 0];
	tmp |= l4_olinfo[(ol_flags & PKT_TX_TCP_SEG) != 0];
	return tmp;
}

static inline uint32_t
tx_desc_vlan_flags_to_cmdtype(uint64_t ol_flags)
{
	uint32_t cmdtype;
	static uint32_t vlan_cmd[2] = {0, E1000_ADVTXD_DCMD_VLE};
	static uint32_t tso_cmd[2] = {0, E1000_ADVTXD_DCMD_TSE};
	cmdtype = vlan_cmd[(ol_flags & PKT_TX_VLAN_PKT) != 0];
	cmdtype |= tso_cmd[(ol_flags & PKT_TX_TCP_SEG) != 0];
	return cmdtype;
}

uint16_t
eth_em_xmit_pkts(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	struct em_tx_queue *txq;
	struct em_tx_entry *sw_ring;
	struct em_tx_entry *txe, *txn;
	volatile union e1000_adv_tx_desc *txr;
	volatile union e1000_adv_tx_desc *txd;
	struct rte_mbuf     *tx_pkt;
	struct rte_mbuf     *m_seg;
	uint64_t buf_dma_addr;
	uint32_t olinfo_status;
	uint32_t popts_spec;
	uint32_t cmd_type_len;
	uint32_t pkt_len;
	uint16_t slen;
	uint64_t ol_flags;
	uint16_t tx_id;
	uint16_t tx_last;
	uint16_t nb_tx;
	uint16_t nb_used;
	uint64_t tx_ol_req;
	uint32_t ctx;
	uint32_t new_ctx;
	union em_vlan_macip hdrlen;

	txq = tx_queue;
	sw_ring = (struct em_tx_entry *)txq->sw_ring;
	txr     = txq->tx_ring;
	tx_id   = txq->tx_tail;
	txe = &sw_ring[tx_id];

	/* Determine if the descriptor ring needs to be cleaned. */
	 if (txq->nb_tx_free < txq->tx_free_thresh)
		em_xmit_cleanup(txq);

	/* TX loop */
	for (nb_tx = 0; nb_tx < nb_pkts; nb_tx++) {
		new_ctx = 0;
		tx_pkt = *tx_pkts++;
		pkt_len = tx_pkt->pkt_len;

		RTE_MBUF_PREFETCH_TO_FREE(txe->mbuf);

		/*
		 * Determine how many (if any) context descriptors
		 * are needed for offload functionality.
		 */
		ol_flags = tx_pkt->ol_flags;

		/* If hardware offload required */
		// tx_ol_req = (ol_flags & (PKT_TX_IP_CKSUM | PKT_TX_L4_MASK));
		tx_ol_req = (ol_flags & E1000_TX_OFFLOAD_MASK);
		if (tx_ol_req) {
			hdrlen.f.vlan_tci = tx_pkt->vlan_tci;
			hdrlen.f.l2_len = tx_pkt->l2_len;
			hdrlen.f.l3_len = tx_pkt->l3_len;
			hdrlen.f.l4_len = tx_pkt->l4_len;
			hdrlen.f.tso_segsz = tx_pkt->tso_segsz;
			tx_ol_req = check_tso_para(tx_ol_req, hdrlen);
			/* If new context to be built or reuse the exist ctx. */
			ctx = what_ctx_update(txq, tx_ol_req, hdrlen);

			/* Only allocate context descriptor if required*/
			new_ctx = (ctx == EM_CTX_NUM);
		}

		/*
		 * Keep track of how many descriptors are used this loop
		 * This will always be the number of segments + the number of
		 * Context descriptors required to transmit the packet
		 */
		nb_used = (uint16_t)(tx_pkt->nb_segs + new_ctx);

		/*
		 * The number of descriptors that must be allocated for a
		 * packet is the number of segments of that packet, plus 1
		 * Context Descriptor for the hardware offload, if any.
		 * Determine the last TX descriptor to allocate in the TX ring
		 * for the packet, starting from the current position (tx_id)
		 * in the ring.
		 */
		tx_last = (uint16_t) (tx_id + nb_used - 1);

		/* Circular ring */
		if (tx_last >= txq->nb_tx_desc)
			tx_last = (uint16_t) (tx_last - txq->nb_tx_desc);

		PMD_TX_LOG(DEBUG, "port_id=%u queue_id=%u pktlen=%u"
			   " tx_first=%u tx_last=%u",
			   (unsigned) txq->port_id,
			   (unsigned) txq->queue_id,
			   (unsigned) tx_pkt->pkt_len,
			   (unsigned) tx_id,
			   (unsigned) tx_last);

		/*
		 * Make sure there are enough TX descriptors available to
		 * transmit the entire packet.
		 * nb_used better be less than or equal to txq->tx_rs_thresh
		 */
		while (unlikely (nb_used > txq->nb_tx_free)) {
			PMD_TX_FREE_LOG(DEBUG, "Not enough free TX descriptors "
					"nb_used=%4u nb_free=%4u "
					"(port=%d queue=%d)",
					nb_used, txq->nb_tx_free,
					txq->port_id, txq->queue_id);

			if (em_xmit_cleanup(txq) != 0) {
				/* Could not clean any descriptors */
				if (nb_tx == 0)
					return 0;
				goto end_of_tx;
			}
		}

		/*
		 * By now there are enough free TX descriptors to transmit
		 * the packet.
		 */

		/*
		 * Set common flags of all TX Data Descriptors.
		 *
		 * The following bits must be set in all Data Descriptors:
		 *    - E1000_TXD_DTYP_DATA
		 *    - E1000_TXD_DTYP_DEXT
		 *
		 * The following bits must be set in the first Data Descriptor
		 * and are ignored in the other ones:
		 *    - E1000_TXD_POPTS_IXSM
		 *    - E1000_TXD_POPTS_TXSM
		 *
		 * The following bits must be set in the last Data Descriptor
		 * and are ignored in the other ones:
		 *    - E1000_TXD_CMD_VLE
		 *    - E1000_TXD_CMD_IFCS
		 *
		 * The following bits must only be set in the last Data
		 * Descriptor:
		 *   - E1000_TXD_CMD_EOP
		 *
		 * The following bits can be set in any Data Descriptor, but
		 * are only set in the last Data Descriptor:
		 *   - E1000_TXD_CMD_RS
		 */
		// cmd_type_len = E1000_TXD_CMD_DEXT | E1000_TXD_DTYP_D |
		// 	E1000_TXD_CMD_IFCS;
		// popts_spec = 0;

		// /* Set VLAN Tag offload fields. */
		// if (ol_flags & PKT_TX_VLAN_PKT) {
		// 	cmd_type_len |= E1000_TXD_CMD_VLE;
		// 	popts_spec = tx_pkt->vlan_tci << E1000_TXD_VLAN_SHIFT;
		// }

		/*
		 * Set common flags of all TX Data Descriptors.
		 *
		 * The following bits must be set in all Data Descriptors:
		 *   - E1000_ADVTXD_DTYP_DATA
		 *   - E1000_ADVTXD_DCMD_DEXT
		 *
		 * The following bits must be set in the first Data Descriptor
		 * and are ignored in the other ones:
		 *   - E1000_ADVTXD_DCMD_IFCS
		 *   - E1000_ADVTXD_MAC_1588
		 *   - E1000_ADVTXD_DCMD_VLE
		 *
		 * The following bits must only be set in the last Data
		 * Descriptor:
		 *   - E1000_TXD_CMD_EOP
		 *
		 * The following bits can be set in any Data Descriptor, but
		 * are only set in the last Data Descriptor:
		 *   - E1000_TXD_CMD_RS
		 */
		cmd_type_len = E1000_ADVTXD_DTYP_DATA |
			E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT;
		if (tx_ol_req & PKT_TX_TCP_SEG)
			pkt_len -= (tx_pkt->l2_len + tx_pkt->l3_len + tx_pkt->l4_len);
		olinfo_status = (pkt_len << E1000_ADVTXD_PAYLEN_SHIFT);

		if (tx_ol_req) {
			/*
			 * Setup the TX Context Descriptor if required
			 */
			if (new_ctx) {
				// volatile struct e1000_context_desc *ctx_txd;
				volatile struct e1000_adv_tx_context_desc *ctx_txd;

				// ctx_txd = (volatile struct e1000_context_desc *)
				ctx_txd = (volatile struct e1000_adv_tx_context_desc *)
					&txr[tx_id];

				#ifndef EM_SVE_512
				txn = &sw_ring[txe->next_id];
				#endif
				RTE_MBUF_PREFETCH_TO_FREE(txn->mbuf);

				if (txe->mbuf != NULL) {
					rte_pktmbuf_free_seg(txe->mbuf);
					txe->mbuf = NULL;
				}

				em_set_xmit_ctx(txq, ctx_txd, tx_ol_req,
					hdrlen);

				#ifndef EM_SVE_512
				txe->last_id = tx_last;
				tx_id = txe->next_id;
				#endif
				txe = txn;
			}

			/*
			 * Setup the TX Data Descriptor,
			 * This path will go through
			 * whatever new/reuse the context descriptor
			 */
			cmd_type_len  |= tx_desc_vlan_flags_to_cmdtype(tx_ol_req);
			olinfo_status |= tx_desc_cksum_flags_to_olinfo(tx_ol_req);
			olinfo_status |= (ctx << E1000_ADVTXD_IDX_SHIFT);
			// popts_spec |= tx_desc_cksum_flags_to_upper(ol_flags);
		}

		m_seg = tx_pkt;
		do {
			txd = &txr[tx_id];
			#ifndef EM_SVE_512
			txn = &sw_ring[txe->next_id];
			#endif

			if (txe->mbuf != NULL)
				rte_pktmbuf_free_seg(txe->mbuf);
			txe->mbuf = m_seg;

			/*
			 * Set up Transmit Data Descriptor.
			 */
			slen = m_seg->data_len;
			buf_dma_addr = rte_mbuf_data_iova(m_seg);
			
			txd->read.buffer_addr =
				rte_cpu_to_le_64(buf_dma_addr);
			txd->read.cmd_type_len =
				rte_cpu_to_le_32(cmd_type_len | slen);
			txd->read.olinfo_status =
				rte_cpu_to_le_32(olinfo_status);

			#ifndef EM_SVE_512
			txe->last_id = tx_last;
			tx_id = txe->next_id;
			#endif
			txe = txn;
			m_seg = m_seg->next;
		} while (m_seg != NULL);

		/*
		 * The last packet data descriptor needs End Of Packet (EOP)
		 */
		txq->nb_tx_used = (uint16_t)(txq->nb_tx_used + nb_used);
		txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_used);

		/* Set RS bit only on threshold packets' last descriptor */
		if (txq->nb_tx_used >= txq->tx_rs_thresh) {
			PMD_TX_FREE_LOG(DEBUG,
					"Setting RS bit on TXD id=%4u "
					"(port=%d queue=%d)",
					tx_last, txq->port_id, txq->queue_id);

			txd->read.cmd_type_len |= rte_cpu_to_le_32(E1000_TXD_CMD_RS);

			/* Update txq RS bit counters */
			txq->nb_tx_used = 0;
		}

		txd->read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_EOP);
	}
end_of_tx:
	rte_wmb();

	/*
	 * Set the Transmit Descriptor Tail (TDT)
	 */
	PMD_TX_LOG(DEBUG, "port_id=%u queue_id=%u tx_tail=%u nb_tx=%u",
		(unsigned) txq->port_id, (unsigned) txq->queue_id,
		(unsigned) tx_id, (unsigned) nb_tx);
	E1000_PCI_REG_WRITE_RELAXED(txq->tdt_reg_addr, tx_id); // TODO - gem5, tdt_reg_addr prints log
	txq->tx_tail = tx_id;

	return nb_tx;
}

static __rte_always_inline void 
eth_em_tx_backlog_entry_sve512(struct em_vec_tx_entry *txep, 
				struct rte_mbuf **tx_pkts, uint16_t nb_pkts)
{
	int i;

	for (i = 0; i < (int)nb_pkts; ++i)
		txep[i].mbuf = tx_pkts[i];
	
	// // parallel version store using SVE
	// svuint64_t base_addr;
	// uint32_t i = 0;
	// svbool_t pg = svwhilelt_b64_u64(i, nb_pkts);

	// do {
	// 	base_addr = svld1_u64(pg, (uint64_t *)tx_pkts);
	// 	svst1_u64(pg, (uint64_t *)txep, base_addr);

	// 	i += svcntd();
	// 	tx_pkts += svcntd();
	// 	txep += svcntd();
	// 	pg = svwhilelt_b64_u64(i, nb_pkts);

	// } while (svptest_any(svptrue_b64(), pg));
}

static inline void 
eth_em_vtx1(volatile union e1000_adv_tx_desc *txdp, struct rte_mbuf *pkt, uint64_t cmd_type)
{
	uint64_t high_qw = ((uint64_t)cmd_type) | ((uint64_t)pkt->data_len);

	// In this case, just use scalar store. Because sve style have to use scatter store
	txdp->read.buffer_addr = rte_cpu_to_le_64(pkt->buf_iova + pkt->data_off);
	txdp->read.cmd_type_len = rte_cpu_to_le_32(high_qw);
	txdp->read.olinfo_status = 0; // TODO - to enable TSO, have to set paylen part of olinfo_status (46-63 bits)
}

static inline void 
eth_em_vtx(volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type)
{
	// TODO - to enable TSO, have to set paylen part of olinfo_status (46-63 bits)
	for (; nb_pkts > 3; txdp += 4, pkt += 4, nb_pkts -= 4) {
		// Utilize sve intrinsic to do the same thing as ice_vtx() that uses avx512
		// According to GPT, sve doesn't need to flip the order of the packets as in avx-512
		#if RING_NO_METADATA == 0
		uint64_t desc_values[8] = {
			pkt[0]->buf_iova + pkt[0]->data_off,
			cmd_type | ((uint64_t)pkt[0]->data_len),
			pkt[1]->buf_iova + pkt[1]->data_off,
			cmd_type | ((uint64_t)pkt[1]->data_len),
			pkt[2]->buf_iova + pkt[2]->data_off,
			cmd_type | ((uint64_t)pkt[2]->data_len),
			pkt[3]->buf_iova + pkt[3]->data_off,
			cmd_type | ((uint64_t)pkt[3]->data_len)
		};
		#elif RING_NO_METADATA == 1
		uint64_t desc_values[8] = {
			pkt[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)pkt[0]->data_len),
			pkt[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)pkt[1]->data_len),
			pkt[2]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)pkt[2]->data_len),
			pkt[3]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)pkt[3]->data_len)
		};
		#endif
		
		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(svptrue_b64(), desc_values);

		// Store desc0_3 to txdp
		svst1_u64(svptrue_b64(), (uint64_t *)txdp, desc0_3);
	}

	/* do any last ones */
	while (nb_pkts) {
		eth_em_vtx1(txdp, *pkt, cmd_type);
		txdp++, pkt++, nb_pkts--;
	}

}

#if NICMEM_MODE == 1
/**
 * NicMem version: write one 32B TX descriptor with 16B inline header.
 */
static inline void
eth_em_vtx1_nicmem(volatile union e1000_nicmem_tx_desc *txdp,
	struct rte_mbuf *pkt, uint64_t cmd_type)
{
	uint64_t high_qw = ((uint64_t)cmd_type) | ((uint64_t)pkt->data_len);

	txdp->read.buffer_addr = rte_cpu_to_le_64(pkt->buf_iova + pkt->data_off);
	txdp->read.cmd_type_len = rte_cpu_to_le_32(high_qw);
	txdp->read.olinfo_status = 0;

	/* Copy 16B packet header (2 x uint64_t) */
	const uint64_t *src = rte_pktmbuf_mtod(pkt, const uint64_t *);
	volatile uint64_t *dst = (volatile uint64_t *)txdp->read.inline_hdr;
	dst[0] = src[0];
	dst[1] = src[1];
}

/**
 * NicMem version: write multiple 32B TX descriptors with 16B inline headers.
 * 2 descriptors x 32B = 64B = one SVE 512-bit store.
 */
static inline void
eth_em_vtx_nicmem(volatile union e1000_nicmem_tx_desc *txdp,
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type)
{
	for (; nb_pkts > 1; txdp += 2, pkt += 2, nb_pkts -= 2) {
		const uint64_t *src0 = rte_pktmbuf_mtod(pkt[0], const uint64_t *);
		const uint64_t *src1 = rte_pktmbuf_mtod(pkt[1], const uint64_t *);

		uint64_t desc_values[8] = {
			pkt[0]->buf_iova + pkt[0]->data_off,
			cmd_type | ((uint64_t)pkt[0]->data_len),
			src0[0], src0[1],
			pkt[1]->buf_iova + pkt[1]->data_off,
			cmd_type | ((uint64_t)pkt[1]->data_len),
			src1[0], src1[1],
		};

		svuint64_t desc0_1 = svld1_u64(svptrue_b64(), desc_values);
		svst1_u64(svptrue_b64(), (uint64_t *)txdp, desc0_1);
	}

	/* do any last one */
	while (nb_pkts) {
		eth_em_vtx1_nicmem(txdp, *pkt, cmd_type);
		txdp++, pkt++, nb_pkts--;
	}
}
#endif /* NICMEM_MODE */

static inline void
eth_em_vtx_fuse_macswap_touch(volatile union e1000_adv_tx_desc *txdp,
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type)
{
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	struct rte_mbuf **tx_pkts = pkt; // save the original pointer

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	for (i = 0; i < nb_pkts; txdp += 4, tx_pkts += 4, i += 4) {
		// touch & macswap part
		// prefetch next 4 packets
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		// Touch data part
		struct rte_mbuf *mb0 = tx_pkts[0];
		struct rte_mbuf *mb1 = tx_pkts[1];
		struct rte_mbuf *mb2 = tx_pkts[2];
		struct rte_mbuf *mb3 = tx_pkts[3];

		uint8_t * pkt_data0 = rte_pktmbuf_mtod(mb0, uint8_t *);
		uint8_t * pkt_data1 = rte_pktmbuf_mtod(mb1, uint8_t *);
		uint8_t * pkt_data2 = rte_pktmbuf_mtod(mb2, uint8_t *);
		uint8_t * pkt_data3 = rte_pktmbuf_mtod(mb3, uint8_t *);

		uint32_t pkt_len0 = mb0->pkt_len;
		uint32_t pkt_len1 = mb1->pkt_len;
		uint32_t pkt_len2 = mb2->pkt_len;
		uint32_t pkt_len3 = mb3->pkt_len;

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

		// Macswap part
		// Load 4 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));
		svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *));
		svuint8_t data2 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb2, uint8_t *));
		svuint8_t data3 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb3, uint8_t *));

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		// Do mbuf_field_set for the swapped data
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;

		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};

		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		// Store macswapped data back to mbuf
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *), data0_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *), data1_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb2, uint8_t *), data2_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb3, uint8_t *), data3_swapped);

		// Store desc0_3 to txdp
		svst1_u64(svptrue_b64(), (uint64_t *)txdp, desc0_3);
	}

}

static inline void
eth_em_vtx1_macswap_no_write_blueflame(struct em_tx_queue *txq, uint16_t pkt_id, volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf *pkt, uint64_t cmd_type)
{
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	uint64_t DTA_JOB_SUBMIT_EVEN_OFFSET = 0;
	uint64_t DTA_JOB_SUBMIT_ODD_OFFSET = 32; // 256B / 8B

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

	uint64_t high_qw = ((uint64_t)cmd_type) | ((uint64_t)pkt->data_len);


	struct rte_mbuf *mb0 = pkt;
	svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));

	// Macswap
	svuint8_t data0_swapped = svtbl_u8(data0, idx_map);

	// Do mbuf_field_set for the swapped data
	pkt->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
	pkt->ol_flags |= 0;
	pkt->l2_len = l2_len;
	pkt->l3_len = l3_len;

	// if data_len is < 252, send descriptor + mbuf data to txq->dta_job_submit_reg_addr
	if (pkt->data_len <= 1024) {
		// if pkt_id is even, use even buffer, else use odd buffer
		volatile uint64_t *bf_ptr = dta_reg_base +
			((pkt_id & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);

		// First, write descriptor (16B) to first 64B of the buffer
		uint64_t desc_buf[8] = {0};
		desc_buf[0] = pkt->buf_iova + pkt->data_off;
		desc_buf[1] = cmd_type | ((uint64_t)pkt->data_len);
		svuint64_t desc_sve = EM_BF_DESC_VEC(pg_64, desc_buf);
		svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
		// Second, write mbuf data to the rest of the buffer
		for (uint32_t l = 0; l < ((pkt->data_len + 63) / 64); l++) {
			svuint8_t data_chunk;
			if (l == 0) {
				data_chunk = data0_swapped;
			} else {
				data_chunk = svld1_u8(pg_8, 
					rte_pktmbuf_mtod(mb0, uint8_t *) + l * 64);
			}
			svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
		}
	}
	
}

static inline void 
eth_em_vtx_macswap_no_write_blueflame(struct em_tx_queue *txq, uint16_t pkt_id, volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type)
{
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	struct rte_mbuf **tx_pkts = pkt; // save the original pointer
	uint64_t DTA_JOB_SUBMIT_EVEN_OFFSET = 0;
	uint64_t DTA_JOB_SUBMIT_ODD_OFFSET = 32; // 256B / 8B

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

	for (i = 0; i + 3 < nb_pkts; txdp += 4, tx_pkts += 4, i += 4, pkt_id += 4) {
		// touch & macswap part
		// prefetch next 4 packets
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		// Macswap part

		struct rte_mbuf *mb0 = tx_pkts[0];
		struct rte_mbuf *mb1 = tx_pkts[1];
		struct rte_mbuf *mb2 = tx_pkts[2];
		struct rte_mbuf *mb3 = tx_pkts[3];

		// Load 4 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));
		svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *));
		svuint8_t data2 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb2, uint8_t *));
		svuint8_t data3 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb3, uint8_t *));

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		// Do mbuf_field_set for the swapped data
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;

		// if data_len is < 252, send descriptor + mbuf data to txq->dta_job_submit_reg_addr
		if (tx_pkts[0]->data_len <= 1024) {
			// if pkt_id is even, use even buffer, else use odd buffer
			// each buffer size is 256B
			volatile uint64_t *bf_ptr = dta_reg_base +
				((pkt_id & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);

			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[0]->buf_iova + tx_pkts[0]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[0]->data_len);
			svuint64_t desc_sve = EM_BF_DESC_VEC(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[0]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data0_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb0, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}
		if (tx_pkts[1]->data_len <= 1024) {
			// if pkt_id is even, use odd buffer, else use even buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 1) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[1]->buf_iova + tx_pkts[1]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[1]->data_len);
			svuint64_t desc_sve = EM_BF_DESC_VEC(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[1]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data1_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb1, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}

		rte_compiler_barrier();

		if (tx_pkts[2]->data_len <= 1024) {
			// if pkt_id is even, use even buffer, else use odd buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 2) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[2]->buf_iova + tx_pkts[2]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[2]->data_len);
			svuint64_t desc_sve = EM_BF_DESC_VEC(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[2]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data2_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb2, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}

		
		if (tx_pkts[3]->data_len <= 1024) {
			// if pkt_id is even, use odd buffer, else use even buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 3) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[3]->buf_iova + tx_pkts[3]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[3]->data_len);
			svuint64_t desc_sve = EM_BF_DESC_VEC(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[3]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data3_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb3, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}
	}

	/* do any last ones */
	while (i < nb_pkts) {
		eth_em_vtx1_macswap_no_write_blueflame(txq, pkt_id, txdp, *tx_pkts, cmd_type);
		txdp++, tx_pkts++, i++, pkt_id++;
	}

}

static inline void
eth_em_vtx1_macswap_blueflame(struct em_tx_queue *txq, uint16_t pkt_id, volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf *pkt, uint64_t cmd_type)
{
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	uint64_t DTA_JOB_SUBMIT_EVEN_OFFSET = 0;
	uint64_t DTA_JOB_SUBMIT_ODD_OFFSET = 32; // 256B / 8B

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

	uint64_t high_qw = ((uint64_t)cmd_type) | ((uint64_t)pkt->data_len);


	struct rte_mbuf *mb0 = pkt;
	svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));

	// Macswap
	svuint8_t data0_swapped = svtbl_u8(data0, idx_map);

	// Do mbuf_field_set for the swapped data
	pkt->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
	pkt->ol_flags |= 0;
	pkt->l2_len = l2_len;
	pkt->l3_len = l3_len;

	// Store macswapped data back to mbuf
	svst1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *), data0_swapped);

	// In this case, just use scalar store. Because sve style have to use scatter store
	txdp->read.buffer_addr = rte_cpu_to_le_64(pkt->buf_iova + pkt->data_off);
	txdp->read.cmd_type_len = rte_cpu_to_le_32(high_qw);
	txdp->read.olinfo_status = 0; // TODO - to enable TSO, have to set paylen part of olinfo_status (46-63 bits)

	// if data_len is < 252, send descriptor + mbuf data to txq->dta_job_submit_reg_addr
	if (pkt->data_len <= 1024) {
		// if pkt_id is even, use even buffer, else use odd buffer
		volatile uint64_t *bf_ptr = dta_reg_base +
			((pkt_id & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);

		// First, write descriptor (16B) to first 64B of the buffer
		uint64_t desc_buf[8] = {0};
		desc_buf[0] = pkt->buf_iova + pkt->data_off;
		desc_buf[1] = cmd_type | ((uint64_t)pkt->data_len);
		svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
		svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
		// Second, write mbuf data to the rest of the buffer
		for (uint32_t l = 0; l < ((pkt->data_len + 63) / 64); l++) {
			svuint8_t data_chunk;
			if (l == 0) {
				data_chunk = data0_swapped;
			} else {
				data_chunk = svld1_u8(pg_8, 
					rte_pktmbuf_mtod(mb0, uint8_t *) + l * 64);
			}
			svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
		}
	}
	
}

static inline void 
eth_em_vtx_macswap_blueflame(struct em_tx_queue *txq, uint16_t pkt_id, volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type)
{
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	struct rte_mbuf **tx_pkts = pkt; // save the original pointer
	uint64_t DTA_JOB_SUBMIT_EVEN_OFFSET = 0;
	uint64_t DTA_JOB_SUBMIT_ODD_OFFSET = 32; // 256B / 8B

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

	for (i = 0; i + 3 < nb_pkts; txdp += 4, tx_pkts += 4, i += 4, pkt_id += 4) {
		// touch & macswap part
		// prefetch next 4 packets
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		// Macswap part

		struct rte_mbuf *mb0 = tx_pkts[0];
		struct rte_mbuf *mb1 = tx_pkts[1];
		struct rte_mbuf *mb2 = tx_pkts[2];
		struct rte_mbuf *mb3 = tx_pkts[3];

		// Load 4 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));
		svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *));
		svuint8_t data2 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb2, uint8_t *));
		svuint8_t data3 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb3, uint8_t *));

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		// Do mbuf_field_set for the swapped data
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;

		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};

		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		// Store macswapped data back to mbuf
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *), data0_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *), data1_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb2, uint8_t *), data2_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(mb3, uint8_t *), data3_swapped);

		// Store desc0_3 to txdp
		svst1_u64(svptrue_b64(), (uint64_t *)txdp, desc0_3);

		// if data_len is < 252, send descriptor + mbuf data to txq->dta_job_submit_reg_addr
		if (tx_pkts[0]->data_len <= 1024) {
			// if pkt_id is even, use even buffer, else use odd buffer
			// each buffer size is 256B
			volatile uint64_t *bf_ptr = dta_reg_base +
				((pkt_id & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);

			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[0]->buf_iova + tx_pkts[0]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[0]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[0]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data0_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb0, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}
		if (tx_pkts[1]->data_len <= 1024) {
			// if pkt_id is even, use odd buffer, else use even buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 1) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[1]->buf_iova + tx_pkts[1]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[1]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[1]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data1_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb1, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}

		rte_compiler_barrier();

		if (tx_pkts[2]->data_len <= 1024) {
			// if pkt_id is even, use even buffer, else use odd buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 2) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[2]->buf_iova + tx_pkts[2]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[2]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[2]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data2_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb2, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}

		
		if (tx_pkts[3]->data_len <= 1024) {
			// if pkt_id is even, use odd buffer, else use even buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 3) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[3]->buf_iova + tx_pkts[3]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[3]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[3]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk;
				if (l == 0) {
					data_chunk = data3_swapped;
				} else {
					data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb3, uint8_t *) + l * 64);
				}
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}
	}

	/* do any last ones */
	while (i < nb_pkts) {
		eth_em_vtx1_macswap_blueflame(txq, pkt_id, txdp, *tx_pkts, cmd_type);
		txdp++, tx_pkts++, i++, pkt_id++;
	}

}

static inline void
eth_em_vtx1_blueflame(struct em_tx_queue *txq, uint16_t pkt_id, volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf *pkt, uint64_t cmd_type)
{
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	uint64_t DTA_JOB_SUBMIT_EVEN_OFFSET = 0;
	uint64_t DTA_JOB_SUBMIT_ODD_OFFSET = 32; // 256B / 8B

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

	uint64_t high_qw = ((uint64_t)cmd_type) | ((uint64_t)pkt->data_len);

	struct rte_mbuf *mb0 = pkt;

	// In this case, just use scalar store. Because sve style have to use scatter store
	txdp->read.buffer_addr = rte_cpu_to_le_64(pkt->buf_iova + pkt->data_off);
	txdp->read.cmd_type_len = rte_cpu_to_le_32(high_qw);
	txdp->read.olinfo_status = 0; // TODO - to enable TSO, have to set paylen part of olinfo_status (46-63 bits)

	// if data_len is < 252, send descriptor + mbuf data to txq->dta_job_submit_reg_addr
	if (pkt->data_len <= 1024) {
		// if pkt_id is even, use even buffer, else use odd buffer
		volatile uint64_t *bf_ptr = dta_reg_base +
			((pkt_id & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);

		// First, write descriptor (16B) to first 64B of the buffer
		uint64_t desc_buf[8] = {0};
		desc_buf[0] = pkt->buf_iova + pkt->data_off;
		desc_buf[1] = cmd_type | ((uint64_t)pkt->data_len);
		svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
		svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
		// Second, write mbuf data to the rest of the buffer
		for (uint32_t l = 0; l < ((pkt->data_len + 63) / 64); l++) {
			svuint8_t data_chunk = svld1_u8(pg_8, 
					rte_pktmbuf_mtod(mb0, uint8_t *) + l * 64);
			svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
		}
	}
	
}

static inline void 
eth_em_vtx_blueflame(struct em_tx_queue *txq, uint16_t pkt_id, volatile union e1000_adv_tx_desc *txdp, 
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type)
{
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	struct rte_mbuf **tx_pkts = pkt; // save the original pointer
	uint64_t DTA_JOB_SUBMIT_EVEN_OFFSET = 0;
	uint64_t DTA_JOB_SUBMIT_ODD_OFFSET = 32; // 256B / 8B

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

	for (i = 0; i + 3 < nb_pkts; txdp += 4, tx_pkts += 4, i += 4, pkt_id += 4) {
		struct rte_mbuf *mb0 = tx_pkts[0];
		struct rte_mbuf *mb1 = tx_pkts[1];
		struct rte_mbuf *mb2 = tx_pkts[2];
		struct rte_mbuf *mb3 = tx_pkts[3];

		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};

		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		// Store desc0_3 to txdp
		svst1_u64(svptrue_b64(), (uint64_t *)txdp, desc0_3);

		// if data_len is < 252, send descriptor + mbuf data to txq->dta_job_submit_reg_addr
		if (tx_pkts[0]->data_len <= 1024) {
			// if pkt_id is even, use even buffer, else use odd buffer
			// each buffer size is 256B
			volatile uint64_t *bf_ptr = dta_reg_base +
				((pkt_id & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);

			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[0]->buf_iova + tx_pkts[0]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[0]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[0]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb0, uint8_t *) + l * 64);
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}
		if (tx_pkts[1]->data_len <= 1024) {
			// if pkt_id is even, use odd buffer, else use even buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 1) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[1]->buf_iova + tx_pkts[1]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[1]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[1]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb1, uint8_t *) + l * 64);
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}

		rte_compiler_barrier();

		if (tx_pkts[2]->data_len <= 1024) {
			// if pkt_id is even, use even buffer, else use odd buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 2) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[2]->buf_iova + tx_pkts[2]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[2]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[2]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb2, uint8_t *) + l * 64);
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}

		
		if (tx_pkts[3]->data_len <= 1024) {
			// if pkt_id is even, use odd buffer, else use even buffer
			volatile uint64_t *bf_ptr = dta_reg_base +
				(((pkt_id + 3) & 1) ? DTA_JOB_SUBMIT_ODD_OFFSET : DTA_JOB_SUBMIT_EVEN_OFFSET);
			// First, write descriptor (16B) to first 64B of the buffer
			uint64_t desc_buf[8] = {0};
			desc_buf[0] = tx_pkts[3]->buf_iova + tx_pkts[3]->data_off;
			desc_buf[1] = cmd_type | ((uint64_t)tx_pkts[3]->data_len);
			svuint64_t desc_sve = svld1_u64(pg_64, desc_buf);
			svst1_u64(pg_64, (uint64_t *)bf_ptr, desc_sve);
			// Second, write mbuf data to the rest of the buffer
			for (uint32_t l = 0; l < ((tx_pkts[3]->data_len + 63) / 64); l++) {
				svuint8_t data_chunk = svld1_u8(pg_8, 
						rte_pktmbuf_mtod(mb3, uint8_t *) + l * 64);
				svst1_u8(pg_8, (uint8_t *)(bf_ptr + 8), data_chunk);
			}
		}
	}

	/* do any last ones */
	while (i < nb_pkts) {
		eth_em_vtx1_blueflame(txq, pkt_id, txdp, *tx_pkts, cmd_type);
		txdp++, tx_pkts++, i++, pkt_id++;
	}

}

static __rte_always_inline int 
eth_em_tx_free_bufs_sve512(struct em_tx_queue *txq)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];

	/* check DD bits on threshold descriptor */
	if (!(txq->tx_ring[txq->tx_next_dd].wb.status & E1000_TXD_STAT_DD))
		return 0;
	
	n = txq->tx_rs_thresh;

	/*
	 * first buffer to free from S/W ring is at index
	 * tx_next_dd - (tx_rs_thresh - 1)
	 */
	txep = (void *)txq->sw_ring;
	txep += txq->tx_next_dd - (n - 1);

	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 31) == 0) {
		// TODO: have to check TX_OFFLOAD_MBUF_FAST_FREE is enabled or not!
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1; // Test
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id;
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 32 */
		while (copied < n) {
			// Make the sve version
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 8]);
            svuint64_t c = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 16]);
            svuint64_t d = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 24]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 16], c);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 24], d);
            copied += 32;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}

normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	/* buffers were freed, update counters */
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + txq->tx_rs_thresh);
	txq->tx_next_dd = (uint16_t)(txq->tx_next_dd + txq->tx_rs_thresh);
	if (txq->tx_next_dd >= txq->nb_tx_desc)
		txq->tx_next_dd = (uint16_t)(txq->tx_rs_thresh - 1);
	
	return txq->tx_rs_thresh;
}

#if NICMEM_MODE == 1
/**
 * NicMem version of TX free: same as eth_em_tx_free_bufs_sve512 but reads DD
 * bit from nicmem_tx_ring (32B descriptors). sw_ring mbuf freeing is identical.
 */
static __rte_always_inline int
eth_em_tx_free_bufs_sve512_nicmem(struct em_tx_queue *txq)
{
	#define EM_TX_MAX_FREE_BUF_SZ_NICMEM 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ_NICMEM];

	/* check DD bits on threshold descriptor - using nicmem_tx_ring (32B stride) */
	if (!(txq->nicmem_tx_ring[txq->tx_next_dd].wb.status & E1000_TXD_STAT_DD))
		return 0;

	n = txq->tx_rs_thresh;

	txep = (void *)txq->sw_ring;
	txep += txq->tx_next_dd - (n - 1);

	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 31) == 0) {
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1;
		#elif MICA_ENABLE == 1
		unsigned lcore = txq->queue_id;
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

		if (!cache || cache->len == 0)
			goto normal_nicmem;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done_nicmem;
		}

		uint32_t copied = 0;
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 8]);
			svuint64_t c = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 16]);
			svuint64_t d = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 24]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 16], c);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 24], d);
			copied += 32;
		}
		cache->len += n;

		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done_nicmem;
	}

normal_nicmem:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done_nicmem:
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + txq->tx_rs_thresh);
	txq->tx_next_dd = (uint16_t)(txq->tx_next_dd + txq->tx_rs_thresh);
	if (txq->tx_next_dd >= txq->nb_tx_desc)
		txq->tx_next_dd = (uint16_t)(txq->tx_rs_thresh - 1);

	return txq->tx_rs_thresh;
}
#endif /* NICMEM_MODE */

static __rte_always_inline int
eth_em_tx_free_bufs_sve512_burst16(struct em_tx_queue *txq)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];

	/* check DD bits on threshold descriptor */
	if (!(txq->tx_ring[txq->tx_next_dd].wb.status & E1000_TXD_STAT_DD))
		return 0;
	
	n = txq->tx_rs_thresh;

	/*
	 * first buffer to free from S/W ring is at index
	 * tx_next_dd - (tx_rs_thresh - 1)
	 */
	txep = (void *)txq->sw_ring;
	txep += txq->tx_next_dd - (n - 1);

	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 15) == 0) {
		// TODO: have to check TX_OFFLOAD_MBUF_FAST_FREE is enabled or not!
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1; // Test
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id;
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 16 */
		while (copied < n) {
			// Make the sve version
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 8]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
            copied += 16;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}

normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	/* buffers were freed, update counters */
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + txq->tx_rs_thresh);
	txq->tx_next_dd = (uint16_t)(txq->tx_next_dd + txq->tx_rs_thresh);
	if (txq->tx_next_dd >= txq->nb_tx_desc)
		txq->tx_next_dd = (uint16_t)(txq->tx_rs_thresh - 1);
	
	return txq->tx_rs_thresh;
}

static __rte_always_inline int 
eth_em_tx_free_bufs_sve512_burst8(struct em_tx_queue *txq)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];

	/* check DD bits on threshold descriptor */
	if (!(txq->tx_ring[txq->tx_next_dd].wb.status & E1000_TXD_STAT_DD))
		return 0;
	
	n = txq->tx_rs_thresh;

	/*
	 * first buffer to free from S/W ring is at index
	 * tx_next_dd - (tx_rs_thresh - 1)
	 */
	txep = (void *)txq->sw_ring;
	txep += txq->tx_next_dd - (n - 1);

	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 7) == 0) {
		// TODO: have to check TX_OFFLOAD_MBUF_FAST_FREE is enabled or not!
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1; // Test
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id;
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 8 */
		while (copied < n) {
			// Make the sve version
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            copied += 8;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}

normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	/* buffers were freed, update counters */
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + txq->tx_rs_thresh);
	txq->tx_next_dd = (uint16_t)(txq->tx_next_dd + txq->tx_rs_thresh);
	if (txq->tx_next_dd >= txq->nb_tx_desc)
		txq->tx_next_dd = (uint16_t)(txq->tx_rs_thresh - 1);
	
	return txq->tx_rs_thresh;
}

static inline uint16_t 
eth_em_xmit_fixed_burst_vec_sve512(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	/*Utilize ice_rxtx_vec_avx512.c file. But we will use arm sve intrinsic*/
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile union e1000_adv_tx_desc *txdp; //NIC TX ring
	struct em_vec_tx_entry *txep; //sw_ring
	uint16_t n, nb_commit, tx_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);

	/* cross rs_thresh boundary is not allowed*/
	nb_pkts = RTE_MIN(nb_pkts, txq->tx_rs_thresh);

	if (txq->nb_tx_free < txq->tx_free_thresh) {
		// burst size larger than 32
		#if DEFAULT_TX_FREE_THRESH >= 32
		eth_em_tx_free_bufs_sve512(txq);
		#endif
		#if DEFAULT_TX_FREE_THRESH == 16
		// burst size larger than 16
		eth_em_tx_free_bufs_sve512_burst16(txq);
		#endif
		#if DEFAULT_TX_FREE_THRESH == 8
		// burst size larger than 8
		eth_em_tx_free_bufs_sve512_burst8(txq);
		#endif
	}

	nb_commit = nb_pkts = (uint16_t)RTE_MIN(nb_pkts, txq->nb_tx_free);
	if (unlikely(nb_pkts == 0))
		return 0;
	
	tx_id = txq->tx_tail;
	txdp = &txq->tx_ring[tx_id];
	txep = (void *)txq->sw_ring;
	txep += tx_id;

	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_pkts);

	n = (uint16_t)(txq->nb_tx_desc - tx_id);
	if (nb_commit >= n) {
		// For the case of reaching the end of the ring
		eth_em_tx_backlog_entry_sve512(txep, tx_pkts, n);

		eth_em_vtx(txdp, tx_pkts, n - 1, cmd_type);
		tx_pkts += (n - 1);
		txdp += (n - 1);

		eth_em_vtx1(txdp, *tx_pkts++, cmd_type_rs);

		nb_commit = (uint16_t)(nb_commit - n);

		tx_id = 0;
		txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

		/* avoid reach the end of ring*/
		txdp = txq->tx_ring;
		txep = (void *)txq->sw_ring;
	}

	eth_em_tx_backlog_entry_sve512(txep, tx_pkts, nb_commit);

	eth_em_vtx(txdp, tx_pkts, nb_commit, cmd_type);

	tx_id = (uint16_t)(tx_id + nb_commit);
	if (tx_id > txq->tx_next_rs) {
		txq->tx_ring[txq->tx_next_rs].read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_RS);
		txq->tx_next_rs = (uint16_t)(txq->tx_next_rs + txq->tx_rs_thresh);
	}

	txq->tx_tail = tx_id;

	rte_wmb();

	E1000_PCI_REG_WRITE_RELAXED(txq->tdt_reg_addr, txq->tx_tail);

	// printf("[RB_TX][%u]: xmit_fixed_burst: nb_commit: %u, tx_tail: %u, nb_tx_free: %u, tx_next_rs: %u\n",
	// 	txq->queue_id, nb_commit, txq->tx_tail, txq->nb_tx_free, txq->tx_next_rs);
	// fflush(stdout);

	return nb_pkts;
}

// For vectorized transmit
uint16_t 
eth_em_xmit_pkts_vec_sve512(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	/*Utilize ice_rxtx_vec_avx512.c file. But we will use arm sve intrinsic*/
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_fixed_burst_vec_sve512(tx_queue, 
								&tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

#if NICMEM_MODE == 1
/**
 * NicMem version of fixed burst TX: uses 32B nicmem descriptors with 16B inline headers.
 */
static inline uint16_t
eth_em_xmit_fixed_burst_vec_sve512_nicmem(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile union e1000_nicmem_tx_desc *txdp;
	struct em_vec_tx_entry *txep;
	uint16_t n, nb_commit, tx_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);

	/* cross rs_thresh boundary is not allowed */
	nb_pkts = RTE_MIN(nb_pkts, txq->tx_rs_thresh);

	if (txq->nb_tx_free < txq->tx_free_thresh) {
		#if DEFAULT_TX_FREE_THRESH >= 32
		eth_em_tx_free_bufs_sve512_nicmem(txq);
		#endif
	}

	nb_commit = nb_pkts = (uint16_t)RTE_MIN(nb_pkts, txq->nb_tx_free);
	if (unlikely(nb_pkts == 0))
		return 0;

	tx_id = txq->tx_tail;
	txdp = &txq->nicmem_tx_ring[tx_id];
	txep = (void *)txq->sw_ring;
	txep += tx_id;

	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_pkts);

	n = (uint16_t)(txq->nb_tx_desc - tx_id);
	if (nb_commit >= n) {
		/* Reaching end of ring - wrap around */
		eth_em_tx_backlog_entry_sve512(txep, tx_pkts, n);

		eth_em_vtx_nicmem(txdp, tx_pkts, n - 1, cmd_type);
		tx_pkts += (n - 1);
		txdp += (n - 1);

		eth_em_vtx1_nicmem(txdp, *tx_pkts++, cmd_type_rs);

		nb_commit = (uint16_t)(nb_commit - n);

		tx_id = 0;
		txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

		/* avoid reach the end of ring */
		txdp = txq->nicmem_tx_ring;
		txep = (void *)txq->sw_ring;
	}

	eth_em_tx_backlog_entry_sve512(txep, tx_pkts, nb_commit);

	eth_em_vtx_nicmem(txdp, tx_pkts, nb_commit, cmd_type);

	tx_id = (uint16_t)(tx_id + nb_commit);
	if (tx_id > txq->tx_next_rs) {
		txq->nicmem_tx_ring[txq->tx_next_rs].read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_RS);
		txq->tx_next_rs = (uint16_t)(txq->tx_next_rs + txq->tx_rs_thresh);
	}

	txq->tx_tail = tx_id;

	rte_wmb();

	E1000_PCI_REG_WRITE_RELAXED(txq->tdt_reg_addr, txq->tx_tail);

	return nb_pkts;
}

/* NicMem vectorized transmit entry point */
uint16_t
eth_em_xmit_pkts_vec_sve512_nicmem(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_fixed_burst_vec_sve512_nicmem(tx_queue,
								&tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}
#endif /* NICMEM_MODE */

uint16_t
eth_em_xmit_pkts_m2func(void *tx_queue, struct rte_mbuf **tx_pkts,
        uint16_t nb_pkts)
{
    struct em_tx_queue *txq;
    struct em_tx_entry *sw_ring;
	struct em_tx_entry *txe, *txn;
    struct rte_mbuf     *tx_pkt;
    struct rte_mbuf     *m_seg;
    uint32_t olinfo_status;
    uint32_t cmd_type_len; 
    uint32_t pkt_len;
	uint64_t ol_flags;
	uint16_t tx_id;
	uint16_t tx_last;
	uint16_t nb_tx;
	uint16_t nb_used;
	uint64_t tx_ol_req;
	uint32_t ctx;
	uint32_t new_ctx;
	union em_vlan_macip hdrlen;
    void *seg_buf;
    int offset;
	unsigned desc_len = 8; //8B descriptor length
	unsigned flit_len = 64; //64B flit length
	unsigned payload_len_within_flit = flit_len - desc_len; //56B payload length within a 64B flit

    txq = tx_queue;
    sw_ring = (struct em_tx_entry *)txq->sw_ring; // DPDK TX ring
    tx_id = txq->tx_tail; // TX tail id
	txe = &sw_ring[tx_id]; // DPDK TX ring entry

    /* Clean up if necessary */
    if (txq->nb_tx_free < txq->tx_free_thresh)
        em_xmit_cleanup_m2func(txq);

    /* TX loop */
    for (nb_tx = 0; nb_tx < nb_pkts; nb_tx++) {
		new_ctx = 0;
        tx_pkt = *tx_pkts++;
        pkt_len = tx_pkt->pkt_len;
		
		RTE_MBUF_PREFETCH_TO_FREE(txe->mbuf);

        ol_flags = tx_pkt->ol_flags;
        tx_ol_req = (ol_flags & E1000_TX_OFFLOAD_MASK);
		if (tx_ol_req) {
			hdrlen.f.vlan_tci = tx_pkt->vlan_tci;
			hdrlen.f.l2_len = tx_pkt->l2_len;
			hdrlen.f.l3_len = tx_pkt->l3_len;
			hdrlen.f.l4_len = tx_pkt->l4_len;
			hdrlen.f.tso_segsz = tx_pkt->tso_segsz;
			tx_ol_req = check_tso_para(tx_ol_req, hdrlen);
			/* If new context to be built or reuse the exist ctx. */
			ctx = what_ctx_update(txq, tx_ol_req, hdrlen);

			/* Only allocate context descriptor if required*/
			new_ctx = (ctx == EM_CTX_NUM);
		}

		if (tx_pkt->nb_segs > 1) {
			PMD_TX_FREE_LOG(WARNING, "Scattered packets not supported");
			if (nb_tx == 0)
				return 0;
			goto end_of_tx;
		}

		nb_used = (uint16_t)(tx_pkt->nb_segs + new_ctx);
		tx_last = (uint16_t) (tx_id + nb_used - 1);

		/* Circular ring */
		if (tx_last >= txq->nb_tx_desc)
			tx_last = (uint16_t) (tx_last - txq->nb_tx_desc);
		
		PMD_TX_LOG(INFO, "port_id=%u queue_id=%u pktlen=%u"
			   " tx_first=%u tx_last=%u",
			   (unsigned) txq->port_id,
			   (unsigned) txq->queue_id,
			   (unsigned) tx_pkt->pkt_len,
			   (unsigned) tx_id,
			   (unsigned) tx_last);
		
		while (unlikely (nb_used > txq->nb_tx_free)) {
			PMD_TX_FREE_LOG(WARNING, "Not enough free TX descriptors "
					"nb_used=%4u nb_free=%4u "
					"(port=%d queue=%d)",
					nb_used, txq->nb_tx_free,
					txq->port_id, txq->queue_id);

			if (em_xmit_cleanup_m2func(txq) != 0) {
				/* Could not clean any descriptors */
				if (nb_tx == 0)
					return 0;
				goto end_of_tx;
			}
		}

		txq->nb_tx_used = (uint16_t)(txq->nb_tx_used + nb_used);
		txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_used);
        
        /* Setup descriptor fields */
        cmd_type_len = E1000_ADVTXD_DTYP_DATA |
			E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT;
		if (tx_ol_req & PKT_TX_TCP_SEG)
			pkt_len -= (tx_pkt->l2_len + tx_pkt->l3_len + tx_pkt->l4_len);
		olinfo_status = (pkt_len << E1000_ADVTXD_PAYLEN_SHIFT);

        if (tx_ol_req) {
            /*
			 * Setup the TX Context Descriptor if required
			 */
			if (new_ctx) {
				#ifndef EM_SVE_512
				txn = &sw_ring[txe->next_id];
				#endif
				RTE_MBUF_PREFETCH_TO_FREE(txn->mbuf);

				if (txe->mbuf != NULL) {
					rte_pktmbuf_free_seg(txe->mbuf);
					txe->mbuf = NULL;
				}

				em_set_xmit_ctx_m2func(txq, tx_ol_req, hdrlen);

				#ifndef EM_SVE_512
				txe->last_id = tx_last;
				tx_id = txe->next_id;
				#endif
				txe = txn;
			}

			/*
			 * Setup the TX Data Descriptor,
			 * This path will go through
			 * whatever new/reuse the context descriptor
			 */
			cmd_type_len  |= tx_desc_vlan_flags_to_cmdtype(tx_ol_req);
			olinfo_status |= tx_desc_cksum_flags_to_olinfo(tx_ol_req);
			olinfo_status |= (ctx << E1000_ADVTXD_IDX_SHIFT);
        }

        /* First 64B: Combine descriptor and first 56B of packet data */
        m_seg = tx_pkt;
		#ifndef EM_SVE_512
		txn = &sw_ring[txe->next_id]; // DPDK TX ring entry - next to txe
		#endif
		if (txe->mbuf != NULL) // DPDK TX ring entry - current
				rte_pktmbuf_free_seg(txe->mbuf);
		txe->mbuf = m_seg; // set DPDK TX ring entry - current

		/* 
		 * Set up Transmit Data Descriptor.
		 */
        uint8_t tx_buffer[64];  // Temporary buffer to hold 64B

        /* Pack descriptor (cmd_type_len + olinfo_status) into the first 8B of tx_buffer */
		if (txq->nb_tx_used >= txq->tx_rs_thresh) {
			PMD_TX_FREE_LOG(WARNING,
					"Setting RS bit on TXD id=%4u "
					"(port=%d queue=%d)",
					tx_last, txq->port_id, txq->queue_id);

			cmd_type_len |= E1000_ADVTXD_DCMD_RS;
			txq->nb_tx_used = 0;
		}
		/* without scattered packets, EOP is set */
		cmd_type_len |= E1000_ADVTXD_DCMD_EOP;
		*((uint32_t *)tx_buffer) = rte_cpu_to_le_32(cmd_type_len | m_seg->data_len); 
        *((uint32_t *)(tx_buffer + 4)) = rte_cpu_to_le_32(olinfo_status);

        /* Copy first 56B of the packet data into tx_buffer */
		seg_buf = rte_pktmbuf_mtod(m_seg, void *);
		unsigned flit_real_payload_len = payload_len_within_flit; //length to copy in the first flit
		unsigned remain_payload_len = m_seg->data_len; //remaining length to send
		void * tx_buffer_ptr = tx_buffer + desc_len; //pointer to the payload in tx_buffer

		if (m_seg->data_len > payload_len_within_flit) {
			flit_real_payload_len = payload_len_within_flit;
			remain_payload_len = m_seg->data_len - payload_len_within_flit;
		} else {
			flit_real_payload_len = m_seg->data_len;
			remain_payload_len = 0;
		}

		rte_memcpy(tx_buffer_ptr, seg_buf, (size_t) flit_real_payload_len);

		/* Send the first 64B (descriptor + packet data) */
        E1000_PCI_REG_WRITE64B(txq->tx_m2func_reg_addr, tx_buffer);

        /* Now send the rest of the packet data in 64B chunks */
		offset = flit_real_payload_len;
        while (offset < m_seg->data_len) {
			E1000_PCI_REG_WRITE64B(txq->tx_m2func_reg_addr, ((char *) seg_buf + offset));
            offset += flit_len;
        }

		#ifndef EM_SVE_512
		txe->last_id = tx_last;
		tx_id = txe->next_id;
		#endif
		txe = txn;

        /* Handle multiple segments in case of scattered packets - Not supported now!! */
        m_seg = m_seg->next;
        if (m_seg != NULL) {
			PMD_TX_FREE_LOG(WARNING, "Scattered packets not supported");
			if (nb_tx == 0)
				return 0;
			goto end_of_tx;
		}
    }
end_of_tx:
	rte_wmb();

    /* Final update of tail ID */
	PMD_TX_LOG(WARNING, "port_id=%u queue_id=%u tx_tail=%u nb_tx=%u",
		(unsigned) txq->port_id, (unsigned) txq->queue_id,
		(unsigned) tx_id, (unsigned) nb_tx);
    txq->tx_tail = tx_id;

    return nb_tx;
}

uint16_t
eth_em_xmit_pkts_m2func_dta(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	bool zero_copy = true;
	struct em_tx_queue *txq;
	txq = tx_queue;
    struct rte_mbuf     *tx_pkt;
    uint32_t olinfo_status;
    uint32_t cmd_type_len; 
    uint32_t pkt_len;
	uint64_t ol_flags;
	uint64_t tx_ol_req;
	uint32_t ctx;
	uint32_t new_ctx;
	union em_vlan_macip hdrlen;

	uint64_t descriptor_addr = 0;
	uint64_t completion_addr = 0;
	struct e1000_adv_tx_desc_m2func *descriptor_buffer;
	volatile int64_t *completion_buffer;
	uint64_t mbuf_addr_buffer[nb_pkts];
	int64_t completed_pkts = 0;

	uint16_t xmit_empty_threshold = 100;
	uint16_t xmit_empty_count = 0;

	struct e1000_adv_tx_desc_m2func txd;   

	descriptor_buffer = txq->descriptor_buffer;
	descriptor_addr = rte_cpu_to_le_64(txq->descriptor_addr);

	completion_buffer = txq->completion_buffer;
	completion_addr = rte_cpu_to_le_64(txq->completion_addr);

	if (!zero_copy) {
		// Fill descriptor and mbuf address buffers
		for (uint16_t i = 0; i < nb_pkts; i++) {
			tx_pkt = *tx_pkts++;
			// Descriptor
			pkt_len = tx_pkt->pkt_len;
			ol_flags = tx_pkt->ol_flags;
			tx_ol_req = (ol_flags & E1000_TX_OFFLOAD_MASK);
			if (tx_ol_req) {
				hdrlen.f.vlan_tci = tx_pkt->vlan_tci;
				hdrlen.f.l2_len = tx_pkt->l2_len;
				hdrlen.f.l3_len = tx_pkt->l3_len;
				hdrlen.f.l4_len = tx_pkt->l4_len;
				hdrlen.f.tso_segsz = tx_pkt->tso_segsz;
				tx_ol_req = check_tso_para(tx_ol_req, hdrlen);
				ctx = what_ctx_update(txq, tx_ol_req, hdrlen);
				new_ctx = (ctx == EM_CTX_NUM);
			}
			cmd_type_len = E1000_ADVTXD_DTYP_DATA | E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT;
			if (tx_ol_req & PKT_TX_TCP_SEG)
				pkt_len -= (tx_pkt->l2_len + tx_pkt->l3_len + tx_pkt->l4_len);
			olinfo_status = (pkt_len << E1000_ADVTXD_PAYLEN_SHIFT);
			if (tx_ol_req) {
				if (new_ctx) {
				}
				cmd_type_len  |= tx_desc_vlan_flags_to_cmdtype(tx_ol_req);
				olinfo_status |= tx_desc_cksum_flags_to_olinfo(tx_ol_req);
				olinfo_status |= (ctx << E1000_ADVTXD_IDX_SHIFT);
			}
			/* without scattered packets, EOP is set */
			cmd_type_len |= E1000_ADVTXD_DCMD_EOP;
			descriptor_buffer[i].cmd_type_len = rte_cpu_to_le_32(cmd_type_len | tx_pkt->data_len);
			descriptor_buffer[i].olinfo_status = rte_cpu_to_le_32(olinfo_status);
			
			// Mbuf address
			mbuf_addr_buffer[i] = rte_cpu_to_le_64(rte_mbuf_data_iova(tx_pkt));
			
		}

		// Submit job to DTA
		// Create a job submission packet
		uint16_t total_packets = nb_pkts;
		uint16_t packet_index = 0;
		while (total_packets > 0) {
			uint16_t current_batch_size = 0;

			if (packet_index == 0) {
				current_batch_size = total_packets > M2FUNC_DTA_TX_FIRST_FLIT_BATCH_SIZE ? M2FUNC_DTA_TX_FIRST_FLIT_BATCH_SIZE : total_packets;
			} else {
				current_batch_size = total_packets > M2FUNC_DTA_TX_REST_FLIT_BATCH_SIZE ? M2FUNC_DTA_TX_REST_FLIT_BATCH_SIZE : total_packets;
			}

			// Fill job packet
			// Packet format
			// 1. descriptor address (8B)
			// 2. completion address (8B)
			// 3. number of packets (8B)
			// ---------24 bytes metadata---------
			// 4. mbuf addresses (8B * x)

			// If packet index is 0, fill the metadata
			if (packet_index == 0) {
				txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
				// Add mbuf addresses
				memcpy(&(txq->zero_copy_job_packet[3]), mbuf_addr_buffer, current_batch_size * sizeof(uint64_t));
				
				// Submit the job to DTA
				E1000_PCI_REG_WRITE64B(txq->dta_job_submit_reg_addr, txq->zero_copy_job_packet);
			} else {
				uint64_t job_packet[M2FUNC_DTA_FLIT_ARRAY_SIZE] = {0}; // 64B job packet
				// Add mbuf addresses
				memcpy(job_packet, &mbuf_addr_buffer[M2FUNC_DTA_TX_FIRST_FLIT_BATCH_SIZE + (packet_index - 1) * M2FUNC_DTA_TX_REST_FLIT_BATCH_SIZE], current_batch_size * sizeof(uint64_t));
				// printf("DPDK[TX]: packet index[%d]\n", packet_index);
				// for (int i = 0; i < M2FUNC_DTA_FLIT_ARRAY_SIZE; i++) {
				// 	printf("DPDK[TX]: job_packet[%d]: %ld\n", i, job_packet[i]);
				// }
				// Submit the job to DTA
				E1000_PCI_REG_WRITE64B(txq->dta_job_submit_reg_addr, job_packet);
			}			

			// Update counters
			total_packets -= current_batch_size;
			packet_index++;
		}
	} else {
		// Zero-copy. So don't need to send mbuf addresses to DTA

		// Fill the descriptor buffer
		for (uint16_t i = 0; i < nb_pkts; i++) {
			tx_pkt = *tx_pkts++;
			// Descriptor
			pkt_len = tx_pkt->pkt_len;
			ol_flags = tx_pkt->ol_flags;
			tx_ol_req = (ol_flags & E1000_TX_OFFLOAD_MASK);
			if (tx_ol_req) {
				hdrlen.f.vlan_tci = tx_pkt->vlan_tci;
				hdrlen.f.l2_len = tx_pkt->l2_len;
				hdrlen.f.l3_len = tx_pkt->l3_len;
				hdrlen.f.l4_len = tx_pkt->l4_len;
				hdrlen.f.tso_segsz = tx_pkt->tso_segsz;
				tx_ol_req = check_tso_para(tx_ol_req, hdrlen);
				ctx = what_ctx_update(txq, tx_ol_req, hdrlen);
				new_ctx = (ctx == EM_CTX_NUM);
			}
			cmd_type_len = E1000_ADVTXD_DTYP_DATA | E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT;
			if (tx_ol_req & PKT_TX_TCP_SEG)
				pkt_len -= (tx_pkt->l2_len + tx_pkt->l3_len + tx_pkt->l4_len);
			olinfo_status = (pkt_len << E1000_ADVTXD_PAYLEN_SHIFT);
			if (tx_ol_req) {
				if (new_ctx) {
				}
				cmd_type_len  |= tx_desc_vlan_flags_to_cmdtype(tx_ol_req);
				olinfo_status |= tx_desc_cksum_flags_to_olinfo(tx_ol_req);
				olinfo_status |= (ctx << E1000_ADVTXD_IDX_SHIFT);
			}
			/* without scattered packets, EOP is set */
			cmd_type_len |= E1000_ADVTXD_DCMD_EOP;
			descriptor_buffer[i].cmd_type_len = rte_cpu_to_le_32(cmd_type_len | tx_pkt->data_len);
			descriptor_buffer[i].olinfo_status = rte_cpu_to_le_32(olinfo_status);
		}

		// Submit job to DTA
		// Create a job submission packet - only send descriptor addresses, completion address and number of packets
		// Set txq->zero_copy_job_packet[2] with nb_pkts
		txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
		// printf("DPDK[TX]: Submitting job to DTA\n");
		// fflush(stdout);
		// Submit the job to DTA
		E1000_PCI_REG_WRITE64B(txq->dta_job_submit_reg_addr, txq->zero_copy_job_packet);

	}

	rte_mb();

	// Poll for completion
	while (completed_pkts < (int64_t) nb_pkts) {
		completed_pkts = rte_le_to_cpu_64(*completion_buffer); //64B buffer
		if (completed_pkts == -1) {
			PMD_TX_LOG(ERR, "TX Error in DTA processing");
			return 0;
		} 
		
		if (completed_pkts == 0) {
			xmit_empty_count++;
			if (xmit_empty_count > xmit_empty_threshold) {
				PMD_TX_LOG(ERR, "TX Timeout in DTA processing");
				break;
			}
		} else {
			xmit_empty_count = 0;
		}
	}

	rte_mb();

	// printf("DPDK[TX]: Completed %ld packets\n", completed_pkts);
	// fflush(stdout);

	if (completed_pkts == 0) {
		printf("DPDK[TX]: No packets completed. So return\n");
		return 0;
	}

	// Initialize the completion buffer
	*completion_buffer = 0;

	// Free the mbufs
	for (uint16_t i = 0; i < nb_pkts; i++) {
		rte_pktmbuf_free(tx_pkts[i]);
	}

	return nb_pkts;
}

static __rte_always_inline void
eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(struct em_vec_tx_entry *txep, 
									struct rte_mbuf **tx_pkts, uint16_t nb_commit)
{
	for (uint16_t i = 0; i < nb_commit; i++) {
		txep[i].mbuf = tx_pkts[i];
	}
}

#if DTA_MACSWAP_STACK_BOUNCE == 1 && RING_POLL_FLEXIBLE == 2
#error "DTA_MACSWAP_STACK_BOUNCE 1 covers only the fixed burst (RING_POLL_FLEXIBLE 0/1)"
#endif
static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap(
		struct em_tx_queue *txq, struct rte_mbuf **tx_pkts,
		uint16_t nb_commit, uint64_t cmd_type)
{
	// send descriptor also as m2func
	// Also, do macswap at here & send the macswapped data to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	#if DTA_MACSWAP_STACK_BOUNCE == 1
	// One 64B stack buffer per packet of the 4-packet loop, reused by every iteration (4 cache lines that stay in
	// L1D). 64B-aligned so each 64B access is one cache line (no split access). Each buffer gets one 64B store and
	// one 64B load at the same address with an all-true predicate: the O3 LSQ forwards the store data to the load.
	// A load that spans several stores (e.g. desc_values below) or a masked store waits for the store to commit.
	struct em_macswap_stack_buf {
		uint8_t b[4][64];
	} __attribute__((aligned(64))) swap_buf;
	#endif

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	txq->zero_copy_job_packet[0] = 0;
	#elif RING_POLL_FLEXIBLE == 2
	txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH; // To notify DTA the tx free threshold
	#endif
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; // It means DTA should DMA start from offset 64B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; // Skip the first 64B

	#if RING_POLL_FLEXIBLE == 2
	// For flexible ring polling, only handle two packet case can happen.
	// So check nb_pkts is larger or equal to 4 (minimum vectorized burst size)
	if (nb_pkts < 4) {
		if (nb_pkts < 2) {
			// Just one packet
			// Load 1 packet's data (64B-aligned)
			svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[0], uint8_t *));
			// Macswap
			svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
			#if DTA_NO_METADATA == 0
			// Do mbuf_field_set for the swapped data
			tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[0]->ol_flags |= 0;
			tx_pkts[0]->l2_len = l2_len;
			tx_pkts[0]->l3_len = l3_len;
			// Firstly, send descriptor info to DTA
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				0, 0, 0, 0, 0, 0 // Not used
			};
			#elif DTA_NO_METADATA == 1
			// Not set mbuf field
			// Just send the data to DTA
			// Firstly, send descriptor info to DTA
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				0, 0, 0, 0, 0, 0 // Not used
			};
			#endif
			// Make desc0 (64B)
			svuint64_t desc0 = svld1_u64(pg_64, desc_values);
			// Directly store the desc0 to txq->dta_job_submit_reg_addr
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc0);

			// Store the swapped data to DTA
			svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped);
		} else {
			for (i = 0; i < nb_pkts; tx_pkts += 2, i += 2) {
				// Load 2 packets' data (64B-aligned)
				svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[0], uint8_t *));
				svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[1], uint8_t *));
				// Macswap
				svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
				svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
				#if DTA_NO_METADATA == 0
				// Do mbuf_field_set for the swapped data
				tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
				tx_pkts[0]->ol_flags |= 0;
				tx_pkts[0]->l2_len = l2_len;
				tx_pkts[0]->l3_len = l3_len;
				tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
				tx_pkts[1]->ol_flags |= 0;
				tx_pkts[1]->l2_len = l2_len;
				tx_pkts[1]->l3_len = l3_len;

				// Firstly, send descriptor info to DTA
				uint64_t desc_values[8] = {
					tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
					cmd_type | ((uint64_t)tx_pkts[0]->data_len),
					tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
					cmd_type | ((uint64_t)tx_pkts[1]->data_len),
					0, 0, 0, 0 // Not used
				};
				#elif DTA_NO_METADATA == 1
				// Not set mbuf field
				// Just send the data to DTA
				// Firstly, send descriptor info to DTA
				uint64_t desc_values[8] = {
					tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
					cmd_type | ((uint64_t)tx_pkts[0]->data_len),
					tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
					cmd_type | ((uint64_t)tx_pkts[1]->data_len),
					0, 0, 0, 0 // Not used
				};
				#endif
				// Make desc0_1 (64B)
				svuint64_t desc0_1 = svld1_u64(pg_64, desc_values);
				// Directly store the desc0_1 to txq->dta_job_submit_reg_addr
				svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc0_1);

				// Store the swapped data to DTA
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped);
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped);
			}
		}
	} else {
	#endif
	for (i = 0; i < nb_pkts; tx_pkts += 4, i += 4) {
		// macswap part
		// prefetch next 4 packets
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		// Load 4 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[0], uint8_t *));
		svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[1], uint8_t *));
		svuint8_t data2 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[2], uint8_t *));
		svuint8_t data3 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[3], uint8_t *));

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		#if DTA_NO_METADATA == 0
		// Do mbuf_field_set for the swapped data
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;
		
		
		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		#elif DTA_NO_METADATA == 1
		// Not set mbuf field
		// Just send the data to DTA

		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		#endif

		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		// Directly store the desc0_3 to txq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_3);

		#if DTA_MACSWAP_STACK_BOUNCE == 1
		// One L1D write per packet: 64B store of the macswapped data to the packet's stack buffer
		// (vnum j = byte offset j * VL = 64j: this function assumes VL = 512 bits, like its 64B loads and MMIO slots).
		// Placed after the last mbuf read of the iteration: the asm below makes swap_buf escape for GCC, so a
		// buffer store before an mbuf read would make GCC load that mbuf field again.
		svst1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 0, data0_swapped);
		svst1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 1, data1_swapped);
		svst1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 2, data2_swapped);
		svst1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 3, data3_swapped);
		// Empty asm that reads and writes swap_buf (emits no instruction): GCC keeps the stores above and the
		// loads below instead of passing the vectors in registers.
		__asm__("" : "+m"(swap_buf));
		// One L1D read per packet: 64B load from the same address, fully covered by one store (LSQ forwarding)
		data0_swapped = svld1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 0);
		data1_swapped = svld1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 1);
		data2_swapped = svld1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 2);
		data3_swapped = svld1_vnum_u8(pg_8, (uint8_t *)&swap_buf, 3);
		#endif

		// Store the swapped data to DTA
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 24), data2_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 32), data3_swapped); // 64B store
	}
	#if RING_POLL_FLEXIBLE == 2
	}
	#endif
}

static inline void 
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_pack(
		struct em_tx_queue *txq, struct rte_mbuf **tx_pkts, 
		uint16_t nb_commit, uint64_t cmd_type)
{
	// send descriptor also as m2func
	// Also, do macswap at here & send the macswapped data to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	svbool_t pg_8_16B = svwhilelt_b8(0, 16); // predicate: only 16B active
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);

	// Indesc map for macswap 16B - shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx16[16] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–15 */12,13,14,15
	};

	svuint8_t idx16_map = svld1_u8(pg_8, swap_idx16); // macswap index map for 16B

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 16; // It means DTA should DMA start from offset 16B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);
	
	dta_reg_base += 8; // Skip the first 64B

	for (i = 0; i < nb_pkts; tx_pkts += 4, i += 4) {
		// macswap part
		// prefetch next 4 packets
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		// Load 4 packets' data (16B)
		svuint8_t data0 = svld1_u8(pg_8_16B, rte_pktmbuf_mtod(tx_pkts[0], uint8_t *));
		svuint8_t data1 = svld1_u8(pg_8_16B, rte_pktmbuf_mtod(tx_pkts[1], uint8_t *));
		svuint8_t data2 = svld1_u8(pg_8_16B, rte_pktmbuf_mtod(tx_pkts[2], uint8_t *));
		svuint8_t data3 = svld1_u8(pg_8_16B, rte_pktmbuf_mtod(tx_pkts[3], uint8_t *));

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx16_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx16_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx16_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx16_map);

		// Do mbuf_field_set for the swapped data
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;

		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};

		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		// Directly store the desc0_3 to txq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_3);

		// Pack the swapped data to 64B
		uint8_t data0_3_swapped[64];
		svst1_u8(pg_8_16B, data0_3_swapped +  0, data0_swapped);
		svst1_u8(pg_8_16B, data0_3_swapped + 16, data1_swapped);
		svst1_u8(pg_8_16B, data0_3_swapped + 32, data2_swapped);
		svst1_u8(pg_8_16B, data0_3_swapped + 48, data3_swapped);

		// Load 4 packets' data (64B-aligned)
		svuint8_t combined64 = svld1_u8(pg_8, data0_3_swapped);

		// Store the swapped data (64B) to DTA
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), combined64); // 64B store

		
	}
}


static inline void 
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch(
		struct em_tx_queue *txq, struct rte_mbuf **tx_pkts, 
		uint16_t nb_commit, uint64_t cmd_type)
{
	// send descriptor also as m2func
	// Also, do touch & macswap at here & send the macswapped data & increased data to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);

	#if DTA_TOUCH_COMPARE_ENABLE == 1
	volatile uint64_t matched_count = 0;
	const uint64_t target_value = 0x12345678; // Example target value for comparison
	svuint64_t target_sv = svdup_u64(target_value);
	svbool_t pg = svptrue_b64();
	#endif

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	txq->zero_copy_job_packet[0] = 0;
	#elif RING_POLL_FLEXIBLE == 2
	txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH; // To notify DTA the tx free threshold
	#endif
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; // It means DTA should DMA start from offset 64B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);
	
	dta_reg_base += 8; // Skip the first 64B
	#if RING_POLL_FLEXIBLE == 2
	if (nb_pkts < 4) {
		if (nb_pkts < 2) {
			// Just one packet
			// Touch data part
			struct rte_mbuf *mb0 = tx_pkts[0];
			uint8_t * pkt_data0 = rte_pktmbuf_mtod(mb0, uint8_t *);
			uint32_t pkt_len0 = mb0->pkt_len;
			#if DTA_TOUCH_COMPARE_ENABLE == 0
			for (uint32_t l = 0; l < ((pkt_len0 + 63) / 64); l++) {
				volatile uint32_t d = *(uint32_t *)(pkt_data0 + l * 64);
				(void)d; // Prevent unused variable warning
			}
			#elif DTA_TOUCH_COMPARE_ENABLE == 1
			uint64_t matched_count_0 = 0;
			// Touch and compare
			for (uint32_t l = 0; l < ((pkt_len0 + 63) / 64); l++) {
				svuint64_t data_sv = svld1(pg, (const uint64_t *)(pkt_data0 + l * 64));
				svbool_t match_pg = svcmpeq_u64(pg, data_sv, target_sv);
				matched_count_0 += svcntp_b64(pg, match_pg);
			}
			matched_count += matched_count_0;
			#endif

			// Macswap part
			// Load 1 packet's data (64B-aligned)
			svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));

			// Macswap
			svuint8_t data0_swapped = svtbl_u8(data0, idx_map);

			// Do mbuf field_set for the swapped data
			tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[0]->ol_flags |= 0;
			tx_pkts[0]->l2_len = l2_len;
			tx_pkts[0]->l3_len = l3_len;

			// Firstly, send descriptor info to DTA
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				0, 0, 0, 0, 0, 0 // Not used
			};
			// Make desc0 (64B)
			svuint64_t desc0 = svld1_u64(pg_64, desc_values);
			// Directly store the desc0_3 to txq->dta_job_submit_reg_addr
			volatile uint64_t *dta_reg_ptr = dta_reg_base;
			svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0);
			// Store the swapped data to DTA
			svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
			
		} else {
			for (i = 0; i < nb_pkts; tx_pkts += 2, i += 2) {
				// Touch data part
				struct rte_mbuf *mb0 = tx_pkts[0];
				struct rte_mbuf *mb1 = tx_pkts[1];

				uint8_t * pkt_data0 = rte_pktmbuf_mtod(mb0, uint8_t *);
				uint8_t * pkt_data1 = rte_pktmbuf_mtod(mb1, uint8_t *);

				uint32_t pkt_len0 = mb0->pkt_len;
				uint32_t pkt_len1 = mb1->pkt_len;

				#if DTA_TOUCH_COMPARE_ENABLE == 0
				for (uint32_t l = 0; l < ((pkt_len0 + 63) / 64); l++) {
					volatile uint32_t d = *(uint32_t *)(pkt_data0 + l * 64);
					(void)d; // Prevent unused variable warning
				}
				for (uint32_t l = 0; l < ((pkt_len1 + 63) / 64); l++) {
					volatile uint32_t d = *(uint32_t *)(pkt_data1 + l * 64);
					(void)d; // Prevent unused variable warning
				}
				#elif DTA_TOUCH_COMPARE_ENABLE == 1
				uint64_t matched_count_0 = 0;
				uint64_t matched_count_1 = 0;
				// Touch and compare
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
				matched_count += matched_count_0 + matched_count_1;
				#endif
				// Macswap part
				// Load 2 packets' data (64B-aligned)
				svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));
				svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *));
				// Macswap
				svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
				svuint8_t data1_swapped = svtbl_u8(data1, idx_map);

				#if DTA_NO_METADATA == 0
				// Do mbuf field_set for the swapped data
				tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
				tx_pkts[0]->ol_flags |= 0;
				tx_pkts[0]->l2_len = l2_len;
				tx_pkts[0]->l3_len = l3_len;
				tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
				tx_pkts[1]->ol_flags |= 0;
				tx_pkts[1]->l2_len = l2_len;
				tx_pkts[1]->l3_len = l3_len;

				// Firstly, send descriptor info to DTA
				uint64_t desc_values[8] = {
					tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
					cmd_type | ((uint64_t)tx_pkts[0]->data_len),
					tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
					cmd_type | ((uint64_t)tx_pkts[1]->data_len),
					0, 0, 0, 0 // Not used
				};
				#elif DTA_NO_METADATA == 1
				// Not set mbuf field
				// Just send the data to DTA
				// Firstly, send descriptor info to DTA
				uint64_t desc_values[8] = {
					tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
					cmd_type | ((uint64_t)tx_pkts[0]->data_len),
					tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
					cmd_type | ((uint64_t)tx_pkts[1]->data_len),
					0, 0, 0, 0 // Not used
				};
				#endif
				// Make desc0_1 (64B)
				svuint64_t desc0_1 = svld1_u64(pg_64, desc_values);
				// Directly store the desc0_1 to txq->dta_job_submit_reg_addr
				volatile uint64_t *dta_reg_ptr = dta_reg_base;
				svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_1);

				// Store the swapped data to DTA
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped); // 64B store
			}
		}
	} else {
	#endif
	for (i = 0; i < nb_pkts; tx_pkts += 4, i += 4) {
		// touch & macswap part
		// prefetch next 4 packets
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		// Touch data part
		struct rte_mbuf *mb0 = tx_pkts[0];
		struct rte_mbuf *mb1 = tx_pkts[1];
		struct rte_mbuf *mb2 = tx_pkts[2];
		struct rte_mbuf *mb3 = tx_pkts[3];

		uint8_t * pkt_data0 = rte_pktmbuf_mtod(mb0, uint8_t *);
		uint8_t * pkt_data1 = rte_pktmbuf_mtod(mb1, uint8_t *);
		uint8_t * pkt_data2 = rte_pktmbuf_mtod(mb2, uint8_t *);
		uint8_t * pkt_data3 = rte_pktmbuf_mtod(mb3, uint8_t *);

		uint32_t pkt_len0 = mb0->pkt_len;
		uint32_t pkt_len1 = mb1->pkt_len;
		uint32_t pkt_len2 = mb2->pkt_len;
		uint32_t pkt_len3 = mb3->pkt_len;

		#if DTA_TOUCH_COMPARE_ENABLE == 0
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
		#elif DTA_TOUCH_COMPARE_ENABLE == 1
		uint64_t matched_count_0 = 0;
		uint64_t matched_count_1 = 0;
		uint64_t matched_count_2 = 0;
		uint64_t matched_count_3 = 0;
		// Touch and compare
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

		// Macswap part
		// Load 4 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb0, uint8_t *));
		svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb1, uint8_t *));
		svuint8_t data2 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb2, uint8_t *));
		svuint8_t data3 = svld1_u8(pg_8, rte_pktmbuf_mtod(mb3, uint8_t *));

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		#if DTA_NO_METADATA == 0
		// Do mbuf_field_set for the swapped data
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;
		
		
		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		#elif DTA_NO_METADATA == 1
		// Not set mbuf field
		// Just send the data to DTA
		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		#endif

		// Make desc0_3 (64B)
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		// Directly store the desc0_3 to txq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_3);

		// Store the swapped data to DTA
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 24), data2_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 32), data3_swapped); // 64B store
	}
	#if RING_POLL_FLEXIBLE == 2
	}
	#endif
}


static inline void 
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous(
		struct em_tx_queue *txq, void **tx_pkts, struct rte_mbuf *metadata,
		uint16_t nb_commit, uint64_t cmd_type)
{
	// send descriptor also as m2func
	// Also, do macswap at here & send the macswapped data to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	struct rte_mbuf *meta_ring_ptr = metadata;
	// To check meta_ring_ptr, print the address
	// printf("[DTA_TX] meta_ring_ptr[0]: %p, meta_ring_ptr[1]: %p\n",
	// 	meta_ring_ptr, meta_ring_ptr + 1);
	// fflush(stdout);

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; // It means DTA should DMA start from offset 64B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; // Skip the first 64B

	for (i = 0; i < nb_pkts; tx_pkts += 8, meta_ring_ptr += 8, i += 8) {
		// macswap part
		// prefetch next 8 packets
		if (i + 8 < nb_pkts) {
			rte_prefetch0(tx_pkts[8]);
			rte_prefetch0(tx_pkts[9]);
			rte_prefetch0(tx_pkts[10]);
			rte_prefetch0(tx_pkts[11]);
			rte_prefetch0(tx_pkts[12]);
			rte_prefetch0(tx_pkts[13]);
			rte_prefetch0(tx_pkts[14]);
			rte_prefetch0(tx_pkts[15]);
		}

		// Load 8 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, (uint8_t *)tx_pkts[0]);
		svuint8_t data1 = svld1_u8(pg_8, (uint8_t *)tx_pkts[1]);
		svuint8_t data2 = svld1_u8(pg_8, (uint8_t *)tx_pkts[2]);
		svuint8_t data3 = svld1_u8(pg_8, (uint8_t *)tx_pkts[3]);
		svuint8_t data4 = svld1_u8(pg_8, (uint8_t *)tx_pkts[4]);
		svuint8_t data5 = svld1_u8(pg_8, (uint8_t *)tx_pkts[5]);
		svuint8_t data6 = svld1_u8(pg_8, (uint8_t *)tx_pkts[6]);
		svuint8_t data7 = svld1_u8(pg_8, (uint8_t *)tx_pkts[7]);

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);
		svuint8_t data4_swapped = svtbl_u8(data4, idx_map);
		svuint8_t data5_swapped = svtbl_u8(data5, idx_map);
		svuint8_t data6_swapped = svtbl_u8(data6, idx_map);
		svuint8_t data7_swapped = svtbl_u8(data7, idx_map);

		// Do mbuf_field_set for the swapped data - for this, we have to pass mbuf meta_ring_ptr pointer
		meta_ring_ptr[0].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[0].ol_flags |= 0;
		meta_ring_ptr[0].l2_len = l2_len;
		meta_ring_ptr[0].l3_len = l3_len;
		meta_ring_ptr[1].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[1].ol_flags |= 0;
		meta_ring_ptr[1].l2_len = l2_len;
		meta_ring_ptr[1].l3_len = l3_len;
		meta_ring_ptr[2].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[2].ol_flags |= 0;
		meta_ring_ptr[2].l2_len = l2_len;
		meta_ring_ptr[2].l3_len = l3_len;
		meta_ring_ptr[3].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[3].ol_flags |= 0;
		meta_ring_ptr[3].l2_len = l2_len;
		meta_ring_ptr[3].l3_len = l3_len;
		meta_ring_ptr[4].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[4].ol_flags |= 0;
		meta_ring_ptr[4].l2_len = l2_len;
		meta_ring_ptr[4].l3_len = l3_len;
		meta_ring_ptr[5].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[5].ol_flags |= 0;
		meta_ring_ptr[5].l2_len = l2_len;
		meta_ring_ptr[5].l3_len = l3_len;
		meta_ring_ptr[6].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[6].ol_flags |= 0;
		meta_ring_ptr[6].l2_len = l2_len;
		meta_ring_ptr[6].l3_len = l3_len;
		meta_ring_ptr[7].ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		meta_ring_ptr[7].ol_flags |= 0;
		meta_ring_ptr[7].l2_len = l2_len;
		meta_ring_ptr[7].l3_len = l3_len;


		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			cmd_type | ((uint64_t)meta_ring_ptr[0].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[1].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[2].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[3].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[4].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[5].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[6].data_len),
			cmd_type | ((uint64_t)meta_ring_ptr[7].data_len)
		};
		// Make desc0_7 (64B)
		svuint64_t desc0_7 = svld1_u64(pg_64, desc_values);
		// Directly store the desc0_7 to txq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_7);

		// Store the swapped data to DTA
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 24), data2_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 32), data3_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 40), data4_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 48), data5_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 56), data6_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 64), data7_swapped); // 64B store
		// Have to check address range
	}
}

static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta(
		struct em_tx_queue *txq, void **tx_pkts, uint64_t pkt_len,
		uint16_t nb_commit, uint64_t cmd_type)
{
	// Send only pkt_len as m2func (Not using metadata)
	// Also, do macswap at here & send the macswapped data to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; // It means DTA should DMA start from offset 64B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; // Skip the first 64B

	for (i = 0; i < nb_pkts; tx_pkts += 8, i += 8) {
		// macswap part
		// prefetch next 8 packets
		if (i + 8 < nb_pkts) {
			rte_prefetch0(tx_pkts[8]);
			rte_prefetch0(tx_pkts[9]);
			rte_prefetch0(tx_pkts[10]);
			rte_prefetch0(tx_pkts[11]);
			rte_prefetch0(tx_pkts[12]);
			rte_prefetch0(tx_pkts[13]);
			rte_prefetch0(tx_pkts[14]);
			rte_prefetch0(tx_pkts[15]);
		}

		// Load 8 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, (uint8_t *)tx_pkts[0]);
		svuint8_t data1 = svld1_u8(pg_8, (uint8_t *)tx_pkts[1]);
		svuint8_t data2 = svld1_u8(pg_8, (uint8_t *)tx_pkts[2]);
		svuint8_t data3 = svld1_u8(pg_8, (uint8_t *)tx_pkts[3]);
		svuint8_t data4 = svld1_u8(pg_8, (uint8_t *)tx_pkts[4]);
		svuint8_t data5 = svld1_u8(pg_8, (uint8_t *)tx_pkts[5]);
		svuint8_t data6 = svld1_u8(pg_8, (uint8_t *)tx_pkts[6]);
		svuint8_t data7 = svld1_u8(pg_8, (uint8_t *)tx_pkts[7]);

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);
		svuint8_t data4_swapped = svtbl_u8(data4, idx_map);
		svuint8_t data5_swapped = svtbl_u8(data5, idx_map);
		svuint8_t data6_swapped = svtbl_u8(data6, idx_map);
		svuint8_t data7_swapped = svtbl_u8(data7, idx_map);

		// Firstly, send descriptor info to DTA
		uint64_t desc_values[8] = {
			cmd_type | pkt_len,
			cmd_type | pkt_len,
			cmd_type | pkt_len,
			cmd_type | pkt_len,
			cmd_type | pkt_len,
			cmd_type | pkt_len,
			cmd_type | pkt_len,
			cmd_type | pkt_len
		};
		// Make desc0_7 (64B)
		svuint64_t desc0_7 = svld1_u64(pg_64, desc_values);
		// Directly store the desc0_7 to txq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_7);

		// Store the swapped data to DTA
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 24), data2_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 32), data3_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 40), data4_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 48), data5_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 56), data6_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 64), data7_swapped); // 64B store
		// Have to check address range
	}
}

static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta_pktlen(
		struct em_tx_queue *txq, void **tx_pkts, uint64_t* pktlen_ptr,
		uint16_t nb_commit, uint64_t cmd_type)
{
	// Send only pkt_len as m2func (Not using metadata)
	// Also, do macswap at here & send the macswapped data to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; // It means DTA should DMA start from offset 64B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; // Skip the first 64B

	for (i = 0; i < nb_pkts; tx_pkts += 8, i += 8) {
		// macswap part
		// prefetch next 8 packets
		if (i + 8 < nb_pkts) {
			rte_prefetch0(tx_pkts[8]);
			rte_prefetch0(tx_pkts[9]);
			rte_prefetch0(tx_pkts[10]);
			rte_prefetch0(tx_pkts[11]);
			rte_prefetch0(tx_pkts[12]);
			rte_prefetch0(tx_pkts[13]);
			rte_prefetch0(tx_pkts[14]);
			rte_prefetch0(tx_pkts[15]);
		}

		// Load 8 packets' data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, (uint8_t *)tx_pkts[0]);
		svuint8_t data1 = svld1_u8(pg_8, (uint8_t *)tx_pkts[1]);
		svuint8_t data2 = svld1_u8(pg_8, (uint8_t *)tx_pkts[2]);
		svuint8_t data3 = svld1_u8(pg_8, (uint8_t *)tx_pkts[3]);
		svuint8_t data4 = svld1_u8(pg_8, (uint8_t *)tx_pkts[4]);
		svuint8_t data5 = svld1_u8(pg_8, (uint8_t *)tx_pkts[5]);
		svuint8_t data6 = svld1_u8(pg_8, (uint8_t *)tx_pkts[6]);
		svuint8_t data7 = svld1_u8(pg_8, (uint8_t *)tx_pkts[7]);

		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);
		svuint8_t data4_swapped = svtbl_u8(data4, idx_map);
		svuint8_t data5_swapped = svtbl_u8(data5, idx_map);
		svuint8_t data6_swapped = svtbl_u8(data6, idx_map);
		svuint8_t data7_swapped = svtbl_u8(data7, idx_map);

		// Firstly, send descriptor info to DTA - get pkt_len from pktlen_ptr
		svuint64_t pkt_len_vec = svld1_u64(pg_64, pktlen_ptr + i);
		svuint64_t desc_value_vec = svorr_u64_x(pg_64,
			svdup_u64(cmd_type), pkt_len_vec); // cmd_type | pkt_len
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc_value_vec);

		// Store the swapped data to DTA
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 24), data2_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 32), data3_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 40), data4_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 48), data5_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 56), data6_swapped); // 64B store
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 64), data7_swapped); // 64B store
		// Have to check address range
	}
}

static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta_pktlen_copy(
		struct em_tx_queue *txq, void **tx_pkts, uint64_t* pktlen_ptr,
		uint16_t nb_commit, uint64_t cmd_type)
{
	// This version send whole tx_pkts data to DTA through m2func
	// Send one pkt data at one loop
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	#if DEFAULT_TX_RS_THRESH == 64
	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	// tx_comp_id is for burst size 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	// tx_comp_id is for burst size 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	// tx_comp_id is for burst size 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif
	#if DEFAULT_TX_RS_THRESH == 4
	// tx_comp_id is for burst size 4
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 2);
	#endif
	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; // It means DTA should DMA start from offset 64B
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; // Skip the first 64B

	for (i = 0; i < nb_pkts; tx_pkts += 1, i += 1) {
		// macswap part
		// Prefetch next packet
		if (i + 1 < nb_pkts) {
			rte_prefetch0(tx_pkts[1]);
		}
		// Load 1 packet's data (64B-aligned)
		svuint8_t data0 = svld1_u8(pg_8, (uint8_t *)tx_pkts[0]);
		// Macswap
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		// Firstly, send descriptor info to DTA - get pkt_len from pktlen_ptr
		uint64_t pkt_len = pktlen_ptr[i];
		svuint64_t desc_value_vec = svorr_u64_x(pg_64,
			svdup_u64(cmd_type), svdup_u64(pkt_len)); // cmd_type | pkt_len - 64B, 8B each & now, all have same desc. DTA just use the first one only.
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc_value_vec);

		// Send the swapped data & original to DTA
		for (uint64_t l = 0; l < ((pkt_len + 63) / 64); l++) {
			if (l == 0) {
				// Send swapped data
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped); // 64B store
			} else {
				// Send original data - load 64B data & store to DTA
				svuint64_t orig_data = svld1_u64(pg_64, (uint64_t *)((uint8_t *)tx_pkts[0] + (l * 64)));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), orig_data); // 64B store
			}
		}
	}
}

static __rte_always_inline int 
eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(struct em_tx_queue *txq, int64_t completed_pkts)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];
	
	n = completed_pkts;

	// first buffer to free from SW ring is at index nb_dta_tx_comp_ring_tail << 6 if BURST_SIZE=64
	// Because each completion index is for 1 burst
	txep = (void *)txq->sw_ring;
	#if DEFAULT_TX_FREE_THRESH == 64
	txep += (txq->nb_dta_tx_comp_ring_tail << 6);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 32
	txep += (txq->nb_dta_tx_comp_ring_tail << 5);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 16
	txep += (txq->nb_dta_tx_comp_ring_tail << 4);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 8
	txep += (txq->nb_dta_tx_comp_ring_tail << 3);
	#endif

	// printf("DPDK[TX]_Multi_Comp_Free_Bufs, Free starting from sw_ring[%lu], nb_dta_tx_comp_ring_tail: %u\n",
	// 	(txq->nb_dta_tx_comp_ring_tail << 6), txq->nb_dta_tx_comp_ring_tail);
	// fflush(stdout);
	
	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 31) == 0) {
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1; // Test
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id; // For MICA
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 32 */
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 8]);
            svuint64_t c = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 16]);
            svuint64_t d = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 24]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 16], c);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 24], d);
            copied += 32;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}
	
normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	// Update tail & free count
	txq->nb_dta_tx_comp_ring_tail += 1;
	if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
		txq->nb_dta_tx_comp_ring_tail = 0;
	} 
	txq->nb_dta_tx_ring_free -= completed_pkts;

	// printf("DPDK[TX]_Multi_Comp_Free_Bufs After free mbufs. Updated nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, completed_pkts: %ld\n",
	// 	txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, completed_pkts);
	// fflush(stdout);
	return completed_pkts;
}

static __rte_always_inline int 
eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(struct em_tx_queue *txq, int64_t completed_pkts)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];
	
	n = completed_pkts;

	// first buffer to free from SW ring is at index nb_dta_tx_comp_ring_tail << 6 if BURST_SIZE=64
	// Because each completion index is for 1 burst
	txep = (void *)txq->sw_ring;
	#if DEFAULT_TX_FREE_THRESH == 64
	txep += (txq->nb_dta_tx_comp_ring_tail << 6);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 32
	txep += (txq->nb_dta_tx_comp_ring_tail << 5);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 16
	txep += (txq->nb_dta_tx_comp_ring_tail << 4);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 8
	txep += (txq->nb_dta_tx_comp_ring_tail << 3);
	#endif

	// printf("DPDK[TX]_Multi_Comp_Free_Bufs, starting from sw_ring[%lu], nb_dta_tx_comp_ring_tail: %u\n",
	// 	(txq->nb_dta_tx_comp_ring_tail << 6), txq->nb_dta_tx_comp_ring_tail);
	// fflush(stdout);
	
	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 15) == 0) {
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1;
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id; // For MICA
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 16 */
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 8]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
            copied += 16;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}
	
normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	// Update tail & free count
	txq->nb_dta_tx_comp_ring_tail += 1;
	if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
		txq->nb_dta_tx_comp_ring_tail = 0;
	} 
	txq->nb_dta_tx_ring_free -= completed_pkts;
	return completed_pkts;
}

static __rte_always_inline int 
eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(struct em_tx_queue *txq, int64_t completed_pkts)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];
	
	n = completed_pkts;

	// first buffer to free from SW ring is at index nb_dta_tx_comp_ring_tail << 6 if BURST_SIZE=64
	// Because each completion index is for 1 burst
	txep = (void *)txq->sw_ring;
	#if DEFAULT_TX_FREE_THRESH == 64
	txep += (txq->nb_dta_tx_comp_ring_tail << 6);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 32
	txep += (txq->nb_dta_tx_comp_ring_tail << 5);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 16
	txep += (txq->nb_dta_tx_comp_ring_tail << 4);
	#endif
	#if DEFAULT_TX_FREE_THRESH == 8
	txep += (txq->nb_dta_tx_comp_ring_tail << 3);
	#endif

	// printf("DPDK[TX]_Multi_Comp_Free_Bufs, starting from sw_ring[%lu], nb_dta_tx_comp_ring_tail: %u\n",
	// 	(txq->nb_dta_tx_comp_ring_tail << 6), txq->nb_dta_tx_comp_ring_tail);
	// fflush(stdout);
	
	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 7) == 0) {
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1;
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id; // For MICA
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 8 */
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            copied += 8;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}
	
normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	// Update tail & free count
	txq->nb_dta_tx_comp_ring_tail += 1;
	if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
		txq->nb_dta_tx_comp_ring_tail = 0;
	} 
	txq->nb_dta_tx_ring_free -= completed_pkts;
	return completed_pkts;
}

#if DEFAULT_TX_FREE_THRESH == 4
// BURST=4: REARM(4) < SVE width(8). Scalar free of exactly `completed_pkts`
// (==4) mbufs (mirrors the burst8 scalar 'normal:' path). Each completion entry covers
// DEFAULT_TX_FREE_THRESH(=4) descriptors, so the SW-ring base index is comp_ring_tail<<2.
// Gated so >=8 builds never see it (byte-identical).
static inline uint16_t
eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst4(struct em_tx_queue *txq, int64_t completed_pkts)
{
	struct em_vec_tx_entry *txep;
	uint32_t n, i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];

	n = completed_pkts;
	txep = (void *)txq->sw_ring;
	txep += (txq->nb_dta_tx_comp_ring_tail << 2); // 4 descriptors per completion entry

	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool, (void *)free, nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

	txq->nb_dta_tx_comp_ring_tail += 1;
	if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
		txq->nb_dta_tx_comp_ring_tail = 0;
	}
	txq->nb_dta_tx_ring_free -= completed_pkts;
	return completed_pkts;
}
#endif

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep; //sw_ring
	volatile struct tx_completion_info_entry *tx_comp_info_ptr; // completion ring
	uint16_t n, nb_commit, tx_comp_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);
	
	nb_commit = 0;

	// Send job to DTA
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((txq->nb_dta_tx_ring_free + nb_pkts) <= DTA_RING_NUM_DESC)) {
	#endif
		// Send only if there is free space in the sw_ring
		// Store tx_pkts's mbuf pointers in sw_ring
		nb_commit = nb_pkts;
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;

		// Store tx_pkts's mbuf pointers in txq->tx_bufs or txq->tx_bufs2
		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		#if DTA_MACSWAP_PACK_ENABLE == 0
			#if DTA_TOUCH_ENABLE == 0
			// Send Descriptor & macswapped data to DTA using m2func write
			eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap(
				txq, tx_pkts, nb_commit, cmd_type);
			#elif DTA_TOUCH_ENABLE == 1
			eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch(
				txq, tx_pkts, nb_commit, cmd_type);
			#endif
		#elif DTA_MACSWAP_PACK_ENABLE == 1
			eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_pack(
				txq, tx_pkts, nb_commit, cmd_type);
		#endif
		
		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		// if (txq->nb_dta_tx_ring_head >= DTA_RING_NUM_DESC) {
		// 	txq->nb_dta_tx_ring_head = 0;
		// }
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1); // Wrap around
		txq->nb_dta_tx_ring_free += nb_commit;

		// printf("DPDK[TX][%u]_Multi_Comp: After send new TX job with nb_commit: %u. Updated nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u\n", txq->queue_id,
		// 	txq->nb_dta_tx_ring_head, nb_commit, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free);
		// fflush(stdout);
	} else {
		// printf("DPDK[TX][%u]_Multi_Comp: Not enough free space in sw_ring. nb_dta_tx_ring_free: %u, DTA_RING_NUM_DESC: %u,  wanted nb_commit: %u, nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u\n", 
		// 	txq->queue_id, txq->nb_dta_tx_ring_free, DTA_RING_NUM_DESC, nb_pkts, txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail);
		// fflush(stdout);
	}

	// Poll the completion ring & free mbuf
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		// Polling the completion ring's tail
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			// Can free mbufs
			#if DEFAULT_TX_FREE_THRESH >= 32
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 16
			// Burst larger than 16
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 8
			// Burst larger than 8
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 4
			// BURST=4 (REARM(4) < SVE width): scalar free of 4 mbufs
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst4(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			// Initialize the completion buffer
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	// printf("DPDK[TX][%u]_Multi_Comp: nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_commit: %u\n", txq->queue_id,
	// 	txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, nb_commit);
	// fflush(stdout);

	return nb_commit;

}

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous(void *tx_queue, void *rx_queue, void **tx_pkts,
		struct rte_mbuf *metadata_ptr,
        uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_rx_queue *rxq = (struct em_rx_queue *)rx_queue;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr; // completion ring
	uint16_t n, nb_commit, tx_comp_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);
	
	nb_commit = 0;

	// Send job to DTA
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the completion ring
		nb_commit = nb_pkts;
		#if DTA_TOUCH_ENABLE == 0
		// Send Descriptor & macswapped data to DTA using m2func write
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous(
			txq, tx_pkts, metadata_ptr, nb_commit, cmd_type);
		#elif DTA_TOUCH_ENABLE == 1
		// eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch_contiguous(
		// 	txq, tx_pkts, nb_commit, cmd_type); // TODO
		printf("Have to implement eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch_contiguous\n");
		#endif

		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		if (txq->nb_dta_tx_ring_head >= DTA_RING_NUM_DESC) {
			txq->nb_dta_tx_ring_head = 0;
		}
		txq->nb_dta_tx_ring_free += nb_commit;
		printf("DPDK[TX][%u]_Multi_Comp_contiguous: After send new TX job. Updated nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u\n", txq->queue_id,
			txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free);
		fflush(stdout);
	}

	// Poll the completion ring & free mbuf
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		// Polling the completion ring's tail
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			// Don't need to free mbuf. - Because, reuse RX's contiguous mbufs
			// Just update registers
			// Update tail & free count
			txq->nb_dta_tx_comp_ring_tail += 1;
			if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
				txq->nb_dta_tx_comp_ring_tail = 0;
			} 
			txq->nb_dta_tx_ring_free -= DEFAULT_TX_FREE_THRESH;
			// Also, update rxq's nb_dta_rx_tx_pipe_free to release the RX mbufs
			rxq->nb_dta_rx_tx_pipe_desc_free -= DEFAULT_TX_FREE_THRESH;
			// Initialize the completion buffer
			tx_comp_info_ptr->nb_completed = 0;
			printf("DPDK[TX][%u]_Multi_Comp_contiguous: Free mbufs in completion ring. Updated nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_dta_rx_tx_pipe_desc_free: %u\n", txq->queue_id,
				txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, rxq->nb_dta_rx_tx_pipe_desc_free);
			fflush(stdout);
		
		}
	}

	printf("DPDK[TX][%u]_Multi_Comp_contiguous: nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_commit: %u\n", txq->queue_id,
		txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, nb_commit);
	fflush(stdout);
	return nb_commit;
}


static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta(void *tx_queue, void *rx_queue, void **tx_pkts,
		uint64_t pkt_len, uint16_t nb_pkts)
{
	// Do not use mbuf metadata
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_rx_queue *rxq = (struct em_rx_queue *)rx_queue;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr; // completion ring
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint16_t n, nb_commit, tx_comp_id;
	nb_commit = 0;

	// Send job to DTA
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the completion ring
		nb_commit = nb_pkts;
		#if DTA_TOUCH_ENABLE == 0
		// Send Descriptor & macswapped data to DTA using m2func write
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta(
			txq, tx_pkts, pkt_len, nb_commit, cmd_type);
		#elif DTA_TOUCH_ENABLE == 1
		// eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch_contiguous_no_meta(
		// 	txq, tx_pkts, pkt_len, nb_commit, cmd_type); // TODO
		printf("Have to implement eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch_contiguous_no_meta\n");
		#endif

		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		if (txq->nb_dta_tx_ring_head >= DTA_RING_NUM_DESC) {
			txq->nb_dta_tx_ring_head = 0;
		}
		txq->nb_dta_tx_ring_free += nb_commit;

		printf("DPDK[TX][%u]_Multi_Comp_contiguous_no_meta: After send new TX job. Updated nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u\n", txq->queue_id,
			txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free);
		fflush(stdout);
	}

	// Poll the completion ring & free mbuf
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		// Polling the completion ring's tail
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			// Don't need to free mbuf. - Because, reuse RX's contiguous mbufs
			// Just update registers
			// Update tail & free count
			txq->nb_dta_tx_comp_ring_tail += 1;
			if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
				txq->nb_dta_tx_comp_ring_tail = 0;
			} 
			txq->nb_dta_tx_ring_free -= DEFAULT_TX_FREE_THRESH;
			// Also, update rxq's nb_dta_rx_tx_pipe_free to release the RX mbufs
			rxq->nb_dta_rx_tx_pipe_desc_free -= DEFAULT_TX_FREE_THRESH;
			// Initialize the completion buffer
			tx_comp_info_ptr->nb_completed = 0;

			printf("DPDK[TX][%u]_Multi_Comp_contiguous_no_meta: Free mbufs in completion ring. Updated nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_dta_rx_tx_pipe_desc_free: %u\n", txq->queue_id,
				txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, rxq->nb_dta_rx_tx_pipe_desc_free);
			fflush(stdout);
		
		}
	}

	printf("DPDK[TX][%u]_Multi_Comp_contiguous_no_meta: nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_commit: %u\n", txq->queue_id,
		txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, nb_commit);
	fflush(stdout);

	return nb_commit;
}

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta_pktlen(void *tx_queue, void *rx_queue, void **tx_pkts,
		uint64_t *pkt_len_ptr, uint16_t nb_pkts)
{
	// Do not use mbuf metadata
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_rx_queue *rxq = (struct em_rx_queue *)rx_queue;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr; // completion ring
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint16_t n, nb_commit, tx_comp_id;
	nb_commit = 0;

	// Send job to DTA
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the completion ring
		nb_commit = nb_pkts;
		#if DTA_RX_TX_COPY == 1
		// Send Descriptor & whole data to DTA using m2func write
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta_pktlen_copy(
			txq, tx_pkts, pkt_len_ptr, nb_commit, cmd_type);

		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		if (txq->nb_dta_tx_ring_head >= DTA_RING_NUM_DESC) {
			txq->nb_dta_tx_ring_head = 0;
		}
		txq->nb_dta_tx_ring_free += nb_commit;

		// Also, update rxq's nb_dta_rx_tx_pipe_free to release the RX mbufs - Can release at here, because copy is done
		rxq->nb_dta_rx_tx_pipe_desc_free -= nb_commit;
		#else
		#if DTA_TOUCH_ENABLE == 0
		// Send Descriptor & macswapped data to DTA using m2func write
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta_pktlen(
			txq, tx_pkts, pkt_len_ptr, nb_commit, cmd_type);
		#elif DTA_TOUCH_ENABLE == 1
		// eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch_contiguous_no_meta_pktlen(
		// 	txq, tx_pkts, pkt_len_ptr, nb_commit, cmd_type); // TODO
		printf("Have to implement eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_touch_contiguous_no_meta_pktlen\n");
		#endif
		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		if (txq->nb_dta_tx_ring_head >= DTA_RING_NUM_DESC) {
			txq->nb_dta_tx_ring_head = 0;
		}
		txq->nb_dta_tx_ring_free += nb_commit;
		#endif

		// printf("DPDK[TX][%u]_Multi_Comp_contiguous_no_meta_pktlen: After send new TX job. Updated nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u\n", txq->queue_id,
		// 	txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free);
		// fflush(stdout);
	}

	// Poll the completion ring & free mbuf
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		// Polling the completion ring's tail
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			// Don't need to free mbuf. - Because, reuse RX's contiguous mbufs
			// Just update registers
			// Update tail & free count
			txq->nb_dta_tx_comp_ring_tail += 1;
			if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
				txq->nb_dta_tx_comp_ring_tail = 0;
			} 
			txq->nb_dta_tx_ring_free -= DEFAULT_TX_FREE_THRESH;
			#if DTA_RX_TX_COPY == 0
			// Also, update rxq's nb_dta_rx_tx_pipe_free to release the RX mbufs
			rxq->nb_dta_rx_tx_pipe_desc_free -= DEFAULT_TX_FREE_THRESH;
			#endif
			// Initialize the completion buffer
			tx_comp_info_ptr->nb_completed = 0;

			// printf("DPDK[TX][%u]_Multi_Comp_contiguous_no_meta_pktlen: Free mbufs in completion ring. Updated nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_dta_rx_tx_pipe_desc_free: %u\n", txq->queue_id,
			// 	txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, rxq->nb_dta_rx_tx_pipe_desc_free);
			// fflush(stdout);
		
		}
	}

	// printf("DPDK[TX][%u]_Multi_Comp_contiguous_no_meta_pktlen: nb_dta_tx_ring_head: %u, nb_dta_tx_comp_ring_tail: %u, nb_dta_tx_ring_free: %u, nb_commit: %u\n", txq->queue_id,
	// 	txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free, nb_commit);
	// fflush(stdout);

	return nb_commit;
}

static __rte_always_inline int 
eth_em_tx_free_bufs_sve512_blueflame(struct em_tx_queue *txq)
{
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_vec_tx_entry *txep;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];

	/* For blueflame mode, don't need to check DD bits, just free */
	
	n = txq->tx_rs_thresh;

	/*
	 * first buffer to free from S/W ring is at index
	 * tx_next_dd - (tx_rs_thresh - 1)
	 */
	txep = (void *)txq->sw_ring;
	txep += txq->tx_next_dd - (n - 1);

	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 31) == 0) {
		// TODO: have to check TX_OFFLOAD_MBUF_FAST_FREE is enabled or not!
		struct rte_mempool *mp = txep[0].mbuf->pool;
		void **cache_objs;
		#if MICA_ENABLE == 0
		unsigned lcore = txq->queue_id + 1; // Test
		#elif MICA_ENABLE == 1
		// unsigned lcore = rte_lcore_id(); // To check lcore id
		unsigned lcore = txq->queue_id;
		#endif
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);
				// rte_lcore_id());
		
		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)txep, n);
			goto done;
		}

		/* The cache follows the following algorithm
		 *   1. Add the objects to the cache
		 *   2. Anything greater than the cache min value (if it
		 *   crosses the cache flush threshold) is flushed to the ring.
		 */
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 32 */
		while (copied < n) {
			// Make the sve version
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 8]);
            svuint64_t c = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 16]);
            svuint64_t d = svld1_u64(svptrue_b64(), (uint64_t *)&txep[copied + 24]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 16], c);
            svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 24], d);
            copied += 32;
		}
		cache->len += n;
		
		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				 cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}

normal:
	m = rte_pktmbuf_prefree_seg(txep[0].mbuf);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(txep[i].mbuf);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	/* buffers were freed, update counters */
	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free + txq->tx_rs_thresh);
	txq->tx_next_dd = (uint16_t)(txq->tx_next_dd + txq->tx_rs_thresh);
	if (txq->tx_next_dd >= txq->nb_tx_desc)
		txq->tx_next_dd = (uint16_t)(txq->tx_rs_thresh - 1);
	
	return txq->tx_rs_thresh;
}

static inline uint16_t
eth_em_xmit_pkts_burst_sve512_macswap_no_write_blueflame(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	/*Utilize ice_rxtx_vec_avx512.c file. But we will use arm sve intrinsic*/
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile union e1000_adv_tx_desc *txdp; //NIC TX ring
	struct em_vec_tx_entry *txep; //sw_ring
	uint16_t n, nb_commit, tx_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);

	/* cross rs_thresh boundary is not allowed*/
	nb_pkts = RTE_MIN(nb_pkts, txq->tx_rs_thresh);

	if (txq->nb_tx_free < txq->tx_free_thresh) {
		eth_em_tx_free_bufs_sve512_blueflame(txq);
	}

	nb_commit = nb_pkts = (uint16_t)RTE_MIN(nb_pkts, txq->nb_tx_free);
	if (unlikely(nb_pkts == 0))
		return 0;
	
	tx_id = txq->tx_tail;
	txdp = &txq->tx_ring[tx_id];
	txep = (void *)txq->sw_ring;
	txep += tx_id;

	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_pkts);

	n = (uint16_t)(txq->nb_tx_desc - tx_id);
	if (nb_commit >= n) {
		// For the case of reaching the end of the ring
		eth_em_tx_backlog_entry_sve512(txep, tx_pkts, n);

		eth_em_vtx_macswap_no_write_blueflame(txq, tx_id, txdp, tx_pkts, n - 1, cmd_type);
		tx_pkts += (n - 1);
		txdp += (n - 1);
		tx_id += (n - 1);

		eth_em_vtx1_macswap_no_write_blueflame(txq, tx_id, txdp, *tx_pkts++, cmd_type_rs);

		nb_commit = (uint16_t)(nb_commit - n);

		tx_id = 0;
		txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

		/* avoid reach the end of ring*/
		txdp = txq->tx_ring;
		txep = (void *)txq->sw_ring;
	}

	eth_em_tx_backlog_entry_sve512(txep, tx_pkts, nb_commit);

	eth_em_vtx_macswap_no_write_blueflame(txq, tx_id, txdp, tx_pkts, nb_commit, cmd_type);

	tx_id = (uint16_t)(tx_id + nb_commit);
	if (tx_id > txq->tx_next_rs) {
		txq->tx_ring[txq->tx_next_rs].read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_RS);
		txq->tx_next_rs = (uint16_t)(txq->tx_next_rs + txq->tx_rs_thresh);
	}

	txq->tx_tail = tx_id;

	// printf("[RB_TX_BlueFlame][%u]: eth_em_xmit_pkts_burst_sve512_macswap_blueflame: nb_commit: %u, tx_tail: %u, nb_tx_free: %u, tx_next_rs: %u\n",
	// 	txq->queue_id, nb_commit, txq->tx_tail, txq->nb_tx_free, txq->tx_next_rs);
	// fflush(stdout);

	return nb_pkts;
}

static inline uint16_t
eth_em_xmit_pkts_burst_sve512_macswap_blueflame(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	/*Utilize ice_rxtx_vec_avx512.c file. But we will use arm sve intrinsic*/
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile union e1000_adv_tx_desc *txdp; //NIC TX ring
	struct em_vec_tx_entry *txep; //sw_ring
	uint16_t n, nb_commit, tx_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);

	/* cross rs_thresh boundary is not allowed*/
	nb_pkts = RTE_MIN(nb_pkts, txq->tx_rs_thresh);

	if (txq->nb_tx_free < txq->tx_free_thresh) {
		eth_em_tx_free_bufs_sve512_blueflame(txq);
	}

	nb_commit = nb_pkts = (uint16_t)RTE_MIN(nb_pkts, txq->nb_tx_free);
	if (unlikely(nb_pkts == 0))
		return 0;
	
	tx_id = txq->tx_tail;
	txdp = &txq->tx_ring[tx_id];
	txep = (void *)txq->sw_ring;
	txep += tx_id;

	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_pkts);

	n = (uint16_t)(txq->nb_tx_desc - tx_id);
	if (nb_commit >= n) {
		// For the case of reaching the end of the ring
		eth_em_tx_backlog_entry_sve512(txep, tx_pkts, n);

		eth_em_vtx_macswap_blueflame(txq, tx_id, txdp, tx_pkts, n - 1, cmd_type);
		tx_pkts += (n - 1);
		txdp += (n - 1);
		tx_id += (n - 1);

		eth_em_vtx1_macswap_blueflame(txq, tx_id, txdp, *tx_pkts++, cmd_type_rs);

		nb_commit = (uint16_t)(nb_commit - n);

		tx_id = 0;
		txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

		/* avoid reach the end of ring*/
		txdp = txq->tx_ring;
		txep = (void *)txq->sw_ring;
	}

	eth_em_tx_backlog_entry_sve512(txep, tx_pkts, nb_commit);

	eth_em_vtx_macswap_blueflame(txq, tx_id, txdp, tx_pkts, nb_commit, cmd_type);

	tx_id = (uint16_t)(tx_id + nb_commit);
	if (tx_id > txq->tx_next_rs) {
		txq->tx_ring[txq->tx_next_rs].read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_RS);
		txq->tx_next_rs = (uint16_t)(txq->tx_next_rs + txq->tx_rs_thresh);
	}

	txq->tx_tail = tx_id;

	// printf("[RB_TX_BlueFlame][%u]: eth_em_xmit_pkts_burst_sve512_macswap_blueflame: nb_commit: %u, tx_tail: %u, nb_tx_free: %u, tx_next_rs: %u\n",
	// 	txq->queue_id, nb_commit, txq->tx_tail, txq->nb_tx_free, txq->tx_next_rs);
	// fflush(stdout);

	return nb_pkts;
}

static inline uint16_t
eth_em_xmit_pkts_burst_sve512_blueflame(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	/*Utilize ice_rxtx_vec_avx512.c file. But we will use arm sve intrinsic*/
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile union e1000_adv_tx_desc *txdp; //NIC TX ring
	struct em_vec_tx_entry *txep; //sw_ring
	uint16_t n, nb_commit, tx_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);

	/* cross rs_thresh boundary is not allowed*/
	nb_pkts = RTE_MIN(nb_pkts, txq->tx_rs_thresh);

	if (txq->nb_tx_free < txq->tx_free_thresh) {
		eth_em_tx_free_bufs_sve512_blueflame(txq);
	}

	nb_commit = nb_pkts = (uint16_t)RTE_MIN(nb_pkts, txq->nb_tx_free);
	if (unlikely(nb_pkts == 0))
		return 0;
	
	tx_id = txq->tx_tail;
	txdp = &txq->tx_ring[tx_id];
	txep = (void *)txq->sw_ring;
	txep += tx_id;

	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_pkts);

	n = (uint16_t)(txq->nb_tx_desc - tx_id);
	if (nb_commit >= n) {
		// For the case of reaching the end of the ring
		eth_em_tx_backlog_entry_sve512(txep, tx_pkts, n);

		eth_em_vtx_blueflame(txq, tx_id, txdp, tx_pkts, n - 1, cmd_type);
		tx_pkts += (n - 1);
		txdp += (n - 1);
		tx_id += (n - 1);

		eth_em_vtx1_blueflame(txq, tx_id, txdp, *tx_pkts++, cmd_type_rs);

		nb_commit = (uint16_t)(nb_commit - n);

		tx_id = 0;
		txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

		/* avoid reach the end of ring*/
		txdp = txq->tx_ring;
		txep = (void *)txq->sw_ring;
	}

	eth_em_tx_backlog_entry_sve512(txep, tx_pkts, nb_commit);

	eth_em_vtx_blueflame(txq, tx_id, txdp, tx_pkts, nb_commit, cmd_type);

	tx_id = (uint16_t)(tx_id + nb_commit);
	if (tx_id > txq->tx_next_rs) {
		txq->tx_ring[txq->tx_next_rs].read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_RS);
		txq->tx_next_rs = (uint16_t)(txq->tx_next_rs + txq->tx_rs_thresh);
	}

	txq->tx_tail = tx_id;

	// printf("[RB_TX_BlueFlame][%u]: eth_em_xmit_pkts_burst_sve512_blueflame: nb_commit: %u, tx_tail: %u, nb_tx_free: %u, tx_next_rs: %u\n",
	// 	txq->queue_id, nb_commit, txq->tx_tail, txq->nb_tx_free, txq->tx_next_rs);
	// fflush(stdout);

	return nb_pkts;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap(tx_queue, 
								&tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous(void *tx_queue, void *rx_queue, void **tx_pkts,
		struct rte_mbuf *metadata_ptr,
		uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous(tx_queue, rx_queue,
								&tx_pkts[nb_tx], &metadata_ptr[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

uint16_t 
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous_no_meta(void *tx_queue, void *rx_queue, void **tx_pkts,
		uint64_t pkt_len, uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta(tx_queue, rx_queue,
								&tx_pkts[nb_tx], pkt_len, num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

uint16_t 
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous_no_meta_pktlen(void *tx_queue, void *rx_queue, void **tx_pkts,
		uint64_t* pkt_len_ptr, uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta_pktlen(tx_queue, rx_queue,
								&tx_pkts[nb_tx], &pkt_len_ptr[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous_empty(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{	
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	printf("DPDK[TX][%u]: eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous_empty called with nb_pkts: %u. Just return 0\n", txq->queue_id, nb_pkts);
	fflush(stdout);
	return 0;
}

/* ============================================================
 * Descriptor-only MMIO TX for MICA large KV (USE_M2FUNC == 2)
 * - Sends only descriptors (mbuf IOVA + cmd_type|len) via MMIO
 * - No packet data sent via MMIO; DTA DMA-fetches from mbuf addr
 * - dma_offset = 0 (full DMA from mbuf address)
 * ============================================================ */

static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_desc_only(
		struct em_tx_queue *txq, struct rte_mbuf **tx_pkts,
		uint16_t nb_commit, uint64_t cmd_type)
{
	uint16_t nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();

	#if DEFAULT_TX_RS_THRESH == 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif

	// Send job metadata (64B)
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	txq->zero_copy_job_packet[0] = 0;
	#elif RING_POLL_FLEXIBLE == 2
	txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH;
	#endif
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6));
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 0; // dma_offset = 0: no inline data, DTA does full DMA
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; // Skip the first 64B

	// Send descriptors only (no packet data MMIO)
	#if RING_POLL_FLEXIBLE == 2
	if (nb_pkts < 4) {
		if (nb_pkts == 1) {
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				0, 0, 0, 0, 0, 0
			};
			svuint64_t desc0 = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc0);
		} else if (nb_pkts == 2) {
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
				cmd_type | ((uint64_t)tx_pkts[1]->data_len),
				0, 0, 0, 0
			};
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);
		} else { // nb_pkts == 3
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
				cmd_type | ((uint64_t)tx_pkts[1]->data_len),
				tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
				cmd_type | ((uint64_t)tx_pkts[2]->data_len),
				0, 0
			};
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);
		}
	} else {
	#endif

	// Main loop: process 4 packets at a time (only up to 4-aligned count)
	#if RING_POLL_FLEXIBLE == 2
	uint16_t nb_main = nb_pkts & ~((uint16_t)3); // RTE_ALIGN_FLOOR(nb_pkts, 4)
	#else
	uint16_t nb_main = nb_pkts;
	#endif
	for (i = 0; i < nb_main; tx_pkts += 4, i += 4) {
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		svuint64_t desc = svld1_u64(pg_64, desc_values);
		svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);
	}

	#if RING_POLL_FLEXIBLE == 2
	// Tail: handle remaining 1-3 packets after the main loop
	uint16_t nb_tail = nb_pkts - nb_main;
	if (nb_tail > 0) {
		uint64_t desc_values[8] = {0, 0, 0, 0, 0, 0, 0, 0};
		uint16_t t;
		for (t = 0; t < nb_tail; t++) {
			desc_values[t * 2]     = tx_pkts[t]->buf_iova + tx_pkts[t]->data_off;
			desc_values[t * 2 + 1] = cmd_type | ((uint64_t)tx_pkts[t]->data_len);
		}
		svuint64_t desc = svld1_u64(pg_64, desc_values);
		svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);
	}
	}
	#endif
}

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_desc_only_fixed_burst_sve512(
		void *tx_queue, struct rte_mbuf **tx_pkts, uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr;
	uint16_t nb_commit;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);

	nb_commit = 0;

	// Check free space in sw_ring
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((txq->nb_dta_tx_ring_free + nb_pkts) <= DTA_RING_NUM_DESC)) {
	#endif
		nb_commit = nb_pkts;
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;

		// Store mbuf pointers in sw_ring for later freeing
		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		// Send descriptor-only MMIO (no packet data)
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_desc_only(
			txq, tx_pkts, nb_commit, cmd_type);

		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	// Poll completion ring & free mbufs
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			#if DEFAULT_TX_FREE_THRESH >= 32
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 16
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 8
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_desc_only_sve512(
		void *tx_queue, struct rte_mbuf **tx_pkts, uint16_t nb_pkts)
{
	rte_wmb(); // Ensure all writes to mbuf data are visible before the descriptor is sent to DTA
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_desc_only_fixed_burst_sve512(
			tx_queue, &tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_desc_only_sve512_no_wmb(
		void *tx_queue, struct rte_mbuf **tx_pkts, uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_desc_only_fixed_burst_sve512(
			tx_queue, &tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

void eth_em_tx_m2func_128B(void *tx_queue, uint64_t *send_data)
{
	// Just send send_data's 128B value to DTA using SVE - have to send two 64B values
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr + 8; // Use descriptor part address
	svbool_t pg_64 = svptrue_b64();
	// Send two 64B values
	svuint64_t val0 = svld1_u64(pg_64, &send_data[0]);
	svuint64_t val1 = svld1_u64(pg_64, &send_data[8]);
	svst1_u64(pg_64, (uint64_t *)(dta_reg_base), val0);
	svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), val1);

	// printf("DPDK[TX][%u]: eth_em_tx_m2func_128B called. Send 128B data to DTA using SVE\n", txq->queue_id);
	// fflush(stdout);
}

/*
 * Method 2: Multi-MMIO Direct Send
 * Phase 1 — burst setup: completion polling + job metadata MMIO
 * Phase 2 — per-packet variable-size MMIO
 */

bool eth_em_tx_m2func_setup_burst(void *tx_queue, uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	svbool_t pg_64 = svptrue_b64();

	// Step 1: Completion ring polling (no sw_ring mbuf free — Method 2 does not use sw_ring)
#if DTA_TX_STRICT_MMIO_LIMIT == 1
	// Strict mode: require a completion before allowing the next burst,
	// UNLESS this is the very first burst (nb_dta_tx_ring_free == 0).
	if (txq->nb_dta_tx_ring_free > 0) {
		volatile struct tx_completion_info_entry *tx_comp_info_ptr =
			&txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			txq->nb_dta_tx_comp_ring_tail += 1;
			if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
				txq->nb_dta_tx_comp_ring_tail = 0;
			}
			txq->nb_dta_tx_ring_free -= DEFAULT_TX_FREE_THRESH;
			tx_comp_info_ptr->nb_completed = 0;
		} else {
			// No completion ready — block until previous batch completes
			return false;
		}
	}
	// If nb_dta_tx_ring_free == 0, this is the first burst — fall through to send
#else
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		volatile struct tx_completion_info_entry *tx_comp_info_ptr =
			&txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			// Counter update only — no mbuf free!
			txq->nb_dta_tx_comp_ring_tail += 1;
			if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
				txq->nb_dta_tx_comp_ring_tail = 0;
			}
			txq->nb_dta_tx_ring_free -= DEFAULT_TX_FREE_THRESH;
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	// Step 2: Check free space
	if ((txq->nb_dta_tx_ring_free + nb_pkts) > DTA_RING_NUM_DESC) {
		return false;  // Not enough free space — caller retries
	}
#endif

	// Step 3: Send job metadata MMIO (64B at offset 0)
	uint16_t tx_comp_id;
	#if DEFAULT_TX_RS_THRESH == 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#elif DEFAULT_TX_RS_THRESH == 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#elif DEFAULT_TX_RS_THRESH == 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#elif DEFAULT_TX_RS_THRESH == 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif

	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	#if RING_POLL_FLEXIBLE == 2
	txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH;
	#else
	txq->zero_copy_job_packet[0] = 0;
	#endif
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova
		+ ((uint64_t)tx_comp_id << 6));
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 0;  // dma_offset = 0: all data comes via MMIO
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);  // Write 64B to offset 0

	// Step 4: Update counters
	txq->nb_dta_tx_ring_head += nb_pkts;
	txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
	txq->nb_dta_tx_ring_free += nb_pkts;

	return true;
}

void eth_em_tx_m2func_variable(void *tx_queue, uint64_t *send_data, uint64_t total_size)
{
	// Send variable-size data (up to 1280B) to DTA using SVE MMIO writes
	// total_size must be 64B-aligned (includes 8B TXDesc + payload)
	//
	// Layout:
	//   1st 64B (TXDesc + first data) → offset 64 (dta_reg_base + 8)
	//   Bulk 4×64B at a time           → offsets 128~320 (dta_reg_base + 16~40)
	//   Tail 1×64B at a time           → offset 128 (dta_reg_base + 16)
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	svbool_t pg_64 = svptrue_b64();

	uint8_t *src = (uint8_t *)send_data;
	uint64_t remaining = total_size;

	// First 64B: TXDesc(8B) + first data chunk → offset 64 (+8)
	{
		svuint64_t val = svld1_u64(pg_64, (uint64_t *)src);
		svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), val);
		src += 64;
		remaining -= 64;
	}

	// Bulk: 4×64B at a time → offsets 128/192/256/320 (+16/+24/+32/+40)
	while (remaining >= 256) {
		svuint64_t v0 = svld1_u64(pg_64, (uint64_t *)src);
		svuint64_t v1 = svld1_u64(pg_64, (uint64_t *)(src + 64));
		svuint64_t v2 = svld1_u64(pg_64, (uint64_t *)(src + 128));
		svuint64_t v3 = svld1_u64(pg_64, (uint64_t *)(src + 192));
		svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v0);
		svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24), v1);
		svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 32), v2);
		svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 40), v3);
		src += 256;
		remaining -= 256;
	}

	// Tail: 1×64B at a time → offset 128 (+16)
	while (remaining > 0) {
		svuint64_t val = svld1_u64(pg_64, (uint64_t *)src);
		svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), val);
		src += 64;
		remaining -= 64;
	}
}

uint64_t eth_em_tx_m2func_get_dta_reg_base(void *tx_queue)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	return (uint64_t)txq->dta_job_submit_reg_addr;
}

void eth_em_tx_m2func_mmio_64B(void *tx_queue, uint64_t *send_data, uint64_t offset)
{
	// Send 64B to dta_reg_base + offset (offset in uint64_t units = 8 bytes each).
	// offset=8  → +64B  (packed descs slot)
	// offset=16 → +128B (pkt 0 data slot)
	// offset=24 → +192B (pkt 1 data slot)
	// offset=32 → +256B (pkt 2 data slot)
	// offset=40 → +320B (pkt 3 data slot)
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	svbool_t pg_64 = svptrue_b64();

	svuint64_t val = svld1_u64(pg_64, send_data);
	svst1_u64(pg_64, (uint64_t *)(dta_reg_base + offset), val);
}

void eth_em_m2func_free_mbuf_burst(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	// Free mbufs in tx_pkts
	#define EM_TX_MAX_FREE_BUF_SZ 64
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	uint32_t n;
	uint32_t i;
	int nb_free = 0;
	struct rte_mbuf *m, *free[EM_TX_MAX_FREE_BUF_SZ];

	n = nb_pkts;
	#if RING_POLL_FLEXIBLE == 2
	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 31) == 0) {
		struct rte_mempool *mp = tx_pkts[0]->pool;
		void **cache_objs;
		// unsigned lcore = rte_lcore_id(); // TODO - lcore
		unsigned lcore = txq->queue_id;
		// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
		// 	tx_pkts[0], tx_pkts[1]);
		// fflush(stdout);
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
			goto done;
		}

		/* The cache follows the following algorithm
		*   1. Add the objects to the cache
		*   2. Anything greater than the cache min value (if it
		*   crosses the cache flush threshold) is flushed to the ring.
		*/
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 32 */
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 8]);
			svuint64_t c = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 16]);
			svuint64_t d = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 24]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 16], c);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 24], d);
			copied += 32;
		}
		cache->len += n;

		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	} else if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 15) == 0) {
		struct rte_mempool *mp = tx_pkts[0]->pool;
		void **cache_objs;
		// unsigned lcore = rte_lcore_id(); // TODO - lcore
		unsigned lcore = txq->queue_id;
		// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
		// 	tx_pkts[0], tx_pkts[1]);
		// fflush(stdout);
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
			goto done;
		}

		/* The cache follows the following algorithm
		*   1. Add the objects to the cache
		*   2. Anything greater than the cache min value (if it
		*   crosses the cache flush threshold) is flushed to the ring.
		*/
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 16 */
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied]);
			svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 8]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
			copied += 16;
		}
		cache->len += n;

		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	} else if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 7) == 0) {
		struct rte_mempool *mp = tx_pkts[0]->pool;
		void **cache_objs;
		// unsigned lcore = rte_lcore_id(); // TODO - lcore
		unsigned lcore = txq->queue_id;
		// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
		// 	tx_pkts[0], tx_pkts[1]);
		// fflush(stdout);
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
			goto done;
		}

		/* The cache follows the following algorithm
		*   1. Add the objects to the cache
		*   2. Anything greater than the cache min value (if it
		*   crosses the cache flush threshold) is flushed to the ring.
		*/
		/* Add elements back into the cache */
		uint32_t copied = 0;
		/* n is multiple of 8 */
		while (copied < n) {
			svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied]);

			svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
			copied += 8;
		}
		cache->len += n;

		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	} else if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE) {
		// Just copy the mbuf pointers using scalar instructions
		struct rte_mempool *mp = tx_pkts[0]->pool;
		void **cache_objs;
		// unsigned lcore = rte_lcore_id(); // TODO - lcore
		unsigned lcore = txq->queue_id;
		// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
		// 	tx_pkts[0], tx_pkts[1]);
		// fflush(stdout);
		struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

		if (!cache || cache->len == 0)
			goto normal;

		cache_objs = &cache->objs[cache->len];

		if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
			rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
			goto done;
		}

		/* The cache follows the following algorithm
		*   1. Add the objects to the cache
		*   2. Anything greater than the cache min value (if it
		*   crosses the cache flush threshold) is flushed to the ring.
		*/
		/* Add elements back into the cache */
		uint32_t copied = 0;
		while (copied < n) {
			cache_objs[copied] = (void *)tx_pkts[copied];
			copied++;
		}
		cache->len += n;

		if (cache->len >= cache->flushthresh) {
			rte_mempool_ops_enqueue_bulk
				(mp, &cache->objs[cache->size],
				cache->len - cache->size);
			cache->len = cache->size;
		}
		goto done;
	}
	#elif RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
		#if DEFAULT_TX_FREE_THRESH >= 32
		if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 31) == 0) {
			struct rte_mempool *mp = tx_pkts[0]->pool;
			void **cache_objs;
			// unsigned lcore = rte_lcore_id(); // TODO - lcore
			unsigned lcore = txq->queue_id;
			// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
			// 	tx_pkts[0], tx_pkts[1]);
			// fflush(stdout);
			struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

			if (!cache || cache->len == 0)
				goto normal;

			cache_objs = &cache->objs[cache->len];

			if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
				rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
				goto done;
			}

			/* The cache follows the following algorithm
			*   1. Add the objects to the cache
			*   2. Anything greater than the cache min value (if it
			*   crosses the cache flush threshold) is flushed to the ring.
			*/
			/* Add elements back into the cache */
			uint32_t copied = 0;
			/* n is multiple of 32 */
			while (copied < n) {
				svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied]);
				svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 8]);
				svuint64_t c = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 16]);
				svuint64_t d = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 24]);

				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 16], c);
				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 24], d);
				copied += 32;
			}
			cache->len += n;

			if (cache->len >= cache->flushthresh) {
				rte_mempool_ops_enqueue_bulk
					(mp, &cache->objs[cache->size],
					cache->len - cache->size);
				cache->len = cache->size;
			}
			goto done;
		}
		#elif DEFAULT_TX_FREE_THRESH == 16
		if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 15) == 0) {
			struct rte_mempool *mp = tx_pkts[0]->pool;
			void **cache_objs;
			// unsigned lcore = rte_lcore_id(); // TODO - lcore
			unsigned lcore = txq->queue_id;
			// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
			// 	tx_pkts[0], tx_pkts[1]);
			// fflush(stdout);
			struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

			if (!cache || cache->len == 0)
				goto normal;

			cache_objs = &cache->objs[cache->len];

			if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
				rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
				goto done;
			}

			/* The cache follows the following algorithm
			*   1. Add the objects to the cache
			*   2. Anything greater than the cache min value (if it
			*   crosses the cache flush threshold) is flushed to the ring.
			*/
			/* Add elements back into the cache */
			uint32_t copied = 0;
			/* n is multiple of 16 */
			while (copied < n) {
				svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied]);
				svuint64_t b = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied + 8]);

				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied + 8], b);
				copied += 16;
			}
			cache->len += n;

			if (cache->len >= cache->flushthresh) {
				rte_mempool_ops_enqueue_bulk
					(mp, &cache->objs[cache->size],
					cache->len - cache->size);
				cache->len = cache->size;
			}
			goto done;
		}
		#elif DEFAULT_TX_FREE_THRESH == 8
		if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE && (n & 7) == 0) {
			struct rte_mempool *mp = tx_pkts[0]->pool;
			void **cache_objs;
			// unsigned lcore = rte_lcore_id(); // TODO - lcore
			unsigned lcore = txq->queue_id;
			// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst called with nb_pkts: %u, with lcore: %u, tx_pkts[0]: %p, tx_pkts[1]: %p\n", txq->queue_id, n, lcore, 
			// 	tx_pkts[0], tx_pkts[1]);
			// fflush(stdout);
			struct rte_mempool_cache *cache = rte_mempool_default_cache(mp, lcore);

			if (!cache || cache->len == 0)
				goto normal;

			cache_objs = &cache->objs[cache->len];

			if (n > RTE_MEMPOOL_CACHE_MAX_SIZE) {
				rte_mempool_ops_enqueue_bulk(mp, (void *)tx_pkts, n);
				goto done;
			}

			/* The cache follows the following algorithm
			*   1. Add the objects to the cache
			*   2. Anything greater than the cache min value (if it
			*   crosses the cache flush threshold) is flushed to the ring.
			*/
			/* Add elements back into the cache */
			uint32_t copied = 0;
			/* n is multiple of 8 */
			while (copied < n) {
				svuint64_t a = svld1_u64(svptrue_b64(), (uint64_t *)&tx_pkts[copied]);

				svst1_u64(svptrue_b64(), (uint64_t *)&cache_objs[copied], a);
				copied += 8;
			}
			cache->len += n;

			if (cache->len >= cache->flushthresh) {
				rte_mempool_ops_enqueue_bulk
					(mp, &cache->objs[cache->size],
					cache->len - cache->size);
				cache->len = cache->size;
			}
			goto done;
		}
		#endif
	#endif

normal:
	// printf("DPDK[TX][%u]: eth_em_m2func_free_mbuf_burst go to normal free\n", txq->queue_id);
	// fflush(stdout);
	m = rte_pktmbuf_prefree_seg(tx_pkts[0]);
	if (likely(m)) {
		free[0] = m;
		nb_free = 1;
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(tx_pkts[i]);
			if (likely(m)) {
				if (likely(m->pool == free[0]->pool)) {
					free[nb_free++] = m;
				} else {
					rte_mempool_put_bulk(free[0]->pool,
							     (void *)free,
							     nb_free);
					free[0] = m;
					nb_free = 1;
				}
			}
		}
		rte_mempool_put_bulk(free[0]->pool, (void **)free, nb_free);
	} else {
		for (i = 1; i < n; i++) {
			m = rte_pktmbuf_prefree_seg(tx_pkts[i]);
			if (m)
				rte_mempool_put(m->pool, m);
		}
	}

done:
	// Don't need to update tail & free count
	return;
}


/* ============================================================
 * Reduce-Scatter NTX TX function (fixed burst inner)
 *
 * Flow matches eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap:
 *   1. Check free space → store mbufs in sw_ring → send desc+data MMIO
 *   2. Completion polling → free mbufs from sw_ring
 *
 * Per-packet processing (inline, no function calls):
 *   First 64B: SVE load rx → svtbl swap → temp[64B] → NEON reduce on temp[48-63] → SVE MMIO
 *   Subsequent 64B: SVE float load rx + lg → svadd → svreinterpret → SVE MMIO (no temp)
 *
 * MMIO layout (from dta_reg_base, after +8 skip):
 *   dta_reg_base:     4 packed descs (64B)
 *   dta_reg_base + 8: pkt 0 data (one or more 64B writes)
 *   dta_reg_base +16: pkt 1 data
 *   dta_reg_base +24: pkt 2 data
 *   dta_reg_base +32: pkt 3 data
 * ============================================================ */

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_reduce_scatter(
		void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts, const float *lg_base, uint32_t pkt_lg_offset)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr;
	uint16_t nb_commit, tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	svbool_t pg_32 = svptrue_b32();

	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);

	const uint8_t swap_idx64[64] = {
		6,  7,  8,  9, 10, 11,
		0,  1,  2,  3,  4,  5,
		12,13,14,15, 16,17,18,19,
		20,21,22,23, 24,25,26,27,
		28,29,30,31, 32,33,34,35,
		36,37,38,39, 40,41,42,43,
		44,45,46,47, 48,49,50,51,
		52,53,54,55, 56,57,58,59,
		60,61,62,63
	};
	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64);

	nb_commit = 0;

	/* ---- Step 1: Check free space & send ---- */
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((txq->nb_dta_tx_ring_free + nb_pkts) <= DTA_RING_NUM_DESC)) {
	#endif
		nb_commit = nb_pkts;

		/* Store mbufs in sw_ring for later freeing */
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;
		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		/* ---- Job metadata MMIO to offset 0 ---- */
		volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

		#if DEFAULT_TX_RS_THRESH == 8
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
		#elif DEFAULT_TX_RS_THRESH == 16
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
		#elif DEFAULT_TX_RS_THRESH == 32
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
		#elif DEFAULT_TX_RS_THRESH == 64
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
		#endif

		txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH;
		txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
			(uint64_t)txq->dta_tx_completion_ring_base_iova +
			((uint64_t)tx_comp_id << 6));
		txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
		txq->zero_copy_job_packet[3] = 0;  /* dma_offset = 0 (all data via MMIO) */
		svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
		svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

		dta_reg_base += 8;  /* skip 64B, now points to desc region (+8) */

		#if RING_POLL_FLEXIBLE == 2
		if (nb_pkts < 4) {
			if (nb_pkts < 2) {
				/* ---- 1 packet ---- */
#if REDUCE_DATA_SIZE > 0
				const float *lg0 = &lg_base[pkt_lg_offset];
				pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#else
				const float *lg0 = lg_base;
#endif
				uint8_t *rx0 = rte_pktmbuf_mtod(tx_pkts[0], uint8_t *);
				uint16_t len0 = tx_pkts[0]->data_len;

				uint64_t desc_values[8] = {
					0, cmd_type | ((uint64_t)len0),
					0, 0, 0, 0, 0, 0
				};
				svuint64_t desc = svld1_u64(pg_64, desc_values);
				svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

				{
					uint8_t temp[64] __attribute__((aligned(64)));
					svuint8_t d = svld1_u8(pg_8, rx0);
					d = svtbl_u8(d, idx_map);
					svst1_u8(pg_8, temp, d);
					if (len0 > 48) {
						float32x4_t pv = vld1q_f32((float *)(rx0 + 48));
						float32x4_t gv = vld1q_f32(&lg0[0]);
						pv = vaddq_f32(pv, gv);
						vst1q_f32((float *)(temp + 48), pv);
					}
					svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);

					uint32_t lg_off = 4;
					for (uint32_t off = 64; off < len0; off += 64) {
						svfloat32_t sv = svld1_f32(pg_32, (float *)(rx0 + off));
						svfloat32_t gv_f = svld1_f32(pg_32, &lg0[lg_off]);
						sv = svadd_f32_x(pg_32, sv, gv_f);
						svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8),
							  svreinterpret_u64_f32(sv));
						lg_off += 16;
					}
				}
			} else {
				/* ---- 2 or 3 packets, process 2 at a time ---- */
				for (i = 0; i < nb_pkts; i += 2) {
#if REDUCE_DATA_SIZE > 0
					const float *lg0 = &lg_base[pkt_lg_offset];
					pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
					const float *lg1 = &lg_base[pkt_lg_offset];
					pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#else
					const float *lg0 = lg_base;
					const float *lg1 = lg_base;
#endif
					struct rte_mbuf **pkts = &tx_pkts[i];
					uint8_t *rx0 = rte_pktmbuf_mtod(pkts[0], uint8_t *);
					uint8_t *rx1 = rte_pktmbuf_mtod(pkts[1], uint8_t *);
					uint16_t len0 = pkts[0]->data_len;
					uint16_t len1 = pkts[1]->data_len;

					uint64_t desc_values[8] = {
						0, cmd_type | ((uint64_t)len0),
						0, cmd_type | ((uint64_t)len1),
						0, 0, 0, 0
					};
					svuint64_t desc = svld1_u64(pg_64, desc_values);
					svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

					/* pkt 0 → dta_reg_base + 8 */
					{
						uint8_t temp[64] __attribute__((aligned(64)));
						svuint8_t d = svld1_u8(pg_8, rx0);
						d = svtbl_u8(d, idx_map);
						svst1_u8(pg_8, temp, d);
						if (len0 > 48) {
							float32x4_t pv = vld1q_f32((float *)(rx0 + 48));
							float32x4_t gv = vld1q_f32(&lg0[0]);
							pv = vaddq_f32(pv, gv);
							vst1q_f32((float *)(temp + 48), pv);
						}
						svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
						svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);

						uint32_t lg_off = 4;
						for (uint32_t off = 64; off < len0; off += 64) {
							svfloat32_t sv = svld1_f32(pg_32, (float *)(rx0 + off));
							svfloat32_t gv_f = svld1_f32(pg_32, &lg0[lg_off]);
							sv = svadd_f32_x(pg_32, sv, gv_f);
							svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8),
								  svreinterpret_u64_f32(sv));
							lg_off += 16;
						}
					}

					/* pkt 1 → dta_reg_base + 16 */
					{
						uint8_t temp[64] __attribute__((aligned(64)));
						svuint8_t d = svld1_u8(pg_8, rx1);
						d = svtbl_u8(d, idx_map);
						svst1_u8(pg_8, temp, d);
						if (len1 > 48) {
							float32x4_t pv = vld1q_f32((float *)(rx1 + 48));
							float32x4_t gv = vld1q_f32(&lg1[0]);
							pv = vaddq_f32(pv, gv);
							vst1q_f32((float *)(temp + 48), pv);
						}
						svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
						svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v);

						uint32_t lg_off = 4;
						for (uint32_t off = 64; off < len1; off += 64) {
							svfloat32_t sv = svld1_f32(pg_32, (float *)(rx1 + off));
							svfloat32_t gv_f = svld1_f32(pg_32, &lg1[lg_off]);
							sv = svadd_f32_x(pg_32, sv, gv_f);
							svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16),
								  svreinterpret_u64_f32(sv));
							lg_off += 16;
						}
					}
				}
			}
		} else {
		#endif
		/* ==== Main loop: 4 packets at a time ==== */
		for (i = 0; i < nb_pkts; i += 4) {
			struct rte_mbuf **pkts = &tx_pkts[i];

			/* Prefetch next 4 */
			if (i + 4 < nb_pkts) {
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 4], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 5], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 6], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 7], void *));
			}

#if REDUCE_DATA_SIZE > 0
			/* Compute per-packet lg pointers: bitmask wrap-around, no branches */
			const float *lg0 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;

			const float *lg1 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;

			const float *lg2 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;

			const float *lg3 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#else
			/* REDUCE_DATA_SIZE == 0: pkt_lg_offset is always 0, all packets use same base */
			const float *lg0 = lg_base;
			const float *lg1 = lg_base;
			const float *lg2 = lg_base;
			const float *lg3 = lg_base;
#endif

			uint8_t *rx0 = rte_pktmbuf_mtod(pkts[0], uint8_t *);
			uint8_t *rx1 = rte_pktmbuf_mtod(pkts[1], uint8_t *);
			uint8_t *rx2 = rte_pktmbuf_mtod(pkts[2], uint8_t *);
			uint8_t *rx3 = rte_pktmbuf_mtod(pkts[3], uint8_t *);

			uint16_t len0 = pkts[0]->data_len;
			uint16_t len1 = pkts[1]->data_len;
			uint16_t len2 = pkts[2]->data_len;
			uint16_t len3 = pkts[3]->data_len;

			/* ---- Pack 4 descriptors → MMIO to dta_reg_base (+8)
			 * buf_iova = 0 (no DMA, all data via MMIO)
			 */
			uint64_t desc_values[8] = {
				0, cmd_type | ((uint64_t)len0),
				0, cmd_type | ((uint64_t)len1),
				0, cmd_type | ((uint64_t)len2),
				0, cmd_type | ((uint64_t)len3)
			};
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

			/* ==== Per-packet: inline macswap + reduce + MMIO ====
			 *
			 * With 48B header: payload at byte 48, 16B aligned.
			 * First 64B: hdr(48B) + 4 floats(16B).
			 *   SVE load rx → svtbl swap → temp[64B]
			 *   NEON 1× float32x4_t reduce on temp[48-63]
			 *   SVE MMIO temp
			 *
			 * Subsequent 64B chunks (pkt_size 64B-aligned):
			 *   Pure payload, 16 floats. SVE 512-bit handles all 16 at once:
			 *   svld1_f32 rx → svld1_f32 lg → svadd_f32 → svreinterpret → svst1 MMIO
			 *   Register → MMIO directly. No temp buffer.
			 */

			/* ---- pkt 0 → dta_reg_base + 8 ---- */
			{
				uint8_t temp[64] __attribute__((aligned(64)));
				svuint8_t d = svld1_u8(pg_8, rx0);
				d = svtbl_u8(d, idx_map);
				svst1_u8(pg_8, temp, d);
				if (len0 > 48) {
					float32x4_t pv = vld1q_f32((float *)(rx0 + 48));
					float32x4_t gv = vld1q_f32(&lg0[0]);
					pv = vaddq_f32(pv, gv);
					vst1q_f32((float *)(temp + 48), pv);
				}
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);

				/* Subsequent 64B: pure SVE reduce → MMIO directly */
				uint32_t lg_off = 4;
				for (uint32_t off = 64; off < len0; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx0 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg0[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}

			/* ---- pkt 1 → dta_reg_base + 16 ---- */
			{
				uint8_t temp[64] __attribute__((aligned(64)));
				svuint8_t d = svld1_u8(pg_8, rx1);
				d = svtbl_u8(d, idx_map);
				svst1_u8(pg_8, temp, d);
				if (len1 > 48) {
					float32x4_t pv = vld1q_f32((float *)(rx1 + 48));
					float32x4_t gv = vld1q_f32(&lg1[0]);
					pv = vaddq_f32(pv, gv);
					vst1q_f32((float *)(temp + 48), pv);
				}
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v);

				uint32_t lg_off = 4;
				for (uint32_t off = 64; off < len1; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx1 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg1[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}

			/* ---- pkt 2 → dta_reg_base + 24 ---- */
			{
				uint8_t temp[64] __attribute__((aligned(64)));
				svuint8_t d = svld1_u8(pg_8, rx2);
				d = svtbl_u8(d, idx_map);
				svst1_u8(pg_8, temp, d);
				if (len2 > 48) {
					float32x4_t pv = vld1q_f32((float *)(rx2 + 48));
					float32x4_t gv = vld1q_f32(&lg2[0]);
					pv = vaddq_f32(pv, gv);
					vst1q_f32((float *)(temp + 48), pv);
				}
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24), v);

				uint32_t lg_off = 4;
				for (uint32_t off = 64; off < len2; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx2 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg2[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}

			/* ---- pkt 3 → dta_reg_base + 32 ---- */
			{
				uint8_t temp[64] __attribute__((aligned(64)));
				svuint8_t d = svld1_u8(pg_8, rx3);
				d = svtbl_u8(d, idx_map);
				svst1_u8(pg_8, temp, d);
				if (len3 > 48) {
					float32x4_t pv = vld1q_f32((float *)(rx3 + 48));
					float32x4_t gv = vld1q_f32(&lg3[0]);
					pv = vaddq_f32(pv, gv);
					vst1q_f32((float *)(temp + 48), pv);
				}
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 32), v);

				uint32_t lg_off = 4;
				for (uint32_t off = 64; off < len3; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx3 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg3[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 32),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}
		}  /* end main loop */
		#if RING_POLL_FLEXIBLE == 2
		}
		#endif

		/* ---- Update sw_ring head & free count ---- */
		txq->nb_dta_tx_ring_head += nb_commit;
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	/* ---- Step 2: Completion polling & free mbufs from sw_ring ---- */
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			#if DEFAULT_TX_FREE_THRESH >= 32
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 16
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 8
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

/* ============================================================
 * Reduce-Scatter NTX TX wrapper
 *
 * Splits nb_pkts into tx_rs_thresh-sized bursts, matching the
 * pattern of eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap.
 * Registered as tx_pkt_burst for E1000_DPDK_MODE == 6.
 * ============================================================ */

uint16_t
eth_em_xmit_pkts_m2func_reduce_scatter(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts,
		const float *lg_base, uint32_t lg_float_offset)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_reduce_scatter(
			tx_queue, &tx_pkts[nb_tx], num, lg_base, lg_float_offset);
#if REDUCE_DATA_SIZE > 0
		/* Advance offset for the next inner burst: O(1) multiply + bitmask */
		lg_float_offset = (lg_float_offset + ret * REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#endif
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

/* ============================================================
 * Reduce-Scatter Per-Pkt Desc TX (fixed burst inner)
 *
 * E1000_DPDK_MODE == 9, txM2funcMode == 4.
 * Each packet's descriptor (8B) is embedded in its first 64B MMIO write,
 * rather than batching 4 descriptors into a separate MMIO write.
 * First chunk per packet: [desc(8B)|macswap_32B|skip_16B|reduce_2f(8B)]
 * Subsequent chunks: pure 64B float payload reduced with local gradient.
 * ============================================================ */
static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_reduce_scatter_perpkt_desc(
		void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts, const float *lg_base, uint32_t pkt_lg_offset)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr;
	uint16_t nb_commit, tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_32B = svptrue_pat_b8(SV_VL32);  /* 32-byte predicate for macswap */
	svbool_t pg_32 = svptrue_b32();              /* 32-bit element predicate for float reduce */

	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);

	/* SVE 32B macswap index: swap bytes 0-5 <-> 6-11, keep 12-31 unchanged */
	const uint8_t swap_idx_32B[64] __attribute__((aligned(64))) = {
		6,  7,  8,  9, 10, 11,   /* 0-5:   dst MAC <- src MAC */
		0,  1,  2,  3,  4,  5,   /* 6-11:  src MAC <- dst MAC */
		12, 13, 14, 15, 16, 17, 18, 19,  /* 12-31: EtherType + timestamp + extra */
		20, 21, 22, 23, 24, 25, 26, 27,
		28, 29, 30, 31,
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,  /* 32-63: don't care */
		0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0
	};
	svuint8_t idx_map_32B = svld1_u8(svptrue_b8(), swap_idx_32B);

	nb_commit = 0;

	/* ---- Step 1: Check free space & send ---- */
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((txq->nb_dta_tx_ring_free + nb_pkts) <= DTA_RING_NUM_DESC)) {
	#endif
		nb_commit = nb_pkts;

		/* Store mbufs in sw_ring for later freeing */
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;
		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		/* ---- Job metadata MMIO to offset 0 ---- */
		volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

		#if DEFAULT_TX_RS_THRESH == 8
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
		#elif DEFAULT_TX_RS_THRESH == 16
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
		#elif DEFAULT_TX_RS_THRESH == 32
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
		#elif DEFAULT_TX_RS_THRESH == 64
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
		#endif

		txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH;
		txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
			(uint64_t)txq->dta_tx_completion_ring_base_iova +
			((uint64_t)tx_comp_id << 6));
		txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
		txq->zero_copy_job_packet[3] = 0;  /* dma_offset = 0 */
		svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
		svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

		dta_reg_base += 8;  /* skip 64B metadata */

		/* ==== Main loop: 4 packets at a time ==== */
		for (i = 0; i < nb_pkts; i += 4) {
			struct rte_mbuf **pkts = &tx_pkts[i];

			/* Prefetch next 4 */
			if (i + 4 < nb_pkts) {
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 4], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 5], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 6], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 7], void *));
			}

			uint8_t *rx0 = rte_pktmbuf_mtod(pkts[0], uint8_t *);
			uint8_t *rx1 = rte_pktmbuf_mtod(pkts[1], uint8_t *);
			uint8_t *rx2 = rte_pktmbuf_mtod(pkts[2], uint8_t *);
			uint8_t *rx3 = rte_pktmbuf_mtod(pkts[3], uint8_t *);

			uint16_t len0 = pkts[0]->data_len;
			uint16_t len1 = pkts[1]->data_len;
			uint16_t len2 = pkts[2]->data_len;
			uint16_t len3 = pkts[3]->data_len;

#if REDUCE_DATA_SIZE > 0
			const float *lg0 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
			const float *lg1 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
			const float *lg2 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
			const float *lg3 = &lg_base[pkt_lg_offset];
			pkt_lg_offset = (pkt_lg_offset + REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#else
			const float *lg0 = lg_base;
			const float *lg1 = lg_base;
			const float *lg2 = lg_base;
			const float *lg3 = lg_base;
#endif

			/* ==== pkt 0 -> dta_reg_base + 8 ==== */
			{
				uint8_t temp[64] __attribute__((aligned(64)));

				/* 1. descriptor into temp[0:7] */
				*((uint64_t *)temp) = cmd_type | ((uint64_t)len0);

				/* 2. SVE 32B macswap into temp[8:39] */
				svuint8_t d = svld1_u8(pg_32B, rx0);
				d = svtbl_u8(d, idx_map_32B);
				svst1_u8(pg_32B, temp + 8, d);

				/* 3. temp[40:55] skipped */

				/* 4. Reduce 2 floats: rx[48:55] + lg[0:1] -> temp[56:63] */
				float32x2_t pv = vld1_f32((float *)(rx0 + 48));
				float32x2_t gv = vld1_f32(&lg0[0]);
				pv = vadd_f32(pv, gv);
				vst1_f32((float *)(temp + 56), pv);

				/* 5. MMIO store 64B */
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);

				/* 6. Subsequent 64B chunks from packet offset 56 */
				uint32_t lg_off = 2;
				for (uint32_t off = 56; off < len0; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx0 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg0[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}

			/* ==== pkt 1 -> dta_reg_base + 16 ==== */
			{
				uint8_t temp[64] __attribute__((aligned(64)));

				*((uint64_t *)temp) = cmd_type | ((uint64_t)len1);

				svuint8_t d = svld1_u8(pg_32B, rx1);
				d = svtbl_u8(d, idx_map_32B);
				svst1_u8(pg_32B, temp + 8, d);

				float32x2_t pv = vld1_f32((float *)(rx1 + 48));
				float32x2_t gv = vld1_f32(&lg1[0]);
				pv = vadd_f32(pv, gv);
				vst1_f32((float *)(temp + 56), pv);

				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v);

				uint32_t lg_off = 2;
				for (uint32_t off = 56; off < len1; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx1 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg1[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}

			/* ==== pkt 2 -> dta_reg_base + 24 ==== */
			{
				uint8_t temp[64] __attribute__((aligned(64)));

				*((uint64_t *)temp) = cmd_type | ((uint64_t)len2);

				svuint8_t d = svld1_u8(pg_32B, rx2);
				d = svtbl_u8(d, idx_map_32B);
				svst1_u8(pg_32B, temp + 8, d);

				float32x2_t pv = vld1_f32((float *)(rx2 + 48));
				float32x2_t gv = vld1_f32(&lg2[0]);
				pv = vadd_f32(pv, gv);
				vst1_f32((float *)(temp + 56), pv);

				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24), v);

				uint32_t lg_off = 2;
				for (uint32_t off = 56; off < len2; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx2 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg2[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}

			/* ==== pkt 3 -> dta_reg_base + 32 ==== */
			{
				uint8_t temp[64] __attribute__((aligned(64)));

				*((uint64_t *)temp) = cmd_type | ((uint64_t)len3);

				svuint8_t d = svld1_u8(pg_32B, rx3);
				d = svtbl_u8(d, idx_map_32B);
				svst1_u8(pg_32B, temp + 8, d);

				float32x2_t pv = vld1_f32((float *)(rx3 + 48));
				float32x2_t gv = vld1_f32(&lg3[0]);
				pv = vadd_f32(pv, gv);
				vst1_f32((float *)(temp + 56), pv);

				svuint64_t v = svld1_u64(pg_64, (uint64_t *)temp);
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 32), v);

				uint32_t lg_off = 2;
				for (uint32_t off = 56; off < len3; off += 64) {
					svfloat32_t sv = svld1_f32(pg_32, (float *)(rx3 + off));
					svfloat32_t gv_f = svld1_f32(pg_32, &lg3[lg_off]);
					sv = svadd_f32_x(pg_32, sv, gv_f);
					svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 32),
						  svreinterpret_u64_f32(sv));
					lg_off += 16;
				}
			}
		}  /* end main loop */

		/* ---- Update sw_ring head & free count ---- */
		txq->nb_dta_tx_ring_head += nb_commit;
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	/* ---- Step 2: Completion polling & free mbufs from sw_ring ---- */
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			#if DEFAULT_TX_FREE_THRESH >= 32
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 16
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 8
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

/* ============================================================
 * Reduce-Scatter Per-Pkt Desc TX wrapper
 *
 * Splits nb_pkts into tx_rs_thresh-sized bursts.
 * Registered as tx_pkt_burst_with_arg for E1000_DPDK_MODE == 9.
 * ============================================================ */

uint16_t
eth_em_xmit_pkts_m2func_reduce_scatter_perpkt_desc(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts,
		const float *lg_base, uint32_t lg_float_offset)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_reduce_scatter_perpkt_desc(
			tx_queue, &tx_pkts[nb_tx], num, lg_base, lg_float_offset);
#if REDUCE_DATA_SIZE > 0
		lg_float_offset = (lg_float_offset + ret * REDUCE_FLOATS_PER_PKT) & TOTAL_GRAD_FLOATS_MASK;
#endif
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

/* ============================================================
 * NTX Loopback Copy (fixed burst inner)
 *
 * Flow matches eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap:
 *   1. Check free space → store mbufs in sw_ring → send desc+data MMIO
 *   2. Completion polling → free mbufs from sw_ring
 *
 * Receives RX packets and streams raw data over MMIO to
 * dta_job_submit_reg_addr without macswap or reduction.
 * Processes packets in groups of up to 4.
 * ============================================================ */
static inline uint16_t
eth_em_xmit_pkts_ntx_loopback_copy_fixed_burst(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr;
	uint16_t nb_commit, tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();

	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);

	nb_commit = 0;

	/* ---- Step 1: Check free space & send ---- */
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((txq->nb_dta_tx_ring_free + nb_pkts) <= DTA_RING_NUM_DESC)) {
	#endif
		nb_commit = nb_pkts;

		/* Store mbufs in sw_ring for later freeing */
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;
		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		/* ---- Phase 1: Job metadata MMIO to offset 0 ---- */
		volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

		#if DEFAULT_TX_RS_THRESH == 8
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
		#elif DEFAULT_TX_RS_THRESH == 16
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
		#elif DEFAULT_TX_RS_THRESH == 32
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
		#elif DEFAULT_TX_RS_THRESH == 64
		tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
		#endif

		txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH;
		txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
			(uint64_t)txq->dta_tx_completion_ring_base_iova +
			((uint64_t)tx_comp_id << 6));
		txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
		txq->zero_copy_job_packet[3] = 0;

		svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
		svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

		dta_reg_base += 8;  /* skip 64B, now points to Phase 2a desc region */

		/* ==== Main loop: 4 packets at a time ==== */
		for (i = 0; i + 4 <= nb_pkts; i += 4) {
			struct rte_mbuf **pkts = &tx_pkts[i];

			if (i + 8 <= nb_pkts) {
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 4], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 5], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 6], void *));
				rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[i + 7], void *));
			}

			uint8_t *rx0 = rte_pktmbuf_mtod(pkts[0], uint8_t *);
			uint8_t *rx1 = rte_pktmbuf_mtod(pkts[1], uint8_t *);
			uint8_t *rx2 = rte_pktmbuf_mtod(pkts[2], uint8_t *);
			uint8_t *rx3 = rte_pktmbuf_mtod(pkts[3], uint8_t *);

			uint16_t len0 = pkts[0]->data_len;
			uint16_t len1 = pkts[1]->data_len;
			uint16_t len2 = pkts[2]->data_len;
			uint16_t len3 = pkts[3]->data_len;

			/* Phase 2a: 4 packed descriptors */
			uint64_t desc_values[8] = {
				0, cmd_type | (uint64_t)len0,
				0, cmd_type | (uint64_t)len1,
				0, cmd_type | (uint64_t)len2,
				0, cmd_type | (uint64_t)len3
			};
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

			/* Phase 2b: raw data per packet slot */
			for (uint32_t off = 0; off < len0; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx0 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);
			}
			for (uint32_t off = 0; off < len1; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx1 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v);
			}
			for (uint32_t off = 0; off < len2; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx2 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24), v);
			}
			for (uint32_t off = 0; off < len3; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx3 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 32), v);
			}
		}

		/* ==== Remainder: 1, 2, or 3 leftover packets ==== */
		uint16_t rem = nb_pkts - i;

		if (rem == 1) {
			uint8_t *rx0 = rte_pktmbuf_mtod(tx_pkts[i], uint8_t *);
			uint16_t len0 = tx_pkts[i]->data_len;

			uint64_t desc_values[8] = { 0, cmd_type | (uint64_t)len0, 0, 0, 0, 0, 0, 0 };
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

			for (uint32_t off = 0; off < len0; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx0 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);
			}

		} else if (rem == 2) {
			uint8_t *rx0 = rte_pktmbuf_mtod(tx_pkts[i    ], uint8_t *);
			uint8_t *rx1 = rte_pktmbuf_mtod(tx_pkts[i + 1], uint8_t *);
			uint16_t len0 = tx_pkts[i    ]->data_len;
			uint16_t len1 = tx_pkts[i + 1]->data_len;

			uint64_t desc_values[8] = {
				0, cmd_type | (uint64_t)len0,
				0, cmd_type | (uint64_t)len1,
				0, 0, 0, 0
			};
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

			for (uint32_t off = 0; off < len0; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx0 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);
			}
			for (uint32_t off = 0; off < len1; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx1 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v);
			}

		} else if (rem == 3) {
			uint8_t *rx0 = rte_pktmbuf_mtod(tx_pkts[i    ], uint8_t *);
			uint8_t *rx1 = rte_pktmbuf_mtod(tx_pkts[i + 1], uint8_t *);
			uint8_t *rx2 = rte_pktmbuf_mtod(tx_pkts[i + 2], uint8_t *);
			uint16_t len0 = tx_pkts[i    ]->data_len;
			uint16_t len1 = tx_pkts[i + 1]->data_len;
			uint16_t len2 = tx_pkts[i + 2]->data_len;

			uint64_t desc_values[8] = {
				0, cmd_type | (uint64_t)len0,
				0, cmd_type | (uint64_t)len1,
				0, cmd_type | (uint64_t)len2,
				0, 0
			};
			svuint64_t desc = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);

			for (uint32_t off = 0; off < len0; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx0 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 8), v);
			}
			for (uint32_t off = 0; off < len1; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx1 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 16), v);
			}
			for (uint32_t off = 0; off < len2; off += 64) {
				svuint64_t v = svld1_u64(pg_64, (uint64_t *)(rx2 + off));
				svst1_u64(pg_64, (uint64_t *)(dta_reg_base + 24), v);
			}
		}

		/* ---- Update sw_ring head & free count ---- */
		txq->nb_dta_tx_ring_head += nb_commit;
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	/* ---- Step 2: Completion polling & free mbufs from sw_ring ---- */
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			#if DEFAULT_TX_FREE_THRESH >= 32
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 16
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 8
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

/* ============================================================
 * NTX Loopback Copy wrapper (E1000_DPDK_MODE == 7, txM2funcMode == 3)
 *
 * Splits nb_pkts into tx_rs_thresh-sized bursts, matching the
 * pattern of eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap.
 * ============================================================ */
uint16_t
eth_em_xmit_pkts_ntx_loopback_copy(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_ntx_loopback_copy_fixed_burst(
			tx_queue, &tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}


uint16_t eth_em_xmit_pkts_vec_sve512_blueflame(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		// macswap done at xmit function version
		// ret = eth_em_xmit_pkts_burst_sve512_macswap_blueflame(tx_queue, 
		// 						&tx_pkts[nb_tx], num);
		// macswap done at xmit function & not store to mbuf, txdesc version
		// ret = eth_em_xmit_pkts_burst_sve512_macswap_no_write_blueflame(tx_queue, 
		// 						&tx_pkts[nb_tx], num);
		// normal version
		ret = eth_em_xmit_pkts_burst_sve512_blueflame(tx_queue, 
								&tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

/*********************************************************************
 *
 *  TX prep functions
 *
 **********************************************************************/
uint16_t
eth_em_prep_pkts(__rte_unused void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	int i, ret;
	struct rte_mbuf *m;

	for (i = 0; i < nb_pkts; i++) {
		m = tx_pkts[i];

		/* Check some limitations for TSO in hardware */
		if (m->ol_flags & PKT_TX_TCP_SEG)
			if ((m->tso_segsz > EM_TSO_MAX_MSS) ||
					(m->l2_len + m->l3_len + m->l4_len >
					EM_TSO_MAX_HDRLEN)) {
				rte_errno = EINVAL;
				return i;
			}

		if (m->ol_flags & E1000_TX_OFFLOAD_NOTSUP_MASK) {
			rte_errno = ENOTSUP;
			return i;
		}

#ifdef RTE_LIBRTE_ETHDEV_DEBUG
		ret = rte_validate_tx_offload(m);
		if (ret != 0) {
			rte_errno = -ret;
			return i;
		}
#endif
		ret = rte_net_intel_cksum_prepare(m);
		if (ret != 0) {
			rte_errno = -ret;
			return i;
		}
	}

	return i;
}

/*********************************************************************
 *
 *  RX functions
 *
 **********************************************************************/

static inline uint32_t
em_rxd_pkt_info_to_pkt_type(uint16_t pkt_info)
{
	static const uint32_t
		ptype_table[EM_PACKET_TYPE_MAX] __rte_cache_aligned = {
		[EM_PACKET_TYPE_IPV4] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4,
		[EM_PACKET_TYPE_IPV4_EXT] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4_EXT,
		[EM_PACKET_TYPE_IPV6] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6,
		[EM_PACKET_TYPE_IPV4_IPV6] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6,
		[EM_PACKET_TYPE_IPV6_EXT] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6_EXT,
		[EM_PACKET_TYPE_IPV4_IPV6_EXT] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6_EXT,
		[EM_PACKET_TYPE_IPV4_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_L4_TCP,
		[EM_PACKET_TYPE_IPV6_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6 | RTE_PTYPE_L4_TCP,
		[EM_PACKET_TYPE_IPV4_IPV6_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6 | RTE_PTYPE_INNER_L4_TCP,
		[EM_PACKET_TYPE_IPV6_EXT_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6_EXT | RTE_PTYPE_L4_TCP,
		[EM_PACKET_TYPE_IPV4_IPV6_EXT_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6_EXT | RTE_PTYPE_INNER_L4_TCP,
		[EM_PACKET_TYPE_IPV4_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_L4_UDP,
		[EM_PACKET_TYPE_IPV6_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6 | RTE_PTYPE_L4_UDP,
		[EM_PACKET_TYPE_IPV4_IPV6_UDP] =  RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6 | RTE_PTYPE_INNER_L4_UDP,
		[EM_PACKET_TYPE_IPV6_EXT_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6_EXT | RTE_PTYPE_L4_UDP,
		[EM_PACKET_TYPE_IPV4_IPV6_EXT_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6_EXT | RTE_PTYPE_INNER_L4_UDP,
		[EM_PACKET_TYPE_IPV4_SCTP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_L4_SCTP,
		[EM_PACKET_TYPE_IPV4_EXT_SCTP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4_EXT | RTE_PTYPE_L4_SCTP,
	};
	if (unlikely(pkt_info & E1000_RXDADV_PKTTYPE_ETQF))
		return RTE_PTYPE_UNKNOWN;

	pkt_info = (pkt_info >> EM_PACKET_TYPE_SHIFT) & EM_PACKET_TYPE_MASK;

	return ptype_table[pkt_info];
}

static inline uint64_t
rx_desc_hlen_type_rss_to_pkt_flags(struct em_rx_queue *rxq, uint32_t hl_tp_rs)
{
	uint64_t pkt_flags = ((hl_tp_rs & 0x0F) == 0) ? 0 : PKT_RX_RSS_HASH;

	RTE_SET_USED(rxq);
	return pkt_flags;
}

static inline uint64_t
rx_desc_status_to_pkt_flags(uint32_t rx_status)
{
	uint64_t pkt_flags;

	/* Check if VLAN present */
	pkt_flags = ((rx_status & E1000_RXD_STAT_VP) ?
		PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED : 0);

	return pkt_flags;
}

static inline uint64_t
rx_desc_error_to_pkt_flags(uint32_t rx_error)
{
	/*
	 * Bit 30: IPE, IPv4 checksum error
	 * Bit 29: L4I, L4I integrity error
	 */

	static uint64_t error_to_pkt_flags_map[4] = {
		PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,
		PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,
		PKT_RX_IP_CKSUM_BAD | PKT_RX_L4_CKSUM_GOOD,
		PKT_RX_IP_CKSUM_BAD | PKT_RX_L4_CKSUM_BAD
	};
	return error_to_pkt_flags_map[(rx_error >>
		E1000_RXD_ERR_CKSUM_BIT) & E1000_RXD_ERR_CKSUM_MSK];
}

uint16_t
eth_em_recv_pkts(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	// volatile struct e1000_rx_desc *rx_ring;
	// volatile struct e1000_rx_desc *rxdp;
	volatile union e1000_adv_rx_desc *rx_ring;
	volatile union e1000_adv_rx_desc *rxdp;
	struct em_rx_queue *rxq;
	struct em_rx_entry *sw_ring;
	struct em_rx_entry *rxe;
	struct rte_mbuf *rxm;
	struct rte_mbuf *nmb;
	// struct e1000_rx_desc rxd;
	union e1000_adv_rx_desc rxd;
	uint64_t dma_addr;
	uint32_t staterr;
	uint32_t hlen_type_rss;
	uint16_t pkt_len;
	uint16_t rx_id;
	uint16_t nb_rx;
	uint16_t nb_hold;
	uint8_t status;
	uint64_t pkt_flags;
	rxq = rx_queue;

	nb_rx = 0;
	nb_hold = 0;
	rx_id = rxq->rx_tail;
	rx_ring = rxq->rx_ring;
	sw_ring = rxq->sw_ring;
	while (nb_rx < nb_pkts) {
		/*
		 * The order of operations here is important as the DD status
		 * bit must not be read after any other descriptor fields.
		 * rx_ring and rxdp are pointing to volatile data so the order
		 * of accesses cannot be reordered by the compiler. If they were
		 * not volatile, they could be reordered which could lead to
		 * using invalid descriptor fields when read from rxd.
		 */
		rxdp = &rx_ring[rx_id];
		staterr = rxdp->wb.upper.status_error;
		if (! (staterr & rte_cpu_to_le_32(E1000_RXD_STAT_DD)))
			break;
		rxd = *rxdp;

		/*
		 * End of packet.
		 *
		 * If the E1000_RXD_STAT_EOP flag is not set, the RX packet is
		 * likely to be invalid and to be dropped by the various
		 * validation checks performed by the network stack.
		 *
		 * Allocate a new mbuf to replenish the RX ring descriptor.
		 * If the allocation fails:
		 *    - arrange for that RX descriptor to be the first one
		 *      being parsed the next time the receive function is
		 *      invoked [on the same queue].
		 *
		 *    - Stop parsing the RX ring and return immediately.
		 *
		 * This policy do not drop the packet received in the RX
		 * descriptor for which the allocation of a new mbuf failed.
		 * Thus, it allows that packet to be later retrieved if
		 * mbuf have been freed in the mean time.
		 * As a side effect, holding RX descriptors instead of
		 * systematically giving them back to the NIC may lead to
		 * RX ring exhaustion situations.
		 * However, the NIC can gracefully prevent such situations
		 * to happen by sending specific "back-pressure" flow control
		 * frames to its peer(s).
		 */
		PMD_RX_LOG(DEBUG, "port_id=%u queue_id=%u rx_id=%u "
			   "status=0x%x pkt_len=%u",
			   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
			   (unsigned) rx_id, (unsigned) staterr,
			   (unsigned) rte_le_to_cpu_16(rxd.wb.upper.length));

		nmb = rte_mbuf_raw_alloc(rxq->mb_pool);
		if (nmb == NULL) {
			PMD_RX_LOG(DEBUG, "RX mbuf alloc failed port_id=%u "
				   "queue_id=%u",
				   (unsigned) rxq->port_id,
				   (unsigned) rxq->queue_id);
			rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed++;
			break;
		}

		nb_hold++;
		rxe = &sw_ring[rx_id];
		rx_id++;
		if (rx_id == rxq->nb_rx_desc)
			rx_id = 0;

		/* Prefetch next mbuf while processing current one. */
		rte_em_prefetch(sw_ring[rx_id].mbuf);

		/*
		 * When next RX descriptor is on a cache-line boundary,
		 * prefetch the next 4 RX descriptors and the next 8 pointers
		 * to mbufs.
		 */
		if ((rx_id & 0x3) == 0) {
			rte_em_prefetch(&rx_ring[rx_id]);
			rte_em_prefetch(&sw_ring[rx_id]);
		}

		/* Rearm RXD: attach new mbuf and reset status to zero. */

		rxm = rxe->mbuf;
		rxe->mbuf = nmb;
		dma_addr =
			rte_cpu_to_le_64(rte_mbuf_data_iova_default(nmb));
		
		rxdp->read.hdr_addr = 0;
		rxdp->read.pkt_addr = dma_addr;

		/*
		 * Initialize the returned mbuf.
		 * 1) setup generic mbuf fields:
		 *    - number of segments,
		 *    - next segment,
		 *    - packet length,
		 *    - RX port identifier.
		 * 2) integrate hardware offload data, if any:
		 *    - RSS flag & hash,
		 *    - IP checksum flag,
		 *    - VLAN TCI, if any,
		 *    - error flags.
		 */
		pkt_len = (uint16_t) (rte_le_to_cpu_16(rxd.wb.upper.length) - 
				rxq->crc_len);
		rxm->data_off = RTE_PKTMBUF_HEADROOM;
		rte_packet_prefetch((char *)rxm->buf_addr + rxm->data_off);
		rxm->nb_segs = 1;
		rxm->next = NULL;
		rxm->pkt_len = pkt_len;
		rxm->data_len = pkt_len;
		rxm->port = rxq->port_id;

		rxm->hash.rss = rxd.wb.lower.hi_dword.rss;
		hlen_type_rss = rte_le_to_cpu_32(rxd.wb.lower.lo_dword.data);

		/*
		 * The vlan_tci field is only valid when PKT_RX_VLAN is
		 * set in the pkt_flags field and must be in CPU byte order.
		 */		
		if ((staterr & rte_cpu_to_le_32(E1000_RXDEXT_STATERR_LB)) &&
				(rxq->flags & 0x01)) {
			rxm->vlan_tci = rte_be_to_cpu_16(rxd.wb.upper.vlan);
		} else {
			rxm->vlan_tci = rte_le_to_cpu_16(rxd.wb.upper.vlan);
		}

		pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, hlen_type_rss);
		pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(staterr);
		pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(staterr);
		rxm->ol_flags = pkt_flags;
		rxm->packet_type = em_rxd_pkt_info_to_pkt_type(rxd.wb.lower.
						lo_dword.hs_rss.pkt_info);
		/*
		 * Store the mbuf address into the next entry of the array
		 * of returned packets.
		 */
		rx_pkts[nb_rx++] = rxm;
	}
	rxq->rx_tail = rx_id;

	/*
	 * If the number of free RX descriptors is greater than the RX free
	 * threshold of the queue, advance the Receive Descriptor Tail (RDT)
	 * register.
	 * Update the RDT with the value of the last processed RX descriptor
	 * minus 1, to guarantee that the RDT register is never equal to the
	 * RDH register, which creates a "full" ring situtation from the
	 * hardware point of view...
	 */
	nb_hold = (uint16_t) (nb_hold + rxq->nb_rx_hold);
	if (nb_hold > rxq->rx_free_thresh) {
		PMD_RX_LOG(DEBUG, "port_id=%u queue_id=%u rx_tail=%u "
			   "nb_hold=%u nb_rx=%u",
			   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
			   (unsigned) rx_id, (unsigned) nb_hold,
			   (unsigned) nb_rx);
		rx_id = (uint16_t) ((rx_id == 0) ?
			(rxq->nb_rx_desc - 1) : (rx_id - 1));
		E1000_PCI_REG_WRITE(rxq->rdt_reg_addr, rx_id); // TODO - gem5, set rdt_reg_addr to print logs
		nb_hold = 0;
	}
	rxq->nb_rx_hold = nb_hold;

	struct rte_ether_hdr *eth_hdr;
	struct rte_mbuf *mb;
	int i;
	for (i = 0; i < nb_rx; i++) {
		mb = rx_pkts[i];
		eth_hdr = rte_pktmbuf_mtod(mb, struct rte_ether_hdr *);
	}
	
	return nb_rx;
}

#define EM_DESCS_PER_LOOP_SVE512 8

#define PG8_ALLBIT        svptrue_b8()
#define PG16_128BIT		svwhilelt_b16(0, 8)
#define PG16_256BIT		svwhilelt_b16(0, 16)
#define PG16_ALLBIT		svptrue_b16()
#define PG32_256BIT		svwhilelt_b32(0, 8)
#define PG32_ALLBIT		svptrue_b32()
#define PG64_64BIT		svwhilelt_b64(0, 1)
#define PG64_128BIT		svwhilelt_b64(0, 2)
#define PG64_256BIT		svwhilelt_b64(0, 4)
#define PG64_ALLBIT		svptrue_b64()

#define DESC_SIZE      16

#define DESC_FIELD_PKTADDR 0 // u64
#define DESC_FIELD_HDRADDR 8 // u64

#define DESC_FIELD_HLEN_TYPE_RSS 0 //u32 - to get pkt_info, have to use lower 16 bits
#define DESC_FIELD_RSS 4 // u32
#define DESC_FIELD_STATERR 8 // u32
#define DESC_FIELD_XLEN 12 // u16
#define DESC_FIELD_VLAN 14 // u16

typedef struct {
	uint32_t staterr[EM_DESCS_PER_LOOP_SVE512];
	uint32_t hlen_type_rss[EM_DESCS_PER_LOOP_SVE512];
} EM_SVE_KEY_FIELD_S;

static inline void
eth_em_rx_prefetch_mbuf_sve(struct em_rx_entry *sw_ring)
{
	// Use scalar version, as gem5 doesn't support prf[] instruction
	for (int i = 0; i < 8; i++) {
		rte_prefetch0((void *)sw_ring[i].mbuf); // prefetch to L1 $
	}
	// svuint64_t prf1st = svld1_u64(PG64_256BIT, (uint64_t *)&sw_ring[0]); // 4 mbuf pointers
	// svuint64_t prf2st = svld1_u64(PG64_256BIT, (uint64_t *)&sw_ring[4]); // 4 mbuf pointers
	// svprfd_gather_u64base(PG64_256BIT, prf1st, SV_PLDL1KEEP); // Prefetch mbuf's part to L1 $
	// svprfd_gather_u64base(PG64_256BIT, prf2st, SV_PLDL1KEEP); // Prefetch mbuf's part to L1 $
}

static inline void
eth_em_rx_prefetch_metadata(struct rte_mbuf *metadata_ring)
{
	for (int i = 0; i < 8; i++) {
		rte_prefetch0((void *)&metadata_ring[i]);
	}
}

static inline void
eth_em_rx_prefetch_contiguous_data(volatile uint8_t *dta_contiguous_data,
                                   uint16_t packet_size)
{
    for (int i = 0; i < 8; i++) {
        rte_prefetch0((void *)(dta_contiguous_data + i * packet_size));
    }
}

static inline uint16_t 
_eth_em_recv_raw_pkts_vec_sve512(struct em_rx_queue *rxq, 
	struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
// #define XLEN_ADJUST_LEN		32
// #define RSS_ADJUST_LEN		16
// #define GEN_VLD_U8_ZIP_INDEX	svindex_s8(28, -4)
#define XLEN_ADJUST_LEN		64
#define RSS_ADJUST_LEN		32
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(60, -4)
	uint16_t rx_id = rxq->rx_tail;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp2;
	EM_SVE_KEY_FIELD_S key_field;
	uint64_t desc_valid_num_arr[2];
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;

	uint16_t xlen_adjust[XLEN_ADJUST_LEN] = {
		0,  0xffff, 1,  0xffff,    /* 1st mbuf: xlen */
		2,  0xffff, 3,  0xffff,    /* 2st mbuf: xlen */
		4,  0xffff, 5,  0xffff,    /* 3st mbuf: xlen */
		6,  0xffff, 7,  0xffff,    /* 4st mbuf: xlen */
		8,  0xffff, 9,  0xffff,    /* 5st mbuf: xlen */
		10, 0xffff, 11, 0xffff,    /* 6st mbuf: xlen */
		12, 0xffff, 13, 0xffff,    /* 7st mbuf: xlen */
		14, 0xffff, 15, 0xffff,    /* 8st mbuf: xlen */
		16, 0xffff, 17, 0xffff,    /* 9st mbuf: xlen */
		18, 0xffff, 19, 0xffff,    /* 10st mbuf: xlen */
		20, 0xffff, 21, 0xffff,    /* 11st mbuf: xlen */
		22, 0xffff, 23, 0xffff,    /* 12st mbuf: xlen */
		24, 0xffff, 25, 0xffff,    /* 13st mbuf: xlen */
		26, 0xffff, 27, 0xffff,    /* 14st mbuf: xlen */
		28, 0xffff, 29, 0xffff,    /* 15st mbuf: xlen */
		30, 0xffff, 31, 0xffff     /* 16st mbuf: xlen */
	};

	uint32_t rss_adjust[RSS_ADJUST_LEN] = {
		0, 0xffff,        /* 1st mbuf: rss */
		1, 0xffff,        /* 2st mbuf: rss */
		2, 0xffff,        /* 3st mbuf: rss */
		3, 0xffff,        /* 4st mbuf: rss */
		4, 0xffff,        /* 5st mbuf: rss */
		5, 0xffff,        /* 6st mbuf: rss */
		6, 0xffff,        /* 7st mbuf: rss */
		7, 0xffff,        /* 8st mbuf: rss */
		8, 0xffff,        /* 9st mbuf: rss */
		9, 0xffff,        /* 10st mbuf: rss */
		10, 0xffff,       /* 11st mbuf: rss */
		11, 0xffff,       /* 12st mbuf: rss */
		12, 0xffff,       /* 13st mbuf: rss */
		13, 0xffff,       /* 14st mbuf: rss */
		14, 0xffff,       /* 15st mbuf: rss */
		15, 0xffff        /* 16st mbuf: rss */
	};

	svuint16_t xlen_tbl1 = svld1_u16(PG16_ALLBIT, xlen_adjust);
	svuint16_t xlen_tbl2 = svld1_u16(PG16_ALLBIT, &xlen_adjust[32]);
	svuint32_t rss_tbl1 = svld1_u32(PG32_ALLBIT, rss_adjust);
	svuint32_t rss_tbl2 = svld1_u32(PG32_ALLBIT, &rss_adjust[16]);

	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
					rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t vld_clz, mbp1st, mbp2st, mbuf_init;
		svuint64_t xlen1st, xlen2st, rss1st, rss2st, vlan1st, vlan2st, xlen_vlan_1st, xlen_vlan_2st;
		svuint32_t hlen_type_rss, vld, vld2, xlen_vlan, rss, xlen, vlan;
		svuint8_t  vld_u8;

		/* Calculate how many desc. valid: part 1*/
		vld = svld1_gather_u32offset_u32(PG32_ALLBIT,
			(uint32_t *)rxdp,
			svindex_u32(DESC_FIELD_STATERR, DESC_SIZE)); //16 status_error

		vld2 = svlsl_n_u32_z(PG32_ALLBIT, vld, 30); // << (32-1-1), 32-bit staterr, 1-bit DD bit, 1-bif offset
		vld2 = svreinterpret_u32_s32(svasr_n_s32_z(PG32_ALLBIT, svreinterpret_s32_u32(vld2), 31)); // >> (32-1). Shift to get only DD-bit

		/* load 8 mbuf pointer */
		mbp1st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos]);

		/* Calculate how many desc. valid: part 2*/
		vld_u8 = svtbl_u8(svreinterpret_u8_u32(vld2),
					svreinterpret_u8_s8(GEN_VLD_U8_ZIP_INDEX));
		vld_clz = svnot_u64_z(PG64_128BIT, svreinterpret_u64_u8(vld_u8));
		vld_clz = svclz_u64_z(PG64_128BIT, vld_clz);
		svst1_u64(PG64_128BIT, (uint64_t*)&desc_valid_num_arr, vld_clz);
		desc_valid_num = desc_valid_num_arr[0] + desc_valid_num_arr[1];
		desc_valid_num /= 8; //8-bits

		/* load 8 more mbuf pointer */
		mbp2st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos + 8]);

		/* use offset to control below data load oper ordering */
		offset = rxq->offset_table[desc_valid_num];
		rxdp2 = rxdp + offset;

		/* store 8 mbuf pointer into rx_pkts */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		/* load key field to vector reg */
		hlen_type_rss = svld1_gather_u32offset_u32(PG32_ALLBIT, (uint32_t *)rxdp2,
				svindex_u32(DESC_FIELD_HLEN_TYPE_RSS, DESC_SIZE)); // 16 hlen_type_rss
		rss = svld1_gather_u32offset_u32(PG32_ALLBIT, (uint32_t *)rxdp2,
				svindex_u32(DESC_FIELD_RSS, DESC_SIZE)); // 16 hlen_type_rss
		
		/* store 8 mbuf pointer into rx_pkts again */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos + 8], mbp2st);
		
		/* load xlen_vlan to extract datalen, pktlen and vlan*/
		xlen_vlan = svld1_gather_u32offset_u32(PG32_ALLBIT, (uint32_t *)rxdp2,
							svindex_u32(DESC_FIELD_XLEN, DESC_SIZE)); // 16 xlen_vlan
		xlen = svand_n_u32_z(PG32_ALLBIT, xlen_vlan, 0x0000FFFF); // extract lower 16 bits
		vlan = svlsr_n_u32_z(PG32_ALLBIT, xlen_vlan, 16); // extract upper 16 bits

		/* store key field to stash buffer */
		svst1_u32(PG32_ALLBIT, (uint32_t *)key_field.hlen_type_rss, hlen_type_rss);
		svst1_u32(PG32_ALLBIT, (uint32_t *)key_field.staterr, vld);

		/* sub crc_len for xlen */
		xlen = svsub_n_u32_z(PG32_ALLBIT, xlen, rxq->crc_len);

		/* init mbuf_initializer */
		mbuf_init = svdup_n_u64((uint64_t)rxq->mbuf_initializer);

		/* Make datalen, pktlen, vlan and rss */    
		rss1st = svreinterpret_u64_u32(
			svtbl_u32(svreinterpret_u32_u32(rss), rss_tbl1)); // 8 64-bit
		rss2st = svreinterpret_u64_u32(
			svtbl_u32(svreinterpret_u32_u32(rss), rss_tbl2)); // 8 64-bit
		
		xlen1st = svreinterpret_u64_u16(
			svtbl_u16(svreinterpret_u16_u32(xlen), xlen_tbl1)); // 8 64-bit
		xlen2st = svreinterpret_u64_u16(
			svtbl_u16(svreinterpret_u16_u32(xlen), xlen_tbl2)); // 8 64-bit

		vlan1st = svreinterpret_u64_u16(
				svtbl_u16(svreinterpret_u16_u32(vlan), xlen_tbl1));
		vlan2st = svreinterpret_u64_u16(
				svtbl_u16(svreinterpret_u16_u32(vlan), xlen_tbl2));

		/* Make 64-bit pktlen_datalen_vlantci */
		xlen_vlan_1st = svorr_u64_z(PG64_ALLBIT,
			svlsl_n_u64_z(PG64_ALLBIT, vlan1st, 48), // VLAN_TCI MSB 16 bit
			svorr_u64_z(PG64_ALLBIT,
				svlsl_n_u64_z(PG64_ALLBIT, xlen1st, 32), // DATA_LEN Next MSB 16bit
				xlen1st)); // PKT_LEN LSB 32bit
		xlen_vlan_2st = svorr_u64_z(PG64_ALLBIT,
			svlsl_n_u64_z(PG64_ALLBIT, vlan2st, 48), // VLAN_TCI MSB 16 bit
			svorr_u64_z(PG64_ALLBIT,
				svlsl_n_u64_z(PG64_ALLBIT, xlen2st, 32), // DATA_LEN Next MSB 16bit
				xlen2st)); // PKT_LEN LSB 32bit

		/* save mbuf_initializer */
		svst1_scatter_u64base_offset_u64(PG64_ALLBIT, mbp1st,
			offsetof(struct rte_mbuf, rearm_data), mbuf_init);
		svst1_scatter_u64base_offset_u64(PG64_ALLBIT, mbp2st,
			offsetof(struct rte_mbuf, rearm_data), mbuf_init);
		
		/* save datalen,pktlen,vlan and rss */
		svst1_scatter_u64base_offset_u64(PG64_ALLBIT, mbp1st,
			offsetof(struct rte_mbuf, pkt_len), xlen_vlan_1st);
		svst1_scatter_u64base_offset_u64(PG64_ALLBIT, mbp1st,
			offsetof(struct rte_mbuf, hash.rss), rss1st);
		svst1_scatter_u64base_offset_u64(PG64_ALLBIT, mbp2st,
			offsetof(struct rte_mbuf, pkt_len), xlen_vlan_2st);
		svst1_scatter_u64base_offset_u64(PG64_ALLBIT, mbp2st,
			offsetof(struct rte_mbuf, hash.rss), rss2st);   
		
		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);

		for (uint64_t i = 0; i < desc_valid_num; i++) {
			uint64_t pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, key_field.hlen_type_rss[i]);
			pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(key_field.staterr[i]);
			pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(key_field.staterr[i]);
			rx_pkts[pos + i]->ol_flags = pkt_flags;
			rx_pkts[pos + i]->packet_type = em_rxd_pkt_info_to_pkt_type((uint16_t)(key_field.hlen_type_rss[i]));
		}

		eth_em_rx_prefetch_mbuf_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);

		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	rxq->rx_tail += nb_rx;
	rxq->rxrearm_nb += nb_rx;
	if (rxq->rx_tail >= rxq->nb_rx_desc)
		rxq->rx_tail = 0;

	return nb_rx;
}

static inline uint16_t 
_eth_em_recv_raw_pkts_vec_sve512_eff(struct em_rx_queue *rxq, 
	struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
	// To use the style used in ice driver.
	// Tend to use less scatter/gather load/store instructions
	// and instead use more svtbl instructions
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(56, -8)
#define MBUF_REARM_OFFSET offsetof(struct rte_mbuf, data_off)
    uint16_t rx_id = rxq->rx_tail;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;

	uint8_t shuffle_idx[64];
    for (int i = 0; i < 4; i++) {
        int base = i * 16;      // descriptor i's starting byte offset

        int dst = i * 16;       // mbuf i's starting byte offset (0, 16, 32, 48)

        // packet_type: 4B → Not now (0xFF)
        shuffle_idx[dst + 0] = 0xFF;
        shuffle_idx[dst + 1] = 0xFF;
        shuffle_idx[dst + 2] = 0xFF;
        shuffle_idx[dst + 3] = 0xFF;

        // pkt_len: 2B (desc offset 12–13)
        shuffle_idx[dst + 4] = base + 12;
        shuffle_idx[dst + 5] = base + 13;

        // padding or skip
        shuffle_idx[dst + 6] = 0xFF;
        shuffle_idx[dst + 7] = 0xFF;

        // data_len: 2B (same as pkt_len)
        shuffle_idx[dst + 8] = base + 12;
        shuffle_idx[dst + 9] = base + 13;

        // vlan_tci: 2B (offset 14–15)
        shuffle_idx[dst + 10] = base + 14;
        shuffle_idx[dst + 11] = base + 15;

        // rss: 4B - Not now (0xFF)
        shuffle_idx[dst + 12] = base + 4;
        shuffle_idx[dst + 13] = base + 5;
        shuffle_idx[dst + 14] = base + 6;
        shuffle_idx[dst + 15] = base + 7;
    }
    svuint8_t desc_to_mbuf_vec = svld1(PG8_ALLBIT, shuffle_idx);

    // 2. extract each uint64_t element from svuint64_t vector
    svuint64_t indices = svindex_u64(0, 1); // [0, 1, 2, 3, 4, 5, 6, 7, ...]
    svbool_t pg_64_p0_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 0);
    svbool_t pg_64_p1_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 1);
    svbool_t pg_64_p2_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 2);
    svbool_t pg_64_p3_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 3);
    svbool_t pg_64_p4_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 4);
    svbool_t pg_64_p5_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 5);
    svbool_t pg_64_p6_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 6);
    svbool_t pg_64_p7_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 7);

    // extract 16-bit pkt_info from svuint16_t vector
    svuint16_t indices16 = svindex_u16(0, 1);
    svbool_t pg_pktinfo_0 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 0);
    svbool_t pg_pktinfo_1 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 8);
    svbool_t pg_pktinfo_2 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 16);
    svbool_t pg_pktinfo_3 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 24);

	// 4. to sub crc from pkt_len & data_len
    int32_t crc_pattern[16] = {
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0
    };
    svint32_t crc_adjust = svld1_s32(PG32_ALLBIT, crc_pattern);
	// 5. to extract pkt_info (4:10) from 128-bit (16B) descriptor
    const uint16_t pktinfo_mask_arr[32] = {
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
    };
    svuint16_t pktinfo_mask = svld1_u16(PG16_ALLBIT, pktinfo_mask_arr);

    // To insert pkt_type into mbuf
    // Activate only (0~3, 16~19, 32~35, 48~51)
    uint8_t pkt_mask_bytes[64] = {0};
    for (int i = 0; i < 4; i++) {
        int base = i * 16;
        pkt_mask_bytes[base + 0] = 0xFF;
        pkt_mask_bytes[base + 1] = 0xFF;
        pkt_mask_bytes[base + 2] = 0xFF;
        pkt_mask_bytes[base + 3] = 0xFF;
    }
    svbool_t blend_pred = svcmpeq_u8(PG8_ALLBIT, svld1_u8(PG8_ALLBIT, pkt_mask_bytes), svdup_u8(0xFF));

    uint32_t tbl_idx0_3_1st[16] = {
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx0_3_1st);
    uint32_t tbl_idx4_7_1st[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx4_7_1st);

    uint32_t tbl_idx0_3_2nd[16] = {// 2,6,10,14
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx0_3_2nd);
    uint32_t tbl_idx4_7_2nd[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx4_7_2nd);

    // 3-bit index table: bit 0 = vlan, bit 1-2 = checksum error
    static const uint64_t vlan_cksum_flags_tbl[8] = {
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                           // 000
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                            // 001
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                           // 010
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD,                            // 011
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                       // 100
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                        // 101
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                       // 110
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD                         // 111
    };
    svuint64_t vlan_cksum_tbl_vec = svld1_u64(PG64_ALLBIT, vlan_cksum_flags_tbl);

    static const uint64_t rss_flags_tbl[2] = {
        0,
        PKT_RX_RSS_HASH
    };
    svuint64_t rss_tbl_vec = svld1_u64(PG64_128BIT, rss_flags_tbl);

    // mbuf initializer - 256-bit
    static uint64_t mbuf_initializer[4] = { 
        0, 0, 0, 0
    };
    mbuf_initializer[0] = rxq->mbuf_initializer;
    svuint64_t mbuf_init_vec = svld1_u64(PG64_256BIT, mbuf_initializer);

    svbool_t blend_pred_1st_lane = svcmpeq_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[1]
    svbool_t blend_pred_2_3_lane = svcmpgt_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[2,3]
	// initialization end
	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t dd_clz, mbp1st;
		svuint8_t  dd_0_7_u8;
		svuint64_t desc_data0_3, desc_data4_7, rearm0, rearm1, rearm2, rearm3, rearm4, rearm5, rearm6, rearm7;
		svuint64_t ptype0, ptype1, ptype2, ptype3, ptype4, ptype5, ptype6, ptype7;
		svuint8_t mbuf_ptype_0_3, mbuf_ptype_4_7;
		svuint16_t pktinfo_0_3, pktinfo_4_7;
		uint16_t pktinfo0, pktinfo1, pktinfo2, pktinfo3, pktinfo4, pktinfo5, pktinfo6, pktinfo7;

		// Load 64B aligned data for 4 descriptors
		desc_data0_3 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0]);
		desc_data4_7 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4]);
		
		/* load 8 mbuf pointer */
		mbp1st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos]);

		/* store 8 mbuf pointer into rx_pkts */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		// convert descriptors 0-7 into mbufs, re-arrange fields.
		mbuf_ptype_0_3 = svtbl_u8(svreinterpret_u8_u64(desc_data0_3), desc_to_mbuf_vec);
		mbuf_ptype_4_7 = svtbl_u8(svreinterpret_u8_u64(desc_data4_7), desc_to_mbuf_vec);

		// sub crc_len
		mbuf_ptype_0_3 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_0_3), crc_adjust));
		mbuf_ptype_4_7 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_4_7), crc_adjust));

		// extract pkt_info (4:10) from 128-bit (16B) descriptor svuint16_t
		pktinfo_0_3 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT, 
			svreinterpret_u16_u64(desc_data0_3), pktinfo_mask), 4);
		pktinfo_4_7 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT,
			svreinterpret_u16_u64(desc_data4_7), pktinfo_mask), 4);
		
		pktinfo0 = svlastb_u16(pg_pktinfo_0, pktinfo_0_3);
		pktinfo1 = svlastb_u16(pg_pktinfo_1, pktinfo_0_3);
		pktinfo2 = svlastb_u16(pg_pktinfo_2, pktinfo_0_3);
		pktinfo3 = svlastb_u16(pg_pktinfo_3, pktinfo_0_3);
		pktinfo4 = svlastb_u16(pg_pktinfo_0, pktinfo_4_7);
		pktinfo5 = svlastb_u16(pg_pktinfo_1, pktinfo_4_7);
		pktinfo6 = svlastb_u16(pg_pktinfo_2, pktinfo_4_7);
		pktinfo7 = svlastb_u16(pg_pktinfo_3, pktinfo_4_7);

		uint32_t ptypes_scalar0_3[16] = {
			ptype_tbl[pktinfo0], 0, 0, 0,
			ptype_tbl[pktinfo1], 0, 0, 0,
			ptype_tbl[pktinfo2], 0, 0, 0,
			ptype_tbl[pktinfo3], 0, 0, 0
		};
		uint32_t ptypes_scalar4_7[16] = {
			ptype_tbl[pktinfo4], 0, 0, 0,
			ptype_tbl[pktinfo5], 0, 0, 0,
			ptype_tbl[pktinfo6], 0, 0, 0,
			ptype_tbl[pktinfo7], 0, 0, 0
		};

		svuint8_t ptype_vec0_3 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar0_3);
		svuint8_t ptype_vec4_7 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar4_7);

		// blend ptype into mbuf_ptype
		mbuf_ptype_0_3 = svsel_u8(blend_pred, ptype_vec0_3, mbuf_ptype_0_3);
		mbuf_ptype_4_7 = svsel_u8(blend_pred, ptype_vec4_7, mbuf_ptype_4_7);

		// mbuf_ptype_0_3
		svuint64_t mbuf_ptype_0_3_u64 = svreinterpret_u64_u8(mbuf_ptype_0_3);
		ptype0 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 6); //rotate ptype0 to be located at lane[2:3]
		ptype1 = mbuf_ptype_0_3_u64;
		ptype2 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 2);
		ptype3 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 4);

		// mbuf_ptype_4_7
		svuint64_t mbuf_ptype_4_7_u64 = svreinterpret_u64_u8(mbuf_ptype_4_7);
		ptype4 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 6);
		ptype5 = mbuf_ptype_4_7_u64;
		ptype6 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 2);
		ptype7 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 4);

		// To extract bit 15 from pkt_info & bit 8, 29, 30 from status_error
		// 1. reinterpret to 32-bit view
		svuint32_t desc_data0_3_u32 = svreinterpret_u32_u64(desc_data0_3);
		svuint32_t desc_data4_7_u32 = svreinterpret_u32_u64(desc_data4_7);

		// 2. bit 15 from lo_dword.data
		svuint32_t rss_mask = svdup_n_u32(1 << 15);
		svbool_t sel_pred = svwhilelt_b32(0, 8);
		// extract .data from index 0, 4, 8, 12 (desc 0, 1, 2, 3)
		svuint32_t data_fields_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_0_7 = svsel_u32(sel_pred, data_fields_0_3, data_fields_4_7); //concatenate desc0-7 data
		
		// 3. bit 8, 29, 30 from status_error (index 2, 6, 10, 14)
		svuint32_t status_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_0_7 = svsel_u32(sel_pred, status_0_3, status_4_7); //concatenate desc0-7 status

		// 1. merge mbuf_init & mbuf_ptype
		rearm0 = svsel_u64(blend_pred_2_3_lane, ptype0, mbuf_init_vec);
		rearm1 = svsel_u64(blend_pred_2_3_lane, ptype1, mbuf_init_vec);
		rearm2 = svsel_u64(blend_pred_2_3_lane, ptype2, mbuf_init_vec);
		rearm3 = svsel_u64(blend_pred_2_3_lane, ptype3, mbuf_init_vec);
		rearm4 = svsel_u64(blend_pred_2_3_lane, ptype4, mbuf_init_vec);
		rearm5 = svsel_u64(blend_pred_2_3_lane, ptype5, mbuf_init_vec);
		rearm6 = svsel_u64(blend_pred_2_3_lane, ptype6, mbuf_init_vec);
		rearm7 = svsel_u64(blend_pred_2_3_lane, ptype7, mbuf_init_vec);

		// extract bit 15 and mask to 1-bit
		svuint32_t rss_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, data_fields_0_7, rss_mask), 15);
		// VLAN bit 8
		svuint32_t vlan_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, status_0_7, svdup_n_u32(1 << 8)), 8);
		// IP/L4 checksum 29, 30 -> shift 29, mask 0b11
		svuint32_t ip_l4_cksum_0_7 = svlsr_n_u32_x(PG32_ALLBIT, status_0_7, 29);
		ip_l4_cksum_0_7 = svand_u32_x(PG32_ALLBIT, ip_l4_cksum_0_7, svdup_n_u32(0b11));

		// 4. extract rss flag from rss field
		svuint64_t rss_flags = svtbl_u64(rss_tbl_vec, svreinterpret_u64_u32(rss_0_7));

		// 5. merge vlan, ip_l4_cksum into one 32-bit vector // 0-1 bit: ip_l4_cksum, 2 bit: vlan 
		svuint32_t vlan_ip_l4_cksum_0_7 = svorr_u32_x(PG32_ALLBIT,
											svlsl_n_u32_x(PG32_ALLBIT, vlan_0_7, 2),
											ip_l4_cksum_0_7);
		svuint64_t vlan_cksum_flags = svtbl_u64(vlan_cksum_tbl_vec, svreinterpret_u64_u32(vlan_ip_l4_cksum_0_7));

		// 6. merge vlan_cksum_flags, rss_flags into one 64-bit vector
		svuint64_t ol_flags_0_7 = svorr_u64_x(PG64_ALLBIT, rss_flags, vlan_cksum_flags);

		// merge 0-63bit:rearm data (rxq->mbuf_initializer), 64-127bit:ol_flags, 128-255bit:mbuf_ptype
		// 1. rearm & ol_flags_0_7 merge
		rearm0 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 7), rearm0);
		rearm1 = svsel_u64(blend_pred_1st_lane, ol_flags_0_7, rearm1);
		rearm2 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 1), rearm2);
		rearm3 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 2), rearm3);
		rearm4 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 3), rearm4);
		rearm5 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 4), rearm5);
		rearm6 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 5), rearm6);
		rearm7 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 6), rearm7);

		// Store to mbuf
		svuint64_t mbuf_rearm_ptr_1st = svadd_u64_x(PG64_ALLBIT, mbp1st, svdup_n_u64(MBUF_REARM_OFFSET));
		uint64_t dst_ptr0 = svlastb_u64(pg_64_p0_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr1 = svlastb_u64(pg_64_p1_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr2 = svlastb_u64(pg_64_p2_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr3 = svlastb_u64(pg_64_p3_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr4 = svlastb_u64(pg_64_p4_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr5 = svlastb_u64(pg_64_p5_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr6 = svlastb_u64(pg_64_p6_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr7 = svlastb_u64(pg_64_p7_64, mbuf_rearm_ptr_1st);
		svst1(PG64_256BIT, (void*)dst_ptr0, rearm0);
		svst1(PG64_256BIT, (void*)dst_ptr1, rearm1);
		svst1(PG64_256BIT, (void*)dst_ptr2, rearm2);
		svst1(PG64_256BIT, (void*)dst_ptr3, rearm3);
		svst1(PG64_256BIT, (void*)dst_ptr4, rearm4);
		svst1(PG64_256BIT, (void*)dst_ptr5, rearm5);
		svst1(PG64_256BIT, (void*)dst_ptr6, rearm6);
		svst1(PG64_256BIT, (void*)dst_ptr7, rearm7);

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);

		// Check DD bits at bit 1 of status_error
		svuint32_t dd_0_7 = svlsl_n_u32_z(PG32_ALLBIT, status_0_7, 31);
		dd_0_7 = svreinterpret_u32_s32(svasr_n_s32_z(PG32_ALLBIT, svreinterpret_s32_u32(dd_0_7), 31));
		dd_0_7_u8 = svtbl_u8(svreinterpret_u8_u32(dd_0_7), svreinterpret_u8_s8(GEN_VLD_U8_ZIP_INDEX));
		dd_clz = svnot_u64_z(PG64_64BIT, svreinterpret_u64_u8(dd_0_7_u8));
		dd_clz = svclz_u64_z(PG64_64BIT, dd_clz);
		svst1_u64(PG64_64BIT, &desc_valid_num, dd_clz);
		desc_valid_num /= 8; // 8-bits

		eth_em_rx_prefetch_mbuf_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);
		
		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	rxq->rx_tail += nb_rx;
	rxq->rxrearm_nb += nb_rx;
	if (rxq->rx_tail >= rxq->nb_rx_desc)
		rxq->rx_tail = 0;
	#endif
	#if RING_POLL_FLEXIBLE == 2
	// Update tail pointers & keep aligned
	rxq->rx_tail += nb_rx;
	rxq->rx_tail &= (rxq->nb_rx_desc - 1);
	if ((rxq->rx_tail & 1) == 1 && nb_rx > 1) {
		rxq->rx_tail--;
		nb_rx--;
	}
	rxq->rxrearm_nb += nb_rx;
	// printf("[RX][%u] SVE512 RX: %u packets received. rx_tail updated to %u. Rearm: %u\n",
	// 	rxq->queue_id, nb_rx, rxq->rx_tail, rxq->rxrearm_nb);
	// fflush(stdout);
	#endif

	return nb_rx;
}

static inline uint16_t
_eth_em_recv_raw_pkts_scalar(struct em_rx_queue *rxq,
				struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
	// This is used when remain descriptors are at the end of the ring
	// and the number of descriptors is less than EM_DESCS_PER_LOOP_SVE512.
	uint16_t rx_id = rxq->rx_tail;
	// struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	struct em_rx_entry *sw_ring;
	struct em_rx_entry *rxe;
	struct rte_mbuf *rxm; // mbuf pointer to set
	volatile union e1000_adv_rx_desc *rx_ring;
	// volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp;
	union e1000_adv_rx_desc rxd;
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;
	uint32_t staterr;
	uint32_t hlen_type_rss;
	uint16_t pkt_len;
	uint16_t nb_hold;
	uint8_t status;
	uint64_t pkt_flags;

	rx_ring = rxq->rx_ring;
	sw_ring = rxq->sw_ring;

	while (nb_rx < nb_pkts) {
		rxdp = &rx_ring[rx_id];
		staterr = rxdp->wb.upper.status_error;
		if (!(staterr & rte_cpu_to_le_32(E1000_RXD_STAT_DD)))
			break;
		rxd = *rxdp;

		rxe = &sw_ring[rx_id];
		rx_id++;
		if (rx_id == rxq->nb_rx_desc) 
			rx_id = 0;
		
		/* Prefetch next mbuf */
		rte_em_prefetch(sw_ring[rx_id].mbuf);

		/*
		 * When next RX descriptor is on a cache-line boundary,
		 * prefetch the next 4 RX descriptors and the next 8 pointers
		 * to mbufs.
		 */
		if ((rx_id & 0x3) == 0) {
			rte_em_prefetch(&rx_ring[rx_id]);
			rte_em_prefetch(&sw_ring[rx_id]);
		}

		rxm = rxe->mbuf;

		pkt_len = (uint16_t) (rte_le_to_cpu_16(rxd.wb.upper.length) - 
				rxq->crc_len);
		rxm->data_off = RTE_PKTMBUF_HEADROOM;
		rte_packet_prefetch((char *)rxm->buf_addr + rxm->data_off);
		rxm->nb_segs = 1;
		rxm->next = NULL;
		rxm->pkt_len = pkt_len;
		rxm->data_len = pkt_len;
		rxm->port = rxq->port_id;
		rxm->hash.rss = rxd.wb.lower.hi_dword.rss;
		hlen_type_rss = rte_le_to_cpu_32(rxd.wb.lower.lo_dword.data);
		if ((staterr & rte_cpu_to_le_32(E1000_RXDEXT_STATERR_LB)) &&
				(rxq->flags & 0x01)) {
			rxm->vlan_tci = rte_be_to_cpu_16(rxd.wb.upper.vlan);
		} else {
			rxm->vlan_tci = rte_le_to_cpu_16(rxd.wb.upper.vlan);
		}

		pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, hlen_type_rss);
		pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(staterr);
		pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(staterr);
		rxm->ol_flags = pkt_flags;
		rxm->packet_type = em_rxd_pkt_info_to_pkt_type(rxd.wb.lower.
						lo_dword.hs_rss.pkt_info);
		/*
		 * Store the mbuf address into the next entry of the array
		 * of returned packets.
		 */
		rx_pkts[nb_rx++] = rxm;

	}

	// Update the tail pointer, but not to NIC now. Because rearm is done separately
	rxq->rx_tail = rx_id;
	rxq->rxrearm_nb += nb_rx;

	// printf("[RX][%u] Scalar RX: %u packets received. rx_tail updated to %u. Rearm: %u\n",
	// 	rxq->queue_id, nb_rx, rxq->rx_tail, rxq->rxrearm_nb);
	// fflush(stdout);

	return nb_rx;
}

static inline uint16_t
_eth_em_recv_raw_pkts_vec_sve512_eff_no_meta(struct em_rx_queue *rxq,
	struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
// Only store descriptor's length (16bit) to mbuf->data_len (16bit)
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(56, -8)
#define MBUF_REARM_OFFSET offsetof(struct rte_mbuf, data_off)
    uint16_t rx_id = rxq->rx_tail;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;
	uint16_t crc_len = rxq->crc_len;

	uint32_t tbl_idx0_3_2nd[16] = {// 2,6,10,14
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx0_3_2nd);
    uint32_t tbl_idx4_7_2nd[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx4_7_2nd);

	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t mbp1st;
		svuint64_t dd_clz;
		svuint8_t  dd_0_7_u8;
		svuint64_t desc_data0_3, desc_data4_7;

		// Load 64B aligned data for 4 descriptors
		desc_data0_3 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0]);
		desc_data4_7 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4]);
		
		/* load 8 mbuf pointer */
		mbp1st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos]);

		/* store 8 mbuf pointer into rx_pkts */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		// To extract bit 15 from pkt_info & bit 8, 29, 30 from status_error
		// 1. reinterpret to 32-bit view
		svuint32_t desc_data0_3_u32 = svreinterpret_u32_u64(desc_data0_3);
		svuint32_t desc_data4_7_u32 = svreinterpret_u32_u64(desc_data4_7);

		// 3. bit 8, 29, 30 from status_error (index 2, 6, 10, 14)
		svbool_t sel_pred = svwhilelt_b32(0, 8);
		svuint32_t status_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_0_7 = svsel_u32(sel_pred, status_0_3, status_4_7); //concatenate desc0-7 status


		/* Read rxd->length & write to mbuf->data_len - use scalar */
		uint16_t data_len0 = rxdp[0].wb.upper.length;
		uint16_t data_len1 = rxdp[1].wb.upper.length;
		uint16_t data_len2 = rxdp[2].wb.upper.length;
		uint16_t data_len3 = rxdp[3].wb.upper.length;
		uint16_t data_len4 = rxdp[4].wb.upper.length;
		uint16_t data_len5 = rxdp[5].wb.upper.length;
		uint16_t data_len6 = rxdp[6].wb.upper.length;
		uint16_t data_len7 = rxdp[7].wb.upper.length;

		// Store data_len to mbuf
		sw_ring[pos + 0].mbuf->data_len = data_len0 - crc_len;
		sw_ring[pos + 1].mbuf->data_len = data_len1 - crc_len;
		sw_ring[pos + 2].mbuf->data_len = data_len2 - crc_len;
		sw_ring[pos + 3].mbuf->data_len = data_len3 - crc_len;
		sw_ring[pos + 4].mbuf->data_len = data_len4 - crc_len;
		sw_ring[pos + 5].mbuf->data_len = data_len5 - crc_len;
		sw_ring[pos + 6].mbuf->data_len = data_len6 - crc_len;
		sw_ring[pos + 7].mbuf->data_len = data_len7 - crc_len;

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);

		// Check DD bits at bit 1 of status_error
		svuint32_t dd_0_7 = svlsl_n_u32_z(PG32_ALLBIT, status_0_7, 31);
		dd_0_7 = svreinterpret_u32_s32(svasr_n_s32_z(PG32_ALLBIT, svreinterpret_s32_u32(dd_0_7), 31));
		dd_0_7_u8 = svtbl_u8(svreinterpret_u8_u32(dd_0_7), svreinterpret_u8_s8(GEN_VLD_U8_ZIP_INDEX));
		dd_clz = svnot_u64_z(PG64_64BIT, svreinterpret_u64_u8(dd_0_7_u8));
		dd_clz = svclz_u64_z(PG64_64BIT, dd_clz);
		svst1_u64(PG64_64BIT, &desc_valid_num, dd_clz);
		desc_valid_num /= 8; // 8-bits

		eth_em_rx_prefetch_mbuf_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);
		
		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	rxq->rx_tail += nb_rx;
	rxq->rxrearm_nb += nb_rx;
	if (rxq->rx_tail >= rxq->nb_rx_desc)
		rxq->rx_tail = 0;
	#endif
	#if RING_POLL_FLEXIBLE == 2
	printf("Have to implement flexible ring poll for SVE512\n");
	#endif

	return nb_rx;
}

static __rte_always_inline void 
eth_em_rxq_rearm_common(struct em_rx_queue *rxq)
{
#define REARM_LOOP_STEP_NUM	4
	struct em_rx_entry *rxep = &rxq->sw_ring[rxq->rxrearm_start];
	volatile union e1000_adv_rx_desc *rxdp = rxq->rx_ring + rxq->rxrearm_start;
	int i;
	uint16_t rx_id;

	/* Pull 'n' more MBUFs into the software ring */
	if (rte_mempool_get_bulk(rxq->mb_pool,
				 (void *)rxep,
				 EM_RXQ_REARM_THRESH) < 0) {
		if (rxq->rxrearm_nb + EM_RXQ_REARM_THRESH >=
		    rxq->nb_rx_desc) {
			svuint64_t dma_addr0 = svdup_n_u64(0); // 64-bit 0 value

			for (int i = 0; i < REARM_LOOP_STEP_NUM; i++) {
				rxep[i].mbuf = &rxq->fake_mbuf;
			}

			// Descriptor rearm
			svst1_scatter_u64offset_u64(PG64_256BIT, // 4 desc
				(uint64_t *)&rxdp[0].read.pkt_addr,
				svindex_u64(DESC_FIELD_PKTADDR, DESC_SIZE), 
				dma_addr0);
			svst1_scatter_u64offset_u64(PG64_256BIT, // 4 desc
				(uint64_t *)&rxdp[0].read.pkt_addr,
				svindex_u64(DESC_FIELD_HDRADDR, DESC_SIZE), 
				dma_addr0);
		}
		rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed +=
			EM_RXQ_REARM_THRESH;
		return;
	}

	/* fill up the rxd in vector, process 8 mbufs in one loop */
	svuint64_t hdr_addr0 = svdup_n_u64(0);
	for (i = 0; i < EM_RXQ_REARM_THRESH; i += 8) {
		uint64_t iova[8];
		iova[0] = rxep[0].mbuf->buf_iova;
		iova[1] = rxep[1].mbuf->buf_iova;
		iova[2] = rxep[2].mbuf->buf_iova;
		iova[3] = rxep[3].mbuf->buf_iova;
		iova[4] = rxep[4].mbuf->buf_iova;
		iova[5] = rxep[5].mbuf->buf_iova;
		iova[6] = rxep[6].mbuf->buf_iova;
		iova[7] = rxep[7].mbuf->buf_iova;
		svuint64_t siova = svld1_u64(PG64_ALLBIT, iova);
		svuint64_t iova_addrs = svadd_n_u64_z(PG64_ALLBIT, siova,
			RTE_PKTMBUF_HEADROOM);
		svst1_scatter_u64offset_u64(PG64_ALLBIT,
			(uint64_t *)&rxdp[0].read.pkt_addr,
			svindex_u64(DESC_FIELD_PKTADDR, DESC_SIZE), iova_addrs);
		svst1_scatter_u64offset_u64(PG64_ALLBIT,
			(uint64_t *)&rxdp[0].read.pkt_addr,
			svindex_u64(DESC_FIELD_HDRADDR, DESC_SIZE), 
			hdr_addr0);
		
		rxep += 8, rxdp += 8;
	}

	rxq->rxrearm_start += EM_RXQ_REARM_THRESH;
	if (rxq->rxrearm_start >= rxq->nb_rx_desc)
		rxq->rxrearm_start = 0;

	rxq->rxrearm_nb -= EM_RXQ_REARM_THRESH;

	rx_id = (uint16_t)((rxq->rxrearm_start == 0) ?
			     (rxq->nb_rx_desc - 1) : (rxq->rxrearm_start - 1));

	/* Update the tail pointer on the NIC */
	E1000_PCI_REG_WRITE(rxq->rdt_reg_addr, rx_id);

}

static __rte_always_inline void 
eth_em_rxq_rearm(struct em_rx_queue *rxq)
{
#define REARM_LOOP_STEP_NUM	4
	struct em_rx_entry *rxep = &rxq->sw_ring[rxq->rxrearm_start];
	volatile union e1000_adv_rx_desc *rxdp = rxq->rx_ring + rxq->rxrearm_start;
	#if MICA_ENABLE == 0
	unsigned lcore = rxq->queue_id + 1;
	#elif MICA_ENABLE == 1
	// unsigned lcore = rte_lcore_id(); // To check lcore id
	unsigned lcore = rxq->queue_id;
	#endif
	struct rte_mempool_cache *cache = rte_mempool_default_cache(rxq->mb_pool, lcore);
			// rte_lcore_id());
	int i;
	uint16_t rx_id;

	if (unlikely(!cache))
		return eth_em_rxq_rearm_common(rxq);
	
	/* We need to pull 'n' more mbufs into the sw ring*/
	if (cache->len < EM_RXQ_REARM_THRESH) {
		uint32_t req = EM_RXQ_REARM_THRESH + (cache->size -
				cache->len);

		int ret = rte_mempool_ops_dequeue_bulk(rxq->mb_pool,
				&cache->objs[cache->len], req);
		if (ret == 0) {
			cache->len += req;
		} else {
			if (rxq->rxrearm_nb + EM_RXQ_REARM_THRESH >= 
				rxq->nb_rx_desc) {
				svuint64_t dma_addr0 = svdup_n_u64(0); // 64-bit 0 value

				for (int i = 0; i < REARM_LOOP_STEP_NUM; i++) {
					rxep[i].mbuf = &rxq->fake_mbuf;
				}

				// Descriptor rearm
				svst1_scatter_u64offset_u64(PG64_256BIT, // 4 desc
					(uint64_t *)&rxdp[0].read.pkt_addr,
					svindex_u64(DESC_FIELD_PKTADDR, DESC_SIZE), 
					dma_addr0);
				svst1_scatter_u64offset_u64(PG64_256BIT, // 4 desc
					(uint64_t *)&rxdp[0].read.pkt_addr,
					svindex_u64(DESC_FIELD_HDRADDR, DESC_SIZE), 
					dma_addr0);
			}
			rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed +=
				EM_RXQ_REARM_THRESH;
			return;
		}
	}

	/* fill up the rxd in vector, process 8 mbufs in one loop */
	uint64_t shuffle_idx_desc_0_3[8] = {
        0, 0xFFFF, 1, 0xFFFF, 2, 0xFFFF, 3, 0xFFFF
    };
    uint64_t shuffle_idx_desc_4_7[8] = {
        4, 0xFFFF, 5, 0xFFFF, 6, 0xFFFF, 7, 0xFFFF
    };
    svuint64_t desc_0_3_tbl_idx = svld1_u64(PG64_ALLBIT, shuffle_idx_desc_0_3);
    svuint64_t desc_4_7_tbl_idx = svld1_u64(PG64_ALLBIT, shuffle_idx_desc_4_7);
	// svuint64_t hdr_addr0 = svdup_n_u64(0);
	for (i = 0; i < EM_RXQ_REARM_THRESH; i += 8) {
		svuint64_t mbuf_ptrs = svld1_u64(PG64_ALLBIT, (uint64_t *)(&cache->objs[cache->len - 8]));
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rxep[0], mbuf_ptrs);
		svuint64_t iova_base_addrs = svld1_gather_u64base_offset_u64(PG64_ALLBIT,
			mbuf_ptrs, offsetof(struct rte_mbuf, buf_iova));
		svuint64_t iova_addrs = svadd_n_u64_z(PG64_ALLBIT, iova_base_addrs,
			RTE_PKTMBUF_HEADROOM);
		// svst1_scatter_u64offset_u64(PG64_ALLBIT,
		// 	(uint64_t *)&rxdp[0].read.pkt_addr,
		// 	svindex_u64(DESC_FIELD_PKTADDR, DESC_SIZE), iova_addrs);
		// svst1_scatter_u64offset_u64(PG64_ALLBIT,
		// 	(uint64_t *)&rxdp[0].read.pkt_addr,
		// 	svindex_u64(DESC_FIELD_HDRADDR, DESC_SIZE), 
		// 	hdr_addr0);

		// Use 512-bit store instead of scatter store
		// Make 512-bit descriptor vector (4 descriptor per vector)
        svuint64_t desc_data0_3 = svtbl_u64(iova_addrs, desc_0_3_tbl_idx);
        svuint64_t desc_data4_7 = svtbl_u64(iova_addrs, desc_4_7_tbl_idx);
        // Store to descriptor
        svst1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0], desc_data0_3);
        svst1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4], desc_data4_7);
		
		rxep += 8, rxdp += 8, cache->len -= 8;
	}

	rxq->rxrearm_start += EM_RXQ_REARM_THRESH;
	if (rxq->rxrearm_start >= rxq->nb_rx_desc)
		rxq->rxrearm_start = 0;

	rxq->rxrearm_nb -= EM_RXQ_REARM_THRESH;

	rx_id = (uint16_t)((rxq->rxrearm_start == 0) ?
			     (rxq->nb_rx_desc - 1) : (rxq->rxrearm_start - 1));

	/* Update the tail pointer on the NIC */
	E1000_PCI_REG_WRITE(rxq->rdt_reg_addr, rx_id);

}

uint16_t 
eth_em_recv_pkts_sve512(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	struct em_rx_queue *rxq = rx_queue;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rxq->rx_tail];
	volatile union e1000_adv_rx_desc *rxdp = rxq->rx_ring + rxq->rx_tail;
	
	#if RING_POLL_FLEXIBLE == 0
	// Check the last descriptor within the EM_RXQ_REARM_THRESH
	uint16_t last_rx_id_within_batch = rxq->rx_tail + EM_RXQ_REARM_THRESH - 1;
	// Have to check it's within the ring boundary
	if (last_rx_id_within_batch >= rxq->nb_rx_desc)
		last_rx_id_within_batch -= rxq->nb_rx_desc;
	// Check the last descriptor within the EM_RXQ_REARM_THRESH
	volatile union e1000_adv_rx_desc *last_rxdp_within_batch = rxq->rx_ring + last_rx_id_within_batch;
	#endif
	uint16_t nb_rx;

	// also prefetch the last descriptor within the batch
	rte_prefetch0(rxdp);
	#if RING_POLL_FLEXIBLE == 0
	rte_prefetch0(last_rxdp_within_batch);
	#endif
	
	/* nb_pkts has to be floor-aligned to DESCS_PER_LOOP_SVE512 8*/
	nb_pkts = RTE_ALIGN_FLOOR(nb_pkts, EM_DESCS_PER_LOOP_SVE512);

	/* See if we need to rearm the RX queue - gives the prefetch a bit
	 * of time to act
	 */
	if (rxq->rxrearm_nb > EM_RXQ_REARM_THRESH)
		eth_em_rxq_rearm(rxq);
	
	/* Before we start moving massive data around, check to see if
	 * there is actually a packet available
	 */
	#if RING_POLL_FLEXIBLE == 0
	// Check the last descriptor within the batch
	if (!(last_rxdp_within_batch->wb.upper.status_error & rte_cpu_to_le_32(E1000_RXD_STAT_DD)))
		return 0;
	#endif
	#if RING_POLL_FLEXIBLE == 2
	if (!(rxdp->wb.upper.status_error & rte_cpu_to_le_32(E1000_RXD_STAT_DD)))
		return 0;
	#endif
	
	/* Prefetch 8 mbuf */
	eth_em_rx_prefetch_mbuf_sve(sw_ring);

	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(nb_pkts <= EM_RXQ_REARM_THRESH)) {
		#if RING_NO_METADATA == 0
		nb_rx = _eth_em_recv_raw_pkts_vec_sve512_eff(rxq, rx_pkts, nb_pkts);
		#elif RING_NO_METADATA == 1
		nb_rx = _eth_em_recv_raw_pkts_vec_sve512_eff_no_meta(rxq, rx_pkts, nb_pkts);
		#endif
		// printf("[RB_RX][%u]: recv_raw_pkts, wanted nb_pkts: %u, got nb_rx: %u, rx_tail: %u, rxrearm_nb: %u\n",
		// 	rxq->queue_id, nb_pkts, nb_rx, rxq->rx_tail, rxq->rxrearm_nb);
		// fflush(stdout);
		return nb_rx;
	}

	nb_rx = 0;
	while (nb_pkts > 0) {
		uint16_t ret, n;

		n = RTE_MIN(nb_pkts, EM_RXQ_REARM_THRESH);
		#if RING_NO_METADATA == 0
		ret = _eth_em_recv_raw_pkts_vec_sve512_eff(rxq, &rx_pkts[nb_rx], n);
		#elif RING_NO_METADATA == 1
		ret = _eth_em_recv_raw_pkts_vec_sve512_eff_no_meta(rxq, &rx_pkts[nb_rx], n);
		#endif
		nb_pkts -= ret;
		nb_rx += ret;

		if (ret < n)
			break;
		
		if (rxq->rxrearm_nb > EM_RXQ_REARM_THRESH)
			eth_em_rxq_rearm(rxq);
	}

	return nb_rx;	
	#endif
	#if RING_POLL_FLEXIBLE == 2
	uint16_t rx_id = rxq->rx_tail;
	// Have to consider the case when approaching the end of the ring
	assert(nb_pkts <= EM_RXQ_REARM_THRESH);

	uint16_t tail_to_end = (uint16_t)(rxq->nb_rx_desc - rx_id);
	if (nb_pkts > tail_to_end) {
		// If the requested nb_pkts is larger than the tail to end, we need to adjust it
		nb_pkts = RTE_MIN(nb_pkts, tail_to_end);
		if (nb_pkts >= EM_DESCS_PER_LOOP_SVE512) {
			nb_pkts = RTE_ALIGN_FLOOR(nb_pkts, EM_DESCS_PER_LOOP_SVE512);
		}
	}

	if (nb_pkts >= EM_DESCS_PER_LOOP_SVE512) {
		// Can use vector version
		nb_rx = _eth_em_recv_raw_pkts_vec_sve512_eff(rxq, rx_pkts, nb_pkts);
		// printf("[RB_RX][%u]: recv_raw_pkts_vec, tail_to_end: %u, wanted nb_pkts: %u, got nb_rx: %u, rx_tail: %u, rxrearm_nb: %u\n",
		// 	rxq->queue_id, tail_to_end, nb_pkts, nb_rx, rxq->rx_tail, rxq->rxrearm_nb);
		// fflush(stdout);
	} else {
		// Use scalar version
		nb_rx = _eth_em_recv_raw_pkts_scalar(rxq, rx_pkts, nb_pkts);
		// printf("[RB_RX][%u]: recv_raw_pkts_scalar, tail_to_end: %u, wanted nb_pkts: %u, got nb_rx: %u, rx_tail: %u, rxrearm_nb: %u\n",
		// 	rxq->queue_id, tail_to_end, nb_pkts, nb_rx, rxq->rx_tail, rxq->rxrearm_nb);
		// fflush(stdout);
	}
	return nb_rx;

	
	#endif

	
}

uint16_t
eth_em_recv_pkts_m2func(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	struct em_rx_queue *rxq;
	struct em_rx_entry *sw_ring;
	struct em_rx_entry *rxe;
	struct rte_mbuf *rxm;
	struct rte_mbuf *nmb;
	union e1000_adv_rx_desc rxd;
	uint64_t dma_addr;
	uint32_t staterr;
	uint32_t hlen_type_rss;
	uint16_t pkt_len;
	uint16_t rx_id;
	uint16_t nb_rx;
	uint16_t nb_hold;
	uint8_t status;
	uint64_t pkt_flags;
	uint16_t flit_size = 64; // 64B flit size
	uint16_t desc_size = 16; // 16B descriptor size
	uint16_t partial_payload_size = flit_size - desc_size; // 48B payload size
	uint8_t read_buffer[64]; // 64B buffer for reading from PCIe
	void *read_buffer_ptr = (void *) read_buffer; // Pointer to read buffer
	rxq = rx_queue;

	nb_rx = 0;
	nb_hold = 0;
	rx_id = rxq->rx_tail;
	sw_ring = rxq->sw_ring; // DPDK RX ring
	while (nb_rx < nb_pkts) {
		/*
         * Step 1: Read 64B from NIC device register to get both descriptor (16B) and packet data.
         */
		//Read 64B from NIC device register & Do not convert le_to_cpu at E1000_PCI_REG_READ64 -> because it needs to copy to descriptor, which is in little-endian format
		E1000_PCI_REG_READ64B(rxq->rx_m2func_reg_addr, read_buffer); // Read 64B from PCIe
        /*
         * Step 2: Extract the descriptor (16B) from the first part of the read buffer.
         */
        rte_memcpy(&rxd, read_buffer, sizeof(rxd));		

        staterr = rxd.wb.upper.status_error;
        if (!(staterr & rte_cpu_to_le_32(E1000_RXD_STAT_DD))) {
            break; // If DD bit is not set, break the loop.
        }

        /*
         * Step 3: Read pkt_len from the descriptor to know how much data to fetch.
         */
        pkt_len = (uint16_t) (rte_le_to_cpu_16(rxd.wb.upper.length) - rxq->crc_len);

        /*
         * Step 4: Allocate a new mbuf and ensure it succeeds.
         */
        nmb = rte_mbuf_raw_alloc(rxq->mb_pool);
        if (nmb == NULL) {
            PMD_RX_LOG(WARNING, "RX mbuf alloc failed port_id=%u queue_id=%u",
                       (unsigned) rxq->port_id, (unsigned) rxq->queue_id);
            rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed++;
            break;
        }

        nb_hold++;
        rxe = &sw_ring[rx_id];
        rx_id++;
		if (rx_id == rxq->nb_rx_desc)
			rx_id = 0;

        /* Prefetch next mbuf while processing current one */
        rte_em_prefetch(sw_ring[rx_id].mbuf);

		/*
		 * When next RX descriptor is on a cache-line boundary,
		 * prefetch the next 4 RX descriptors and the next 8 pointers
		 * to mbufs.
		 */
		if ((rx_id & 0x3) == 0) {
			rte_em_prefetch(&sw_ring[rx_id]);
		}

        /* Step 5: Rearm RXD: attach new mbuf */
        rxm = rxe->mbuf;
        rxe->mbuf = nmb;        

        /*
         * Step 6: Copy the remaining 48B of the read buffer into the rxm as part of the payload.
         */
		rxm->data_off = RTE_PKTMBUF_HEADROOM;
		rte_packet_prefetch((char *)rxm->buf_addr + rxm->data_off);
        void *data_ptr = rte_pktmbuf_mtod(rxm, void *); // Get pointer to mbuf data    
		read_buffer_ptr = ((char *) read_buffer + desc_size); // Move pointer to 48B after descriptor
		rte_memcpy(data_ptr, read_buffer_ptr, (size_t) partial_payload_size); // Copy 48B from read buffer to payload
        
		data_ptr = ((char *) data_ptr + partial_payload_size); // Move pointer to the end of the copied data

        /*
         * Step 7: If the packet length exceeds 48B, keep reading the remaining payload data.
         */
        uint16_t remaining_len = pkt_len - partial_payload_size;
        while (remaining_len > 0) {
            uint16_t chunk_size = (remaining_len > flit_size) ? flit_size : remaining_len;
            if (chunk_size == flit_size) {
				E1000_PCI_REG_READ64B(rxq->rx_m2func_reg_addr, data_ptr); // Read 64B from PCIe
			} else {
				uint8_t temp_buffer[64]; // Temporary buffer to hold 64B
				E1000_PCI_REG_READ64B(rxq->rx_m2func_reg_addr, temp_buffer); // Read 64B from PCIe
				rte_memcpy(data_ptr, temp_buffer, (size_t) chunk_size); // Copy chunk_size from temp_buffer to mbuf
			}
            data_ptr = ((char *) data_ptr + chunk_size); // Move pointer to the end of the copied data
            remaining_len -= chunk_size;
        }

        /*
         * Step 8: Initialize the mbuf fields with descriptor values and packet info.
         */        
        rxm->nb_segs = 1;
        rxm->next = NULL;
        rxm->pkt_len = pkt_len;
        rxm->data_len = pkt_len;
        rxm->port = rxq->port_id;

        rxm->hash.rss = rxd.wb.lower.hi_dword.rss;
        uint32_t hlen_type_rss = rte_le_to_cpu_32(rxd.wb.lower.lo_dword.data);

        /*
         * Step 9: Set packet flags and handle VLAN tag.
         */
		if ((staterr & rte_cpu_to_le_32(E1000_RXDEXT_STATERR_LB)) &&
				(rxq->flags & 0x01)) {
			rxm->vlan_tci = rte_be_to_cpu_16(rxd.wb.upper.vlan);
		} else {
			rxm->vlan_tci = rte_le_to_cpu_16(rxd.wb.upper.vlan);
		}

        pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, hlen_type_rss);
		pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(staterr);
		pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(staterr);
		rxm->ol_flags = pkt_flags;
		rxm->packet_type = em_rxd_pkt_info_to_pkt_type(rxd.wb.lower.
						lo_dword.hs_rss.pkt_info);

        /* Store the mbuf address into the array of returned packets */
        rx_pkts[nb_rx++] = rxm;
	}
	rxq->rx_tail = rx_id;

	struct rte_ether_hdr *eth_hdr;
	struct rte_mbuf *mb;
	int i;
	for (i = 0; i < nb_rx; i++) {
		mb = rx_pkts[i];
		eth_hdr = rte_pktmbuf_mtod(mb, struct rte_ether_hdr *);
	}
	
	return nb_rx;
}

#define M2FUNC_DTA_RX_JOB_FLIT_METADATA_SIZE 16 // 16B job flit metadata size (8B completion address + 8B number of packets)
#define M2FUNC_DTA_RX_FIRST_FLIT_BATCH_SIZE ((M2FUNC_DTA_FLIT_SIZE - M2FUNC_DTA_RX_JOB_FLIT_METADATA_SIZE) / sizeof(uint64_t)) // 6 mbuf addresses in the first flit
#define M2FUNC_DTA_RX_REST_FLIT_BATCH_SIZE (M2FUNC_DTA_FLIT_SIZE / sizeof(uint64_t)) // 8 mbuf addresses in the remaining flits

uint16_t
eth_em_recv_pkts_m2func_dta(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	bool use_pre_allocated_mbufs = false;
	struct em_rx_queue *rxq;
	rxq = rx_queue;
	struct rte_mbuf *nmb_list[nb_pkts]; // Pre-allocated mbuf list
	uint64_t mbuf_addrs[nb_pkts]; // Pre-allocated mbuf addresses
	uint16_t allocated = 0;
	uint16_t submitted = 0;
	uint64_t completion_addr = rxq->completion_addr; // Address of the completion descriptor
	int64_t completed_pkts = 0;

	volatile uint8_t *descriptor_start = (volatile uint8_t *)((volatile uint8_t *)(rxq->completion_buffer) + M2FUNC_DTA_CACHLINE_SIZE);

	union e1000_adv_rx_desc rxd;
	uint64_t dma_addr;
	uint32_t staterr;
	uint32_t hlen_type_rss;
	uint16_t pkt_len;
	uint16_t nb_rx;
	uint16_t nb_hold;
	uint8_t status;
	uint64_t pkt_flags;
	
	uint16_t receive_empty_threshold = 100; // Receive empty threshold
	uint16_t receive_empty_counter = 0; // Receive empty counter

	nb_rx = 0;
	nb_hold = 0;

	if (!use_pre_allocated_mbufs) {
		// Step 1: Pre-allocate mbufs for the batch
		while (allocated < nb_pkts) {
			struct rte_mbuf *nmb = rte_mbuf_raw_alloc(rxq->mb_pool);
			if (!nmb) {
				PMD_RX_LOG(DEBUG, "RX mbuf alloc failed port_id=%u queue_id=%u",
						(unsigned) rxq->port_id, (unsigned) rxq->queue_id);
				break;
			}
			nmb_list[allocated] = nmb;
			mbuf_addrs[allocated] = rte_cpu_to_le_64(rte_mbuf_data_iova_default(nmb));
			allocated++;
		}
	} else {
		// Use pre-allocated mbufs
		allocated = nb_pkts;
	}

	// Step 2: Submit job to DTA
	if (allocated > 0) {
		// Create a job submission packet
		uint16_t total_packets = allocated;
		uint16_t packet_index = 0;
		while (total_packets > 0) {
			uint16_t current_batch_size = 0;

			if (packet_index == 0) {
				current_batch_size = total_packets > M2FUNC_DTA_RX_FIRST_FLIT_BATCH_SIZE ? M2FUNC_DTA_RX_FIRST_FLIT_BATCH_SIZE : total_packets;
			} else {
				current_batch_size = total_packets > M2FUNC_DTA_RX_REST_FLIT_BATCH_SIZE ? M2FUNC_DTA_RX_REST_FLIT_BATCH_SIZE : total_packets;
			}
			
			uint64_t job_packet[M2FUNC_DTA_FLIT_ARRAY_SIZE] = {0}; // 64B job packet
			job_packet[0] = 0; // Initialize the header part
			
			// Packet format
			// 1. completion address (64-bit)
			// 2. number of packets (64-bit) 
			// -------16 Bytes-------
			// 3. mbuf addresses (64-bit * 6)

			// If packet_index is 0, then completion address and the number of packets are added
			if (packet_index == 0) {
				job_packet[0] = rte_cpu_to_le_64(completion_addr);
				job_packet[1] = rte_cpu_to_le_64((uint64_t) allocated);

				// Add mbuf addresses
				if (!use_pre_allocated_mbufs) {
					memcpy(&job_packet[2], &mbuf_addrs[0], current_batch_size * sizeof(uint64_t));
				} else {
					memcpy(&job_packet[2], &(rxq->mbuf_addr_array[0]), current_batch_size * sizeof(uint64_t));
				}
				// printf("DPDK[RX]: packet_index[%d]\n", packet_index);
				// for (int i = 0; i < M2FUNC_DTA_FLIT_ARRAY_SIZE; i++) {
				// 	printf("DPDK[RX]: Job packet[%d]: %ld\n", i, job_packet[i]);
				// }
			} else {
				// Add mbuf addresses
				if (!use_pre_allocated_mbufs) {
					memcpy(&job_packet[0], &mbuf_addrs[M2FUNC_DTA_RX_FIRST_FLIT_BATCH_SIZE + (packet_index - 1) * M2FUNC_DTA_RX_REST_FLIT_BATCH_SIZE], current_batch_size * sizeof(uint64_t));
				} else {
					memcpy(&job_packet[0], &(rxq->mbuf_addr_array[M2FUNC_DTA_RX_FIRST_FLIT_BATCH_SIZE + (packet_index - 1) * M2FUNC_DTA_RX_REST_FLIT_BATCH_SIZE]), current_batch_size * sizeof(uint64_t));
				}
				
				// printf("DPDK[RX]: packet_index[%d]\n", packet_index);
				// for (int i = 0; i < M2FUNC_DTA_FLIT_ARRAY_SIZE; i++) {
				// 	printf("DPDK[RX]: Job packet[%d]: %ld\n", i, job_packet[i]);
				// }
			}

			// Submit the job to DTA
			// printf("DPDK[RX]: Submitting job to DTA\n");
			// fflush(stdout);
			E1000_PCI_REG_WRITE64B(rxq->dta_job_submit_reg_addr, job_packet);
			

			total_packets -= current_batch_size;
			packet_index++;
		}

	} else {
		PMD_RX_LOG(DEBUG, "No mbufs allocated for the batch");
		printf("DPDK[RX]: No mbufs allocated for the batch\n");
		fflush(stdout);
		return 0;
	}

	// Step 3: Poll completion address for results
	rte_mb();
	completed_pkts = rxq->completion_buffer[0];
	// printf("DPDK[RX]: Completed packets: %ld\n", completed_pkts);
	// fflush(stdout);
	while (completed_pkts < (int64_t) allocated) {
		completed_pkts = rxq->completion_buffer[0];
		if (completed_pkts == -1) {
			// Initialize the completion buffer
			rxq->completion_buffer[0] = 0;
			if (!use_pre_allocated_mbufs) {
				// Free the allocated mbufs
				for (int i = 0; i < allocated; i++) {
					rte_pktmbuf_free(nmb_list[i]);
				}
			}
			PMD_RX_LOG(ERR, "RX Error in DTA processing");
			printf("DPDK[RX]: Completed packets: -1. So error in DTA processing\n");
			fflush(stdout);
			return 0;
		}

		if (completed_pkts == 0) {
			receive_empty_counter++;
			if (receive_empty_counter > receive_empty_threshold) {
				PMD_RX_LOG(DEBUG, "RX Empty threshold reached");
				printf("DPDK[RX]: RX Empty threshold reached. Return\n");
				fflush(stdout);
				break;
			}
		} else {
			receive_empty_counter = 0;
		}
	}

	rte_mb();

	// printf("DPDK[RX]: Completed packets: %ld\n", completed_pkts);
	// fflush(stdout);
	if (completed_pkts == 0) {
		// No packets received
		if (!use_pre_allocated_mbufs) {
			// Free the allocated mbufs
			for (int i = 0; i < allocated; i++) {
				rte_pktmbuf_free(nmb_list[i]);
			}
		}
		printf("DPDK[RX]: No packets received. So return\n");
		fflush(stdout);
		return 0;
	}

	// Initialize the completion buffer
	rxq->completion_buffer[0] = 0;

	// Step 4: Read the processed descriptors and copy the descriptors to mbufs
	for (int64_t i = 0; i < completed_pkts; i++) {
		struct rte_mbuf *nmb;
		if (!use_pre_allocated_mbufs) {
			nmb = nmb_list[i];
		} else {
			// nmb = rxq->mbuf_array[i].mbuf;
			printf("DPDK[RX]: use_pre_allocated_mbufs!. Have to allocate mbuf\n");
		}

		// printf("DPDK[RX]: Try reading descriptor[%ld] at vaddr: %p\n", i, descriptor_start + i * sizeof(rxd));
		// fflush(stdout);
		// rte_mb();

		rte_memcpy(&rxd, descriptor_start + i * sizeof(rxd), sizeof(rxd));

		// Prefetch next mbuf while processing current one
		// if (i < completed_pkts - 1) {
		// 	rte_em_prefetch(nmb_list[i + 1]);
		// }

		// // When next RX descriptor is on a cache-line boundary, prefetch the next 4 RX descriptors.
		// if ((i & 0x3) == 0) {
		// 	rte_em_prefetch(descriptor_start + (i + 4) * sizeof(rxd));
		// }

		nmb->data_off = RTE_PKTMBUF_HEADROOM;
		rte_packet_prefetch((char *)nmb->buf_addr + nmb->data_off);

		staterr = rxd.wb.upper.status_error;
		pkt_len = (uint16_t) (rte_le_to_cpu_16(rxd.wb.upper.length) - rxq->crc_len);
		nmb->nb_segs = 1;
		nmb->next = NULL;
		nmb->pkt_len = pkt_len;
		nmb->data_len = pkt_len;
		nmb->port = rxq->port_id;

		nmb->hash.rss = rxd.wb.lower.hi_dword.rss;
		hlen_type_rss = rte_le_to_cpu_32(rxd.wb.lower.lo_dword.data);

		if ((staterr & rte_cpu_to_le_32(E1000_RXDEXT_STATERR_LB)) &&
				(rxq->flags & 0x01)) {
			nmb->vlan_tci = rte_be_to_cpu_16(rxd.wb.upper.vlan);
		} else {
			nmb->vlan_tci = rte_le_to_cpu_16(rxd.wb.upper.vlan);
		}

		pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, hlen_type_rss);
		pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(staterr);
		pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(staterr);
		nmb->ol_flags = pkt_flags;
		nmb->packet_type = em_rxd_pkt_info_to_pkt_type(rxd.wb.lower.
						lo_dword.hs_rss.pkt_info);
		
		rx_pkts[nb_rx++] = nmb;
	}

	struct rte_ether_hdr *eth_hdr;
	struct rte_mbuf *mb;
	int i;
	for (i = 0; i < nb_rx; i++) {
		mb = rx_pkts[i];
		eth_hdr = rte_pktmbuf_mtod(mb, struct rte_ether_hdr *);
	}

	// printf("DPDK[RX]: nb_rx: %u, return with success\n", nb_rx);
	// fflush(stdout);
	return nb_rx;

	
}

static __rte_always_inline uint16_t 
eth_em_rxq_rearm_m2func_dta_multi_comp_common(struct em_rx_queue *rxq, uint64_t *job_packet)
{
#define REARM_LOOP_STEP_NUM	4
	struct em_rx_entry *rxep = &rxq->sw_ring[rxq->nb_dta_rx_ring_head];
	int i;
	uint16_t rx_id;

	/* Pull 'n' more MBUFs into the software ring */
	if (rte_mempool_get_bulk(rxq->mb_pool,
				 (void *)rxep,
				 EM_RXQ_REARM_THRESH) < 0) {
		uint16_t rxrearm_nb = 0;
		if (rxrearm_nb + EM_RXQ_REARM_THRESH >=
		    rxq->nb_rx_desc) {
			svuint64_t dma_addr0 = svdup_n_u64(0); // 64-bit 0 value

			for (int i = 0; i < REARM_LOOP_STEP_NUM; i++) {
				rxep[i].mbuf = &rxq->fake_mbuf;
			}

		}
		rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed +=
			EM_RXQ_REARM_THRESH;
		printf("DPDK_SVE512[RX]: RX mbuf alloc failed at common. So return\n");
		return 0;
	}

	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = rxq->dta_job_submit_reg_addr;
	job_packet[1] = rte_cpu_to_le_64((uint64_t) EM_RXQ_REARM_THRESH);
	E1000_PCI_REG_WRITE64B_RELAXED(dta_reg_base, job_packet);	
	dta_reg_base += 8; // Skip the first 64 bytes (completion address)

	/* fill up the rxd in vector, process 8 mbufs in one loop */
#if EM_RXQ_REARM_THRESH >= 8
	for (i = 0; i < EM_RXQ_REARM_THRESH; i += 8) {
		uint64_t iova[8];
		iova[0] = rxep[0].mbuf->buf_iova;
		iova[1] = rxep[1].mbuf->buf_iova;
		iova[2] = rxep[2].mbuf->buf_iova;
		iova[3] = rxep[3].mbuf->buf_iova;
		iova[4] = rxep[4].mbuf->buf_iova;
		iova[5] = rxep[5].mbuf->buf_iova;
		iova[6] = rxep[6].mbuf->buf_iova;
		iova[7] = rxep[7].mbuf->buf_iova;
		svuint64_t siova = svld1_u64(PG64_ALLBIT, iova);
		svuint64_t iova_addrs = svadd_n_u64_z(PG64_ALLBIT, siova,
			RTE_PKTMBUF_HEADROOM);
		// directly store the iova_addrs to rxq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base + i;
		svst1_u64(PG64_ALLBIT,
			(uint64_t *)dta_reg_ptr,
			iova_addrs);

		rxep += 8;
	}
#else
	// BURST=4: REARM(4) < SVE width(8). rxep[0..REARM-1] were filled by
	// rte_mempool_get_bulk above; scalar gather of exactly REARM IOVAs avoids the
	// rxep[REARM..7] OOB read, then one 64B flit (REARM valid + zero pad) to the DTA reg.
	{
		uint64_t iova4[8] = {0};
		for (i = 0; i < EM_RXQ_REARM_THRESH; i++)
			iova4[i] = rxep[i].mbuf->buf_iova + RTE_PKTMBUF_HEADROOM;
		svst1_u64(PG64_ALLBIT, (uint64_t *)dta_reg_base,
			svld1_u64(PG64_ALLBIT, iova4));
		rxep += EM_RXQ_REARM_THRESH;
	}
#endif

	return EM_RXQ_REARM_THRESH;
}

static __rte_always_inline uint16_t 
eth_em_rxq_rearm_m2func_dta_multi_comp_sve512(struct em_rx_queue *rxq, 
			uint64_t *job_packet)
{
#define REARM_LOOP_STEP_NUM	4
	struct em_rx_entry *rxep = &rxq->sw_ring[rxq->nb_dta_rx_ring_head];
	
	#if MICA_ENABLE == 0
	unsigned lcore = rxq->queue_id + 1;
	#elif MICA_ENABLE == 1
	// unsigned lcore = rte_lcore_id(); // To check lcore id
	unsigned lcore = rxq->queue_id;
	// printf("DPDK_RX_MICA[RX][%u]: lcore id: %u\n", rxq->queue_id, lcore);
	// fflush(stdout);
	#endif
	struct rte_mempool_cache *cache = rte_mempool_default_cache(rxq->mb_pool, lcore);
			// rte_lcore_id());
	int i;
	uint16_t rx_id;

	if (unlikely(!cache))
		return eth_em_rxq_rearm_m2func_dta_multi_comp_common(rxq, job_packet);
	
	/* We need to pull 'n' more mbufs into the sw ring*/
	if (cache->len < EM_RXQ_REARM_THRESH) {
		uint32_t req = EM_RXQ_REARM_THRESH + (cache->size -
				cache->len);

		int ret = rte_mempool_ops_dequeue_bulk(rxq->mb_pool,
				&cache->objs[cache->len], req);
		if (ret == 0) {
			cache->len += req;
		} else {
			uint16_t rxrearm_nb = 0;
			if (rxrearm_nb + EM_RXQ_REARM_THRESH >= 
				rxq->nb_rx_desc) {
				svuint64_t dma_addr0 = svdup_n_u64(0); // 64-bit 0 value

				for (int i = 0; i < REARM_LOOP_STEP_NUM; i++) {
					rxep[i].mbuf = &rxq->fake_mbuf;
				}

			}
			rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed +=
				EM_RXQ_REARM_THRESH;
			printf("DPDK_SVE512[RX][%u]: RX mbuf alloc failed. So return\n", rxq->queue_id);
			return 0;
		}
	}

	/* Firstly, send job's metadata */
	volatile uint64_t *dta_reg_base = rxq->dta_job_submit_reg_addr;
	// Adjust job_packet[0] to the target rx_ring start address
	job_packet[0] = rte_cpu_to_le_64(
		(uint64_t)rxq->rx_ring_phys_addr +
		(rxq->nb_dta_rx_ring_head << 4)); // descriptor size is 16B
	job_packet[1] = rte_cpu_to_le_64((uint64_t) EM_RXQ_REARM_THRESH);
	#if DTA_RX_COMPLETION_RING_USE == 1
	// Set the completion address to the job_packet[2]
	// completion index is calculated using nb_dta_rx_ring_head
	uint64_t rx_comp_offset;
	#if DEFAULT_TX_RS_THRESH == 64
	// rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 6) << 6; // 64B per completion entry
	rx_comp_offset = rxq->nb_dta_rx_ring_head;
	#elif DEFAULT_TX_RS_THRESH == 32
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 5) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 16
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 4) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 8
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 3) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 4
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 2) << 6; // 64B per completion entry (BURST=4)
	#endif
	job_packet[2] = rte_cpu_to_le_64((uint64_t)(rxq->dta_rx_completion_ring_base_iova + rx_comp_offset));
	#endif
	// Don't need to set wmb here.
	svuint64_t val = svld1_u64(PG64_ALLBIT, (uint64_t *)job_packet);
	svst1_u64(PG64_ALLBIT, (uint64_t *)dta_reg_base, val);
	dta_reg_base += 8; // Skip the first 64 bytes (completion address)

	/* fill up the rxd in vector, process 8 mbufs in one loop */
#if EM_RXQ_REARM_THRESH >= 8
	for (i = 0; i < EM_RXQ_REARM_THRESH; i += 8) {
		svuint64_t mbuf_ptrs = svld1_u64(PG64_ALLBIT, (uint64_t *)(&cache->objs[cache->len - 8]));
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rxep[0], mbuf_ptrs);
		svuint64_t iova_base_addrs = svld1_gather_u64base_offset_u64(PG64_ALLBIT,
			mbuf_ptrs, offsetof(struct rte_mbuf, buf_iova));
		svuint64_t iova_addrs = svadd_n_u64_z(PG64_ALLBIT, iova_base_addrs,
			RTE_PKTMBUF_HEADROOM);

		// directly store the iova_addrs to rxq->dta_job_submit_reg_addr
		volatile uint64_t *dta_reg_ptr = dta_reg_base + i;
		svst1_u64(PG64_ALLBIT, (uint64_t *)dta_reg_ptr, iova_addrs);
		rxep += 8, cache->len -= 8;
	}
#else
	// BURST=4: REARM(4) < SVE width(8). Pull exactly REARM mbufs from the
	// mempool cache scalar-ly (avoids 8-wide over-pull + cache->len underflow), then
	// issue ONE 64B flit (REARM valid IOVAs + zero pad) to keep DTA MMIO granularity.
	{
		uint64_t iova4[8] = {0};
		for (i = 0; i < EM_RXQ_REARM_THRESH; i++) {
			struct rte_mbuf *m =
				(struct rte_mbuf *)cache->objs[cache->len - EM_RXQ_REARM_THRESH + i];
			rxep[i].mbuf = m;
			iova4[i] = m->buf_iova + RTE_PKTMBUF_HEADROOM;
		}
		svst1_u64(PG64_ALLBIT, (uint64_t *)dta_reg_base,
			svld1_u64(PG64_ALLBIT, iova4));
		rxep += EM_RXQ_REARM_THRESH;
		cache->len -= EM_RXQ_REARM_THRESH;
	}
#endif

	return EM_RXQ_REARM_THRESH;

}

static __rte_always_inline uint16_t 
eth_em_rxq_rearm_m2func_dta_multi_comp_sve512_contiguous(struct em_rx_queue *rxq, 
			uint64_t *job_packet)
{
#define REARM_LOOP_STEP_NUM	4
	int i;
	uint16_t rx_id;
	// We will only use dta_rx_contiguous_data. Not cache
	// Send nb_pkts, completion address, descriptor address only.
	// Don't need to send mbuf addresses, as they are contiguous.

	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = rxq->dta_job_submit_reg_addr;
	// Descriptor address
	job_packet[0] = rte_cpu_to_le_64(
		(uint64_t)rxq->rx_ring_phys_addr +
		(rxq->nb_dta_rx_ring_head << 4)); // descriptor size is 16B
	job_packet[1] = rte_cpu_to_le_64((uint64_t) EM_RXQ_REARM_THRESH);
	// Set the completion address to the job_packet[2]
	// completion index is calculated using nb_dta_rx_ring_head
	uint64_t rx_comp_offset;
	#if DEFAULT_TX_RS_THRESH == 64
	// rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 6) << 6; // 64B per completion entry
	rx_comp_offset = rxq->nb_dta_rx_ring_head;
	#elif DEFAULT_TX_RS_THRESH == 32
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 5) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 16
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 4) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 8
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 3) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 4
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 2) << 6; // 64B per completion entry (BURST=4)
	#endif
	job_packet[2] = rte_cpu_to_le_64((uint64_t)(rxq->dta_rx_completion_ring_base_iova + rx_comp_offset));
	// Don't need to set wmb here.
	svuint64_t val = svld1_u64(PG64_ALLBIT, (uint64_t *)job_packet);
	svst1_u64(PG64_ALLBIT, (uint64_t *)dta_reg_base, val);

	return EM_RXQ_REARM_THRESH;
}

static __rte_always_inline uint16_t
eth_em_rxq_rearm_m2func_dta_multi_comp_sve512_contiguous_no_meta_pktlen(struct em_rx_queue *rxq, 
			uint64_t *job_packet)
{
	#define REARM_LOOP_STEP_NUM	4
	int i;
	uint16_t rx_id;
	// We will only use dta_rx_contiguous_data. Not cache
	// Send nb_pkts, completion address, descriptor address only.
	// Don't need to send mbuf addresses, as they are contiguous.

	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = rxq->dta_job_submit_reg_addr;
	// PKT_LEN ring address
	job_packet[0] = rte_cpu_to_le_64(
		(uint64_t)rxq->dta_rx_pkt_len_ring_iova +
		(rxq->nb_dta_rx_ring_head << 3)); // pkt_len ring entry size is 8B
	job_packet[1] = rte_cpu_to_le_64((uint64_t) EM_RXQ_REARM_THRESH);
	// Set the completion address to the job_packet[2]
	// completion index is calculated using nb_dta_rx_ring_head
	uint64_t rx_comp_offset;
	#if DEFAULT_TX_RS_THRESH == 64
	// rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 6) << 6; // 64B per completion entry
	rx_comp_offset = rxq->nb_dta_rx_ring_head;
	#elif DEFAULT_TX_RS_THRESH == 32
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 5) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 16
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 4) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 8
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 3) << 6; // 64B per completion entry
	#elif DEFAULT_TX_RS_THRESH == 4
	rx_comp_offset = (rxq->nb_dta_rx_ring_head >> 2) << 6; // 64B per completion entry (BURST=4)
	#endif
	job_packet[2] = rte_cpu_to_le_64((uint64_t)(rxq->dta_rx_completion_ring_base_iova + rx_comp_offset));
	// Don't need to set wmb here.
	svuint64_t val = svld1_u64(PG64_ALLBIT, (uint64_t *)job_packet);
	svst1_u64(PG64_ALLBIT, (uint64_t *)dta_reg_base, val);

	return EM_RXQ_REARM_THRESH;	
}

static inline void
eth_em_rx_prefetch_mbuf_m2func_dta_sve(struct rte_mbuf **sw_ring)
{
	// Use scalar instruction, as gem5 doesn't support prf[] instruction
	for (int i = 0; i < 8; i++) {
		rte_prefetch0((void *)sw_ring[i]); // prefetch to L1 $
	}
	// svuint64_t prf1st = svld1_u64(PG64_256BIT, (uint64_t *)&sw_ring[0]); // 4 mbuf pointers
	// svuint64_t prf2st = svld1_u64(PG64_256BIT, (uint64_t *)&sw_ring[4]); // 4 mbuf pointers
	// svprfd_gather_u64base(PG64_256BIT, prf1st, SV_PLDL1KEEP); // Prefetch mbuf's part to L1 $
	// svprfd_gather_u64base(PG64_256BIT, prf2st, SV_PLDL1KEEP); // Prefetch mbuf's part to L1 $
}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_double_comp_sve512(struct em_rx_queue *rxq, struct rte_mbuf **sw_ring,
	volatile uint8_t *descriptor_start, struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
#define XLEN_ADJUST_LEN		32
#define RSS_ADJUST_LEN		16
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(28, -4)
	volatile union e1000_adv_rx_desc *rxdp = (volatile union e1000_adv_rx_desc *)descriptor_start;
	EM_SVE_KEY_FIELD_S key_field;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;

	uint16_t xlen_adjust[XLEN_ADJUST_LEN] = {
		0,  0xffff, 1,  0xffff,    /* 1st mbuf: xlen */
		2,  0xffff, 3,  0xffff,    /* 2st mbuf: xlen */
		4,  0xffff, 5,  0xffff,    /* 3st mbuf: xlen */
		6,  0xffff, 7,  0xffff,    /* 4st mbuf: xlen */
		8,  0xffff, 9,  0xffff,    /* 5st mbuf: xlen */
		10, 0xffff, 11, 0xffff,    /* 6st mbuf: xlen */
		12, 0xffff, 13, 0xffff,    /* 7st mbuf: xlen */
		14, 0xffff, 15, 0xffff,    /* 8st mbuf: xlen */
	};

	uint32_t rss_adjust[RSS_ADJUST_LEN] = {
		0, 0xffff,        /* 1st mbuf: rss */
		1, 0xffff,        /* 2st mbuf: rss */
		2, 0xffff,        /* 3st mbuf: rss */
		3, 0xffff,        /* 4st mbuf: rss */
		4, 0xffff,        /* 5st mbuf: rss */
		5, 0xffff,        /* 6st mbuf: rss */
		6, 0xffff,        /* 7st mbuf: rss */
		7, 0xffff,        /* 8st mbuf: rss */
	};

	svbool_t pg32 = svwhilelt_b32(0, EM_DESCS_PER_LOOP_SVE512); // To load data only for 8 mbufs
	svuint16_t xlen_tbl1 = svld1_u16(PG16_256BIT, xlen_adjust);
	svuint16_t xlen_tbl2 = svld1_u16(PG16_256BIT, &xlen_adjust[16]);
	svuint32_t rss_tbl1 = svld1_u32(PG32_256BIT, rss_adjust);
	svuint32_t rss_tbl2 = svld1_u32(PG32_256BIT, &rss_adjust[8]);

	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
					rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t mbp1st, mbp2st, mbuf_init;
		svuint64_t xlen1st, xlen2st, rss1st, rss2st, vlan1st, vlan2st, xlen_vlan_1st, xlen_vlan_2st;
		svuint32_t staterr, hlen_type_rss, xlen_vlan, rss, xlen, vlan;

		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);

		/* Load 8 status_error */	
		staterr = svld1_gather_u32offset_u32(pg32, (uint32_t *)rxdp,
			svindex_u32(DESC_FIELD_STATERR, DESC_SIZE));
		/* load 4 mbuf pointer */
		mbp1st = svld1_u64(PG64_256BIT, (uint64_t *)&sw_ring[pos]);
		/* load 4 more mbuf pointer */
		mbp2st = svld1_u64(PG64_256BIT, (uint64_t *)&sw_ring[pos + 4]);
		/* store 4 mbuf pointer into rx_pkts */
		svst1_u64(PG64_256BIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		/* load key field to vector reg */
		hlen_type_rss = svld1_gather_u32offset_u32(pg32, (uint32_t *)rxdp,
				svindex_u32(DESC_FIELD_HLEN_TYPE_RSS, DESC_SIZE));
		rss = svld1_gather_u32offset_u32(pg32, (uint32_t *)rxdp,
				svindex_u32(DESC_FIELD_RSS, DESC_SIZE));
		
		/* store 4 mbuf pointer into rx_pkts again */
		svst1_u64(PG64_256BIT, (uint64_t *)&rx_pkts[pos + 4], mbp2st);

		/* load xlen_vlan to extract datalen, pktlen and vlan*/
		xlen_vlan = svld1_gather_u32offset_u32(pg32, (uint32_t *)rxdp,
                          svindex_u32(DESC_FIELD_XLEN, DESC_SIZE));
		xlen = svand_n_u32_z(PG32_256BIT, xlen_vlan, 0x0000FFFF); // extract lower 16 bits
		vlan = svlsr_n_u32_z(PG32_256BIT, xlen_vlan, 16); // extract upper 16 bits

		/* store key field to stash buffer */
		svst1_u32(pg32, (uint32_t *)key_field.hlen_type_rss, hlen_type_rss);
		svst1_u32(pg32, (uint32_t *)key_field.staterr, staterr);

		/* sub crc_len for xlen */
		xlen = svsub_n_u32_z(PG32_256BIT, xlen, rxq->crc_len);

		/* init mbuf_initializer */
		mbuf_init = svdup_n_u64((uint64_t)rxq->mbuf_initializer);

		/* Make datalen, pktlen, vlan and rss */
        vlan1st = svreinterpret_u64_u16(
                svtbl_u16(svreinterpret_u16_u32(vlan), xlen_tbl1));
        vlan2st = svreinterpret_u64_u16(
                svtbl_u16(svreinterpret_u16_u32(vlan), xlen_tbl2));
        xlen1st = svreinterpret_u64_u16(
			svtbl_u16(svreinterpret_u16_u32(xlen), xlen_tbl1));
        xlen2st = svreinterpret_u64_u16(
                svtbl_u16(svreinterpret_u16_u32(xlen), xlen_tbl2));
		rss1st = svreinterpret_u64_u32(
			svtbl_u32(svreinterpret_u32_u32(rss), rss_tbl1));
		rss2st = svreinterpret_u64_u32(
			svtbl_u32(svreinterpret_u32_u32(rss), rss_tbl2));

		/* Make 64-bit pktlen_datalen_vlantci */
        xlen_vlan_1st = svorr_u64_z(PG64_256BIT,
            svlsl_n_u64_z(PG64_256BIT, vlan1st, 48), // VLAN_TCI MSB 16 bit
            svorr_u64_z(PG64_256BIT,
                svlsl_n_u64_z(PG64_256BIT, xlen1st, 32), // DATA_LEN Next MSB 16bit
                xlen1st)); // PKT_LEN LSB 32bit
        xlen_vlan_2st = svorr_u64_z(PG64_256BIT,
            svlsl_n_u64_z(PG64_256BIT, vlan2st, 48), // VLAN_TCI MSB 16 bit
            svorr_u64_z(PG64_256BIT,
                svlsl_n_u64_z(PG64_256BIT, xlen2st, 32), // DATA_LEN Next MSB 16bit
                xlen2st)); // PKT_LEN LSB 32bit
		
		/* save mbuf_initializer */
		svst1_scatter_u64base_offset_u64(PG64_256BIT, mbp1st,
			offsetof(struct rte_mbuf, rearm_data), mbuf_init);
		svst1_scatter_u64base_offset_u64(PG64_256BIT, mbp2st,
			offsetof(struct rte_mbuf, rearm_data), mbuf_init);

		/* save datalen,pktlen,vlan and rss */
		svst1_scatter_u64base_offset_u64(PG64_256BIT, mbp1st,
            offsetof(struct rte_mbuf, pkt_len), xlen_vlan_1st);
        svst1_scatter_u64base_offset_u64(PG64_256BIT, mbp1st,
            offsetof(struct rte_mbuf, hash.rss), rss1st);
        svst1_scatter_u64base_offset_u64(PG64_256BIT, mbp2st,
            offsetof(struct rte_mbuf, pkt_len), xlen_vlan_2st);
        svst1_scatter_u64base_offset_u64(PG64_256BIT, mbp2st,
            offsetof(struct rte_mbuf, hash.rss), rss2st);   
        
		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);
		
		for (uint64_t i = 0; i < desc_valid_num; i++) {
			uint64_t pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, key_field.hlen_type_rss[i]);
			pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(key_field.staterr[i]);
			pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(key_field.staterr[i]);
			rx_pkts[pos + i]->ol_flags = pkt_flags;
			rx_pkts[pos + i]->packet_type = em_rxd_pkt_info_to_pkt_type((uint16_t)(key_field.hlen_type_rss[i]));
		}

		eth_em_rx_prefetch_mbuf_m2func_dta_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);

		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	// if (rxq->completion_buffer_index == 0) {
	// 	rxq->rxrearm_nb2 += nb_rx;
	// } else {
	// 	rxq->rxrearm_nb += nb_rx;
	// }
	return nb_rx;

}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_double_comp_sve512_eff(struct em_rx_queue *rxq, struct rte_mbuf **sw_ring,
	volatile uint8_t *descriptor_start, struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
	// To use the style used in ice driver.
	// Tend to use less scatter/gather load/store instructions
	// and instead use more svtbl instructions
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(56, -8)
#define MBUF_REARM_OFFSET offsetof(struct rte_mbuf, data_off)
	volatile union e1000_adv_rx_desc *rxdp = (volatile union e1000_adv_rx_desc *)descriptor_start;
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;

	uint8_t shuffle_idx[64];
	for (int i = 0; i < 4; i++) {
        int base = i * 16;      // descriptor i's starting byte offset

        int dst = i * 16;       // mbuf i's starting byte offset (0, 16, 32, 48)

        // packet_type: 4B → Not now (0xFF)
        shuffle_idx[dst + 0] = 0xFF;
        shuffle_idx[dst + 1] = 0xFF;
        shuffle_idx[dst + 2] = 0xFF;
        shuffle_idx[dst + 3] = 0xFF;

        // pkt_len: 2B (desc offset 12–13)
        shuffle_idx[dst + 4] = base + 12;
        shuffle_idx[dst + 5] = base + 13;

        // padding or skip
        shuffle_idx[dst + 6] = 0xFF;
        shuffle_idx[dst + 7] = 0xFF;

        // data_len: 2B (same as pkt_len)
        shuffle_idx[dst + 8] = base + 12;
        shuffle_idx[dst + 9] = base + 13;

        // vlan_tci: 2B (offset 14–15)
        shuffle_idx[dst + 10] = base + 14;
        shuffle_idx[dst + 11] = base + 15;

        // rss: 4B - Not now (0xFF)
        shuffle_idx[dst + 12] = base + 4;
        shuffle_idx[dst + 13] = base + 5;
        shuffle_idx[dst + 14] = base + 6;
        shuffle_idx[dst + 15] = base + 7;
    }
    svuint8_t desc_to_mbuf_vec = svld1(PG8_ALLBIT, shuffle_idx);

    // 2. extract each uint64_t element from svuint64_t vector
    svuint64_t indices = svindex_u64(0, 1); // [0, 1, 2, 3, 4, 5, 6, 7, ...]
    svbool_t pg_64_p0_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 0);
    svbool_t pg_64_p1_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 1);
    svbool_t pg_64_p2_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 2);
    svbool_t pg_64_p3_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 3);
    svbool_t pg_64_p4_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 4);
    svbool_t pg_64_p5_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 5);
    svbool_t pg_64_p6_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 6);
    svbool_t pg_64_p7_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 7);

    // extract 16-bit pkt_info from svuint16_t vector
    svuint16_t indices16 = svindex_u16(0, 1);
    svbool_t pg_pktinfo_0 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 0);
    svbool_t pg_pktinfo_1 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 8);
    svbool_t pg_pktinfo_2 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 16);
    svbool_t pg_pktinfo_3 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 24);

	// 4. to sub crc from pkt_len & data_len
    int32_t crc_pattern[16] = {
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0
    };
    svint32_t crc_adjust = svld1_s32(PG32_ALLBIT, crc_pattern);
	// 5. to extract pkt_info (4:10) from 128-bit (16B) descriptor
    const uint16_t pktinfo_mask_arr[32] = {
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
    };
    svuint16_t pktinfo_mask = svld1_u16(PG16_ALLBIT, pktinfo_mask_arr);

    // To insert pkt_type into mbuf
    // Activate only (0~3, 16~19, 32~35, 48~51)
    uint8_t pkt_mask_bytes[64] = {0};
    for (int i = 0; i < 4; i++) {
        int base = i * 16;
        pkt_mask_bytes[base + 0] = 0xFF;
        pkt_mask_bytes[base + 1] = 0xFF;
        pkt_mask_bytes[base + 2] = 0xFF;
        pkt_mask_bytes[base + 3] = 0xFF;
    }
    svbool_t blend_pred = svcmpeq_u8(PG8_ALLBIT, svld1_u8(PG8_ALLBIT, pkt_mask_bytes), svdup_u8(0xFF));

    uint32_t tbl_idx0_3_1st[16] = {
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx0_3_1st);
    uint32_t tbl_idx4_7_1st[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx4_7_1st);

    uint32_t tbl_idx0_3_2nd[16] = {// 2,6,10,14
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx0_3_2nd);
    uint32_t tbl_idx4_7_2nd[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx4_7_2nd);

    // 3-bit index table: bit 0 = vlan, bit 1-2 = checksum error
    static const uint64_t vlan_cksum_flags_tbl[8] = {
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                           // 000
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                            // 001
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                           // 010
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD,                            // 011
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                       // 100
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                        // 101
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                       // 110
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD                         // 111
    };
    svuint64_t vlan_cksum_tbl_vec = svld1_u64(PG64_ALLBIT, vlan_cksum_flags_tbl);

    static const uint64_t rss_flags_tbl[2] = {
        0,
        PKT_RX_RSS_HASH
    };
    svuint64_t rss_tbl_vec = svld1_u64(PG64_128BIT, rss_flags_tbl);

    // mbuf initializer - 256-bit
    static uint64_t mbuf_initializer[4] = { 
        0, 0, 0, 0
    };
    mbuf_initializer[0] = rxq->mbuf_initializer;
    svuint64_t mbuf_init_vec = svld1_u64(PG64_256BIT, mbuf_initializer);

    svbool_t blend_pred_1st_lane = svcmpeq_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[1]
    svbool_t blend_pred_2_3_lane = svcmpgt_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[2,3]
	// initialization end
	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t dd_clz, mbp1st;
		svuint8_t  dd_0_7_u8;
		svuint64_t desc_data0_3, desc_data4_7, rearm0, rearm1, rearm2, rearm3, rearm4, rearm5, rearm6, rearm7;
		svuint64_t ptype0, ptype1, ptype2, ptype3, ptype4, ptype5, ptype6, ptype7;
		svuint8_t mbuf_ptype_0_3, mbuf_ptype_4_7;
		svuint16_t pktinfo_0_3, pktinfo_4_7;
		uint16_t pktinfo0, pktinfo1, pktinfo2, pktinfo3, pktinfo4, pktinfo5, pktinfo6, pktinfo7;

		// Load 64B aligned data for 4 descriptors
		desc_data0_3 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0]);
		desc_data4_7 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4]);

		/* load 8 mbuf pointer */
		mbp1st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos]);

		/* store 8 mbuf pointer into rx_pkts */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		// convert descriptors 0-7 into mbufs, re-arrange fields.
		mbuf_ptype_0_3 = svtbl_u8(svreinterpret_u8_u64(desc_data0_3), desc_to_mbuf_vec);
		mbuf_ptype_4_7 = svtbl_u8(svreinterpret_u8_u64(desc_data4_7), desc_to_mbuf_vec);

		// sub crc_len
		mbuf_ptype_0_3 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_0_3), crc_adjust));
		mbuf_ptype_4_7 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_4_7), crc_adjust));

		// extract pkt_info (4:10) from 128-bit (16B) descriptor svuint16_t
		pktinfo_0_3 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT, 
			svreinterpret_u16_u64(desc_data0_3), pktinfo_mask), 4);
		pktinfo_4_7 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT,
			svreinterpret_u16_u64(desc_data4_7), pktinfo_mask), 4);
		
		pktinfo0 = svlastb_u16(pg_pktinfo_0, pktinfo_0_3);
		pktinfo1 = svlastb_u16(pg_pktinfo_1, pktinfo_0_3);
		pktinfo2 = svlastb_u16(pg_pktinfo_2, pktinfo_0_3);
		pktinfo3 = svlastb_u16(pg_pktinfo_3, pktinfo_0_3);
		pktinfo4 = svlastb_u16(pg_pktinfo_0, pktinfo_4_7);
		pktinfo5 = svlastb_u16(pg_pktinfo_1, pktinfo_4_7);
		pktinfo6 = svlastb_u16(pg_pktinfo_2, pktinfo_4_7);
		pktinfo7 = svlastb_u16(pg_pktinfo_3, pktinfo_4_7);

		uint32_t ptypes_scalar0_3[16] = {
			ptype_tbl[pktinfo0], 0, 0, 0,
			ptype_tbl[pktinfo1], 0, 0, 0,
			ptype_tbl[pktinfo2], 0, 0, 0,
			ptype_tbl[pktinfo3], 0, 0, 0
		};
		uint32_t ptypes_scalar4_7[16] = {
			ptype_tbl[pktinfo4], 0, 0, 0,
			ptype_tbl[pktinfo5], 0, 0, 0,
			ptype_tbl[pktinfo6], 0, 0, 0,
			ptype_tbl[pktinfo7], 0, 0, 0
		};

		svuint8_t ptype_vec0_3 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar0_3);
		svuint8_t ptype_vec4_7 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar4_7);

		// blend ptype into mbuf_ptype
		mbuf_ptype_0_3 = svsel_u8(blend_pred, ptype_vec0_3, mbuf_ptype_0_3);
		mbuf_ptype_4_7 = svsel_u8(blend_pred, ptype_vec4_7, mbuf_ptype_4_7);

		// mbuf_ptype_0_3
		svuint64_t mbuf_ptype_0_3_u64 = svreinterpret_u64_u8(mbuf_ptype_0_3);
		ptype0 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 6); //rotate ptype0 to be located at lane[2:3]
		ptype1 = mbuf_ptype_0_3_u64;
		ptype2 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 2);
		ptype3 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 4);

		// mbuf_ptype_4_7
		svuint64_t mbuf_ptype_4_7_u64 = svreinterpret_u64_u8(mbuf_ptype_4_7);
		ptype4 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 6);
		ptype5 = mbuf_ptype_4_7_u64;
		ptype6 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 2);
		ptype7 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 4);

		// To extract bit 15 from pkt_info & bit 8, 29, 30 from status_error
		// 1. reinterpret to 32-bit view
		svuint32_t desc_data0_3_u32 = svreinterpret_u32_u64(desc_data0_3);
		svuint32_t desc_data4_7_u32 = svreinterpret_u32_u64(desc_data4_7);

		// 2. bit 15 from lo_dword.data
		svuint32_t rss_mask = svdup_n_u32(1 << 15);
		svbool_t sel_pred = svwhilelt_b32(0, 8);
		// extract .data from index 0, 4, 8, 12 (desc 0, 1, 2, 3)
		svuint32_t data_fields_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_0_7 = svsel_u32(sel_pred, data_fields_0_3, data_fields_4_7); //concatenate desc0-7 data
		
		// 3. bit 8, 29, 30 from status_error (index 2, 6, 10, 14)
		svuint32_t status_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_0_7 = svsel_u32(sel_pred, status_0_3, status_4_7); //concatenate desc0-7 status

		// 1. merge mbuf_init & mbuf_ptype
		rearm0 = svsel_u64(blend_pred_2_3_lane, ptype0, mbuf_init_vec);
		rearm1 = svsel_u64(blend_pred_2_3_lane, ptype1, mbuf_init_vec);
		rearm2 = svsel_u64(blend_pred_2_3_lane, ptype2, mbuf_init_vec);
		rearm3 = svsel_u64(blend_pred_2_3_lane, ptype3, mbuf_init_vec);
		rearm4 = svsel_u64(blend_pred_2_3_lane, ptype4, mbuf_init_vec);
		rearm5 = svsel_u64(blend_pred_2_3_lane, ptype5, mbuf_init_vec);
		rearm6 = svsel_u64(blend_pred_2_3_lane, ptype6, mbuf_init_vec);
		rearm7 = svsel_u64(blend_pred_2_3_lane, ptype7, mbuf_init_vec);

		// extract bit 15 and mask to 1-bit
		svuint32_t rss_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, data_fields_0_7, rss_mask), 15);
		// VLAN bit 8
		svuint32_t vlan_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, status_0_7, svdup_n_u32(1 << 8)), 8);
		// IP/L4 checksum 29, 30 -> shift 29, mask 0b11
		svuint32_t ip_l4_cksum_0_7 = svlsr_n_u32_x(PG32_ALLBIT, status_0_7, 29);
		ip_l4_cksum_0_7 = svand_u32_x(PG32_ALLBIT, ip_l4_cksum_0_7, svdup_n_u32(0b11));

		// 4. extract rss flag from rss field
		svuint64_t rss_flags = svtbl_u64(rss_tbl_vec, svreinterpret_u64_u32(rss_0_7));

		// 5. merge vlan, ip_l4_cksum into one 32-bit vector // 0-1 bit: ip_l4_cksum, 2 bit: vlan 
		svuint32_t vlan_ip_l4_cksum_0_7 = svorr_u32_x(PG32_ALLBIT,
											svlsl_n_u32_x(PG32_ALLBIT, vlan_0_7, 2),
											ip_l4_cksum_0_7);
		svuint64_t vlan_cksum_flags = svtbl_u64(vlan_cksum_tbl_vec, svreinterpret_u64_u32(vlan_ip_l4_cksum_0_7));

		// 6. merge vlan_cksum_flags, rss_flags into one 64-bit vector
		svuint64_t ol_flags_0_7 = svorr_u64_x(PG64_ALLBIT, rss_flags, vlan_cksum_flags);

		// merge 0-63bit:rearm data (rxq->mbuf_initializer), 64-127bit:ol_flags, 128-255bit:mbuf_ptype
		// 1. rearm & ol_flags_0_7 merge
		rearm0 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 7), rearm0);
		rearm1 = svsel_u64(blend_pred_1st_lane, ol_flags_0_7, rearm1);
		rearm2 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 1), rearm2);
		rearm3 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 2), rearm3);
		rearm4 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 3), rearm4);
		rearm5 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 4), rearm5);
		rearm6 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 5), rearm6);
		rearm7 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 6), rearm7);

		// Store to mbuf
		svuint64_t mbuf_rearm_ptr_1st = svadd_u64_x(PG64_ALLBIT, mbp1st, svdup_n_u64(MBUF_REARM_OFFSET));
		uint64_t dst_ptr0 = svlastb_u64(pg_64_p0_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr1 = svlastb_u64(pg_64_p1_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr2 = svlastb_u64(pg_64_p2_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr3 = svlastb_u64(pg_64_p3_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr4 = svlastb_u64(pg_64_p4_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr5 = svlastb_u64(pg_64_p5_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr6 = svlastb_u64(pg_64_p6_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr7 = svlastb_u64(pg_64_p7_64, mbuf_rearm_ptr_1st);
		svst1(PG64_256BIT, (void*)dst_ptr0, rearm0);
		svst1(PG64_256BIT, (void*)dst_ptr1, rearm1);
		svst1(PG64_256BIT, (void*)dst_ptr2, rearm2);
		svst1(PG64_256BIT, (void*)dst_ptr3, rearm3);
		svst1(PG64_256BIT, (void*)dst_ptr4, rearm4);
		svst1(PG64_256BIT, (void*)dst_ptr5, rearm5);
		svst1(PG64_256BIT, (void*)dst_ptr6, rearm6);
		svst1(PG64_256BIT, (void*)dst_ptr7, rearm7);

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);

		eth_em_rx_prefetch_mbuf_m2func_dta_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);

		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	// if (rxq->completion_buffer_index == 0) {
	// 	rxq->rxrearm_nb2 += nb_rx;
	// } else {
	// 	rxq->rxrearm_nb += nb_rx;
	// }
	return nb_rx;	
}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff(struct em_rx_queue *rxq, struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
	// To use the style used in ice driver.
	// Tend to use less scatter/gather load/store instructions
	// and instead use more svtbl instructions
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(56, -8)
#define MBUF_REARM_OFFSET offsetof(struct rte_mbuf, data_off)
	uint16_t rx_id = rxq->nb_dta_rx_ring_tail;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;

	uint8_t shuffle_idx[64];
	for (int i = 0; i < 4; i++) {
        int base = i * 16;      // descriptor i's starting byte offset

        int dst = i * 16;       // mbuf i's starting byte offset (0, 16, 32, 48)

        // packet_type: 4B → Not now (0xFF)
        shuffle_idx[dst + 0] = 0xFF;
        shuffle_idx[dst + 1] = 0xFF;
        shuffle_idx[dst + 2] = 0xFF;
        shuffle_idx[dst + 3] = 0xFF;

        // pkt_len: 2B (desc offset 12–13)
        shuffle_idx[dst + 4] = base + 12;
        shuffle_idx[dst + 5] = base + 13;

        // padding or skip
        shuffle_idx[dst + 6] = 0xFF;
        shuffle_idx[dst + 7] = 0xFF;

        // data_len: 2B (same as pkt_len)
        shuffle_idx[dst + 8] = base + 12;
        shuffle_idx[dst + 9] = base + 13;

        // vlan_tci: 2B (offset 14–15)
        shuffle_idx[dst + 10] = base + 14;
        shuffle_idx[dst + 11] = base + 15;

        // rss: 4B - Not now (0xFF)
        shuffle_idx[dst + 12] = base + 4;
        shuffle_idx[dst + 13] = base + 5;
        shuffle_idx[dst + 14] = base + 6;
        shuffle_idx[dst + 15] = base + 7;
    }
    svuint8_t desc_to_mbuf_vec = svld1(PG8_ALLBIT, shuffle_idx);

    // 2. extract each uint64_t element from svuint64_t vector
    svuint64_t indices = svindex_u64(0, 1); // [0, 1, 2, 3, 4, 5, 6, 7, ...]
    svbool_t pg_64_p0_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 0);
    svbool_t pg_64_p1_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 1);
    svbool_t pg_64_p2_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 2);
    svbool_t pg_64_p3_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 3);
    svbool_t pg_64_p4_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 4);
    svbool_t pg_64_p5_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 5);
    svbool_t pg_64_p6_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 6);
    svbool_t pg_64_p7_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 7);

    // extract 16-bit pkt_info from svuint16_t vector
    svuint16_t indices16 = svindex_u16(0, 1);
    svbool_t pg_pktinfo_0 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 0);
    svbool_t pg_pktinfo_1 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 8);
    svbool_t pg_pktinfo_2 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 16);
    svbool_t pg_pktinfo_3 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 24);

	// 4. to sub crc from pkt_len & data_len
    int32_t crc_pattern[16] = {
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0
    };
    svint32_t crc_adjust = svld1_s32(PG32_ALLBIT, crc_pattern);
	// 5. to extract pkt_info (4:10) from 128-bit (16B) descriptor
    const uint16_t pktinfo_mask_arr[32] = {
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
    };
    svuint16_t pktinfo_mask = svld1_u16(PG16_ALLBIT, pktinfo_mask_arr);

    // To insert pkt_type into mbuf
    // Activate only (0~3, 16~19, 32~35, 48~51)
    uint8_t pkt_mask_bytes[64] = {0};
    for (int i = 0; i < 4; i++) {
        int base = i * 16;
        pkt_mask_bytes[base + 0] = 0xFF;
        pkt_mask_bytes[base + 1] = 0xFF;
        pkt_mask_bytes[base + 2] = 0xFF;
        pkt_mask_bytes[base + 3] = 0xFF;
    }
    svbool_t blend_pred = svcmpeq_u8(PG8_ALLBIT, svld1_u8(PG8_ALLBIT, pkt_mask_bytes), svdup_u8(0xFF));

    uint32_t tbl_idx0_3_1st[16] = {
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx0_3_1st);
    uint32_t tbl_idx4_7_1st[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx4_7_1st);

    uint32_t tbl_idx0_3_2nd[16] = {// 2,6,10,14
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx0_3_2nd);
    uint32_t tbl_idx4_7_2nd[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx4_7_2nd);

    // 3-bit index table: bit 0 = vlan, bit 1-2 = checksum error
    static const uint64_t vlan_cksum_flags_tbl[8] = {
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                           // 000
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                            // 001
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                           // 010
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD,                            // 011
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                       // 100
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                        // 101
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                       // 110
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD                         // 111
    };
    svuint64_t vlan_cksum_tbl_vec = svld1_u64(PG64_ALLBIT, vlan_cksum_flags_tbl);

    static const uint64_t rss_flags_tbl[2] = {
        0,
        PKT_RX_RSS_HASH
    };
    svuint64_t rss_tbl_vec = svld1_u64(PG64_128BIT, rss_flags_tbl);

    // mbuf initializer - 256-bit
    static uint64_t mbuf_initializer[4] = { 
        0, 0, 0, 0
    };
    mbuf_initializer[0] = rxq->mbuf_initializer;
    svuint64_t mbuf_init_vec = svld1_u64(PG64_256BIT, mbuf_initializer);

    svbool_t blend_pred_1st_lane = svcmpeq_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[1]
    svbool_t blend_pred_2_3_lane = svcmpgt_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[2,3]
	// initialization end
	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t dd_clz, mbp1st;
		svuint8_t  dd_0_7_u8;
		svuint64_t desc_data0_3, desc_data4_7, rearm0, rearm1, rearm2, rearm3, rearm4, rearm5, rearm6, rearm7;
		svuint64_t ptype0, ptype1, ptype2, ptype3, ptype4, ptype5, ptype6, ptype7;
		svuint8_t mbuf_ptype_0_3, mbuf_ptype_4_7;
		svuint16_t pktinfo_0_3, pktinfo_4_7;
		uint16_t pktinfo0, pktinfo1, pktinfo2, pktinfo3, pktinfo4, pktinfo5, pktinfo6, pktinfo7;

		// Load 64B aligned data for 4 descriptors
		desc_data0_3 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0]);
		desc_data4_7 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4]);

		/* load 8 mbuf pointer */
		mbp1st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos]);

		/* store 8 mbuf pointer into rx_pkts */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		// convert descriptors 0-7 into mbufs, re-arrange fields.
		mbuf_ptype_0_3 = svtbl_u8(svreinterpret_u8_u64(desc_data0_3), desc_to_mbuf_vec);
		mbuf_ptype_4_7 = svtbl_u8(svreinterpret_u8_u64(desc_data4_7), desc_to_mbuf_vec);

		// sub crc_len
		mbuf_ptype_0_3 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_0_3), crc_adjust));
		mbuf_ptype_4_7 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_4_7), crc_adjust));

		// extract pkt_info (4:10) from 128-bit (16B) descriptor svuint16_t
		pktinfo_0_3 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT, 
			svreinterpret_u16_u64(desc_data0_3), pktinfo_mask), 4);
		pktinfo_4_7 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT,
			svreinterpret_u16_u64(desc_data4_7), pktinfo_mask), 4);
		
		pktinfo0 = svlastb_u16(pg_pktinfo_0, pktinfo_0_3);
		pktinfo1 = svlastb_u16(pg_pktinfo_1, pktinfo_0_3);
		pktinfo2 = svlastb_u16(pg_pktinfo_2, pktinfo_0_3);
		pktinfo3 = svlastb_u16(pg_pktinfo_3, pktinfo_0_3);
		pktinfo4 = svlastb_u16(pg_pktinfo_0, pktinfo_4_7);
		pktinfo5 = svlastb_u16(pg_pktinfo_1, pktinfo_4_7);
		pktinfo6 = svlastb_u16(pg_pktinfo_2, pktinfo_4_7);
		pktinfo7 = svlastb_u16(pg_pktinfo_3, pktinfo_4_7);

		uint32_t ptypes_scalar0_3[16] = {
			ptype_tbl[pktinfo0], 0, 0, 0,
			ptype_tbl[pktinfo1], 0, 0, 0,
			ptype_tbl[pktinfo2], 0, 0, 0,
			ptype_tbl[pktinfo3], 0, 0, 0
		};
		uint32_t ptypes_scalar4_7[16] = {
			ptype_tbl[pktinfo4], 0, 0, 0,
			ptype_tbl[pktinfo5], 0, 0, 0,
			ptype_tbl[pktinfo6], 0, 0, 0,
			ptype_tbl[pktinfo7], 0, 0, 0
		};

		svuint8_t ptype_vec0_3 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar0_3);
		svuint8_t ptype_vec4_7 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar4_7);

		// blend ptype into mbuf_ptype
		mbuf_ptype_0_3 = svsel_u8(blend_pred, ptype_vec0_3, mbuf_ptype_0_3);
		mbuf_ptype_4_7 = svsel_u8(blend_pred, ptype_vec4_7, mbuf_ptype_4_7);

		// mbuf_ptype_0_3
		svuint64_t mbuf_ptype_0_3_u64 = svreinterpret_u64_u8(mbuf_ptype_0_3);
		ptype0 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 6); //rotate ptype0 to be located at lane[2:3]
		ptype1 = mbuf_ptype_0_3_u64;
		ptype2 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 2);
		ptype3 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 4);

		// mbuf_ptype_4_7
		svuint64_t mbuf_ptype_4_7_u64 = svreinterpret_u64_u8(mbuf_ptype_4_7);
		ptype4 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 6);
		ptype5 = mbuf_ptype_4_7_u64;
		ptype6 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 2);
		ptype7 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 4);

		// To extract bit 15 from pkt_info & bit 8, 29, 30 from status_error
		// 1. reinterpret to 32-bit view
		svuint32_t desc_data0_3_u32 = svreinterpret_u32_u64(desc_data0_3);
		svuint32_t desc_data4_7_u32 = svreinterpret_u32_u64(desc_data4_7);

		// 2. bit 15 from lo_dword.data
		svuint32_t rss_mask = svdup_n_u32(1 << 15);
		svbool_t sel_pred = svwhilelt_b32(0, 8);
		// extract .data from index 0, 4, 8, 12 (desc 0, 1, 2, 3)
		svuint32_t data_fields_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_0_7 = svsel_u32(sel_pred, data_fields_0_3, data_fields_4_7); //concatenate desc0-7 data
		
		// 3. bit 8, 29, 30 from status_error (index 2, 6, 10, 14)
		svuint32_t status_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_0_7 = svsel_u32(sel_pred, status_0_3, status_4_7); //concatenate desc0-7 status

		// 1. merge mbuf_init & mbuf_ptype
		rearm0 = svsel_u64(blend_pred_2_3_lane, ptype0, mbuf_init_vec);
		rearm1 = svsel_u64(blend_pred_2_3_lane, ptype1, mbuf_init_vec);
		rearm2 = svsel_u64(blend_pred_2_3_lane, ptype2, mbuf_init_vec);
		rearm3 = svsel_u64(blend_pred_2_3_lane, ptype3, mbuf_init_vec);
		rearm4 = svsel_u64(blend_pred_2_3_lane, ptype4, mbuf_init_vec);
		rearm5 = svsel_u64(blend_pred_2_3_lane, ptype5, mbuf_init_vec);
		rearm6 = svsel_u64(blend_pred_2_3_lane, ptype6, mbuf_init_vec);
		rearm7 = svsel_u64(blend_pred_2_3_lane, ptype7, mbuf_init_vec);

		// extract bit 15 and mask to 1-bit
		svuint32_t rss_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, data_fields_0_7, rss_mask), 15);
		// VLAN bit 8
		svuint32_t vlan_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, status_0_7, svdup_n_u32(1 << 8)), 8);
		// IP/L4 checksum 29, 30 -> shift 29, mask 0b11
		svuint32_t ip_l4_cksum_0_7 = svlsr_n_u32_x(PG32_ALLBIT, status_0_7, 29);
		ip_l4_cksum_0_7 = svand_u32_x(PG32_ALLBIT, ip_l4_cksum_0_7, svdup_n_u32(0b11));

		// 4. extract rss flag from rss field
		svuint64_t rss_flags = svtbl_u64(rss_tbl_vec, svreinterpret_u64_u32(rss_0_7));

		// 5. merge vlan, ip_l4_cksum into one 32-bit vector // 0-1 bit: ip_l4_cksum, 2 bit: vlan 
		svuint32_t vlan_ip_l4_cksum_0_7 = svorr_u32_x(PG32_ALLBIT,
											svlsl_n_u32_x(PG32_ALLBIT, vlan_0_7, 2),
											ip_l4_cksum_0_7);
		svuint64_t vlan_cksum_flags = svtbl_u64(vlan_cksum_tbl_vec, svreinterpret_u64_u32(vlan_ip_l4_cksum_0_7));

		// 6. merge vlan_cksum_flags, rss_flags into one 64-bit vector
		svuint64_t ol_flags_0_7 = svorr_u64_x(PG64_ALLBIT, rss_flags, vlan_cksum_flags);

		// merge 0-63bit:rearm data (rxq->mbuf_initializer), 64-127bit:ol_flags, 128-255bit:mbuf_ptype
		// 1. rearm & ol_flags_0_7 merge
		rearm0 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 7), rearm0);
		rearm1 = svsel_u64(blend_pred_1st_lane, ol_flags_0_7, rearm1);
		rearm2 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 1), rearm2);
		rearm3 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 2), rearm3);
		rearm4 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 3), rearm4);
		rearm5 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 4), rearm5);
		rearm6 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 5), rearm6);
		rearm7 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 6), rearm7);

		// Store to mbuf
		svuint64_t mbuf_rearm_ptr_1st = svadd_u64_x(PG64_ALLBIT, mbp1st, svdup_n_u64(MBUF_REARM_OFFSET));
		uint64_t dst_ptr0 = svlastb_u64(pg_64_p0_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr1 = svlastb_u64(pg_64_p1_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr2 = svlastb_u64(pg_64_p2_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr3 = svlastb_u64(pg_64_p3_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr4 = svlastb_u64(pg_64_p4_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr5 = svlastb_u64(pg_64_p5_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr6 = svlastb_u64(pg_64_p6_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr7 = svlastb_u64(pg_64_p7_64, mbuf_rearm_ptr_1st);
		svst1(PG64_256BIT, (void*)dst_ptr0, rearm0);
		svst1(PG64_256BIT, (void*)dst_ptr1, rearm1);
		svst1(PG64_256BIT, (void*)dst_ptr2, rearm2);
		svst1(PG64_256BIT, (void*)dst_ptr3, rearm3);
		svst1(PG64_256BIT, (void*)dst_ptr4, rearm4);
		svst1(PG64_256BIT, (void*)dst_ptr5, rearm5);
		svst1(PG64_256BIT, (void*)dst_ptr6, rearm6);
		svst1(PG64_256BIT, (void*)dst_ptr7, rearm7);

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);

		#if DTA_RX_COMPLETION_RING_USE == 0
		// Check DD bits at bit 1 of status_error
		svuint32_t dd_0_7 = svlsl_n_u32_z(PG32_ALLBIT, status_0_7, 31);
		dd_0_7 = svreinterpret_u32_s32(svasr_n_s32_z(PG32_ALLBIT, svreinterpret_s32_u32(dd_0_7), 31));
		dd_0_7_u8 = svtbl_u8(svreinterpret_u8_u32(dd_0_7), svreinterpret_u8_s8(GEN_VLD_U8_ZIP_INDEX));
		dd_clz = svnot_u64_z(PG64_64BIT, svreinterpret_u64_u8(dd_0_7_u8));
		dd_clz = svclz_u64_z(PG64_64BIT, dd_clz);
		svst1_u64(PG64_64BIT, &desc_valid_num, dd_clz);
		desc_valid_num /= 8; // 8-bits
		#endif

		eth_em_rx_prefetch_mbuf_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);
		
		#if DTA_RX_COMPLETION_RING_USE == 1
		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		#endif

		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}
	#if DTA_RX_COMPLETION_RING_USE == 0
	// Initialize the last rx descriptor's status as 0
	uint16_t last_desc_id = rxq->nb_dta_rx_ring_tail + EM_RXQ_REARM_THRESH - 1;
	volatile union e1000_adv_rx_desc *rxdp_last = &rxq->rx_ring[last_desc_id];
	rxdp_last->wb.upper.status_error = 0;
	#endif

	// Update the tail pointer & free descriptors
	rxq->nb_dta_rx_ring_tail += nb_rx;
	rxq->nb_dta_rx_ring_free -= nb_rx;
	// if (rxq->nb_dta_rx_ring_tail >= DTA_RING_NUM_DESC)
	// 	rxq->nb_dta_rx_ring_tail = 0;
	rxq->nb_dta_rx_ring_tail &= (uint16_t)(DTA_RING_NUM_DESC - 1);

	
	// printf("[RX][%u] SVE512 RX_DTA: %u packets received. nb_dta_rx_ring_tail updated to %u. nb_dta_rx_ring_free: %u\n",
	// 	rxq->queue_id, nb_rx, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_ring_free);
	// fflush(stdout);

	return nb_rx;	
}


static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_scalar(struct em_rx_queue *rxq,
				struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
	// This is used when remain descriptors are at the end of the ring
	// and the number of descriptors is less than EM_DESCS_PER_LOOP_SVE512.
	uint16_t rx_id = rxq->nb_dta_rx_ring_tail;
	// struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	struct em_rx_entry *sw_ring;
	struct em_rx_entry *rxe;
	struct rte_mbuf *rxm; // mbuf pointer to set
	volatile union e1000_adv_rx_desc *rx_ring;
	// volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp;
	union e1000_adv_rx_desc rxd;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;
	uint32_t staterr;
	uint32_t hlen_type_rss;
	uint16_t pkt_len;
	uint16_t nb_hold;
	uint8_t status;
	uint64_t pkt_flags;

	rx_ring = rxq->rx_ring;
	sw_ring = rxq->sw_ring;

	while (nb_rx < nb_pkts) {
		rxdp = &rx_ring[rx_id];
		staterr = rxdp->wb.upper.status_error;
		rxd = *rxdp;

		rxe = &sw_ring[rx_id];
		rx_id++;
		if (rx_id == DTA_RING_NUM_DESC) 
			rx_id = 0;
		
		/* Prefetch next mbuf */
		rte_em_prefetch(sw_ring[rx_id].mbuf);

		/*
		 * When next RX descriptor is on a cache-line boundary,
		 * prefetch the next 4 RX descriptors and the next 8 pointers
		 * to mbufs.
		 */
		if ((rx_id & 0x3) == 0) {
			rte_em_prefetch(&rx_ring[rx_id]);
			rte_em_prefetch(&sw_ring[rx_id]);
		}

		rxm = rxe->mbuf;

		pkt_len = (uint16_t) (rte_le_to_cpu_16(rxd.wb.upper.length) - 
				rxq->crc_len);
		rxm->data_off = RTE_PKTMBUF_HEADROOM;
		rte_packet_prefetch((char *)rxm->buf_addr + rxm->data_off);
		rxm->nb_segs = 1;
		rxm->next = NULL;
		rxm->pkt_len = pkt_len;
		rxm->data_len = pkt_len;
		rxm->port = rxq->port_id;
		rxm->hash.rss = rxd.wb.lower.hi_dword.rss;
		hlen_type_rss = rte_le_to_cpu_32(rxd.wb.lower.lo_dword.data);
		if ((staterr & rte_cpu_to_le_32(E1000_RXDEXT_STATERR_LB)) &&
				(rxq->flags & 0x01)) {
			rxm->vlan_tci = rte_be_to_cpu_16(rxd.wb.upper.vlan);
		} else {
			rxm->vlan_tci = rte_le_to_cpu_16(rxd.wb.upper.vlan);
		}

		pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, hlen_type_rss);
		pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(staterr);
		pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(staterr);
		rxm->ol_flags = pkt_flags;
		rxm->packet_type = em_rxd_pkt_info_to_pkt_type(rxd.wb.lower.
						lo_dword.hs_rss.pkt_info);
		/*
		 * Store the mbuf address into the next entry of the array
		 * of returned packets.
		 */
		rx_pkts[nb_rx++] = rxm;

	}

	// Update the tail pointer, but not to NIC now. Because rearm is done separately
	rxq->nb_dta_rx_ring_tail = rx_id;
	// rxq->rxrearm_nb += nb_rx;
	rxq->nb_dta_rx_ring_free -= nb_rx;

	// printf("[RX][%u] Scalar RX_DTA: %u packets received. nb_dta_rx_ring_tail updated to %u. nb_dta_rx_ring_free: %u\n",
	// 	rxq->queue_id, nb_rx, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_ring_free);
	// fflush(stdout);

	return nb_rx;
}


static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_no_meta(struct em_rx_queue *rxq, struct rte_mbuf **rx_pkts, uint16_t nb_pkts)
{
	// Only store descriptor's length (16bit) to mbuf->data_len (16bit)
	uint16_t rx_id = rxq->nb_dta_rx_ring_tail;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rx_id];
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	int pos, offset;
	uint16_t crc_len = rxq->crc_len;

	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t mbp1st;

		/* load 8 mbuf pointer */
		mbp1st = svld1_u64(PG64_ALLBIT, (uint64_t *)&sw_ring[pos]);

		/* store 8 mbuf pointer into rx_pkts */
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], mbp1st);

		/* Read rxd->length & write to mbuf->data_len - use scalar */
		uint16_t data_len0 = rxdp[0].wb.upper.length;
		uint16_t data_len1 = rxdp[1].wb.upper.length;
		uint16_t data_len2 = rxdp[2].wb.upper.length;
		uint16_t data_len3 = rxdp[3].wb.upper.length;
		uint16_t data_len4 = rxdp[4].wb.upper.length;
		uint16_t data_len5 = rxdp[5].wb.upper.length;
		uint16_t data_len6 = rxdp[6].wb.upper.length;
		uint16_t data_len7 = rxdp[7].wb.upper.length;

		// Store data_len to mbuf
		sw_ring[pos + 0].mbuf->data_len = data_len0 - crc_len;
		sw_ring[pos + 1].mbuf->data_len = data_len1 - crc_len;
		sw_ring[pos + 2].mbuf->data_len = data_len2 - crc_len;
		sw_ring[pos + 3].mbuf->data_len = data_len3 - crc_len;
		sw_ring[pos + 4].mbuf->data_len = data_len4 - crc_len;
		sw_ring[pos + 5].mbuf->data_len = data_len5 - crc_len;
		sw_ring[pos + 6].mbuf->data_len = data_len6 - crc_len;
		sw_ring[pos + 7].mbuf->data_len = data_len7 - crc_len;

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);
		
		eth_em_rx_prefetch_mbuf_sve(&sw_ring[pos +
					EM_DESCS_PER_LOOP_SVE512]);
		
		#if DTA_RX_COMPLETION_RING_USE == 1
		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		#endif

		nb_rx += desc_valid_num;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}
	// Update the tail pointer & free descriptors
	rxq->nb_dta_rx_ring_tail += nb_rx;
	rxq->nb_dta_rx_ring_free -= nb_rx;
	if (rxq->nb_dta_rx_ring_tail >= DTA_RING_NUM_DESC)
		rxq->nb_dta_rx_ring_tail = 0;

	return nb_rx;
}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff_contiguous(struct em_rx_queue *rxq, void **rx_pkts, struct rte_mbuf **metadata_ptr, uint16_t nb_pkts, uint64_t pkt_size) {
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(56, -8)
#define MBUF_REARM_OFFSET offsetof(struct rte_mbuf, data_off)
#define MBUF_METADATA_SIZE sizeof(struct rte_mbuf)
	uint16_t rx_id = rxq->nb_dta_rx_ring_tail;
	volatile void *dta_rx_contiguous_ptr = (volatile void *)(rxq->dta_rx_contiguous_data + rxq->nb_dta_rx_pipe_tail);
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	struct rte_mbuf *metadata_ring = &rxq->dta_rx_metadata_ring[rx_id];
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	uint64_t used_bytes = 0; // Used contiguous bytes
	int pos, offset;

	uint8_t shuffle_idx[64];
	for (int i = 0; i < 4; i++) {
        int base = i * 16;      // descriptor i's starting byte offset

        int dst = i * 16;       // mbuf i's starting byte offset (0, 16, 32, 48)

        // packet_type: 4B → Not now (0xFF)
        shuffle_idx[dst + 0] = 0xFF;
        shuffle_idx[dst + 1] = 0xFF;
        shuffle_idx[dst + 2] = 0xFF;
        shuffle_idx[dst + 3] = 0xFF;

        // pkt_len: 2B (desc offset 12–13)
        shuffle_idx[dst + 4] = base + 12;
        shuffle_idx[dst + 5] = base + 13;

        // padding or skip
        shuffle_idx[dst + 6] = 0xFF;
        shuffle_idx[dst + 7] = 0xFF;

        // data_len: 2B (same as pkt_len)
        shuffle_idx[dst + 8] = base + 12;
        shuffle_idx[dst + 9] = base + 13;

        // vlan_tci: 2B (offset 14–15)
        shuffle_idx[dst + 10] = base + 14;
        shuffle_idx[dst + 11] = base + 15;

        // rss: 4B - Not now (0xFF)
        shuffle_idx[dst + 12] = base + 4;
        shuffle_idx[dst + 13] = base + 5;
        shuffle_idx[dst + 14] = base + 6;
        shuffle_idx[dst + 15] = base + 7;
    }
    svuint8_t desc_to_mbuf_vec = svld1(PG8_ALLBIT, shuffle_idx);

    // 2. extract each uint64_t element from svuint64_t vector
    svuint64_t indices = svindex_u64(0, 1); // [0, 1, 2, 3, 4, 5, 6, 7, ...]
    svbool_t pg_64_p0_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 0);
    svbool_t pg_64_p1_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 1);
    svbool_t pg_64_p2_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 2);
    svbool_t pg_64_p3_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 3);
    svbool_t pg_64_p4_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 4);
    svbool_t pg_64_p5_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 5);
    svbool_t pg_64_p6_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 6);
    svbool_t pg_64_p7_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 7);

    // extract 16-bit pkt_info from svuint16_t vector
    svuint16_t indices16 = svindex_u16(0, 1);
    svbool_t pg_pktinfo_0 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 0);
    svbool_t pg_pktinfo_1 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 8);
    svbool_t pg_pktinfo_2 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 16);
    svbool_t pg_pktinfo_3 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 24);

	// 4. to sub crc from pkt_len & data_len
    int32_t crc_pattern[16] = {
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0
    };
    svint32_t crc_adjust = svld1_s32(PG32_ALLBIT, crc_pattern);
	// 5. to extract pkt_info (4:10) from 128-bit (16B) descriptor
    const uint16_t pktinfo_mask_arr[32] = {
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
    };
    svuint16_t pktinfo_mask = svld1_u16(PG16_ALLBIT, pktinfo_mask_arr);

    // To insert pkt_type into mbuf
    // Activate only (0~3, 16~19, 32~35, 48~51)
    uint8_t pkt_mask_bytes[64] = {0};
    for (int i = 0; i < 4; i++) {
        int base = i * 16;
        pkt_mask_bytes[base + 0] = 0xFF;
        pkt_mask_bytes[base + 1] = 0xFF;
        pkt_mask_bytes[base + 2] = 0xFF;
        pkt_mask_bytes[base + 3] = 0xFF;
    }
    svbool_t blend_pred = svcmpeq_u8(PG8_ALLBIT, svld1_u8(PG8_ALLBIT, pkt_mask_bytes), svdup_u8(0xFF));

    uint32_t tbl_idx0_3_1st[16] = {
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx0_3_1st);
    uint32_t tbl_idx4_7_1st[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx4_7_1st);

    uint32_t tbl_idx0_3_2nd[16] = {// 2,6,10,14
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx0_3_2nd);
    uint32_t tbl_idx4_7_2nd[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx4_7_2nd);

    // 3-bit index table: bit 0 = vlan, bit 1-2 = checksum error
    static const uint64_t vlan_cksum_flags_tbl[8] = {
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                           // 000
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                            // 001
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                           // 010
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD,                            // 011
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                       // 100
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                        // 101
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                       // 110
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD                         // 111
    };
    svuint64_t vlan_cksum_tbl_vec = svld1_u64(PG64_ALLBIT, vlan_cksum_flags_tbl);

    static const uint64_t rss_flags_tbl[2] = {
        0,
        PKT_RX_RSS_HASH
    };
    svuint64_t rss_tbl_vec = svld1_u64(PG64_128BIT, rss_flags_tbl);

    // mbuf initializer - 256-bit
    static uint64_t mbuf_initializer[4] = { 
        0, 0, 0, 0
    };
    mbuf_initializer[0] = rxq->mbuf_initializer;
    svuint64_t mbuf_init_vec = svld1_u64(PG64_256BIT, mbuf_initializer);

    svbool_t blend_pred_1st_lane = svcmpeq_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[1]
    svbool_t blend_pred_2_3_lane = svcmpgt_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[2,3]
	
	//Check sve
	svuint64_t metadata_offset = svmul_n_u64_x(PG64_ALLBIT, svindex_u64(0, 1), MBUF_METADATA_SIZE);
	// initialization end
	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t dd_clz, mb_meta_addr, mb_meta_base, conti_base;
		svuint8_t  dd_0_7_u8;
		svuint64_t desc_data0_3, desc_data4_7, rearm0, rearm1, rearm2, rearm3, rearm4, rearm5, rearm6, rearm7;
		svuint64_t ptype0, ptype1, ptype2, ptype3, ptype4, ptype5, ptype6, ptype7;
		svuint8_t mbuf_ptype_0_3, mbuf_ptype_4_7;
		svuint16_t pktinfo_0_3, pktinfo_4_7;
		uint16_t pktinfo0, pktinfo1, pktinfo2, pktinfo3, pktinfo4, pktinfo5, pktinfo6, pktinfo7;

		// Load 64B aligned data for 4 descriptors
		desc_data0_3 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0]);
		desc_data4_7 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4]);

		// load mbuf metadata address from dta_rx_meta_ring
		// Check sve
		mb_meta_base = svdup_n_u64((uintptr_t)&metadata_ring[pos]);
		mb_meta_addr = svadd_u64_x(PG64_ALLBIT, mb_meta_base, metadata_offset);
		uintptr_t contiguous_base_addr = (uintptr_t)dta_rx_contiguous_ptr + used_bytes;
		svuint64_t pkt_offset_vec = svmul_n_u64_x(PG64_ALLBIT, svindex_u64(0, 1), pkt_size);
		svuint64_t pkt_addr_vec = svadd_u64_x(PG64_ALLBIT, svdup_n_u64(contiguous_base_addr), pkt_offset_vec);
		/*Store 8 pkt address to rx_pkts*/
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], pkt_addr_vec);

		// convert descriptors 0-7 into mbufs, re-arrange fields.
		mbuf_ptype_0_3 = svtbl_u8(svreinterpret_u8_u64(desc_data0_3), desc_to_mbuf_vec);
		mbuf_ptype_4_7 = svtbl_u8(svreinterpret_u8_u64(desc_data4_7), desc_to_mbuf_vec);

		// sub crc_len
		mbuf_ptype_0_3 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_0_3), crc_adjust));
		mbuf_ptype_4_7 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_4_7), crc_adjust));

		// extract pkt_info (4:10) from 128-bit (16B) descriptor svuint16_t
		pktinfo_0_3 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT, 
			svreinterpret_u16_u64(desc_data0_3), pktinfo_mask), 4);
		pktinfo_4_7 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT,
			svreinterpret_u16_u64(desc_data4_7), pktinfo_mask), 4);
		
		pktinfo0 = svlastb_u16(pg_pktinfo_0, pktinfo_0_3);
		pktinfo1 = svlastb_u16(pg_pktinfo_1, pktinfo_0_3);
		pktinfo2 = svlastb_u16(pg_pktinfo_2, pktinfo_0_3);
		pktinfo3 = svlastb_u16(pg_pktinfo_3, pktinfo_0_3);
		pktinfo4 = svlastb_u16(pg_pktinfo_0, pktinfo_4_7);
		pktinfo5 = svlastb_u16(pg_pktinfo_1, pktinfo_4_7);
		pktinfo6 = svlastb_u16(pg_pktinfo_2, pktinfo_4_7);
		pktinfo7 = svlastb_u16(pg_pktinfo_3, pktinfo_4_7);

		uint32_t ptypes_scalar0_3[16] = {
			ptype_tbl[pktinfo0], 0, 0, 0,
			ptype_tbl[pktinfo1], 0, 0, 0,
			ptype_tbl[pktinfo2], 0, 0, 0,
			ptype_tbl[pktinfo3], 0, 0, 0
		};
		uint32_t ptypes_scalar4_7[16] = {
			ptype_tbl[pktinfo4], 0, 0, 0,
			ptype_tbl[pktinfo5], 0, 0, 0,
			ptype_tbl[pktinfo6], 0, 0, 0,
			ptype_tbl[pktinfo7], 0, 0, 0
		};

		svuint8_t ptype_vec0_3 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar0_3);
		svuint8_t ptype_vec4_7 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar4_7);

		// blend ptype into mbuf_ptype
		mbuf_ptype_0_3 = svsel_u8(blend_pred, ptype_vec0_3, mbuf_ptype_0_3);
		mbuf_ptype_4_7 = svsel_u8(blend_pred, ptype_vec4_7, mbuf_ptype_4_7);

		// mbuf_ptype_0_3
		svuint64_t mbuf_ptype_0_3_u64 = svreinterpret_u64_u8(mbuf_ptype_0_3);
		ptype0 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 6); //rotate ptype0 to be located at lane[2:3]
		ptype1 = mbuf_ptype_0_3_u64;
		ptype2 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 2);
		ptype3 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 4);

		// mbuf_ptype_4_7
		svuint64_t mbuf_ptype_4_7_u64 = svreinterpret_u64_u8(mbuf_ptype_4_7);
		ptype4 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 6);
		ptype5 = mbuf_ptype_4_7_u64;
		ptype6 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 2);
		ptype7 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 4);

		// To extract bit 15 from pkt_info & bit 8, 29, 30 from status_error
		// 1. reinterpret to 32-bit view
		svuint32_t desc_data0_3_u32 = svreinterpret_u32_u64(desc_data0_3);
		svuint32_t desc_data4_7_u32 = svreinterpret_u32_u64(desc_data4_7);

		// 2. bit 15 from lo_dword.data
		svuint32_t rss_mask = svdup_n_u32(1 << 15);
		svbool_t sel_pred = svwhilelt_b32(0, 8);
		// extract .data from index 0, 4, 8, 12 (desc 0, 1, 2, 3)
		svuint32_t data_fields_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_0_7 = svsel_u32(sel_pred, data_fields_0_3, data_fields_4_7); //concatenate desc0-7 data
		
		// 3. bit 8, 29, 30 from status_error (index 2, 6, 10, 14)
		svuint32_t status_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_0_7 = svsel_u32(sel_pred, status_0_3, status_4_7); //concatenate desc0-7 status

		// 1. merge mbuf_init & mbuf_ptype
		rearm0 = svsel_u64(blend_pred_2_3_lane, ptype0, mbuf_init_vec);
		rearm1 = svsel_u64(blend_pred_2_3_lane, ptype1, mbuf_init_vec);
		rearm2 = svsel_u64(blend_pred_2_3_lane, ptype2, mbuf_init_vec);
		rearm3 = svsel_u64(blend_pred_2_3_lane, ptype3, mbuf_init_vec);
		rearm4 = svsel_u64(blend_pred_2_3_lane, ptype4, mbuf_init_vec);
		rearm5 = svsel_u64(blend_pred_2_3_lane, ptype5, mbuf_init_vec);
		rearm6 = svsel_u64(blend_pred_2_3_lane, ptype6, mbuf_init_vec);
		rearm7 = svsel_u64(blend_pred_2_3_lane, ptype7, mbuf_init_vec);

		// extract bit 15 and mask to 1-bit
		svuint32_t rss_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, data_fields_0_7, rss_mask), 15);
		// VLAN bit 8
		svuint32_t vlan_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, status_0_7, svdup_n_u32(1 << 8)), 8);
		// IP/L4 checksum 29, 30 -> shift 29, mask 0b11
		svuint32_t ip_l4_cksum_0_7 = svlsr_n_u32_x(PG32_ALLBIT, status_0_7, 29);
		ip_l4_cksum_0_7 = svand_u32_x(PG32_ALLBIT, ip_l4_cksum_0_7, svdup_n_u32(0b11));

		// 4. extract rss flag from rss field
		svuint64_t rss_flags = svtbl_u64(rss_tbl_vec, svreinterpret_u64_u32(rss_0_7));

		// 5. merge vlan, ip_l4_cksum into one 32-bit vector // 0-1 bit: ip_l4_cksum, 2 bit: vlan 
		svuint32_t vlan_ip_l4_cksum_0_7 = svorr_u32_x(PG32_ALLBIT,
											svlsl_n_u32_x(PG32_ALLBIT, vlan_0_7, 2),
											ip_l4_cksum_0_7);
		svuint64_t vlan_cksum_flags = svtbl_u64(vlan_cksum_tbl_vec, svreinterpret_u64_u32(vlan_ip_l4_cksum_0_7));

		// 6. merge vlan_cksum_flags, rss_flags into one 64-bit vector
		svuint64_t ol_flags_0_7 = svorr_u64_x(PG64_ALLBIT, rss_flags, vlan_cksum_flags);

		// merge 0-63bit:rearm data (rxq->mbuf_initializer), 64-127bit:ol_flags, 128-255bit:mbuf_ptype
		// 1. rearm & ol_flags_0_7 merge
		rearm0 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 7), rearm0);
		rearm1 = svsel_u64(blend_pred_1st_lane, ol_flags_0_7, rearm1);
		rearm2 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 1), rearm2);
		rearm3 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 2), rearm3);
		rearm4 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 3), rearm4);
		rearm5 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 4), rearm5);
		rearm6 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 5), rearm6);
		rearm7 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 6), rearm7);

		// Store to mbuf metadata field
		svuint64_t mbuf_rearm_ptr_1st = svadd_u64_x(PG64_ALLBIT, mb_meta_addr, svdup_n_u64(MBUF_REARM_OFFSET));
		uint64_t dst_ptr0 = svlastb_u64(pg_64_p0_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr1 = svlastb_u64(pg_64_p1_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr2 = svlastb_u64(pg_64_p2_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr3 = svlastb_u64(pg_64_p3_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr4 = svlastb_u64(pg_64_p4_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr5 = svlastb_u64(pg_64_p5_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr6 = svlastb_u64(pg_64_p6_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr7 = svlastb_u64(pg_64_p7_64, mbuf_rearm_ptr_1st);
		svst1(PG64_256BIT, (void*)dst_ptr0, rearm0);
		svst1(PG64_256BIT, (void*)dst_ptr1, rearm1);
		svst1(PG64_256BIT, (void*)dst_ptr2, rearm2);
		svst1(PG64_256BIT, (void*)dst_ptr3, rearm3);
		svst1(PG64_256BIT, (void*)dst_ptr4, rearm4);
		svst1(PG64_256BIT, (void*)dst_ptr5, rearm5);
		svst1(PG64_256BIT, (void*)dst_ptr6, rearm6);
		svst1(PG64_256BIT, (void*)dst_ptr7, rearm7);

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);
		
		rte_prefetch_non_temporal(metadata_ring + pos +
					  EM_DESCS_PER_LOOP_SVE512);

		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		nb_rx += desc_valid_num;
		used_bytes += desc_valid_num * pkt_size;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	// Update the tail pointer & free descriptors
	rxq->nb_dta_rx_ring_tail += nb_rx;
	rxq->nb_dta_rx_pipe_tail += used_bytes;
	if (rxq->nb_dta_rx_ring_tail >= DTA_RING_NUM_DESC) {
		rxq->nb_dta_rx_ring_tail = 0;
		rxq->nb_dta_rx_pipe_tail = 0;
	}
	// Sanity check
	if (unlikely(rxq->nb_dta_rx_pipe_tail > DTA_RX_PIPE_SIZE)) {
		// printf("DPDK[RX][%u]: DTA RX pipe overflow. nb_dta_rx_pipe_tail: %ld, DTA_RX_PIPE_SIZE: %d. Have to handle!\n",
		// 	rxq->queue_id, rxq->nb_dta_rx_pipe_tail, DTA_RX_PIPE_SIZE);
		// fflush(stdout);
		rxq->nb_dta_rx_pipe_tail = 0;
	}
	*metadata_ptr = metadata_ring;
	// printf("DPDK[RX][%u]: DTA RX completed. nb_rx: %d, used_bytes: %ld, nb_dta_rx_ring_tail: %d, nb_dta_rx_pipe_tail: %ld, metadata_ptr: %p \n",
	// 	rxq->queue_id, nb_rx, used_bytes, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_pipe_tail, *metadata_ptr);
	// fflush(stdout);
	return nb_rx;
}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff_contiguous_pkt_len_from_desc(struct em_rx_queue *rxq, void **rx_pkts, struct rte_mbuf **metadata_ptr, uint16_t nb_pkts) {
#define GEN_VLD_U8_ZIP_INDEX	svindex_s8(56, -8)
#define MBUF_REARM_OFFSET offsetof(struct rte_mbuf, data_off)
#define MBUF_METADATA_SIZE sizeof(struct rte_mbuf)
	uint16_t rx_id = rxq->nb_dta_rx_ring_tail;
	volatile void *dta_rx_contiguous_ptr = (volatile void *)(rxq->dta_rx_contiguous_data + rxq->nb_dta_rx_pipe_tail);
	volatile union e1000_adv_rx_desc *rxdp = &rxq->rx_ring[rx_id];
	struct rte_mbuf *metadata_ring = &rxq->dta_rx_metadata_ring[rx_id];
	const uint32_t *ptype_tbl = rxq->ptype_tbl;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	uint64_t used_bytes = 0; // Used contiguous bytes
	int pos, offset;

	uint8_t shuffle_idx[64];
	for (int i = 0; i < 4; i++) {
        int base = i * 16;      // descriptor i's starting byte offset

        int dst = i * 16;       // mbuf i's starting byte offset (0, 16, 32, 48)

        // packet_type: 4B → Not now (0xFF)
        shuffle_idx[dst + 0] = 0xFF;
        shuffle_idx[dst + 1] = 0xFF;
        shuffle_idx[dst + 2] = 0xFF;
        shuffle_idx[dst + 3] = 0xFF;

        // pkt_len: 2B (desc offset 12–13)
        shuffle_idx[dst + 4] = base + 12;
        shuffle_idx[dst + 5] = base + 13;

        // padding or skip
        shuffle_idx[dst + 6] = 0xFF;
        shuffle_idx[dst + 7] = 0xFF;

        // data_len: 2B (same as pkt_len)
        shuffle_idx[dst + 8] = base + 12;
        shuffle_idx[dst + 9] = base + 13;

        // vlan_tci: 2B (offset 14–15)
        shuffle_idx[dst + 10] = base + 14;
        shuffle_idx[dst + 11] = base + 15;

        // rss: 4B - Not now (0xFF)
        shuffle_idx[dst + 12] = base + 4;
        shuffle_idx[dst + 13] = base + 5;
        shuffle_idx[dst + 14] = base + 6;
        shuffle_idx[dst + 15] = base + 7;
    }
    svuint8_t desc_to_mbuf_vec = svld1(PG8_ALLBIT, shuffle_idx);

    // 2. extract each uint64_t element from svuint64_t vector
    svuint64_t indices = svindex_u64(0, 1); // [0, 1, 2, 3, 4, 5, 6, 7, ...]
    svbool_t pg_64_p0_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 0);
    svbool_t pg_64_p1_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 1);
    svbool_t pg_64_p2_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 2);
    svbool_t pg_64_p3_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 3);
    svbool_t pg_64_p4_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 4);
    svbool_t pg_64_p5_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 5);
    svbool_t pg_64_p6_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 6);
    svbool_t pg_64_p7_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 7);

    // extract 16-bit pkt_info from svuint16_t vector
    svuint16_t indices16 = svindex_u16(0, 1);
    svbool_t pg_pktinfo_0 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 0);
    svbool_t pg_pktinfo_1 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 8);
    svbool_t pg_pktinfo_2 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 16);
    svbool_t pg_pktinfo_3 = svcmpeq_n_u16(PG16_ALLBIT, indices16, 24);

	// 4. to sub crc from pkt_len & data_len
    int32_t crc_pattern[16] = {
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0,
        0, -rxq->crc_len, -rxq->crc_len, 0
    };
    svint32_t crc_adjust = svld1_s32(PG32_ALLBIT, crc_pattern);
	// 5. to extract pkt_info (4:10) from 128-bit (16B) descriptor
    const uint16_t pktinfo_mask_arr[32] = {
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
        0x07F0, 0, 0, 0, 0, 0, 0, 0,
    };
    svuint16_t pktinfo_mask = svld1_u16(PG16_ALLBIT, pktinfo_mask_arr);

    // To insert pkt_type into mbuf
    // Activate only (0~3, 16~19, 32~35, 48~51)
    uint8_t pkt_mask_bytes[64] = {0};
    for (int i = 0; i < 4; i++) {
        int base = i * 16;
        pkt_mask_bytes[base + 0] = 0xFF;
        pkt_mask_bytes[base + 1] = 0xFF;
        pkt_mask_bytes[base + 2] = 0xFF;
        pkt_mask_bytes[base + 3] = 0xFF;
    }
    svbool_t blend_pred = svcmpeq_u8(PG8_ALLBIT, svld1_u8(PG8_ALLBIT, pkt_mask_bytes), svdup_u8(0xFF));

    uint32_t tbl_idx0_3_1st[16] = {
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx0_3_1st);
    uint32_t tbl_idx4_7_1st[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0, 0xFFFF,
        4, 0xFFFF,
        8, 0xFFFF,
        12, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_1st = svld1_u32(PG32_ALLBIT, tbl_idx4_7_1st);

    uint32_t tbl_idx0_3_2nd[16] = {// 2,6,10,14
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF
    };
    svuint32_t desc_0_3_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx0_3_2nd);
    uint32_t tbl_idx4_7_2nd[16] = {
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        0xFFFF, 0xFFFF,
        2, 0xFFFF,
        6, 0xFFFF,
        10, 0xFFFF,
        14, 0xFFFF
    };
    svuint32_t desc_4_7_tbl_idx_2nd = svld1_u32(PG32_ALLBIT, tbl_idx4_7_2nd);

    // 3-bit index table: bit 0 = vlan, bit 1-2 = checksum error
    static const uint64_t vlan_cksum_flags_tbl[8] = {
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                           // 000
        PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                            // 001
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                           // 010
        PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD,                            // 011
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_GOOD,                       // 100
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_GOOD | PKT_RX_L4_CKSUM_BAD,                        // 101
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_GOOD,                       // 110
        (PKT_RX_VLAN | PKT_RX_VLAN_STRIPPED) |
            PKT_RX_IP_CKSUM_BAD  | PKT_RX_L4_CKSUM_BAD                         // 111
    };
    svuint64_t vlan_cksum_tbl_vec = svld1_u64(PG64_ALLBIT, vlan_cksum_flags_tbl);

    static const uint64_t rss_flags_tbl[2] = {
        0,
        PKT_RX_RSS_HASH
    };
    svuint64_t rss_tbl_vec = svld1_u64(PG64_128BIT, rss_flags_tbl);

    // mbuf initializer - 256-bit
    static uint64_t mbuf_initializer[4] = { 
        0, 0, 0, 0
    };
    mbuf_initializer[0] = rxq->mbuf_initializer;
    svuint64_t mbuf_init_vec = svld1_u64(PG64_256BIT, mbuf_initializer);

    svbool_t blend_pred_1st_lane = svcmpeq_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[1]
    svbool_t blend_pred_2_3_lane = svcmpgt_n_u64(PG64_256BIT, svindex_u64(0, 1), 1); //Active lane[2,3]
	
	svuint64_t metadata_offset = svmul_n_u64_x(PG64_ALLBIT, svindex_u64(0, 1), MBUF_METADATA_SIZE);

	// To get pkt_len from descriptor
	uint8_t idx_pktlen_0_3[64] = {
        // packet 0
        4, 5, 6, 7, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 1
        20, 21, 22, 23, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 2
        36, 37, 38, 39, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 3
        52, 53, 54, 55, 0xFF, 0xFF, 0xFF, 0xFF,
        // Padding
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
    };
    uint8_t idx_pktlen_4_7[64] = {
        // Padding
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 4
        4, 5, 6, 7, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 5
        20, 21, 22, 23, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 6
        36, 37, 38, 39, 0xFF, 0xFF, 0xFF, 0xFF,
        // packet 7
        52, 53, 54, 55, 0xFF, 0xFF, 0xFF, 0xFF
    };
    svuint8_t pkt_len_idx_vec_0_3 = svld1_u8(PG8_ALLBIT, idx_pktlen_0_3);
    svuint8_t pkt_len_idx_vec_4_7 = svld1_u8(PG8_ALLBIT, idx_pktlen_4_7);

	// initialization end
	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				rxdp += EM_DESCS_PER_LOOP_SVE512) {
		svuint64_t dd_clz, mb_meta_addr, mb_meta_base, conti_base;
		svuint8_t  dd_0_7_u8;
		svuint64_t desc_data0_3, desc_data4_7, rearm0, rearm1, rearm2, rearm3, rearm4, rearm5, rearm6, rearm7;
		svuint64_t ptype0, ptype1, ptype2, ptype3, ptype4, ptype5, ptype6, ptype7;
		svuint8_t mbuf_ptype_0_3, mbuf_ptype_4_7;
		svuint16_t pktinfo_0_3, pktinfo_4_7;
		uint16_t pktinfo0, pktinfo1, pktinfo2, pktinfo3, pktinfo4, pktinfo5, pktinfo6, pktinfo7;
		svuint8_t pkt_len_0_3, pkt_len_4_7, pkt_len_0_7;

		// Load 64B aligned data for 4 descriptors
		desc_data0_3 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[0]);
		desc_data4_7 = svld1_u64(PG64_ALLBIT, (uint64_t *)&rxdp[4]);

		// load mbuf metadata address from dta_rx_meta_ring
		// Check sve
		mb_meta_base = svdup_n_u64((uintptr_t)&metadata_ring[pos]);
		mb_meta_addr = svadd_u64_x(PG64_ALLBIT, mb_meta_base, metadata_offset);		

		// convert descriptors 0-7 into mbufs, re-arrange fields.
		mbuf_ptype_0_3 = svtbl_u8(svreinterpret_u8_u64(desc_data0_3), desc_to_mbuf_vec);
		mbuf_ptype_4_7 = svtbl_u8(svreinterpret_u8_u64(desc_data4_7), desc_to_mbuf_vec);

		// sub crc_len
		mbuf_ptype_0_3 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_0_3), crc_adjust));
		mbuf_ptype_4_7 = svreinterpret_u8_s32(svadd_s32_x(PG32_ALLBIT, svreinterpret_s32_u8(mbuf_ptype_4_7), crc_adjust));

		// Extract pkt_len from mbuf_ptype
		pkt_len_0_3 = svtbl_u8(mbuf_ptype_0_3, pkt_len_idx_vec_0_3);
		pkt_len_4_7 = svtbl_u8(mbuf_ptype_4_7, pkt_len_idx_vec_4_7);
		pkt_len_0_7 = svsel_u8(svwhilelt_b8(0, 32), pkt_len_0_3, pkt_len_4_7);
		// Accumulate pkt_len
		svuint64_t rev_pkt_len_0_7 = svtbl_u64(svreinterpret_u64_u8(pkt_len_0_7), svreinterpret_u64_s64(svindex_s64(7, -1)));
		rev_pkt_len_0_7 = svadd_u64_z(PG64_ALLBIT, rev_pkt_len_0_7, svext_u64(rev_pkt_len_0_7, svdup_u64(0), 1)); 
        rev_pkt_len_0_7 = svadd_u64_z(PG64_ALLBIT, rev_pkt_len_0_7, svext_u64(rev_pkt_len_0_7, svdup_u64(0), 2)); 
        rev_pkt_len_0_7 = svadd_u64_z(PG64_ALLBIT, rev_pkt_len_0_7, svext_u64(rev_pkt_len_0_7, svdup_u64(0), 4)); 
		// Sum of all pkt_len
		uint64_t pkt_len_sum = svlastb_u64(pg_64_p0_64, rev_pkt_len_0_7);
		uintptr_t contiguous_base_addr = (uintptr_t)dta_rx_contiguous_ptr + used_bytes;
		svuint64_t pkt_offset_reverse_vec = svext_u64(rev_pkt_len_0_7, svdup_u64(0), 1);
		svuint64_t pkt_offset_vec = svtbl_u64(pkt_offset_reverse_vec, svreinterpret_u64_s64(svindex_s64(7, -1)));
		svuint64_t pkt_addr_vec = svadd_u64_x(PG64_ALLBIT, svdup_n_u64(contiguous_base_addr), pkt_offset_vec);
		/*Store 8 pkt address to rx_pkts*/
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], pkt_addr_vec);

		// extract pkt_info (4:10) from 128-bit (16B) descriptor svuint16_t
		pktinfo_0_3 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT, 
			svreinterpret_u16_u64(desc_data0_3), pktinfo_mask), 4);
		pktinfo_4_7 = svlsr_n_u16_z(PG16_ALLBIT, svand_u16_z(PG16_ALLBIT,
			svreinterpret_u16_u64(desc_data4_7), pktinfo_mask), 4);
		
		pktinfo0 = svlastb_u16(pg_pktinfo_0, pktinfo_0_3);
		pktinfo1 = svlastb_u16(pg_pktinfo_1, pktinfo_0_3);
		pktinfo2 = svlastb_u16(pg_pktinfo_2, pktinfo_0_3);
		pktinfo3 = svlastb_u16(pg_pktinfo_3, pktinfo_0_3);
		pktinfo4 = svlastb_u16(pg_pktinfo_0, pktinfo_4_7);
		pktinfo5 = svlastb_u16(pg_pktinfo_1, pktinfo_4_7);
		pktinfo6 = svlastb_u16(pg_pktinfo_2, pktinfo_4_7);
		pktinfo7 = svlastb_u16(pg_pktinfo_3, pktinfo_4_7);

		uint32_t ptypes_scalar0_3[16] = {
			ptype_tbl[pktinfo0], 0, 0, 0,
			ptype_tbl[pktinfo1], 0, 0, 0,
			ptype_tbl[pktinfo2], 0, 0, 0,
			ptype_tbl[pktinfo3], 0, 0, 0
		};
		uint32_t ptypes_scalar4_7[16] = {
			ptype_tbl[pktinfo4], 0, 0, 0,
			ptype_tbl[pktinfo5], 0, 0, 0,
			ptype_tbl[pktinfo6], 0, 0, 0,
			ptype_tbl[pktinfo7], 0, 0, 0
		};

		svuint8_t ptype_vec0_3 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar0_3);
		svuint8_t ptype_vec4_7 = svld1_u8(PG8_ALLBIT, (uint8_t*)ptypes_scalar4_7);

		// blend ptype into mbuf_ptype
		mbuf_ptype_0_3 = svsel_u8(blend_pred, ptype_vec0_3, mbuf_ptype_0_3);
		mbuf_ptype_4_7 = svsel_u8(blend_pred, ptype_vec4_7, mbuf_ptype_4_7);

		// mbuf_ptype_0_3
		svuint64_t mbuf_ptype_0_3_u64 = svreinterpret_u64_u8(mbuf_ptype_0_3);
		ptype0 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 6); //rotate ptype0 to be located at lane[2:3]
		ptype1 = mbuf_ptype_0_3_u64;
		ptype2 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 2);
		ptype3 = svext_u64(mbuf_ptype_0_3_u64, mbuf_ptype_0_3_u64, 4);

		// mbuf_ptype_4_7
		svuint64_t mbuf_ptype_4_7_u64 = svreinterpret_u64_u8(mbuf_ptype_4_7);
		ptype4 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 6);
		ptype5 = mbuf_ptype_4_7_u64;
		ptype6 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 2);
		ptype7 = svext_u64(mbuf_ptype_4_7_u64, mbuf_ptype_4_7_u64, 4);

		// To extract bit 15 from pkt_info & bit 8, 29, 30 from status_error
		// 1. reinterpret to 32-bit view
		svuint32_t desc_data0_3_u32 = svreinterpret_u32_u64(desc_data0_3);
		svuint32_t desc_data4_7_u32 = svreinterpret_u32_u64(desc_data4_7);

		// 2. bit 15 from lo_dword.data
		svuint32_t rss_mask = svdup_n_u32(1 << 15);
		svbool_t sel_pred = svwhilelt_b32(0, 8);
		// extract .data from index 0, 4, 8, 12 (desc 0, 1, 2, 3)
		svuint32_t data_fields_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_1st); // 0, 4, 8, 12
		svuint32_t data_fields_0_7 = svsel_u32(sel_pred, data_fields_0_3, data_fields_4_7); //concatenate desc0-7 data
		
		// 3. bit 8, 29, 30 from status_error (index 2, 6, 10, 14)
		svuint32_t status_0_3 = svtbl_u32(desc_data0_3_u32, desc_0_3_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_4_7 = svtbl_u32(desc_data4_7_u32, desc_4_7_tbl_idx_2nd); // 2, 6, 10, 14
		svuint32_t status_0_7 = svsel_u32(sel_pred, status_0_3, status_4_7); //concatenate desc0-7 status

		// 1. merge mbuf_init & mbuf_ptype
		rearm0 = svsel_u64(blend_pred_2_3_lane, ptype0, mbuf_init_vec);
		rearm1 = svsel_u64(blend_pred_2_3_lane, ptype1, mbuf_init_vec);
		rearm2 = svsel_u64(blend_pred_2_3_lane, ptype2, mbuf_init_vec);
		rearm3 = svsel_u64(blend_pred_2_3_lane, ptype3, mbuf_init_vec);
		rearm4 = svsel_u64(blend_pred_2_3_lane, ptype4, mbuf_init_vec);
		rearm5 = svsel_u64(blend_pred_2_3_lane, ptype5, mbuf_init_vec);
		rearm6 = svsel_u64(blend_pred_2_3_lane, ptype6, mbuf_init_vec);
		rearm7 = svsel_u64(blend_pred_2_3_lane, ptype7, mbuf_init_vec);

		// extract bit 15 and mask to 1-bit
		svuint32_t rss_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, data_fields_0_7, rss_mask), 15);
		// VLAN bit 8
		svuint32_t vlan_0_7 = svlsr_n_u32_x(PG32_ALLBIT, svand_u32_x(PG32_ALLBIT, status_0_7, svdup_n_u32(1 << 8)), 8);
		// IP/L4 checksum 29, 30 -> shift 29, mask 0b11
		svuint32_t ip_l4_cksum_0_7 = svlsr_n_u32_x(PG32_ALLBIT, status_0_7, 29);
		ip_l4_cksum_0_7 = svand_u32_x(PG32_ALLBIT, ip_l4_cksum_0_7, svdup_n_u32(0b11));

		// 4. extract rss flag from rss field
		svuint64_t rss_flags = svtbl_u64(rss_tbl_vec, svreinterpret_u64_u32(rss_0_7));

		// 5. merge vlan, ip_l4_cksum into one 32-bit vector // 0-1 bit: ip_l4_cksum, 2 bit: vlan 
		svuint32_t vlan_ip_l4_cksum_0_7 = svorr_u32_x(PG32_ALLBIT,
											svlsl_n_u32_x(PG32_ALLBIT, vlan_0_7, 2),
											ip_l4_cksum_0_7);
		svuint64_t vlan_cksum_flags = svtbl_u64(vlan_cksum_tbl_vec, svreinterpret_u64_u32(vlan_ip_l4_cksum_0_7));

		// 6. merge vlan_cksum_flags, rss_flags into one 64-bit vector
		svuint64_t ol_flags_0_7 = svorr_u64_x(PG64_ALLBIT, rss_flags, vlan_cksum_flags);

		// merge 0-63bit:rearm data (rxq->mbuf_initializer), 64-127bit:ol_flags, 128-255bit:mbuf_ptype
		// 1. rearm & ol_flags_0_7 merge
		rearm0 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 7), rearm0);
		rearm1 = svsel_u64(blend_pred_1st_lane, ol_flags_0_7, rearm1);
		rearm2 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 1), rearm2);
		rearm3 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 2), rearm3);
		rearm4 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 3), rearm4);
		rearm5 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 4), rearm5);
		rearm6 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 5), rearm6);
		rearm7 = svsel_u64(blend_pred_1st_lane, svext_u64(ol_flags_0_7, ol_flags_0_7, 6), rearm7);

		// Store to mbuf metadata field
		svuint64_t mbuf_rearm_ptr_1st = svadd_u64_x(PG64_ALLBIT, mb_meta_addr, svdup_n_u64(MBUF_REARM_OFFSET));
		uint64_t dst_ptr0 = svlastb_u64(pg_64_p0_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr1 = svlastb_u64(pg_64_p1_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr2 = svlastb_u64(pg_64_p2_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr3 = svlastb_u64(pg_64_p3_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr4 = svlastb_u64(pg_64_p4_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr5 = svlastb_u64(pg_64_p5_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr6 = svlastb_u64(pg_64_p6_64, mbuf_rearm_ptr_1st);
		uint64_t dst_ptr7 = svlastb_u64(pg_64_p7_64, mbuf_rearm_ptr_1st);
		svst1(PG64_256BIT, (void*)dst_ptr0, rearm0);
		svst1(PG64_256BIT, (void*)dst_ptr1, rearm1);
		svst1(PG64_256BIT, (void*)dst_ptr2, rearm2);
		svst1(PG64_256BIT, (void*)dst_ptr3, rearm3);
		svst1(PG64_256BIT, (void*)dst_ptr4, rearm4);
		svst1(PG64_256BIT, (void*)dst_ptr5, rearm5);
		svst1(PG64_256BIT, (void*)dst_ptr6, rearm6);
		svst1(PG64_256BIT, (void*)dst_ptr7, rearm7);

		rte_prefetch_non_temporal(rxdp +
					  EM_DESCS_PER_LOOP_SVE512);
		
		rte_prefetch_non_temporal(metadata_ring + pos +
					  EM_DESCS_PER_LOOP_SVE512);

		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		nb_rx += desc_valid_num;
		used_bytes += pkt_len_sum;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	// Update the tail pointer & free descriptors
	rxq->nb_dta_rx_ring_tail += nb_rx;
	rxq->nb_dta_rx_pipe_tail += used_bytes;
	// rxq->nb_dta_rx_ring_free -= nb_rx;
	if (rxq->nb_dta_rx_ring_tail >= DTA_RING_NUM_DESC) {
		rxq->nb_dta_rx_ring_tail = 0;
		rxq->nb_dta_rx_pipe_tail = 0;
	}
	// Sanity check
	if (unlikely(rxq->nb_dta_rx_pipe_tail > DTA_RX_PIPE_SIZE)) {
		printf("DPDK[RX][%u]: DTA RX pipe overflow. nb_dta_rx_pipe_tail: %ld, DTA_RX_PIPE_SIZE: %d. Have to handle!\n",
			rxq->queue_id, rxq->nb_dta_rx_pipe_tail, DTA_RX_PIPE_SIZE);
		fflush(stdout);
		rxq->nb_dta_rx_pipe_tail = 0;
	}
	*metadata_ptr = metadata_ring;
	printf("DPDK[RX][%u]: DTA RX completed. nb_rx: %d, used_bytes: %ld, nb_dta_rx_ring_tail: %d, nb_dta_rx_pipe_tail: %ld, metadata_ptr: %p \n",
		rxq->queue_id, nb_rx, used_bytes, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_pipe_tail, *metadata_ptr);
	fflush(stdout);
	return nb_rx;
}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_multi_comp_contiguous_no_meta(struct em_rx_queue *rxq, void **rx_pkts, uint16_t nb_pkts, uint64_t pkt_size) {

	// Just make pkt offset and set to rx_pkts
	// Do not modify mbuf metadata & read RX descriptors
	volatile void *dta_rx_contiguous_ptr = (volatile void *)(rxq->dta_rx_contiguous_data + rxq->nb_dta_rx_pipe_tail);
	uint16_t nb_rx = 0;
	uint64_t used_bytes = 0; // Used contiguous bytes
	uint64_t desc_valid_num = 0; 
	int pos, offset;
	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512) {
		uintptr_t contiguous_base_addr = (uintptr_t)dta_rx_contiguous_ptr + used_bytes;
		svuint64_t pkt_offset_vec = svmul_n_u64_x(PG64_ALLBIT, svindex_u64(0, 1), pkt_size);
		svuint64_t pkt_addr_vec = svadd_u64_x(PG64_ALLBIT, svdup_n_u64(contiguous_base_addr), pkt_offset_vec);
		/*Store 8 pkt address to rx_pkts*/
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], pkt_addr_vec);

		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		nb_rx += desc_valid_num;
		used_bytes += (desc_valid_num * pkt_size);
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	// Update the tail pointer & free descriptors
	rxq->nb_dta_rx_ring_tail += nb_rx;
	rxq->nb_dta_rx_pipe_tail += used_bytes;
	if (rxq->nb_dta_rx_ring_tail >= DTA_RING_NUM_DESC) {
		rxq->nb_dta_rx_ring_tail = 0;
		rxq->nb_dta_rx_pipe_tail = 0;
	}
	// Sanity check
	if (unlikely(rxq->nb_dta_rx_pipe_tail > DTA_RX_PIPE_SIZE)) {
		// printf("DPDK[RX][%u]: DTA RX pipe overflow. nb_dta_rx_pipe_tail: %ld, DTA_RX_PIPE_SIZE: %d. Have to handle!\n",
		// 	rxq->queue_id, rxq->nb_dta_rx_pipe_tail, DTA_RX_PIPE_SIZE);
		// fflush(stdout);
		rxq->nb_dta_rx_pipe_tail = 0;
	}

	printf("DPDK[RX][%u]: DTA RX completed. nb_rx: %d, used_bytes: %ld, nb_dta_rx_ring_tail: %d, nb_dta_rx_pipe_tail: %ld\n",
		rxq->queue_id, nb_rx, used_bytes, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_pipe_tail);
	fflush(stdout);

	return nb_rx;

}

static inline uint16_t
_eth_em_recv_raw_pkts_m2func_dta_multi_comp_contiguous_no_meta_pktlen(struct em_rx_queue *rxq, void **rx_pkts, 
		uint16_t nb_pkts, uint64_t ** pktlen_ring_ptr)
{
	// Have to get pkt_len from pktlen_ring
	uint16_t rx_id = rxq->nb_dta_rx_ring_tail;
	volatile void *dta_rx_contiguous_ptr = (volatile void *)(rxq->dta_rx_contiguous_data + rxq->nb_dta_rx_pipe_tail);
	volatile uint64_t *pktlen_ring_p = &rxq->dta_rx_pkt_len_ring[rx_id]; // pkt_len pointer
	// Set pktlen_ring_ptr to the address of pktlen_ring_p
	*pktlen_ring_ptr = (uint64_t *)pktlen_ring_p;
	uint64_t desc_valid_num;
	uint16_t nb_rx = 0;
	uint64_t used_bytes = 0; // Used contiguous bytes
	int pos, offset;

	svuint64_t indices = svindex_u64(0, 1); // [0, 1, 2, 3, 4, 5, 6, 7, ...]
    svbool_t pg_64_p0_64 = svcmpeq_n_u64(PG64_ALLBIT, indices, 0);

	for (pos = 0; pos < nb_pkts; pos += EM_DESCS_PER_LOOP_SVE512,
				pktlen_ring_p += EM_DESCS_PER_LOOP_SVE512) {
		//Read pkt_len 8 pkt_len from 64B
		svuint64_t pkt_len_vec = svld1_u64(PG64_ALLBIT, (uint64_t *)pktlen_ring_p);
		// Reverse & accumulate
		svuint64_t rev_pkt_len_vec = svtbl_u64(pkt_len_vec, svreinterpret_u64_s64(svindex_s64(7, -1)));
		// Accumulate pkt_len
		rev_pkt_len_vec = svadd_u64_z(PG64_ALLBIT, rev_pkt_len_vec, svext_u64(rev_pkt_len_vec, svdup_u64(0), 1)); 
        rev_pkt_len_vec = svadd_u64_z(PG64_ALLBIT, rev_pkt_len_vec, svext_u64(rev_pkt_len_vec, svdup_u64(0), 2)); 
        rev_pkt_len_vec = svadd_u64_z(PG64_ALLBIT, rev_pkt_len_vec, svext_u64(rev_pkt_len_vec, svdup_u64(0), 4)); 

		// Sum of all pkt_len
		uint64_t pkt_len_sum = svlastb_u64(pg_64_p0_64, rev_pkt_len_vec);
		uintptr_t contiguous_base_addr = (uintptr_t)dta_rx_contiguous_ptr + used_bytes;
		svuint64_t pkt_offset_reverse_vec = svext_u64(rev_pkt_len_vec, svdup_u64(0), 1);
		svuint64_t pkt_offset_vec = svtbl_u64(pkt_offset_reverse_vec, svreinterpret_u64_s64(svindex_s64(7, -1)));
		svuint64_t pkt_addr_vec = svadd_u64_x(PG64_ALLBIT, svdup_n_u64(contiguous_base_addr), pkt_offset_vec);
		/*Store 8 pkt address to rx_pkts*/
		svst1_u64(PG64_ALLBIT, (uint64_t *)&rx_pkts[pos], pkt_addr_vec);

		rte_prefetch_non_temporal(pktlen_ring_p +
					  EM_DESCS_PER_LOOP_SVE512);
		
		desc_valid_num = RTE_MIN(nb_pkts - pos, EM_DESCS_PER_LOOP_SVE512);
		nb_rx += desc_valid_num;
		used_bytes += pkt_len_sum;
		if (unlikely(desc_valid_num < EM_DESCS_PER_LOOP_SVE512))
			break;
	}

	// Update the tail pointer & free descriptors
	rxq->nb_dta_rx_ring_tail += nb_rx;
	rxq->nb_dta_rx_pipe_tail += used_bytes;
	// rxq->nb_dta_rx_ring_free -= nb_rx;
	if (rxq->nb_dta_rx_ring_tail >= DTA_RING_NUM_DESC) {
		rxq->nb_dta_rx_ring_tail = 0;
		rxq->nb_dta_rx_pipe_tail = 0;
	}
	// Sanity check
	if (unlikely(rxq->nb_dta_rx_pipe_tail > DTA_RX_PIPE_SIZE)) {
		// printf("DPDK[RX][%u]: DTA RX pipe overflow. nb_dta_rx_pipe_tail: %ld, DTA_RX_PIPE_SIZE: %d. Have to handle!\n",
		// 	rxq->queue_id, rxq->nb_dta_rx_pipe_tail, DTA_RX_PIPE_SIZE);
		// fflush(stdout);

		rxq->nb_dta_rx_pipe_tail = 0;
	}

	// printf("DPDK[RX][%u]: DTA RX completed. nb_rx: %d, used_bytes: %ld, nb_dta_rx_ring_tail: %d, nb_dta_rx_pipe_tail: %ld\n",
	// 	rxq->queue_id, nb_rx, used_bytes, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_pipe_tail);
	// fflush(stdout);

	return nb_rx;

}

uint16_t eth_em_recv_pkts_m2func_dta_multi_comp_sve512(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	struct em_rx_queue *rxq = rx_queue;
	struct em_rx_entry *sw_ring = &rxq->sw_ring[rxq->nb_dta_rx_ring_tail]; // mbuf_ptr (receive from NIC)
	volatile union e1000_adv_rx_desc *rxdp = rxq->rx_ring + rxq->nb_dta_rx_ring_tail; // descriptor (receive from NIC)
	#if DTA_RX_COMPLETION_RING_USE == 0
	// Check the last descriptor within the batch
	uint16_t last_desc_id = rxq->nb_dta_rx_ring_tail + EM_RXQ_REARM_THRESH - 1;
	// Polling last descriptor
	volatile union e1000_adv_rx_desc *last_rxdp = rxq->rx_ring + last_desc_id;
	#elif DTA_RX_COMPLETION_RING_USE == 1
	// Will check the completion buffer
	volatile struct rx_completion_info_entry *rx_comp_info_ptr = rxq->dta_rx_completion_ring;
	// Calculate the completion info pointer
	#if DEFAULT_TX_FREE_THRESH == 64
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 6); // 64 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 32
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 5); // 32 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 16
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 4); // 16 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 8
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 3); // 8 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 4
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 2); // 4 packets per entry (BURST=4)
	#endif
	#endif
	uint16_t nb_rx = 0;
	uint16_t allocated = 0;

	#if DTA_RX_COMPLETION_RING_USE == 0
	// also prefetch the last descriptor within the batch
	rte_prefetch0(last_rxdp);
	rte_prefetch0(rxdp);
	#endif
	
	if (EM_RXQ_REARM_THRESH != nb_pkts) {
		printf("DPDK[RX]: EM_RXQ_REARM_THRESH != nb_pkts. So return. Not supporting now\n");
		fflush(stdout);
		return 0;
	}
	
	// Send job to DTA
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(rxq->nb_dta_rx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((DTA_RING_NUM_DESC - rxq->nb_dta_rx_ring_free) >= EM_RXQ_REARM_THRESH)) {
		//only send new job when there is enough space to send EM_RXQ_REARM_THRESH packets
	#endif
		// Send only if there is free space in the ring
		// Allocate mbuf & Submit the job to DTA
		allocated = eth_em_rxq_rearm_m2func_dta_multi_comp_sve512(rxq, rxq->job_packet);
		
		if (allocated == 0) {
			printf("DPDK[RX][%u]: No mbufs allocated for the batch.\n", rxq->queue_id);
			fflush(stdout);
			return 0;
		}
		
		// To handle gem5 load gen started
		if (!rxq->started) {
			// If not started, we need to check the first descriptor's DD bit
			const uint32_t DD_MASK = rte_cpu_to_le_32(E1000_RXD_STAT_DD);
			#if RING_POLL_FLEXIBLE == 2
			uint32_t receive_empty_threshold = 300; // Receive empty threshold
			#else
			uint32_t receive_empty_threshold = 100; // Receive empty threshold
			#endif
			uint32_t receive_empty_counter = 0; // Receive empty counter
			volatile union e1000_adv_rx_desc *first_rxdp = rxq->rx_ring + rxq->nb_dta_rx_ring_head;
			do {
				rte_io_wmb();
				uint32_t status = first_rxdp->wb.upper.status_error;

				if (!(status & DD_MASK)) {
					// Not completed yet
					if (++receive_empty_counter > receive_empty_threshold) {
						// Free the allocated mbufs
						struct em_rx_entry *free_rxep = &rxq->sw_ring[rxq->nb_dta_rx_ring_head];
						for (int i = 0; i < allocated; i++) {
							rte_pktmbuf_free(free_rxep[i].mbuf);
						}

						printf("DPDK[RX][%u]_DTA_MultiBuffer: RX Empty threshold reached. Free the allocated mbufs from sw_ring[%u] & Return\n", rxq->queue_id, 
							rxq->nb_dta_rx_ring_head);
						fflush(stdout);
						return 0;
					}
					continue;
				}

				// Completed
				printf("DPDK[RX][%u]_DTA_MultiBuffer: RX started. Load gen is started at gem5.\n", rxq->queue_id);
				fflush(stdout);
				rxq->started = true;
				break;
			} while (1);
		}

		// Update the ring head pointer	& free count - only do when gem5 load gen is started
		rxq->nb_dta_rx_ring_head += allocated;
		// if (rxq->nb_dta_rx_ring_head >= DTA_RING_NUM_DESC) {
		// 	rxq->nb_dta_rx_ring_head = 0;
		// }
		rxq->nb_dta_rx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
		rxq->nb_dta_rx_ring_free += allocated;

		// printf("DPDK[RX][%u]_DTA_MultiBuffer: RX started. After Send job, adjusted RX head: %u, RX free: %u\n", rxq->queue_id, 
		// 	rxq->nb_dta_rx_ring_head, rxq->nb_dta_rx_ring_free);
		// fflush(stdout);
	}

	// Poll the descriptor
	if (rxq->nb_dta_rx_ring_free > DTA_RX_RING_POLL_THRESH) {
		// Before we start moving massive data around, check to see if there is actually a packet available
		// Check the last descriptor within the batch
		#if DTA_RX_COMPLETION_RING_USE == 0
		if (!(last_rxdp->wb.upper.status_error & rte_cpu_to_le_32(E1000_RXD_STAT_DD))) {
			// printf("DPDK[RX]_DTA_MultiBuffer: RX free: %u, Polling fail. return 0\n",
			// 	rxq->nb_dta_rx_ring_free);
			// fflush(stdout);
			return 0;
		}
		#elif DTA_RX_COMPLETION_RING_USE == 1
		
		#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
		// Check the completion info entry
		if (rx_comp_info_ptr->nb_completed < EM_RXQ_REARM_THRESH) {
			// printf("DPDK[RX][%u]_DTA_MultiBuffer: RX free: %u, Polling fail. return 0\n", rxq->queue_id,
			// 	rxq->nb_dta_rx_ring_free);
			// fflush(stdout);
			return 0;
		}
		// Initialize the completion info entry
		rx_comp_info_ptr->nb_completed = 0;
		#elif RING_POLL_FLEXIBLE == 2
		// Check the completion info entry & Compare the value with prev_completion_nb_pkts to know new value is comming or not
		// If success, we can update the prev_completion_nb_pkts
		// If prev_completion_nb_pkts reaches EM_RXQ_REARM_THRESH, we can update the completion info entry & set prev_completion_nb_pkts to 0
		// new received nb_pkts will be nb_completed - prev_completion_nb_pkts
		int64_t nb_completed = rx_comp_info_ptr->nb_completed;
		if (nb_completed <= rxq->prev_completion_nb_pkts) {
			// printf("DPDK[RX][%u]_DTA_MultiBuffer: RX free: %u, Polling fail. prev_completion_nb_pkts: %u return 0\n", rxq->queue_id,
			// 	rxq->nb_dta_rx_ring_free, rxq->prev_completion_nb_pkts);
			// fflush(stdout);
			return 0;
		}
		// Calculate the real nb_pkts
		nb_pkts = nb_completed - rxq->prev_completion_nb_pkts;
		// Have to align nb_pkts to EM_DESCS_PER_LOOP_SVE512
		if (nb_pkts >= EM_DESCS_PER_LOOP_SVE512) {
			nb_pkts = RTE_ALIGN_FLOOR(nb_pkts, EM_DESCS_PER_LOOP_SVE512);
		} else if (nb_pkts >= 4) {
			nb_pkts = RTE_ALIGN_FLOOR(nb_pkts, 4);
		} else if (nb_pkts >= 2) {
			nb_pkts = RTE_ALIGN_FLOOR(nb_pkts, 2);
		}
		
		#endif

		#endif
		
		// Prefetch 8 mbuf
		eth_em_rx_prefetch_mbuf_sve(sw_ring);	

		#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1	
		#if DTA_NO_METADATA == 0
		// Read the descriptors and copy the descriptors to mbufs
		#if EM_RXQ_REARM_THRESH == 4
		// BURST=4: REARM(4) < SVE width(8 lanes); use scalar recv which
		// processes exactly nb_pkts (==4) packets one-by-one. >=8 path unchanged.
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_scalar(rxq, rx_pkts, nb_pkts);
		#else
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff(rxq, rx_pkts, nb_pkts);
		#endif
		#elif DTA_NO_METADATA == 1
		// Read the descriptors and copy only the packet size to mbufs
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_no_meta(rxq, rx_pkts, nb_pkts);
		#endif
		#elif RING_POLL_FLEXIBLE == 2
		// Check nb_pkts is larger than EM_DESCS_PER_LOOP_SVE512
		// If so, we can use the SVE efficient version
		// If not, we use scalar version
		// By using completion info entry, don't need to consider nb_pkts go across the ring tail
		if (nb_pkts >= EM_DESCS_PER_LOOP_SVE512) {
			// Read the descriptors and copy the descriptors to mbufs
			#if DTA_NO_METADATA == 0
			nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff(rxq, rx_pkts, nb_pkts);
			#elif DTA_NO_METADATA == 1
			// Read the descriptors and copy only the packet size to mbufs
			nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_no_meta(rxq, rx_pkts, nb_pkts);
			#endif
		} else {
			#if DTA_NO_METADATA == 0
			// Use scalar version
			nb_rx = _eth_em_recv_raw_pkts_m2func_dta_scalar(rxq, rx_pkts, nb_pkts);
			#elif DTA_NO_METADATA == 1
			printf("TODO!!!!!!!!! DPDK[RX][%u]_DTA_MultiBuffer: DTA_NO_METADATA == 1, but nb_pkts < EM_DESCS_PER_LOOP_SVE512. Not supporting now\n", rxq->queue_id);
			fflush(stdout);
			#endif
		}
		
		// printf("DPDK[RX][%u]_DTA_MultiBuffer: RX free: %u, Polling success with nb_completed: %ld, prev_completion_nb_pkts: %u. So nb_pkts: %u, real nb_rx: %u\n", 
		// 	rxq->queue_id, rxq->nb_dta_rx_ring_free, nb_completed, rxq->prev_completion_nb_pkts, nb_pkts, nb_rx);
		// fflush(stdout);

		// Update the prev_completion_nb_pkts
		rxq->prev_completion_nb_pkts += nb_rx;
		if (rxq->prev_completion_nb_pkts >= EM_RXQ_REARM_THRESH) {
			if (rxq->prev_completion_nb_pkts > EM_RXQ_REARM_THRESH) {
				printf("DPDK[RX][%u]_DTA_MultiBuffer: prev_completion_nb_pkts: %u is larger than EM_RXQ_REARM_THRESH: %u. Have to handle!\n", 
					rxq->queue_id, rxq->prev_completion_nb_pkts, EM_RXQ_REARM_THRESH);
				fflush(stdout);
			}
			// Update the completion info entry
			rx_comp_info_ptr->nb_completed = 0;
			rxq->prev_completion_nb_pkts = 0;
			// printf("DPDK[RX][%u]_DTA_MultiBuffer: RX free: %u, Polling All EM_RXQ_REARM_THRESH packets. zeroing the completion info entry.\n", rxq->queue_id,
			// 	rxq->nb_dta_rx_ring_free);
			// fflush(stdout);
		}

		#endif
		

		// printf("DPDK[RX][%u]_DTA_MultiBuffer: Polling success with nb_rx: %u, Adjusted RX free: %u, RX tail: %u\n", rxq->queue_id, 
		// 	nb_rx, rxq->nb_dta_rx_ring_free, rxq->nb_dta_rx_ring_tail);
		// fflush(stdout);
		return nb_rx;
		
	} else {
		// If the ring is not full, we can just return
		// printf("DPDK[RX][%u]_DTA_MultiBuffer: RX free: %u, Not polling the descriptors\n", rxq->queue_id, 
		// 	rxq->nb_dta_rx_ring_free);
		// fflush(stdout);
		return 0;
	}	
}

uint16_t eth_em_recv_pkts_m2func_dta_multi_comp_sve512_contiguous(void *rx_queue, void **rx_pkts, struct rte_mbuf **metadata_ptr, uint16_t nb_pkts)
{
	// rx_pkts: array of pointers to contiguous data - each pointer points to a contiguous data buffer. For the case, where pkt size is not same for all pkts within burst
	// Use new variables: nb_dta_rx_tx_pipe_desc_free, nb_dta_rx_pipe_tail
	struct em_rx_queue *rxq = rx_queue;
	// volatile union e1000_adv_rx_desc *rxdp = rxq->rx_ring + rxq->nb_dta_rx_ring_tail; // descriptor (receive from NIC)
	volatile struct rx_completion_info_entry *rx_comp_info_ptr = rxq->dta_rx_completion_ring;
	// volatile uint8_t *dta_contiguous_ptr = (volatile uint8_t *)(rxq->dta_rx_contiguous_data + rxq->nb_dta_rx_pipe_tail);
	// Calculate the completion info pointer
	#if DEFAULT_TX_FREE_THRESH == 64
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 6); // 64 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 32
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 5); // 32 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 16
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 4); // 16 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 8
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 3); // 8 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 4
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 2); // 4 packets per entry (BURST=4)
	#endif
	uint16_t nb_rx = 0;
	uint16_t allocated = 0;
	uint16_t pkt_size = 0;
	if (EM_RXQ_REARM_THRESH != nb_pkts) {
		printf("DPDK[RX]: EM_RXQ_REARM_THRESH != nb_pkts. So return. Not supporting now\n");
		fflush(stdout);
		return 0;
	}
	
	if (likely(rxq->nb_dta_rx_tx_pipe_desc_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the ring
		// Allocate mbuf & Submit the job to DTA
		allocated = eth_em_rxq_rearm_m2func_dta_multi_comp_sve512_contiguous(rxq, rxq->job_packet);
		
		if (allocated == 0) {
			printf("DPDK[RX][%u]: No mbufs allocated for the batch.\n", rxq->queue_id);
			fflush(stdout);
			return 0;
		}
		
		// To handle gem5 load gen started
		if (!rxq->started) {
			// If not started, we need to check the first descriptor's DD bit
			const uint32_t DD_MASK = rte_cpu_to_le_32(E1000_RXD_STAT_DD);
			uint32_t receive_empty_threshold = 300; // Receive empty threshold
			uint32_t receive_empty_counter = 0; // Receive empty counter
			volatile union e1000_adv_rx_desc *first_rxdp = rxq->rx_ring + rxq->nb_dta_rx_ring_head;
			do {
				rte_io_wmb();
				uint32_t status = first_rxdp->wb.upper.status_error;

				if (!(status & DD_MASK)) {
					// Not completed yet
					if (++receive_empty_counter > receive_empty_threshold) {

						printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: RX Empty threshold reached. Not Free the allocated mbufs from sw_ring[%u] & Return\n", rxq->queue_id, 
							rxq->nb_dta_rx_ring_head);
						fflush(stdout);
						return 0;
					}
					continue;
				}

				// Completed
				printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: RX started. Load gen is started at gem5.\n", rxq->queue_id);
				fflush(stdout);
				rxq->started = true;
				break;
			} while (1);
		}

		// Update the ring head pointer	& free count - only do when gem5 load gen is started
		rxq->nb_dta_rx_ring_head += allocated;
		if (rxq->nb_dta_rx_ring_head >= DTA_RING_NUM_DESC) {
			rxq->nb_dta_rx_ring_head = 0;
		}
		rxq->nb_dta_rx_tx_pipe_desc_free += allocated;

		printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: RX started. After Send job, adjusted RX head: %u, RX free: %u, RX pipe desc free: %u\n", 
			rxq->queue_id, rxq->nb_dta_rx_ring_head, rxq->nb_dta_rx_ring_free, rxq->nb_dta_rx_tx_pipe_desc_free);
		fflush(stdout);

	}

	// Poll the descriptor
	if (rxq->nb_dta_rx_tx_pipe_desc_free > DTA_RX_RING_POLL_THRESH) {
		// Check the completion info entry
		if (rx_comp_info_ptr->nb_completed < EM_RXQ_REARM_THRESH) {
			printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: RX free: %u, Polling fail. return 0\n", rxq->queue_id,
				rxq->nb_dta_rx_tx_pipe_desc_free);
			fflush(stdout);
			return 0;
		}
		#if DTA_PKT_LEN_FROM_DESC == 0
		pkt_size = (uint16_t)rx_comp_info_ptr->pkt_size; // Get the packet size from the completion info entry
		#endif
		rx_comp_info_ptr->nb_completed = 0; // Initialize the completion info entry

		// Prefetch metadata
		eth_em_rx_prefetch_metadata(&rxq->dta_rx_metadata_ring[rxq->nb_dta_rx_ring_tail]);

		// Read the descriptors and copy the descriptors to temp mbuf metadata place
		#if DTA_PKT_LEN_FROM_DESC == 0
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff_contiguous(rxq, rx_pkts, metadata_ptr, nb_pkts, pkt_size);
		#elif DTA_PKT_LEN_FROM_DESC == 1
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_sve512_eff_contiguous_pkt_len_from_desc(rxq, rx_pkts, metadata_ptr, nb_pkts);
		#endif
		printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: Polling success with nb_rx: %u, pkt_size: %u, Adjusted RX free: %u, RX tail: %u, RX pipe desc free: %u, metadata_ptr[0]: %p, rx_pkts[0]: %p, rx_pkts[1]: %p\n", 
			rxq->queue_id, nb_rx, pkt_size, rxq->nb_dta_rx_tx_pipe_desc_free, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_tx_pipe_desc_free, *metadata_ptr, rx_pkts[0], rx_pkts[1]);
		fflush(stdout);
		return nb_rx;

	} else {
		// If the ring is not full, we can just return
		printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: RX free: %u, Not polling the descriptors\n", rxq->queue_id, 
			rxq->nb_dta_rx_tx_pipe_desc_free);
		fflush(stdout);
		return 0;
	}

}

uint16_t eth_em_recv_pkts_m2func_dta_multi_comp_sve512_contiguous_no_meta(void *rx_queue, void **rx_pkts, uint64_t *pkt_len, uint16_t nb_pkts)
{
	// Should set pkt_len when polling success
	struct em_rx_queue *rxq = rx_queue;
	// volatile union e1000_adv_rx_desc *rxdp = rxq->rx_ring + rxq->nb_dta_rx_ring_tail; // descriptor (receive from NIC)
	volatile struct rx_completion_info_entry *rx_comp_info_ptr = rxq->dta_rx_completion_ring;
	// volatile uint8_t *dta_contiguous_ptr = (volatile uint8_t *)(rxq->dta_rx_contiguous_data + rxq->nb_dta_rx_pipe_tail);
	// Calculate the completion info pointer
	#if DEFAULT_TX_FREE_THRESH == 64
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 6); // 64 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 32
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 5); // 32 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 16
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 4); // 16 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 8
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 3); // 8 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 4
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 2); // 4 packets per entry (BURST=4)
	#endif
	uint16_t nb_rx = 0;
	uint16_t allocated = 0;
	uint64_t pkt_size = 0;
	if (EM_RXQ_REARM_THRESH != nb_pkts) {
		printf("DPDK[RX]: EM_RXQ_REARM_THRESH != nb_pkts. So return. Not supporting now\n");
		fflush(stdout);
		return 0;
	}

	if (likely(rxq->nb_dta_rx_tx_pipe_desc_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the ring
		// Allocate mbuf & Submit the job to DTA
		allocated = eth_em_rxq_rearm_m2func_dta_multi_comp_sve512_contiguous(rxq, rxq->job_packet);
		
		if (allocated == 0) {
			printf("DPDK[RX][%u]: No mbufs allocated for the batch.\n", rxq->queue_id);
			fflush(stdout);
			return 0;
		}
		
		// To handle gem5 load gen started
		if (!rxq->started) {
			// If not started, we need to check the first descriptor's DD bit
			const uint32_t DD_MASK = rte_cpu_to_le_32(E1000_RXD_STAT_DD);
			uint32_t receive_empty_threshold = 300; // Receive empty threshold
			uint32_t receive_empty_counter = 0; // Receive empty counter
			volatile union e1000_adv_rx_desc *first_rxdp = rxq->rx_ring + rxq->nb_dta_rx_ring_head;
			do {
				rte_io_wmb();
				uint32_t status = first_rxdp->wb.upper.status_error;

				if (!(status & DD_MASK)) {
					// Not completed yet
					if (++receive_empty_counter > receive_empty_threshold) {

						printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta: RX Empty threshold reached. Not Free the allocated mbufs from sw_ring[%u] & Return\n", rxq->queue_id, 
							rxq->nb_dta_rx_ring_head);
						fflush(stdout);
						return 0;
					}
					continue;
				}

				// Completed
				printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta: RX started. Load gen is started at gem5.\n", rxq->queue_id);
				fflush(stdout);
				rxq->started = true;
				break;
			} while (1);
		}

		// Update the ring head pointer	& free count - only do when gem5 load gen is started
		rxq->nb_dta_rx_ring_head += allocated;
		if (rxq->nb_dta_rx_ring_head >= DTA_RING_NUM_DESC) {
			rxq->nb_dta_rx_ring_head = 0;
		}
		rxq->nb_dta_rx_tx_pipe_desc_free += allocated;

		printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta: RX started. After Send job, adjusted RX head: %u, RX free: %u, RX pipe desc free: %u\n", 
			rxq->queue_id, rxq->nb_dta_rx_ring_head, rxq->nb_dta_rx_ring_free, rxq->nb_dta_rx_tx_pipe_desc_free);
		fflush(stdout);

	}

	// Poll the descriptor
	if (rxq->nb_dta_rx_tx_pipe_desc_free > DTA_RX_RING_POLL_THRESH) {
		// Check the completion info entry
		if (rx_comp_info_ptr->nb_completed < EM_RXQ_REARM_THRESH) {
			printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont: RX free: %u, Polling fail. return 0\n", rxq->queue_id,
				rxq->nb_dta_rx_tx_pipe_desc_free);
			fflush(stdout);

			return 0;
		}
		pkt_size = rx_comp_info_ptr->pkt_size; // Get the packet size from the completion info entry
		rx_comp_info_ptr->nb_completed = 0; // Initialize the completion info entry

		// Calculate the pkt_offset & set rx_pkts & pkt_len
		// Set pkt_len to pkt_size
		*pkt_len = pkt_size;
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_contiguous_no_meta(rxq, rx_pkts, nb_pkts, pkt_size);

		printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta: Polling success with nb_rx: %u, pkt_len: %lu, Adjusted RX free: %u, RX tail: %u, RX pipe desc free: %u, rx_pkts[0]: %p, rx_pkts[1]: %p\n", 
			rxq->queue_id, nb_rx, *pkt_len, rxq->nb_dta_rx_tx_pipe_desc_free, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_tx_pipe_desc_free, rx_pkts[0], rx_pkts[1]);
		fflush(stdout);

		return nb_rx;
	} else {
		// If the ring is not full, we can just return
		printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta: RX free: %u, Not polling the descriptors\n", rxq->queue_id, 
			rxq->nb_dta_rx_tx_pipe_desc_free);
		fflush(stdout);

		return 0;
	}

}

uint16_t eth_em_recv_pkts_m2func_dta_multi_comp_sve512_contiguous_no_meta_pktlen(void *rx_queue, void **rx_pkts, 
		uint64_t **pkt_len_ring_ptr, uint16_t nb_pkts)
{
	struct em_rx_queue *rxq = rx_queue;
	volatile struct rx_completion_info_entry *rx_comp_info_ptr = rxq->dta_rx_completion_ring;
	// Calculate the completion info pointer
	#if DEFAULT_TX_FREE_THRESH == 64
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 6); // 64 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 32
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 5); // 32 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 16
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 4); // 16 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 8
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 3); // 8 packets per entry
	#elif DEFAULT_TX_FREE_THRESH == 4
	rx_comp_info_ptr += (rxq->nb_dta_rx_ring_tail >> 2); // 4 packets per entry (BURST=4)
	#endif
	uint16_t nb_rx = 0;
	uint16_t allocated = 0;
	uint64_t pkt_size = 0;
	if (EM_RXQ_REARM_THRESH != nb_pkts) {
		printf("DPDK[RX]: EM_RXQ_REARM_THRESH != nb_pkts. So return. Not supporting now\n");
		fflush(stdout);
		return 0;
	}

	if (likely(rxq->nb_dta_rx_tx_pipe_desc_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the ring
		// Allocate mbuf & Submit the job to DTA
		allocated = eth_em_rxq_rearm_m2func_dta_multi_comp_sve512_contiguous_no_meta_pktlen(rxq, rxq->job_packet);
		
		if (allocated == 0) {
			printf("DPDK[RX][%u]: No mbufs allocated for the batch.\n", rxq->queue_id);
			fflush(stdout);
			return 0;
		}
		
		// To handle gem5 load gen started
		if (!rxq->started) {
			// If not started, we need to check the first descriptor's DD bit
			const uint32_t DD_MASK = rte_cpu_to_le_32(E1000_RXD_STAT_DD);
			uint32_t receive_empty_threshold = 300; // Receive empty threshold
			uint32_t receive_empty_counter = 0; // Receive empty counter
			volatile uint64_t *pktlen_ring_p = rxq->dta_rx_pkt_len_ring + rxq->nb_dta_rx_ring_head;
			do {
				rte_io_wmb();
				uint64_t pktlen_poll = *pktlen_ring_p;
				if (pktlen_poll == 0) {
					// Not completed yet
					if (++receive_empty_counter > receive_empty_threshold) {

						printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta_pktlen: RX Empty threshold reached. Not Free the allocated mbufs from sw_ring[%u] & Return\n", rxq->queue_id, 
							rxq->nb_dta_rx_ring_head);
						fflush(stdout);
						return 0;
					}
					continue;
				}

				// Completed
				printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta_pktlen: RX started. Load gen is started at gem5.\n", rxq->queue_id);
				fflush(stdout);
				rxq->started = true;
				break;
			} while (1);
		}

		// Update the ring head pointer	& free count - only do when gem5 load gen is started
		rxq->nb_dta_rx_ring_head += allocated;
		if (rxq->nb_dta_rx_ring_head >= DTA_RING_NUM_DESC) {
			rxq->nb_dta_rx_ring_head = 0;
		}
		rxq->nb_dta_rx_tx_pipe_desc_free += allocated;

		// printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta_pktlen: RX started. After Send job, adjusted RX head: %u, RX free: %u, RX pipe desc free: %u\n", 
		// 	rxq->queue_id, rxq->nb_dta_rx_ring_head, rxq->nb_dta_rx_ring_free, rxq->nb_dta_rx_tx_pipe_desc_free);
		// fflush(stdout);

	}

	// Poll the descriptor
	if (rxq->nb_dta_rx_tx_pipe_desc_free > DTA_RX_RING_POLL_THRESH) {
		// Check the completion info entry
		if (rx_comp_info_ptr->nb_completed < EM_RXQ_REARM_THRESH) {
			// printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta_pktlen: RX free: %u, Polling fail. return 0\n", rxq->queue_id,
			// 	rxq->nb_dta_rx_tx_pipe_desc_free);
			// fflush(stdout);

			return 0;
		}
		rx_comp_info_ptr->nb_completed = 0; // Initialize the completion info entry

		// Calculate the pkt_offset & set rx_pkts 
		nb_rx = _eth_em_recv_raw_pkts_m2func_dta_multi_comp_contiguous_no_meta_pktlen(rxq, rx_pkts, nb_pkts, pkt_len_ring_ptr);

		// printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta_pktlen: Polling success with nb_rx: %u, Adjusted RX free: %u, RX tail: %u, RX pipe desc free: %u, rx_pkts[0]: %p, rx_pkts[1]: %p\n", 
		// 	rxq->queue_id, nb_rx, rxq->nb_dta_rx_tx_pipe_desc_free, rxq->nb_dta_rx_ring_tail, rxq->nb_dta_rx_tx_pipe_desc_free, rx_pkts[0], rx_pkts[1]);
		// fflush(stdout);

		return nb_rx;
	} else {
		// If the ring is not full, we can just return
		// printf("DPDK[RX][%u]_DTA_MultiBuffer_Cont_no_meta_pktlen: RX free: %u, Not polling the descriptors\n", rxq->queue_id, 
		// 	rxq->nb_dta_rx_tx_pipe_desc_free);
		// fflush(stdout);

		return 0;
	}

}

uint16_t eth_em_recv_pkts_m2func_dta_multi_comp_sve512_contiguous_empty(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	struct em_rx_queue *rxq = rx_queue;
	printf("DPDK[RX][%u] eth_em_recv_pkts_m2func_dta_multi_comp_sve512_contiguous_empty: Just return 0 for this function call.\n",
		rxq->queue_id);
	fflush(stdout);
	return 0;
}

static __rte_always_inline uint16_t
eth_em_rx_tx_m2func_dta_check_completion(struct em_rx_queue *rxq)
{	
	// Polling the completion buffer & Check the completed packets, check errors, check the request of more mbufs
	// Return the number of completed packets

	// Polling until the completion_info_entry's nb_completed is DTA_RXQ_REARM_THRESH
	int64_t completed_pkts;
	do {
		completed_pkts = rxq->dta_completion_ring[rxq->nb_dta_completion_ring_rearm_start].nb_completed;
		if (completed_pkts == -1) {
			// Load gen is not started at gem5. So not update any pointer, just return 0.
			printf("DPDK[RX]: Load gen is not started at gem5 @eth_em_rx_tx_m2func_dta_check_completion.\n");
			fflush(stdout);
			return 0;
		}
	} while (completed_pkts < DTA_RXQ_REARM_THRESH);
	
	// At this point, the job is finished. So check the error status & request for more mbufs
	uint64_t nb_more_mbufs = rxq->dta_completion_ring[rxq->nb_dta_completion_ring_rearm_start].nb_needed_mbuf;
	if (nb_more_mbufs > 0) {
		printf("DPDK[RX]: Need more mbufs: %ld. Have to implement! We will allocate more mbufs and send mbuf ptrs to DTA through m2func job\n", nb_more_mbufs);
		fflush(stdout);
		return 0;
	}
	// TODO: also check the error status

	// Update the pointers
	rxq->nb_dta_completion_ring_rearm_start += 1;
	if (rxq->nb_dta_completion_ring_rearm_start >= rxq->nb_dta_completion_ring) {
		rxq->nb_dta_completion_ring_rearm_start = 0;
	}
	rxq->nb_dta_completion_ring_rearm -= 1;

	// printf("DPDK[RX]: @check_completion, nb_dta_completion_ring_rearm_start: %u, nb_dta_completion_ring_rearm: %u, completed_pkts: %ld\n", 
	// 	rxq->nb_dta_completion_ring_rearm_start, rxq->nb_dta_completion_ring_rearm, completed_pkts);
	// fflush(stdout);
	return completed_pkts;
}

uint16_t eth_em_rx_tx_pkts_m2func_dta(void *rx_queue, void *tx_queue,
	 	uint16_t nb_pkts)
{
	struct em_rx_queue *rxq;
	rxq = rx_queue;
	// Not use tx_queue now
	// This function assumes DTA will do the RX-application-TX 
	// So, we will not use tx_queue now
	uint16_t nb_success = 0;

	/*
	 * See if we need to rearm the completion ring.
	 */
	if (rxq->nb_dta_completion_ring_rearm >= DTA_COMPLETION_ARRAY_REARM_THRESH) {
		volatile struct completion_info_entry *comp_info_ptr = rxq->dta_completion_ring + rxq->nb_dta_completion_ring_rearm_start;
		rte_prefetch0(comp_info_ptr);
		nb_success = eth_em_rx_tx_m2func_dta_check_completion(rxq);
		if (unlikely(nb_success == 0)) {
			printf("RX Error in DTA processing");
			return 0;
		}
	}

	/*
	 * Send job to DTA
	 * 1. completion address (64-bit)
	 * 2. number of packets (64-bit)
	 * 3. local_cache's address (64-bit) - this is already set at initialization.
	 */
	uint64_t completion_addr = rxq->dta_completion_ring_base_iova + 
	      (rxq->nb_dta_completion_ring_head * sizeof(struct completion_info_entry));
	rxq->dta_full_offload_job_packet[0] = completion_addr;
	rxq->dta_full_offload_job_packet[1] = rte_cpu_to_le_64((uint64_t)nb_pkts);

	// Submit the job to DTA
	E1000_PCI_REG_WRITE64B(rxq->dta_job_submit_reg_addr, rxq->dta_full_offload_job_packet);

	if (!rxq->started) {
		uint16_t receive_empty_threshold = 200; // Receive empty threshold
		uint16_t receive_empty_counter = 0; // Receive empty counter
		int64_t completed_pkts;
		
		// If not started, we need to check the completion buffer 
		// Polling until the completion_info_entry's nb_completed is not 0 
		// If the completion_info_entry's nb_completed is -1, it means load gen is not started at gem5. So not update any pointer, just return 0.
		// If the completion_info_entry's nb_completed is > 0, it means load gen is started at gem5. So we will turn on the rxq->started and update the pointers.
		do {
			rte_mb();
			completed_pkts = rxq->dta_completion_ring[rxq->nb_dta_completion_ring_head].nb_completed;
			rte_mb();

			if (completed_pkts == -1) {
				// Load gen is not started at gem5. So not update any pointer, just return 0.
				printf("DPDK[RX]: Load gen is not started at gem5. So not update any pointer, just return 0.\n");
				fflush(stdout);
				return 0;
			}
			if (completed_pkts == 0 && ++receive_empty_counter > receive_empty_threshold) {
				printf("DPDK[RX]: RX Empty threshold reached. So return\n");
				fflush(stdout);
				return 0;
			}

		} while (completed_pkts == 0);

		// At this point, load gen is started. So we will turn on the rxq->started and update the pointers.
		printf("DPDK[RX]: Load gen is started at gem5. So we will turn on the rxq->started and update the pointers.\n");
		fflush(stdout);
		rxq->started = true;

	}

	// Update the pointers
	rxq->nb_dta_completion_ring_head += 1;
	if (rxq->nb_dta_completion_ring_head >= rxq->nb_dta_completion_ring) {
		rxq->nb_dta_completion_ring_head = 0;
	}
	rxq->nb_dta_completion_ring_rearm += 1;

	// printf("DPDK[RX]: nb_dta_completion_ring_head: %u, nb_dta_completion_ring_rearm: %u, nb_success: %u\n", 
	// 	rxq->nb_dta_completion_ring_head, rxq->nb_dta_completion_ring_rearm, nb_success);
	// fflush(stdout);
	return nb_success;

}

uint16_t eth_em_recv_pkts_m2func_dta_zero(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	// For return 0 always 
	// This is called only when flush the RX during initilization of test-pmd
	printf("eth_em_recv_pkts_m2func_dta_zero: return 0\n");
	fflush(stdout);
	return 0;
}

uint16_t eth_em_xmit_pkts_m2func_dta_zero(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	printf("eth_em_xmit_pkts_m2func_dta_zero: return 0\n");
	fflush(stdout);
	return 0;
}

uint16_t
eth_em_recv_pkts_m2func_poll_test(void *rx_queue, struct rte_mbuf **rx_pkts,
		uint16_t nb_pkts)
{
	// For testing the polling mechanism to the completion buffer
	// Just check the completion buffer and return the number of packets
	// Also, use the counter to check the number of times the polling is done
	struct em_rx_queue *rxq;
	rxq = rx_queue;
	uint64_t completion_addr = rxq->completion_addr; // Address of the completion descriptor
	uint16_t receive_empty_threshold = 100; // Receive empty threshold
	uint16_t receive_empty_counter = 0; // Receive empty counter

	int64_t completed_pkts = 0;

	printf("DPDK[RX-TEST]: Now Begin Polling rxq->completion_buffer[0]. completion vaddr: %p, paddr: %p\n", (void *)(rxq->completion_buffer), (void *)rxq->completion_addr);
	fflush(stdout);
	rte_mb();
	completed_pkts = rxq->completion_buffer[0];
	rte_mb();
	printf("DPDK[RX-TEST]: Completed packets: %ld\n", completed_pkts);
	fflush(stdout);
	rte_mb();
	while (completed_pkts < (int64_t) nb_pkts) {
		rte_mb();
		completed_pkts = rxq->completion_buffer[0];
		rte_mb();
		if (completed_pkts == -1) {
			PMD_RX_LOG(ERR, "RX Error in DTA processing");
			return 0;
		}

		if (completed_pkts == 0) {
			receive_empty_counter++;
			if (receive_empty_counter % 10 == 0) {
				printf("DPDK[RX-TEST]: Receive empty counter: %d\n", receive_empty_counter);
				fflush(stdout);
			}
			if (receive_empty_counter > receive_empty_threshold) {
				PMD_RX_LOG(DEBUG, "RX Empty threshold reached");
				break;
			}
		} else {
			receive_empty_counter = 0;
		}
	}

	printf("DPDK[RX-TEST]: Completed packets: %ld We will Return 0 for test purpose\n", completed_pkts);
	fflush(stdout);

	return 0;
}

uint16_t
eth_em_recv_scattered_pkts(void *rx_queue, struct rte_mbuf **rx_pkts,
			 uint16_t nb_pkts)
{
	struct em_rx_queue *rxq;
	// volatile struct e1000_rx_desc *rx_ring;
	// volatile struct e1000_rx_desc *rxdp;
	volatile union e1000_adv_rx_desc *rx_ring;
	volatile union e1000_adv_rx_desc *rxdp;
	struct em_rx_entry *sw_ring;
	struct em_rx_entry *rxe;
	struct rte_mbuf *first_seg;
	struct rte_mbuf *last_seg;
	struct rte_mbuf *rxm;
	struct rte_mbuf *nmb;
	// struct e1000_rx_desc rxd;
	union e1000_adv_rx_desc rxd;
	uint64_t dma; /* Physical address of mbuf data buffer */
	uint32_t staterr;
	uint32_t hlen_type_rss;
	uint16_t rx_id;
	uint16_t nb_rx;
	uint16_t nb_hold;
	uint16_t data_len;
	uint8_t status;
	uint64_t pkt_flags;

	rxq = rx_queue;

	nb_rx = 0;
	nb_hold = 0;
	rx_id = rxq->rx_tail;
	rx_ring = rxq->rx_ring;
	sw_ring = rxq->sw_ring;

	/*
	 * Retrieve RX context of current packet, if any.
	 */
	first_seg = rxq->pkt_first_seg;
	last_seg = rxq->pkt_last_seg;

	while (nb_rx < nb_pkts) {
	next_desc:
		/*
		 * The order of operations here is important as the DD status
		 * bit must not be read after any other descriptor fields.
		 * rx_ring and rxdp are pointing to volatile data so the order
		 * of accesses cannot be reordered by the compiler. If they were
		 * not volatile, they could be reordered which could lead to
		 * using invalid descriptor fields when read from rxd.
		 */
		rxdp = &rx_ring[rx_id];
		// status = rxdp->status;
		staterr = rxdp->wb.upper.status_error;
		if (! (staterr & rte_cpu_to_le_32(E1000_RXD_STAT_DD)))
			break;
		rxd = *rxdp;

		/*
		 * Descriptor done.
		 *
		 * Allocate a new mbuf to replenish the RX ring descriptor.
		 * If the allocation fails:
		 *    - arrange for that RX descriptor to be the first one
		 *      being parsed the next time the receive function is
		 *      invoked [on the same queue].
		 *
		 *    - Stop parsing the RX ring and return immediately.
		 *
		 * This policy does not drop the packet received in the RX
		 * descriptor for which the allocation of a new mbuf failed.
		 * Thus, it allows that packet to be later retrieved if
		 * mbuf have been freed in the mean time.
		 * As a side effect, holding RX descriptors instead of
		 * systematically giving them back to the NIC may lead to
		 * RX ring exhaustion situations.
		 * However, the NIC can gracefully prevent such situations
		 * to happen by sending specific "back-pressure" flow control
		 * frames to its peer(s).
		 */
		PMD_RX_LOG(DEBUG, "port_id=%u queue_id=%u rx_id=%u "
			   "status=0x%x data_len=%u",
			   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
			   (unsigned) rx_id, (unsigned) staterr,
			   (unsigned) rte_le_to_cpu_16(rxd.wb.upper.length));
			//    (unsigned) rte_le_to_cpu_16(rxd.length));

		nmb = rte_mbuf_raw_alloc(rxq->mb_pool);
		if (nmb == NULL) {
			PMD_RX_LOG(DEBUG, "RX mbuf alloc failed port_id=%u "
				   "queue_id=%u", (unsigned) rxq->port_id,
				   (unsigned) rxq->queue_id);
			rte_eth_devices[rxq->port_id].data->rx_mbuf_alloc_failed++;
			break;
		}

		nb_hold++;
		rxe = &sw_ring[rx_id];
		rx_id++;
		if (rx_id == rxq->nb_rx_desc)
			rx_id = 0;

		/* Prefetch next mbuf while processing current one. */
		rte_em_prefetch(sw_ring[rx_id].mbuf);

		/*
		 * When next RX descriptor is on a cache-line boundary,
		 * prefetch the next 4 RX descriptors and the next 8 pointers
		 * to mbufs.
		 */
		if ((rx_id & 0x3) == 0) {
			rte_em_prefetch(&rx_ring[rx_id]);
			rte_em_prefetch(&sw_ring[rx_id]);
		}

		/*
		 * Update RX descriptor with the physical address of the new
		 * data buffer of the new allocated mbuf.
		 */
		rxm = rxe->mbuf;
		rxe->mbuf = nmb;
		dma = rte_cpu_to_le_64(rte_mbuf_data_iova_default(nmb));
		// rxdp->buffer_addr = dma;
		// rxdp->status = 0;
		rxdp->read.pkt_addr = dma;
		rxdp->read.hdr_addr = 0;

		/*
		 * Set data length & data buffer address of mbuf.
		 */
		// data_len = rte_le_to_cpu_16(rxd.length);
		data_len = rte_le_to_cpu_16(rxd.wb.upper.length);
		rxm->data_len = data_len;
		rxm->data_off = RTE_PKTMBUF_HEADROOM;

		/*
		 * If this is the first buffer of the received packet,
		 * set the pointer to the first mbuf of the packet and
		 * initialize its context.
		 * Otherwise, update the total length and the number of segments
		 * of the current scattered packet, and update the pointer to
		 * the last mbuf of the current packet.
		 */
		if (first_seg == NULL) {
			first_seg = rxm;
			first_seg->pkt_len = data_len;
			first_seg->nb_segs = 1;
		} else {
			first_seg->pkt_len += data_len;
			first_seg->nb_segs++;
			last_seg->next = rxm;
		}

		/*
		 * If this is not the last buffer of the received packet,
		 * update the pointer to the last mbuf of the current scattered
		 * packet and continue to parse the RX ring.
		 */
		if (! (status & E1000_RXD_STAT_EOP)) {
			last_seg = rxm;
			goto next_desc;
		}

		/*
		 * This is the last buffer of the received packet.
		 * If the CRC is not stripped by the hardware:
		 *   - Subtract the CRC	length from the total packet length.
		 *   - If the last buffer only contains the whole CRC or a part
		 *     of it, free the mbuf associated to the last buffer.
		 *     If part of the CRC is also contained in the previous
		 *     mbuf, subtract the length of that CRC part from the
		 *     data length of the previous mbuf.
		 */
		rxm->next = NULL;
		if (unlikely(rxq->crc_len > 0)) {
			first_seg->pkt_len -= RTE_ETHER_CRC_LEN;
			if (data_len <= RTE_ETHER_CRC_LEN) {
				rte_pktmbuf_free_seg(rxm);
				first_seg->nb_segs--;
				last_seg->data_len = (uint16_t)
					(last_seg->data_len -
					 (RTE_ETHER_CRC_LEN - data_len));
				last_seg->next = NULL;
			} else
				rxm->data_len = (uint16_t)
					(data_len - RTE_ETHER_CRC_LEN);
		}

		/*
		 * Initialize the first mbuf of the returned packet:
		 *    - RX port identifier,
		 *    - hardware offload data, if any:
		 *    	- RSS flag & hash,
		 *      - IP checksum flag,
		 *      - error flags.
		 */
		first_seg->port = rxq->port_id;
		first_seg->hash.rss = rxd.wb.lower.hi_dword.rss;

		/*
		 * The vlan_tci field is only valid when PKT_RX_VLAN is
		 * set in the pkt_flags field and must be in CPU byte order.
		 */
		if ((staterr & rte_cpu_to_le_32(E1000_RXDEXT_STATERR_LB)) &&
				(rxq->flags & 0x01)) { //IGB_RXQ_FLAG_LB_BSWAP_VLAN
			first_seg->vlan_tci =
				rte_be_to_cpu_16(rxd.wb.upper.vlan);
		} else {
			first_seg->vlan_tci =
				rte_le_to_cpu_16(rxd.wb.upper.vlan);
		}
		hlen_type_rss = rte_le_to_cpu_32(rxd.wb.lower.lo_dword.data);
		pkt_flags = rx_desc_hlen_type_rss_to_pkt_flags(rxq, hlen_type_rss);
		pkt_flags = pkt_flags | rx_desc_status_to_pkt_flags(staterr);
		pkt_flags = pkt_flags | rx_desc_error_to_pkt_flags(staterr);
		first_seg->ol_flags = pkt_flags;
		first_seg->packet_type = em_rxd_pkt_info_to_pkt_type(
			rxd.wb.lower.lo_dword.hs_rss.pkt_info);

		// first_seg->ol_flags = rx_desc_status_to_pkt_flags(status);
		// first_seg->ol_flags = first_seg->ol_flags |
		// 			rx_desc_error_to_pkt_flags(rxd.errors);

		/* Only valid if PKT_RX_VLAN set in pkt_flags */
		// rxm->vlan_tci = rte_le_to_cpu_16(rxd.special);

		/* Prefetch data of first segment, if configured to do so. */
		rte_packet_prefetch((char *)first_seg->buf_addr +
			first_seg->data_off);

		/*
		 * Store the mbuf address into the next entry of the array
		 * of returned packets.
		 */
		rx_pkts[nb_rx++] = first_seg;

		/*
		 * Setup receipt context for a new packet.
		 */
		first_seg = NULL;
	}

	/*
	 * Record index of the next RX descriptor to probe.
	 */
	rxq->rx_tail = rx_id;

	/*
	 * Save receive context.
	 */
	rxq->pkt_first_seg = first_seg;
	rxq->pkt_last_seg = last_seg;

	/*
	 * If the number of free RX descriptors is greater than the RX free
	 * threshold of the queue, advance the Receive Descriptor Tail (RDT)
	 * register.
	 * Update the RDT with the value of the last processed RX descriptor
	 * minus 1, to guarantee that the RDT register is never equal to the
	 * RDH register, which creates a "full" ring situtation from the
	 * hardware point of view...
	 */
	nb_hold = (uint16_t) (nb_hold + rxq->nb_rx_hold);
	if (nb_hold > rxq->rx_free_thresh) {
		PMD_RX_LOG(DEBUG, "port_id=%u queue_id=%u rx_tail=%u "
			   "nb_hold=%u nb_rx=%u",
			   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
			   (unsigned) rx_id, (unsigned) nb_hold,
			   (unsigned) nb_rx);
		rx_id = (uint16_t) ((rx_id == 0) ?
			(rxq->nb_rx_desc - 1) : (rx_id - 1));
		E1000_PCI_REG_WRITE(rxq->rdt_reg_addr, rx_id);
		nb_hold = 0;
	}
	rxq->nb_rx_hold = nb_hold;

	
	//struct rte_ether_hdr *eth_hdr;
	//struct rte_mbuf *mb;
	//int i;
	//for (i = 0; i < nb_rx; i++) {
	//	mb = rx_pkts[i];
	//	eth_hdr = rte_pktmbuf_mtod(mb, struct rte_ether_hdr *);
	//	printf("dest %s \n", eth_hdr->d_addr.addr_bytes);
	//	printf("source %s \n", eth_hdr->s_addr.addr_bytes);
	//}

	return nb_rx;


}

#define	EM_MAX_BUF_SIZE     16384
#define EM_RCTL_FLXBUF_STEP 1024

static void
em_tx_queue_release_mbufs(struct em_tx_queue *txq)
{
	unsigned i;

	if (txq->sw_ring != NULL) {
		for (i = 0; i != txq->nb_tx_desc; i++) {
			if (txq->sw_ring[i].mbuf != NULL) {
				rte_pktmbuf_free_seg(txq->sw_ring[i].mbuf);
				txq->sw_ring[i].mbuf = NULL;
			}
		}
	}
}

static void
em_tx_queue_release(struct em_tx_queue *txq)
{
	if (txq != NULL) {
		em_tx_queue_release_mbufs(txq);
		rte_free(txq->sw_ring);
		rte_free(txq);
	}
}

void
eth_em_tx_queue_release(void *txq)
{
	em_tx_queue_release(txq);
}

/* (Re)set dynamic em_tx_queue fields to defaults */
static void
em_reset_tx_queue(struct em_tx_queue *txq)
{
	uint16_t i, nb_desc, prev;
	// static const struct e1000_data_desc txd_init = {
	// 	.upper.fields = {.status = E1000_TXD_STAT_DD},
	// };
	static const union e1000_adv_tx_desc zeroed_desc = {{0}};

	nb_desc = txq->nb_tx_desc;

	/* Initialize ring entries */

	prev = (uint16_t) (nb_desc - 1);

	for (i = 0; i < nb_desc; i++) {
		txq->tx_ring[i] = zeroed_desc;
		volatile union e1000_adv_tx_desc *txd = &(txq->tx_ring[i]);
		txd->wb.status = E1000_TXD_STAT_DD;

		#if NICMEM_MODE == 1
		/* Also initialize nicmem TX ring (32B descriptors) */
		memset((void *)&txq->nicmem_tx_ring[i], 0, sizeof(union e1000_nicmem_tx_desc));
		txq->nicmem_tx_ring[i].wb.status = E1000_TXD_STAT_DD;
		#endif

		txq->sw_ring[i].mbuf = NULL;
		#ifndef EM_SVE_512
		txq->sw_ring[i].last_id = i;
		txq->sw_ring[prev].next_id = i;
		#endif
		prev = i;
	}
	txq->txd_type = E1000_ADVTXD_DTYP_DATA;

	/*
	 * Always allow 1 descriptor to be un-allocated to avoid
	 * a H/W race condition
	 */
	txq->nb_tx_free = (uint16_t)(nb_desc - 1);
	txq->last_desc_cleaned = (uint16_t)(nb_desc - 1);
	txq->nb_tx_used = 0;
	txq->tx_tail = 0;

	txq->tx_next_dd = (uint16_t)(txq->tx_rs_thresh - 1);
	txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

	txq->nb_sve_pkts = 32;

	memset((void*)&txq->ctx_cache, 0, sizeof (txq->ctx_cache));

	/* initialize multi comp buffer variables */
	txq->nb_dta_tx_ring_head = 0;
	txq->nb_dta_tx_comp_ring_tail = 0;
	txq->nb_dta_tx_ring_free = 0;
	static const struct tx_completion_info_entry zeroed_entry = {
		.nb_completed = 0,
		.rsv = 0,
		.rsv2 = 0,
		.rsv3 = 0,
		.rsv4 = 0,
		.rsv5 = 0,
		.rsv6 = 0,
		.rsv7 = 0,
	};
	for (i = 0; i < DTA_TX_RING_NUM_COMP_INFO; i++) {
		txq->dta_tx_completion_ring[i] = zeroed_entry;
	}

	printf("DPDK[TX]: em_reset_tx_queue: txq->nb_dta_tx_ring_head: %u, txq->nb_dta_tx_comp_ring_tail: %u, txq->nb_dta_tx_ring_free: %u\n", 
		txq->nb_dta_tx_ring_head, txq->nb_dta_tx_comp_ring_tail, txq->nb_dta_tx_ring_free);
	fflush(stdout);
}

uint64_t
em_get_tx_port_offloads_capa(struct rte_eth_dev *dev)
{
	uint64_t tx_offload_capa;

	RTE_SET_USED(dev);
	tx_offload_capa =
		DEV_TX_OFFLOAD_MULTI_SEGS  |
		DEV_TX_OFFLOAD_VLAN_INSERT |
		DEV_TX_OFFLOAD_IPV4_CKSUM  |
		DEV_TX_OFFLOAD_UDP_CKSUM   |
		DEV_TX_OFFLOAD_TCP_CKSUM;

	return tx_offload_capa;
}

uint64_t
em_get_tx_queue_offloads_capa(struct rte_eth_dev *dev)
{
	uint64_t tx_queue_offload_capa;

	/*
	 * As only one Tx queue can be used, let per queue offloading
	 * capability be same to per port queue offloading capability
	 * for better convenience.
	 */
	tx_queue_offload_capa = em_get_tx_port_offloads_capa(dev);

	return tx_queue_offload_capa;
}

int
eth_em_tx_queue_setup(struct rte_eth_dev *dev,
			 uint16_t queue_idx,
			 uint16_t nb_desc,
			 unsigned int socket_id,
			 const struct rte_eth_txconf *tx_conf)
{
	const struct rte_memzone *tz;
	struct em_tx_queue *txq;
	struct e1000_hw     *hw;
	uint32_t tsize;
	uint16_t tx_rs_thresh, tx_free_thresh;
	uint64_t offloads;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);

	offloads = tx_conf->offloads | dev->data->dev_conf.txmode.offloads;

	/*
	 * Validate number of transmit descriptors.
	 * It must not exceed hardware maximum, and must be multiple
	 * of E1000_ALIGN.
	 */
	if (nb_desc % EM_TXD_ALIGN != 0 ||
			(nb_desc > E1000_MAX_RING_DESC) ||
			(nb_desc < E1000_MIN_RING_DESC)) {
		return -(EINVAL);
	}

	tx_free_thresh = tx_conf->tx_free_thresh;
	if (tx_free_thresh == 0)
		tx_free_thresh = (uint16_t)RTE_MIN(nb_desc / 4,
					DEFAULT_TX_FREE_THRESH);

	tx_rs_thresh = tx_conf->tx_rs_thresh;
	if (tx_rs_thresh == 0)
		tx_rs_thresh = (uint16_t)RTE_MIN(tx_free_thresh,
					DEFAULT_TX_RS_THRESH);

	if (tx_free_thresh >= (nb_desc - 3)) {
		PMD_INIT_LOG(ERR, "tx_free_thresh must be less than the "
			     "number of TX descriptors minus 3. "
			     "(tx_free_thresh=%u port=%d queue=%d)",
			     (unsigned int)tx_free_thresh,
			     (int)dev->data->port_id, (int)queue_idx);
		return -(EINVAL);
	}
	if (tx_rs_thresh > tx_free_thresh) {
		PMD_INIT_LOG(ERR, "tx_rs_thresh must be less than or equal to "
			     "tx_free_thresh. (tx_free_thresh=%u "
			     "tx_rs_thresh=%u port=%d queue=%d)",
			     (unsigned int)tx_free_thresh,
			     (unsigned int)tx_rs_thresh,
			     (int)dev->data->port_id,
			     (int)queue_idx);
		return -(EINVAL);
	}

	/*
	 * If rs_bit_thresh is greater than 1, then TX WTHRESH should be
	 * set to 0. If WTHRESH is greater than zero, the RS bit is ignored
	 * by the NIC and all descriptors are written back after the NIC
	 * accumulates WTHRESH descriptors.
	 */
	if (tx_conf->tx_thresh.wthresh != 0 && tx_rs_thresh != 1) {
		PMD_INIT_LOG(ERR, "TX WTHRESH must be set to 0 if "
			     "tx_rs_thresh is greater than 1. (tx_rs_thresh=%u "
			     "port=%d queue=%d)", (unsigned int)tx_rs_thresh,
			     (int)dev->data->port_id, (int)queue_idx);
		return -(EINVAL);
	}

	/* Free memory prior to re-allocation if needed... */
	if (dev->data->tx_queues[queue_idx] != NULL) {
		em_tx_queue_release(dev->data->tx_queues[queue_idx]);
		dev->data->tx_queues[queue_idx] = NULL;
	}

	/* First allocate the tx queue data structure */
	txq = rte_zmalloc("ethdev TX queue", sizeof(struct em_tx_queue),
							RTE_CACHE_LINE_SIZE);
	if (txq == NULL)
		return -ENOMEM;

	/*
	 * Allocate TX ring hardware descriptors. A memzone large enough to
	 * handle the maximum ring size is allocated in order to allow for
	 * resizing in later calls to the queue setup function.
	 */
	tsize = sizeof(txq->tx_ring[0]) * E1000_MAX_RING_DESC;
	tz = rte_eth_dma_zone_reserve(dev, "tx_ring", queue_idx, tsize,
				    //   RTE_CACHE_LINE_SIZE, socket_id);
					E1000_ALIGN, socket_id);
	if (tz == NULL)
		return -ENOMEM;

	// /* Allocate the tx queue data structure. */
	// if ((txq = rte_zmalloc("ethdev TX queue", sizeof(*txq),
	// 		RTE_CACHE_LINE_SIZE)) == NULL)
	// 	return -ENOMEM;

	/* Allocate software ring */
	if ((txq->sw_ring = rte_zmalloc("txq->sw_ring",
			sizeof(txq->sw_ring[0]) * nb_desc,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_tx_queue_release(txq);
		return -ENOMEM;
	}

	txq->nb_tx_desc = nb_desc;
	txq->tx_free_thresh = tx_free_thresh;
	txq->tx_rs_thresh = tx_rs_thresh;
	txq->pthresh = tx_conf->tx_thresh.pthresh;
	txq->hthresh = tx_conf->tx_thresh.hthresh;
	txq->wthresh = tx_conf->tx_thresh.wthresh;
	txq->queue_id = queue_idx;
	txq->port_id = dev->data->port_id;

	txq->tdt_reg_addr = E1000_PCI_REG_ADDR(hw, E1000_TDT(queue_idx));
	txq->tx_m2func_reg_addr = E1000_PCI_REG_ADDR(hw, E1000_TXM2FUNC(queue_idx));
	txq->dta_job_submit_reg_addr = E1000_PCI_REG_ADDR_64(hw, E1000_DTA_TX_JOB_SUBMIT(queue_idx));
	printf("======== txq[%d]->tx_free_thresh: %u ========\n", queue_idx, txq->tx_free_thresh);
	printf("======== txq[%d]->tx_rs_thresh: %u ========\n", queue_idx, txq->tx_rs_thresh);
	printf("======== txq[%d]->tdt_reg_addr: 0x%lx ========\n", queue_idx, txq->tdt_reg_addr);
	printf("======== txq[%d]->tx_m2func_reg_addr: 0x%lx ========\n", queue_idx, txq->tx_m2func_reg_addr);
	printf("======== txq[%d]->dta_job_submit_reg_addr: 0x%lx ========\n", queue_idx, txq->dta_job_submit_reg_addr);
	printf("======== txq[%d]->sw_ring phys addr: 0x%lx ========\n", queue_idx, rte_malloc_virt2iova(txq->sw_ring));
	printf("======== em_tx_entry size: %ld ========\n", sizeof(struct em_tx_entry));
	fflush(stdout);
	txq->tx_ring_phys_addr = tz->iova;
	// txq->tx_ring = (struct e1000_data_desc *) tz->addr;
	txq->tx_ring = (union e1000_adv_tx_desc *) tz->addr;

	#if NICMEM_MODE == 1
	/* Allocate NicMem TX ring with 32B descriptors */
	{
		uint32_t nicmem_tsize = sizeof(union e1000_nicmem_tx_desc) * E1000_MAX_RING_DESC;
		const struct rte_memzone *nicmem_tz;
		nicmem_tz = rte_eth_dma_zone_reserve(dev, "nicmem_tx_ring", queue_idx,
						     nicmem_tsize, E1000_ALIGN, socket_id);
		if (nicmem_tz == NULL) {
			em_tx_queue_release(txq);
			return -ENOMEM;
		}
		txq->nicmem_tx_ring = (union e1000_nicmem_tx_desc *)nicmem_tz->addr;
		/* Use nicmem ring's physical address for NIC */
		txq->tx_ring_phys_addr = nicmem_tz->iova;
		printf("======== txq[%d] NicMem TX ring: virt=%p phys=0x%lx desc_size=%lu ========\n",
			queue_idx, (void *)txq->nicmem_tx_ring, txq->tx_ring_phys_addr,
			sizeof(union e1000_nicmem_tx_desc));
		fflush(stdout);
	}
	#endif

	// For DTA
	if ((txq->completion_buffer = rte_zmalloc("txq->completion_buffer",
			RTE_CACHE_LINE_SIZE,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_tx_queue_release(txq);
		return -ENOMEM;
	}
	txq->completion_addr = rte_malloc_virt2iova(txq->completion_buffer);

	if ((txq->descriptor_buffer = rte_zmalloc("txq->descriptor_buffer",
			sizeof(struct e1000_adv_tx_desc_m2func) * (nb_desc / 8),
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_tx_queue_release(txq);
		return -ENOMEM;
	}
	txq->descriptor_addr = rte_malloc_virt2iova(txq->descriptor_buffer);

	// Initialize uint64_t array with 0 (zero_copy_job_packet)
	for (int i = 0; i < M2FUNC_DTA_FLIT_ARRAY_SIZE; i++) {
		txq->zero_copy_job_packet[i] = 0;
	}

	// Set the first entry to descriptor_addr and second entry to completion_addr
	txq->zero_copy_job_packet[0] = rte_cpu_to_le_64(txq->descriptor_addr);
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(txq->completion_addr);

	// Initialize the completion index & started flag
	txq->started = false;
	txq->completion_buffer_index = 0;

	// For DTA multi completion buffer
	txq->nb_dta_tx_ring_head = 0;
	txq->nb_dta_tx_comp_ring_tail = 0;
	txq->nb_dta_tx_ring_free = 0;

	// Allocate dta completion ring
	if ((txq->dta_tx_completion_ring = rte_zmalloc("txq->dta_tx_completion_ring",
			sizeof(txq->dta_tx_completion_ring[0]) * DTA_TX_RING_NUM_COMP_INFO,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_tx_queue_release(txq);
		printf("Failed to allocate txq->dta_tx_completion_ring\n");
		return -ENOMEM;
	}
	txq->dta_tx_completion_ring_base_iova = rte_cpu_to_le_64(rte_malloc_virt2iova(txq->dta_tx_completion_ring));

	printf("======== txq[%d], DTA_TOUCH_ENABLE: %d ========\n", queue_idx, DTA_TOUCH_ENABLE);
	printf("======== txq[%d], DTA_TOUCH_COMPARE_ENABLE: %d ========\n", queue_idx, DTA_TOUCH_COMPARE_ENABLE);
	printf("======== txq[%d]->completion_addr: 0x%lx ========\n", queue_idx, txq->completion_addr);
	printf("======== txq[%d]->descriptor_addr: 0x%lx ========\n", queue_idx, txq->descriptor_addr);
	printf("======== txq[%d]->started: %d ========\n", queue_idx, txq->started);
	printf("======== txq[%d]->completion_buffer_index: %d ========\n", queue_idx, txq->completion_buffer_index);
	printf("======== txq[%d] multi completion buffer variables ========\n", queue_idx);
	printf("======== txq[%d] DTA_TX_RING_NUM_COMP_INFO = %d, DTA_TX_COMP_RING_FREE_THRESH = %d ========\n", queue_idx, DTA_TX_RING_NUM_COMP_INFO, DTA_TX_COMP_RING_FREE_THRESH);
	printf("======== txq[%d]->nb_dta_tx_ring_head: %d ========\n", queue_idx, txq->nb_dta_tx_ring_head);
	printf("======== txq[%d]->nb_dta_tx_comp_ring_tail: %d ========\n", queue_idx, txq->nb_dta_tx_comp_ring_tail);
	printf("======== txq[%d]->nb_dta_tx_ring_free: %d ========\n", queue_idx, txq->nb_dta_tx_ring_free);
	printf("======== txq[%d]->dta_tx_completion_ring_base_iova: 0x%lx ========\n", queue_idx, txq->dta_tx_completion_ring_base_iova);
	// print each completion entry's physical address
	printf("=========================completion entry's phy addr ==========================\n");
	for (int i = 0; i < DTA_TX_RING_NUM_COMP_INFO; i++) {
		printf("0x%lx, ", txq->dta_tx_completion_ring_base_iova + i * sizeof(struct tx_completion_info_entry));
	}
	printf("\n");
	printf("======== txq[%d] tx_completion_info_entry size: %lu ========\n", queue_idx, sizeof(struct tx_completion_info_entry));
	fflush(stdout);

	PMD_INIT_LOG(DEBUG, "sw_ring=%p hw_ring=%p dma_addr=0x%"PRIx64,
		     txq->sw_ring, txq->tx_ring, txq->tx_ring_phys_addr);

	em_reset_tx_queue(txq);

	dev->data->tx_queues[queue_idx] = txq;
	txq->offloads = offloads;
	if (txq->offloads & DEV_TX_OFFLOAD_MBUF_FAST_FREE) {
		printf("========== txq[%d] enable DEV_TX_OFFLOAD_MBUF_FAST_FREE ==========\n", queue_idx);
	} else {
		// Try to enable DEV_TX_OFFLOAD_MBUF_FAST_FREE by default
		txq->offloads |= DEV_TX_OFFLOAD_MBUF_FAST_FREE;
		printf("========== txq[%d] disable DEV_TX_OFFLOAD_MBUF_FAST_FREE ==========\n", queue_idx);
		printf("========== But, we set DEV_TX_OFFLOAD_MBUF_FAST_FREE by default. txq->offlads: 0x%x\n", txq->offloads);
	}
	return 0;
}

static void
em_rx_queue_release_mbufs(struct em_rx_queue *rxq)
{
	unsigned i;

	if (rxq->sw_ring != NULL) {
		for (i = 0; i != rxq->nb_rx_desc; i++) {
			if (rxq->sw_ring[i].mbuf != NULL) {
				rte_pktmbuf_free_seg(rxq->sw_ring[i].mbuf);
				rxq->sw_ring[i].mbuf = NULL;
			}
		}
	}
}

static void
em_rx_queue_release(struct em_rx_queue *rxq)
{
	if (rxq != NULL) {
		em_rx_queue_release_mbufs(rxq);
		rte_free(rxq->sw_ring);
		rte_free(rxq);
	}
}

void
eth_em_rx_queue_release(void *rxq)
{
	em_rx_queue_release(rxq);
}

/* Reset dynamic em_rx_queue fields back to defaults */
static void
em_reset_rx_queue(struct em_rx_queue *rxq)
{
	static const union e1000_adv_rx_desc zeroed_desc = {{0}};
	unsigned i;

	/* Zero out HW ring memory */
	for (i = 0; i < rxq->nb_rx_desc; i++) {
		rxq->rx_ring[i] = zeroed_desc;
	}
	printf("=========em_reset_rx_queue: rxq's rx_ring is zeroed out=========\n");

	memset(&rxq->fake_mbuf, 0x0, sizeof(rxq->fake_mbuf));

	rxq->rx_tail = 0;
	rxq->nb_rx_hold = 0;
	rxq->pkt_first_seg = NULL;
	rxq->pkt_last_seg = NULL;

	// Initialize DTA things
	static const struct completion_info_entry zeroed_entry = {
		.nb_completed = 0,
		.nb_needed_mbuf = 0,
		.rsv = 0,
		.rsv2 = 0
	};
	for (i = 0; i < DTA_COMPLETION_ARRAY_SIZE; i++) {
		rxq->dta_completion_ring[i] = zeroed_entry;
	}
	// Fill the cache
	#if MICA_ENABLE == 0
	unsigned lcore = rxq->queue_id + 1;
	#elif MICA_ENABLE == 1
	// unsigned lcore = rte_lcore_id(); // To check lcore id
	unsigned lcore = rxq->queue_id; // To check lcore id
	#endif
	struct rte_mempool_cache *cache = rte_mempool_default_cache(rxq->mb_pool, lcore);
	if (cache) {
		if (cache->len < DTA_RXQ_REARM_THRESH) {
			uint32_t req = DTA_RXQ_REARM_THRESH + (cache->size - cache->len);
			printf("========em_reset_rx_queue for lcore: %u, queue_id: %u: cache->len: %u < DTA_RXQ_REARM_THRESH, req: %u ========\n", lcore, rxq->queue_id, cache->len, req);
			int ret = rte_mempool_ops_dequeue_bulk(rxq->mb_pool, &cache->objs[cache->len], req);
			if (ret == 0) {
				cache->len += req;
				printf("========em_reset_rx_queue: cache->len: %u ========\n", cache->len);
				fflush(stdout);
			} else {
				printf("========em_reset_rx_queue: cache->len: %u, but failed to dequeue bulk ========\n", cache->len);
				fflush(stdout);
			}
		}
	}
	rxq->nb_dta_completion_ring_head = 0;
	rxq->nb_dta_completion_ring_rearm_start = 0;
	rxq->nb_dta_completion_ring_rearm = 0;

	rxq->rxrearm_start = 0;
	rxq->rxrearm_nb = 0;
	rxq->rxrearm_nb2 = 0;

	/* initialize multi comp buffer variables */
	rxq->nb_dta_rx_ring_head = 0;
	rxq->nb_dta_rx_ring_tail = 0;
	rxq->nb_dta_rx_ring_free = 0;
	rxq->nb_dta_rx_tx_pipe_desc_free = 0;
	rxq->nb_dta_rx_pipe_tail = 0;

	#if RING_POLL_FLEXIBLE == 2
	rxq->prev_completion_nb_pkts = 0;
	#endif

	static const struct rx_completion_info_entry zeroed_rx_compl_entry = {
		.nb_completed = 0,
		.pkt_size = 0,
		.rsv2 = 0,
		.rsv3 = 0,
		.rsv4 = 0,
		.rsv5 = 0,
		.rsv6 = 0,
		.rsv7 = 0,
	};
	for (i = 0; i < DTA_TX_RING_NUM_COMP_INFO; i++) {
		rxq->dta_rx_completion_ring[i] = zeroed_rx_compl_entry;
	}

	memset(rxq->offset_table, 0, sizeof(rxq->offset_table));

	// Initialize ptype_tbl
	// ptype_tbl initialization
    static const uint32_t
		ptype_table[EM_PACKET_TYPE_MAX] __rte_cache_aligned = {
		[EM_PACKET_TYPE_IPV4] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4,
		[EM_PACKET_TYPE_IPV4_EXT] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4_EXT,
		[EM_PACKET_TYPE_IPV6] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6,
		[EM_PACKET_TYPE_IPV4_IPV6] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6,
		[EM_PACKET_TYPE_IPV6_EXT] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6_EXT,
		[EM_PACKET_TYPE_IPV4_IPV6_EXT] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6_EXT,
		[EM_PACKET_TYPE_IPV4_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_L4_TCP,
		[EM_PACKET_TYPE_IPV6_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6 | RTE_PTYPE_L4_TCP,
		[EM_PACKET_TYPE_IPV4_IPV6_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6 | RTE_PTYPE_INNER_L4_TCP,
		[EM_PACKET_TYPE_IPV6_EXT_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6_EXT | RTE_PTYPE_L4_TCP,
		[EM_PACKET_TYPE_IPV4_IPV6_EXT_TCP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6_EXT | RTE_PTYPE_INNER_L4_TCP,
		[EM_PACKET_TYPE_IPV4_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_L4_UDP,
		[EM_PACKET_TYPE_IPV6_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6 | RTE_PTYPE_L4_UDP,
		[EM_PACKET_TYPE_IPV4_IPV6_UDP] =  RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6 | RTE_PTYPE_INNER_L4_UDP,
		[EM_PACKET_TYPE_IPV6_EXT_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV6_EXT | RTE_PTYPE_L4_UDP,
		[EM_PACKET_TYPE_IPV4_IPV6_EXT_UDP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_TUNNEL_IP |
			RTE_PTYPE_INNER_L3_IPV6_EXT | RTE_PTYPE_INNER_L4_UDP,
		[EM_PACKET_TYPE_IPV4_SCTP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4 | RTE_PTYPE_L4_SCTP,
		[EM_PACKET_TYPE_IPV4_EXT_SCTP] = RTE_PTYPE_L2_ETHER |
			RTE_PTYPE_L3_IPV4_EXT | RTE_PTYPE_L4_SCTP,
	};
    for (int i = 0; i < EM_PACKET_TYPE_MAX; i++) {
        rxq->ptype_tbl[i] = ptype_table[i];
    }

	// Make mbuf_initializer
	uintptr_t p;
	struct rte_mbuf mb_def = { .buf_addr = 0 }; /* zeroed mbuf */

	mb_def.nb_segs = 1;
	mb_def.data_off = RTE_PKTMBUF_HEADROOM;
	mb_def.port = rxq->port_id;
	rte_mbuf_refcnt_set(&mb_def, 1);

	/* prevent compiler reordering: rearm_data covers previous fields */
	rte_compiler_barrier();
	p = (uintptr_t)&mb_def.rearm_data;
	rxq->mbuf_initializer = *(uint64_t *)p;
	printf("======== rxq->mbuf_initializer: 0x%lx ========\n", rxq->mbuf_initializer);
}

uint64_t
em_get_rx_port_offloads_capa(struct rte_eth_dev *dev)
{
	uint64_t rx_offload_capa;
	uint32_t max_rx_pktlen;

	max_rx_pktlen = em_get_max_pktlen(dev);

	rx_offload_capa =
		DEV_RX_OFFLOAD_VLAN_STRIP  |
		DEV_RX_OFFLOAD_VLAN_FILTER |
		DEV_RX_OFFLOAD_IPV4_CKSUM  |
		DEV_RX_OFFLOAD_UDP_CKSUM   |
		DEV_RX_OFFLOAD_TCP_CKSUM   |
		DEV_RX_OFFLOAD_KEEP_CRC    |
		DEV_RX_OFFLOAD_SCATTER	   |
		DEV_RX_OFFLOAD_RSS_HASH;

	if (max_rx_pktlen > RTE_ETHER_MAX_LEN)
		rx_offload_capa |= DEV_RX_OFFLOAD_JUMBO_FRAME;

	return rx_offload_capa;
}

uint64_t
em_get_rx_queue_offloads_capa(struct rte_eth_dev *dev)
{
	uint64_t rx_queue_offload_capa;

	/*
	 * As only one Rx queue can be used, let per queue offloading
	 * capability be same to per port queue offloading capability
	 * for better convenience.
	 */
	rx_queue_offload_capa = em_get_rx_port_offloads_capa(dev);

	return rx_queue_offload_capa;
}

int
eth_em_rx_queue_setup(struct rte_eth_dev *dev,
		uint16_t queue_idx,
		uint16_t nb_desc,
		unsigned int socket_id,
		const struct rte_eth_rxconf *rx_conf,
		struct rte_mempool *mp)
{
	const struct rte_memzone *rz;
	const struct rte_memzone *rz_contiguous;
	const struct rte_memzone *rz_contiguous_pkt_len;
	struct em_rx_queue *rxq;
	struct e1000_hw     *hw;
	uint32_t rsize;
	uint64_t offloads;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);

	offloads = rx_conf->offloads | dev->data->dev_conf.rxmode.offloads;

	/*
	 * Validate number of receive descriptors.
	 * It must not exceed hardware maximum, and must be multiple
	 * of E1000_ALIGN.
	 */
	if (nb_desc % EM_RXD_ALIGN != 0 ||
			(nb_desc > E1000_MAX_RING_DESC) ||
			(nb_desc < E1000_MIN_RING_DESC)) {
		return -EINVAL;
	}
	printf("=========RX queue nb_desc: %d=========\n", nb_desc);
	printf("============RING_POLL_FLEXIBLE: %d============\n", RING_POLL_FLEXIBLE);

	/*
	 * EM devices don't support drop_en functionality.
	 * It's an optimization that does nothing on single-queue devices,
	 * so just log the issue and carry on.
	 */
	if (rx_conf->rx_drop_en) {
		PMD_INIT_LOG(NOTICE, "drop_en functionality not supported by "
			     "device");
	}

	/* Free memory prior to re-allocation if needed. */
	if (dev->data->rx_queues[queue_idx] != NULL) {
		em_rx_queue_release(dev->data->rx_queues[queue_idx]);
		dev->data->rx_queues[queue_idx] = NULL;
	}

	// /* Allocate RX ring for max possible mumber of hardware descriptors. */
	// rsize = sizeof(rxq->rx_ring[0]) * E1000_MAX_RING_DESC;
	// rz = rte_eth_dma_zone_reserve(dev, "rx_ring", queue_idx, rsize,
	// 			      RTE_CACHE_LINE_SIZE, socket_id);
	// if (rz == NULL)
	// 	return -ENOMEM;

	/* Allocate the RX queue data structure. */
	if ((rxq = rte_zmalloc("ethdev RX queue", sizeof(struct em_rx_queue),
			RTE_CACHE_LINE_SIZE)) == NULL)
		return -ENOMEM;

	rxq->mb_pool = mp;
	rxq->nb_rx_desc = nb_desc;
	rxq->pthresh = rx_conf->rx_thresh.pthresh;
	rxq->hthresh = rx_conf->rx_thresh.hthresh;
	rxq->wthresh = rx_conf->rx_thresh.wthresh;
	rxq->rx_free_thresh = rx_conf->rx_free_thresh;
	rxq->queue_id = queue_idx;
	rxq->port_id = dev->data->port_id;
	if (dev->data->dev_conf.rxmode.offloads & DEV_RX_OFFLOAD_KEEP_CRC)
		rxq->crc_len = RTE_ETHER_CRC_LEN;
	else
		rxq->crc_len = 0;
	
	printf("======== rxq[%d]->crc_len: %d ========\n", queue_idx, rxq->crc_len);
	fflush(stdout);
		
	/* Allocate RX ring for max possible mumber of hardware descriptors. */
	rsize = sizeof(rxq->rx_ring[0]) * E1000_MAX_RING_DESC;
	rz = rte_eth_dma_zone_reserve(dev, "rx_ring", queue_idx, rsize,
				    //   RTE_CACHE_LINE_SIZE, socket_id);
					E1000_ALIGN, socket_id);
	if (rz == NULL)
		return -ENOMEM;

	/* Allocate software ring. */
	if ((rxq->sw_ring = rte_zmalloc("rxq->sw_ring",
			sizeof (rxq->sw_ring[0]) * nb_desc,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_rx_queue_release(rxq);
		return -ENOMEM;
	}
	#if DTA_CONTIGUOUS_DATA_BUFFER == 1
	// Allocate dta rx contiguous data buffer - size is MAX_PKT_SIZE * DTA_RX_RING_NUM_DESC (DTA_RX_PIPE_SIZE)
	// Allocate using rte_eth_dma_zone_reserve 
	rz_contiguous = rte_eth_dma_zone_reserve(dev, "dta_rx_data", queue_idx, 
			sizeof(rxq->dta_rx_contiguous_data[0]) * DTA_RX_PIPE_SIZE,
			E1000_ALIGN, socket_id);
	if (rz_contiguous == NULL) {
		printf("Failed to allocate dta_rx_contiguous_data\n");
		fflush(stdout);
		return -ENOMEM;
	}
	rxq->dta_rx_contiguous_data_iova = rz_contiguous->iova;
	rxq->dta_rx_contiguous_data = (uint8_t *) rz_contiguous->addr;
	printf("======== rxq[%d]->dta_rx_contiguous_data_iova: 0x%lx (for multi-comp buff & contiguous version) with size: %lu ========\n",
		   queue_idx, rxq->dta_rx_contiguous_data_iova, sizeof(rxq->dta_rx_contiguous_data[0]) * DTA_RX_PIPE_SIZE);
	// Allocate dta rx pkt_len ring
	rz_contiguous_pkt_len = rte_eth_dma_zone_reserve(dev, "dta_pkt_len", queue_idx,
			sizeof(rxq->dta_rx_pkt_len_ring[0]) * DTA_RING_NUM_DESC,
			E1000_ALIGN, socket_id);
	if (rz_contiguous_pkt_len == NULL) {
		printf("Failed to allocate dta_rx_pkt_len_ring\n");
		fflush(stdout);
		return -ENOMEM;
	}
	rxq->dta_rx_pkt_len_ring_iova = rz_contiguous_pkt_len->iova;
	rxq->dta_rx_pkt_len_ring = (uint64_t *) rz_contiguous_pkt_len->addr;
	printf("======== rxq[%d]->dta_rx_pkt_len_ring_iova: 0x%lx (for multi-comp buff & contiguous version) with size: %lu ========\n",
		   queue_idx, rxq->dta_rx_pkt_len_ring_iova, sizeof(rxq->dta_rx_pkt_len_ring[0]) * DTA_RING_NUM_DESC);
	// Initialize dta_rx_pkt_len_ring with 0
	for (int i = 0; i < DTA_RING_NUM_DESC; i++) {
		rxq->dta_rx_pkt_len_ring[i] = 0;
	}

	#endif
	rxq->rdt_reg_addr = E1000_PCI_REG_ADDR(hw, E1000_RDT(queue_idx));
	rxq->rdh_reg_addr = E1000_PCI_REG_ADDR(hw, E1000_RDH(queue_idx));
	rxq->rx_m2func_reg_addr = E1000_PCI_REG_ADDR(hw, E1000_RXM2FUNC(queue_idx));
	rxq->dta_job_submit_reg_addr = E1000_PCI_REG_ADDR_64(hw, E1000_DTA_RX_JOB_SUBMIT(queue_idx));
	printf("======== rxq[%d]->rdt_reg_addr: 0x%lx ========\n", queue_idx, rxq->rdt_reg_addr);
	printf("======== rxq[%d]->rdh_reg_addr: 0x%lx ========\n", queue_idx, rxq->rdh_reg_addr);
	printf("======== rxq[%d]->rx_m2func_reg_addr: 0x%lx ========\n", queue_idx, rxq->rx_m2func_reg_addr);
	printf("======== rxq[%d]->dta_job_submit_reg_addr: 0x%lx ========\n", queue_idx, rxq->dta_job_submit_reg_addr);
	printf("======== rxq[%d]->sw_ring phys addr: 0x%lx ========\n", queue_idx, rte_malloc_virt2iova(rxq->sw_ring));
	printf("======== rxq[%d]->rx_free_thresh: %u ========\n", queue_idx, rxq->rx_free_thresh);
	printf("============EM_RXQ_REARM_THRESH: %u============\n", EM_RXQ_REARM_THRESH);
	printf("======== em_rx_entry size: %ld ========\n", sizeof(struct em_rx_entry));
	fflush(stdout);
	rxq->rx_ring_phys_addr = rz->iova;
	// rxq->rx_ring = (struct e1000_rx_desc *) rz->addr;
	rxq->rx_ring = (union e1000_adv_rx_desc *) rz->addr;

	printf("======================== rxq[%d]->rx_ring phys addr: 0x%lx ========\n", queue_idx, rxq->rx_ring_phys_addr);

	// For DTA, we have to malloc completion buffer - TODO: maybe we can consider making double buffer to avoid the cache coherency overhead
	if ((rxq->completion_buffer = rte_zmalloc("rxq->completion_buffer",
			sizeof (rxq->completion_buffer[0]) * (nb_desc/8),
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_rx_queue_release(rxq);
		return -ENOMEM;
	}
	rxq->completion_addr = rte_malloc_virt2iova(rxq->completion_buffer);

	printf("======== rxq[%d]->completion_addr: 0x%lx ========\n", queue_idx, rxq->completion_addr);
	fflush(stdout);

	rxq->started = false;
	rxq->completion_buffer_index = 0; // Firstly, use the first completion buffer

	// For DTA, job packet
	// Initialize uint64_t array with 0 (job_packet)
	for (int i = 0; i < M2FUNC_DTA_FLIT_ARRAY_SIZE; i++) {
		rxq->job_packet[i] = 0;
		rxq->dta_full_offload_job_packet[i] = 0;
	}
	// Set the completion address to the first entry
	rxq->job_packet[0] = rte_cpu_to_le_64(rxq->completion_addr);

	#if MICA_ENABLE == 0
	unsigned lcore = rxq->queue_id + 1; // Test
	#elif MICA_ENABLE == 1
	unsigned lcore = rte_lcore_id(); // To check lcore id
	#endif
	printf("======== rxq[%d]->lcore: %u, queue_id: %u ======== This should be same when using MICA!\n", queue_idx, lcore, rxq->queue_id);
	#if DTA_CONTIGUOUS_DATA_BUFFER == 0
	struct rte_mempool_cache *cache = rte_mempool_default_cache(rxq->mb_pool, lcore);
	if (cache != NULL) {
		/* Get the cache's iova addresses*/
		rte_iova_t mz_iova = rxq->mb_pool->mz->iova;
		rte_iova_t local_cache_iova = mz_iova + MEMPOOL_HEADER_SIZE(rxq->mb_pool, 0);
		rte_iova_t cache_iova = local_cache_iova + lcore * sizeof(struct rte_mempool_cache);
		printf("======== rxq[%d]->mempool iova: 0x%lx, local_cache iova: 0x%lx ========\n", queue_idx, mz_iova, local_cache_iova);
		printf("======== rxq[%d]->local_cache_addr: 0x%lx, vaddr: 0x%lx ========\n", queue_idx, cache_iova, (uintptr_t)cache);
		printf("  size   iova: 0x%lx\n", cache_iova + offsetof(struct rte_mempool_cache, size));
		printf("  len    iova: 0x%lx\n", cache_iova + offsetof(struct rte_mempool_cache, len));
		printf("  objs[] iova: 0x%lx\n", cache_iova + offsetof(struct rte_mempool_cache, objs));
		printf("  size: %u\n", cache->size);
		printf("  len: %u\n", cache->len);
		printf("=============================================\n");
		fflush(stdout);

		rxq->local_cache_addr = rte_cpu_to_le_64(cache_iova);
		rxq->dta_full_offload_job_packet[2] = rte_cpu_to_le_64(cache_iova);

		if (cache->len < DTA_RXQ_REARM_THRESH) {
			uint32_t req = DTA_RXQ_REARM_THRESH + (cache->size - cache->len);
			printf("======== rxq[%d]->cache->len: %u < DTA_RXQ_REARM_THRESH: %u. cache->size: %u So we will pre-allocate %u mbufs to cache========\n", queue_idx, cache->len, DTA_RXQ_REARM_THRESH,
				   cache->size, req);
			int ret = rte_mempool_ops_dequeue_bulk(rxq->mb_pool, &cache->objs[cache->len], req);
			if (ret == 0) {
				cache->len += req;
				printf("======== mbuf allocate success. cache->len: %u ========\n", cache->len);
				fflush(stdout);
			} else {
				printf("======== mbuf allocate failed. cache->len: %u ========\n", cache->len);
				return -ENOMEM;
			}
		}

		// mbuf's address
		// for (int i = 0; i <cache->len; i++) {
		// 	struct rte_mbuf *mbuf = cache->objs[i];
		// 	printf("======== rxq[%d]->cache->objs[%d]: vaddr: 0x%lx, iova: 0x%lx ========\n",
		// 		   queue_idx, i, (uintptr_t)mbuf, mbuf->buf_iova);
		// }

		#if DTA_NO_METADATA == 1 || RING_NO_METADATA == 1
		// Initialize each mbuf's refcnt, nb_segs, port
		for (int i = 0; i < cache->len; i++) {
			struct rte_mbuf *mbuf = cache->objs[i];
			rte_mbuf_refcnt_set(mbuf, 1);
			mbuf->nb_segs = 1;
			mbuf->port = rxq->port_id;
			// mbuf->data_off = RTE_PKTMBUF_HEADROOM;
			// mbuf->data_len = 0;
			// mbuf->pkt_len = 0;
			// mbuf->next = NULL;
			printf("======== rxq[%d]->cache->objs[%d]: nb_segs: %u, port: %u, refcnt: %u ========\n",
				   queue_idx, i, mbuf->nb_segs, mbuf->port, rte_mbuf_refcnt_read(mbuf));
			fflush(stdout);
		}
		#endif
	}
	#endif

	// Allocate dta completion ring - full offload
	if ((rxq->dta_completion_ring = rte_zmalloc("rxq->dta_completion_ring",
			sizeof(rxq->dta_completion_ring[0])* DTA_COMPLETION_ARRAY_SIZE,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_rx_queue_release(rxq);
		printf("Failed to allocate dta_completion_ring\n");
		return -ENOMEM;
	}
	rxq->dta_completion_ring_base_iova = rte_cpu_to_le_64(rte_malloc_virt2iova(rxq->dta_completion_ring));
	printf("======== rxq[%d]->dta_completion_ring_base_iova: 0x%lx ========\n", queue_idx, rxq->dta_completion_ring_base_iova);
	rxq->nb_dta_completion_ring = DTA_COMPLETION_ARRAY_SIZE;
	printf("======== rxq[%d]->nb_dta_completion_ring: %u ========\n", queue_idx, rxq->nb_dta_completion_ring);
	rxq->nb_dta_completion_ring_head = 0;
	rxq->nb_dta_completion_ring_rearm_start	= 0;
	rxq->nb_dta_completion_ring_rearm = 0;

	// DTA multi-buffer
	// Allocate dta rx completion ring
	if ((rxq->dta_rx_completion_ring = rte_zmalloc("rxq->dta_rx_completion_ring",
			sizeof(rxq->dta_rx_completion_ring[0]) * DTA_TX_RING_NUM_COMP_INFO,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_rx_queue_release(rxq);
		printf("Failed to allocate dta_rx_completion_ring\n");
		return -ENOMEM;
	}
	rxq->dta_rx_completion_ring_base_iova = rte_cpu_to_le_64(rte_malloc_virt2iova(rxq->dta_rx_completion_ring));
	printf("======== rxq[%d]->dta_rx_completion_ring_base_iova: 0x%lx (for multi-comp buff)========\n", queue_idx, rxq->dta_rx_completion_ring_base_iova);
	#if DTA_CONTIGUOUS_DATA_BUFFER == 1
	// Allocate dta_rx_metadata_ring
	if ((rxq->dta_rx_metadata_ring = rte_zmalloc("rxq->dta_rx_metadata_ring",
			sizeof(rxq->dta_rx_metadata_ring[0]) * DTA_RING_NUM_DESC,
			RTE_CACHE_LINE_SIZE)) == NULL) {
		em_rx_queue_release(rxq);
		printf("Failed to allocate dta_rx_metadata_ring\n");
		return -ENOMEM;
	}
	printf("======== rxq[%d]->dta_rx_metadata_ring phys addr: 0x%lx (for multi-comp buff & contiguous version)========\n",
		   queue_idx, rte_malloc_virt2iova(rxq->dta_rx_metadata_ring));
	#endif
	rxq->nb_dta_rx_ring_head = 0;
	rxq->nb_dta_rx_ring_tail = 0;
	rxq->nb_dta_rx_ring_free = 0;
	rxq->nb_dta_rx_tx_pipe_desc_free = 0;
	rxq->nb_dta_rx_pipe_tail = 0;
	printf("======== rxq[%d]->nb_dta_rx_ring_head: %u ========\n", queue_idx, rxq->nb_dta_rx_ring_head);
	printf("======== rxq[%d]->nb_dta_rx_ring_tail: %u ========\n", queue_idx, rxq->nb_dta_rx_ring_tail);
	printf("======== rxq[%d]->nb_dta_rx_ring_free: %u ========\n", queue_idx, rxq->nb_dta_rx_ring_free);
	printf("======== rxq[%d] DTA_RING_NUM_DESC: %u, DTA_RX_RING_POLL_THRESH: %u ========\n", queue_idx, DTA_RING_NUM_DESC, DTA_RX_RING_POLL_THRESH);
	printf("======== rxq[%d]->nb_dta_rx_tx_pipe_desc_free: %u ========\n", queue_idx, rxq->nb_dta_rx_tx_pipe_desc_free);
	printf("======== rxq[%d]->nb_dta_rx_pipe_tail: %u ========\n", queue_idx, rxq->nb_dta_rx_pipe_tail);
	#if RING_POLL_FLEXIBLE == 2
	rxq->prev_completion_nb_pkts = 0;
	printf("======== rxq[%d]->prev_completion_nb_pkts: %u ========\n", queue_idx, rxq->prev_completion_nb_pkts);
	#endif
	
	PMD_INIT_LOG(DEBUG, "sw_ring=%p hw_ring=%p dma_addr=0x%"PRIx64,
		     rxq->sw_ring, rxq->rx_ring, rxq->rx_ring_phys_addr);

	dev->data->rx_queues[queue_idx] = rxq;
	em_reset_rx_queue(rxq);
	rxq->offloads = offloads;

	return 0;
}

uint32_t
eth_em_rx_queue_count(struct rte_eth_dev *dev, uint16_t rx_queue_id)
{
#define EM_RXQ_SCAN_INTERVAL 4
	// volatile struct e1000_rx_desc *rxdp;
	volatile union e1000_adv_rx_desc *rxdp;
	struct em_rx_queue *rxq;
	uint32_t desc = 0;

	rxq = dev->data->rx_queues[rx_queue_id];
	rxdp = &(rxq->rx_ring[rxq->rx_tail]);

	// while ((desc < rxq->nb_rx_desc) &&
	// 	// (rxdp->status & E1000_RXD_STAT_DD)) {
	// 	(rxdp->wb.upper.status_error & E1000_RXD_STAT_DD)) {
	// 	desc += EM_RXQ_SCAN_INTERVAL;
	// 	rxdp += EM_RXQ_SCAN_INTERVAL;
	// 	if (rxq->rx_tail + desc >= rxq->nb_rx_desc)
	// 		rxdp = &(rxq->rx_ring[rxq->rx_tail +
	// 			desc - rxq->nb_rx_desc]);
	// }

	// Just print the status for now
	PMD_RX_LOG(WARNING, "eth_em_rx_queue_count is called!!!!!! port_id=%u queue_id=%u rx_tail=%u ",
		   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
		   (unsigned) rxq->rx_tail);

	return desc;
}

int
eth_em_rx_descriptor_done(void *rx_queue, uint16_t offset)
{
	// volatile struct e1000_rx_desc *rxdp;
	volatile union e1000_adv_rx_desc *rxdp;
	struct em_rx_queue *rxq = rx_queue;
	uint32_t desc;

	if (unlikely(offset >= rxq->nb_rx_desc))
		return 0;
	desc = rxq->rx_tail + offset;
	if (desc >= rxq->nb_rx_desc)
		desc -= rxq->nb_rx_desc;

	rxdp = &rxq->rx_ring[desc];
	// return !!(rxdp->status & E1000_RXD_STAT_DD);
	PMD_RX_LOG(WARNING, "eth_em_rx_descriptor_done is called!!!!!! port_id=%u queue_id=%u rx_tail=%u ",
		   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
		   (unsigned) rxq->rx_tail);

	return !!(rxdp->wb.upper.status_error & E1000_RXD_STAT_DD);
}

int
eth_em_rx_descriptor_status(void *rx_queue, uint16_t offset)
{
	struct em_rx_queue *rxq = rx_queue;
	volatile uint8_t *status;
	uint32_t desc;

	PMD_RX_LOG(WARNING, "eth_em_rx_descriptor_status is called!!!!!! port_id=%u queue_id=%u rx_tail=%u ",
		   (unsigned) rxq->port_id, (unsigned) rxq->queue_id,
		   (unsigned) rxq->rx_tail);

	if (unlikely(offset >= rxq->nb_rx_desc))
		return -EINVAL;

	if (offset >= rxq->nb_rx_desc - rxq->nb_rx_hold)
		return RTE_ETH_RX_DESC_UNAVAIL;

	desc = rxq->rx_tail + offset;
	if (desc >= rxq->nb_rx_desc)
		desc -= rxq->nb_rx_desc;

	// status = &rxq->rx_ring[desc].status;
	// if (*status & E1000_RXD_STAT_DD)
	// status = &rxq->rx_ring[desc].wb.upper.status_error;
	status = (volatile uint8_t *)&rxq->rx_ring[desc].wb.upper.status_error;
	if (*status & rte_cpu_to_le_32(E1000_RXD_STAT_DD))
		return RTE_ETH_RX_DESC_DONE;

	return RTE_ETH_RX_DESC_AVAIL;
}

int
eth_em_tx_descriptor_status(void *tx_queue, uint16_t offset)
{
	struct em_tx_queue *txq = tx_queue;
	volatile uint8_t *status;
	uint32_t desc;

	PMD_TX_LOG(WARNING, "eth_em_tx_descriptor_status is called!!!!!! port_id=%u queue_id=%u tx_tail=%u ",
		   (unsigned) txq->port_id, (unsigned) txq->queue_id,
		   (unsigned) txq->tx_tail);

	if (unlikely(offset >= txq->nb_tx_desc))
		return -EINVAL;

	desc = txq->tx_tail + offset;
	/* go to next desc that has the RS bit */
	desc = ((desc + txq->tx_rs_thresh - 1) / txq->tx_rs_thresh) *
		txq->tx_rs_thresh;
	if (desc >= txq->nb_tx_desc) {
		desc -= txq->nb_tx_desc;
		if (desc >= txq->nb_tx_desc)
			desc -= txq->nb_tx_desc;
	}

	// status = &txq->tx_ring[desc].upper.fields.status;
	// if (*status & E1000_TXD_STAT_DD)
	// status = &txq->tx_ring[desc].wb.status;
	status = (volatile uint8_t *)&txq->tx_ring[desc].wb.status;
	if (*status & rte_cpu_to_le_32(E1000_TXD_STAT_DD))
		return RTE_ETH_TX_DESC_DONE;

	return RTE_ETH_TX_DESC_FULL;
}

void
em_dev_clear_queues(struct rte_eth_dev *dev)
{
	uint16_t i;
	struct em_tx_queue *txq;
	struct em_rx_queue *rxq;

	for (i = 0; i < dev->data->nb_tx_queues; i++) {
		txq = dev->data->tx_queues[i];
		if (txq != NULL) {
			em_tx_queue_release_mbufs(txq);
			em_reset_tx_queue(txq);
		}
	}

	for (i = 0; i < dev->data->nb_rx_queues; i++) {
		rxq = dev->data->rx_queues[i];
		if (rxq != NULL) {
			em_rx_queue_release_mbufs(rxq);
			em_reset_rx_queue(rxq);
		}
	}
}

void
em_dev_free_queues(struct rte_eth_dev *dev)
{
	uint16_t i;

	for (i = 0; i < dev->data->nb_rx_queues; i++) {
		struct em_rx_queue *rxq = dev->data->rx_queues[i];
		rte_free(rxq->completion_buffer);
		eth_em_rx_queue_release(dev->data->rx_queues[i]);
		dev->data->rx_queues[i] = NULL;
		rte_eth_dma_zone_free(dev, "rx_ring", i);
	}
	dev->data->nb_rx_queues = 0;

	for (i = 0; i < dev->data->nb_tx_queues; i++) {
		struct em_tx_queue *txq = dev->data->tx_queues[i];
		rte_free(txq->completion_buffer);
		rte_free(txq->descriptor_buffer);
		eth_em_tx_queue_release(dev->data->tx_queues[i]);
		dev->data->tx_queues[i] = NULL;
		rte_eth_dma_zone_free(dev, "tx_ring", i);
	}
	dev->data->nb_tx_queues = 0;
}

/*
 * Receive Side Scaling (RSS).
 * See section 7.1.1.7 in the following document:
 *     "Intel 82576 GbE Controller Datasheet" - Revision 2.45 October 2009
 *
 * Principles:
 * The source and destination IP addresses of the IP header and the source and
 * destination ports of TCP/UDP headers, if any, of received packets are hashed
 * against a configurable random key to compute a 32-bit RSS hash result.
 * The seven (7) LSBs of the 32-bit hash result are used as an index into a
 * 128-entry redirection table (RETA).  Each entry of the RETA provides a 3-bit
 * RSS output index which is used as the RX queue index where to store the
 * received packets.
 * The following output is supplied in the RX write-back descriptor:
 *     - 32-bit result of the Microsoft RSS hash function,
 *     - 4-bit RSS type field.
*/

/*
 * RSS random key supplied in section 7.1.1.7.3 of the Intel 82576 datasheet.
 * Used as the default key.
 */
static uint8_t rss_intel_key[40] = {
	0x6D, 0x5A, 0x56, 0xDA, 0x25, 0x5B, 0x0E, 0xC2,
	0x41, 0x67, 0x25, 0x3D, 0x43, 0xA3, 0x8F, 0xB0,
	0xD0, 0xCA, 0x2B, 0xCB, 0xAE, 0x7B, 0x30, 0xB4,
	0x77, 0xCB, 0x2D, 0xA3, 0x80, 0x30, 0xF2, 0x0C,
	0x6A, 0x42, 0xB7, 0x3B, 0xBE, 0xAC, 0x01, 0xFA,
};

static void
em_rss_disable(struct rte_eth_dev *dev)
{
	struct e1000_hw *hw;
	uint32_t mrqc;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
	mrqc = E1000_READ_REG(hw, E1000_MRQC);
	mrqc &= ~E1000_MRQC_ENABLE_MASK;
	E1000_WRITE_REG(hw, E1000_MRQC, mrqc);
}

static void
em_hw_rss_hash_set(struct e1000_hw *hw, struct rte_eth_rss_conf *rss_conf)
{
	uint8_t  *hash_key;
	uint32_t rss_key;
	uint32_t mrqc;
	uint64_t rss_hf;
	uint16_t i;

	hash_key = rss_conf->rss_key;
	if (hash_key != NULL) {
		/* Fill in RSS hash key */
		for (i = 0; i < 10; i++) {
			rss_key  = hash_key[(i * 4)];
			rss_key |= hash_key[(i * 4) + 1] << 8;
			rss_key |= hash_key[(i * 4) + 2] << 16;
			rss_key |= hash_key[(i * 4) + 3] << 24;
			E1000_WRITE_REG_ARRAY(hw, E1000_RSSRK(0), i, rss_key);
		}
	}

	/* Set configured hashing protocols in MRQC register */
	rss_hf = rss_conf->rss_hf;
	mrqc = E1000_MRQC_ENABLE_RSS_4Q; /* RSS enabled. */
	if (rss_hf & ETH_RSS_IPV4)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV4;
	if (rss_hf & ETH_RSS_NONFRAG_IPV4_TCP)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV4_TCP;
	if (rss_hf & ETH_RSS_IPV6)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV6;
	if (rss_hf & ETH_RSS_IPV6_EX)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV6_EX;
	if (rss_hf & ETH_RSS_NONFRAG_IPV6_TCP)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV6_TCP;
	if (rss_hf & ETH_RSS_IPV6_TCP_EX)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV6_TCP_EX;
	if (rss_hf & ETH_RSS_NONFRAG_IPV4_UDP)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV4_UDP;
	if (rss_hf & ETH_RSS_NONFRAG_IPV6_UDP)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV6_UDP;
	if (rss_hf & ETH_RSS_IPV6_UDP_EX)
		mrqc |= E1000_MRQC_RSS_FIELD_IPV6_UDP_EX;
	E1000_WRITE_REG(hw, E1000_MRQC, mrqc);
}

int
eth_em_rss_hash_update(struct rte_eth_dev *dev,
			struct rte_eth_rss_conf *rss_conf)
{
	struct e1000_hw *hw;
	uint32_t mrqc;
	uint64_t rss_hf;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);

	/*
	 * Before changing anything, first check that the update RSS operation
	 * does not attempt to disable RSS, if RSS was enabled at
	 * initialization time, or does not attempt to enable RSS, if RSS was
	 * disabled at initialization time.
	 */
	rss_hf = rss_conf->rss_hf & EM_RSS_OFFLOAD_ALL;
	mrqc = E1000_READ_REG(hw, E1000_MRQC);
	if (!(mrqc & E1000_MRQC_ENABLE_MASK)) { /* RSS disabled */
		if (rss_hf != 0) /* Enable RSS */
			return -(EINVAL);
		return 0; /* Nothing to do */
	}
	/* RSS enabled */
	if (rss_hf == 0) /* Disable RSS */
		return -(EINVAL);
	em_hw_rss_hash_set(hw, rss_conf);
	return 0;
}

int eth_em_rss_hash_conf_get(struct rte_eth_dev *dev,
			      struct rte_eth_rss_conf *rss_conf)
{
	struct e1000_hw *hw;
	uint8_t *hash_key;
	uint32_t rss_key;
	uint32_t mrqc;
	uint64_t rss_hf;
	uint16_t i;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
	hash_key = rss_conf->rss_key;
	if (hash_key != NULL) {
		/* Return RSS hash key */
		for (i = 0; i < 10; i++) {
			rss_key = E1000_READ_REG_ARRAY(hw, E1000_RSSRK(0), i);
			hash_key[(i * 4)] = rss_key & 0x000000FF;
			hash_key[(i * 4) + 1] = (rss_key >> 8) & 0x000000FF;
			hash_key[(i * 4) + 2] = (rss_key >> 16) & 0x000000FF;
			hash_key[(i * 4) + 3] = (rss_key >> 24) & 0x000000FF;
		}
	}

	/* Get RSS functions configured in MRQC register */
	mrqc = E1000_READ_REG(hw, E1000_MRQC);
	if ((mrqc & E1000_MRQC_ENABLE_RSS_4Q) == 0) { /* RSS is disabled */
		rss_conf->rss_hf = 0;
		return 0;
	}
	rss_hf = 0;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV4)
		rss_hf |= ETH_RSS_IPV4;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV4_TCP)
		rss_hf |= ETH_RSS_NONFRAG_IPV4_TCP;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV6)
		rss_hf |= ETH_RSS_IPV6;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV6_EX)
		rss_hf |= ETH_RSS_IPV6_EX;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV6_TCP)
		rss_hf |= ETH_RSS_NONFRAG_IPV6_TCP;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV6_TCP_EX)
		rss_hf |= ETH_RSS_IPV6_TCP_EX;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV4_UDP)
		rss_hf |= ETH_RSS_NONFRAG_IPV4_UDP;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV6_UDP)
		rss_hf |= ETH_RSS_NONFRAG_IPV6_UDP;
	if (mrqc & E1000_MRQC_RSS_FIELD_IPV6_UDP_EX)
		rss_hf |= ETH_RSS_IPV6_UDP_EX;
	rss_conf->rss_hf = rss_hf;
	return 0;
}

static void
em_rss_configure(struct rte_eth_dev *dev)
{
	struct rte_eth_rss_conf rss_conf;
	struct e1000_hw *hw;
	uint32_t shift;
	uint16_t i;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);

	/* Fill in redirection table. */
	shift = 0; //we assume we can use q_idx directly
	for (i = 0; i < 128; i++) {
		union e1000_reta {
			uint32_t dword;
			uint8_t  bytes[4];
		} reta;
		uint8_t q_idx;

		q_idx = (uint8_t) ((dev->data->nb_rx_queues > 1) ?
				   i % dev->data->nb_rx_queues : 0);
		reta.bytes[i & 3] = (uint8_t) (q_idx << shift);
		if ((i & 3) == 3)
			E1000_WRITE_REG(hw, E1000_RETA(i >> 2), reta.dword);
	}

	/*
	 * Configure the RSS key and the RSS protocols used to compute
	 * the RSS hash of input packets.
	 */
	rss_conf = dev->data->dev_conf.rx_adv_conf.rss_conf;
	if ((rss_conf.rss_hf & EM_RSS_OFFLOAD_ALL) == 0) {
		printf("=======DPDK: RSS offload disabled\n");
		em_rss_disable(dev);
		return;
	}
	if (rss_conf.rss_key == NULL)
		rss_conf.rss_key = rss_intel_key; /* Default hash key */
	em_hw_rss_hash_set(hw, &rss_conf);
}

/*
 * Takes as input/output parameter RX buffer size.
 * Returns (BSIZE | BSEX | FLXBUF) fields of RCTL register.
 */
static uint32_t
em_rctl_bsize(__rte_unused enum e1000_mac_type hwtyp, uint32_t *bufsz)
{
	/*
	 * For BSIZE & BSEX all configurable sizes are:
	 * 16384: rctl |= (E1000_RCTL_SZ_16384 | E1000_RCTL_BSEX);
	 *  8192: rctl |= (E1000_RCTL_SZ_8192  | E1000_RCTL_BSEX);
	 *  4096: rctl |= (E1000_RCTL_SZ_4096  | E1000_RCTL_BSEX);
	 *  2048: rctl |= E1000_RCTL_SZ_2048;
	 *  1024: rctl |= E1000_RCTL_SZ_1024;
	 *   512: rctl |= E1000_RCTL_SZ_512;
	 *   256: rctl |= E1000_RCTL_SZ_256;
	 */
	static const struct {
		uint32_t bufsz;
		uint32_t rctl;
	} bufsz_to_rctl[] = {
		{16384, (E1000_RCTL_SZ_16384 | E1000_RCTL_BSEX)},
		{8192,  (E1000_RCTL_SZ_8192  | E1000_RCTL_BSEX)},
		{4096,  (E1000_RCTL_SZ_4096  | E1000_RCTL_BSEX)},
		{2048,  E1000_RCTL_SZ_2048},
		{1024,  E1000_RCTL_SZ_1024},
		{512,   E1000_RCTL_SZ_512},
		{256,   E1000_RCTL_SZ_256},
	};

	int i;
	uint32_t rctl_bsize;

	rctl_bsize = *bufsz;

	/*
	 * Starting from 82571 it is possible to specify RX buffer size
	 * by RCTL.FLXBUF. When this field is different from zero, the
	 * RX buffer size = RCTL.FLXBUF * 1K
	 * (e.g. t is possible to specify RX buffer size  1,2,...,15KB).
	 * It is working ok on real HW, but by some reason doesn't work
	 * on VMware emulated 82574L.
	 * So for now, always use BSIZE/BSEX to setup RX buffer size.
	 * If you don't plan to use it on VMware emulated 82574L and
	 * would like to specify RX buffer size in 1K granularity,
	 * uncomment the following lines:
	 * ***************************************************************
	 * if (hwtyp >= e1000_82571 && hwtyp <= e1000_82574 &&
	 *		rctl_bsize >= EM_RCTL_FLXBUF_STEP) {
	 *	rctl_bsize /= EM_RCTL_FLXBUF_STEP;
	 *	*bufsz = rctl_bsize;
	 *	return (rctl_bsize << E1000_RCTL_FLXBUF_SHIFT &
	 *		E1000_RCTL_FLXBUF_MASK);
	 * }
	 * ***************************************************************
	 */

	for (i = 0; i != sizeof(bufsz_to_rctl) / sizeof(bufsz_to_rctl[0]);
			i++) {
		if (rctl_bsize >= bufsz_to_rctl[i].bufsz) {
			*bufsz = bufsz_to_rctl[i].bufsz;
			return bufsz_to_rctl[i].rctl;
		}
	}

	/* Should never happen. */
	return -EINVAL;
}

static int
em_alloc_rx_queue_mbufs(struct em_rx_queue *rxq)
{
	struct em_rx_entry *rxe = rxq->sw_ring;
	uint64_t dma_addr;
	unsigned i;
	// static const struct e1000_rx_desc rxd_init = {
	// 	.buffer_addr = 0,
	// };

	/* Initialize software ring entries */
	for (i = 0; i < rxq->nb_rx_desc; i++) {
		// volatile struct e1000_rx_desc *rxd;
		volatile union e1000_adv_rx_desc *rxd;
		struct rte_mbuf *mbuf = rte_mbuf_raw_alloc(rxq->mb_pool);

		if (mbuf == NULL) {
			PMD_INIT_LOG(ERR, "RX mbuf alloc failed "
				     "queue_id=%hu", rxq->queue_id);
			return -ENOMEM;
		}

		dma_addr =
			rte_cpu_to_le_64(rte_mbuf_data_iova_default(mbuf));

		/* Clear HW ring memory */
		// rxq->rx_ring[i] = rxd_init;

		rxd = &rxq->rx_ring[i];
		// rxd->buffer_addr = dma_addr;
		rxd->read.hdr_addr = 0;
		rxd->read.pkt_addr = dma_addr;
		rxe[i].mbuf = mbuf;
	}

	return 0;
}

/*********************************************************************
 *
 *  Enable receive unit.
 *
 **********************************************************************/

#define E1000_MRQC_DEF_Q_SHIFT               (3)
static int
em_dev_mq_rx_configure(struct rte_eth_dev *dev)
{
	struct e1000_hw *hw =
		E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
	uint32_t mrqc;

	if (RTE_ETH_DEV_SRIOV(dev).active == ETH_8_POOLS) {
		/*
		 * SRIOV active scheme
		 * FIXME if support RSS together with VMDq & SRIOV
		 */
		mrqc = E1000_MRQC_ENABLE_VMDQ;
		/* 011b Def_Q ignore, according to VT_CTL.DEF_PL */
		mrqc |= 0x3 << E1000_MRQC_DEF_Q_SHIFT;
		E1000_WRITE_REG(hw, E1000_MRQC, mrqc);
	} else if(RTE_ETH_DEV_SRIOV(dev).active == 0) {
		/*
		 * SRIOV inactive scheme
		 */
		switch (dev->data->dev_conf.rxmode.mq_mode) {
			case ETH_MQ_RX_RSS:
				em_rss_configure(dev);
				printf("========DPDK - RSS CONFIGURED========\n");
				break;
			case ETH_MQ_RX_VMDQ_ONLY:
				// not supported yet
				PMD_INIT_LOG(ERR, "EM MQ_RX_VMDQ_ONLY not supported");
				break;
			case ETH_MQ_RX_NONE:
				/* if mq_mode is none, disable rss mode.*/
			default:
				em_rss_disable(dev);
				printf("========DPDK - RSS DISABLED========\n");
				break;
		}
	}

	return 0;
}

int
eth_em_rx_init(struct rte_eth_dev *dev)
{
	struct e1000_hw *hw;
	struct em_rx_queue *rxq;
	struct rte_eth_rxmode *rxmode;
	uint32_t rctl;
	uint32_t rfctl;
	uint32_t srrctl;
	uint32_t rxcsum;
	uint32_t rctl_bsize;
	uint16_t i;
	int ret;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
	rxmode = &dev->data->dev_conf.rxmode;
	srrctl = 0;

	/*
	 * Make sure receives are disabled while setting
	 * up the descriptor ring.
	 */
	rctl = E1000_READ_REG(hw, E1000_RCTL);
	E1000_WRITE_REG(hw, E1000_RCTL, rctl & ~E1000_RCTL_EN);

	rfctl = E1000_READ_REG(hw, E1000_RFCTL);

	/* Disable extended descriptor type. */
	rfctl &= ~E1000_RFCTL_EXTEN;
	/* Disable accelerated acknowledge */
	if (hw->mac.type == e1000_82574)
		rfctl |= E1000_RFCTL_ACK_DIS;

	E1000_WRITE_REG(hw, E1000_RFCTL, rfctl);

	/*
	 * XXX TEMPORARY WORKAROUND: on some systems with 82573
	 * long latencies are observed, like Lenovo X60. This
	 * change eliminates the problem, but since having positive
	 * values in RDTR is a known source of problems on other
	 * platforms another solution is being sought.
	 */
	if (hw->mac.type == e1000_82573)
		E1000_WRITE_REG(hw, E1000_RDTR, 0x20);

	// === RX function pointer selection (controlled by E1000_DPDK_MODE in e1000_ethdev.h) ===
	#if E1000_DPDK_MODE == 0
	printf("========@eth_em_rx_init [E1000_DPDK_MODE=0] Ring buffer========\n");
	#ifdef EM_SVE_512
	dev->rx_pkt_burst = (eth_rx_burst_t)eth_em_recv_pkts_sve512;
	#else
	dev->rx_pkt_burst = (eth_rx_burst_t)eth_em_recv_pkts;
	#endif

	#elif E1000_DPDK_MODE == 1
	printf("========@eth_em_rx_init [E1000_DPDK_MODE=1] Ring buffer + BlueFlame========\n");
	#ifdef EM_SVE_512
	dev->rx_pkt_burst = (eth_rx_burst_t)eth_em_recv_pkts_sve512;
	#else
	dev->rx_pkt_burst = (eth_rx_burst_t)eth_em_recv_pkts;
	#endif

	#elif E1000_DPDK_MODE == 2 || E1000_DPDK_MODE == 3 || E1000_DPDK_MODE == 4 || \
      E1000_DPDK_MODE == 5 || E1000_DPDK_MODE == 6 || E1000_DPDK_MODE == 7 || \
      E1000_DPDK_MODE == 8 || E1000_DPDK_MODE == 9 || E1000_DPDK_MODE == 10 || E1000_DPDK_MODE == 11 || E1000_DPDK_MODE == 12
	printf("========@eth_em_rx_init [E1000_DPDK_MODE=%d] M2FUNC + DTA SVE512 multi comp========\n", E1000_DPDK_MODE);
	dev->rx_pkt_burst = (eth_rx_burst_t)EM_DTA_RX_INIT_BURST;

	#elif E1000_DPDK_MODE == 13
	printf("========@eth_em_rx_init [E1000_DPDK_MODE=13] Ring buffer========\n");
	#ifdef EM_SVE_512
	dev->rx_pkt_burst = (eth_rx_burst_t)eth_em_recv_pkts_sve512;
	#else
	dev->rx_pkt_burst = (eth_rx_burst_t)eth_em_recv_pkts;
	#endif

	#else
	#error "Invalid E1000_DPDK_MODE value in eth_em_rx_init"
	#endif


	/* Determine RX bufsize. */
	rctl_bsize = EM_MAX_BUF_SIZE;
	for (i = 0; i < dev->data->nb_rx_queues; i++) {
		uint32_t buf_size;

		rxq = dev->data->rx_queues[i];
		buf_size = rte_pktmbuf_data_room_size(rxq->mb_pool) -
			RTE_PKTMBUF_HEADROOM;
		rctl_bsize = RTE_MIN(rctl_bsize, buf_size);
	}

	rctl |= em_rctl_bsize(hw->mac.type, &rctl_bsize);

	/* Configure and enable each RX queue. */
	for (i = 0; i < dev->data->nb_rx_queues; i++) {
		uint64_t bus_addr;
		uint32_t rxdctl;

		rxq = dev->data->rx_queues[i];

		/* Allocate buffers for descriptor rings and setup queue */
		ret = em_alloc_rx_queue_mbufs(rxq);
		if (ret)
			return ret;

		/*
		 * Reset crc_len in case it was changed after queue setup by a
		 *  call to configure
		 */
		if (dev->data->dev_conf.rxmode.offloads & DEV_RX_OFFLOAD_KEEP_CRC)
			rxq->crc_len = RTE_ETHER_CRC_LEN;
		else
			rxq->crc_len = 0;
		
		printf("========DPDK - rxq[%d]->crc_len = %d========\n", i, rxq->crc_len);

		bus_addr = rxq->rx_ring_phys_addr;
		E1000_WRITE_REG(hw, E1000_RDLEN(i),
				rxq->nb_rx_desc *
				sizeof(*rxq->rx_ring));
		E1000_WRITE_REG(hw, E1000_RDBAH(i),
				(uint32_t)(bus_addr >> 32));
		E1000_WRITE_REG(hw, E1000_RDBAL(i), (uint32_t)bus_addr);
		printf("========DPDK - WRITE RDBAH[%d] = 0x%x========\n", i, (uint32_t)(bus_addr >> 32));
		printf("========DPDK - WRITE RDBAL[%d] = 0x%x========\n", i, (uint32_t)bus_addr);
		
		srrctl = E1000_SRRCTL_DESCTYPE_ADV_ONEBUF; //set to use ADV_ONEBUF
		E1000_WRITE_REG(hw, E1000_SRRCTL(i), srrctl);
		printf("========DPDK - WRITE SRRCTL[%d] = ADV_ONEBUF========\n", i);

		// rxdctl = E1000_READ_REG(hw, E1000_RXDCTL(0));
		rxdctl = E1000_READ_REG(hw, E1000_RXDCTL(i));
		rxdctl |= E1000_RXDCTL_QUEUE_ENABLE; // This is not needed, because now gem5 doesn't use this value
		rxdctl &= 0xFE000000; // because gem5's NIC threshold is 6 bits
		rxdctl |= rxq->pthresh & 0x3F;
		rxdctl |= (rxq->hthresh & 0x3F) << 8;
		rxdctl |= (rxq->wthresh & 0x3F) << 16;
		rxdctl |= E1000_RXDCTL_GRAN;
		E1000_WRITE_REG(hw, E1000_RXDCTL(i), rxdctl);

		/*
		 * Due to EM devices not having any sort of hardware
		 * limit for packet length, jumbo frame of any size
		 * can be accepted, thus we have to enable scattered
		 * rx if jumbo frames are enabled (or if buffer size
		 * is too small to accommodate non-jumbo packets)
		 * to avoid splitting packets that don't fit into
		 * one buffer.
		 */
		if (rxmode->offloads & DEV_RX_OFFLOAD_JUMBO_FRAME ||
				rctl_bsize < RTE_ETHER_MAX_LEN) {
			if (!dev->data->scattered_rx)
				PMD_INIT_LOG(DEBUG, "forcing scatter mode");
			dev->rx_pkt_burst =
				(eth_rx_burst_t)eth_em_recv_scattered_pkts;
			dev->data->scattered_rx = 1;
		}
	}

	if (dev->data->dev_conf.rxmode.offloads & DEV_RX_OFFLOAD_SCATTER) {
		if (!dev->data->scattered_rx)
			PMD_INIT_LOG(DEBUG, "forcing scatter mode");
		dev->rx_pkt_burst = eth_em_recv_scattered_pkts;
		dev->data->scattered_rx = 1;
	}

	/*
	 * Configure RSS if device configured with multiple RX queues.
	 */
	em_dev_mq_rx_configure(dev);

	/* Update the rctl since igb_dev_mq_rx_configure may change its value */
	rctl |= E1000_READ_REG(hw, E1000_RCTL);

	/*
	 * Setup the Checksum Register.
	 * Receive Full-Packet Checksum Offload is mutually exclusive with RSS.
	 */
	rxcsum = E1000_READ_REG(hw, E1000_RXCSUM);

	if (rxmode->offloads & DEV_RX_OFFLOAD_CHECKSUM)
		rxcsum |= E1000_RXCSUM_IPOFL;
	else
		rxcsum &= ~E1000_RXCSUM_IPOFL;
	E1000_WRITE_REG(hw, E1000_RXCSUM, rxcsum);

	/* No MRQ or RSS support for now */

	/* Set early receive threshold on appropriate hw */
	if ((hw->mac.type == e1000_ich9lan ||
			hw->mac.type == e1000_pch2lan ||
			hw->mac.type == e1000_ich10lan) &&
			rxmode->offloads & DEV_RX_OFFLOAD_JUMBO_FRAME) {
		u32 rxdctl = E1000_READ_REG(hw, E1000_RXDCTL(0));
		E1000_WRITE_REG(hw, E1000_RXDCTL(0), rxdctl | 3);
		E1000_WRITE_REG(hw, E1000_ERT, 0x100 | (1 << 13));
	}

	if (hw->mac.type == e1000_pch2lan) {
		if (rxmode->offloads & DEV_RX_OFFLOAD_JUMBO_FRAME)
			e1000_lv_jumbo_workaround_ich8lan(hw, TRUE);
		else
			e1000_lv_jumbo_workaround_ich8lan(hw, FALSE);
	}

	/* Setup the Receive Control Register. */
	if (dev->data->dev_conf.rxmode.offloads & DEV_RX_OFFLOAD_KEEP_CRC)
		rctl &= ~E1000_RCTL_SECRC; /* Do not Strip Ethernet CRC. */
	else
		rctl |= E1000_RCTL_SECRC; /* Strip Ethernet CRC. */

	rctl &= ~(3 << E1000_RCTL_MO_SHIFT);
	rctl |= E1000_RCTL_EN | E1000_RCTL_BAM | E1000_RCTL_LBM_NO |
		E1000_RCTL_RDMTS_HALF |
		(hw->mac.mc_filter_type << E1000_RCTL_MO_SHIFT);

	/* Make sure VLAN Filters are off. */
	rctl &= ~E1000_RCTL_VFE;
	/* Don't store bad packets. */
	rctl &= ~E1000_RCTL_SBP;
	/* Legacy descriptor type. */
	// rctl &= ~E1000_RCTL_DTYP_MASK;

	/*
	 * Configure support of jumbo frames, if any.
	 */
	if (rxmode->offloads & DEV_RX_OFFLOAD_JUMBO_FRAME)
		rctl |= E1000_RCTL_LPE;
	else
		rctl &= ~E1000_RCTL_LPE;

	/* Enable Receives. */
	E1000_WRITE_REG(hw, E1000_RCTL, rctl);

	/*
	 * Setup the HW Rx Head and Tail Descriptor Pointers.
	 * This needs to be done after enable.
	 */
	for (i = 0; i < dev->data->nb_rx_queues; i++) {
		E1000_WRITE_REG(hw, E1000_RDH(i), 0);
		E1000_WRITE_REG(hw, E1000_RDT(i), rxq->nb_rx_desc - 1);
		printf("========DPDK - WRITE RDH[%d] = 0========\n", i);
		printf("========DPDK - WRITE RDT[%d] = %d========\n", i, rxq->nb_rx_desc - 1);
	}

	return 0;
}

/*********************************************************************
 *
 *  Enable transmit unit.
 *
 **********************************************************************/
void
eth_em_tx_init(struct rte_eth_dev *dev)
{
	struct e1000_hw     *hw;
	struct em_tx_queue *txq;
	uint32_t tctl;
	uint32_t txdctl;
	uint16_t i;

	hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);

	/* Setup the Base and Length of the Tx Descriptor Rings. */
	for (i = 0; i < dev->data->nb_tx_queues; i++) {
		uint64_t bus_addr;

		txq = dev->data->tx_queues[i];
		bus_addr = txq->tx_ring_phys_addr;
		#if NICMEM_MODE == 1
		E1000_WRITE_REG(hw, E1000_TDLEN(i),
				txq->nb_tx_desc *
				sizeof(union e1000_nicmem_tx_desc));
		#else
		E1000_WRITE_REG(hw, E1000_TDLEN(i),
				txq->nb_tx_desc *
				sizeof(*txq->tx_ring));
		#endif
		E1000_WRITE_REG(hw, E1000_TDBAH(i),
				(uint32_t)(bus_addr >> 32));
		E1000_WRITE_REG(hw, E1000_TDBAL(i), (uint32_t)bus_addr);

		/* Setup the HW Tx Head and Tail descriptor pointers. */
		E1000_WRITE_REG(hw, E1000_TDT(i), 0);
		E1000_WRITE_REG(hw, E1000_TDH(i), 0);

		/* Setup Transmit threshold registers. */
		txdctl = E1000_READ_REG(hw, E1000_TXDCTL(i));
		/*
		 * bit 22 is reserved, on some models should always be 0,
		 * on others  - always 1.
		 */
		txdctl &= E1000_TXDCTL_COUNT_DESC;
		txdctl |= txq->pthresh & 0x3F;
		txdctl |= (txq->hthresh & 0x3F) << 8;
		txdctl |= (txq->wthresh & 0x3F) << 16;
		txdctl |= E1000_TXDCTL_GRAN;
		E1000_WRITE_REG(hw, E1000_TXDCTL(i), txdctl);
	}

	/* Program the Transmit Control Register. */
	tctl = E1000_READ_REG(hw, E1000_TCTL);
	tctl &= ~E1000_TCTL_CT;
	tctl |= (E1000_TCTL_PSP | E1000_TCTL_RTLC | E1000_TCTL_EN |
		 (E1000_COLLISION_THRESHOLD << E1000_CT_SHIFT));

	/* SPT and CNP Si errata workaround to avoid data corruption */
	if (hw->mac.type == e1000_pch_spt) {
		uint32_t reg_val;
		reg_val = E1000_READ_REG(hw, E1000_IOSFPC);
		reg_val |= E1000_RCTL_RDMTS_HEX;
		E1000_WRITE_REG(hw, E1000_IOSFPC, reg_val);

		/* Dropping the number of outstanding requests from
		 * 3 to 2 in order to avoid a buffer overrun.
		 */
		reg_val = E1000_READ_REG(hw, E1000_TARC(0));
		reg_val &= ~E1000_TARC0_CB_MULTIQ_3_REQ;
		reg_val |= E1000_TARC0_CB_MULTIQ_2_REQ;
		E1000_WRITE_REG(hw, E1000_TARC(0), reg_val);
	}

	/* This write will effectively turn on the transmit unit. */
	E1000_WRITE_REG(hw, E1000_TCTL, tctl);
}

void
em_rxq_info_get(struct rte_eth_dev *dev, uint16_t queue_id,
	struct rte_eth_rxq_info *qinfo)
{
	struct em_rx_queue *rxq;

	rxq = dev->data->rx_queues[queue_id];

	qinfo->mp = rxq->mb_pool;
	qinfo->scattered_rx = dev->data->scattered_rx;
	qinfo->nb_desc = rxq->nb_rx_desc;
	qinfo->conf.rx_free_thresh = rxq->rx_free_thresh;
	qinfo->conf.offloads = rxq->offloads;
}

void
em_txq_info_get(struct rte_eth_dev *dev, uint16_t queue_id,
	struct rte_eth_txq_info *qinfo)
{
	struct em_tx_queue *txq;

	txq = dev->data->tx_queues[queue_id];

	qinfo->nb_desc = txq->nb_tx_desc;

	qinfo->conf.tx_thresh.pthresh = txq->pthresh;
	qinfo->conf.tx_thresh.hthresh = txq->hthresh;
	qinfo->conf.tx_thresh.wthresh = txq->wthresh;
	qinfo->conf.tx_free_thresh = txq->tx_free_thresh;
	qinfo->conf.tx_rs_thresh = txq->tx_rs_thresh;
	qinfo->conf.offloads = txq->offloads;
}

// static void
// e1000_flush_tx_ring(struct rte_eth_dev *dev)
// {
// 	struct e1000_hw *hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
// 	volatile struct e1000_data_desc *tx_desc;
// 	volatile uint32_t *tdt_reg_addr;
// 	uint32_t tdt, tctl, txd_lower = E1000_TXD_CMD_IFCS;
// 	uint16_t size = 512;
// 	struct em_tx_queue *txq;
// 	int i;

// 	if (dev->data->tx_queues == NULL)
// 		return;
// 	tctl = E1000_READ_REG(hw, E1000_TCTL);
// 	E1000_WRITE_REG(hw, E1000_TCTL, tctl | E1000_TCTL_EN);
// 	for (i = 0; i < dev->data->nb_tx_queues &&
// 		i < E1000_I219_MAX_TX_QUEUE_NUM; i++) {
// 		txq = dev->data->tx_queues[i];
// 		tdt = E1000_READ_REG(hw, E1000_TDT(i));
// 		if (tdt != txq->tx_tail)
// 			return;
// 		tx_desc = &txq->tx_ring[txq->tx_tail];
// 		tx_desc->buffer_addr = rte_cpu_to_le_64(txq->tx_ring_phys_addr);
// 		tx_desc->lower.data = rte_cpu_to_le_32(txd_lower | size);
// 		tx_desc->upper.data = 0;

// 		rte_io_wmb();
// 		txq->tx_tail++;
// 		if (txq->tx_tail == txq->nb_tx_desc)
// 			txq->tx_tail = 0;
// 		tdt_reg_addr = E1000_PCI_REG_ADDR(hw, E1000_TDT(i));
// 		E1000_PCI_REG_WRITE(tdt_reg_addr, txq->tx_tail);
// 		usec_delay(250);
// 	}
// }

static void
e1000_flush_rx_ring(struct rte_eth_dev *dev)
{
	uint32_t rctl, rxdctl;
	struct e1000_hw *hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
	int i;

	rctl = E1000_READ_REG(hw, E1000_RCTL);
	E1000_WRITE_REG(hw, E1000_RCTL, rctl & ~E1000_RCTL_EN);
	E1000_WRITE_FLUSH(hw);
	usec_delay(150);

	for (i = 0; i < dev->data->nb_rx_queues &&
		i < E1000_I219_MAX_RX_QUEUE_NUM; i++) {
		rxdctl = E1000_READ_REG(hw, E1000_RXDCTL(i));
		/* zero the lower 14 bits (prefetch and host thresholds) */
		rxdctl &= 0xffffc000;

		/* update thresholds: prefetch threshold to 31,
		 * host threshold to 1 and make sure the granularity
		 * is "descriptors" and not "cache lines"
		 */
		rxdctl |= (0x1F | (1UL << 8) | E1000_RXDCTL_THRESH_UNIT_DESC);

		E1000_WRITE_REG(hw, E1000_RXDCTL(i), rxdctl);
	}
	/* momentarily enable the RX ring for the changes to take effect */
	E1000_WRITE_REG(hw, E1000_RCTL, rctl | E1000_RCTL_EN);
	E1000_WRITE_FLUSH(hw);
	usec_delay(150);
	E1000_WRITE_REG(hw, E1000_RCTL, rctl & ~E1000_RCTL_EN);
}

/**
 * em_flush_desc_rings - remove all descriptors from the descriptor rings
 *
 * In i219, the descriptor rings must be emptied before resetting/closing the
 * HW. Failure to do this will cause the HW to enter a unit hang state which
 * can only be released by PCI reset on the device
 *
 */

// void
// em_flush_desc_rings(struct rte_eth_dev *dev)
// {
// 	uint32_t fextnvm11, tdlen;
// 	struct e1000_hw *hw = E1000_DEV_PRIVATE_TO_HW(dev->data->dev_private);
// 	struct rte_pci_device *pci_dev = RTE_ETH_DEV_TO_PCI(dev);
// 	uint16_t pci_cfg_status = 0;
// 	int ret;

// 	fextnvm11 = E1000_READ_REG(hw, E1000_FEXTNVM11);
// 	E1000_WRITE_REG(hw, E1000_FEXTNVM11,
// 			fextnvm11 | E1000_FEXTNVM11_DISABLE_MULR_FIX);
// 	tdlen = E1000_READ_REG(hw, E1000_TDLEN(0));
// 	ret = rte_pci_read_config(pci_dev, &pci_cfg_status,
// 		   sizeof(pci_cfg_status), PCI_CFG_STATUS_REG);
// 	if (ret < 0) {
// 		PMD_DRV_LOG(ERR, "Failed to read PCI offset 0x%x",
// 			    PCI_CFG_STATUS_REG);
// 		return;
// 	}

// 	/* do nothing if we're not in faulty state, or if the queue is empty */
// 	if ((pci_cfg_status & FLUSH_DESC_REQUIRED) && tdlen) {
// 		/* flush desc ring */
// 		e1000_flush_tx_ring(dev);
// 		ret = rte_pci_read_config(pci_dev, &pci_cfg_status,
// 				sizeof(pci_cfg_status), PCI_CFG_STATUS_REG);
// 		if (ret < 0) {
// 			PMD_DRV_LOG(ERR, "Failed to read PCI offset 0x%x",
// 					PCI_CFG_STATUS_REG);
// 			return;
// 		}

// 		if (pci_cfg_status & FLUSH_DESC_REQUIRED)
// 			e1000_flush_rx_ring(dev);
// 	}
// }

/* ============================================================
 * NitroSketch NTX: Fused macswap + CMS update + MMIO
 *
 * Internal function — copy of eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap
 * with per-packet CMS update inserted before the macswap loop.
 * CMS state is passed from testpmd via void* pointer.
 * ============================================================ */

static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_nitrosketch(
		struct em_tx_queue *txq, struct rte_mbuf **tx_pkts,
		uint16_t nb_commit, uint64_t cmd_type,
		cms_state_t *cms)
{
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	struct rte_ether_hdr *eth_hdr[4];
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);

	const uint8_t swap_idx64[64] = {
		/*  0-5 */  6,  7,  8,  9, 10, 11,
		/*  6-11 */ 0,  1,  2,  3,  4,  5,
		/* 12-63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64);

	#if DEFAULT_TX_RS_THRESH == 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);
	#endif
	#if DEFAULT_TX_RS_THRESH == 32
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 5);
	#endif
	#if DEFAULT_TX_RS_THRESH == 16
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 4);
	#endif
	#if DEFAULT_TX_RS_THRESH == 8
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 3);
	#endif

	/* Send job metadata (64B) */
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	txq->zero_copy_job_packet[0] = 0;
	#elif RING_POLL_FLEXIBLE == 2
	txq->zero_copy_job_packet[0] = DEFAULT_TX_FREE_THRESH;
	#endif
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6));
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 64; /* DMA start from offset 64B */
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);

	dta_reg_base += 8; /* Skip the first 64B */

	#if RING_POLL_FLEXIBLE == 2
	if (nb_pkts < 4) {
		/* Handle sub-4-packet cases with CMS update */
		if (nb_pkts < 2) {
			/* CMS update for 1 packet */
			eth_hdr[0] = rte_pktmbuf_mtod(tx_pkts[0], struct rte_ether_hdr *);
			cms->pkt_count++;
			if (cms->pkt_count >= cms->nextUpdate) {
				if (likely(eth_hdr[0]->ether_type == rte_cpu_to_be_16(RTE_ETHER_TYPE_IPV4))) {
					struct rte_ipv4_hdr *ip = (struct rte_ipv4_hdr *)(eth_hdr[0] + 1);
					uint64_t fk = ip->src_addr | (((uint64_t)ip->dst_addr) << 32);
					cms_process(cms, fk);
				}
			}

			svuint8_t data0 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[0]);
			svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
			#if DTA_NO_METADATA == 0
			tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[0]->ol_flags |= 0;
			tx_pkts[0]->l2_len = l2_len;
			tx_pkts[0]->l3_len = l3_len;
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				0, 0, 0, 0, 0, 0
			};
			#elif DTA_NO_METADATA == 1
			uint64_t desc_values[8] = {
				tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
				cmd_type | ((uint64_t)tx_pkts[0]->data_len),
				0, 0, 0, 0, 0, 0
			};
			#endif
			svuint64_t desc0 = svld1_u64(pg_64, desc_values);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc0);
			svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped);
		} else {
			for (i = 0; i < nb_pkts; tx_pkts += 2, i += 2) {
				/* Cache ether_hdr pointers for CMS + macswap */
				eth_hdr[0] = rte_pktmbuf_mtod(tx_pkts[0], struct rte_ether_hdr *);
				eth_hdr[1] = rte_pktmbuf_mtod(tx_pkts[1], struct rte_ether_hdr *);

				/* CMS update for 2 packets */
				for (int j = 0; j < 2; j++) {
					cms->pkt_count++;
					if (cms->pkt_count >= cms->nextUpdate) {
						if (likely(eth_hdr[j]->ether_type == rte_cpu_to_be_16(RTE_ETHER_TYPE_IPV4))) {
							struct rte_ipv4_hdr *ip = (struct rte_ipv4_hdr *)(eth_hdr[j] + 1);
							uint64_t fk = ip->src_addr | (((uint64_t)ip->dst_addr) << 32);
							cms_process(cms, fk);
						}
					}
				}

				svuint8_t data0 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[0]);
				svuint8_t data1 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[1]);
				svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
				svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
				#if DTA_NO_METADATA == 0
				tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
				tx_pkts[0]->ol_flags |= 0;
				tx_pkts[0]->l2_len = l2_len;
				tx_pkts[0]->l3_len = l3_len;
				tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
				tx_pkts[1]->ol_flags |= 0;
				tx_pkts[1]->l2_len = l2_len;
				tx_pkts[1]->l3_len = l3_len;
				uint64_t desc_values[8] = {
					tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
					cmd_type | ((uint64_t)tx_pkts[0]->data_len),
					tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
					cmd_type | ((uint64_t)tx_pkts[1]->data_len),
					0, 0, 0, 0
				};
				#elif DTA_NO_METADATA == 1
				uint64_t desc_values[8] = {
					tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
					cmd_type | ((uint64_t)tx_pkts[0]->data_len),
					tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
					cmd_type | ((uint64_t)tx_pkts[1]->data_len),
					0, 0, 0, 0
				};
				#endif
				svuint64_t desc0_1 = svld1_u64(pg_64, desc_values);
				svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc0_1);
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped);
				svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped);
			}
		}
	} else {
	#endif
	for (i = 0; i < nb_pkts; tx_pkts += 4, i += 4) {
		/* Prefetch next 4 packets */
		if (i + 4 < nb_pkts) {
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(tx_pkts[7], void *));
		}

		/* Cache ether_hdr pointers — reused for CMS update + macswap */
		eth_hdr[0] = rte_pktmbuf_mtod(tx_pkts[0], struct rte_ether_hdr *);
		eth_hdr[1] = rte_pktmbuf_mtod(tx_pkts[1], struct rte_ether_hdr *);
		eth_hdr[2] = rte_pktmbuf_mtod(tx_pkts[2], struct rte_ether_hdr *);
		eth_hdr[3] = rte_pktmbuf_mtod(tx_pkts[3], struct rte_ether_hdr *);
		
		/* ★ CMS update — THE ONLY ADDITION vs macswap ★ */
	
		for (int j = 0; j < 4; j++) {
			cms->pkt_count++;
			if (cms->pkt_count >= cms->nextUpdate) {
				if (likely(eth_hdr[j]->ether_type ==
				           rte_cpu_to_be_16(RTE_ETHER_TYPE_IPV4))) {
					struct rte_ipv4_hdr *ip =
						(struct rte_ipv4_hdr *)(eth_hdr[j] + 1);
					uint64_t fk = ip->src_addr |
						(((uint64_t)ip->dst_addr) << 32);
					cms_process(cms, fk);
				}
			}
		}
		

		/* Load 4 packets' data (64B-aligned) — reuse cached eth_hdr */
		svuint8_t data0 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[0]);
		svuint8_t data1 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[1]);
		svuint8_t data2 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[2]);
		svuint8_t data3 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[3]);

		/* Macswap */
		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		#if DTA_NO_METADATA == 0
		tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[0]->ol_flags |= 0;
		tx_pkts[0]->l2_len = l2_len;
		tx_pkts[0]->l3_len = l3_len;
		tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[1]->ol_flags |= 0;
		tx_pkts[1]->l2_len = l2_len;
		tx_pkts[1]->l3_len = l3_len;
		tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[2]->ol_flags |= 0;
		tx_pkts[2]->l2_len = l2_len;
		tx_pkts[2]->l3_len = l3_len;
		tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		tx_pkts[3]->ol_flags |= 0;
		tx_pkts[3]->l2_len = l2_len;
		tx_pkts[3]->l3_len = l3_len;

		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + tx_pkts[0]->data_off,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + tx_pkts[1]->data_off,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + tx_pkts[2]->data_off,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + tx_pkts[3]->data_off,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		#elif DTA_NO_METADATA == 1
		uint64_t desc_values[8] = {
			tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[0]->data_len),
			tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[1]->data_len),
			tx_pkts[2]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[2]->data_len),
			tx_pkts[3]->buf_iova + RTE_PKTMBUF_HEADROOM,
			cmd_type | ((uint64_t)tx_pkts[3]->data_len)
		};
		#endif

		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);
		volatile uint64_t *dta_reg_ptr = dta_reg_base;
		svst1_u64(pg_64, (uint64_t *)dta_reg_ptr, desc0_3);

		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), data0_swapped);
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), data1_swapped);
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 24), data2_swapped);
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 32), data3_swapped);
	}
	#if RING_POLL_FLEXIBLE == 2
	}
	#endif
}

/* ============================================================
 * NitroSketch NTX: Fixed burst wrapper
 * ============================================================ */

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_nitrosketch(
		void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts, cms_state_t *cms)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr;
	uint16_t nb_commit;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);

	nb_commit = 0;

	#if RING_POLL_FLEXIBLE == 0 || RING_POLL_FLEXIBLE == 1
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
	#elif RING_POLL_FLEXIBLE == 2
	if (likely((txq->nb_dta_tx_ring_free + nb_pkts) <= DTA_RING_NUM_DESC)) {
	#endif
		nb_commit = nb_pkts;
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;

		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_nitrosketch(
			txq, tx_pkts, nb_commit, cmd_type, cms);

		txq->nb_dta_tx_ring_head += nb_commit;
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1);
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	/* Poll completion ring & free mbufs */
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			#if DEFAULT_TX_FREE_THRESH >= 32
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 16
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst16(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			#if DEFAULT_TX_FREE_THRESH == 8
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512_burst8(txq, DEFAULT_TX_FREE_THRESH);
			#endif
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

/* ============================================================
 * NitroSketch NTX: Public TX wrapper
 *
 * Splits nb_pkts into tx_rs_thresh-sized bursts, matching the
 * pattern of eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap.
 * Registered as tx_pkt_burst_with_cms for E1000_DPDK_MODE == 10.
 * ============================================================ */

uint16_t
eth_em_xmit_pkts_m2func_nitrosketch(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts,
		void *cms_arg)
{
	cms_state_t *cms = (cms_state_t *)cms_arg;
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_nitrosketch(
			tx_queue, &tx_pkts[nb_tx], num, cms);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}

#if E1000_DPDK_MODE == 11
/* ============================================================
 * E1000_DPDK_MODE 11: MacSwap in place + rte_wmb() + descriptor-only MMIO
 *
 * Same as MODE 2 (eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap), except:
 *  - the macswapped first 64B of each packet is stored back to its mbuf instead of
 *    being sent to the NTX command queue as immediate data;
 *  - only the job header and the descriptors go to the command queue, with job word [3]
 *    (dma_offset) = 0, so the NTX DMA-reads the whole packet from offset 0;
 *  - rte_wmb() after every DTA_MACSWAP_INPLACE_WMB_GROUP packets, before their
 *    descriptors, so the macswapped bytes are visible before the NTX can read them.
 * gem5 DTA (txM2funcMode 0): with dma_offset 0 every flit after the header is parsed as a
 * descriptor flit (4 descriptors each) whatever its address, so no data flit may be sent.
 * Knobs: DTA_MACSWAP_INPLACE_* in e1000_ethdev.h. Fixed burst 64 only.
 * Appended at the end of the file so that the other modes keep their line numbers.
 * ============================================================ */

#if RING_POLL_FLEXIBLE != 0
#error "E1000_DPDK_MODE 11 supports fixed burst only (RING_POLL_FLEXIBLE 0)"
#endif
#if DEFAULT_TX_RS_THRESH != 64 || DEFAULT_TX_FREE_THRESH != 64
#error "E1000_DPDK_MODE 11 supports burst 64 only (DEFAULT_TX_RS_THRESH and DEFAULT_TX_FREE_THRESH 64)"
#endif
#if DTA_MACSWAP_INPLACE_WMB_GROUP != 4 && DTA_MACSWAP_INPLACE_WMB_GROUP != 8 && \
	DTA_MACSWAP_INPLACE_WMB_GROUP != 16 && DTA_MACSWAP_INPLACE_WMB_GROUP != 32 && \
	DTA_MACSWAP_INPLACE_WMB_GROUP != 64
#error "DTA_MACSWAP_INPLACE_WMB_GROUP must be 4, 8, 16, 32 or 64"
#endif

#define DTA_MACSWAP_INPLACE_FLITS_PER_GROUP (DTA_MACSWAP_INPLACE_WMB_GROUP / 4) // 4 descriptors per 64B flit

// Prefetch the first 64B of a packet: for read (as MODE 2) or for write (the line arrives writable)
static __rte_always_inline void
eth_em_m2func_dta_macswap_inplace_prefetch(const volatile void *p)
{
	#if DTA_MACSWAP_INPLACE_PREFETCH_W == 0
	rte_prefetch0(p);
	#else
	asm volatile ("PRFM PSTL1KEEP, [%0]" : : "r" (p));
	#endif
}

static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_inplace(
		struct em_tx_queue *txq, struct rte_mbuf **tx_pkts,
		uint16_t nb_commit, uint64_t cmd_type)
{
	// Macswap at here & store the macswapped data back to the mbuf.
	// Send only the job metadata and the descriptors to DTA using m2func
	uint16_t nb_pkts;
	nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i, f;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	#if DTA_NO_METADATA == 0
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);
	#endif

	// Index map for macswap - just shuffle first 6B and second 6B (dst, src)
	const uint8_t swap_idx64[64] = {
		/*  0–5 */  6,  7,  8,  9, 10, 11,
		/*  6–11 */ 0,  1,  2,  3,  4,  5,
		/* 12–63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};

	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64); // macswap index map

	// tx_comp_id is for burst size 64
	tx_comp_id = (txq->nb_dta_tx_ring_head >> 6);

	// Firstly, send job's metadata
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;
	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
	txq->zero_copy_job_packet[3] = 0; // dma_offset 0: DTA DMA-reads the whole packet (incl. the macswapped 64B) from the mbuf
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);
	rte_compiler_barrier(); // keep this MMIO store (non-volatile pointer)

	dta_reg_base += 8; // Skip the first 64B: every descriptor flit goes to +64B

	for (i = 0; i < nb_pkts; i += DTA_MACSWAP_INPLACE_WMB_GROUP) {
		// Descriptor flits of this group, sent after the barrier
		uint64_t desc_values[DTA_MACSWAP_INPLACE_FLITS_PER_GROUP][8];

		for (f = 0; f < DTA_MACSWAP_INPLACE_FLITS_PER_GROUP; f++, tx_pkts += 4) {
			// macswap part
			// prefetch next 4 packets
			if (i + f * 4 + 4 < nb_pkts) {
				eth_em_m2func_dta_macswap_inplace_prefetch(rte_pktmbuf_mtod(tx_pkts[4], void *));
				eth_em_m2func_dta_macswap_inplace_prefetch(rte_pktmbuf_mtod(tx_pkts[5], void *));
				eth_em_m2func_dta_macswap_inplace_prefetch(rte_pktmbuf_mtod(tx_pkts[6], void *));
				eth_em_m2func_dta_macswap_inplace_prefetch(rte_pktmbuf_mtod(tx_pkts[7], void *));
			}

			// Load 4 packets' data (64B-aligned)
			svuint8_t data0 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[0], uint8_t *));
			svuint8_t data1 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[1], uint8_t *));
			svuint8_t data2 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[2], uint8_t *));
			svuint8_t data3 = svld1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[3], uint8_t *));

			// Macswap
			svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
			svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
			svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
			svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

			#if DTA_NO_METADATA == 0
			// Do mbuf_field_set for the swapped data
			tx_pkts[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[0]->ol_flags |= 0;
			tx_pkts[0]->l2_len = l2_len;
			tx_pkts[0]->l3_len = l3_len;
			tx_pkts[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[1]->ol_flags |= 0;
			tx_pkts[1]->l2_len = l2_len;
			tx_pkts[1]->l3_len = l3_len;
			tx_pkts[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[2]->ol_flags |= 0;
			tx_pkts[2]->l2_len = l2_len;
			tx_pkts[2]->l3_len = l3_len;
			tx_pkts[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
			tx_pkts[3]->ol_flags |= 0;
			tx_pkts[3]->l2_len = l2_len;
			tx_pkts[3]->l3_len = l3_len;

			// Descriptor info for DTA (sent after the barrier)
			desc_values[f][0] = tx_pkts[0]->buf_iova + tx_pkts[0]->data_off;
			desc_values[f][1] = cmd_type | ((uint64_t)tx_pkts[0]->data_len);
			desc_values[f][2] = tx_pkts[1]->buf_iova + tx_pkts[1]->data_off;
			desc_values[f][3] = cmd_type | ((uint64_t)tx_pkts[1]->data_len);
			desc_values[f][4] = tx_pkts[2]->buf_iova + tx_pkts[2]->data_off;
			desc_values[f][5] = cmd_type | ((uint64_t)tx_pkts[2]->data_len);
			desc_values[f][6] = tx_pkts[3]->buf_iova + tx_pkts[3]->data_off;
			desc_values[f][7] = cmd_type | ((uint64_t)tx_pkts[3]->data_len);
			#elif DTA_NO_METADATA == 1
			// Not set mbuf field
			// Descriptor info for DTA (sent after the barrier)
			desc_values[f][0] = tx_pkts[0]->buf_iova + RTE_PKTMBUF_HEADROOM;
			desc_values[f][1] = cmd_type | ((uint64_t)tx_pkts[0]->data_len);
			desc_values[f][2] = tx_pkts[1]->buf_iova + RTE_PKTMBUF_HEADROOM;
			desc_values[f][3] = cmd_type | ((uint64_t)tx_pkts[1]->data_len);
			desc_values[f][4] = tx_pkts[2]->buf_iova + RTE_PKTMBUF_HEADROOM;
			desc_values[f][5] = cmd_type | ((uint64_t)tx_pkts[2]->data_len);
			desc_values[f][6] = tx_pkts[3]->buf_iova + RTE_PKTMBUF_HEADROOM;
			desc_values[f][7] = cmd_type | ((uint64_t)tx_pkts[3]->data_len);
			#endif

			// Store the swapped data back to the mbuf (in place, instead of MODE 2's MMIO data flits)
			svst1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[0], uint8_t *), data0_swapped); // 64B store
			svst1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[1], uint8_t *), data1_swapped); // 64B store
			svst1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[2], uint8_t *), data2_swapped); // 64B store
			svst1_u8(pg_8, rte_pktmbuf_mtod(tx_pkts[3], uint8_t *), data3_swapped); // 64B store
		}

		#if DTA_MACSWAP_INPLACE_WMB == 1
		// The macswapped data must be visible before the NTX reads these packets
		rte_wmb();
		#else
		// Ablation: same instruction order without the dmb (ordering is NOT guaranteed)
		rte_compiler_barrier();
		#endif

		// Send this group's descriptors to DTA (4 descriptors per 64B flit).
		// All flits go to the same address through a non-volatile pointer: without the compiler
		// barrier gcc keeps only the last store of the loop (dead store elimination).
		for (f = 0; f < DTA_MACSWAP_INPLACE_FLITS_PER_GROUP; f++) {
			svuint64_t desc = svld1_u64(pg_64, desc_values[f]);
			svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc);
			rte_compiler_barrier();
		}
	}
}

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_inplace(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_vec_tx_entry *txep; //sw_ring
	volatile struct tx_completion_info_entry *tx_comp_info_ptr; // completion ring
	uint16_t nb_commit;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);

	nb_commit = 0;

	// Fixed burst: testpmd always passes 64 packets here; a partial group is not supported
	if (unlikely(nb_pkts & (DTA_MACSWAP_INPLACE_WMB_GROUP - 1))) {
		printf("DPDK[TX][%u]: E1000_DPDK_MODE 11 got nb_pkts %u (not a multiple of %d). Not sending\n",
			txq->queue_id, nb_pkts, DTA_MACSWAP_INPLACE_WMB_GROUP);
		fflush(stdout);
		return 0;
	}

	// Send job to DTA
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
		// Send only if there is free space in the sw_ring
		// Store tx_pkts's mbuf pointers in sw_ring
		nb_commit = nb_pkts;
		txep = (void *)txq->sw_ring;
		txep += txq->nb_dta_tx_ring_head;

		eth_em_xmit_m2func_multi_comp_backlog_entry_sve512(
			txep, tx_pkts, nb_commit);

		// Macswap in place, rte_wmb() and send the descriptors to DTA using m2func write
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_inplace(
			txq, tx_pkts, nb_commit, cmd_type);

		// Update sw_ring head & free count
		txq->nb_dta_tx_ring_head += nb_commit;
		txq->nb_dta_tx_ring_head &= (uint16_t)(DTA_RING_NUM_DESC - 1); // Wrap around
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	// Poll the completion ring & free mbuf
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		// Polling the completion ring's tail
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			// Can free mbufs
			eth_em_xmit_m2func_dta_multi_comp_free_bufs_sve512(txq, DEFAULT_TX_FREE_THRESH);
			// Initialize the completion buffer
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_inplace(void *tx_queue, struct rte_mbuf **tx_pkts,
		uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_inplace(tx_queue,
								&tx_pkts[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}
#endif /* E1000_DPDK_MODE == 11 */

#if E1000_DPDK_MODE == 12 && DTA_CONTIG_TX_VARIANT != 0
/*
 * E1000_DPDK_MODE 12 TX variants (knob DTA_CONTIG_TX_VARIANT in e1000_ethdev.h).
 * Same job flow as eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous_no_meta_pktlen (contiguous data
 * buffer, no metadata, pktlen array, DTA_RX_TX_COPY 0, DTA_TOUCH_ENABLE 0, fixed burst of txq->tx_rs_thresh = 64);
 * only the way the macswapped packets reach the NTX differs:
 *   1 = pack16: header dma_offset 16; per 8 packets one descriptor flit (+64) and two data flits (+128, +192), each
 *       with the macswapped first 16B of 4 packets (packed in registers with svsplice, no stack round trip).
 *       The NTX DMA-reads bytes 16.. of each packet. 73 -> 25 TX MMIO stores per 64-packet burst.
 *   2 = desc-only in place: the macswapped first 16B are stored back to each packet, one rte_wmb() per burst, then
 *       the header (dma_offset 0) and one descriptor flit per 8 packets. The NTX DMA-reads the whole packet.
 *       73 -> 9 TX MMIO stores per burst.
 * Every MMIO store is followed by rte_compiler_barrier(): the svst1 pointer casts drop volatile, and the stores to
 * the same window offsets in consecutive iterations would otherwise be merged by dead-store elimination.
 */
static inline void
eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta_pktlen_txv(
		struct em_tx_queue *txq, void **tx_pkts, uint64_t *pktlen_ptr,
		uint16_t nb_commit, uint64_t cmd_type)
{
	uint16_t nb_pkts = nb_commit;
	uint16_t tx_comp_id;
	uint16_t i;
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_16B = svwhilelt_b8(0, 16); // dst MAC, src MAC, ether type
	const uint8_t swap_idx16[16] = {
		/*  0-5  */  6,  7,  8,  9, 10, 11,
		/*  6-11 */  0,  1,  2,  3,  4,  5,
		/* 12-15 */ 12, 13, 14, 15
	};
	svuint8_t idx_map = svld1_u8(pg_16B, swap_idx16); // macswap index map (lanes 16.. unused)
#if DTA_CONTIG_TX_VARIANT == 1
	svbool_t pg_8 = svptrue_b8();
	svbool_t pg_32B = svwhilelt_b8(0, 32);
	svbool_t pg_48B = svwhilelt_b8(0, 48);
#endif

	tx_comp_id = (uint16_t)(txq->nb_dta_tx_ring_head / DEFAULT_TX_RS_THRESH);
	volatile uint64_t *dta_reg_base = txq->dta_job_submit_reg_addr;

#if DTA_CONTIG_TX_VARIANT == 2
	// macswap in place (first 16B of every packet of the burst), then one write barrier: the NTX DMA-reads a packet
	// as soon as its descriptor flit is parsed, so the swapped bytes must be visible before the first descriptor
	for (i = 0; i < nb_pkts; i += 8) {
		if (i + 8 < nb_pkts) {
			rte_prefetch0(tx_pkts[i + 8]);
			rte_prefetch0(tx_pkts[i + 9]);
			rte_prefetch0(tx_pkts[i + 10]);
			rte_prefetch0(tx_pkts[i + 11]);
			rte_prefetch0(tx_pkts[i + 12]);
			rte_prefetch0(tx_pkts[i + 13]);
			rte_prefetch0(tx_pkts[i + 14]);
			rte_prefetch0(tx_pkts[i + 15]);
		}
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 0], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 0]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 1], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 1]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 2], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 2]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 3], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 3]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 4], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 4]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 5], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 5]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 6], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 6]), idx_map));
		svst1_u8(pg_16B, (uint8_t *)tx_pkts[i + 7], svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[i + 7]), idx_map));
	}
	rte_wmb();
#endif

	txq->zero_copy_job_packet[0] = 0;
	txq->zero_copy_job_packet[1] = rte_cpu_to_le_64(
		(uint64_t)txq->dta_tx_completion_ring_base_iova +
		((uint64_t)tx_comp_id << 6)); // 64B per completion entry
	txq->zero_copy_job_packet[2] = rte_cpu_to_le_64(nb_pkts);
#if DTA_CONTIG_TX_VARIANT == 1
	txq->zero_copy_job_packet[3] = 16; // NTX DMA starts at offset 16B; the first 16B come in the data flits
#else
	txq->zero_copy_job_packet[3] = 0; // NTX DMA-reads the whole packet (macswapped in place)
#endif
	svuint64_t val = svld1_u64(pg_64, (uint64_t *)txq->zero_copy_job_packet);
	svst1_u64(pg_64, (uint64_t *)dta_reg_base, val);
	rte_compiler_barrier(); // keep this MMIO store (non-volatile pointer)
	dta_reg_base += 8; // descriptor flit at +64, data flits at +128 and +192

	for (i = 0; i < nb_pkts; tx_pkts += 8, i += 8) {
		svuint64_t pkt_len_vec = svld1_u64(pg_64, pktlen_ptr + i);
		svuint64_t desc_value_vec = svorr_u64_x(pg_64,
			svdup_u64(cmd_type), pkt_len_vec); // cmd_type | pkt_len
#if DTA_CONTIG_TX_VARIANT == 1
		if (i + 8 < nb_pkts) {
			rte_prefetch0(tx_pkts[8]);
			rte_prefetch0(tx_pkts[9]);
			rte_prefetch0(tx_pkts[10]);
			rte_prefetch0(tx_pkts[11]);
			rte_prefetch0(tx_pkts[12]);
			rte_prefetch0(tx_pkts[13]);
			rte_prefetch0(tx_pkts[14]);
			rte_prefetch0(tx_pkts[15]);
		}
		svuint8_t s0 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[0]), idx_map);
		svuint8_t s1 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[1]), idx_map);
		svuint8_t s2 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[2]), idx_map);
		svuint8_t s3 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[3]), idx_map);
		svuint8_t s4 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[4]), idx_map);
		svuint8_t s5 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[5]), idx_map);
		svuint8_t s6 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[6]), idx_map);
		svuint8_t s7 = svtbl_u8(svld1_u8(pg_16B, (uint8_t *)tx_pkts[7]), idx_map);
		// SPLICE keeps the active first part of op1 and fills the rest from op2 starting at lane 0
		svuint8_t p0 = svsplice_u8(pg_16B, s0, s1);  // [s0 | s1 ...]
		p0 = svsplice_u8(pg_32B, p0, s2);            // [s0 | s1 | s2 ...]
		p0 = svsplice_u8(pg_48B, p0, s3);            // [s0 | s1 | s2 | s3]
		svuint8_t p1 = svsplice_u8(pg_16B, s4, s5);
		p1 = svsplice_u8(pg_32B, p1, s6);
		p1 = svsplice_u8(pg_48B, p1, s7);
#endif
		svst1_u64(pg_64, (uint64_t *)dta_reg_base, desc_value_vec); // descriptor flit (+64)
		rte_compiler_barrier();
#if DTA_CONTIG_TX_VARIANT == 1
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 8), p0); // data flit (+128): packets 0-3
		rte_compiler_barrier();
		svst1_u8(pg_8, (uint8_t *)(dta_reg_base + 16), p1); // data flit (+192): packets 4-7
		rte_compiler_barrier();
#endif
	}
}

static inline uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta_pktlen_txv(void *tx_queue,
		void *rx_queue, void **tx_pkts, uint64_t *pkt_len_ptr, uint16_t nb_pkts)
{
	// Same as eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta_pktlen with
	// DTA_RX_TX_COPY 0 and DTA_TOUCH_ENABLE 0, calling the TX variant
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	struct em_rx_queue *rxq = (struct em_rx_queue *)rx_queue;
	volatile struct tx_completion_info_entry *tx_comp_info_ptr; // completion ring
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint16_t nb_commit = 0;

	// Send job to DTA
	if (likely(txq->nb_dta_tx_ring_free < DTA_RING_NUM_DESC)) {
		nb_commit = nb_pkts;
		eth_em_xmit_m2func_dta_multi_comp_vtx_sve512_macswap_contiguous_no_meta_pktlen_txv(
			txq, tx_pkts, pkt_len_ptr, nb_commit, cmd_type);
		txq->nb_dta_tx_ring_head += nb_commit;
		if (txq->nb_dta_tx_ring_head >= DTA_RING_NUM_DESC) {
			txq->nb_dta_tx_ring_head = 0;
		}
		txq->nb_dta_tx_ring_free += nb_commit;
	}

	// Poll the completion ring (the TX job reuses the RX contiguous buffer: nothing to free)
	if (txq->nb_dta_tx_ring_free > DTA_TX_COMP_RING_FREE_THRESH) {
		tx_comp_info_ptr = &txq->dta_tx_completion_ring[txq->nb_dta_tx_comp_ring_tail];
		if (tx_comp_info_ptr->nb_completed == DEFAULT_TX_FREE_THRESH) {
			txq->nb_dta_tx_comp_ring_tail += 1;
			if (txq->nb_dta_tx_comp_ring_tail >= DTA_TX_RING_NUM_COMP_INFO) {
				txq->nb_dta_tx_comp_ring_tail = 0;
			}
			txq->nb_dta_tx_ring_free -= DEFAULT_TX_FREE_THRESH;
			// Release the RX contiguous buffer slots to the RX/TX pipe
			rxq->nb_dta_rx_tx_pipe_desc_free -= DEFAULT_TX_FREE_THRESH;
			tx_comp_info_ptr->nb_completed = 0;
		}
	}

	return nb_commit;
}

uint16_t
eth_em_xmit_pkts_m2func_dta_multi_comp_sve512_macswap_contiguous_no_meta_pktlen_txv(void *tx_queue, void *rx_queue,
		void **tx_pkts, uint64_t* pkt_len_ptr, uint16_t nb_pkts)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_pkts_m2func_dta_multi_comp_fixed_burst_sve512_macswap_contiguous_no_meta_pktlen_txv(
			tx_queue, rx_queue, &tx_pkts[nb_tx], &pkt_len_ptr[nb_tx], num);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}
#endif /* E1000_DPDK_MODE == 12 && DTA_CONTIG_TX_VARIANT != 0 */

#if E1000_DPDK_MODE == 13
/* ============================================================
 * Ring Buffer SVE512 + CMS fused (E1000_DPDK_MODE == 13)
 * Based on eth_em_vtx() + macswap + CMS, no touch loops.
 * ============================================================ */
static inline void
eth_em_vtx_fuse_macswap_nitrosketch(volatile union e1000_adv_tx_desc *txdp,
	struct rte_mbuf **pkt, uint16_t nb_pkts, uint64_t cmd_type,
	cms_state_t *cms)
{
	svbool_t pg_64 = svptrue_b64();
	svbool_t pg_8 = svptrue_b8();
	uint64_t l2_len = sizeof(struct rte_ether_hdr);
	uint64_t l3_len = sizeof(struct rte_ipv4_hdr);

	const uint8_t swap_idx64[64] = {
		/*  0-5 */  6,  7,  8,  9, 10, 11,
		/*  6-11 */ 0,  1,  2,  3,  4,  5,
		/* 12-63 */ 12,13,14,15, 16,17,18,19,
					20,21,22,23, 24,25,26,27,
					28,29,30,31, 32,33,34,35,
					36,37,38,39, 40,41,42,43,
					44,45,46,47, 48,49,50,51,
					52,53,54,55, 56,57,58,59,
					60,61,62,63
	};
	svuint8_t idx_map = svld1_u8(pg_8, swap_idx64);

	/* Bulk: 4 packets at a time */
	for (; nb_pkts > 3; txdp += 4, pkt += 4, nb_pkts -= 4) {
		/* Prefetch next 4 packets */
		if (nb_pkts > 7) {
			rte_prefetch0(rte_pktmbuf_mtod(pkt[4], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkt[5], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkt[6], void *));
			rte_prefetch0(rte_pktmbuf_mtod(pkt[7], void *));
		}

		struct rte_ether_hdr *eth_hdr[4];
		eth_hdr[0] = rte_pktmbuf_mtod(pkt[0], struct rte_ether_hdr *);
		eth_hdr[1] = rte_pktmbuf_mtod(pkt[1], struct rte_ether_hdr *);
		eth_hdr[2] = rte_pktmbuf_mtod(pkt[2], struct rte_ether_hdr *);
		eth_hdr[3] = rte_pktmbuf_mtod(pkt[3], struct rte_ether_hdr *);

		/* ★ CMS update ★ */
		for (int j = 0; j < 4; j++) {
			cms->pkt_count++;
			if (cms->pkt_count >= cms->nextUpdate) {
				if (likely(eth_hdr[j]->ether_type ==
				           rte_cpu_to_be_16(RTE_ETHER_TYPE_IPV4))) {
					struct rte_ipv4_hdr *ip =
						(struct rte_ipv4_hdr *)(eth_hdr[j] + 1);
					uint64_t fk = ip->src_addr |
						(((uint64_t)ip->dst_addr) << 32);
					cms_process(cms, fk);
				}
			}
		}

		/* Macswap */
		svuint8_t data0 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[0]);
		svuint8_t data1 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[1]);
		svuint8_t data2 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[2]);
		svuint8_t data3 = svld1_u8(pg_8, (uint8_t const *)eth_hdr[3]);

		svuint8_t data0_swapped = svtbl_u8(data0, idx_map);
		svuint8_t data1_swapped = svtbl_u8(data1, idx_map);
		svuint8_t data2_swapped = svtbl_u8(data2, idx_map);
		svuint8_t data3_swapped = svtbl_u8(data3, idx_map);

		pkt[0]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		pkt[0]->ol_flags |= 0;
		pkt[0]->l2_len = l2_len;
		pkt[0]->l3_len = l3_len;
		pkt[1]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		pkt[1]->ol_flags |= 0;
		pkt[1]->l2_len = l2_len;
		pkt[1]->l3_len = l3_len;
		pkt[2]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		pkt[2]->ol_flags |= 0;
		pkt[2]->l2_len = l2_len;
		pkt[2]->l3_len = l3_len;
		pkt[3]->ol_flags &= IND_ATTACHED_MBUF | EXT_ATTACHED_MBUF;
		pkt[3]->ol_flags |= 0;
		pkt[3]->l2_len = l2_len;
		pkt[3]->l3_len = l3_len;

		uint64_t desc_values[8] = {
			pkt[0]->buf_iova + pkt[0]->data_off,
			cmd_type | ((uint64_t)pkt[0]->data_len),
			pkt[1]->buf_iova + pkt[1]->data_off,
			cmd_type | ((uint64_t)pkt[1]->data_len),
			pkt[2]->buf_iova + pkt[2]->data_off,
			cmd_type | ((uint64_t)pkt[2]->data_len),
			pkt[3]->buf_iova + pkt[3]->data_off,
			cmd_type | ((uint64_t)pkt[3]->data_len)
		};
		svuint64_t desc0_3 = svld1_u64(pg_64, desc_values);

		svst1_u8(pg_8, rte_pktmbuf_mtod(pkt[0], uint8_t *), data0_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(pkt[1], uint8_t *), data1_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(pkt[2], uint8_t *), data2_swapped);
		svst1_u8(pg_8, rte_pktmbuf_mtod(pkt[3], uint8_t *), data3_swapped);

		svst1_u64(svptrue_b64(), (uint64_t *)txdp, desc0_3);
	}

	/* do any last ones (scalar) */
	while (nb_pkts) {
		struct rte_ether_hdr *eh = rte_pktmbuf_mtod(*pkt, struct rte_ether_hdr *);

		/* CMS update */
		cms->pkt_count++;
		if (cms->pkt_count >= cms->nextUpdate) {
			if (likely(eh->ether_type ==
			           rte_cpu_to_be_16(RTE_ETHER_TYPE_IPV4))) {
				struct rte_ipv4_hdr *ip =
					(struct rte_ipv4_hdr *)(eh + 1);
				uint64_t fk = ip->src_addr |
					(((uint64_t)ip->dst_addr) << 32);
				cms_process(cms, fk);
			}
		}

		/* Scalar macswap */
		struct rte_ether_addr tmp;
		tmp = eh->d_addr;
		eh->d_addr = eh->s_addr;
		eh->s_addr = tmp;

		/* Descriptor write */
		eth_em_vtx1(txdp, *pkt, cmd_type);
		txdp++; pkt++; nb_pkts--;
	}
}

/* ============================================================
 * Ring Buffer SVE512 + NitroSketch CMS fused (E1000_DPDK_MODE == 13)
 * Fixed burst wrapper — same as eth_em_xmit_fixed_burst_vec_sve512()
 * but calls eth_em_vtx_fuse_macswap_nitrosketch() instead of eth_em_vtx().
 * ============================================================ */
static uint16_t
eth_em_xmit_fixed_burst_vec_sve512_nitrosketch(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts, cms_state_t *cms)
{
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	volatile union e1000_adv_tx_desc *txdp;
	struct em_vec_tx_entry *txep;
	uint16_t n, nb_commit, tx_id;
	uint64_t cmd_type = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP);
	uint64_t cmd_type_rs = (uint64_t)(E1000_ADVTXD_DTYP_DATA |
				E1000_ADVTXD_DCMD_IFCS | E1000_ADVTXD_DCMD_DEXT |
				E1000_TXD_CMD_EOP | E1000_TXD_CMD_RS);

	nb_pkts = RTE_MIN(nb_pkts, txq->tx_rs_thresh);

	if (txq->nb_tx_free < txq->tx_free_thresh) {
		#if DEFAULT_TX_FREE_THRESH >= 32
		eth_em_tx_free_bufs_sve512(txq);
		#endif
		#if DEFAULT_TX_FREE_THRESH == 16
		eth_em_tx_free_bufs_sve512_burst16(txq);
		#endif
		#if DEFAULT_TX_FREE_THRESH == 8
		eth_em_tx_free_bufs_sve512_burst8(txq);
		#endif
	}

	nb_commit = nb_pkts = (uint16_t)RTE_MIN(nb_pkts, txq->nb_tx_free);
	if (unlikely(nb_pkts == 0))
		return 0;

	tx_id = txq->tx_tail;
	txdp = &txq->tx_ring[tx_id];
	txep = (void *)txq->sw_ring;
	txep += tx_id;

	txq->nb_tx_free = (uint16_t)(txq->nb_tx_free - nb_pkts);

	n = (uint16_t)(txq->nb_tx_desc - tx_id);
	if (nb_commit >= n) {
		eth_em_tx_backlog_entry_sve512(txep, tx_pkts, n);

		eth_em_vtx_fuse_macswap_nitrosketch(txdp, tx_pkts,
			n - 1, cmd_type, cms);
		tx_pkts += (n - 1);
		txdp += (n - 1);

		/* Last descriptor in wrap-around needs RS bit */
		/* CMS update for this single packet */
		{
			struct rte_ether_hdr *eh = rte_pktmbuf_mtod(*tx_pkts,
				struct rte_ether_hdr *);
			cms->pkt_count++;
			if (cms->pkt_count >= cms->nextUpdate) {
				if (likely(eh->ether_type ==
				           rte_cpu_to_be_16(RTE_ETHER_TYPE_IPV4))) {
					struct rte_ipv4_hdr *ip =
						(struct rte_ipv4_hdr *)(eh + 1);
					uint64_t fk = ip->src_addr |
						(((uint64_t)ip->dst_addr) << 32);
					cms_process(cms, fk);
				}
			}
			/* Scalar macswap */
			struct rte_ether_addr tmp;
			tmp = eh->d_addr;
			eh->d_addr = eh->s_addr;
			eh->s_addr = tmp;
		}
		eth_em_vtx1(txdp, *tx_pkts++, cmd_type_rs);

		nb_commit = (uint16_t)(nb_commit - n);

		tx_id = 0;
		txq->tx_next_rs = (uint16_t)(txq->tx_rs_thresh - 1);

		txdp = txq->tx_ring;
		txep = (void *)txq->sw_ring;
	}

	eth_em_tx_backlog_entry_sve512(txep, tx_pkts, nb_commit);

	eth_em_vtx_fuse_macswap_nitrosketch(txdp, tx_pkts,
		nb_commit, cmd_type, cms);

	tx_id = (uint16_t)(tx_id + nb_commit);
	if (tx_id > txq->tx_next_rs) {
		txq->tx_ring[txq->tx_next_rs].read.cmd_type_len |=
			rte_cpu_to_le_32(E1000_TXD_CMD_RS);
		txq->tx_next_rs = (uint16_t)(txq->tx_next_rs + txq->tx_rs_thresh);
	}

	txq->tx_tail = tx_id;

	rte_wmb();

	E1000_PCI_REG_WRITE_RELAXED(txq->tdt_reg_addr, txq->tx_tail);

	return nb_pkts;
}

/* Public wrapper for Ring Buffer + NitroSketch CMS fused */
uint16_t
eth_em_xmit_pkts_vec_sve512_nitrosketch(void *tx_queue,
		struct rte_mbuf **tx_pkts, uint16_t nb_pkts, void *cms_arg)
{
	uint16_t nb_tx = 0;
	struct em_tx_queue *txq = (struct em_tx_queue *)tx_queue;
	cms_state_t *cms = (cms_state_t *)cms_arg;

	while (nb_pkts) {
		uint16_t ret, num;

		num = (uint16_t)RTE_MIN(nb_pkts, txq->tx_rs_thresh);
		ret = eth_em_xmit_fixed_burst_vec_sve512_nitrosketch(
				tx_queue, &tx_pkts[nb_tx], num, cms);
		nb_tx += ret;
		nb_pkts -= ret;
		if (ret < num)
			break;
	}

	return nb_tx;
}
#endif /* E1000_DPDK_MODE == 13 */
