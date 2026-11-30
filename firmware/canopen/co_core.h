/**
 * @file co_core.h
 * @brief Compact CANopen (CiA 301) slave: NMT, heartbeat producer/consumer,
 *        SDO server (expedited + segmented), SYNC, PDOs with dynamic mapping,
 *        EMCY.
 *
 * Hardware-independent. The application provides a frame-send callback and
 * feeds received frames to co_rx(); co_process() runs timed services.
 * Frames are classic 8-byte CANopen frames, which the FDCAN peripheral can
 * send with or without bit-rate switching; this keeps the drive compatible
 * with classic CANopen masters such as the Beckhoff EL6751.
 */
#ifndef CO_CORE_H
#define CO_CORE_H

#include "co_od.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CO_NUM_RPDO
#define CO_NUM_RPDO 4U
#endif
#ifndef CO_NUM_TPDO
#define CO_NUM_TPDO 4U
#endif
#define CO_PDO_MAX_MAP 8U
#define CO_SDO_BUF_SIZE 64U
#define CO_SDO_TIMEOUT_MS 1000U

/* Function codes / COB-ID bases. */
#define CO_COB_NMT       0x000U
#define CO_COB_SYNC      0x080U
#define CO_COB_EMCY      0x080U
#define CO_COB_TPDO1     0x180U
#define CO_COB_RPDO1     0x200U
#define CO_COB_SDO_TX    0x580U
#define CO_COB_SDO_RX    0x600U
#define CO_COB_HEARTBEAT 0x700U

#define CO_COBID_INVALID (1UL << 31)

typedef struct {
    uint32_t id;       /**< 11-bit identifier. */
    uint8_t len;       /**< 0..8. */
    uint8_t data[8];
} co_frame_t;

typedef enum {
    CO_NMT_INITIALISING = 0x00,
    CO_NMT_STOPPED = 0x04,
    CO_NMT_OPERATIONAL = 0x05,
    CO_NMT_PRE_OPERATIONAL = 0x7F,
} co_nmt_state_t;

typedef enum {
    CO_NMT_CMD_START = 0x01,
    CO_NMT_CMD_STOP = 0x02,
    CO_NMT_CMD_PREOP = 0x80,
    CO_NMT_CMD_RESET_NODE = 0x81,
    CO_NMT_CMD_RESET_COMM = 0x82,
} co_nmt_cmd_t;

/** PDO communication + mapping parameters (referenced from the OD). */
typedef struct {
    uint32_t cob_id;          /**< sub1 */
    uint8_t  trans_type;      /**< sub2 */
    uint16_t inhibit_100us;   /**< sub3 (TPDO only) */
    uint16_t event_timer_ms;  /**< sub5 */
    uint8_t  n_map;           /**< mapping sub0 */
    uint32_t map[CO_PDO_MAX_MAP];
    /* runtime */
    const co_od_entry_t *map_entry[CO_PDO_MAX_MAP];
    uint8_t  len;             /**< Payload length after resolving the mapping. */
    bool     valid;
    uint8_t  sync_count;
    uint32_t last_tx_ms;
    bool     event_pending;
    bool     rx_new;
    uint8_t  rx_buf[8];
} co_pdo_t;

typedef enum {
    SDO_IDLE = 0,
    SDO_DOWNLOAD_SEG,
    SDO_UPLOAD_SEG,
} co_sdo_state_t;

typedef struct {
    co_sdo_state_t state;
    const co_od_entry_t *entry;
    uint16_t index;
    uint8_t sub;
    uint8_t toggle;
    uint32_t size;          /**< Announced/total size. */
    uint32_t offset;        /**< Bytes transferred so far. */
    uint32_t last_ms;
    uint8_t buf[CO_SDO_BUF_SIZE];
} co_sdo_t;

struct co_node;

typedef struct {
    void (*send)(void *ctx, const co_frame_t *f);
    void (*on_nmt)(void *ctx, co_nmt_cmd_t cmd);           /**< reset node/comm, state changes */
    void (*on_sync)(void *ctx);                             /**< after RPDOs are applied */
    void (*on_rpdo)(void *ctx, uint8_t pdo);                /**< an RPDO was applied */
    void (*on_hb_timeout)(void *ctx, uint8_t node_id);      /**< consumer heartbeat lost */
    void *ctx;
} co_callbacks_t;

typedef struct co_node {
    uint8_t node_id;
    co_nmt_state_t nmt;
    const co_od_t *od;
    co_callbacks_t cb;

    /* Communication objects referenced by the OD. */
    uint32_t device_type;      /**< 0x1000 */
    uint8_t  error_register;   /**< 0x1001 */
    uint32_t sync_cob_id;      /**< 0x1005 */
    uint16_t hb_producer_ms;   /**< 0x1017 */
    uint32_t hb_consumer;      /**< 0x1016 sub1: node << 16 | time_ms */
    co_pdo_t rpdo[CO_NUM_RPDO];
    co_pdo_t tpdo[CO_NUM_TPDO];

    /* runtime */
    co_sdo_t sdo;
    uint32_t last_hb_tx_ms;
    uint32_t last_hb_rx_ms;
    bool hb_consumer_active;
    bool hb_timeout_reported;
    uint32_t last_sync_ms;
    uint32_t sync_count;
    uint32_t now_ms;
} co_node_t;

/** Initialise the node (call before co_start). PDO defaults must be set after. */
void co_init(co_node_t *co, uint8_t node_id, const co_od_t *od, const co_callbacks_t *cb);

/** Resolve all PDO mappings; returns false if any mapping is invalid. */
bool co_pdo_resolve_all(co_node_t *co);

/** Send the boot-up message and enter pre-operational. */
void co_start(co_node_t *co, uint32_t now_ms);

/** Handle one received frame. */
void co_rx(co_node_t *co, const co_frame_t *f, uint32_t now_ms);

/** Timed services: heartbeat, event PDOs, SDO and consumer timeouts. */
void co_process(co_node_t *co, uint32_t now_ms);

/** Send an EMCY (error code 0 = error reset / no error). */
void co_emcy(co_node_t *co, uint16_t code, uint8_t err_reg, const uint8_t msef[5]);

/** Mark an event-driven TPDO for transmission. */
void co_tpdo_trigger(co_node_t *co, uint8_t n);

/** Milliseconds since the last SYNC (UINT32_MAX if none received). */
uint32_t co_ms_since_sync(const co_node_t *co, uint32_t now_ms);

/** Set the NMT state locally (e.g. "start remote node" by itself). */
void co_set_nmt(co_node_t *co, co_nmt_state_t st);

/**
 * OD write hooks for PDO parameter objects. Use these in the application OD
 * for 0x1400-0x15FF/0x1800-0x19FF (sub1) and 0x1600-0x17FF/0x1A00-0x1BFF
 * (sub0) so mappings are validated and re-resolved.
 */
uint32_t co_hook_pdo_cobid(const co_od_entry_t *e, const void *val, size_t len);
uint32_t co_hook_pdo_map_count(const co_od_entry_t *e, const void *val, size_t len);
uint32_t co_hook_pdo_map_entry(const co_od_entry_t *e, const void *val, size_t len);

/** The node instance used by the PDO hooks (set by co_init). */
extern co_node_t *co_active_node;

#ifdef __cplusplus
}
#endif

#endif /* CO_CORE_H */
