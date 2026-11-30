/**
 * @file co_app.h
 * @brief Glue between the CANopen stack and the drive: object dictionary,
 *        PDO defaults, EMCY generation, comms supervision.
 *
 * Runs in task_canopen. Hardware-independent; the platform callbacks below
 * are implemented by main.c on the target and by the unit tests on the PC.
 */
#ifndef CO_APP_H
#define CO_APP_H

#include "co_core.h"
#include "drive.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void (*send)(const co_frame_t *f);
    void (*enter_bootloader)(void);   /**< 0x1F51 sub1 = 0 (stop program). */
    void (*reset_node)(void);         /**< NMT reset node. */
    void (*request_save)(void);       /**< 0x1010 "save". */
    void (*request_restore)(void);    /**< 0x1011 "load". */
} co_app_platform_t;

/** Extra measurements shown in 0x2030. */
typedef struct {
    float vbus;
    float temp_c;
    float id;
    float iq;
    float i2t_percent;
    float cpu_load_percent;
    uint32_t active_faults;
    uint8_t cal_status;
    uint8_t cal_error;
} co_app_meas_t;

/** Initialise the OD and the node; sends boot-up. */
void co_app_init(drive_params_t *params, const co_app_platform_t *plat, uint32_t now_ms);

/** Update status objects (call before handling frames / SYNC). */
void co_app_update_status(const drive_status_t *st, const co_app_meas_t *meas);

/** Handle a received frame. */
void co_app_rx(const co_frame_t *f, uint32_t now_ms);

/** Timed services and EMCY. Call every millisecond. */
void co_app_process(uint32_t now_ms);

/** Latest master command. */
void co_app_get_cmd(drive_cmd_t *cmd);

/**
 * Communication supervision: false if the consumer heartbeat was lost, or in
 * a cyclic synchronous mode the SYNC stopped while operational.
 */
bool co_app_comm_ok(uint32_t now_ms);

/** True (once) when a 0x20xx parameter was written and must be applied. */
bool co_app_take_params_dirty(void);

/** Access to the node (tests, diagnostics). */
co_node_t *co_app_node(void);

/** Program software identification (0x1F56): CRC of the running image. */
void co_app_set_sw_id(uint32_t crc);

#ifdef __cplusplus
}
#endif

#endif /* CO_APP_H */
