/**
 * @file co_od.h
 * @brief CANopen object dictionary: entry descriptors and lookup.
 *
 * The OD is a sorted, constant array of entries. Each entry points at the
 * variable that holds its value, so PDO and SDO access are plain memory
 * copies. Optional hooks validate writes or stream domain data (firmware).
 */
#ifndef CO_OD_H
#define CO_OD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CiA 301 data types (subset). */
typedef enum {
    CO_T_BOOL = 0x01,
    CO_T_I8 = 0x02,
    CO_T_I16 = 0x03,
    CO_T_I32 = 0x04,
    CO_T_U8 = 0x05,
    CO_T_U16 = 0x06,
    CO_T_U32 = 0x07,
    CO_T_F32 = 0x08,
    CO_T_VSTRING = 0x09,
    CO_T_DOMAIN = 0x0F,
} co_type_t;

/* Access and attribute flags. */
#define CO_ACC_R      0x01U   /**< Readable. */
#define CO_ACC_W      0x02U   /**< Writable. */
#define CO_ACC_RO     CO_ACC_R
#define CO_ACC_WO     CO_ACC_W
#define CO_ACC_RW     (CO_ACC_R | CO_ACC_W)
#define CO_ATTR_RPDO  0x10U   /**< Mappable into an RPDO. */
#define CO_ATTR_TPDO  0x20U   /**< Mappable into a TPDO. */
#define CO_ATTR_PDO   (CO_ATTR_RPDO | CO_ATTR_TPDO)
#define CO_ATTR_PREOP 0x40U   /**< Writable only in pre-operational. */

/* SDO abort codes (CiA 301 table 22). */
#define CO_SDO_OK                 0x00000000UL
#define CO_SDO_ABORT_TOGGLE       0x05030000UL
#define CO_SDO_ABORT_TIMEOUT      0x05040000UL
#define CO_SDO_ABORT_CMD          0x05040001UL
#define CO_SDO_ABORT_OUT_OF_MEM   0x05040005UL
#define CO_SDO_ABORT_UNSUPPORTED  0x06010000UL
#define CO_SDO_ABORT_WRITE_ONLY   0x06010001UL
#define CO_SDO_ABORT_READ_ONLY    0x06010002UL
#define CO_SDO_ABORT_NO_OBJECT    0x06020000UL
#define CO_SDO_ABORT_NO_MAP       0x06040041UL
#define CO_SDO_ABORT_MAP_LEN      0x06040042UL
#define CO_SDO_ABORT_PARAM_INCOMP 0x06040043UL
#define CO_SDO_ABORT_HW           0x06060000UL
#define CO_SDO_ABORT_TYPE_LEN     0x06070010UL
#define CO_SDO_ABORT_LEN_HIGH     0x06070012UL
#define CO_SDO_ABORT_LEN_LOW      0x06070013UL
#define CO_SDO_ABORT_NO_SUB       0x06090011UL
#define CO_SDO_ABORT_VALUE        0x06090030UL
#define CO_SDO_ABORT_VALUE_HIGH   0x06090031UL
#define CO_SDO_ABORT_VALUE_LOW    0x06090032UL
#define CO_SDO_ABORT_GENERAL      0x08000000UL
#define CO_SDO_ABORT_STORE        0x08000020UL
#define CO_SDO_ABORT_LOCAL_CTRL   0x08000021UL
#define CO_SDO_ABORT_STATE        0x08000022UL

struct co_od_entry;

/**
 * Write hook: called with the new value before it is committed.
 * Return CO_SDO_OK to let the stack copy the value into data, or an abort
 * code to reject it. The hook may also store the value itself and return
 * CO_SDO_OK; the copy is then harmless.
 */
typedef uint32_t (*co_write_fn)(const struct co_od_entry *e, const void *val, size_t len);

/**
 * Domain write hook (streamed, e.g. firmware download to 0x1F50).
 * @param offset Byte offset of this chunk.
 * @param total  Total size announced by the client (0 if unknown).
 * @param last   True for the final chunk.
 */
typedef uint32_t (*co_domain_fn)(const struct co_od_entry *e, uint32_t offset,
                                 const uint8_t *data, size_t len, uint32_t total, bool last);

/** Read hook: refresh *data before an SDO upload or TPDO build. */
typedef void (*co_read_fn)(const struct co_od_entry *e);

typedef struct co_od_entry {
    uint16_t index;
    uint8_t  sub;
    uint8_t  type;      /**< co_type_t. */
    uint8_t  flags;     /**< CO_ACC_* | CO_ATTR_*. */
    uint16_t size;      /**< Size in bytes (max size for strings). */
    void    *data;
    co_write_fn  on_write;
    co_domain_fn on_domain;
    co_read_fn   on_read;
} co_od_entry_t;

typedef struct {
    const co_od_entry_t *entries;   /**< Sorted by (index, sub). */
    uint16_t count;
} co_od_t;

/** Look up an entry. Sets *abort to NO_OBJECT or NO_SUB when not found. */
const co_od_entry_t *co_od_find(const co_od_t *od, uint16_t index, uint8_t sub,
                                uint32_t *abort);

/** Check that the OD is sorted and has no duplicates (debug/self-test). */
bool co_od_check(const co_od_t *od);

/** Write a value with all checks (size, access, hook). Used by SDO and RPDO. */
uint32_t co_od_write(const co_od_entry_t *e, const void *val, size_t len);

/** Current length of an entry's value (strings: strlen). */
size_t co_od_length(const co_od_entry_t *e);

/* Helper macros for building an OD table. */
#define CO_ENTRY(idx, sb, typ, flg, var) \
    { (idx), (sb), (typ), (flg), (uint16_t)sizeof(var), (void *)&(var), NULL, NULL, NULL }
#define CO_ENTRY_W(idx, sb, typ, flg, var, wfn) \
    { (idx), (sb), (typ), (flg), (uint16_t)sizeof(var), (void *)&(var), (wfn), NULL, NULL }
#define CO_ENTRY_RW(idx, sb, typ, flg, var, wfn, rfn) \
    { (idx), (sb), (typ), (flg), (uint16_t)sizeof(var), (void *)&(var), (wfn), NULL, (rfn) }
#define CO_ENTRY_DOMAIN(idx, sb, flg, dfn) \
    { (idx), (sb), CO_T_DOMAIN, (flg), 0U, NULL, NULL, (dfn), NULL }

#ifdef __cplusplus
}
#endif

#endif /* CO_OD_H */
