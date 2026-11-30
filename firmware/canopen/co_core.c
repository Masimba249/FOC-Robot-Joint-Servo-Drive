/**
 * @file co_core.c
 * @brief CANopen slave services: NMT, heartbeat, SDO, SYNC, PDO, EMCY.
 */
#include "co_core.h"

#include <string.h>

co_node_t *co_active_node = NULL;

/* ------------------------------------------------------------------------ */
/* helpers                                                                  */
/* ------------------------------------------------------------------------ */

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static void send(co_node_t *co, uint32_t id, const uint8_t *data, uint8_t len)
{
    co_frame_t f;
    f.id = id;
    f.len = len;
    memset(f.data, 0, sizeof(f.data));
    if (len > 0U) {
        memcpy(f.data, data, len);
    }
    if (co->cb.send != NULL) {
        co->cb.send(co->cb.ctx, &f);
    }
}

static bool sdo_allowed(const co_node_t *co)
{
    return (co->nmt == CO_NMT_PRE_OPERATIONAL) || (co->nmt == CO_NMT_OPERATIONAL);
}

/* ------------------------------------------------------------------------ */
/* PDO mapping                                                              */
/* ------------------------------------------------------------------------ */

static bool pdo_resolve(co_node_t *co, co_pdo_t *p, bool is_tx)
{
    uint32_t bits = 0U;
    p->valid = false;
    p->len = 0U;
    if (p->n_map > CO_PDO_MAX_MAP) {
        return false;
    }
    for (uint8_t i = 0U; i < p->n_map; i++) {
        const uint16_t idx = (uint16_t)(p->map[i] >> 16);
        const uint8_t sub = (uint8_t)(p->map[i] >> 8);
        const uint8_t nbits = (uint8_t)p->map[i];
        const co_od_entry_t *e = co_od_find(co->od, idx, sub, NULL);
        const uint8_t need = is_tx ? CO_ATTR_TPDO : CO_ATTR_RPDO;
        if ((e == NULL) || ((e->flags & need) == 0U) || ((uint32_t)nbits != ((uint32_t)e->size * 8U))) {
            return false;
        }
        p->map_entry[i] = e;
        bits += nbits;
    }
    if (bits > 64U) {
        return false;
    }
    p->len = (uint8_t)(bits / 8U);
    p->valid = (p->cob_id & CO_COBID_INVALID) == 0U;
    return true;
}

bool co_pdo_resolve_all(co_node_t *co)
{
    bool ok = true;
    for (uint8_t i = 0U; i < CO_NUM_RPDO; i++) {
        ok = pdo_resolve(co, &co->rpdo[i], false) && ok;
    }
    for (uint8_t i = 0U; i < CO_NUM_TPDO; i++) {
        ok = pdo_resolve(co, &co->tpdo[i], true) && ok;
    }
    return ok;
}

static co_pdo_t *pdo_from_index(co_node_t *co, uint16_t index, bool *is_tx)
{
    const uint16_t base = (uint16_t)(index & 0xFE00U);   /* 0x1400, 0x1600, 0x1800, 0x1A00 */
    const uint16_t n = (uint16_t)(index & 0x01FFU);
    if ((base == 0x1400U) || (base == 0x1600U)) {
        *is_tx = false;
        return (n < CO_NUM_RPDO) ? &co->rpdo[n] : NULL;
    }
    if ((base == 0x1800U) || (base == 0x1A00U)) {
        *is_tx = true;
        return (n < CO_NUM_TPDO) ? &co->tpdo[n] : NULL;
    }
    return NULL;
}

uint32_t co_hook_pdo_cobid(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)len;
    co_node_t *co = co_active_node;
    bool is_tx = false;
    co_pdo_t *p = (co != NULL) ? pdo_from_index(co, e->index, &is_tx) : NULL;
    if (p == NULL) {
        return CO_SDO_ABORT_GENERAL;
    }
    uint32_t v;
    memcpy(&v, val, sizeof(v));
    if ((v & 0x3FFFF800UL) != 0U) {     /* extended / reserved bits */
        return CO_SDO_ABORT_VALUE;
    }
    p->cob_id = v;
    (void)pdo_resolve(co, p, is_tx);
    return CO_SDO_OK;
}

uint32_t co_hook_pdo_map_count(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)len;
    co_node_t *co = co_active_node;
    bool is_tx = false;
    co_pdo_t *p = (co != NULL) ? pdo_from_index(co, e->index, &is_tx) : NULL;
    if (p == NULL) {
        return CO_SDO_ABORT_GENERAL;
    }
    const uint8_t n = *(const uint8_t *)val;
    if (n > CO_PDO_MAX_MAP) {
        return CO_SDO_ABORT_MAP_LEN;
    }
    const uint8_t old = p->n_map;
    p->n_map = n;
    if (!pdo_resolve(co, p, is_tx)) {
        p->n_map = old;
        (void)pdo_resolve(co, p, is_tx);
        return CO_SDO_ABORT_NO_MAP;
    }
    return CO_SDO_OK;
}

uint32_t co_hook_pdo_map_entry(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)val;
    (void)len;
    co_node_t *co = co_active_node;
    bool is_tx = false;
    co_pdo_t *p = (co != NULL) ? pdo_from_index(co, e->index, &is_tx) : NULL;
    if (p == NULL) {
        return CO_SDO_ABORT_GENERAL;
    }
    /* CiA 301: mapping entries may only change while sub0 is zero. */
    return (p->n_map == 0U) ? CO_SDO_OK : CO_SDO_ABORT_PARAM_INCOMP;
}

static void tpdo_send(co_node_t *co, co_pdo_t *p)
{
    uint8_t buf[8];
    uint8_t off = 0U;
    for (uint8_t i = 0U; i < p->n_map; i++) {
        const co_od_entry_t *e = p->map_entry[i];
        if (e->on_read != NULL) {
            e->on_read(e);
        }
        memcpy(&buf[off], e->data, e->size);
        off = (uint8_t)(off + e->size);
    }
    send(co, p->cob_id & 0x7FFU, buf, p->len);
    p->last_tx_ms = co->now_ms;
    p->event_pending = false;
}

static void rpdo_apply(co_node_t *co, uint8_t n)
{
    co_pdo_t *p = &co->rpdo[n];
    uint8_t off = 0U;
    for (uint8_t i = 0U; i < p->n_map; i++) {
        const co_od_entry_t *e = p->map_entry[i];
        (void)co_od_write(e, &p->rx_buf[off], e->size);
        off = (uint8_t)(off + e->size);
    }
    p->rx_new = false;
    if (co->cb.on_rpdo != NULL) {
        co->cb.on_rpdo(co->cb.ctx, n);
    }
}

static void handle_rpdo(co_node_t *co, uint8_t n, const co_frame_t *f)
{
    co_pdo_t *p = &co->rpdo[n];
    if (f->len < p->len) {
        static const uint8_t msef[5] = { 0U, 0U, 0U, 0U, 0U };
        co_emcy(co, 0x8210U, (uint8_t)(co->error_register | 0x10U), msef); /* PDO length error */
        return;
    }
    memcpy(p->rx_buf, f->data, p->len);
    if (p->trans_type <= 240U) {
        p->rx_new = true;                 /* applied at the next SYNC */
    } else {
        rpdo_apply(co, n);                /* event-driven */
    }
}

/* ------------------------------------------------------------------------ */
/* SDO server                                                               */
/* ------------------------------------------------------------------------ */

static void sdo_send(co_node_t *co, const uint8_t d[8])
{
    send(co, CO_COB_SDO_TX + co->node_id, d, 8U);
}

static void sdo_abort(co_node_t *co, uint16_t idx, uint8_t sub, uint32_t code)
{
    uint8_t d[8];
    d[0] = 0x80U;
    wr16(&d[1], idx);
    d[3] = sub;
    wr32(&d[4], code);
    sdo_send(co, d);
    co->sdo.state = SDO_IDLE;
}

static void sdo_reply_hdr(uint8_t d[8], uint8_t cmd, uint16_t idx, uint8_t sub)
{
    memset(d, 0, 8U);
    d[0] = cmd;
    wr16(&d[1], idx);
    d[3] = sub;
}

static uint32_t check_write_access(const co_node_t *co, const co_od_entry_t *e)
{
    if ((e->flags & CO_ACC_W) == 0U) {
        return CO_SDO_ABORT_READ_ONLY;
    }
    if (((e->flags & CO_ATTR_PREOP) != 0U) && (co->nmt != CO_NMT_PRE_OPERATIONAL)) {
        return CO_SDO_ABORT_STATE;
    }
    return CO_SDO_OK;
}

static void sdo_init_download(co_node_t *co, const uint8_t *d)
{
    co_sdo_t *s = &co->sdo;
    const uint16_t idx = rd16(&d[1]);
    const uint8_t sub = d[3];
    uint32_t rc = CO_SDO_OK;
    const co_od_entry_t *e = co_od_find(co->od, idx, sub, &rc);
    if (e == NULL) {
        sdo_abort(co, idx, sub, rc);
        return;
    }
    rc = check_write_access(co, e);
    if (rc != CO_SDO_OK) {
        sdo_abort(co, idx, sub, rc);
        return;
    }

    const bool expedited = (d[0] & 0x02U) != 0U;
    const bool size_ind = (d[0] & 0x01U) != 0U;
    const uint8_t n = (uint8_t)((d[0] >> 2) & 0x03U);

    if (expedited) {
        size_t len = size_ind ? (size_t)(4U - n) : (size_t)4U;
        if (!size_ind && (e->type != (uint8_t)CO_T_DOMAIN) && (e->size < 4U)) {
            len = e->size;
        }
        if (e->type == (uint8_t)CO_T_DOMAIN) {
            rc = (e->on_domain != NULL) ? e->on_domain(e, 0U, &d[4], len, (uint32_t)len, true)
                                        : CO_SDO_ABORT_UNSUPPORTED;
        } else {
            rc = co_od_write(e, &d[4], len);
        }
        if (rc != CO_SDO_OK) {
            sdo_abort(co, idx, sub, rc);
            return;
        }
    } else {
        const uint32_t size = size_ind ? rd32(&d[4]) : 0U;
        if (e->type != (uint8_t)CO_T_DOMAIN) {
            if (size > CO_SDO_BUF_SIZE) {
                sdo_abort(co, idx, sub, CO_SDO_ABORT_OUT_OF_MEM);
                return;
            }
            if ((e->type != (uint8_t)CO_T_VSTRING) && size_ind && (size != e->size)) {
                sdo_abort(co, idx, sub, (size > e->size) ? CO_SDO_ABORT_LEN_HIGH : CO_SDO_ABORT_LEN_LOW);
                return;
            }
        } else if (e->on_domain == NULL) {
            sdo_abort(co, idx, sub, CO_SDO_ABORT_UNSUPPORTED);
            return;
        } else {
            /* streamed */
        }
        s->state = SDO_DOWNLOAD_SEG;
        s->entry = e;
        s->index = idx;
        s->sub = sub;
        s->toggle = 0U;
        s->size = size;
        s->offset = 0U;
    }

    uint8_t r[8];
    sdo_reply_hdr(r, 0x60U, idx, sub);
    sdo_send(co, r);
}

static void sdo_download_segment(co_node_t *co, const uint8_t *d)
{
    co_sdo_t *s = &co->sdo;
    const uint8_t t = (uint8_t)((d[0] >> 4) & 0x01U);
    const uint8_t n = (uint8_t)((d[0] >> 1) & 0x07U);
    const bool last = (d[0] & 0x01U) != 0U;
    const uint32_t nbytes = 7U - (uint32_t)n;

    if (t != s->toggle) {
        sdo_abort(co, s->index, s->sub, CO_SDO_ABORT_TOGGLE);
        return;
    }

    const co_od_entry_t *e = s->entry;
    uint32_t rc = CO_SDO_OK;
    if (e->type == (uint8_t)CO_T_DOMAIN) {
        rc = e->on_domain(e, s->offset, &d[1], nbytes, s->size, last);
        s->offset += nbytes;
    } else {
        if ((s->offset + nbytes) > CO_SDO_BUF_SIZE) {
            sdo_abort(co, s->index, s->sub, CO_SDO_ABORT_OUT_OF_MEM);
            return;
        }
        memcpy(&s->buf[s->offset], &d[1], nbytes);
        s->offset += nbytes;
        if (last) {
            if ((s->size != 0U) && (s->offset != s->size)) {
                rc = CO_SDO_ABORT_TYPE_LEN;
            } else {
                rc = co_od_write(e, s->buf, s->offset);
            }
        }
    }
    if (rc != CO_SDO_OK) {
        sdo_abort(co, s->index, s->sub, rc);
        return;
    }

    uint8_t r[8];
    memset(r, 0, sizeof(r));
    r[0] = (uint8_t)(0x20U | (uint8_t)(t << 4));
    sdo_send(co, r);
    s->toggle ^= 1U;
    if (last) {
        s->state = SDO_IDLE;
    }
}

static void sdo_init_upload(co_node_t *co, const uint8_t *d)
{
    co_sdo_t *s = &co->sdo;
    const uint16_t idx = rd16(&d[1]);
    const uint8_t sub = d[3];
    uint32_t rc = CO_SDO_OK;
    const co_od_entry_t *e = co_od_find(co->od, idx, sub, &rc);
    if (e == NULL) {
        sdo_abort(co, idx, sub, rc);
        return;
    }
    if ((e->flags & CO_ACC_R) == 0U) {
        sdo_abort(co, idx, sub, CO_SDO_ABORT_WRITE_ONLY);
        return;
    }
    if ((e->type == (uint8_t)CO_T_DOMAIN) || (e->data == NULL)) {
        sdo_abort(co, idx, sub, CO_SDO_ABORT_UNSUPPORTED);
        return;
    }
    if (e->on_read != NULL) {
        e->on_read(e);
    }
    const size_t len = co_od_length(e);
    uint8_t r[8];

    if ((len > 0U) && (len <= 4U)) {
        sdo_reply_hdr(r, (uint8_t)(0x43U | (uint8_t)((4U - len) << 2)), idx, sub);
        memcpy(&r[4], e->data, len);
        sdo_send(co, r);
        return;
    }
    if (len > CO_SDO_BUF_SIZE) {
        sdo_abort(co, idx, sub, CO_SDO_ABORT_OUT_OF_MEM);
        return;
    }
    memcpy(s->buf, e->data, len);
    s->state = SDO_UPLOAD_SEG;
    s->entry = e;
    s->index = idx;
    s->sub = sub;
    s->toggle = 0U;
    s->size = (uint32_t)len;
    s->offset = 0U;
    sdo_reply_hdr(r, 0x41U, idx, sub);
    wr32(&r[4], (uint32_t)len);
    sdo_send(co, r);
}

static void sdo_upload_segment(co_node_t *co, const uint8_t *d)
{
    co_sdo_t *s = &co->sdo;
    const uint8_t t = (uint8_t)((d[0] >> 4) & 0x01U);
    if (t != s->toggle) {
        sdo_abort(co, s->index, s->sub, CO_SDO_ABORT_TOGGLE);
        return;
    }
    uint32_t n = s->size - s->offset;
    if (n > 7U) {
        n = 7U;
    }
    const bool last = (s->offset + n) >= s->size;
    uint8_t r[8];
    memset(r, 0, sizeof(r));
    r[0] = (uint8_t)((uint8_t)(t << 4) | (uint8_t)((7U - n) << 1) | (last ? 1U : 0U));
    memcpy(&r[1], &s->buf[s->offset], n);
    sdo_send(co, r);
    s->offset += n;
    s->toggle ^= 1U;
    if (last) {
        s->state = SDO_IDLE;
    }
}

static void sdo_rx(co_node_t *co, const co_frame_t *f)
{
    if (!sdo_allowed(co) || (f->len != 8U)) {
        return;
    }
    const uint8_t *d = f->data;
    const uint8_t ccs = (uint8_t)(d[0] >> 5);
    co->sdo.last_ms = co->now_ms;

    switch (ccs) {
    case 1U:
        co->sdo.state = SDO_IDLE;
        sdo_init_download(co, d);
        break;
    case 2U:
        co->sdo.state = SDO_IDLE;
        sdo_init_upload(co, d);
        break;
    case 0U:
        if (co->sdo.state == SDO_DOWNLOAD_SEG) {
            sdo_download_segment(co, d);
        } else {
            sdo_abort(co, co->sdo.index, co->sdo.sub, CO_SDO_ABORT_CMD);
        }
        break;
    case 3U:
        if (co->sdo.state == SDO_UPLOAD_SEG) {
            sdo_upload_segment(co, d);
        } else {
            sdo_abort(co, co->sdo.index, co->sdo.sub, CO_SDO_ABORT_CMD);
        }
        break;
    case 4U:                                   /* abort from client */
        co->sdo.state = SDO_IDLE;
        break;
    default:                                   /* block transfer not supported */
        sdo_abort(co, rd16(&d[1]), d[3], CO_SDO_ABORT_CMD);
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* NMT / heartbeat / SYNC                                                   */
/* ------------------------------------------------------------------------ */

void co_set_nmt(co_node_t *co, co_nmt_state_t st)
{
    co->nmt = st;
    if (st != CO_NMT_OPERATIONAL) {
        for (uint8_t i = 0U; i < CO_NUM_RPDO; i++) {
            co->rpdo[i].rx_new = false;
        }
    }
}

static void send_heartbeat(co_node_t *co)
{
    const uint8_t st = (uint8_t)co->nmt;
    send(co, CO_COB_HEARTBEAT + co->node_id, &st, 1U);
    co->last_hb_tx_ms = co->now_ms;
}

static void nmt_rx(co_node_t *co, const co_frame_t *f)
{
    if (f->len < 2U) {
        return;
    }
    const uint8_t cs = f->data[0];
    const uint8_t node = f->data[1];
    if ((node != 0U) && (node != co->node_id)) {
        return;
    }
    switch (cs) {
    case CO_NMT_CMD_START: co_set_nmt(co, CO_NMT_OPERATIONAL); break;
    case CO_NMT_CMD_STOP:  co_set_nmt(co, CO_NMT_STOPPED); break;
    case CO_NMT_CMD_PREOP: co_set_nmt(co, CO_NMT_PRE_OPERATIONAL); break;
    case CO_NMT_CMD_RESET_NODE:
    case CO_NMT_CMD_RESET_COMM:
        break;
    default:
        return;
    }
    if (co->cb.on_nmt != NULL) {
        co->cb.on_nmt(co->cb.ctx, (co_nmt_cmd_t)cs);
    }
    if ((cs == (uint8_t)CO_NMT_CMD_RESET_COMM) || (cs == (uint8_t)CO_NMT_CMD_RESET_NODE)) {
        /* The application re-initialises; by default restart communication. */
        co->sdo.state = SDO_IDLE;
        co->nmt = CO_NMT_INITIALISING;
        co_start(co, co->now_ms);
    }
}

static void sync_rx(co_node_t *co)
{
    co->last_sync_ms = co->now_ms;
    co->sync_count++;
    if (co->nmt != CO_NMT_OPERATIONAL) {
        return;
    }
    for (uint8_t i = 0U; i < CO_NUM_RPDO; i++) {
        if (co->rpdo[i].valid && co->rpdo[i].rx_new) {
            rpdo_apply(co, i);
        }
    }
    if (co->cb.on_sync != NULL) {
        co->cb.on_sync(co->cb.ctx);
    }
    for (uint8_t i = 0U; i < CO_NUM_TPDO; i++) {
        co_pdo_t *p = &co->tpdo[i];
        if (!p->valid || (p->trans_type > 240U)) {
            continue;
        }
        const uint8_t every = (p->trans_type == 0U) ? 1U : p->trans_type;
        p->sync_count++;
        if (p->sync_count >= every) {
            p->sync_count = 0U;
            tpdo_send(co, p);
        }
    }
}

static void heartbeat_rx(co_node_t *co, uint8_t node)
{
    const uint8_t watched = (uint8_t)(co->hb_consumer >> 16);
    const uint16_t time_ms = (uint16_t)co->hb_consumer;
    if ((time_ms != 0U) && (watched == node)) {
        co->hb_consumer_active = true;
        co->hb_timeout_reported = false;
        co->last_hb_rx_ms = co->now_ms;
    }
}

/* ------------------------------------------------------------------------ */
/* public API                                                               */
/* ------------------------------------------------------------------------ */

void co_init(co_node_t *co, uint8_t node_id, const co_od_t *od, const co_callbacks_t *cb)
{
    memset(co, 0, sizeof(*co));
    co->node_id = node_id;
    co->od = od;
    co->cb = *cb;
    co->nmt = CO_NMT_INITIALISING;
    co->sync_cob_id = CO_COB_SYNC;
    co->last_sync_ms = 0U;
    co->sync_count = 0U;
    for (uint8_t i = 0U; i < CO_NUM_RPDO; i++) {
        co->rpdo[i].cob_id = (i < 4U) ? (CO_COB_RPDO1 + ((uint32_t)i * 0x100U) + node_id)
                                      : CO_COBID_INVALID;
        co->rpdo[i].trans_type = 255U;
    }
    for (uint8_t i = 0U; i < CO_NUM_TPDO; i++) {
        co->tpdo[i].cob_id = (i < 4U) ? (CO_COB_TPDO1 + ((uint32_t)i * 0x100U) + node_id)
                                      : CO_COBID_INVALID;
        co->tpdo[i].trans_type = 255U;
    }
    co_active_node = co;
}

void co_start(co_node_t *co, uint32_t now_ms)
{
    co->now_ms = now_ms;
    (void)co_pdo_resolve_all(co);
    const uint8_t boot = 0U;
    send(co, CO_COB_HEARTBEAT + co->node_id, &boot, 1U);   /* boot-up */
    co->nmt = CO_NMT_PRE_OPERATIONAL;
    co->last_hb_tx_ms = now_ms;
    co->last_hb_rx_ms = now_ms;
}

void co_rx(co_node_t *co, const co_frame_t *f, uint32_t now_ms)
{
    co->now_ms = now_ms;
    if (co->nmt == CO_NMT_INITIALISING) {
        return;
    }
    const uint32_t id = f->id & 0x7FFU;

    if (id == CO_COB_NMT) {
        nmt_rx(co, f);
        return;
    }
    if ((id == (co->sync_cob_id & 0x7FFU)) && (co->nmt != CO_NMT_STOPPED)) {
        sync_rx(co);
        return;
    }
    if ((id & 0x780U) == CO_COB_HEARTBEAT) {
        heartbeat_rx(co, (uint8_t)(id & 0x7FU));
        return;
    }
    if (id == (CO_COB_SDO_RX + co->node_id)) {
        sdo_rx(co, f);
        return;
    }
    if (co->nmt == CO_NMT_OPERATIONAL) {
        for (uint8_t i = 0U; i < CO_NUM_RPDO; i++) {
            if (co->rpdo[i].valid && (id == (co->rpdo[i].cob_id & 0x7FFU))) {
                handle_rpdo(co, i, f);
                return;
            }
        }
    }
}

void co_process(co_node_t *co, uint32_t now_ms)
{
    co->now_ms = now_ms;
    if (co->nmt == CO_NMT_INITIALISING) {
        return;
    }

    if ((co->hb_producer_ms != 0U) && ((now_ms - co->last_hb_tx_ms) >= co->hb_producer_ms)) {
        send_heartbeat(co);
    }

    const uint16_t hb_time = (uint16_t)co->hb_consumer;
    if (co->hb_consumer_active && !co->hb_timeout_reported && (hb_time != 0U) &&
        ((now_ms - co->last_hb_rx_ms) > hb_time)) {
        co->hb_timeout_reported = true;
        co->hb_consumer_active = false;
        if (co->cb.on_hb_timeout != NULL) {
            co->cb.on_hb_timeout(co->cb.ctx, (uint8_t)(co->hb_consumer >> 16));
        }
    }

    if ((co->sdo.state != SDO_IDLE) && ((now_ms - co->sdo.last_ms) > CO_SDO_TIMEOUT_MS)) {
        sdo_abort(co, co->sdo.index, co->sdo.sub, CO_SDO_ABORT_TIMEOUT);
    }

    if (co->nmt != CO_NMT_OPERATIONAL) {
        return;
    }
    for (uint8_t i = 0U; i < CO_NUM_TPDO; i++) {
        co_pdo_t *p = &co->tpdo[i];
        if (!p->valid || (p->trans_type < 254U)) {
            continue;
        }
        const uint32_t since = now_ms - p->last_tx_ms;
        const uint32_t inhibit_ms = ((uint32_t)p->inhibit_100us + 9U) / 10U;
        const bool timer = (p->event_timer_ms != 0U) && (since >= p->event_timer_ms);
        const bool event = p->event_pending && (since >= inhibit_ms);
        if (timer || event) {
            tpdo_send(co, p);
        }
    }
}

void co_emcy(co_node_t *co, uint16_t code, uint8_t err_reg, const uint8_t msef[5])
{
    if ((co->nmt != CO_NMT_PRE_OPERATIONAL) && (co->nmt != CO_NMT_OPERATIONAL)) {
        return;
    }
    uint8_t d[8];
    wr16(&d[0], code);
    d[2] = err_reg;
    if (msef != NULL) {
        memcpy(&d[3], msef, 5U);
    } else {
        memset(&d[3], 0, 5U);
    }
    send(co, CO_COB_EMCY + co->node_id, d, 8U);
}

void co_tpdo_trigger(co_node_t *co, uint8_t n)
{
    if (n < CO_NUM_TPDO) {
        co->tpdo[n].event_pending = true;
    }
}

uint32_t co_ms_since_sync(const co_node_t *co, uint32_t now_ms)
{
    if (co->sync_count == 0U) {
        return UINT32_MAX;
    }
    return now_ms - co->last_sync_ms;
}
