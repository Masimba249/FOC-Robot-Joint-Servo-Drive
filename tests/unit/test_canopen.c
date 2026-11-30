/**
 * @file test_canopen.c
 * @brief CANopen stack tests against the drive's real object dictionary.
 */
#include "unity_lite.h"

#include "co_app.h"
#include "params.h"
#include "version.h"

UNITY_STATE_DEFINE;

#define NODE 5U
#define MAX_TX 64

static co_frame_t tx[MAX_TX];
static int ntx;
static int boot_requests, save_requests, restore_requests, resets;
static uint32_t now;

static void plat_send(const co_frame_t *f)
{
    if (ntx < MAX_TX) {
        tx[ntx++] = *f;
    }
}
static void plat_boot(void) { boot_requests++; }
static void plat_reset(void) { resets++; }
static void plat_save(void) { save_requests++; }
static void plat_restore(void) { restore_requests++; }

static const co_app_platform_t PLAT = {
    plat_send, plat_boot, plat_reset, plat_save, plat_restore,
};

void setUp(void)
{
    params_defaults(&g_params);
    g_params.node_id = NODE;
    ntx = 0;
    boot_requests = save_requests = restore_requests = resets = 0;
    now = 1000U;
    co_app_init(&g_params, &PLAT, now);
}

void tearDown(void) {}

static void rx(uint32_t id, const uint8_t *d, uint8_t len)
{
    co_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.len = len;
    memcpy(f.data, d, len);
    co_app_rx(&f, now);
}

static const co_frame_t *last_tx(void)
{
    TEST_ASSERT_TRUE(ntx > 0);
    return &tx[ntx - 1];
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* SDO helpers --------------------------------------------------------- */

static uint32_t sdo_upload_u32(uint16_t idx, uint8_t sub, uint32_t *abort)
{
    const uint8_t req[8] = { 0x40, (uint8_t)idx, (uint8_t)(idx >> 8), sub, 0, 0, 0, 0 };
    ntx = 0;
    rx(0x600U + NODE, req, 8);
    const co_frame_t *r = last_tx();
    TEST_ASSERT_EQUAL_HEX32(0x580U + NODE, r->id);
    *abort = 0U;
    if (r->data[0] == 0x80U) {
        *abort = le32(&r->data[4]);
        return 0U;
    }
    TEST_ASSERT_TRUE((r->data[0] & 0xE3U) == 0x43U);  /* expedited, size indicated */
    return le32(&r->data[4]);
}

static uint32_t sdo_download(uint16_t idx, uint8_t sub, const void *val, uint8_t len)
{
    uint8_t req[8] = { 0 };
    req[0] = (uint8_t)(0x23U | (uint8_t)((4U - len) << 2));
    req[1] = (uint8_t)idx;
    req[2] = (uint8_t)(idx >> 8);
    req[3] = sub;
    memcpy(&req[4], val, len);
    ntx = 0;
    rx(0x600U + NODE, req, 8);
    const co_frame_t *r = last_tx();
    if (r->data[0] == 0x80U) {
        return le32(&r->data[4]);
    }
    TEST_ASSERT_EQUAL_HEX8(0x60, r->data[0]);
    return 0U;
}

/* Tests --------------------------------------------------------------- */

static void test_od_is_sorted_and_bootup_sent(void)
{
    TEST_ASSERT_TRUE(co_od_check(co_app_node()->od));
    TEST_ASSERT_EQUAL_INT(1, ntx);
    TEST_ASSERT_EQUAL_HEX32(0x700U + NODE, tx[0].id);
    TEST_ASSERT_EQUAL_INT(0, tx[0].data[0]);
    TEST_ASSERT_EQUAL_INT(CO_NMT_PRE_OPERATIONAL, co_app_node()->nmt);
}

static void test_sdo_expedited_upload(void)
{
    uint32_t ab;
    TEST_ASSERT_EQUAL_HEX32(0x00020192UL, sdo_upload_u32(0x1000, 0, &ab));
    TEST_ASSERT_EQUAL_HEX32(0, ab);
    TEST_ASSERT_EQUAL_HEX32(SUPPORTED_MODES, sdo_upload_u32(0x6502, 0, &ab));
    TEST_ASSERT_EQUAL_HEX32(1, sdo_upload_u32(0x1010, 1, &ab));
    TEST_ASSERT_EQUAL_HEX32(4, sdo_upload_u32(0x1018, 0, &ab));
}

static void test_sdo_aborts(void)
{
    uint32_t ab;
    (void)sdo_upload_u32(0x1234, 0, &ab);
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_NO_OBJECT, ab);
    (void)sdo_upload_u32(0x1018, 9, &ab);
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_NO_SUB, ab);
    const uint16_t v = 1;
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_READ_ONLY, sdo_download(0x6041, 0, &v, 2));
    const uint32_t v32 = 1;
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_LEN_HIGH, sdo_download(0x6040, 0, &v32, 4));
    const uint8_t bad_pp = 0;
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_VALUE, sdo_download(0x2010, 5, &bad_pp, 1));
    /* block download is not supported */
    const uint8_t blk[8] = { 0xC6, 0x50, 0x1F, 0x01, 0, 0, 0, 0 };
    ntx = 0;
    rx(0x600U + NODE, blk, 8);
    TEST_ASSERT_EQUAL_HEX8(0x80, last_tx()->data[0]);
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_CMD, le32(&last_tx()->data[4]));
}

static void test_sdo_download_updates_command(void)
{
    const uint16_t cw = 0x0006;
    const int8_t mode = MODE_PP;
    const int32_t target = -123456;
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x6040, 0, &cw, 2));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x6060, 0, &mode, 1));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x607A, 0, &target, 4));
    drive_cmd_t cmd;
    co_app_get_cmd(&cmd);
    TEST_ASSERT_EQUAL_HEX16(0x0006, cmd.controlword);
    TEST_ASSERT_EQUAL_INT(MODE_PP, cmd.mode);
    TEST_ASSERT_EQUAL_INT(-123456, cmd.target_position);
}

static void test_sdo_float_parameter_marks_dirty(void)
{
    const float bw = 1200.0f;
    (void)co_app_take_params_dirty();
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x2000, 1, &bw, 4));
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1200.0f, g_params.core.current_bw_hz);
    TEST_ASSERT_TRUE(co_app_take_params_dirty());
    TEST_ASSERT_FALSE(co_app_take_params_dirty());
    const float neg = -1.0f;
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_VALUE_LOW, sdo_download(0x2010, 1, &neg, 4));
}

static void test_sdo_segmented_upload_string(void)
{
    const uint8_t init[8] = { 0x40, 0x08, 0x10, 0x00, 0, 0, 0, 0 };
    ntx = 0;
    rx(0x600U + NODE, init, 8);
    TEST_ASSERT_EQUAL_HEX8(0x41, last_tx()->data[0]);
    const uint32_t size = le32(&last_tx()->data[4]);
    TEST_ASSERT_EQUAL_INT(strlen(DEVICE_NAME), size);

    char buf[32] = { 0 };
    uint32_t got = 0;
    uint8_t t = 0;
    for (int seg = 0; seg < 10; seg++) {
        const uint8_t req[8] = { (uint8_t)(0x60 | (t << 4)), 0, 0, 0, 0, 0, 0, 0 };
        rx(0x600U + NODE, req, 8);
        const co_frame_t *r = last_tx();
        TEST_ASSERT_EQUAL_INT(t, (r->data[0] >> 4) & 1);
        const uint8_t n = (uint8_t)(7U - ((r->data[0] >> 1) & 7U));
        memcpy(&buf[got], &r->data[1], n);
        got += n;
        t ^= 1U;
        if (r->data[0] & 1U) {
            break;
        }
    }
    TEST_ASSERT_EQUAL_STRING(DEVICE_NAME, buf);

    /* toggle error */
    rx(0x600U + NODE, init, 8);
    const uint8_t bad[8] = { 0x70, 0, 0, 0, 0, 0, 0, 0 };
    rx(0x600U + NODE, bad, 8);
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_TOGGLE, le32(&last_tx()->data[4]));
}

static void test_sdo_segmented_download(void)
{
    /* 4-byte float sent segmented (some masters do this) */
    const float rs = 0.42f;
    uint8_t init[8] = { 0x21, 0x10, 0x20, 0x01, 4, 0, 0, 0 };
    ntx = 0;
    rx(0x600U + NODE, init, 8);
    TEST_ASSERT_EQUAL_HEX8(0x60, last_tx()->data[0]);
    uint8_t seg[8] = { 0 };
    seg[0] = (uint8_t)(0x00 | (3U << 1) | 1U);   /* t=0, n=3 unused, last */
    memcpy(&seg[1], &rs, 4);
    rx(0x600U + NODE, seg, 8);
    TEST_ASSERT_EQUAL_HEX8(0x20, last_tx()->data[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.42f, g_params.core.motor.rs);
}

static void test_sdo_timeout(void)
{
    const uint8_t init[8] = { 0x40, 0x08, 0x10, 0x00, 0, 0, 0, 0 };
    rx(0x600U + NODE, init, 8);
    ntx = 0;
    now += 1500U;
    co_app_process(now);
    bool aborted = false;
    for (int i = 0; i < ntx; i++) {
        if ((tx[i].id == 0x580U + NODE) && (tx[i].data[0] == 0x80U)) {
            aborted = le32(&tx[i].data[4]) == CO_SDO_ABORT_TIMEOUT;
        }
    }
    TEST_ASSERT_TRUE(aborted);
}

static void start_node(void)
{
    const uint8_t start[2] = { 0x01, NODE };
    rx(0x000, start, 2);
    TEST_ASSERT_EQUAL_INT(CO_NMT_OPERATIONAL, co_app_node()->nmt);
}

static void test_rpdo_and_sync_tpdo(void)
{
    start_node();
    const uint8_t rpdo1[5] = { 0x0F, 0x00, (uint8_t)MODE_CST, 0xF4, 0x01 };   /* cw, mode, torque 500 */
    rx(0x200U + NODE, rpdo1, 5);
    const uint8_t rpdo2[8] = { 0x10, 0x27, 0, 0, 0xE8, 0x03, 0, 0 };          /* 10000, 1000 */
    rx(0x300U + NODE, rpdo2, 8);
    drive_cmd_t cmd;
    co_app_get_cmd(&cmd);
    TEST_ASSERT_EQUAL_HEX16(0x000F, cmd.controlword);
    TEST_ASSERT_EQUAL_INT(MODE_CST, cmd.mode);
    TEST_ASSERT_EQUAL_INT(500, cmd.target_torque);
    TEST_ASSERT_EQUAL_INT(10000, cmd.target_position);
    TEST_ASSERT_EQUAL_INT(1000, cmd.target_velocity);

    drive_status_t st;
    memset(&st, 0, sizeof(st));
    st.statusword = 0x0637;
    st.mode_display = MODE_CST;
    st.position_actual = 0x01020304;
    st.velocity_actual = -2;
    st.torque_actual = 250;
    co_app_update_status(&st, NULL);

    ntx = 0;
    rx(0x080, NULL, 0);                 /* SYNC */
    TEST_ASSERT_EQUAL_INT(2, ntx);      /* TPDO1 + TPDO2 */
    TEST_ASSERT_EQUAL_HEX32(0x180U + NODE, tx[0].id);
    TEST_ASSERT_EQUAL_INT(7, tx[0].len);
    TEST_ASSERT_EQUAL_HEX8(0x37, tx[0].data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x06, tx[0].data[1]);
    TEST_ASSERT_EQUAL_INT(MODE_CST, (int8_t)tx[0].data[2]);
    TEST_ASSERT_EQUAL_INT(250, (int16_t)(tx[0].data[5] | (tx[0].data[6] << 8)));
    TEST_ASSERT_EQUAL_HEX32(0x280U + NODE, tx[1].id);
    TEST_ASSERT_EQUAL_HEX32(0x01020304UL, le32(&tx[1].data[0]));
    TEST_ASSERT_EQUAL_INT(-2, (int32_t)le32(&tx[1].data[4]));
}

static void test_pdo_not_processed_in_preop(void)
{
    const uint8_t rpdo1[5] = { 0x0F, 0x00, 8, 0, 0 };
    rx(0x200U + NODE, rpdo1, 5);
    drive_cmd_t cmd;
    co_app_get_cmd(&cmd);
    TEST_ASSERT_EQUAL_HEX16(0, cmd.controlword);
    ntx = 0;
    rx(0x080, NULL, 0);
    TEST_ASSERT_EQUAL_INT(0, ntx);
}

static void test_dynamic_tpdo_mapping(void)
{
    const uint8_t zero = 0;
    const uint32_t map = 0x60640020UL;
    const uint32_t bad = 0x10000020UL;    /* device type is not mappable */
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_PARAM_INCOMP, sdo_download(0x1A00, 1, &map, 4));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1A00, 0, &zero, 1));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1A00, 1, &bad, 4));
    const uint8_t one = 1;
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_NO_MAP, sdo_download(0x1A00, 0, &one, 1));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1A00, 1, &map, 4));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1A00, 0, &one, 1));
    start_node();
    ntx = 0;
    rx(0x080, NULL, 0);
    TEST_ASSERT_EQUAL_INT(4, tx[0].len);
}

static void test_heartbeat_producer_and_consumer(void)
{
    ntx = 0;
    now += 100U;
    co_app_process(now);
    TEST_ASSERT_EQUAL_INT(1, ntx);
    TEST_ASSERT_EQUAL_HEX32(0x700U + NODE, tx[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x7F, tx[0].data[0]);

    const uint32_t hb = (1UL << 16) | 50U;     /* watch node 1, 50 ms */
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1016, 1, &hb, 4));
    TEST_ASSERT_TRUE(co_app_comm_ok(now));
    const uint8_t state = 0x05;
    rx(0x701, &state, 1);
    now += 40U;
    co_app_process(now);
    TEST_ASSERT_TRUE(co_app_comm_ok(now));
    now += 40U;
    co_app_process(now);
    TEST_ASSERT_FALSE(co_app_comm_ok(now));
    rx(0x701, &state, 1);                      /* master is back */
    TEST_ASSERT_TRUE(co_app_comm_ok(now));
}

static void test_sync_timeout_in_cyclic_mode(void)
{
    drive_status_t st;
    memset(&st, 0, sizeof(st));
    st.statusword = 0x0627;
    st.mode_display = MODE_CSP;
    co_app_update_status(&st, NULL);
    start_node();
    rx(0x080, NULL, 0);
    now += 5U;
    TEST_ASSERT_TRUE(co_app_comm_ok(now));
    now += 20U;
    TEST_ASSERT_FALSE(co_app_comm_ok(now));
}

static void test_store_restore_and_program_control(void)
{
    const uint32_t wrong = 0x12345678UL;
    const uint32_t save = 0x65766173UL;
    const uint32_t load = 0x64616F6CUL;
    TEST_ASSERT_EQUAL_HEX32(CO_SDO_ABORT_STORE, sdo_download(0x1010, 1, &wrong, 4));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1010, 1, &save, 4));
    TEST_ASSERT_EQUAL_INT(1, save_requests);
    uint32_t ab;
    TEST_ASSERT_EQUAL_HEX32(1, sdo_upload_u32(0x1010, 1, &ab));
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1011, 1, &load, 4));
    TEST_ASSERT_EQUAL_INT(1, restore_requests);

    const uint8_t stop = 0;
    TEST_ASSERT_EQUAL_HEX32(0, sdo_download(0x1F51, 1, &stop, 1));
    TEST_ASSERT_EQUAL_INT(0, boot_requests);    /* deferred: response first */
    now += 20U;
    co_app_process(now);
    TEST_ASSERT_EQUAL_INT(1, boot_requests);
}

static void test_emcy_on_error_change(void)
{
    drive_status_t st;
    memset(&st, 0, sizeof(st));
    st.error_code = 0x3210;
    st.error_register = 0x05;
    ntx = 0;
    co_app_update_status(&st, NULL);
    TEST_ASSERT_EQUAL_INT(1, ntx);
    TEST_ASSERT_EQUAL_HEX32(0x080U + NODE, tx[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x10, tx[0].data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x32, tx[0].data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x05, tx[0].data[2]);
    co_app_update_status(&st, NULL);
    TEST_ASSERT_EQUAL_INT(1, ntx);              /* no repeat */
    st.error_code = 0;
    st.error_register = 0;
    co_app_update_status(&st, NULL);
    TEST_ASSERT_EQUAL_INT(2, ntx);              /* error reset EMCY */
    TEST_ASSERT_EQUAL_HEX8(0x00, tx[1].data[0]);
}

static void test_nmt_reset_node_deferred(void)
{
    const uint8_t rst[2] = { 0x81, 0 };
    rx(0x000, rst, 2);
    now += 20U;
    co_app_process(now);
    TEST_ASSERT_EQUAL_INT(1, resets);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_od_is_sorted_and_bootup_sent);
    RUN_TEST(test_sdo_expedited_upload);
    RUN_TEST(test_sdo_aborts);
    RUN_TEST(test_sdo_download_updates_command);
    RUN_TEST(test_sdo_float_parameter_marks_dirty);
    RUN_TEST(test_sdo_segmented_upload_string);
    RUN_TEST(test_sdo_segmented_download);
    RUN_TEST(test_sdo_timeout);
    RUN_TEST(test_rpdo_and_sync_tpdo);
    RUN_TEST(test_pdo_not_processed_in_preop);
    RUN_TEST(test_dynamic_tpdo_mapping);
    RUN_TEST(test_heartbeat_producer_and_consumer);
    RUN_TEST(test_sync_timeout_in_cyclic_mode);
    RUN_TEST(test_store_restore_and_program_control);
    RUN_TEST(test_emcy_on_error_change);
    RUN_TEST(test_nmt_reset_node_deferred);
    return UNITY_END();
}
