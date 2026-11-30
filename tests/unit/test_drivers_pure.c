/**
 * @file test_drivers_pure.c
 * @brief Tests for the hardware-independent parts of the drivers: AS5047P
 *        and DRV835x SPI framing, NTC conversion, double buffer.
 */
#include "unity_lite.h"

#include "as5047p_proto.h"
#include "drv835x.h"
#include "ntc.h"
#include "dbuf.h"

UNITY_STATE_DEFINE;

void setUp(void) {}
void tearDown(void) {}

static void test_as5047p_read_command(void)
{
    /* Datasheet example: read ANGLECOM 0x3FFF -> 0xFFFF (even parity). */
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, as5047p_read_cmd(AS5047P_REG_ANGLECOM));
    /* NOP read 0x0000 -> R/W bit only -> parity bit set */
    TEST_ASSERT_EQUAL_HEX16(0xC000, as5047p_read_cmd(AS5047P_REG_NOP));
    /* ERRFL 0x0001 -> 0x4001 has two ones -> parity 0 */
    TEST_ASSERT_EQUAL_HEX16(0x4001, as5047p_read_cmd(AS5047P_REG_ERRFL));
}

static void test_as5047p_decode(void)
{
    uint16_t v = 0;
    /* data 0x1234 has 5 ones -> parity bit 1 -> 0x9234 */
    TEST_ASSERT_TRUE(as5047p_decode(0x9234, &v));
    TEST_ASSERT_EQUAL_HEX16(0x1234, v);
    TEST_ASSERT_FALSE(as5047p_decode(0x1234, &v));          /* parity error */
    TEST_ASSERT_FALSE(as5047p_decode(0x5234, &v));          /* EF set, parity ok */
}

static void test_drv_frames(void)
{
    TEST_ASSERT_EQUAL_HEX16(0x8000, drv_frame(true, DRV_REG_FAULT1, 0));
    TEST_ASSERT_EQUAL_HEX16(0x1000 | 0x0123, drv_frame(false, DRV_REG_DRV_CTRL, 0x123));
    TEST_ASSERT_EQUAL_HEX16(0x07FF, drv_data(0xFFFF));
    drv_config_t c;
    drv_default_config(&c);
    TEST_ASSERT_TRUE(c.gate_hs <= 0x7FF);
    TEST_ASSERT_TRUE(c.ocp_ctrl <= 0x7FF);
}

static void test_ntc(void)
{
    /* At 25 degC the NTC equals the pull-up: mid-scale */
    TEST_ASSERT_FLOAT_WITHIN(0.1, 25.0, ntc_to_celsius(2048, 4096.0f, 10000.0f, 3435.0f, 10000.0f));
    /* hotter -> lower resistance -> lower voltage */
    TEST_ASSERT_TRUE(ntc_to_celsius(1000, 4096.0f, 10000.0f, 3435.0f, 10000.0f) > 50.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 200.0, ntc_to_celsius(0, 4096.0f, 10000.0f, 3435.0f, 10000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01, -40.0, ntc_to_celsius(4095, 4096.0f, 10000.0f, 3435.0f, 10000.0f));
}

typedef struct { uint32_t a; uint32_t b; } pair_t;

static void test_dbuf_consistency(void)
{
    pair_t buf[2], out;
    dbuf_t db;
    dbuf_init(&db, &buf[0], &buf[1], sizeof(pair_t));
    for (uint32_t i = 1; i < 100; i++) {
        pair_t p = { i, ~i };
        dbuf_write(&db, &p);
        TEST_ASSERT_TRUE(dbuf_read(&db, &out, 1));
        TEST_ASSERT_EQUAL_INT(i, out.a);
        TEST_ASSERT_EQUAL_HEX32(~i, out.b);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_as5047p_read_command);
    RUN_TEST(test_as5047p_decode);
    RUN_TEST(test_drv_frames);
    RUN_TEST(test_ntc);
    RUN_TEST(test_dbuf_consistency);
    return UNITY_END();
}
