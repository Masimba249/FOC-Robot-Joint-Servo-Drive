/**
 * @file test_boot.c
 * @brief A/B update, confirmation and rollback logic.
 */
#include "unity_lite.h"
#include "boot_logic.h"

UNITY_STATE_DEFINE;

void setUp(void) {}
void tearDown(void) {}

static void test_normal_boot(void)
{
    bootctl_t c = { BOOT_STATE_NORMAL, 0, 0, 0 }, n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, false, false, &n));
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_STAY, boot_decide(&c, true, true, true, &n));
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_STAY, boot_decide(&c, false, false, false, &n));
    /* A corrupted, spare image in B: recover */
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_SWAP, boot_decide(&c, false, true, false, &n));
}

static void test_update_confirmed(void)
{
    bootctl_t c = { BOOT_STATE_NORMAL, 0, 0, 0 }, n;
    boot_mark_pending(&c, 0x010200);
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_SWAP, boot_decide(&c, true, true, false, &n));
    TEST_ASSERT_EQUAL_INT(BOOT_STATE_TESTING, n.state);
    c = n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, true, false, &n));
    boot_confirm(&n);
    c = n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, true, false, &n));
    TEST_ASSERT_EQUAL_INT(BOOT_STATE_NORMAL, n.state);
}

static void test_rollback_after_three_unconfirmed_boots(void)
{
    bootctl_t c = { BOOT_STATE_NORMAL, 0, 0, 0 }, n;
    boot_mark_pending(&c, 2);
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_SWAP, boot_decide(&c, true, true, false, &n));   /* boot 1 */
    c = n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, true, false, &n)); /* boot 2 */
    c = n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, true, false, &n)); /* boot 3 */
    c = n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_SWAP, boot_decide(&c, true, true, false, &n));    /* rollback */
    TEST_ASSERT_EQUAL_INT(BOOT_STATE_NORMAL, n.state);
    c = n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, true, false, &n));
}

static void test_corrupt_download_is_ignored(void)
{
    bootctl_t c = { BOOT_STATE_NORMAL, 0, 0, 0 }, n;
    boot_mark_pending(&c, 2);
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_JUMP_APP, boot_decide(&c, true, false, false, &n));
    TEST_ASSERT_EQUAL_INT(BOOT_STATE_NORMAL, n.state);
}

static void test_new_image_broken_rolls_back_immediately(void)
{
    bootctl_t c = { BOOT_STATE_TESTING, 1, 0, 0 }, n;
    TEST_ASSERT_EQUAL_INT(BOOT_ACT_SWAP, boot_decide(&c, false, true, false, &n));
    TEST_ASSERT_EQUAL_INT(BOOT_STATE_NORMAL, n.state);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_boot);
    RUN_TEST(test_update_confirmed);
    RUN_TEST(test_rollback_after_three_unconfirmed_boots);
    RUN_TEST(test_corrupt_download_is_ignored);
    RUN_TEST(test_new_image_broken_rolls_back_immediately);
    return UNITY_END();
}
