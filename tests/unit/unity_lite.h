/**
 * @file unity_lite.h
 * @brief Minimal, dependency-free subset of the Unity test API.
 *
 * The macro names match ThrowTheSwitch Unity, so the tests can be moved to
 * Unity/Ceedling unchanged. Each test file has its own main().
 */
#ifndef UNITY_LITE_H
#define UNITY_LITE_H

#include <stdio.h>
#include <setjmp.h>
#include <math.h>
#include <string.h>

typedef struct {
    int tests;
    int failures;
    const char *current;
    jmp_buf jmp;
} unity_state_t;

extern unity_state_t Unity;

#define UNITY_STATE_DEFINE unity_state_t Unity

void setUp(void);
void tearDown(void);

#define UNITY_BEGIN() (Unity.tests = 0, Unity.failures = 0)

#define UNITY_END()                                                          \
    (printf("\n-----------------------\n%d Tests %d Failures 0 Ignored\n%s\n", \
            Unity.tests, Unity.failures, Unity.failures ? "FAIL" : "OK"),     \
     Unity.failures)

#define RUN_TEST(fn)                                                         \
    do {                                                                     \
        Unity.tests++;                                                       \
        Unity.current = #fn;                                                 \
        if (setjmp(Unity.jmp) == 0) {                                        \
            setUp();                                                         \
            fn();                                                            \
            tearDown();                                                      \
            printf("%s:%d:%s:PASS\n", __FILE__, __LINE__, #fn);              \
        }                                                                    \
    } while (0)

#define UNITY_FAIL_AT(line, ...)                                             \
    do {                                                                     \
        Unity.failures++;                                                    \
        printf("%s:%d:%s:FAIL: ", __FILE__, (int)(line), Unity.current);     \
        printf(__VA_ARGS__);                                                 \
        printf("\n");                                                        \
        longjmp(Unity.jmp, 1);                                               \
    } while (0)

#define TEST_FAIL_MESSAGE(msg) UNITY_FAIL_AT(__LINE__, "%s", msg)

#define TEST_ASSERT_TRUE(c)                                                  \
    do { if (!(c)) { UNITY_FAIL_AT(__LINE__, "Expected TRUE: %s", #c); } } while (0)
#define TEST_ASSERT_FALSE(c)                                                 \
    do { if (c) { UNITY_FAIL_AT(__LINE__, "Expected FALSE: %s", #c); } } while (0)
#define TEST_ASSERT(c) TEST_ASSERT_TRUE(c)
#define TEST_ASSERT_TRUE_MESSAGE(c, m)                                       \
    do { if (!(c)) { UNITY_FAIL_AT(__LINE__, "%s (%s)", m, #c); } } while (0)

#define TEST_ASSERT_EQUAL_INT(e, a)                                          \
    do {                                                                     \
        long long e_ = (long long)(e), a_ = (long long)(a);                  \
        if (e_ != a_) {                                                      \
            UNITY_FAIL_AT(__LINE__, "Expected %lld Was %lld (%s)", e_, a_, #a); \
        }                                                                    \
    } while (0)
#define TEST_ASSERT_EQUAL(e, a) TEST_ASSERT_EQUAL_INT(e, a)
#define TEST_ASSERT_EQUAL_UINT8(e, a) TEST_ASSERT_EQUAL_INT(e, a)
#define TEST_ASSERT_EQUAL_UINT16(e, a) TEST_ASSERT_EQUAL_INT(e, a)
#define TEST_ASSERT_EQUAL_INT32(e, a) TEST_ASSERT_EQUAL_INT(e, a)
#define TEST_ASSERT_EQUAL_UINT32(e, a) TEST_ASSERT_EQUAL_INT(e, a)

#define TEST_ASSERT_EQUAL_HEX32(e, a)                                        \
    do {                                                                     \
        unsigned long e_ = (unsigned long)(e), a_ = (unsigned long)(a);      \
        if (e_ != a_) {                                                      \
            UNITY_FAIL_AT(__LINE__, "Expected 0x%08lX Was 0x%08lX (%s)", e_, a_, #a); \
        }                                                                    \
    } while (0)
#define TEST_ASSERT_EQUAL_HEX16(e, a) TEST_ASSERT_EQUAL_HEX32(e, a)
#define TEST_ASSERT_EQUAL_HEX8(e, a) TEST_ASSERT_EQUAL_HEX32(e, a)

#define TEST_ASSERT_FLOAT_WITHIN(tol, e, a)                                  \
    do {                                                                     \
        double t_ = (double)(tol), e_ = (double)(e), a_ = (double)(a);       \
        if (!(fabs(e_ - a_) <= t_)) {                                        \
            UNITY_FAIL_AT(__LINE__, "Expected %g +/- %g Was %g (%s)", e_, t_, a_, #a); \
        }                                                                    \
    } while (0)

#define TEST_ASSERT_LESS_OR_EQUAL(limit, a)                                  \
    do {                                                                     \
        double l_ = (double)(limit), a_ = (double)(a);                       \
        if (!(a_ <= l_)) {                                                   \
            UNITY_FAIL_AT(__LINE__, "Expected <= %g Was %g (%s)", l_, a_, #a); \
        }                                                                    \
    } while (0)

#define TEST_ASSERT_GREATER_OR_EQUAL(limit, a)                               \
    do {                                                                     \
        double l_ = (double)(limit), a_ = (double)(a);                       \
        if (!(a_ >= l_)) {                                                   \
            UNITY_FAIL_AT(__LINE__, "Expected >= %g Was %g (%s)", l_, a_, #a); \
        }                                                                    \
    } while (0)

#define TEST_ASSERT_EQUAL_MEMORY(e, a, n)                                    \
    do {                                                                     \
        if (memcmp((e), (a), (n)) != 0) {                                    \
            UNITY_FAIL_AT(__LINE__, "Memory mismatch (%s)", #a);             \
        }                                                                    \
    } while (0)

#define TEST_ASSERT_EQUAL_STRING(e, a)                                       \
    do {                                                                     \
        if (strcmp((e), (a)) != 0) {                                         \
            UNITY_FAIL_AT(__LINE__, "Expected \"%s\" Was \"%s\"", (e), (a)); \
        }                                                                    \
    } while (0)

#endif /* UNITY_LITE_H */
