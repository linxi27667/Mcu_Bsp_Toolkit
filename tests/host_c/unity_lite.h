/**
 * @file    unity_lite.h
 * @brief   Minimal portable pure-C11 host unit test micro-framework (zero external dependencies)
 */
#ifndef UNITY_LITE_H
#define UNITY_LITE_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int ul_tests_run = 0;
static int ul_tests_failed = 0;
static int ul_cur_failed = 0;

#define UL_FAIL_MSG(...)                                                   \
    do {                                                                   \
        fprintf(stderr, "    [FAIL] %s:%d: ", __FILE__, __LINE__);         \
        fprintf(stderr, __VA_ARGS__);                                      \
        fprintf(stderr, "\n");                                             \
        ul_cur_failed = 1;                                                 \
        return;                                                            \
    } while (0)

#define ASSERT_TRUE(cond)                                                  \
    do {                                                                   \
        if (!(cond)) {                                                     \
            UL_FAIL_MSG("expected true: %s", #cond);                       \
        }                                                                  \
    } while (0)

#define ASSERT_FALSE(cond)                                                 \
    do {                                                                   \
        if ((cond)) {                                                      \
            UL_FAIL_MSG("expected false: %s", #cond);                      \
        }                                                                  \
    } while (0)

#define ASSERT_EQ_INT(expected, actual)                                    \
    do {                                                                   \
        long long _e = (long long)(expected);                              \
        long long _a = (long long)(actual);                                \
        if (_e != _a) {                                                    \
            UL_FAIL_MSG("expected %lld, got %lld (%s)", _e, _a, #actual);  \
        }                                                                  \
    } while (0)

#define ASSERT_EQ_U32(expected, actual)                                    \
    do {                                                                   \
        unsigned long long _e = (unsigned long long)(expected);            \
        unsigned long long _a = (unsigned long long)(actual);              \
        if (_e != _a) {                                                    \
            UL_FAIL_MSG("expected 0x%llX (%llu), got 0x%llX (%llu) (%s)",  \
                        _e, _e, _a, _a, #actual);                          \
        }                                                                  \
    } while (0)

#define ASSERT_NEAR_F(expected, actual, tol)                               \
    do {                                                                   \
        double _e = (double)(expected);                                    \
        double _a = (double)(actual);                                      \
        double _t = (double)(tol);                                         \
        if (isnan(_a) || fabs(_e - _a) > _t) {                             \
            UL_FAIL_MSG("expected %.6f +/- %.6f, got %.6f (%s)",           \
                        _e, _t, _a, #actual);                              \
        }                                                                  \
    } while (0)

#define ASSERT_MEM_EQ(expected_ptr, actual_ptr, nbytes)                    \
    do {                                                                   \
        if (memcmp((expected_ptr), (actual_ptr), (nbytes)) != 0) {         \
            UL_FAIL_MSG("memory mismatch (%zu bytes)", (size_t)(nbytes));  \
        }                                                                  \
    } while (0)

#define RUN_TEST(fn)                                                       \
    do {                                                                   \
        ul_tests_run++;                                                    \
        ul_cur_failed = 0;                                                 \
        fn();                                                              \
        if (ul_cur_failed) {                                               \
            ul_tests_failed++;                                             \
            printf("  [FAIL] %s\n", #fn);                                  \
        } else {                                                           \
            printf("  [PASS] %s\n", #fn);                                  \
        }                                                                  \
    } while (0)

#define UL_SUMMARY(suite_name)                                             \
    do {                                                                   \
        printf("SUITE %s: %d/%d passed\n",                                 \
               (suite_name), ul_tests_run - ul_tests_failed, ul_tests_run);\
        return ul_tests_failed == 0 ? 0 : 1;                               \
    } while (0)

#endif /* UNITY_LITE_H */
