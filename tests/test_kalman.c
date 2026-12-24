/**
 * test_kalman.c - host-side tests for the 2-state Kalman filter.
 *
 * Runs natively (no hardware, no FreeRTOS) so CI can execute it on
 * every push. Build with: make test
 *
 * The filter is pure arithmetic over a 2-element state, which makes
 * it the one part of this firmware that can be checked for
 * correctness rather than only for "it ran without crashing".
 *
 * Test 1 is the one that matters: it runs the module against an
 * independent reference implementation of the same equations. A
 * covariance update that reads back values it has already
 * overwritten diverges from the reference within a few steps, which
 * is invisible from the angle output alone because the angle still
 * looks plausible.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "kalman.h"

/* M_PI is POSIX, not standard C, and -std=c11 hides it. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---------------------------------------------------------------- */
/* Minimal harness. No framework to vendor, no build dependency.     */
/* ---------------------------------------------------------------- */
static int tests_run = 0;
static int tests_failed = 0;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        if (!(cond)) {                                                \
            printf("    FAIL %s:%d: ", __FILE__, __LINE__);           \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
            tests_failed++;                                           \
            return;                                                   \
        }                                                             \
    } while (0)

#define CHECK_NEAR(a, b, tol, ...)                                    \
    do {                                                              \
        double _d = fabs((double)(a) - (double)(b));                  \
        if (!(_d <= (tol))) {                                         \
            printf("    FAIL %s:%d: ", __FILE__, __LINE__);           \
            printf(__VA_ARGS__);                                      \
            printf("  (|%g - %g| = %g > %g)\n",                       \
                   (double)(a), (double)(b), _d, (double)(tol));      \
            tests_failed++;                                           \
            return;                                                   \
        }                                                             \
    } while (0)

#define RUN(fn)                                                       \
    do {                                                              \
        int before = tests_failed;                                    \
        tests_run++;                                                  \
        printf("  %-46s", #fn);                                       \
        fflush(stdout);                                               \
        fn();                                                         \
        if (tests_failed == before) printf("ok\n");                   \
    } while (0)

/* ---------------------------------------------------------------- */
/* Reference implementation.                                         */
/*                                                                   */
/* Written out separately and deliberately verbosely, straight from  */
/* the predict/update equations, with every right-hand-side value    */
/* taken from the pre-update covariance. If the module under test    */
/* disagrees with this, one of the two is wrong.                     */
/* ---------------------------------------------------------------- */
typedef struct {
    double angle, bias, P[2][2];
} RefFilter;

static void ref_init(RefFilter *f)
{
    memset(f, 0, sizeof(*f));
}

static double ref_update(RefFilter *f, double z_angle, double z_rate, double dt)
{
    const double Q_angle = KALMAN_Q_ANGLE;
    const double Q_bias = KALMAN_Q_BIAS;
    const double R = KALMAN_R_MEASURE;

    /* Predict */
    double rate = z_rate - f->bias;
    f->angle += dt * rate;

    double p00 = f->P[0][0], p01 = f->P[0][1];
    double p10 = f->P[1][0], p11 = f->P[1][1];

    f->P[0][0] = p00 + dt * (dt * p11 - p01 - p10 + Q_angle);
    f->P[0][1] = p01 - dt * p11;
    f->P[1][0] = p10 - dt * p11;
    f->P[1][1] = p11 + Q_bias * dt;

    /* Update */
    double S  = f->P[0][0] + R;
    double K0 = f->P[0][0] / S;
    double K1 = f->P[1][0] / S;
    double y  = z_angle - f->angle;

    f->angle += K0 * y;
    f->bias  += K1 * y;

    /* Snapshot before touching anything. */
    p00 = f->P[0][0];
    p01 = f->P[0][1];
    p10 = f->P[1][0];
    p11 = f->P[1][1];

    f->P[0][0] = p00 - K0 * p00;
    f->P[0][1] = p01 - K0 * p01;
    f->P[1][0] = p10 - K1 * p00;
    f->P[1][1] = p11 - K1 * p01;

    return f->angle;
}

/* Deterministic pseudo-random input, so a failure is reproducible. */
static unsigned long rng_state = 20261224UL;
static double rng_next(void)
{
    rng_state = rng_state * 1103515245UL + 12345UL;
    return (double)((rng_state >> 16) & 0x7FFF) / 32767.0; /* [0,1] */
}

/* ================================================================ */
/* Tests                                                            */
/* ================================================================ */

/**
 * The headline test. Drive the module and the reference with the same
 * 2000-sample sequence and require the covariance to track, not just
 * the angle. Tolerance is loose enough for float vs double, and far
 * tighter than the divergence caused by an in-place covariance update.
 */
static void test_matches_reference_implementation(void)
{
    KalmanFilter_t kf;
    RefFilter ref;
    Kalman_Init(&kf);
    ref_init(&ref);

    const double dt = 1.0 / 500.0;
    rng_state = 20261224UL;

    for (int i = 0; i < 2000; i++) {
        double t = i * dt;
        double true_angle = 20.0 * sin(2.0 * M_PI * 0.5 * t);
        double meas_angle = true_angle + (rng_next() - 0.5) * 2.0;
        double meas_rate  = 20.0 * 2.0 * M_PI * 0.5 * cos(2.0 * M_PI * 0.5 * t)
                            + 1.5 /* bias */ + (rng_next() - 0.5) * 0.2;

        float got  = Kalman_Update(&kf, (float)meas_angle, (float)meas_rate, (float)dt);
        double exp = ref_update(&ref, meas_angle, meas_rate, dt);

        CHECK_NEAR(got, exp, 1e-2, "angle drifted from reference at step %d", i);
        CHECK_NEAR(kf.bias, ref.bias, 1e-2, "bias drifted from reference at step %d", i);
        CHECK_NEAR(kf.P[0][0], ref.P[0][0], 1e-6, "P[0][0] wrong at step %d", i);
        CHECK_NEAR(kf.P[0][1], ref.P[0][1], 1e-6, "P[0][1] wrong at step %d", i);
        CHECK_NEAR(kf.P[1][0], ref.P[1][0], 1e-6, "P[1][0] wrong at step %d", i);
        CHECK_NEAR(kf.P[1][1], ref.P[1][1], 1e-6, "P[1][1] wrong at step %d", i);
    }
}

/** A clean filter must start at rest. */
static void test_init_zeroes_state(void)
{
    KalmanFilter_t kf;
    memset(&kf, 0xAA, sizeof(kf));   /* poison first */
    Kalman_Init(&kf);

    CHECK(kf.angle == 0.0f, "angle not zeroed");
    CHECK(kf.bias == 0.0f, "bias not zeroed");
    for (int r = 0; r < 2; r++)
        for (int c = 0; c < 2; c++)
            CHECK(kf.P[r][c] == 0.0f, "P[%d][%d] not zeroed", r, c);
}

/** Held at a constant angle with an honest gyro, it should settle there. */
static void test_converges_to_constant_angle(void)
{
    KalmanFilter_t kf;
    Kalman_Init(&kf);
    const float dt = 1.0f / 500.0f;

    float out = 0.0f;
    for (int i = 0; i < 5000; i++)
        out = Kalman_Update(&kf, 30.0f, 0.0f, dt);

    CHECK_NEAR(out, 30.0f, 0.5f, "did not converge to the measured angle");
}

/**
 * The reason the bias state exists. Feed a gyro with a constant 2.0
 * deg/s offset while the true angle is fixed, and the filter should
 * learn the offset instead of letting the angle run away.
 */
static void test_estimates_constant_gyro_bias(void)
{
    KalmanFilter_t kf;
    Kalman_Init(&kf);
    const float dt = 1.0f / 500.0f;
    const float bias = 2.0f;

    float out = 0.0f;
    for (int i = 0; i < 20000; i++)
        out = Kalman_Update(&kf, 0.0f, bias, dt);

    CHECK_NEAR(kf.bias, bias, 0.25f, "gyro bias not learned");
    CHECK_NEAR(out, 0.0f, 0.5f, "angle drifted despite a fixed true angle");
}

/** Variances are variances: never negative, never NaN. */
static void test_covariance_stays_sane(void)
{
    KalmanFilter_t kf;
    Kalman_Init(&kf);
    const float dt = 1.0f / 500.0f;
    rng_state = 7u;

    for (int i = 0; i < 10000; i++) {
        float a = (float)((rng_next() - 0.5) * 90.0);
        float g = (float)((rng_next() - 0.5) * 300.0);
        Kalman_Update(&kf, a, g, dt);

        CHECK(isfinite(kf.angle) && isfinite(kf.bias), "state went non-finite at step %d", i);
        CHECK(kf.P[0][0] >= 0.0f, "P[0][0] negative (%g) at step %d", kf.P[0][0], i);
        CHECK(kf.P[1][1] >= 0.0f, "P[1][1] negative (%g) at step %d", kf.P[1][1], i);
    }
}

/**
 * The sharp one.
 *
 * P is a covariance matrix, so it must stay symmetric. That is not a
 * stylistic preference, it is what makes it a covariance. Work the
 * algebra through: after the predict step P[0][1] and P[1][0] are
 * updated identically, so if they start equal they stay equal. In the
 * update step P[0][1] becomes P01*(1-K0), and P[1][0] becomes
 * P10 - K1*P00, and since K1 = P10/S = P01/S those are the same
 * value. So an exactly symmetric P is an invariant of this filter.
 *
 * It is also an invariant that an in-place covariance update breaks,
 * because P[1][0] and P[1][1] then read P[0][0] and P[0][1] values
 * that have already been scaled by (1-K0). That is what this test is
 * here to catch, and it catches it at a tolerance tight enough that
 * no amount of float rounding explains the failure.
 */
static void test_covariance_stays_symmetric(void)
{
    KalmanFilter_t kf;
    Kalman_Init(&kf);
    const float dt = 1.0f / 500.0f;
    rng_state = 99u;

    for (int i = 0; i < 20000; i++) {
        float a = (float)((rng_next() - 0.5) * 60.0);
        float g = (float)((rng_next() - 0.5) * 100.0 + 2.0);
        Kalman_Update(&kf, a, g, dt);

        CHECK_NEAR(kf.P[0][1], kf.P[1][0], 1e-9f,
                   "covariance lost symmetry at step %d", i);
    }
}

/** dt is a parameter now, so the filter must behave at other rates. */
static void test_works_at_a_different_rate(void)
{
    KalmanFilter_t kf;
    Kalman_Init(&kf);
    const float dt = 1.0f / 100.0f;

    float out = 0.0f;
    for (int i = 0; i < 2000; i++)
        out = Kalman_Update(&kf, -15.0f, 0.0f, dt);

    CHECK_NEAR(out, -15.0f, 0.5f, "did not converge at 100 Hz");
}

int main(void)
{
    printf("kalman filter tests\n");
    RUN(test_init_zeroes_state);
    RUN(test_matches_reference_implementation);
    RUN(test_converges_to_constant_angle);
    RUN(test_estimates_constant_gyro_bias);
    RUN(test_covariance_stays_sane);
    RUN(test_covariance_stays_symmetric);
    RUN(test_works_at_a_different_rate);

    printf("\n%d tests, %d failed\n", tests_run, tests_failed);
    return tests_failed ? 1 : 0;
}
