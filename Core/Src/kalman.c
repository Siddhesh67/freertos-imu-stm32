/**
 * kalman.c - 2-state Kalman filter for tilt angle and gyro bias.
 *
 * State: [angle, bias]. The accelerometer supplies a noisy absolute
 * angle; the gyro supplies a rate that drifts. The filter trusts the
 * gyro over short intervals and the accelerometer over long ones, and
 * estimates the gyro bias as a state so that drift is corrected
 * rather than accumulated.
 *
 * No HAL, FreeRTOS or CMSIS dependencies: this compiles and runs on a
 * host, which is what tests/test_kalman.c exercises in CI.
 */
#include "kalman.h"

void Kalman_Init(KalmanFilter_t *kf)
{
    kf->angle   = 0.0f;
    kf->bias    = 0.0f;
    kf->P[0][0] = 0.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 0.0f;
}

float Kalman_Update(KalmanFilter_t *kf, float newAngle, float newRate, float dt)
{
    const float Q_angle   = KALMAN_Q_ANGLE;
    const float Q_bias    = KALMAN_Q_BIAS;
    const float R_measure = KALMAN_R_MEASURE;

    /* ---- Predict ------------------------------------------------
     * Project the state forward using the bias-corrected rate, then
     * grow the covariance by the process noise.
     */
    float rate = newRate - kf->bias;
    kf->angle += dt * rate;

    kf->P[0][0] += dt * (dt * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += Q_bias * dt;

    /* ---- Update -------------------------------------------------
     * Innovation, gain, then correct state and covariance.
     */
    float S  = kf->P[0][0] + R_measure;   /* innovation covariance */
    float K0 = kf->P[0][0] / S;           /* gain, angle           */
    float K1 = kf->P[1][0] / S;           /* gain, bias            */

    float y = newAngle - kf->angle;       /* innovation            */
    kf->angle += K0 * y;
    kf->bias  += K1 * y;

    /* The covariance update is P = (I - K H) P, and every element on
     * the right-hand side must be the PRE-update covariance.
     *
     * Writing these four lines in place reads P[0][0] and P[0][1]
     * back after they have already been scaled by (1 - K0), so the
     * bottom row is wrong by that factor. P then stops being
     * symmetric, which means it is no longer a covariance matrix.
     *
     * At this tuning K0 is around 0.01, so the error in the angle and
     * bias outputs is negligible, which is exactly why it survived
     * code review and bench testing. It grows with the gain: at
     * K0 ~ 0.26 the asymmetry is three orders of magnitude larger.
     * Symmetry is the invariant tests/test_kalman.c checks, because
     * it fails cleanly while the output does not.
     *
     * Snapshot first.
     */
    const float P00 = kf->P[0][0];
    const float P01 = kf->P[0][1];

    kf->P[0][0] -= K0 * P00;
    kf->P[0][1] -= K0 * P01;
    kf->P[1][0] -= K1 * P00;
    kf->P[1][1] -= K1 * P01;

    return kf->angle;
}
