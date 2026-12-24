/**
 * kalman.h - 2-state Kalman filter for tilt angle and gyro bias.
 *
 * Deliberately free of HAL, FreeRTOS and CMSIS dependencies so the
 * filter can be compiled and tested on a host machine. See
 * tests/test_kalman.c.
 *
 * State vector: [angle, bias]
 *   angle - estimated tilt, degrees
 *   bias  - estimated gyroscope bias, degrees/second
 *
 * Measurement: an accelerometer-derived angle.
 * Control:     a gyroscope rate, which the bias term corrects.
 */
#ifndef KALMAN_H
#define KALMAN_H

typedef struct {
    float angle;    /* estimated angle, degrees                 */
    float bias;     /* estimated gyro bias, degrees/second      */
    float P[2][2];  /* error covariance                         */
} KalmanFilter_t;

/* Tuning. Exposed so tests can assert against the same constants
 * the firmware uses rather than copies of them. */
#define KALMAN_Q_ANGLE   0.001f
#define KALMAN_Q_BIAS    0.003f
#define KALMAN_R_MEASURE 0.03f

/** Zero the state and the covariance. */
void Kalman_Init(KalmanFilter_t *kf);

/**
 * One predict/update cycle.
 *
 * @param kf        filter state, modified in place
 * @param newAngle  measured angle from the accelerometer, degrees
 * @param newRate   measured angular rate from the gyro, degrees/second
 * @param dt        time since the previous call, seconds
 * @return          the updated angle estimate, degrees
 *
 * dt is a parameter rather than a compile-time constant so that the
 * sampling rate can change without touching this file, and so tests
 * can exercise several rates.
 */
float Kalman_Update(KalmanFilter_t *kf, float newAngle, float newRate, float dt);

#endif /* KALMAN_H */
