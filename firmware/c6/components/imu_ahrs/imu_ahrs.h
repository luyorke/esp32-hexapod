#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Madgwick AHRS filter for 6-axis IMU (accel + gyro, no magnetometer)
 * ================================================================ */

typedef struct {
    /* Quaternion */
    float q0, q1, q2, q3;

    /* Gyro bias (rad/s) */
    float gyro_bias_x;
    float gyro_bias_y;
    float gyro_bias_z;

    /* Filter gain (default 0.1, lower = smoother but slower) */
    float beta;

    /* Sample period in seconds */
    float sample_period;
} imu_ahrs_t;

/**
 * Initialize the AHRS filter.
 * @param ahrs       Filter state to initialize
 * @param sample_hz  Sample rate in Hz
 * @param beta       Filter gain (typical: 0.04-0.1 for 100Hz, lower = smoother)
 */
void imu_ahrs_init(imu_ahrs_t *ahrs, float sample_hz, float beta);

/**
 * Update the filter with new sensor readings.
 *
 * @param gx, gy, gz   Gyroscope readings in rad/s
 * @param ax, ay, az   Accelerometer readings in m/s^2 (will be normalized internally)
 *
 * The coordinate system must already be remapped to:
 *   X = forward, Y = right, Z = down
 * per protocol.md §4.2
 */
void imu_ahrs_update(imu_ahrs_t *ahrs,
                     float gx, float gy, float gz,
                     float ax, float ay, float az);

/**
 * Compute Euler angles from the current quaternion.
 *
 * @param roll_deg    Output: roll angle in degrees (right side up = positive)
 * @param pitch_deg   Output: pitch angle in degrees (nose up = positive)
 * @param yaw_deg     Output: yaw angle in degrees (right turn = positive — but drifts without mag)
 */
void imu_ahrs_get_euler(const imu_ahrs_t *ahrs,
                        float *roll_deg, float *pitch_deg, float *yaw_deg);

/**
 * Compute yaw rate (angular velocity around Z axis) in deg/s.
 * This is gyro_z converted to degrees — not the derivative of yaw angle.
 */
float imu_ahrs_get_yaw_rate_deg_s(float gyro_z_rad_s);

/**
 * Get linear acceleration in milli-g (after gravity removal).
 */
void imu_ahrs_get_linear_accel_mg(const imu_ahrs_t *ahrs,
                                  float ax, float ay, float az,
                                  float *lin_x_mg, float *lin_y_mg, float *lin_z_mg);

/* ================================================================
 *  IMU Telemetry Task
 * ================================================================ */

/**
 * Start the IMU telemetry task.
 *
 * Reads QMI8658A at 100Hz, runs AHRS, sends IMU_TELEMETRY binary frames
 * at 50Hz to the cerebellum (per protocol.md §4.2).
 *
 * Also sends IMU_RAW frames at 50Hz if raw_enabled is true.
 *
 * @param enable_raw  Also send IMU_RAW (type 0x04) frames
 */
void imu_telemetry_start(bool enable_raw);

/**
 * Stop the IMU telemetry task.
 */
void imu_telemetry_stop(void);

/**
 * Get the latest AHRS state (thread-safe copy).
 */
void imu_telemetry_get_ahrs(imu_ahrs_t *out_ahrs);

/**
 * Get the latest IMU raw data.
 */
void imu_telemetry_get_latest(float *roll_deg, float *pitch_deg,
                              float *yaw_rate_dps,
                              float *accel_x_mg, float *accel_y_mg, float *accel_z_mg);

#ifdef __cplusplus
}
#endif
