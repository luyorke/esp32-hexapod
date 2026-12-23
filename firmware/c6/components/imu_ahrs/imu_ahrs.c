#include "imu_ahrs.h"
#include "qmi8658a.h"
#include "cerebellum_protocol.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "imu_ahrs";

#define SAMPLE_HZ       100
#define TELEMETRY_HZ    50
#define TELEMETRY_DIV   (SAMPLE_HZ / TELEMETRY_HZ)   /* = 2 */

/* ================================================================
 *  Madgwick AHRS — 6-axis (accel + gyro, no magnetometer)
 *
 *  Reference: S. Madgwick, "An efficient orientation filter for
 *  inertial and inertial/magnetic sensor arrays", 2010.
 * ================================================================ */

void imu_ahrs_init(imu_ahrs_t *ahrs, float sample_hz, float beta)
{
    memset(ahrs, 0, sizeof(*ahrs));
    ahrs->q0 = 1.0f;  /* identity quaternion */
    ahrs->q1 = 0.0f;
    ahrs->q2 = 0.0f;
    ahrs->q3 = 0.0f;
    ahrs->beta = beta;
    ahrs->sample_period = 1.0f / sample_hz;
}

static bool normalize3(float *x, float *y, float *z)
{
    float norm = (*x * *x) + (*y * *y) + (*z * *z);
    if (norm < 1.0e-12f || !isfinite(norm)) {
        return false;
    }

    float inv_norm = 1.0f / sqrtf(norm);
    *x *= inv_norm;
    *y *= inv_norm;
    *z *= inv_norm;
    return true;
}

static bool normalize4(float *w, float *x, float *y, float *z)
{
    float norm = (*w * *w) + (*x * *x) + (*y * *y) + (*z * *z);
    if (norm < 1.0e-12f || !isfinite(norm)) {
        return false;
    }

    float inv_norm = 1.0f / sqrtf(norm);
    *w *= inv_norm;
    *x *= inv_norm;
    *y *= inv_norm;
    *z *= inv_norm;
    return true;
}

void imu_ahrs_update(imu_ahrs_t *ahrs,
                     float gx, float gy, float gz,
                     float ax, float ay, float az)
{
    float q0 = ahrs->q0, q1 = ahrs->q1, q2 = ahrs->q2, q3 = ahrs->q3;
    float beta = ahrs->beta;

    /* Remove gyro bias */
    gx -= ahrs->gyro_bias_x;
    gy -= ahrs->gyro_bias_y;
    gz -= ahrs->gyro_bias_z;

    /* Normalize accelerometer. In the protocol NED frame, a level stationary
     * sensor reports about [0, 0, -1g] because accelerometers measure
     * specific force opposite gravity. */
    if (!normalize3(&ax, &ay, &az)) {
        return;
    }

    /* Gradient descent step — accelerometer only (no magnetometer)
     *
     * Objective function f = [ 2*(q1*q3 - q0*q2) - ax,
     *                          2*(q0*q1 + q2*q3) - ay,
     *                          2*(0.5 - q1^2 - q2^2) - az ]
     * Jacobian is 3x4.
     * Gradient ∇f = J^T * f
     */
    float grav_x = -(2.0f * (q1 * q3 - q0 * q2));
    float grav_y = -(2.0f * (q0 * q1 + q2 * q3));
    float grav_z = -(2.0f * (0.5f - q1 * q1 - q2 * q2));
    float f1 = grav_x - ax;
    float f2 = grav_y - ay;
    float f3 = grav_z - az;

    /* J^T * f */
    float jt_f0 = -2.0f * q2 * f1 + 2.0f * q1 * f2;
    float jt_f1 =  2.0f * q3 * f1 + 2.0f * q0 * f2 - 4.0f * q1 * f3;
    float jt_f2 = -2.0f * q0 * f1 + 2.0f * q3 * f2 - 4.0f * q2 * f3;
    float jt_f3 =  2.0f * q1 * f1 + 2.0f * q2 * f2;

    /* Normalize gradient. Skip the correction when accel already matches the
     * estimated gravity vector to avoid 0-vector normalization artifacts. */
    if (normalize4(&jt_f0, &jt_f1, &jt_f2, &jt_f3)) {
        jt_f0 *= -beta;
        jt_f1 *= -beta;
        jt_f2 *= -beta;
        jt_f3 *= -beta;
    } else {
        jt_f0 = 0.0f;
        jt_f1 = 0.0f;
        jt_f2 = 0.0f;
        jt_f3 = 0.0f;
    }

    /* Integrate: q_dot = 0.5*q⊗ω + gradient_correction */
    float q_dot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) + jt_f0;
    float q_dot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) + jt_f1;
    float q_dot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) + jt_f2;
    float q_dot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) + jt_f3;

    float dt = ahrs->sample_period;
    q0 += q_dot0 * dt;
    q1 += q_dot1 * dt;
    q2 += q_dot2 * dt;
    q3 += q_dot3 * dt;

    /* Normalize quaternion */
    if (normalize4(&q0, &q1, &q2, &q3)) {
        ahrs->q0 = q0;
        ahrs->q1 = q1;
        ahrs->q2 = q2;
        ahrs->q3 = q3;
    }
}

void imu_ahrs_get_euler(const imu_ahrs_t *ahrs,
                        float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    float q0 = ahrs->q0, q1 = ahrs->q1, q2 = ahrs->q2, q3 = ahrs->q3;

    /* Roll: rotation around X-axis */
    float sinr = 2.0f * (q0 * q1 + q2 * q3);
    float cosr = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    *roll_deg = atan2f(sinr, cosr) * 57.295779513f;

    /* Pitch: rotation around Y-axis */
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f) {
        *pitch_deg = copysignf(90.0f, sinp);
    } else {
        *pitch_deg = asinf(sinp) * 57.295779513f;
    }

    /* Yaw: rotation around Z-axis (drifts without magnetometer!) */
    float siny = 2.0f * (q0 * q3 + q1 * q2);
    float cosy = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    *yaw_deg = atan2f(siny, cosy) * 57.295779513f;
}

float imu_ahrs_get_yaw_rate_deg_s(float gyro_z_rad_s)
{
    /* gyro Z is already in rad/s around Z axis, convert to deg/s */
    /* Right turn = positive per protocol §4.2 */
    return gyro_z_rad_s * 57.295779513f;
}

void imu_ahrs_get_linear_accel_mg(const imu_ahrs_t *ahrs,
                                  float ax, float ay, float az,
                                  float *lin_x_mg, float *lin_y_mg, float *lin_z_mg)
{
    float q0 = ahrs->q0, q1 = ahrs->q1, q2 = ahrs->q2, q3 = ahrs->q3;

    /* Rotate the level-state accelerometer vector [0, 0, -1] by inverse of
     * the sensor quaternion. Then subtract it from the measured acceleration.
     *
     * gravity_sensor = R(q)^T * [0, 0, 1] = R(q^{-1}) * [0, 0, 1]
     *
     * With quaternion conjugate (q0, -q1, -q2, -q3), gravity_sensor =:
     */
    float grav_x = -(2.0f * (q1 * q3 - q0 * q2));
    float grav_y = -(2.0f * (q2 * q3 + q0 * q1));
    float grav_z = -(q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);

    /* Assume gravity magnitude = 1g = 9.80665 m/s^2.
     * ax/ay/az are in m/s^2, grav is unit-less, so multiply: */
    *lin_x_mg = (ax - grav_x * 9.80665f) * 101.9716213f;  /* m/s^2 → milli-g */
    *lin_y_mg = (ay - grav_y * 9.80665f) * 101.9716213f;
    *lin_z_mg = (az - grav_z * 9.80665f) * 101.9716213f;
}

/* ================================================================
 *  IMU Telemetry Task
 * ================================================================ */

static TaskHandle_t  s_telemetry_task = NULL;
static bool          s_telemetry_running = false;
static bool          s_send_raw = false;
static SemaphoreHandle_t s_ahrs_mutex = NULL;
static imu_ahrs_t    s_ahrs;

/* Latest telemetry output (for external queries) */
static float s_latest_roll_deg  = 0.0f;
static float s_latest_pitch_deg = 0.0f;
static float s_latest_yaw_rate  = 0.0f;
static float s_latest_ax_mg = 0.0f;
static float s_latest_ay_mg = 0.0f;
static float s_latest_az_mg = 0.0f;

void imu_telemetry_get_latest(float *roll_deg, float *pitch_deg,
                              float *yaw_rate_dps,
                              float *accel_x_mg, float *accel_y_mg,
                              float *accel_z_mg)
{
    if (!s_ahrs_mutex) {
        if (roll_deg)     *roll_deg     = s_latest_roll_deg;
        if (pitch_deg)    *pitch_deg    = s_latest_pitch_deg;
        if (yaw_rate_dps) *yaw_rate_dps = s_latest_yaw_rate;
        if (accel_x_mg)   *accel_x_mg   = s_latest_ax_mg;
        if (accel_y_mg)   *accel_y_mg   = s_latest_ay_mg;
        if (accel_z_mg)   *accel_z_mg   = s_latest_az_mg;
        return;
    }

    xSemaphoreTake(s_ahrs_mutex, portMAX_DELAY);
    if (roll_deg)     *roll_deg     = s_latest_roll_deg;
    if (pitch_deg)    *pitch_deg    = s_latest_pitch_deg;
    if (yaw_rate_dps) *yaw_rate_dps = s_latest_yaw_rate;
    if (accel_x_mg)   *accel_x_mg   = s_latest_ax_mg;
    if (accel_y_mg)   *accel_y_mg   = s_latest_ay_mg;
    if (accel_z_mg)   *accel_z_mg   = s_latest_az_mg;
    xSemaphoreGive(s_ahrs_mutex);
}

void imu_telemetry_get_ahrs(imu_ahrs_t *out_ahrs)
{
    if (!out_ahrs) return;
    if (!s_ahrs_mutex) {
        memcpy(out_ahrs, &s_ahrs, sizeof(imu_ahrs_t));
        return;
    }

    xSemaphoreTake(s_ahrs_mutex, portMAX_DELAY);
    memcpy(out_ahrs, &s_ahrs, sizeof(imu_ahrs_t));
    xSemaphoreGive(s_ahrs_mutex);
}

static void telemetry_task(void *arg)
{
    int sample_count = 0;

    /* 100Hz sampling period in microseconds */
    const uint32_t period_us = 1000000 / SAMPLE_HZ;
    int64_t next_wake = esp_timer_get_time();

    while (s_telemetry_running) {
        /* Read IMU */
        qmi8658a_data_t imu_data;
        if (!qmi8658a_read(&imu_data)) {
            ESP_LOGW(TAG, "IMU read failed, retrying...");
            vTaskDelay(pdMS_TO_TICKS(1));
            next_wake = esp_timer_get_time() + period_us;
            continue;
        }

        /* Update AHRS */
        xSemaphoreTake(s_ahrs_mutex, portMAX_DELAY);
        imu_ahrs_update(&s_ahrs,
                        imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z,
                        imu_data.accel_x, imu_data.accel_y, imu_data.accel_z);
        xSemaphoreGive(s_ahrs_mutex);

        sample_count++;

        /* Output at TELEMETRY_HZ rate (every TELEMETRY_DIV samples) */
        if (sample_count % TELEMETRY_DIV == 0) {
            /* Get Euler angles */
            float roll, pitch, yaw;
            xSemaphoreTake(s_ahrs_mutex, portMAX_DELAY);
            imu_ahrs_get_euler(&s_ahrs, &roll, &pitch, &yaw);
            xSemaphoreGive(s_ahrs_mutex);

            float yaw_rate = imu_ahrs_get_yaw_rate_deg_s(imu_data.gyro_z);

            /* Get linear acceleration in milli-g */
            float lin_x, lin_y, lin_z;
            imu_ahrs_get_linear_accel_mg(&s_ahrs,
                                         imu_data.accel_x,
                                         imu_data.accel_y,
                                         imu_data.accel_z,
                                         &lin_x, &lin_y, &lin_z);

            /* Store latest values */
            xSemaphoreTake(s_ahrs_mutex, portMAX_DELAY);
            s_latest_roll_deg  = roll;
            s_latest_pitch_deg = pitch;
            s_latest_yaw_rate  = yaw_rate;
            s_latest_ax_mg = lin_x;
            s_latest_ay_mg = lin_y;
            s_latest_az_mg = lin_z;
            xSemaphoreGive(s_ahrs_mutex);

            /* Build IMU_TELEMETRY binary frame (28 bytes, per §4.2) */
            uint8_t payload[28];
            uint32_t ts = imu_data.timestamp_ms;
            memcpy(&payload[0],  &ts,   4);   /* timestamp_ms uint32 LE */
            memcpy(&payload[4],  &roll,  4);   /* roll_deg float32 LE */
            memcpy(&payload[8],  &pitch, 4);   /* pitch_deg float32 LE */
            memcpy(&payload[12], &yaw_rate, 4); /* yaw_rate_dps float32 LE */
            memcpy(&payload[16], &lin_x,  4);   /* accel_x_mg float32 LE */
            memcpy(&payload[20], &lin_y,  4);   /* accel_y_mg float32 LE */
            memcpy(&payload[24], &lin_z,  4);   /* accel_z_mg float32 LE */

            cerebellum_send_binary(BIN_TYPE_IMU_TELEMETRY, payload, 28);

            /* Optionally send raw (unfiltered) IMU data */
            if (s_send_raw) {
                /* IMU_RAW: 28-byte layout per protocol §4.6.
                 * Uses raw sensor data before AHRS fusion — roll/pitch
                 * fields reserved (no attitude estimate without filter). */
                uint8_t raw_payload[28];
                float reserved   = 0.0f;
                float raw_gz_dps = imu_data.gyro_z * 57.295779513f;
                float raw_ax_mg  = imu_data.accel_x * 101.9716213f;
                float raw_ay_mg  = imu_data.accel_y * 101.9716213f;
                float raw_az_mg  = imu_data.accel_z * 101.9716213f;
                memcpy(&raw_payload[0],  &ts,         4);
                memcpy(&raw_payload[4],  &reserved,   4);
                memcpy(&raw_payload[8],  &reserved,   4);
                memcpy(&raw_payload[12], &raw_gz_dps, 4);
                memcpy(&raw_payload[16], &raw_ax_mg,  4);
                memcpy(&raw_payload[20], &raw_ay_mg,  4);
                memcpy(&raw_payload[24], &raw_az_mg,  4);
                cerebellum_send_binary(BIN_TYPE_IMU_RAW, raw_payload, 28);
            }
        }

        /* Maintain exact timing */
        next_wake += period_us;
        int64_t now = esp_timer_get_time();
        if (next_wake > now) {
            vTaskDelay(pdMS_TO_TICKS((next_wake - now) / 1000));
        } else {
            /* We're behind schedule, reset timing */
            next_wake = now + period_us;
        }
    }

    vTaskDelete(NULL);
}

void imu_telemetry_start(bool enable_raw)
{
    if (s_telemetry_running) return;

    s_send_raw = enable_raw;

    /* Create mutex if not already present (survives stop/start cycles) */
    if (s_ahrs_mutex == NULL) {
        s_ahrs_mutex = xSemaphoreCreateMutex();
    }

    /* Initialize AHRS with beta=0.08 at 100Hz */
    imu_ahrs_init(&s_ahrs, (float)SAMPLE_HZ, 0.08f);

    /* Calibrate gyro bias (200 samples @ ~100Hz ≈ 2 seconds) */
    float bias_x, bias_y, bias_z;
    if (qmi8658a_read_gyro_bias(&bias_x, &bias_y, &bias_z, 200)) {
        s_ahrs.gyro_bias_x = bias_y;       /* Chip Y → Proto X (forward) */
        s_ahrs.gyro_bias_y = bias_x;       /* Chip X → Proto Y (right) */
        s_ahrs.gyro_bias_z = -bias_z;      /* -Chip Z → Proto Z (down) */
    }

    s_telemetry_running = true;

    xTaskCreatePinnedToCore(telemetry_task, "imu_telem", 4096,
                            NULL, 12, &s_telemetry_task, 0);

    ESP_LOGI(TAG, "Telemetry started: %dHz sample, %dHz output", SAMPLE_HZ, TELEMETRY_HZ);
}

void imu_telemetry_stop(void)
{
    if (!s_telemetry_running) return;
    s_telemetry_running = false;
    /* Task will self-delete on next loop iteration.
     * Mutex intentionally kept alive — deleting it here would race
     * with the old telemetry_task that may still be using it. */
    s_telemetry_task = NULL;
}
