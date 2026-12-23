#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/i2c.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  QMI8658A register map
 * ================================================================ */

/* I2C addresses */
#define QMI8658A_ADDR_0  0x6A  /* AD0 pin low */
#define QMI8658A_ADDR_1  0x6B  /* AD0 pin high */

/* WHO_AM_I */
#define QMI8658A_REG_WHO_AM_I      0x00
#define QMI8658A_WHO_AM_I_VAL      0x05

/* Control registers */
#define QMI8658A_REG_REVISION_ID   0x01
#define QMI8658A_REG_CTRL1         0x02  /* SPI/I2C config */
#define QMI8658A_REG_CTRL2         0x03  /* Accel config */
#define QMI8658A_REG_CTRL3         0x04  /* Gyro config */
#define QMI8658A_REG_CTRL4         0x05  /* Magnetometer config (external) */
#define QMI8658A_REG_CTRL5         0x06  /* Low-pass filter config */
#define QMI8658A_REG_CTRL6         0x07  /* Attitude engine config */
#define QMI8658A_REG_CTRL7         0x08  /* Sensor enable */
#define QMI8658A_REG_CTRL8         0x09  /* Motion detection config */
#define QMI8658A_REG_CTRL9         0x0A  /* Command register */

/* Status */
#define QMI8658A_REG_STATUS0       0x2E  /* Data ready status */
#define QMI8658A_REG_STATUS1       0x2F  /* Interrupt status */

/* Timestamp */
#define QMI8658A_REG_TIMESTAMP_L   0x30
#define QMI8658A_REG_TIMESTAMP_M   0x31
#define QMI8658A_REG_TIMESTAMP_H   0x32

/* Temperature */
#define QMI8658A_REG_TEMP_L        0x33
#define QMI8658A_REG_TEMP_H        0x34

/* Accelerometer data (low byte first, then high) */
#define QMI8658A_REG_AX_L          0x35
#define QMI8658A_REG_AX_H          0x36
#define QMI8658A_REG_AY_L          0x37
#define QMI8658A_REG_AY_H          0x38
#define QMI8658A_REG_AZ_L          0x39
#define QMI8658A_REG_AZ_H          0x3A

/* Gyroscope data */
#define QMI8658A_REG_GX_L          0x3B
#define QMI8658A_REG_GX_H          0x3C
#define QMI8658A_REG_GY_L          0x3D
#define QMI8658A_REG_GY_H          0x3E
#define QMI8658A_REG_GZ_L          0x3F
#define QMI8658A_REG_GZ_H          0x40

/* ---- CTRL2: Accel range (bits[7:4]) + ODR (bits[3:0]) ---- */
#define QMI8658A_CTRL2_ACC_2G      (0x00 << 4)
#define QMI8658A_CTRL2_ACC_4G      (0x01 << 4)
#define QMI8658A_CTRL2_ACC_8G      (0x02 << 4)
#define QMI8658A_CTRL2_ACC_16G     (0x03 << 4)

#define QMI8658A_CTRL2_ACC_ODR_8000   0x00
#define QMI8658A_CTRL2_ACC_ODR_4000   0x01
#define QMI8658A_CTRL2_ACC_ODR_2000   0x02
#define QMI8658A_CTRL2_ACC_ODR_1000   0x03

/* ---- CTRL3: Gyro range (bits[7:4]) + ODR (bits[3:0]) ---- */
#define QMI8658A_CTRL3_GYRO_16DPS     (0x00 << 4)
#define QMI8658A_CTRL3_GYRO_32DPS     (0x01 << 4)
#define QMI8658A_CTRL3_GYRO_64DPS     (0x02 << 4)
#define QMI8658A_CTRL3_GYRO_128DPS    (0x03 << 4)
#define QMI8658A_CTRL3_GYRO_256DPS    (0x04 << 4)
#define QMI8658A_CTRL3_GYRO_512DPS    (0x05 << 4)
#define QMI8658A_CTRL3_GYRO_1024DPS   (0x06 << 4)
#define QMI8658A_CTRL3_GYRO_2048DPS   (0x07 << 4)

#define QMI8658A_CTRL3_GYR_ODR_8000   0x00
#define QMI8658A_CTRL3_GYR_ODR_4000   0x01
#define QMI8658A_CTRL3_GYR_ODR_2000   0x02
#define QMI8658A_CTRL3_GYR_ODR_1000   0x03

/* ---- CTRL5: Low-pass filter ---- */
#define QMI8658A_CTRL5_ACC_LPF_EN     (1 << 0)
#define QMI8658A_CTRL5_GYR_LPF_EN     (1 << 4)

/* ---- CTRL7: Sensor enable ---- */
#define QMI8658A_CTRL7_ACC_EN        (1 << 0)
#define QMI8658A_CTRL7_GYRO_EN       (1 << 1)
#define QMI8658A_CTRL7_MAG_EN        (1 << 2)
#define QMI8658A_CTRL7_AE_EN         (1 << 3)

/* ---- STATUS0: Data ready flags ---- */
#define QMI8658A_STATUS0_ACC_READY   (1 << 0)
#define QMI8658A_STATUS0_GYR_READY   (1 << 1)

/* ================================================================
 *  Data structures
 * ================================================================ */

typedef struct {
    float accel_x;    /* m/s^2 */
    float accel_y;
    float accel_z;
    float gyro_x;     /* rad/s */
    float gyro_y;
    float gyro_z;
    float temp_c;     /* temperature in Celsius */
    uint32_t timestamp_ms;
} qmi8658a_data_t;

/* ================================================================
 *  Public API
 * ================================================================ */

/**
 * Initialize QMI8658A on the given I2C bus.
 * @param i2c_num    I2C port number (I2C_NUM_0 or I2C_NUM_1)
 * @param i2c_addr   7-bit I2C address (QMI8658A_ADDR_0 or QMI8658A_ADDR_1)
 * @param sda_pin    GPIO for SDA
 * @param scl_pin    GPIO for SCL
 * @return true on success, false if WHO_AM_I check fails
 */
bool qmi8658a_init(i2c_port_t i2c_num, uint8_t i2c_addr,
                   gpio_num_t sda_pin, gpio_num_t scl_pin);

/**
 * Read all sensor data (accel + gyro + temp).
 * Returns true on success.
 */
bool qmi8658a_read(qmi8658a_data_t *data);

/**
 * Read gyro data for a configurable number of samples and average them.
 * Used for bias calibration.
 */
bool qmi8658a_read_gyro_bias(float *bias_x, float *bias_y, float *bias_z, int samples);

/**
 * Get the configured I2C bus and address (useful for other components on same bus).
 */
i2c_port_t qmi8658a_get_i2c_bus(void);
SemaphoreHandle_t qmi8658a_get_i2c_mutex(void);

#ifdef __cplusplus
}
#endif
