#include "qmi8658a.h"
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "qmi8658a";

static i2c_port_t  s_i2c_num  = I2C_NUM_0;
static uint8_t     s_i2c_addr = QMI8658A_ADDR_0;
static bool             s_initialized = false;
static bool             s_i2c_installed = false;
static SemaphoreHandle_t s_i2c_mutex = NULL;

/* Accel sensitivity: ±8g → 4096 LSB/g → 1 LSB = 9.80665/4096 m/s^2 */
#define ACCEL_SENSITIVITY_8G  (9.80665f / 4096.0f)

/* Gyro sensitivity: QMI8658A ±2048dps → 16.0 LSB/dps → 1 LSB = PI/(180*16) rad/s */
#define GYRO_SENSITIVITY_2048DPS (3.141592653589793f / (180.0f * 16.0f))

/* ================================================================
 *  I2C helpers
 * ================================================================ */

static bool i2c_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    esp_err_t ret = i2c_master_write_to_device(s_i2c_num, s_i2c_addr,
                                                buf, 2, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C write reg 0x%02X failed: %d", reg, ret);
        return false;
    }
    return true;
}

static bool i2c_read_reg(uint8_t reg, uint8_t *val)
{
    esp_err_t ret = i2c_master_write_read_device(s_i2c_num, s_i2c_addr,
                                                  &reg, 1, val, 1,
                                                  pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C read reg 0x%02X failed: %d", reg, ret);
        return false;
    }
    return true;
}

static bool i2c_read_multi(uint8_t start_reg, uint8_t *buf, size_t len)
{
    esp_err_t ret = i2c_master_write_read_device(s_i2c_num, s_i2c_addr,
                                                  &start_reg, 1, buf, len,
                                                  pdMS_TO_TICKS(200));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C read multi from 0x%02X failed: %d", start_reg, ret);
        return false;
    }
    return true;
}

/* ================================================================
 *  Public API
 * ================================================================ */

i2c_port_t qmi8658a_get_i2c_bus(void)
{
    return s_i2c_num;
}

SemaphoreHandle_t qmi8658a_get_i2c_mutex(void)
{
    return s_i2c_mutex;
}

bool qmi8658a_init(i2c_port_t i2c_num, uint8_t i2c_addr,
                   gpio_num_t sda_pin, gpio_num_t scl_pin)
{
    s_i2c_num  = i2c_num;
    s_i2c_addr = i2c_addr;

    if (!s_i2c_mutex) s_i2c_mutex = xSemaphoreCreateMutex();

    /* Configure I2C (once) */
    if (!s_i2c_installed) {
        i2c_config_t i2c_cfg = {
            .mode          = I2C_MODE_MASTER,
            .sda_io_num    = sda_pin,
            .scl_io_num    = scl_pin,
            .sda_pullup_en = GPIO_PULLUP_ENABLE,
            .scl_pullup_en = GPIO_PULLUP_ENABLE,
            .master.clk_speed = 400000,
            .clk_flags     = 0,
        };
        ESP_ERROR_CHECK(i2c_param_config(i2c_num, &i2c_cfg));
        ESP_ERROR_CHECK(i2c_driver_install(i2c_num, I2C_MODE_MASTER, 0, 0, 0));
        s_i2c_installed = true;
    }

    /* Check WHO_AM_I */
    uint8_t whoami = 0;
    if (!i2c_read_reg(QMI8658A_REG_WHO_AM_I, &whoami)) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I — check wiring/power");
        return false;
    }
    if (whoami != QMI8658A_WHO_AM_I_VAL) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: got 0x%02X, expected 0x%02X",
                 whoami, QMI8658A_WHO_AM_I_VAL);
        return false;
    }
    ESP_LOGI(TAG, "Device found at 0x%02X, WHO_AM_I=0x%02X", i2c_addr, whoami);

    /* Soft reset via CTRL1=0xB6 */
    i2c_write_reg(QMI8658A_REG_CTRL1, 0xB6);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Enable address auto-increment (CTRL1 bit6=1, keep I2C mode) */
    i2c_write_reg(QMI8658A_REG_CTRL1, 0x40);

    /* Disable sensors before configuration */
    i2c_write_reg(QMI8658A_REG_CTRL7, 0x00);

    /* CTRL2: ±8g, 1000Hz ODR */
    i2c_write_reg(QMI8658A_REG_CTRL2,
                  QMI8658A_CTRL2_ACC_8G | QMI8658A_CTRL2_ACC_ODR_1000);
    /* CTRL3: ±2048dps, 1000Hz ODR */
    i2c_write_reg(QMI8658A_REG_CTRL3,
                  QMI8658A_CTRL3_GYRO_2048DPS | QMI8658A_CTRL3_GYR_ODR_1000);
    /* CTRL5: enable low-pass filter (accel + gyro) */
    i2c_write_reg(QMI8658A_REG_CTRL5,
                  QMI8658A_CTRL5_ACC_LPF_EN | QMI8658A_CTRL5_GYR_LPF_EN);
    /* CTRL7: enable accel + gyro */
    i2c_write_reg(QMI8658A_REG_CTRL7,
                  QMI8658A_CTRL7_ACC_EN | QMI8658A_CTRL7_GYRO_EN);

    /* CTRL9: command register — start sensing */
    i2c_write_reg(QMI8658A_REG_CTRL9, 0x00);

    vTaskDelay(pdMS_TO_TICKS(20));

    s_initialized = true;
    ESP_LOGI(TAG, "Initialized: ±8g, ±2048dps, 100Hz");
    return true;
}

bool qmi8658a_read(qmi8658a_data_t *data)
{
    if (!s_initialized || !data) return false;
    if (s_i2c_mutex) xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(200));

    /* Read 12 bytes from 0x35 (AX_L through GZ_H) */
    uint8_t raw[12];
    if (!i2c_read_multi(QMI8658A_REG_AX_L, raw, 12)) { if (s_i2c_mutex) xSemaphoreGive(s_i2c_mutex); return false; }

    /* Convert: QMI8658A data is little-endian 16-bit signed */
    int16_t ax = (int16_t)(raw[0] | ((uint16_t)raw[1] << 8));
    int16_t ay = (int16_t)(raw[2] | ((uint16_t)raw[3] << 8));
    int16_t az = (int16_t)(raw[4] | ((uint16_t)raw[5] << 8));
    int16_t gx = (int16_t)(raw[6] | ((uint16_t)raw[7] << 8));
    int16_t gy = (int16_t)(raw[8] | ((uint16_t)raw[9] << 8));
    int16_t gz = (int16_t)(raw[10] | ((uint16_t)raw[11] << 8));

    /* Apply sensitivity conversions.
     *
     * QMI8658A coordinate system (chip default):
     *   X: right, Y: forward, Z: up
     *
     * Protocol coordinate system (§4.2):
     *   X: forward (robot前方), Y: right (机器人右侧), Z: down (向下)
     *
     * Remapping: Proto_X = Chip_Y, Proto_Y = Chip_X, Proto_Z = -Chip_Z
     *
     * Accel: raw * ACCEL_SENSITIVITY_8G → m/s^2
     * Gyro:  raw * GYRO_SENSITIVITY_2048DPS → rad/s
     */
    float acc_chip_x = (float)ax * ACCEL_SENSITIVITY_8G;
    float acc_chip_y = (float)ay * ACCEL_SENSITIVITY_8G;
    float acc_chip_z = (float)az * ACCEL_SENSITIVITY_8G;
    float gyr_chip_x = (float)gx * GYRO_SENSITIVITY_2048DPS;
    float gyr_chip_y = (float)gy * GYRO_SENSITIVITY_2048DPS;
    float gyr_chip_z = (float)gz * GYRO_SENSITIVITY_2048DPS;

    /* Remap to protocol coordinate system */
    data->accel_x = acc_chip_y;    /* Chip_Y → Proto_X (forward) */
    data->accel_y = acc_chip_x;    /* Chip_X → Proto_Y (right) */
    data->accel_z = -acc_chip_z;   /* -Chip_Z up → Proto_Z down */
    data->gyro_x  = gyr_chip_y;    /* Chip_Y roll → Proto roll (around X=forward) */
    data->gyro_y  = gyr_chip_x;    /* Chip_X pitch → Proto pitch (around Y=right) */
    data->gyro_z  = -gyr_chip_z;   /* Chip_Z yaw → Proto yaw (right turn positive) */

    /* Read temperature */
    uint8_t temp_raw[2];
    if (i2c_read_multi(QMI8658A_REG_TEMP_L, temp_raw, 2)) {
        int16_t temp = (int16_t)(temp_raw[0] | ((uint16_t)temp_raw[1] << 8));
        /* QMI8658A typical temp conversion: temp / 256.0 */
        data->temp_c = (float)temp / 256.0f;
    } else {
        data->temp_c = 0.0f;
    }

    data->timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (s_i2c_mutex) xSemaphoreGive(s_i2c_mutex);
    return true;
}

bool qmi8658a_read_gyro_bias(float *bias_x, float *bias_y, float *bias_z, int samples)
{
    if (!s_initialized) return false;

    float sum_x = 0, sum_y = 0, sum_z = 0;
    for (int i = 0; i < samples; i++) {
        uint8_t raw[6];
        if (!i2c_read_multi(QMI8658A_REG_GX_L, raw, 6)) return false;

        int16_t gx = (int16_t)(raw[0] | ((uint16_t)raw[1] << 8));
        int16_t gy = (int16_t)(raw[2] | ((uint16_t)raw[3] << 8));
        int16_t gz = (int16_t)(raw[4] | ((uint16_t)raw[5] << 8));

        sum_x += (float)gx * GYRO_SENSITIVITY_2048DPS;
        sum_y += (float)gy * GYRO_SENSITIVITY_2048DPS;
        sum_z += (float)gz * GYRO_SENSITIVITY_2048DPS;

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    *bias_x = sum_x / (float)samples;
    *bias_y = sum_y / (float)samples;
    *bias_z = sum_z / (float)samples;

    ESP_LOGI(TAG, "Gyro bias: x=%.4f y=%.4f z=%.4f rad/s", *bias_x, *bias_y, *bias_z);
    return true;
}
