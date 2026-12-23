#include "cerebellum_protocol.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/uart.h"

static const char *TAG = "cerebellum";

/* ================================================================
 *  CRC-16/Modbus — complete 256-entry table
 *  poly=0x8005, init=0xFFFF, no XOR-out, ref=IN, ref-OUT=IN
 * ================================================================ */
static const uint16_t crc_table[256] = {
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040
};

uint16_t cerebellum_crc16_modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        uint8_t idx = (crc ^ data[i]) & 0xFF;
        crc = (crc >> 8) ^ crc_table[idx];
    }
    return crc;
}

/* ================================================================
 *  Timing
 * ================================================================ */
uint32_t cerebellum_millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ================================================================
 *  Internal state
 * ================================================================ */
static SemaphoreHandle_t s_tx_mutex = NULL;
static json_frame_cb_t   s_json_cb = NULL;
static binary_frame_cb_t s_binary_cb = NULL;
static volatile uint32_t s_last_rx_time_ms = 0;
static esp_timer_handle_t s_heartbeat_timer = NULL;

/* Callback registration */
void cerebellum_on_json(json_frame_cb_t cb)   { s_json_cb = cb; }
void cerebellum_on_binary(binary_frame_cb_t cb) { s_binary_cb = cb; }

bool cerebellum_is_connected(void)
{
    return (cerebellum_millis() - s_last_rx_time_ms) < HEARTBEAT_TIMEOUT_MS;
}

/* ================================================================
 *  UART receive state machine
 *
 *  States:
 *   IDLE → '$' → JSON_ACCUM (collect until '\n')
 *   IDLE → 0xAA → BIN_SYNC1 → 0x55 → BIN_HDR (read type+len)
 *         → BIN_PAYLOAD (read payload)
 *         → BIN_CRC (read+verify CRC)
 * ================================================================ */
typedef enum {
    RX_IDLE,
    RX_JSON_ACCUM,     /* accumulating JSON bytes until \n */
    RX_BIN_SYNC1,       /* saw 0xAA, waiting for 0x55 */
    RX_BIN_HDR,         /* reading type(1B) + len(2B) */
    RX_BIN_PAYLOAD,     /* reading payload */
    RX_BIN_CRC,         /* reading CRC16 */
} rx_state_t;

static void cerebellum_receive_task(void *arg)
{
    uint8_t uart_buf[128];

    /* State machine */
    rx_state_t state = RX_IDLE;
    uint8_t  json_buf[JSON_MAX_LEN + 1];
    uint16_t json_idx = 0;

    uint8_t  bin_type = 0;
    uint16_t bin_len  = 0;
    uint16_t bin_pay_idx = 0;
    uint8_t  bin_payload[BIN_MAX_PAYLOAD];
    uint8_t  bin_crc_buf[2];
    uint8_t  bin_crc_idx = 0;

    while (1) {
        int len = uart_read_bytes(CEREBELLUM_UART_NUM, uart_buf, sizeof(uart_buf),
                                  pdMS_TO_TICKS(20));
        if (len <= 0) continue;

        for (int i = 0; i < len; i++) {
            uint8_t byte = uart_buf[i];

            switch (state) {

            case RX_IDLE:
                if (byte == JSON_START_CHAR) {
                    state = RX_JSON_ACCUM;
                    json_idx = 0;
                } else if (byte == BIN_SYNC1) {
                    state = RX_BIN_SYNC1;
                }
                /* else: discard stray byte */
                break;

            case RX_JSON_ACCUM:
                if (byte == JSON_END_CHAR) {
                    /* Frame complete */
                    json_buf[json_idx] = '\0';
                    s_last_rx_time_ms = cerebellum_millis();
                    if (s_json_cb) {
                        s_json_cb((const char *)json_buf, json_idx);
                    }
                    state = RX_IDLE;
                } else if (json_idx < JSON_MAX_LEN) {
                    json_buf[json_idx++] = byte;
                } else {
                    /* JSON too long, discard */
                    ESP_LOGW(TAG, "JSON frame exceeds max length, discarding");
                    state = RX_IDLE;
                }
                break;

            case RX_BIN_SYNC1:
                if (byte == BIN_SYNC2) {
                    state = RX_BIN_HDR;
                    bin_pay_idx = 0;
                    bin_crc_idx = 0;
                } else if (byte == JSON_START_CHAR) {
                    /* 0xAA followed by '$' — treat as JSON start */
                    state = RX_JSON_ACCUM;
                    json_idx = 0;
                } else {
                    state = RX_IDLE;  /* false sync, reset */
                }
                break;

            case RX_BIN_HDR:
                /* Read sequentially: type(1), len_low(1), len_high(1) */
                if (bin_pay_idx == 0) {
                    bin_type = byte;
                } else if (bin_pay_idx == 1) {
                    bin_len = byte;  /* low byte */
                } else {
                    bin_len |= ((uint16_t)byte << 8);  /* high byte */
                    if (bin_len > BIN_MAX_PAYLOAD) {
                        ESP_LOGW(TAG, "Binary frame payload too large: %u", bin_len);
                        state = RX_IDLE;
                        break;
                    }
                    if (bin_len == 0) {
                        state = RX_BIN_CRC;  /* no payload, go direct to CRC */
                    } else {
                        state = RX_BIN_PAYLOAD;
                        bin_pay_idx = 0;
                    }
                }
                if (state == RX_BIN_HDR) bin_pay_idx++;
                break;

            case RX_BIN_PAYLOAD:
                bin_payload[bin_pay_idx++] = byte;
                if (bin_pay_idx >= bin_len) {
                    state = RX_BIN_CRC;
                    bin_crc_idx = 0;
                }
                break;

            case RX_BIN_CRC:
                bin_crc_buf[bin_crc_idx++] = byte;
                if (bin_crc_idx >= 2) {
                    /* Build the data over which CRC was computed:
                     * [type(1) + len(2) + payload(N)] */
                    uint8_t crc_input[BIN_MAX_PAYLOAD + 3];
                    crc_input[0] = bin_type;
                    crc_input[1] = bin_len & 0xFF;
                    crc_input[2] = (bin_len >> 8) & 0xFF;
                    if (bin_len > 0) {
                        memcpy(crc_input + 3, bin_payload, bin_len);
                    }
                    uint16_t expected = cerebellum_crc16_modbus(crc_input, bin_len + 3);
                    uint16_t received  = bin_crc_buf[0] | ((uint16_t)bin_crc_buf[1] << 8);

                    if (expected == received) {
                        s_last_rx_time_ms = cerebellum_millis();
                        if (s_binary_cb) {
                            s_binary_cb(bin_type, bin_payload, bin_len);
                        }
                        /* Handle built-in types */
                        if (bin_type == BIN_TYPE_PING) {
                            /* Reply with PONG, payload copied as-is */
                            cerebellum_send_binary(BIN_TYPE_PONG, bin_payload, bin_len);
                        }
                    } else {
                        ESP_LOGW(TAG, "CRC mismatch: expected 0x%04X got 0x%04X",
                                 expected, received);
                    }
                    state = RX_IDLE;
                }
                break;
            }
        }
    }
}

/* ================================================================
 *  Sending
 * ================================================================ */

int cerebellum_send_json(const char *json_str)
{
    if (!json_str) return -1;
    size_t jlen = strlen(json_str);
    if (jlen > JSON_MAX_LEN) return -1;

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);

    int ret = 0;
    /* Write '$' + JSON + '\n' */
    uart_write_bytes(CEREBELLUM_UART_NUM, "$", 1);
    int written = uart_write_bytes(CEREBELLUM_UART_NUM, json_str, jlen);
    if (written < 0) { ret = -1; goto out; }
    ret += written;
    uart_write_bytes(CEREBELLUM_UART_NUM, "\n", 1);
    ret += 2;  /* $ and \n */

out:
    xSemaphoreGive(s_tx_mutex);
    return ret;
}

int cerebellum_send_jsonf(const char *fmt, ...)
{
    char buf[JSON_MAX_LEN + 1];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n < 0 || n >= sizeof(buf)) return -1;
    return cerebellum_send_json(buf);
}

int cerebellum_send_binary(uint8_t type, const uint8_t *payload, uint16_t len)
{
    if (len > BIN_MAX_PAYLOAD) return -1;
    if (payload == NULL && len > 0) return -1;

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);

    /* Build frame: AA 55 type len_l len_h [payload] crc_l crc_h */
    uint8_t frame[3 + BIN_MAX_PAYLOAD + 2 + 2];  /* sync + header + max payload + crc */
    int offset = 0;
    frame[offset++] = BIN_SYNC1;
    frame[offset++] = BIN_SYNC2;
    frame[offset++] = type;
    frame[offset++] = len & 0xFF;
    frame[offset++] = (len >> 8) & 0xFF;

    if (len > 0) {
        memcpy(frame + offset, payload, len);
        offset += len;
    }

    /* CRC over [type + len(2) + payload] */
    uint8_t crc_input[3 + BIN_MAX_PAYLOAD];
    crc_input[0] = type;
    crc_input[1] = len & 0xFF;
    crc_input[2] = (len >> 8) & 0xFF;
    if (len > 0) {
        memcpy(crc_input + 3, payload, len);
    }
    uint16_t crc = cerebellum_crc16_modbus(crc_input, len + 3);
    frame[offset++] = crc & 0xFF;
    frame[offset++] = (crc >> 8) & 0xFF;

    int written = uart_write_bytes(CEREBELLUM_UART_NUM, (const char *)frame, offset);

    xSemaphoreGive(s_tx_mutex);
    return written;
}

/* ================================================================
 *  Heartbeat timer (1Hz)
 * ================================================================ */
static void heartbeat_timer_cb(void *arg)
{
    uint32_t now = cerebellum_millis();
    uint8_t payload[4];
    payload[0] = now & 0xFF;
    payload[1] = (now >> 8) & 0xFF;
    payload[2] = (now >> 16) & 0xFF;
    payload[3] = (now >> 24) & 0xFF;
    cerebellum_send_binary(BIN_TYPE_HEARTBEAT, payload, 4);
}

/* ================================================================
 *  Initialization
 * ================================================================ */
void cerebellum_protocol_init(void)
{
    s_tx_mutex = xSemaphoreCreateMutex();

    /* Configure UART0 */
    const uart_config_t uart_cfg = {
        .baud_rate  = CEREBELLUM_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CEREBELLUM_UART_NUM,
                                        CEREBELLUM_UART_BUF_SZ * 2,
                                        CEREBELLUM_UART_BUF_SZ * 2,
                                        0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CEREBELLUM_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(CEREBELLUM_UART_NUM,
                                 CEREBELLUM_UART_TX_PIN,
                                 CEREBELLUM_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    /* Start receive task (pinned to core 0, priority 10) */
    xTaskCreatePinnedToCore(cerebellum_receive_task, "cereb_rx", 4096,
                            NULL, 10, NULL, 0);

    /* Start 1Hz heartbeat timer */
    const esp_timer_create_args_t hb_args = {
        .callback = heartbeat_timer_cb,
        .name = "cereb_hb",
    };
    ESP_ERROR_CHECK(esp_timer_create(&hb_args, &s_heartbeat_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_heartbeat_timer,
                                             HEARTBEAT_INTERVAL_MS * 1000));

    ESP_LOGI(TAG, "Protocol initialized: UART0 %d baud, GPIO TX=%d RX=%d",
             CEREBELLUM_UART_BAUD, CEREBELLUM_UART_TX_PIN, CEREBELLUM_UART_RX_PIN);
}
