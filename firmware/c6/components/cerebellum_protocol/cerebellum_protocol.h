#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Frame type definitions (per protocol.md §4.6)
 * ================================================================ */
typedef enum {
    BIN_TYPE_IMU_TELEMETRY  = 0x01,  /* C6→ESP32, 50Hz, 28B */
    BIN_TYPE_STATUS_REPORT  = 0x02,  /* ESP32→C6, 1Hz,  12B */
    BIN_TYPE_HEARTBEAT      = 0x03,  /* C6→ESP32, 1Hz,   4B */
    BIN_TYPE_IMU_RAW        = 0x04,  /* C6→ESP32, 50Hz, 28B (reserved) */
    BIN_TYPE_PING           = 0xF0,  /* bidirectional,    5B */
    BIN_TYPE_PONG           = 0xF1,  /* bidirectional,    5B */
} cerebellum_binary_type_t;

/* Binary frame */
#define BIN_SYNC1       0xAA
#define BIN_SYNC2       0x55
#define BIN_MAX_PAYLOAD 256

/* JSON frame */
#define JSON_START_CHAR  '$'
#define JSON_END_CHAR    '\n'
#define JSON_MAX_LEN     512

/* ================================================================
 *  UART config for cerebellum communication
 *
 *  ESP32-C6 uses built-in USB Serial/JTAG (GPIO12/13) for console.
 *  UART0 (GPIO16=TX, GPIO17=RX) connects to C5 UART1 (GPIO23=RX, GPIO24=TX).
 * ================================================================ */
#define CEREBELLUM_UART_NUM     UART_NUM_0
#define CEREBELLUM_UART_BAUD    115200
#define CEREBELLUM_UART_TX_PIN  16
#define CEREBELLUM_UART_RX_PIN  17
#define CEREBELLUM_UART_BUF_SZ  1024

/* ================================================================
 *  Timing (per protocol.md §5)
 * ================================================================ */
#define HEARTBEAT_INTERVAL_MS   1000
#define HEARTBEAT_TIMEOUT_MS    2000

/* ================================================================
 *  Callback types
 * ================================================================ */
typedef void (*json_frame_cb_t)(const char *json_str, size_t len);
typedef void (*binary_frame_cb_t)(uint8_t type, const uint8_t *payload, uint16_t len);

/* ================================================================
 *  Public API
 * ================================================================ */

void cerebellum_protocol_init(void);
void cerebellum_on_json(json_frame_cb_t cb);
void cerebellum_on_binary(binary_frame_cb_t cb);

int cerebellum_send_json(const char *json_str);
int cerebellum_send_jsonf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int cerebellum_send_binary(uint8_t type, const uint8_t *payload, uint16_t len);

uint32_t cerebellum_millis(void);
uint16_t cerebellum_crc16_modbus(const uint8_t *data, size_t len);
bool cerebellum_is_connected(void);

#ifdef __cplusplus
}
#endif
