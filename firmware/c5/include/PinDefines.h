#ifndef PIN_DEFINES_H_
#define PIN_DEFINES_H_

// ESP32-C5 hardware wiring
// UART1 (Serial1): GPIO 4=RX (← C6 GPIO16 TX), GPIO 5=TX (→ C6 GPIO17 RX)
// BAT_ADC: GPIO23 (analog input for battery voltage monitoring)
#define I2C_SCL_PIN 2
#define I2C_SDA_PIN 3
#define COMMAND_UART_RX_PIN 4
#define COMMAND_UART_TX_PIN 5
#define BAT_ADC 23
#define BAT_LED 25

#endif
 