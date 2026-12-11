// esp_link.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// UART link between the STM32 and the ESP32-CAM (web page with the
// Manual Drive / Object Tracking buttons and the joystick).
//
// Wiring (3.3 V logic on both sides, connect the grounds):
//   STM32 PB6 (USART1_TX, Nucleo pin D5)  ->  ESP32-CAM GPIO13 (UART2 RX)
//   STM32 PB7 (USART1_RX, Nucleo pin D4)  <-  ESP32-CAM GPIO14 (UART2 TX)
//
// USART1 is used on PB6/PB7 because its default pins PA9/PA10 are the
// HuskyLens I2C lines. That is why this file does not use initUSART()
// from STM32L432KC_USART.c (which puts USART1 on PA9/PA10).
//
// 115200 baud, 8N1, kernel clock HSI16 (same clock as I2C1).
// Received bytes go into a ring buffer from the USART1 interrupt, so no
// byte is lost while the main loop waits on I2C or delay_millis().
// Message format: esp_protocol.h.

#ifndef ESP_LINK_H
#define ESP_LINK_H

#include <stdint.h>
#include "esp_protocol.h"

#define ESP_BAUD 115200

/* Sets up USART1 on PB6/PB7 and its receive interrupt. */
void initEspLink(void);

/* Processes all bytes received since the last call. Returns 1 and fills cmd
 * with the newest valid command if at least one arrived, 0 otherwise. */
int espLinkPoll(EspCommand_t *cmd);

/* Sends one status line (blocking, about 4 ms at 115200 baud). */
void espLinkSendStatus(const EspStatus_t *st);

/* Sends one "$W,..." wheel speed line (blocking, ~8 ms at 115200 baud). */
void espLinkSendWheels(const EspWheels_t *wh);

/* Counters for debugging */
extern volatile uint32_t espGoodLines;   // valid commands
extern volatile uint32_t espBadLines;    // lines with a wrong checksum/format
extern volatile uint32_t espRxOverruns;  // ring buffer full or USART overrun

#endif
