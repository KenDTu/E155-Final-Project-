// esp_protocol.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Text protocol between the STM32 and the ESP32-CAM over UART
// (115200 baud, 8N1). The same format is used in esp32cam/robot_web/robot_web.ino.
//
// Every message is one line, NMEA style:
//
//     $<fields separated by commas>*HH\r\n
//
// HH = XOR of all characters between '$' and '*', as 2 hex digits. A line
// with a wrong checksum is ignored, so noise (e.g. the ESP32's boot messages)
// cannot move the robot.
//
// ESP32 -> STM32, 20 times per second:
//     $C,<mode>,<vx>,<vy>,<wz>*HH
//       mode : M = Manual Drive, T = Object Tracking
//       vx   : forward speed   -100..100 (+ = forward)       } joystick, only used
//       vy   : strafe speed    -100..100 (+ = right)         } in Manual Drive.
//       wz   : rotation speed  -100..100 (+ = clockwise)     } 0 when nobody drives
//     example: $C,M,45,0,-20*10
//
// STM32 -> ESP32, 5 times per second (shown on the web page):
//     $S,<mode>,<found>,<x>,<y>,<w>,<h>,<vx>,<vy>,<wz>,<enabled>,<husky>,<ra>,<rb>,<rg>,<rd>*HH
//       mode    : M or T, the mode the STM32 is actually in
//       found   : 1 = HuskyLens sees the learned object
//       x y w h : bounding box (HuskyLens pixels, 320 x 240)
//       vx vy wz: the command sent to the FPGA right now
//       enabled : 1 = motors allowed (SW2 on the dev board toggles this)
//       husky   : 1 = HuskyLens answering on I2C
//       ra..rd  : wheel speeds alpha/beta/gamma/delta, rev/s * 100 (magnitude)

#ifndef ESP_PROTOCOL_H
#define ESP_PROTOCOL_H

#include <stdint.h>

#define ESP_LINE_MAX 96          // longest line we accept, without "\r\n"

typedef enum { MODE_MANUAL = 0, MODE_TRACKING = 1 } RobotMode_t;

// Command from the web page (via the ESP32)
typedef struct {
    RobotMode_t mode;
    int8_t      vx, vy, wz;      // joystick, -100..100
} EspCommand_t;

// Status for the web page
typedef struct {
    RobotMode_t mode;
    uint8_t     found;
    uint16_t    x, y, w, h;
    int8_t      vx, vy, wz;
    uint8_t     enabled;
    uint8_t     huskyOk;
    int32_t     revsX100[4];  // wheel rev/s * 100: alpha beta gamma delta
} EspStatus_t;

// Collects bytes into lines. Starts a new line at '$', ends it at '\n'.
typedef struct {
    char    buf[ESP_LINE_MAX + 1];
    uint8_t len;
    uint8_t active;              // 1 = inside a line (seen '$')
} EspLineBuf_t;

/* XOR checksum of n characters. */
uint8_t espChecksum(const char *s, int n);

/* Clears a line buffer. */
void espLineInit(EspLineBuf_t *lb);

/* Adds one received byte. Returns 1 when lb->buf holds a complete line
 * ("$...*HH", no "\r\n"); the next byte starts over. Returns 0 otherwise. */
int espLineFeed(EspLineBuf_t *lb, char c);

/* Checks the checksum and parses a "$C,..." line. Returns 1 on success. */
int espParseCommand(const char *line, EspCommand_t *cmd);

/* Writes "$S,...*HH\r\n" into out (outSize >= 112). Returns the length. */
int espFormatStatus(const EspStatus_t *st, char *out, int outSize);

#endif
