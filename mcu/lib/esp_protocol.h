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
//     $S,<mode>,<found>,<x>,<y>,<w>,<h>,<vx>,<vy>,<wz>,<enabled>,<husky>,<up>,<rst>*HH
//       mode    : M or T, the mode the STM32 is actually in
//       found   : 1 = HuskyLens sees the learned object
//       x y w h : bounding box (HuskyLens pixels, 320 x 240)
//       vx vy wz: the command sent to the FPGA right now
//       enabled : 1 = motors allowed (SW2 on the dev board toggles this)
//       husky   : 1 = HuskyLens answering on I2C
//       up      : seconds since the STM32 started (drops to 0 = it restarted)
//       rst     : why it last restarted: B = power-on / brown-out,
//                 P = reset button, W = watchdog, S = software / debugger,
//                 L = low-power, ? = unknown
//
// STM32 -> ESP32, 5 times per second, right after the $S line:
//     $W,<ok>,<fl>,<fr>,<rl>,<rr>,<tfl>,<tfr>,<trl>,<trr>*HH
//       ok         : 1 = wheel speeds fresh, 0 = no reply from the FPGA
//       fl..rr     : wheel speed, rev/s x 100, front-left, front-right,
//                    rear-left, rear-right. Sign = commanded direction
//                    (+ = forward): only encoder channel A is wired.
//       tfl..trr   : encoder ticks since the STM32 started (240 = 1 turn)

#ifndef ESP_PROTOCOL_H
#define ESP_PROTOCOL_H

#include <stdint.h>

#define ESP_LINE_MAX 72          // longest line we accept, without "\r\n"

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
    uint32_t    uptimeS;         // seconds since reset
    char        resetCause;      // 'B','P','W','S','L' or '?'
} EspStatus_t;

// Wheel speeds for the web page
typedef struct {
    uint8_t ok;
    int32_t rpsX100[4];          // FL, FR, RL, RR
    int32_t total[4];
} EspWheels_t;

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

/* Writes "$S,...*HH\r\n" into out (outSize >= 80). Returns the length. */
int espFormatStatus(const EspStatus_t *st, char *out, int outSize);

/* Writes "$W,...*HH\r\n" into out (outSize >= 128). Returns the length
 * (0 if it did not fit). */
int espFormatWheels(const EspWheels_t *wh, char *out, int outSize);

#endif
