// fpga_link.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Sends the HuskyLens bounding box and the drive command from the STM32 to
// the UPduino over SPI (same style as Lab 6: CE high, send bytes, CE low).
//
// Wiring (E155 dev board, SW7 "Connector to Bridge MCU and FPGA"):
//   SCK  PB3  -> FPGA P21   (SW7 switch 8 ON)
//   MOSI PB5  -> FPGA P10   (SW7 switch 6 ON)
//   MISO PB4  <- FPGA P12   (SW7 switch 7, unused for now)
//   CE   PA11 -> FPGA P20   (SW7 switch 5 ON), ACTIVE HIGH like Lab 6
//   SW7 switches 1 and 2 (PA10/PA9 = HuskyLens I2C) must be OFF.
//
// SPI mode 0 (CPOL = 0, CPHA = 0), MSB first, 625 kHz.
//
// Packet = 14 bytes (112 bits), byte 0 sent first:
//   0      0xA5 header
//   1      flags = {found, enable, id[5:0]}
//   2-3    xCenter  (0..320, 160 = image center)   high byte first
//   4-5    yCenter  (0..240, 120 = image center)
//   6-7    width
//   8-9    height
//   10     vx  forward speed   int8, -100..100 (+ = forward)
//   11     vy  strafe speed    int8, -100..100 (+ = right)
//   12     wz  rotation speed  int8, -100..100 (+ = clockwise / turn right)
//   13     checksum = low byte of the sum of bytes 0..12
// The FPGA ignores packets with a wrong header, wrong length or checksum,
// and stops the motors if no good packet arrives for 200 ms.

#ifndef FPGA_LINK_H
#define FPGA_LINK_H

#include <stdint.h>

#define FPGA_PKT_HEADER 0xA5
#define FPGA_PKT_LEN    14
#define FPGA_SPI_BR     0b110   // 80 MHz / 2^(6+1) = 625 kHz (same as Lab 6)

typedef struct {
    uint8_t  found;    // 1 = HuskyLens sees the learned object
    uint8_t  enable;   // 1 = FPGA may drive the motors
    uint8_t  id;       // object ID (0..63)
    uint16_t xCenter;  // bounding box
    uint16_t yCenter;
    uint16_t width;
    uint16_t height;
    int8_t   vx;       // body velocity command, -100..100
    int8_t   vy;
    int8_t   wz;
} FpgaCommand_t;

// Wheel-speed telemetry shifted back from the FPGA during each command
// packet (full-duplex SPI). Counts are encoder ticks in the last 100 ms
// window; revsX100 = rev/s * 100 (magnitude only, encoder channel A).
typedef struct {
    uint8_t  valid;        // 1 = last frame had good header + checksum
    uint8_t  seq;          // increments every 100 ms window
    uint16_t ticks[4];     // alpha, beta, gamma, delta
    int32_t  revsX100[4];  // rev/s * 100
    uint8_t  status;       // {link_alive, drive_ok, found, enable, 0000}
} FpgaTelemetry_t;

/* Latest telemetry received from the FPGA (updated by fpgaSendCommand). */
const FpgaTelemetry_t *fpgaTelemetry(void);

/* Sets up SPI1 in mode 0 at 625 kHz and drives CE low (idle). */
void initFPGALink(void);

/* Fills pkt[0..13] from cmd (no SPI). Separate so it can be tested on a PC. */
void fpgaBuildPacket(const FpgaCommand_t *cmd, uint8_t pkt[FPGA_PKT_LEN]);

/* Builds the packet and sends it: CE high, 14 bytes, CE low. */
void fpgaSendCommand(const FpgaCommand_t *cmd);

#endif
