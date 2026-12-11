// fpga_link.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Sends the HuskyLens bounding box and the drive command from the STM32 to
// the UPduino over SPI (same style as Lab 6: CE high, send bytes, CE low).
//
// Wiring (E155 dev board, SW7 "Connector to Bridge MCU and FPGA"):
//   SCK  PB3  -> FPGA P21   (SW7 switch 8 ON)
//   MOSI PB5  -> FPGA P10   (SW7 switch 6 ON)
//   MISO PB4  <- FPGA P12   (SW7 switch 7 ON): wheel speeds back from the FPGA
//   CE   PA11 -> FPGA P20   (SW7 switch 5 ON), ACTIVE HIGH like Lab 6
//   SW7 switches 1 and 2 (PA10/PA9 = HuskyLens I2C) must be OFF, and 3 and 4
//   (PA5/PA6, bridged to the UART pins PB7/PB6 on the Nucleo-32) OFF too.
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

// Reply frame shifted back from the FPGA on MISO during every command packet
// (SPI is full duplex), 14 bytes (Ken's robot_top.sv):
//   0      0x5A header
//   1      sample_seq (+1 every 100 ms speed window)
//   2-9    encoder ticks in the last window, uint16, high byte first,
//          order alpha (FL), beta (FR), gamma (RL), delta (RR).
//          Only channel A of each encoder is wired, both edges counted, so
//          these are magnitudes: 240 ticks = one wheel revolution.
//   10     {link_alive, drive_ok, found, enable, 0000}
//   11-12  0 (reserved)
//   13     checksum = low byte of the sum of bytes 0..12
#define FPGA_REPLY_HEADER  0x5A

typedef struct {
    uint8_t  valid;        // 1 = last frame had a good header and checksum
    uint8_t  seq;          // window number
    uint16_t ticks[4];     // FL, FR, RL, RR: encoder edges in the last 100 ms
    uint8_t  status;       // byte 10
    uint32_t good, bad;    // frames received with good / bad checksum
} FpgaReply_t;

/* Latest reply from the FPGA (updated by fpgaSendCommand). */
const FpgaReply_t *fpgaReply(void);

/* Checks and decodes a 14-byte reply frame (no SPI; testable on a PC).
 * Returns 1 if the header and checksum are good. */
int fpgaParseReply(const uint8_t rx[FPGA_PKT_LEN], FpgaReply_t *out);

/* Sets up SPI1 in mode 0 at 625 kHz and drives CE low (idle). */
void initFPGALink(void);

/* Fills pkt[0..13] from cmd (no SPI). Separate so it can be tested on a PC. */
void fpgaBuildPacket(const FpgaCommand_t *cmd, uint8_t pkt[FPGA_PKT_LEN]);

/* Builds the packet and sends it: CE high, 14 bytes, CE low. Reads the
 * FPGA's reply frame at the same time (see fpgaReply). */
void fpgaSendCommand(const FpgaCommand_t *cmd);

#endif
