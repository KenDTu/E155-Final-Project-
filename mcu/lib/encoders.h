// encoders.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Wheel speeds from the motor encoders. Only encoder channel A of each motor
// is wired to the FPGA (not enough pins for B). The FPGA (Ken's
// quadrature_encoder.sv + speed_monitor.sv) counts BOTH edges of A over
// 100 ms windows and sends the counts back on MISO during every SPI packet
// (fpga_link). This file turns them into rev/s and keeps a total per wheel.
//
// With one channel the FPGA can't tell which way a wheel turns, so the sign
// is taken from the direction the wheel was COMMANDED to turn (+ = driving
// the robot forward). A coasting wheel keeps its last commanded direction.
//
// Wheel order everywhere: 0 = front-left, 1 = front-right, 2 = rear-left,
// 3 = rear-right (= alpha, beta, gamma, delta on the FPGA).

#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>
#include "tracking.h"     // DriveCmd_t

///////////////////////////////////////////////////////////////////////////////
// Settings
///////////////////////////////////////////////////////////////////////////////

// Encoder ticks per WHEEL revolution = 2 edges x PPR on the output shaft.
// 25GA-370 datasheet: 12 pulses per motor turn x 1:10 gearbox = 120 PPR,
// both edges of channel A -> 240. (Same as Ken's rev/s = ticks / 24.)
// To check it: open the web page, turn one wheel exactly one turn by hand
// and read the change in its "ticks" total.
#define ENC_TICKS_PER_REV   240

#define ENC_WINDOW_MS       100   // must match WINDOW_CYCLES in speed_monitor.sv

///////////////////////////////////////////////////////////////////////////////

typedef struct {
    uint8_t ok;            // 1 = fresh data, 0 = no reply from the FPGA
    int32_t rpsX100[4];    // rev/s x 100, sign = commanded direction
    int32_t total[4];      // ticks since reset (sign = commanded direction)
    uint8_t missed;        // windows that were skipped (MCU too slow), total
} WheelSpeeds_t;

/* Call once per loop, right after the SPI packet was sent. cmd = the drive
 * command that was sent (gives each wheel's direction). nowMs = msTicks. */
void encodersUpdate(const DriveCmd_t *cmd, uint32_t nowMs);

/* Latest wheel speeds. */
const WheelSpeeds_t *encodersGet(void);

#endif
