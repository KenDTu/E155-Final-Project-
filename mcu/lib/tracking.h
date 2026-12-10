// tracking.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Turns the HuskyLens bounding box into a body velocity command for the
// mecanum robot.
//
//   Left/right: errX = xCenter - 160. Turn (or strafe) toward the object
//               until it is in the middle of the image. PD control: the
//               P term pushes toward the center, the D term brakes when the
//               box is already moving toward the center (less overshoot).
//   Distance:   the box width grows as the object gets closer. Drive forward
//               when the box is smaller than TARGET_WIDTH, back up when larger.
//               Forward speed is reduced while the object is far off center,
//               so the robot turns first and then drives.
//   Smoothing:  the box position/width are low-pass filtered (HuskyLens
//               boxes jitter by a few pixels every frame).
//   Lost:       if the box disappears for a frame or two (HuskyLens flicker),
//               keep turning the way we were for LOST_HOLD_LOOPS loops, then stop.
//
// All commands are -100..100 (percent of full speed). The FPGA mixes them
// into the four wheel speeds. Note: the FPGA turns any nonzero speed into at
// least MIN_DUTY (30 %) PWM, so even "1" moves the wheels.

#ifndef TRACKING_H
#define TRACKING_H

#include <stdint.h>
#include "huskylens.h"

///////////////////////////////////////////////////////////////////////////////
// Tuning (change these on the robot; no FPGA rebuild needed)
///////////////////////////////////////////////////////////////////////////////

#define TRACK_USE_STRAFE  0     // 0 = center the object by rotating, 1 = by strafing (crab)

#define TARGET_WIDTH      80    // box width (pixels) at the distance we want to keep

#define KP_X_X100         70    // turn gain:  0.70 % per pixel of errX
#define KD_X_X100         100   // turn damping: 1.00 % per pixel/loop the box moves
#define KP_DIST_X100      80    // forward gain: 0.80 % per pixel of width error

#define DEADBAND_X        6     // |errX| <= this many pixels counts as centered
#define DEADBAND_WIDTH    5     // |width error| <= this counts as the right distance

#define MAX_TURN          50    // limits, -100..100
#define MAX_FWD           45

#define TURN_FIRST_PX     80    // forward speed drops to 0 as |errX| reaches this
#define SMOOTH_X100       80    // filter: weight of the newest box (100 = no filter)
#define LOST_HOLD_LOOPS   4     // keep turning this many loops (~0.2 s) after losing the box

// If the robot turns AWAY from the object, set this to -1.
#define TURN_SIGN         1
// If the robot drives away when the object is far, set this to -1.
#define FWD_SIGN          1

///////////////////////////////////////////////////////////////////////////////

typedef struct {
    int8_t vx;   // forward  (+ = forward)
    int8_t vy;   // strafe   (+ = right)
    int8_t wz;   // rotation (+ = clockwise / turn right)
} DriveCmd_t;

/* Computes the drive command. Call once per loop (every LOOP_PERIOD_MS).
 * found = 0 -> keeps turning for LOST_HOLD_LOOPS loops, then all zero. */
void trackingUpdate(int found, const HuskyBlock_t *box, DriveCmd_t *out);

/* Forgets the filter/derivative history (call when entering tracking mode). */
void trackingReset(void);

#endif
