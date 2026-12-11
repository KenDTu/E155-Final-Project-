// tracking.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Turns the HuskyLens bounding box into a crab-walk command for the mecanum
// robot. The robot never rotates in tracking mode (wz = 0):
//
//   Lock on:   when the object is first seen after entering Object Tracking,
//              the box size is averaged over REF_FRAMES frames and stored as
//              the reference size (the distance to keep). The reference
//              position is the middle of the image (x = 160).
//   Left/right: strafe (vy) so the box moves back to the middle of the image.
//   Distance:  box smaller than the reference -> object is farther -> drive
//              forward. Box bigger -> object is closer -> back up.
//
//   Anti-jitter:
//     - the box is low-pass filtered (HuskyLens boxes jitter every frame)
//     - hysteresis: start moving only when the error is above *_START, stop
//       when it is back below *_STOP (no buzzing at the edge of a deadband;
//       the FPGA turns any nonzero speed into at least 30 % PWM)
//     - the D term brakes when the box is already coming back (less overshoot)
//     - slew limit: commands change by at most SLEW_PER_LOOP each 50 ms
//   Lost:      if the box disappears for a moment, keep strafing for
//              LOST_HOLD_LOOPS loops, then stop. The reference size is kept,
//              so the robot keeps the same distance when the object comes back.
//
// To set a new following distance: put the object where you want it, then
// press Manual Drive and Object Tracking again on the web page (re-locks).
//
// All commands are -100..100 (percent of full speed).

#ifndef TRACKING_H
#define TRACKING_H

#include <stdint.h>
#include "huskylens.h"

///////////////////////////////////////////////////////////////////////////////
// Tuning (change these on the robot; no FPGA rebuild needed)
///////////////////////////////////////////////////////////////////////////////

#define REF_FRAMES        8     // frames averaged for the reference size (~0.4 s)
#define FIXED_REF_SIZE    0     // >0: always keep this box size (pixels) instead of locking on

// Left/right (strafe), errors in pixels of the 320-wide image
#define KP_X_X100         120   // 1.20 % speed per pixel off center
#define KD_X_X100         120   // braking: 1.20 % per pixel/loop the box moves back
#define X_START           14    // start strafing when |errX| > this
#define X_STOP            6     // stop strafing when |errX| < this
#define MAX_STRAFE        55

// Distance, errors in percent of the reference size
#define KP_SIZE_X100      200   // 2 % speed per 1 % size error
#define SIZE_START        10    // start driving when the size is off by more than 10 %
#define SIZE_STOP         4     // stop when it is back within 4 %
#define MAX_FWD           45

#define SMOOTH_X100       60    // filter on x: weight of the newest box (100 = no filter)
#define SMOOTH_SIZE_X100  30    // filter on size (slower: size noise is a bigger % error)
#define SLEW_PER_LOOP     12    // max command change per loop
#define LOST_HOLD_LOOPS   4     // keep strafing this many loops (~0.2 s) after losing the box

// If the robot strafes AWAY from the object, set this to -1.
#define STRAFE_SIGN       1
// If the robot backs away when the object gets farther, set this to -1.
#define FWD_SIGN          1

///////////////////////////////////////////////////////////////////////////////

typedef struct {
    int8_t vx;   // forward  (+ = forward)
    int8_t vy;   // strafe   (+ = right)
    int8_t wz;   // rotation (+ = clockwise) - always 0 in tracking
} DriveCmd_t;

/* Computes the drive command. Call once per loop (every LOOP_PERIOD_MS). */
void trackingUpdate(int found, const HuskyBlock_t *box, DriveCmd_t *out);

/* Forgets the filter and the reference size (call when entering tracking mode;
 * the next box seen becomes the new reference). */
void trackingReset(void);

/* Reference box size in pixels (0 = not locked on yet). For debug prints. */
int trackingRefSize(void);

#endif
