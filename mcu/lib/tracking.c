// tracking.c
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Bounding box -> crab-walk command (strafe + forward/back, no rotation).
// See tracking.h.

#include "tracking.h"

static int32_t clamp(int32_t v, int32_t lim) {
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

static int32_t iabs(int32_t v) { return (v < 0) ? -v : v; }

// Moves cur toward want by at most step (smooth starts and stops). Stopping
// from a small speed is immediate so the robot doesn't creep past the target.
static int32_t slew(int32_t cur, int32_t want, int32_t step) {
    if (want == 0 && iabs(cur) <= step) return 0;
    if (want > cur + step) return cur + step;
    if (want < cur - step) return cur - step;
    return want;
}

// Box "size": average of width and height (less noisy than either alone)
static int32_t boxSize100(const HuskyBlock_t *b) {
    return ((int32_t) b->width + (int32_t) b->height) * 50;   // x100
}

// State kept between loops
static int     haveFilter = 0;      // filter has a value
static int32_t fx100, fs100;        // filtered xCenter and size, x100 (fixed point)
static int32_t prevErrX100;
static int32_t ref100 = 0;          // reference size x100 (0 = not locked yet)
static int32_t refSum = 0;
static int     refCount = 0;
static int     movingX = 0, movingD = 0;   // hysteresis state
static int     lostLoops = 0;
static int32_t cmdVx = 0, cmdVy = 0;       // last output (for slew + hold)

void trackingReset(void) {
    haveFilter = 0;
    ref100   = (FIXED_REF_SIZE > 0) ? FIXED_REF_SIZE * 100 : 0;
    refSum   = 0;
    refCount = 0;
    movingX  = movingD = 0;
    lostLoops = 0;
    cmdVx = cmdVy = 0;
}

int trackingRefSize(void) { return (int) (ref100 / 100); }

static void output(DriveCmd_t *out, int32_t vx, int32_t vy) {
    // Mecanum mixing adds the terms (FL = vx + vy + wz, ...): keep
    // |vx| + |vy| <= 100 so no wheel saturates and the direction stays right.
    int32_t total = iabs(vx) + iabs(vy);
    if (total > 100) { vx = vx * 100 / total; vy = vy * 100 / total; }
    cmdVx = vx;
    cmdVy = vy;
    out->vx = (int8_t) vx;
    out->vy = (int8_t) vy;
    out->wz = 0;
}

void trackingUpdate(int found, const HuskyBlock_t *box, DriveCmd_t *out) {
    if (ref100 == 0 && FIXED_REF_SIZE > 0) ref100 = FIXED_REF_SIZE * 100;

    if (!found) {
        // Short dropout: keep strafing the way we were, never drive blind.
        // Longer: ramp to a stop. The reference size is kept.
        int32_t vy = 0;
        if (haveFilter && lostLoops < LOST_HOLD_LOOPS) { lostLoops++; vy = cmdVy; }
        else { haveFilter = 0; movingX = movingD = 0; }
        output(out, slew(cmdVx, 0, SLEW_PER_LOOP * 2), slew(cmdVy, vy, SLEW_PER_LOOP * 2));
        return;
    }
    lostLoops = 0;

    // 1. Low-pass filter the box
    int32_t x100 = (int32_t) box->xCenter * 100;
    int32_t s100 = boxSize100(box);
    if (!haveFilter) {
        fx100 = x100;
        fs100 = s100;
        prevErrX100 = x100 - (HUSKY_FRAME_W / 2) * 100;
        haveFilter = 1;
    } else {
        fx100 += (x100 - fx100) * SMOOTH_X100 / 100;
        fs100 += (s100 - fs100) * SMOOTH_SIZE_X100 / 100;
    }

    // 2. Lock on: average the first REF_FRAMES sizes as the distance to keep
    if (ref100 == 0) {
        refSum += s100 / 100;
        if (++refCount >= REF_FRAMES) ref100 = (refSum * 100) / refCount;
    }

    // 3. Left/right: strafe toward the object. + errX = object right of center.
    int32_t errX100 = fx100 - (HUSKY_FRAME_W / 2) * 100;
    int32_t dErr100 = errX100 - prevErrX100;            // + = box moving right
    prevErrX100 = errX100;
    int32_t errX = errX100 / 100;

    if (!movingX && iabs(errX) > X_START) movingX = 1;
    if ( movingX && iabs(errX) < X_STOP)  movingX = 0;
    int32_t vy = 0;
    if (movingX) {
        int32_t mag = ((iabs(errX) - X_STOP) * KP_X_X100) / 100;
        if (mag < 1) mag = 1;
        int32_t p = (errX > 0) ? mag : -mag;
        int32_t d = (dErr100 * KD_X_X100) / 10000;       // brakes if coming back
        vy = p + d;
        if ((errX > 0 && vy < 0) || (errX < 0 && vy > 0)) vy = 0;   // brake, never reverse
        vy = clamp(vy, MAX_STRAFE) * STRAFE_SIGN;
    }

    // 4. Distance: + errS = box smaller than the reference = object farther away
    int32_t vx = 0;
    if (ref100 > 0) {
        int32_t errS = ((ref100 - fs100) * 100) / ref100;   // percent
        if (!movingD && iabs(errS) > SIZE_START) movingD = 1;
        if ( movingD && iabs(errS) < SIZE_STOP)  movingD = 0;
        if (movingD) {
            int32_t mag = ((iabs(errS) - SIZE_STOP) * KP_SIZE_X100) / 100;
            if (mag < 1) mag = 1;
            vx = clamp((errS > 0) ? mag : -mag, MAX_FWD) * FWD_SIGN;
        }
    }

    output(out, slew(cmdVx, vx, SLEW_PER_LOOP), slew(cmdVy, vy, SLEW_PER_LOOP));
}
