// tracking.c
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Bounding box -> body velocity command. See tracking.h.

#include "tracking.h"

static int32_t clamp(int32_t v, int32_t lim) {
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

static int32_t iabs(int32_t v) { return (v < 0) ? -v : v; }

// Proportional term with a deadband: zero inside the band, and the output
// starts from zero at the edge of the band (no jump when leaving it).
static int32_t pWithDeadband(int32_t err, int32_t band, int32_t kp_x100) {
    if (err >  band) return ((err - band) * kp_x100) / 100;
    if (err < -band) return ((err + band) * kp_x100) / 100;
    return 0;
}

// State kept between loops
static int        haveHistory = 0;   // filter has a value
static int32_t    fx100, fw100;      // filtered xCenter and width, x100 (fixed point)
static int32_t    prevErrX100;       // last filtered errX, x100
static int        lostLoops = 0;
static DriveCmd_t lastCmd;

void trackingReset(void) {
    haveHistory = 0;
    lostLoops   = 0;
    lastCmd.vx = lastCmd.vy = lastCmd.wz = 0;
}

void trackingUpdate(int found, const HuskyBlock_t *box, DriveCmd_t *out) {
    out->vx = 0;
    out->vy = 0;
    out->wz = 0;

    if (!found) {
        // Short dropouts: keep turning/strafing toward where it was, but don't
        // drive forward blind. Longer: stop and forget the history.
        if (haveHistory && lostLoops < LOST_HOLD_LOOPS) {
            lostLoops++;
            out->vy = lastCmd.vy;
            out->wz = lastCmd.wz;
        } else {
            trackingReset();
        }
        return;
    }
    lostLoops = 0;

    // 1. Low-pass filter the box (fixed point x100 so small steps are not lost)
    int32_t x100 = (int32_t) box->xCenter * 100;
    int32_t w100 = (int32_t) box->width   * 100;
    if (!haveHistory) {
        fx100 = x100;
        fw100 = w100;
        prevErrX100 = x100 - (HUSKY_FRAME_W / 2) * 100;
        haveHistory = 1;
    } else {
        fx100 += (x100 - fx100) * SMOOTH_X100 / 100;
        fw100 += (w100 - fw100) * SMOOTH_X100 / 100;
    }

    // 2. Left/right: PD with a deadband. + errX = object right of center.
    int32_t errX100 = fx100 - (HUSKY_FRAME_W / 2) * 100;
    int32_t dErr100 = errX100 - prevErrX100;           // + = moving right
    prevErrX100 = errX100;
    int32_t errX = errX100 / 100;

    int32_t side = 0;
    if (iabs(errX) > DEADBAND_X) {
        int32_t p = pWithDeadband(errX, DEADBAND_X, KP_X_X100);
        if (p == 0) p = (errX > 0) ? 1 : -1;   // just outside the band: gentle move
                                               // (the FPGA's MIN_DUTY makes 1 a real move)
        int32_t d = (dErr100 * KD_X_X100) / 10000;
        side = p + d;
        // The D term may brake to a stop but never push the wrong way
        if ((errX > 0 && side < 0) || (errX < 0 && side > 0)) side = 0;
    }
    side = clamp(side, MAX_TURN) * TURN_SIGN;

    // 3. Distance: + errW = object too far (box too small)
    int32_t errW = TARGET_WIDTH - fw100 / 100;
    int32_t fwd  = clamp(pWithDeadband(errW, DEADBAND_WIDTH, KP_DIST_X100), MAX_FWD) * FWD_SIGN;

    // Turn first: less forward speed while the object is off center
    int32_t off = iabs(errX);
    fwd = (off >= TURN_FIRST_PX) ? 0 : fwd * (TURN_FIRST_PX - off) / TURN_FIRST_PX;

    int32_t vx = fwd, vy = 0, wz = 0;
#if TRACK_USE_STRAFE
    vy = side;                                    // slide sideways, keep facing forward
#else
    wz = side;                                    // turn toward the object
#endif

    // 4. Mecanum mixing adds the three terms (FL = vx + vy + wz, ...), so keep
    //    |vx| + |vy| + |wz| <= 100 to avoid saturating a wheel and distorting the motion.
    int32_t total = iabs(vx) + iabs(vy) + iabs(wz);
    if (total > 100) {
        vx = vx * 100 / total;
        vy = vy * 100 / total;
        wz = wz * 100 / total;
    }

    out->vx = (int8_t) vx;
    out->vy = (int8_t) vy;
    out->wz = (int8_t) wz;
    lastCmd = *out;
}
