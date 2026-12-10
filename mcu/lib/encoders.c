// encoders.c
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// FPGA tick counts -> rev/s and totals. See encoders.h.

#include "encoders.h"
#include "fpga_link.h"

static WheelSpeeds_t ws;
static int      haveSeq = 0;
static uint8_t  lastSeq;
static uint32_t lastNewMs = 0;
static int8_t   lastDir[4] = { 1, 1, 1, 1 };   // last commanded direction

const WheelSpeeds_t *encodersGet(void) { return &ws; }

// Same mixing as the FPGA (mecanum_mixer.sv), in robot terms (+ = forward)
static void wheelCommands(const DriveCmd_t *c, int32_t out[4]) {
    out[0] = c->vx + c->vy + c->wz;        // front-left
    out[1] = c->vx - c->vy - c->wz;        // front-right
    out[2] = c->vx - c->vy + c->wz;        // rear-left
    out[3] = c->vx + c->vy - c->wz;        // rear-right
}

static void clearSpeeds(void) {
    ws.ok = 0;
    for (int w = 0; w < 4; w++) ws.rpsX100[w] = 0;
}

void encodersUpdate(const DriveCmd_t *cmd, uint32_t nowMs) {
    const FpgaReply_t *r = fpgaReply();

    // Direction of each wheel, from the command (a stopped wheel keeps the
    // last one, so a coasting wheel doesn't flip sign)
    int32_t want[4];
    wheelCommands(cmd, want);
    for (int w = 0; w < 4; w++) {
        if (want[w] > 0) lastDir[w] = 1;
        if (want[w] < 0) lastDir[w] = -1;
    }

    if (!r->valid) {
        // No good frame: MISO not connected, SW7 switch 7 off, or the FPGA
        // has a bitstream without the speed telemetry
        if (nowMs - lastNewMs > 3 * ENC_WINDOW_MS) { clearSpeeds(); haveSeq = 0; }
        return;
    }
    if (haveSeq && r->seq == lastSeq) {    // same window as last loop
        if (nowMs - lastNewMs > 3 * ENC_WINDOW_MS) clearSpeeds();   // FPGA stopped counting?
        return;
    }
    if (haveSeq) ws.missed += (uint8_t)(r->seq - lastSeq - 1);
    haveSeq   = 1;
    lastSeq   = r->seq;
    lastNewMs = nowMs;
    ws.ok     = 1;

    for (int w = 0; w < 4; w++) {
        int32_t c = (int32_t) r->ticks[w] * lastDir[w];
        ws.total[w] += c;
        // rev/s x 100 = c / (ticks_per_rev * window_s) * 100, rounded
        int32_t num = c * 100 * 1000;
        int32_t den = (int32_t) ENC_TICKS_PER_REV * ENC_WINDOW_MS;
        ws.rpsX100[w] = (num >= 0 ? num + den / 2 : num - den / 2) / den;
    }
}
