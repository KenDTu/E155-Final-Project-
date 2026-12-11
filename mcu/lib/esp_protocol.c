// esp_protocol.c
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Line protocol between the STM32 and the ESP32-CAM. See esp_protocol.h.
// Plain C with no hardware access, so it can be tested on a PC.

#include "esp_protocol.h"

uint8_t espChecksum(const char *s, int n) {
    uint8_t x = 0;
    for (int i = 0; i < n; i++) x ^= (uint8_t) s[i];
    return x;
}

void espLineInit(EspLineBuf_t *lb) {
    lb->len    = 0;
    lb->active = 0;
    lb->buf[0] = '\0';
}

int espLineFeed(EspLineBuf_t *lb, char c) {
    if (c == '$') {                       // start of a line (also resyncs after noise)
        lb->buf[0] = '$';
        lb->len    = 1;
        lb->active = 1;
        return 0;
    }
    if (!lb->active) return 0;            // garbage between lines
    if (c == '\r') return 0;
    if (c == '\n') {                      // end of line
        lb->buf[lb->len] = '\0';
        lb->active = 0;
        return 1;
    }
    if (lb->len >= ESP_LINE_MAX) {        // too long: drop it
        lb->active = 0;
        return 0;
    }
    lb->buf[lb->len++] = c;
    return 0;
}

static int hexValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// Parses an optional '-' and 1..3 digits at *p, then expects 'end'.
// Returns 1 and moves *p past 'end' on success.
static int parseInt(const char **p, char end, int32_t *out) {
    const char *s = *p;
    int neg = 0, digits = 0;
    int32_t v = 0;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9' && digits < 4) {
        v = v * 10 + (*s - '0');
        s++; digits++;
    }
    if (digits == 0 || digits > 3 || *s != end) return 0;
    *out = neg ? -v : v;
    *p = s + 1;
    return 1;
}

static int8_t clamp100(int32_t v) {
    if (v >  100) return  100;
    if (v < -100) return -100;
    return (int8_t) v;
}

int espParseCommand(const char *line, EspCommand_t *cmd) {
    // Find the '*' and check the checksum of everything between '$' and '*'
    if (line[0] != '$') return 0;
    int star = -1;
    for (int i = 1; line[i] != '\0'; i++) {
        if (line[i] == '*') { star = i; break; }
    }
    if (star < 0) return 0;
    int h1 = hexValue(line[star + 1]);
    int h2 = (h1 < 0) ? -1 : hexValue(line[star + 2]);
    if (h1 < 0 || h2 < 0 || line[star + 3] != '\0') return 0;
    if (espChecksum(line + 1, star - 1) != (uint8_t)((h1 << 4) | h2)) return 0;

    // "$C,<mode>,<vx>,<vy>,<wz>*"
    const char *p = line + 1;
    if (p[0] != 'C' || p[1] != ',') return 0;
    p += 2;
    RobotMode_t mode;
    if      (*p == 'M') mode = MODE_MANUAL;
    else if (*p == 'T') mode = MODE_TRACKING;
    else return 0;
    p++;
    if (*p != ',') return 0;
    p++;

    int32_t vx, vy, wz;
    if (!parseInt(&p, ',', &vx)) return 0;
    if (!parseInt(&p, ',', &vy)) return 0;
    if (!parseInt(&p, '*', &wz)) return 0;

    cmd->mode = mode;
    cmd->vx   = clamp100(vx);
    cmd->vy   = clamp100(vy);
    cmd->wz   = clamp100(wz);
    return 1;
}

// Small helpers to build the status line without snprintf
static int putChar(char *out, int n, int size, char c) {
    if (n < size - 1) out[n] = c;
    return n + 1;
}

static int putInt(char *out, int n, int size, int32_t v) {
    char tmp[12];
    int  k = 0;
    if (v < 0) { n = putChar(out, n, size, '-'); v = -v; }
    do { tmp[k++] = (char)('0' + v % 10); v /= 10; } while (v > 0);
    while (k > 0) n = putChar(out, n, size, tmp[--k]);
    return n;
}

int espFormatStatus(const EspStatus_t *st, char *out, int outSize) {
    const int32_t f[10] = { st->found ? 1 : 0, st->x, st->y, st->w, st->h,
                            st->vx, st->vy, st->wz,
                            st->enabled ? 1 : 0, st->huskyOk ? 1 : 0 };
    int n = 0;
    n = putChar(out, n, outSize, '$');
    n = putChar(out, n, outSize, 'S');
    n = putChar(out, n, outSize, ',');
    n = putChar(out, n, outSize, (st->mode == MODE_TRACKING) ? 'T' : 'M');
    for (int i = 0; i < 10; i++) {
        n = putChar(out, n, outSize, ',');
        n = putInt(out, n, outSize, f[i]);
    }
    n = putChar(out, n, outSize, ',');
    n = putInt(out, n, outSize, (int32_t)(st->uptimeS > 999999u ? 999999u : st->uptimeS));
    n = putChar(out, n, outSize, ',');
    n = putChar(out, n, outSize, st->resetCause ? st->resetCause : '?');
    n = putChar(out, n, outSize, '*');
    if (n + 4 >= outSize) return 0;          // did not fit

    static const char hex[] = "0123456789ABCDEF";
    uint8_t cs = espChecksum(out + 1, n - 2); // between '$' and '*'
    n = putChar(out, n, outSize, hex[cs >> 4]);
    n = putChar(out, n, outSize, hex[cs & 0xF]);
    n = putChar(out, n, outSize, '\r');
    n = putChar(out, n, outSize, '\n');
    out[n] = '\0';
    return n;
}

// Ends a line: "*HH\r\n" with the XOR of everything between '$' and '*'
static int finishLine(char *out, int n, int outSize) {
    n = putChar(out, n, outSize, '*');
    if (n + 4 >= outSize) return 0;          // did not fit
    static const char hex[] = "0123456789ABCDEF";
    uint8_t cs = espChecksum(out + 1, n - 2);
    n = putChar(out, n, outSize, hex[cs >> 4]);
    n = putChar(out, n, outSize, hex[cs & 0xF]);
    n = putChar(out, n, outSize, '\r');
    n = putChar(out, n, outSize, '\n');
    out[n] = '\0';
    return n;
}

int espFormatWheels(const EspWheels_t *wh, char *out, int outSize) {
    int n = 0;
    n = putChar(out, n, outSize, '$');
    n = putChar(out, n, outSize, 'W');
    n = putChar(out, n, outSize, ',');
    n = putInt(out, n, outSize, wh->ok);
    for (int i = 0; i < 4; i++) { n = putChar(out, n, outSize, ','); n = putInt(out, n, outSize, wh->rpsX100[i]); }
    for (int i = 0; i < 4; i++) {
        int32_t t = wh->total[i];
        if (t >  999999999) t =  999999999;      // keep it to 10 characters
        if (t < -999999999) t = -999999999;
        n = putChar(out, n, outSize, ',');
        n = putInt(out, n, outSize, t);
    }
    return finishLine(out, n, outSize);
}
