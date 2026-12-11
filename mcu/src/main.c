// main.c
// ESP32-CAM web page -> STM32 over UART: mode (Manual Drive / Object Tracking)
//                                         and the joystick.
// HuskyLens -> STM32L432KC over I2C (polled), Object Tracking algorithm.
// STM32 -> UPduino over SPI: bounding box + drive command (vx, vy, wz).
// The MCU decides HOW the robot should move (joystick or tracking.c); the
// FPGA turns that into the four mecanum wheel speeds and PWM (fpga/robot_top.sv).
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
//
// Wiring:
//   HuskyLens T (= SDA in I2C mode) -> PA10
//   HuskyLens R  (= SCL in I2C mode) -> PA9  
//   HuskyLens -  -> GND
//   HuskyLens +  -> 5V
// On the HuskyLens: General Settings -> Protocol Type -> I2C, then save.
//
// SPI to FPGA (dev board SW7 switches 5, 6, 7, 8 ON; 1-4 OFF):
//   switch 7 = PB4 MISO <- P12 (wheel speeds back from the FPGA)
//   PB3 SCK -> P21, PB5 MOSI -> P10, PA11 CE -> P20
//
// UART to ESP32-CAM (esp_link.h): PB6 TX -> GPIO13, PB7 RX <- GPIO14, GND.
//
// Modes (chosen with the buttons on the web page):
//   Manual Drive    : the web joystick drives the robot. If the joystick
//                     messages stop for 300 ms the robot stops.
//   Object Tracking : the robot follows the learned object by crab walking
//                     only (strafe to center it, forward/back to keep the
//                     box the size it was when tracking locked on; tracking.c).
// The robot starts in Object Tracking (START_MODE), so it works with no
// ESP32 connected. If the ESP32 stops talking for 300 ms, the joystick is
// zeroed and the robot goes back to START_MODE.
//
// SW2 (PA4) is a local STOP switch: each press toggles "motors allowed".
// Motors start allowed.
//
// Object Tracking: point the HuskyLens at the object, press the "learning"
// button (top-right button) so a box with "ID1" appears. Only learned objects
// are tracked, so you get at most one box with id = 1.

#include <stdio.h>
#include "STM32L432KC.h"
#include "STM32L432KC_I2C.h"
#include "huskylens.h"
#include "fpga_link.h"
#include "tracking.h"
#include "esp_link.h"
#include "encoders.h"

// SEGGER Embedded Studio sends printf to the debugger. On battery there is
// no debugger, and a debug printf can stop the program right there (then the
// web page says "STM32 not answering"). So only print while a debugger is
// attached; on battery the prints are skipped and the robot keeps running.
#define printf(...) do { \
        if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) printf(__VA_ARGS__); \
    } while (0)

#define START_ALGORITHM HUSKY_ALG_OBJECT_TRACKING
#define LOOP_PERIOD_MS  50      // 20 Hz polling (spec: at least 10 Hz)
#define DELAY_TIM       TIM15
#define ENABLE_BUTTON   PA4     // SW2 on the dev board, to GND when pressed
#define WEB_TIMEOUT_MS  300     // no command from the ESP32 for this long -> stop
#define STATUS_EVERY_MS 100     // $S and $W lines to the ESP32, alternating (5 Hz each)
#define START_MODE      MODE_TRACKING   // or MODE_MANUAL

// 1 = all four motors are wired so that the FPGA's "forward" spins them
// backward (joystick up drove the robot in reverse and left/right were
// swapped). Reversing every wheel is the same as negating vx, vy and wz,
// so it is done here, once, for both Manual Drive and Object Tracking.
// If only ONE wheel spins the wrong way, swap that motor's two wires on the
// L298N output instead.
#define MOTORS_REVERSED 1
#define HUSKY_RETRY_MS  2000    // retry connecting to the HuskyLens this often


HuskyResult_t         husky;          // full result of the latest request
volatile HuskyBlock_t target;         // tracked bounding box this frame
volatile int          targetFound;    // 1 if a box was seen
volatile int16_t      targetErrorX;   // + = target is right of center
volatile int16_t      targetErrorY;   // + = target is below center
volatile uint32_t     goodReads;      // successful requests
volatile uint32_t     badReads;       // failed requests
volatile int          lastError;      // last HUSKY_ERR_* code
volatile DriveCmd_t   drive;          // command sent to the FPGA
volatile int          motorsEnabled;  // toggled by SW2
volatile RobotMode_t  mode;           // MODE_MANUAL or MODE_TRACKING
EspCommand_t          web;            // latest command from the web page
volatile int          webAlive;       // 1 = ESP32 commands are arriving
volatile int          huskyReady;     // 1 = HuskyLens answered and is set up
volatile uint32_t     msTicks;        // milliseconds since reset (SysTick)

void SysTick_Handler(void) { msTicks++; }

// Pick the largest box 
static int pickLargest(const HuskyResult_t *r) {
    int best = -1;
    int32_t bestArea = -1;
    for (int i = 0; i < r->numBlocks; i++) {
        int32_t area = (int32_t) r->blocks[i].width * r->blocks[i].height;
        if (area > bestArea) { bestArea = area; best = i; }
    }
    return best;
}

// Explain a HUSKY_ERR_I2C in words.
static void printI2CError(void) {
    printf("  I2C %s while %s\n",
           (huskyLastI2C == I2C_NACK) ? "NACK (no device answered at 0x32)"
                                      : "TIMEOUT (bus stuck low / no pull-ups)",
           (huskyLastStage == HUSKY_STAGE_WRITE) ? "WRITING the request"
                                                 : "READING the reply");
}

// Startup checks: idle line levels and an I2C bus scan.
static void i2cDiagnostics(void) {
    //   reads 1 -> a 4.7k pull-up (or the powered HuskyLens)
    //   reads 0 -> this pin is not connected to anything pulled up
    pinResistor(I2C_SCL, GPIO_PULL_DOWN);
    pinResistor(I2C_SDA, GPIO_PULL_DOWN);
    delay_millis(DELAY_TIM, 1);
    int scl = digitalRead(I2C_SCL);
    int sda = digitalRead(I2C_SDA);
    pinResistor(I2C_SCL, GPIO_PULL_UP);
    pinResistor(I2C_SDA, GPIO_PULL_UP);
    printf("Pull-up check: SCL(PA9)=%d SDA(PA10)=%d  %s\n", scl, sda,
           (scl && sda) ? "(good: both pins see an external pull-up)"
                        : "(BAD: a 0 means that pin has no external pull-up)");

    // Does the STM32 actually drive the pins?
    uint32_t sclLow, sdaLow;
    i2cPinSelfTest(HUSKY_I2C_ADDR, &sclLow, &sdaLow);
    printf("Pin self-test: SCL low %lu times, SDA low %lu times  %s\n",
           (unsigned long) sclLow, (unsigned long) sdaLow,
           (sclLow && sdaLow) ? "(good: STM32 side works, problem is the HuskyLens side)"
                              : "(BAD: STM32 is not driving the pin(s) that read 0)");

    // Try every 7-bit address and print the ones that ACK.
    printf("Scanning I2C bus...\n");
    int found = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (i2cProbe(a)) {
            printf("  device at 0x%02X%s\n", a, (a == HUSKY_I2C_ADDR) ? "  <- HuskyLens" : "");
            found++;
        }
    }
    if (found == 0) {
        printf("  nothing found: SDA/SCL swapped? no common GND? Protocol Type not I2C?\n");
    }
}

// Sends the latest box and drive command to the FPGA.
static void sendToFPGA(int found, const HuskyBlock_t *box, const DriveCmd_t *cmd) {
    FpgaCommand_t c = {0};
    c.found   = (uint8_t) found;
    c.enable  = (uint8_t) motorsEnabled;
    if (found) {
        c.id      = (uint8_t) box->id;
        c.xCenter = (uint16_t) box->xCenter;
        c.yCenter = (uint16_t) box->yCenter;
        c.width   = (uint16_t) box->width;
        c.height  = (uint16_t) box->height;
    }
#if MOTORS_REVERSED
    c.vx = (int8_t) -cmd->vx;
    c.vy = (int8_t) -cmd->vy;
    c.wz = (int8_t) -cmd->wz;
#else
    c.vx = cmd->vx;
    c.vy = cmd->vy;
    c.wz = cmd->wz;
#endif
    fpgaSendCommand(&c);
}

// Toggles motorsEnabled on each press of SW2 (polled every loop = debounced).
// It is a local STOP: the web page cannot override it.
static void checkEnableButton(void) {
    static int lastLevel = 1;
    int level = digitalRead(ENABLE_BUTTON);
    if (lastLevel == 1 && level == 0) {
        motorsEnabled = !motorsEnabled;
        printf("Motors %s\n", motorsEnabled ? "ENABLED" : "STOPPED by SW2");
    }
    lastLevel = level;
}

// Joystick -> drive command. The FPGA adds vx, vy and wz for each wheel,
// so keep |vx| + |vy| + |wz| <= 100 (same rule as tracking.c).
static void manualUpdate(const EspCommand_t *c, DriveCmd_t *out) {
    int32_t vx = c->vx, vy = c->vy, wz = c->wz;
    int32_t total = (vx < 0 ? -vx : vx) + (vy < 0 ? -vy : vy) + (wz < 0 ? -wz : wz);
    if (total > 100) {
        vx = vx * 100 / total;
        vy = vy * 100 / total;
        wz = wz * 100 / total;
    }
    out->vx = (int8_t) vx;
    out->vy = (int8_t) vy;
    out->wz = (int8_t) wz;
}

static const char *modeName(RobotMode_t m) {
    return (m == MODE_TRACKING) ? "Object Tracking" : "Manual Drive";
}

// Reads all bytes from the ESP32 and updates mode / joystick / webAlive.
static void serviceWebLink(void) {
    static uint32_t lastCmdMs = 0;
    EspCommand_t c;

    if (espLinkPoll(&c)) {
        lastCmdMs = msTicks;
        if (!webAlive) printf("ESP32 link up\n");
        webAlive = 1;
        if (c.mode != mode) {
            printf("Mode: %s (from web page)\n", modeName(c.mode));
            if (c.mode == MODE_TRACKING) trackingReset();
        }
        mode = c.mode;
        web  = c;
    }

    if (webAlive && (msTicks - lastCmdMs) > WEB_TIMEOUT_MS) {
        webAlive = 0;
        printf("ESP32 link lost: joystick zeroed, back to start mode (lines ok %lu, bad %lu)\n",
               (unsigned long) espGoodLines, (unsigned long) espBadLines);
    }
    if (!webAlive) {
        if (mode != START_MODE && START_MODE == MODE_TRACKING) trackingReset();
        mode = START_MODE;                    // works without the web page
        web.vx = web.vy = web.wz = 0;
    }
}

// Connects to the HuskyLens and selects Object Tracking. Returns 1 on success.
static int huskyConnect(void) {
    lastError = huskyKnock();
    if (lastError != HUSKY_OK) {
        printf("HuskyLens: no answer (err %d)\n", lastError);
        if (lastError == HUSKY_ERR_I2C) printI2CError();
        return 0;
    }
    lastError = huskySetAlgorithm(START_ALGORITHM);
    printf("HuskyLens connected, algorithm %d (object tracking): %s\n", START_ALGORITHM,
           (lastError == HUSKY_OK) ? "OK" : "failed");
    return 1;
}

// One HuskyLens request. Updates target / targetFound. Prints at most once
// per second so Manual Drive keeps working smoothly without a camera.
static void serviceHusky(void) {
    static uint32_t lastTryMs = 0, lastMsgMs = 0;
    static int failsInARow = 0;

    targetFound = 0;
    if (!huskyReady) {
        if (msTicks - lastTryMs >= HUSKY_RETRY_MS) {
            lastTryMs  = msTicks;
            huskyReady = huskyConnect();
            failsInARow = 0;
        }
        return;
    }

    int r = huskyRequestAll(&husky);          // COMMAND_REQUEST (0x20)
    int talk = (msTicks - lastMsgMs) >= 1000;
    if (r != HUSKY_OK) {
        badReads++;
        lastError = r;
        if (talk) {
            lastMsgMs = msTicks;
            printf("Fail to request data from HUSKYLENS, recheck the connection! (err %d)\n", r);
            if (r == HUSKY_ERR_I2C) printI2CError();
        }
        if (++failsInARow >= 5) {             // unplugged? reconnect later
            huskyReady = 0;
            lastTryMs  = msTicks;
        }
        return;
    }
    failsInARow = 0;
    goodReads++;
    if (husky.numLearned == 0) {
        if (talk) { lastMsgMs = msTicks; printf("Nothing learned, press learn button on HUSKYLENS to learn one!\n"); }
        return;
    }
    int i = pickLargest(&husky);
    targetFound = (i >= 0);
    if (targetFound) {
        target       = husky.blocks[i];
        targetErrorX = target.xCenter - HUSKY_FRAME_W / 2;
        targetErrorY = target.yCenter - HUSKY_FRAME_H / 2;
    } else if (talk && mode == MODE_TRACKING) {
        lastMsgMs = msTicks;
        printf("No block appears on the screen!\n");
    }
}

// Why the STM32 last restarted (shown on the web page). On battery,
// repeated 'B' with a small uptime means the supply is dipping (brown-out).
static char resetCause = '?';

static char readResetCause(void) {
    uint32_t csr = RCC->CSR;
    char c = '?';
    if      (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) c = 'W';
    else if (csr & RCC_CSR_BORRSTF)                       c = 'B';
    else if (csr & RCC_CSR_SFTRSTF)                       c = 'S';
    else if (csr & RCC_CSR_LPWRRSTF)                      c = 'L';
    else if (csr & RCC_CSR_PINRSTF)                       c = 'P';
    RCC->CSR |= RCC_CSR_RMVF;                             // clear for next time
    return c;
}

// Wheel speed line for the web page.
static void sendWheelsToWeb(void) {
    const WheelSpeeds_t *ws = encodersGet();
    EspWheels_t wh;
    wh.ok = ws->ok;
    for (int i = 0; i < 4; i++) {
        wh.rpsX100[i] = ws->rpsX100[i];
        wh.total[i]   = ws->total[i];
    }
    espLinkSendWheels(&wh);
}

// Status line for the web page.
static void sendStatusToWeb(int found, const HuskyBlock_t *box, const DriveCmd_t *cmd) {
    EspStatus_t st;
    st.mode    = mode;
    st.found   = (uint8_t) found;
    st.x       = found ? (uint16_t) box->xCenter : 0;
    st.y       = found ? (uint16_t) box->yCenter : 0;
    st.w       = found ? (uint16_t) box->width   : 0;
    st.h       = found ? (uint16_t) box->height  : 0;
    st.vx      = cmd->vx;
    st.vy      = cmd->vy;
    st.wz      = cmd->wz;
    st.enabled = (uint8_t) motorsEnabled;
    st.huskyOk = (uint8_t) huskyReady;
    st.uptimeS = msTicks / 1000;
    st.resetCause = resetCause;
    espLinkSendStatus(&st);
}

int main(void) {
    resetCause = readResetCause();

    // System setup: 80 MHz clock, timer for delays
    configureFlash();                          // 4 wait states needed at 80 MHz
    configureClock();                          // PLL -> 80 MHz
    RCC->APB2ENR |= RCC_APB2ENR_TIM15EN;
    initTIM(DELAY_TIM);

    // 1 ms tick for timeouts (SystemCoreClock = 80 MHz after configureClock)
    SysTick_Config(SystemCoreClock / 1000);

    // SPI link to the FPGA (motors stay stopped until valid packets arrive)
    initFPGALink();
    motorsEnabled = 1;                         // SW2 = local STOP toggle
    mode          = START_MODE;

    // UART link to the ESP32-CAM web page. Say hello right away so the web
    // page knows the STM32 is alive even if the I2C/HuskyLens setup below
    // takes a while (or hangs).
    initEspLink();
    {
        HuskyBlock_t none = {0};
        DriveCmd_t   stop = {0};
        sendStatusToWeb(0, &none, &stop);
    }

    // Enable button: input with internal pull-up (dev board has no resistor)
    gpioEnable(GPIO_PORT_A);
    pinMode(ENABLE_BUTTON, GPIO_INPUT);
    pinResistor(ENABLE_BUTTON, GPIO_PULL_UP);

    // I2C setup (HuskyLens is specified for 100 kHz)
    initI2C(I2C_TIMING_100KHZ);
    delay_millis(DELAY_TIM, 1000);             // give the HuskyLens time to boot

    // The bus scan only prints to the debugger; skip it on battery so the
    // robot starts faster.
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        i2cDiagnostics();
    }
    {
        HuskyBlock_t none = {0};
        DriveCmd_t   stop = {0};
        sendStatusToWeb(0, &none, &stop);
    }

    // Try the HuskyLens once now. If it is not there, keep going: Manual
    // Drive works without it, and serviceHusky() retries every 2 s.
    printf("Knocking on HuskyLens at 0x%02X...\n", HUSKY_I2C_ADDR);
    huskyReady = huskyConnect();
    printf("Waiting for the ESP32-CAM web page (mode: %s)\n", modeName(mode));

    uint32_t lastStatusMs = 0;
    while (1) {
        checkEnableButton();
        serviceWebLink();                      // mode + joystick from the web page
        serviceHusky();                        // bounding box (both modes, for the web page)

        // Drive command for the current mode
        HuskyBlock_t box = target;
        int          found = targetFound;
        DriveCmd_t   cmd;
        if (mode == MODE_TRACKING) {
            trackingUpdate(found, &box, &cmd); // zero if the object is lost
        } else {
            EspCommand_t w = web;
            manualUpdate(&w, &cmd);            // zero if the link is lost
        }
        drive = cmd;

        // Always send, even when stopped: the FPGA stops the motors on its own
        // if packets stop arriving for 200 ms (e.g. MCU halted in the debugger).
        sendToFPGA(found, &box, &cmd);
        encodersUpdate(&cmd, msTicks);         // wheel speeds came back on MISO

        // To the web page: $S (status) and $W (wheel speeds) take turns every
        // 100 ms, so neither blocking send holds up the 50 ms loop for long.
        if (msTicks - lastStatusMs >= STATUS_EVERY_MS) {
            static int wheelsTurn = 0;
            lastStatusMs = msTicks;
            wheelsTurn = !wheelsTurn;
            if (wheelsTurn) {
                sendWheelsToWeb();
            } else {
                sendStatusToWeb(found, &box, &cmd);
                const WheelSpeeds_t *ws = encodersGet();
                printf("[%s] %s x=%3d size=%3d ref=%3d | vx=%4d vy=%4d wz=%4d | motors %s | web %s"
                       " | rev/s FL %ld FR %ld RL %ld RR %ld (x100)%s\n",
                       (mode == MODE_TRACKING) ? "TRACK " : "MANUAL",
                       found ? "box" : "---", found ? box.xCenter : 0,
                       found ? (box.width + box.height) / 2 : 0, trackingRefSize(),
                       cmd.vx, cmd.vy, cmd.wz, motorsEnabled ? "ON" : "STOPPED (SW2)",
                       webAlive ? "ok" : "no link",
                       (long) ws->rpsX100[0], (long) ws->rpsX100[1],
                       (long) ws->rpsX100[2], (long) ws->rpsX100[3],
                       ws->ok == 1 ? "" : " NO ENCODER DATA (SW7 switch 7 ON? FPGA bitstream with speed telemetry?)");
            }
        }

        delay_millis(DELAY_TIM, LOOP_PERIOD_MS);
    }
}
