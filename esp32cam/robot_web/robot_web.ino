// robot_web.ino
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// ESP32-CAM (AI-Thinker) web server for the robot:
//   * Wi-Fi access point "E155-Robot" (password e155robot). Connect your phone
//     or laptop to it and open http://192.168.4.1
//   * Page with "Manual Drive" / "Object Tracking" buttons, a joystick and the
//     camera picture (web_page.h).
//   * Sends the mode and joystick to the STM32 over UART 20 times per second,
//     and shows the STM32's status lines on the page.
//
// Arduino IDE setup:
//   Boards Manager: "esp32" by Espressif. Board: "AI Thinker ESP32-CAM".
//   No extra libraries: esp_camera and esp_http_server come with the board package.
//   Upload with an FTDI/USB-serial adapter (GPIO0 to GND while resetting) or the
//   ESP32-CAM-MB USB board. Serial Monitor at 115200 shows debug messages.
//
// Wiring to the STM32 (3.3 V logic on both sides, grounds connected):
//   ESP32-CAM GPIO13 (UART2 RX)  <-  STM32 PB6 (USART1_TX)
//   ESP32-CAM GPIO14 (UART2 TX)  ->  STM32 PB7 (USART1_RX)
//   ESP32-CAM 5V / GND from a 5 V supply that can give >= 500 mA (Wi-Fi + camera peaks).
// GPIO13/14 are used instead of the USB serial pins (GPIO1/3), so uploading
// and the Serial Monitor still work, and the ESP32's boot messages never reach the STM32.
//
// Message format (same as mcu/lib/esp_protocol.h):
//   ESP32 -> STM32 every 50 ms : $C,<M|T>,<vx>,<vy>,<wz>*HH
//   STM32 -> ESP32 every 200 ms: $S,<M|T>,<found>,<x>,<y>,<w>,<h>,<vx>,<vy>,<wz>,<enabled>,<husky>,<up>,<rst>*HH
//   STM32 -> ESP32 every 200 ms: $W,<ok>,<fl>,<fr>,<rl>,<rr>,<tfl>,<tfr>,<trl>,<trr>*HH
//     wheel speeds from the encoders (channel A only): rev/s x 100, sign =
//     commanded direction; totals in encoder ticks (240 = one wheel turn)
//   HH = XOR of the characters between '$' and '*', in hex.

#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "web_page.h"

// ---------------- settings ----------------
#define USE_ACCESS_POINT 1          // 1 = the ESP32 makes its own Wi-Fi network
const char *AP_SSID   = "E155-Robot";
const char *AP_PASS   = "e155robot";   // at least 8 characters
const char *HOME_SSID = "your-wifi";   // only used if USE_ACCESS_POINT = 0
const char *HOME_PASS = "your-password";

#define ENABLE_CAMERA       1       // 0 = control page only, no picture
#define CAMERA_VFLIP        1       // camera mounted upside down: VFLIP 1 + HMIRROR 1 = rotate 180°
#define CAMERA_HMIRROR      1       // if the picture is now mirrored (text backwards), set this to 0
#define CAMERA_SIZE         FRAMESIZE_QVGA   // 320x240 (fast). FRAMESIZE_VGA = 640x480 (slower)
#define LINK_RX_PIN         13      // from STM32 PB6
#define LINK_TX_PIN         14      // to   STM32 PB7
#define LINK_BAUD           115200
#define SEND_PERIOD_MS      50      // command to the STM32 at 20 Hz
#define JOYSTICK_TIMEOUT_MS 500     // page silent this long -> joystick = 0
#define STM_TIMEOUT_MS      1000    // no status line this long -> "STM32 not answering"
#define FLASH_LED_PIN       4       // the bright white LED; kept off

HardwareSerial &Link = Serial2;

// ---------------- state shared by the web server task and loop() ----------------
struct Control {                    // from the web page
  char     mode;                    // 'M' or 'T'
  int      vx, vy, wz;              // -100..100
  uint32_t lastPageMs;              // last /cmd request
};
struct StmStatus {                  // from the STM32
  char     mode;
  int      found, x, y, w, h, vx, vy, wz, enabled, husky;
  int      up;                      // STM32 uptime in seconds (-1 = old firmware)
  char     rst;                     // why the STM32 last restarted ('B' = power/brown-out)
  uint32_t lastMs;                  // when the last valid line arrived (0 = never)
};

struct Wheels {                     // from the STM32 ($W line)
  int      ok;                      // 1 = fresh, 0 = no FPGA reply
  int      rps[4];                  // rev/s x 100: FL FR RL RR
  long     total[4];                // encoder ticks since the STM32 started
  uint32_t lastMs;                  // 0 = never
};

static portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
static Control   ctrl = { 'M', 0, 0, 0, 0 };
static StmStatus stm  = {};
static Wheels    wheels = {};
static uint32_t  stmGood = 0, stmBad = 0;     // status lines from the STM32
static uint32_t  stmBytes = 0;                 // every byte heard from the STM32
static uint32_t  stmRestarts = 0;              // times its uptime went backwards

static httpd_handle_t webServer    = NULL;   // port 80: page + /cmd
static httpd_handle_t streamServer = NULL;   // port 81: /stream

// ---------------- protocol helpers ----------------
static uint8_t xorChecksum(const char *s, int n) {
  uint8_t x = 0;
  for (int i = 0; i < n; i++) x ^= (uint8_t) s[i];
  return x;
}

static int clamp100(int v) { return v > 100 ? 100 : (v < -100 ? -100 : v); }

// Parses "$S,T,1,160,120,80,64,-45,0,100,1,1*39". Returns true if valid.
static bool parseStatusLine(const char *line, StmStatus &out) {
  const char *star = strchr(line, '*');
  if (line[0] != '$' || !star || strlen(star) != 3) return false;
  unsigned cs;
  if (sscanf(star + 1, "%2x", &cs) != 1) return false;
  if (xorChecksum(line + 1, star - line - 1) != cs) return false;

  StmStatus s = {};
  char m, r = '?';
  s.up = -1;
  int n = sscanf(line, "$S,%c,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%c*",
                 &m, &s.found, &s.x, &s.y, &s.w, &s.h, &s.vx, &s.vy, &s.wz, &s.enabled, &s.husky, &s.up, &r);
  if (n == 11) s.up = -1;                    // older STM32 firmware without up/rst
  else if (n != 13) return false;
  if (m != 'M' && m != 'T') return false;
  s.mode = m;
  s.rst  = r;
  out = s;
  return true;
}

// Checks the checksum and reads a "$W,..." wheel speed line.
static bool parseWheelLine(const char *line, Wheels &out) {
  const char *star = strchr(line, '*');
  if (strncmp(line, "$W,", 3) != 0 || !star || strlen(star) != 3) return false;
  unsigned cs;
  if (sscanf(star + 1, "%2x", &cs) != 1) return false;
  if (xorChecksum(line + 1, star - line - 1) != cs) return false;
  Wheels w = {};
  int n = sscanf(line, "$W,%d,%d,%d,%d,%d,%ld,%ld,%ld,%ld*",
                 &w.ok, &w.rps[0], &w.rps[1], &w.rps[2], &w.rps[3],
                 &w.total[0], &w.total[1], &w.total[2], &w.total[3]);
  if (n != 9) return false;
  out = w;
  return true;
}

// Builds "$C,<mode>,<vx>,<vy>,<wz>*HH\r\n". Returns its length.
static int buildCommandLine(const Control &c, char *out, size_t size) {
  char body[40];
  int n = snprintf(body, sizeof body, "C,%c,%d,%d,%d", c.mode, c.vx, c.vy, c.wz);
  return snprintf(out, size, "$%s*%02X\r\n", body, xorChecksum(body, n));
}

// ---------------- HTTP: page ----------------
static esp_err_t pageHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, WEB_PAGE, HTTPD_RESP_USE_STRLEN);
}

// ---------------- HTTP: /cmd?m=M&x=..&y=..&r=.. ----------------
// Stores the mode and joystick and answers with the STM32's status as JSON.
static esp_err_t cmdHandler(httpd_req_t *req) {
  char query[96], val[12];
  Control c;
  portENTER_CRITICAL(&stateMux);
  c = ctrl;
  portEXIT_CRITICAL(&stateMux);

  if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK) {
    if (httpd_query_key_value(query, "m", val, sizeof val) == ESP_OK && (val[0] == 'M' || val[0] == 'T'))
      c.mode = val[0];
    if (httpd_query_key_value(query, "x", val, sizeof val) == ESP_OK) c.vx = clamp100(atoi(val));
    if (httpd_query_key_value(query, "y", val, sizeof val) == ESP_OK) c.vy = clamp100(atoi(val));
    if (httpd_query_key_value(query, "r", val, sizeof val) == ESP_OK) c.wz = clamp100(atoi(val));
  }
  if (c.mode != 'M') c.vx = c.vy = c.wz = 0;   // joystick only counts in Manual Drive
  c.lastPageMs = millis();

  StmStatus s;
  Wheels    wh;
  uint32_t  good, bad, bytes, restarts;
  portENTER_CRITICAL(&stateMux);
  ctrl = c;
  s = stm;
  wh = wheels;
  good = stmGood; bad = stmBad; bytes = stmBytes; restarts = stmRestarts;
  portEXIT_CRITICAL(&stateMux);

  // Link counters, so the page can tell "silent" from "garbled"
  char link[128];
  snprintf(link, sizeof link,
           "\"link\":{\"bytes\":%lu,\"good\":%lu,\"bad\":%lu,\"restarts\":%lu,\"up\":%d,\"rst\":\"%c\",\"age\":%ld}",
           (unsigned long) bytes, (unsigned long) good, (unsigned long) bad, (unsigned long) restarts,
           s.lastMs ? s.up : -1, (s.lastMs && s.rst) ? s.rst : '?',
           s.lastMs ? (long) (millis() - s.lastMs) : -1L);

  // Wheel speeds (null if no $W line for STM_TIMEOUT_MS)
  char wjson[200];
  if (wh.lastMs != 0 && (millis() - wh.lastMs) < STM_TIMEOUT_MS) {
    snprintf(wjson, sizeof wjson,
             "\"wheels\":{\"ok\":%d,\"rps\":[%d,%d,%d,%d],\"cnt\":[%ld,%ld,%ld,%ld]}",
             wh.ok, wh.rps[0], wh.rps[1], wh.rps[2], wh.rps[3],
             wh.total[0], wh.total[1], wh.total[2], wh.total[3]);
  } else {
    snprintf(wjson, sizeof wjson, "\"wheels\":null");
  }

  char json[640];
  bool stmOk = s.lastMs != 0 && (millis() - s.lastMs) < STM_TIMEOUT_MS;
  if (stmOk) {
    snprintf(json, sizeof json,
             "{\"mode\":\"%c\",\"stm\":{\"mode\":\"%c\",\"found\":%d,\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d,"
             "\"vx\":%d,\"vy\":%d,\"wz\":%d,\"en\":%d,\"husky\":%d},%s,%s}",
             c.mode, s.mode, s.found, s.x, s.y, s.w, s.h, s.vx, s.vy, s.wz, s.enabled, s.husky, link, wjson);
  } else {
    snprintf(json, sizeof json, "{\"mode\":\"%c\",\"stm\":null,%s,%s}", c.mode, link, wjson);
  }
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

// ---------------- HTTP: /stream (MJPEG, port 81) ----------------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_TYPE     = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART     = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t streamHandler(httpd_req_t *req) {
  char part[64];
  esp_err_t res = httpd_resp_set_type(req, STREAM_TYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  while (res == ESP_OK) {                     // until the browser disconnects
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    size_t hlen = snprintf(part, sizeof part, STREAM_PART, (unsigned) fb->len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *) fb->buf, fb->len);
    esp_camera_fb_return(fb);
  }
  return res;
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port   = 32768;
  httpd_uri_t page = { "/",    HTTP_GET, pageHandler, NULL };
  httpd_uri_t cmd  = { "/cmd", HTTP_GET, cmdHandler,  NULL };
  if (httpd_start(&webServer, &cfg) == ESP_OK) {
    httpd_register_uri_handler(webServer, &page);
    httpd_register_uri_handler(webServer, &cmd);
  } else {
    Serial.println("Web server on port 80 failed to start");
  }

#if ENABLE_CAMERA
  // Separate server: the stream handler never returns while someone watches
  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port   = 32769;
  httpd_uri_t stream = { "/stream", HTTP_GET, streamHandler, NULL };
  if (httpd_start(&streamServer, &scfg) == ESP_OK) {
    httpd_register_uri_handler(streamServer, &stream);
  }
#endif
}

// ---------------- camera (AI-Thinker ESP32-CAM pins) ----------------
static bool startCamera() {
  camera_config_t c = {};
  c.pin_pwdn = 32;  c.pin_reset = -1;  c.pin_xclk = 0;
  c.pin_sccb_sda = 26;  c.pin_sccb_scl = 27;
  c.pin_d7 = 35;  c.pin_d6 = 34;  c.pin_d5 = 39;  c.pin_d4 = 36;
  c.pin_d3 = 21;  c.pin_d2 = 19;  c.pin_d1 = 18;  c.pin_d0 = 5;
  c.pin_vsync = 25;  c.pin_href = 23;  c.pin_pclk = 22;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer   = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = CAMERA_SIZE;
  c.jpeg_quality = 12;                        // 10..63, lower = better picture
  c.fb_count     = psramFound() ? 2 : 1;
  c.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode    = CAMERA_GRAB_LATEST;        // always the newest frame
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed (0x%x). Check the ribbon cable. Control page still works.\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, CAMERA_VFLIP);
    s->set_hmirror(s, CAMERA_HMIRROR);
  }
  Serial.println("Camera OK: picture at http://192.168.4.1:81/stream");
  return true;
}

// ---------------- setup / loop ----------------
void setup() {
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  Serial.begin(115200);                                         // USB debug
  Link.begin(LINK_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);  // STM32
  Serial.println("\nE155 robot web server");

#if ENABLE_CAMERA
  startCamera();
#endif

#if USE_ACCESS_POINT
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.printf("Wi-Fi network \"%s\" (password %s). Open http://%s\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(HOME_SSID, HOME_PASS);
  WiFi.setSleep(false);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nOpen http://%s\n", WiFi.localIP().toString().c_str());
#endif

  startServers();
}

void loop() {
  static char     line[140];
  static int      len = 0;
  static bool     inLine = false;
  static uint32_t lastSend = 0, lastPrint = 0;

  // 1. Status lines from the STM32
  while (Link.available()) {
    char ch = (char) Link.read();
    portENTER_CRITICAL(&stateMux);
    stmBytes++;
    portEXIT_CRITICAL(&stateMux);
    if (ch == '$') { inLine = true; len = 0; }
    if (!inLine || ch == '\r') continue;
    if (ch == '\n') {
      line[len] = '\0';
      inLine = false;
      StmStatus s;
      Wheels    w;
      if (line[1] == 'W') {                  // wheel speeds
        bool ok = parseWheelLine(line, w);
        portENTER_CRITICAL(&stateMux);
        if (ok) {
          w.lastMs = millis();
          if (w.lastMs == 0) w.lastMs = 1;
          wheels = w;
          stmGood++;
        } else {
          stmBad++;
        }
        portEXIT_CRITICAL(&stateMux);
      } else if (parseStatusLine(line, s)) {
        s.lastMs = millis();
        if (s.lastMs == 0) s.lastMs = 1;     // 0 means "never"
        portENTER_CRITICAL(&stateMux);
        if (stm.lastMs != 0 && s.up >= 0 && stm.up >= 0 && s.up < stm.up) stmRestarts++;
        stm = s;
        stmGood++;
        portEXIT_CRITICAL(&stateMux);
      } else {
        portENTER_CRITICAL(&stateMux);
        stmBad++;
        portEXIT_CRITICAL(&stateMux);
      }
      continue;
    }
    if (len < (int) sizeof line - 1) line[len++] = ch;
    else inLine = false;                     // too long: drop
  }

  // 2. Command to the STM32 every 50 ms
  uint32_t now = millis();
  if (now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now;
    Control c;
    portENTER_CRITICAL(&stateMux);
    c = ctrl;
    portEXIT_CRITICAL(&stateMux);
    if (c.lastPageMs == 0 || now - c.lastPageMs > JOYSTICK_TIMEOUT_MS) {
      c.vx = c.vy = c.wz = 0;                // page closed / phone locked / Wi-Fi lost
    }
    char out[48];
    buildCommandLine(c, out, sizeof out);
    Link.print(out);
  }

  // 3. Debug once per second
  if (now - lastPrint >= 1000) {
    lastPrint = now;
    Serial.printf("clients %d | STM32 bytes %lu, lines ok %lu bad %lu, restarts %lu, up %d s, reset '%c' | mode %c\n",
                  WiFi.softAPgetStationNum(), (unsigned long) stmBytes, (unsigned long) stmGood,
                  (unsigned long) stmBad, (unsigned long) stmRestarts, stm.up, stm.rst ? stm.rst : '?', ctrl.mode);
  }
  delay(2);
}
