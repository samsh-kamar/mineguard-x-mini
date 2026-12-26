/*
  MINEGUARD X Mini - ESP32-CAM node v7 (same HTTP interface and wiring as v6)
  
  :81 /stream?id=<device id> MJPEG video, up to MAX_VIEWERS viewers
  :80 /servo?a=0..180 /scan?on=0|1&spd=5..120 /pos /led?v=0..100 /state
  :80 / direct test page (video + pan + light) - works without the rover dashboard
  :80 /ping answers "pong"
  
  Changes from v6
  ---------------
  1. DROPPED FRAMES. The driver sizes its JPEG buffer from the start-up resolution. Starting at
  QVGA gives about 15 KB, so detailed frames can overflow. v7 starts at VGA (about 60 KB) and
  then switches the sensor to QVGA.
  2. UNEVEN TIMING. v6 sampled the camera on its own 20 fps timer, which beats against the
  sensor's rate. v7 reads every sensor frame and publishes every Nth one (even spacing).
  3. COPIES AND LOCKS. Frames now sit in a small ring of buffers that viewers send from directly.
  4. STALLED VIEWERS are dropped after SEND_TIMEOUT_MS.
  5. RECONNECT WHEN FULL. A device can now replace its own old stream when all slots are taken.
  6. ADAPTATION reacts to overload quickly and recovers slowly, so it does not oscillate.
  7. LOWER LATENCY: the frame boundary is sent right after each image.
  8. TEST PAGE: pan/light sliders no longer queue up requests; a dead video reloads by itself.
  9. /state adds "sfps" (sensor frame rate) and "div" (publish every Nth frame).
  
  Not fixable in code: a weak 5 V supply. If the Serial Monitor shows "last reset: brownout",
  power the camera board from a solid 5 V / 2 A source with a 470-1000 uF capacitor at its
  5 V pin, and give the servo its own supply (common ground).
*/

#include "esp_camera.h"
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <lwip/sockets.h>
#include <errno.h>
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ---------------- network ----------------
const char* ssid = "MINEGUARD-X";
const char* password = "CHANGE_ME_123";
const uint8_t WIFI_CHANNEL = 6; // must equal AP_CHANNEL in the rover sketch
IPAddress ip(192, 168, 4, 50), gateway(192, 168, 4, 1), subnet(255, 255, 255, 0);
#define WIFI_TX_POWER WIFI_POWER_15dBm // lower peak current than 19.5 dBm, plenty at this range

// ---------------- control priority ----------------
#define COMMANDER_PIN "CHANGE_ME"
#define OWNER_HOLD_MS 2500

// ---------------- limits ----------------
#define MAX_VIEWERS 3
#define CONN_SLOTS (MAX_VIEWERS + 1) // one spare so a device can replace its own stream
#define FRAME_SLOTS (MAX_VIEWERS + 2) // one per viewer + newest + one being written
#if defined(CONFIG_LWIP_MAX_SOCKETS) && CONFIG_LWIP_MAX_SOCKETS >= 16
#define HTTP_SOCKETS 6
#else
#define HTTP_SOCKETS 3
#endif
#define SEND_TIMEOUT_MS 3000
#define REQ_TIMEOUT_MS 1200

// ---------------- camera ----------------
#define STREAM_FRAMESIZE FRAMESIZE_QVGA // 320x240
#define XCLK_HZ 20000000 // try 10000000 if the log shows FB-OVF or EV-VSYNC-OVF
#define MAX_FPS 25
#define MIN_FPS 8
#define QUALITY_BEST 12 // lower number = sharper and bigger
#define QUALITY_START 15
#define QUALITY_SOFT 22 // beyond this, lower the frame rate before the quality
#define QUALITY_WORST 30
#define NIGHT_BOOST 0 // 1 = brighter in the dark, but may be less smooth
#define CAM_VFLIP 0
#define CAM_HMIRROR 1
#define DISABLE_BROWNOUT 0 // 1 only as a last resort: it hides a power problem

#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

// ---------------- servo ----------------
#define SERVO_PIN 14
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2400
#define SERVO_HOME 90.0f
#define SERVO_UPDATE_MS 20
#define SERVO_SMOOTH_TIME 0.12f
#define SERVO_MAX_SPEED 300.0f
#define SCAN_MIN 10.0f
#define SCAN_MAX 170.0f
#define SCAN_SPEED_DEFAULT 45.0f

// ---------------- light ----------------
#define LED_PIN 4
#define LED_MAX_DUTY 160

static const ledc_mode_t LEDC_MODE = LEDC_HIGH_SPEED_MODE;
static const ledc_timer_t SERVO_TIMER = LEDC_TIMER_2;
static const ledc_channel_t SERVO_CHANNEL = LEDC_CHANNEL_2;
static const ledc_timer_t LED_TIMER = LEDC_TIMER_3;
static const ledc_channel_t LED_CHANNEL = LEDC_CHANNEL_3;
static volatile float targetAngle = SERVO_HOME, angleNow = SERVO_HOME;
static volatile bool scanning = false;
static volatile float scanSpeed = SCAN_SPEED_DEFAULT;
static volatile int ledPct = 0;
static volatile uint8_t jpegQ = QUALITY_START;

httpd_handle_t ctrlServer = NULL;
static WiFiServer streamSrv(81, CONN_SLOTS);
static const char* resetTag = "other";

struct Frame { uint8_t* buf; size_t off, len; int refs; }; // off/len = multipart chunk inside buf
static Frame ring[FRAME_SLOTS];
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int newest = -1;
static volatile uint32_t sharedSeq = 0;
static size_t frameCap = 0;
static volatile int viewers = 0;
static volatile float outFps = 0.0f, sensorFps = 0.0f;
static volatile int frameDiv = 1; // publish every Nth sensor frame
static uint32_t sendUsSum = 0, sendCount = 0; // guarded by mux
static volatile bool slotBusy[CONN_SLOTS];
static volatile bool slotKick[CONN_SLOTS];
static volatile uint32_t viewerKey[CONN_SLOTS];
static volatile uint32_t slotSerial[CONN_SLOTS];

static volatile int lastDiscReason = 0;
static volatile uint32_t discCount = 0;
#define HDR_ROOM 96
#define TAIL_ROOM 16

// ==================================================================== =
// helpers
// ==================================================================== =
static uint8_t* bigAlloc(size_t n) {
  uint8_t* p = (uint8_t*)heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = (uint8_t*)malloc(n);
  return p;
}

static uint32_t hashStr(const char* s) {
  uint32_t h = 5381;
  while (*s) h = h * 33 + (uint8_t)*s++;
  return h ? h : 1;
}

static const char* resetName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "other";
  }
}

static const char* discName(int r) {
  switch (r) {
    case 0: return "none";
    case 2: return "AUTH_EXPIRE";
    case 4: return "ASSOC_EXPIRE";
    case 8: return "ASSOC_LEAVE";
    case 15: return "4WAY_HANDSHAKE_TIMEOUT";
    case 200: return "BEACON_TIMEOUT";
    case 201: return "NO_AP_FOUND";
    case 202: return "AUTH_FAIL";
    case 203: return "ASSOC_FAIL";
    case 204: return "HANDSHAKE_TIMEOUT";
    default: return "other";
  }
}

static void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    lastDiscReason = info.wifi_sta_disconnected.reason;
    discCount = discCount + 1;
  }
}
// ==================================================================== =
// light
// ==================================================================== =
static void ledInit() {
  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_MODE;
  t.duty_resolution = LEDC_TIMER_8_BIT;
  t.timer_num = LED_TIMER;
  t.freq_hz = 5000;
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);
  ledc_channel_config_t ch = {};
  ch.gpio_num = LED_PIN;
  ch.speed_mode = LEDC_MODE;
  ch.channel = LED_CHANNEL;
  ch.timer_sel = LED_TIMER;
  ch.duty = 0;
  ch.hpoint = 0;
  ledc_channel_config(&ch);
  ledc_stop(LEDC_MODE, LED_CHANNEL, 0); // fully off, output idles low
  gpio_pulldown_en((gpio_num_t)LED_PIN);
}

static void ledSet(int pct) {
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  ledPct = pct;
  if (pct == 0) { ledc_stop(LEDC_MODE, LED_CHANNEL, 0); return; }
  float g = pct / 100.0f;
  int duty = (int)(g * g * LED_MAX_DUTY + 0.5f); // gamma 2: even steps to the eye
  if (duty < 1) duty = 1;
  ledc_set_duty(LEDC_MODE, LED_CHANNEL, duty);
  ledc_update_duty(LEDC_MODE, LED_CHANNEL);
}

// ==================================================================== =
// servo
// ==================================================================== =
static uint32_t angleToDuty(float a) {
  if (a < 0) a = 0;
  if (a > 180) a = 180;
  float us = SERVO_MIN_US + a * (SERVO_MAX_US - SERVO_MIN_US) / 180.0f;
  return (uint32_t)(us * 65536.0f / 20000.0f + 0.5f);
}

static void servoInit() {
  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_MODE;
  t.duty_resolution = LEDC_TIMER_16_BIT;
  t.timer_num = SERVO_TIMER;
  t.freq_hz = 50;
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);
  ledc_channel_config_t ch = {};
  ch.gpio_num = SERVO_PIN;
  ch.speed_mode = LEDC_MODE;
  ch.channel = SERVO_CHANNEL;
  ch.timer_sel = SERVO_TIMER;
  ch.duty = angleToDuty(SERVO_HOME);
  ch.hpoint = 0;
  ledc_channel_config(&ch);
}

static float smoothDamp(float cur, float tgt, float &vel, float smoothTime, float maxSpeed, float dt) {
  float omega = 2.0f / smoothTime;
  float x = omega * dt;
  float e = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
  float change = cur - tgt;
  float maxChange = maxSpeed * smoothTime;
  if (change > maxChange) change = maxChange;
  if (change < -maxChange) change = -maxChange;
  float adjTarget = cur - change;
  float temp = (vel + omega * change) * dt;
  vel = (vel - omega * temp) * e;
  float out = adjTarget + (change + temp) * e;
  if ((tgt - cur > 0.0f) == (out > tgt)) { out = tgt; vel = 0.0f; }
  return out;
}
static void servoTask(void*) {
  float cur = SERVO_HOME, vel = 0.0f, scanPos = SERVO_HOME;
  int dir = 1;
  bool wasScan = false;
  uint32_t lastDuty = angleToDuty(cur);
  const float dt = SERVO_UPDATE_MS / 1000.0f;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SERVO_UPDATE_MS));
    float tgt;
    if (scanning) {
      if (!wasScan) {
        scanPos = cur;
        dir = (cur < (SCAN_MIN + SCAN_MAX) * 0.5f) ? 1 : -1;
        wasScan = true;
      }
      scanPos += dir * scanSpeed * dt;
      if (scanPos >= SCAN_MAX) { scanPos = SCAN_MAX; dir = -1; }
      if (scanPos <= SCAN_MIN) { scanPos = SCAN_MIN; dir = 1; }
      tgt = scanPos;
    } else {
      wasScan = false;
      tgt = targetAngle;
    }
    if (!scanning && fabsf(tgt - cur) < 0.05f && fabsf(vel) < 0.5f) {
      cur = tgt; vel = 0.0f;
    } else {
      cur = smoothDamp(cur, tgt, vel, SERVO_SMOOTH_TIME, SERVO_MAX_SPEED, dt);
    }
    angleNow = cur;
    uint32_t d = angleToDuty(cur);
    if (d != lastDuty) {
      ledc_set_duty(LEDC_MODE, SERVO_CHANNEL, d);
      ledc_update_duty(LEDC_MODE, SERVO_CHANNEL);
      lastDuty = d;
    }
  }
}

// ==================================================================== =
// capture: one reader of the camera, shared with every viewer
// ==================================================================== =
static void publish(const uint8_t* jpg, size_t len) {
  int w = -1;
  portENTER_CRITICAL(&mux);
  for (int i = 0; i < FRAME_SLOTS; i++) if (i != newest && ring[i].refs == 0) { w = i; break; }
  portEXIT_CRITICAL(&mux);
  if (w < 0) return; // cannot happen with FRAME_SLOTS buffers
  // only this task writes, and viewers only pick up "newest", so slot w is ours until published
  char hdr[HDR_ROOM];
  int n = snprintf(hdr, sizeof(hdr), "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)len);
  uint8_t* body = ring[w].buf + HDR_ROOM;
  memcpy(body - n, hdr, n);
  memcpy(body, jpg, len);
  memcpy(body + len, "\r\n--frame\r\n", 11);
  ring[w].off = HDR_ROOM - n;
  ring[w].len = (size_t)n + len + 11;
  portENTER_CRITICAL(&mux);
  newest = w;
  sharedSeq = sharedSeq + 1;
  portEXIT_CRITICAL(&mux);
}

// Once per second: choose JPEG quality and frame divider from how long sends are taking.
static void adapt(sensor_t* sens, float sfps) {
  static int calm = 0;
  portENTER_CRITICAL(&mux);
  uint32_t sum = sendUsSum, cnt = sendCount;
  sendUsSum = 0;
  sendCount = 0;
  portEXIT_CRITICAL(&mux);

  int minDiv = (int)ceilf(sfps / MAX_FPS - 0.15f);
  if (minDiv < 1) minDiv = 1;
  int maxDiv = (int)(sfps / MIN_FPS);
  if (maxDiv < minDiv) maxDiv = minDiv;

  int div = frameDiv;
  int q = jpegQ;
  if (cnt && sfps > 1.0f) {
    float load = ((float)sum / cnt) / (div * 1000000.0f / sfps); // share of the frame interval spent sending
    if (load > 0.75f) { // overloaded: react at once
      calm = 0;
      if (q < QUALITY_SOFT) q += 2;
      else if (div < maxDiv) div++;
      else q += 2;
    } else if (load < 0.45f) {
      if (++calm >= 5) { // recover only after 5 quiet seconds
        calm = 0;
        if (div > minDiv && load * div / (div - 1) < 0.65f) div--;
        else if (q > QUALITY_BEST) q--;
      }
    } else {
      calm = 0;
    }
  }
  if (div < minDiv) div = minDiv;
  if (div > maxDiv) div = maxDiv;
  if (q > QUALITY_WORST) q = QUALITY_WORST;
  frameDiv = div;
  if (q != jpegQ) {
    jpegQ = q;
    if (sens) sens->set_quality(sens, q);
  }
}

static void captureTask(void*) {
  sensor_t* sens = esp_camera_sensor_get();
  int64_t tAdapt = esp_timer_get_time(), tStat = tAdapt, lastGood = tAdapt;
  uint32_t grabbed = 0, sent = 0, skip = 0;
  bool idle = true;
  for (;;) {
    if (viewers <= 0) { // nobody watching: do not read the camera
      idle = true;
      outFps = 0.0f;
      vTaskDelay(pdMS_TO_TICKS(30));
      continue;
    }
    if (idle) {
      idle = false;
      tAdapt = tStat = lastGood = esp_timer_get_time();
      grabbed = sent = skip = 0;
    }

    camera_fb_t* fb = esp_camera_fb_get(); // blocks until the sensor delivers: this sets the pace
    if (!fb) {
      if (esp_timer_get_time() - lastGood > 6000000LL) {
        Serial.println("Camera produced no frames for 6 s - restarting");
        delay(100);
        ESP.restart();
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    lastGood = esp_timer_get_time();
    grabbed++;
    if (++skip >= (uint32_t)frameDiv) {
      skip = 0;
      if (fb->len <= frameCap) { publish(fb->buf, fb->len); sent++; }
    }
    esp_camera_fb_return(fb);

    int64_t t = esp_timer_get_time();
    if (t - tAdapt >= 1000000) {
      float s = grabbed * 1000000.0f / (t - tAdapt);
      sensorFps = (sensorFps < 1.0f) ? s : sensorFps * 0.7f + s * 0.3f;
      grabbed = 0;
      tAdapt = t;
      adapt(sens, sensorFps);
    }
    if (t - tStat >= 5000000) {
      outFps = sent * 1000000.0f / (t - tStat);
      sent = 0;
      tStat = t;
    }
  }
}

// ==================================================================== =
// stream server (raw sockets, one task per viewer)
// ==================================================================== =
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define STREAM_ACCEPT(s) (s).accept()
#else
#define STREAM_ACCEPT(s) (s).available()
#endif

struct ViewerArgs { WiFiClient* c; int slot; uint32_t serial; };
static const char HTTP_503[] = "HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";

static bool readRequest(WiFiClient &c, char* line, size_t n) {
  size_t pos = 0, total = 0;
  bool inLine = true;
  uint32_t last4 = 0;
  uint32_t t0 = millis();
  line[0] = 0;
  while ((millis() - t0) < REQ_TIMEOUT_MS && total < 2048) {
    if (!c.available()) {
      if (!c.connected()) return false;
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }
    int ch = c.read();
    if (ch < 0) continue;
    total++;
    if (inLine) {
      if (ch == '\n') { inLine = false; line[pos] = 0; }
      else if (ch != '\r' && pos + 1 < n) line[pos++] = (char)ch;
    }
    last4 = (last4 << 8) | (uint8_t)ch;
    if (last4 == 0x0D0A0D0Au || (last4 & 0xFFFFu) == 0x0A0Au) { line[pos] = 0; return
      true; }
  }
  return false;
}

static bool lineParam(const char* line, const char* key, char* out, size_t n) {
  const char* q = strchr(line, '?');
  if (!q) return false;
  size_t kl = strlen(key);
  q++;
  while (*q && *q != ' ') {
    if (!strncmp(q, key, kl) && q[kl] == '=') {
      q += kl + 1;
      size_t i = 0;
      while (*q && *q != '&' && *q != ' ' && i + 1 < n) out[i++] = *q++;
      out[i] = 0;
      return true;
    }
    while (*q && *q != '&' && *q != ' ') q++;
    if (*q == '&') q++;
  }
  return false;
}

// Send with a hard deadline, so one weak phone can never hold a task or a frame for long.
static bool sendAll(int fd, const uint8_t* p, size_t n) {
  uint32_t t0 = millis();
  while (n) {
    int w = send(fd, p, n, MSG_DONTWAIT);
    if (w > 0) { p += w; n -= w; continue; }
    if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return false;
    if (millis() - t0 > SEND_TIMEOUT_MS) return false;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return true;
}

static bool claimViewer() {
  bool ok = false;
  portENTER_CRITICAL(&mux);
  if (viewers < MAX_VIEWERS) { viewers = viewers + 1; ok = true; }
  portEXIT_CRITICAL(&mux);
  return ok;
}

static void serveViewer(WiFiClient &client, int slot, uint32_t serial) {
  char line[160];
  client.setNoDelay(true);
  if (!readRequest(client, line, sizeof(line))) return;
  if (strncmp(line, "GET /stream", 11) != 0) {
    client.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    return;
  }
  char id[16] = "";
  uint32_t key;
  if (lineParam(line, "id", id, sizeof(id)) && id[0]) {
    key = hashStr(id);
  } else { // no id: key by the device's own address, never shared
    uint32_t ipv = (uint32_t)client.remoteIP();
    key = ipv ? ipv : 1;
  }
  viewerKey[slot] = key;
  for (int j = 0; j < CONN_SLOTS; j++) // same device reconnecting: drop its OLDER stream
  if (j != slot && viewerKey[j] == key && slotSerial[j] < serial) slotKick[j] = true;

  uint32_t t0 = millis();
  while (!claimViewer()) { // give a kicked stream a moment to leave
    if (slotKick[slot] || millis() - t0 > 800) { client.print(HTTP_503); return; }
    vTaskDelay(pdMS_TO_TICKS(10));
  }

  int fd = client.fd();
  static const char HEAD[] =
  "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=frame\r\n"
  "Access-Control-Allow-Origin: *\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n--frame\r\n";
  bool ok = sendAll(fd, (const uint8_t*)HEAD, sizeof(HEAD) - 1);

  uint32_t lastSeq = sharedSeq;
  int64_t lastNew = esp_timer_get_time();
  uint32_t idle = 0;
  while (ok && !slotKick[slot]) {
    if (sharedSeq == lastSeq) {
      vTaskDelay(pdMS_TO_TICKS(2));
      if (esp_timer_get_time() - lastNew > 8000000LL) break;
      if ((++idle & 127) == 0 && !client.connected()) break;
      continue;
    }
    portENTER_CRITICAL(&mux);
    int i = newest;
    ring[i].refs++;
    lastSeq = sharedSeq;
    portEXIT_CRITICAL(&mux);

    int64_t t1 = esp_timer_get_time();
    ok = sendAll(fd, ring[i].buf + ring[i].off, ring[i].len);
    int64_t t2 = esp_timer_get_time();
    lastNew = t2;

    portENTER_CRITICAL(&mux);
    ring[i].refs--;
    sendUsSum += (uint32_t)(t2 - t1);
    sendCount++;
    portEXIT_CRITICAL(&mux);
  }
  portENTER_CRITICAL(&mux);
  viewers = viewers - 1;
  portEXIT_CRITICAL(&mux);
}

static void viewerTask(void* arg) {
  ViewerArgs* va = (ViewerArgs*)arg;
  WiFiClient* c = va->c;
  int slot = va->slot;
  uint32_t serial = va->serial;
  delete va;
  serveViewer(*c, slot, serial);
  c->stop();
  delete c;
  viewerKey[slot] = 0;
  slotBusy[slot] = false;
  vTaskDelete(NULL);
}

static void acceptTask(void*) {
  uint32_t serial = 0;
  for (;;) {
    WiFiClient probe = STREAM_ACCEPT(streamSrv);
    if (!probe) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    int slot = -1;
    for (int i = 0; i < CONN_SLOTS; i++) if (!slotBusy[i]) { slot = i; break; }
    if (slot < 0) { probe.print(HTTP_503); probe.stop(); continue; }
    ViewerArgs* va = new ViewerArgs;
    va->c = new WiFiClient(probe);
    va->slot = slot;
    va->serial = ++serial;
    viewerKey[slot] = 0;
    slotKick[slot] = false;
    slotSerial[slot] = serial;
    slotBusy[slot] = true;
    if (xTaskCreate(viewerTask, "view", 5120, va, 3, NULL) != pdPASS) {
      slotBusy[slot] = false;
      probe.print(HTTP_503);
      delete va->c;
      delete va;
      probe.stop();
    }
  }
}

// ==================================================================== =
// control server (port 80)
// ==================================================================== =
static char ownerId[16] = "";
static uint8_t ownerPri = 0;
static uint32_t ownerSeen = 0;

static bool ownerActive(uint32_t now) { return ownerId[0] && (uint32_t)(now - ownerSeen) <= OWNER_HOLD_MS; }

static bool qstr(httpd_req_t* req, const char* key, char* out, size_t n) {
  char q[160];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
  return httpd_query_key_value(q, key, out, n) == ESP_OK;
}

static bool queryInt(httpd_req_t* req, const char* key, int &out) {
  char v[12];
  if (!qstr(req, key, v, sizeof(v))) return false;
  out = atoi(v);
  return true;
}

static void ctrlReply(httpd_req_t* req, const char* body, size_t n, const char* type) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_type(req, type);
  httpd_resp_send(req, body, n);
}

static bool grant(httpd_req_t* req) {
  char id[16], k[20];
  if (!qstr(req, "id", id, sizeof(id)) || !id[0]) snprintf(id, sizeof(id), "anon");
  uint8_t pri = (qstr(req, "k", k, sizeof(k)) && !strcmp(k, COMMANDER_PIN)) ? 2 : 1;
  uint32_t now = millis();
  bool same = !strcmp(ownerId, id);
  if (!ownerActive(now) || same || pri > ownerPri) {
    if (!same) snprintf(ownerId, sizeof(ownerId), "%s", id);
    ownerPri = pri;
    ownerSeen = now;
    return true;
  }
  return false;
}

static void lockedReply(httpd_req_t* req) {
  httpd_resp_set_status(req, "423 Locked");
  ctrlReply(req, "LOCKED", 6, "text/plain");
}

static esp_err_t servoHandler(httpd_req_t* req) {
  if (!grant(req)) { lockedReply(req); return ESP_OK; }
  int a;
  if (queryInt(req, "a", a)) {
    if (a < 0) a = 0;
    if (a > 180) a = 180;
    targetAngle = (float)a;
    scanning = false;
  }
  ctrlReply(req, "OK", 2, "text/plain");
  return ESP_OK;
}

static esp_err_t scanHandler(httpd_req_t* req) {
  if (!grant(req)) { lockedReply(req); return ESP_OK; }
  int on, spd;
  if (queryInt(req, "spd", spd)) {
    if (spd < 5) spd = 5;
    if (spd > 120) spd = 120;
    scanSpeed = (float)spd;
  }
  if (queryInt(req, "on", on)) {
    if (on) scanning = true;
    else { targetAngle = angleNow; scanning = false; }
  }
  ctrlReply(req, "OK", 2, "text/plain");
  return ESP_OK;
}

static esp_err_t posHandler(httpd_req_t* req) {
  char b[8];
  int n = snprintf(b, sizeof(b), "%d", (int)(angleNow + 0.5f));
  ctrlReply(req, b, n, "text/plain");
  return ESP_OK;
}

static esp_err_t ledHandler(httpd_req_t* req) {
  if (!grant(req)) { lockedReply(req); return ESP_OK; }
  int v;
  if (queryInt(req, "v", v)) ledSet(v);
  ctrlReply(req, "OK", 2, "text/plain");
  return ESP_OK;
}

static esp_err_t pingHandler(httpd_req_t* req) {
  ctrlReply(req, "pong", 4, "text/plain");
  return ESP_OK;
}

static esp_err_t stateHandler(httpd_req_t* req) {
  char id[16];
  if (!qstr(req, "id", id, sizeof(id)) || !id[0]) snprintf(id, sizeof(id), "anon");
  uint32_t key = hashStr(id);
  int mine = 0;
  for (int i = 0; i < CONN_SLOTS; i++) if (viewerKey[i] == key) mine = 1;
  uint32_t now = millis();
  int own = !ownerActive(now) ? 0 : (!strcmp(ownerId, id) ? 1 : 2);
  char b[400];
  int n = snprintf(b, sizeof(b),
  "{\"a\":%d,\"scan\":%d,\"led\":%d,\"v\":%d,\"mv\":%d,\"own\":%d,\"fps\":%.1f,\"q\":%u,"
  "\"rssi\":%d,\"up\":%u,\"rst\":\"%s\",\"heap\":%u,\"dc\":%u,\"dr\":%d,\"sfps\":%.1f,\"div\":%d}",
  (int)(angleNow + 0.5f), scanning ? 1 : 0, (int)ledPct, (int)viewers, mine, own,
  (double)outFps, (unsigned)jpegQ, (int)WiFi.RSSI(), (unsigned)(now / 1000), resetTag,
  (unsigned)ESP.getFreeHeap(), (unsigned)discCount, (int)lastDiscReason,
  (double)sensorFps, (int)frameDiv);
  ctrlReply(req, b, n, "application/json");
  return ESP_OK;
}

static const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'><title>MINEGUARD CAM</title>
<style>body{margin:0;padding:12px;background:#0d1620;color:#e8eef3;font:14px system-ui,Arial,sans-serif}
img{width:100%;max-width:640px;background:#000;border-radius:10px;display:block}
.r{display:flex;gap:8px;align-items:center;margin:10px 0;max-width:640px}.r input{flex:1}
button{border:0;border-radius:8px;background:#f4c542;color:#111;font-weight:700;padding:9px 14px}
#s{color:#8da0b0;font-size:12px;max-width:640px;word-break:break-all}</style></head><body>
<h3 style='color:#f4c542'>MINEGUARD CAM - direct test page</h3>
<img id='v'>
<div class='r'>Pan <input id='a' type='range' min='0' max='180' value='90'><button id='sc'>SCAN</button></div>
<div class='r'>Light <input id='l' type='range' min='0' max='100' value='0'></div>
<div id='s'>connecting...</div>
<script>
const ID='t'+Math.floor(Math.random()*1e6),$=i=>document.getElementById(i);let scan=0,lost=0;
const q=p=>fetch(p+(p.indexOf('?')<0?'?':'&')+'id='+ID,{cache:'no-store'});
const url=()=>'http://'+location.hostname+':81/stream?id='+ID+'&t='+Date.now();
const load=()=>{$('v').src=url()};
$('v').onerror=()=>setTimeout(load,1500);load();
function slider(el,path){let next=null,busy=false;
const pump=()=>{if(busy||next===null)return;const v=next;next=null;busy=true;
q(path+v).catch(()=>{}).finally(()=>{busy=false;pump()})};
el.oninput=()=>{next=el.value;pump()}}
slider($('a'),'/servo?a=');slider($('l'),'/led?v=');
$('sc').onclick=()=>q('/scan?on='+(scan?0:1)+'&spd=45');
function poll(){q('/state').then(r=>r.json()).then(d=>{scan=d.scan;
lost=d.mv?0:lost+1;if(lost>=3){lost=0;load()}
$('s').textContent='wifi '+d.rssi+' dBm | '+d.fps+' fps (sensor '+d.sfps+') q'+d.q+' | viewers '+d.v+' | angle '+d.a+' | light '+d.led+'% | up '+d.up+' s | last reset '+d.rst+
' | disconnects '+d.dc+' (last reason '+d.dr+') | heap '+d.heap}).catch(()=>{$('s').textContent='OFFLINE'}).finally(()=>setTimeout(poll,1000)) }
poll();
</script></body></html>)rawliteral";

static esp_err_t pageHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static void addUri(httpd_handle_t h, const char* uri, esp_err_t (*fn)(httpd_req_t*)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = HTTP_GET;
  u.handler = fn;
  u.user_ctx = NULL;
  httpd_register_uri_handler(h, &u);
}

static void startControlServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.lru_purge_enable = true; // recycle the least recently used idle socket
  cfg.recv_wait_timeout = 3;
  cfg.send_wait_timeout = 2;
  cfg.max_req_hdr_len = 1024;
  cfg.core_id = 0;
  cfg.server_port = 80;
  cfg.max_open_sockets = HTTP_SOCKETS;
  cfg.stack_size = 6144;
  if (httpd_start(&ctrlServer, &cfg) == ESP_OK) {
    addUri(ctrlServer, "/", pageHandler);
    addUri(ctrlServer, "/ping", pingHandler);
    addUri(ctrlServer, "/servo", servoHandler);
    addUri(ctrlServer, "/scan", scanHandler);
    addUri(ctrlServer, "/pos", posHandler);
    addUri(ctrlServer, "/led", ledHandler);
    addUri(ctrlServer, "/state", stateHandler);
  } else {
    Serial.println("Control server failed to start");
  }
}

// ==================================================================== =
// setup / loop
// ==================================================================== =
void setup() {
#if DISABLE_BROWNOUT
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
#endif
  Serial.begin(115200);
  resetTag = resetName();
  Serial.printf("\nMINEGUARD CAM v7, last reset: %s\n", resetTag);

  ledInit();
  servoInit();
  xTaskCreatePinnedToCore(servoTask, "servo", 4096, NULL, 7, NULL, 1);

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = XCLK_HZ;
  c.pixel_format = PIXFORMAT_JPEG;
  bool psram = psramFound();
  if (psram) {
    c.frame_size = FRAMESIZE_VGA; // sizes the JPEG buffers; switched to QVGA below
    c.jpeg_quality = QUALITY_START;
    c.fb_count = 3;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
    frameCap = 45000;
  } else {
    Serial.println("No PSRAM: QQVGA, single buffer");
    c.frame_size = FRAMESIZE_QVGA; // sizes the buffer; switched to QQVGA below
    c.jpeg_quality = 25;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    jpegQ = 25;
    frameCap = 12000;
  }
  for (int i = 0; i < FRAME_SLOTS; i++) {
    ring[i].buf = bigAlloc(HDR_ROOM + frameCap + TAIL_ROOM);
    if (!ring[i].buf) { Serial.println("Out of memory"); delay(2000); ESP.restart(); }
  }
  if (esp_camera_init(&c) != ESP_OK) { Serial.println("Camera init failed"); delay(2000); ESP.restart(); }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_framesize(s, psram ? STREAM_FRAMESIZE : FRAMESIZE_QQVGA);
    s->set_quality(s, jpegQ);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, NIGHT_BOOST);
    s->set_ae_level(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_gainceiling(s, GAINCEILING_8X);
    s->set_lenc(s, 1);
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
  }

  WiFi.persistent(false);
  WiFi.onEvent(onWifiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname("mineguard-cam");
  WiFi.config(ip, gateway, subnet);
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
  WiFi.setTxPower(WIFI_TX_POWER);
  WiFi.begin(ssid, password, WIFI_CHANNEL);

  uint32_t t0 = millis(); // give the rover's access point a moment (max 15 s)
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); }
  Serial.printf("Wi-Fi: %s\n", WiFi.status() == WL_CONNECTED ? "connected" : "not yet (will keep trying)");

  startControlServer();
  streamSrv.begin();
  xTaskCreatePinnedToCore(acceptTask, "accept", 4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(captureTask, "capture", 6144, NULL, 4, NULL, 1);
  Serial.println("Test page : http://192.168.4.50/");
  Serial.println("Stream : http://192.168.4.50:81/stream");
}

void loop() {
  static uint32_t downSince = 0, lastTry = 0, lastBeat = 0;
  static uint8_t tries = 0;
  uint32_t now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    if (downSince) { Serial.printf("Wi-Fi back after %u s\n", (unsigned)((now - downSince) / 1000)); downSince = 0; tries = 0; }
  } else {
    if (!downSince) { downSince = now ? now : 1; lastTry = now; }
    if (now - lastTry > 10000) { // gentle: soft reconnect, then a full re-join
      lastTry = now;
      if ((tries++ & 1) == 0) { Serial.println("Wi-Fi retry: reconnect"); WiFi.reconnect(); }
      else { Serial.println("Wi-Fi retry: re-join"); WiFi.disconnect(); WiFi.begin(ssid, password, WIFI_CHANNEL); }
    }
    if (now - downSince > 120000) { Serial.println("No Wi-Fi for 2 min - restarting"); delay(100); ESP.restart(); }
  }

  if (now - lastBeat > 5000) {
    lastBeat = now;
    Serial.printf("[%us] wifi=%s rssi=%d viewers=%d fps=%.1f sensor=%.1f div=%d q=%u heap=%u discs=%u last=%s(%d) reset=%s\n",
    (unsigned)(now / 1000), WiFi.status() == WL_CONNECTED ? "UP" : "DOWN", (int)WiFi.RSSI(),
    (int)viewers, (double)outFps, (double)sensorFps, (int)frameDiv, (unsigned)jpegQ, (unsigned)ESP.getFreeHeap(),
    (unsigned)discCount, discName(lastDiscReason), (int)lastDiscReason, resetTag);
  }
  delay(250);
}
