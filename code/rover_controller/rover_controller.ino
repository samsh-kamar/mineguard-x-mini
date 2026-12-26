/*
  MINEGUARD X Mini - Rover controller (ESP32) v3
  
  Wiring and pins are UNCHANGED from v2.
  
  What changed in v3
  ------------------
  MULTI-DEVICE DASHBOARD (3+ phones / laptops at once)
  - The web server is now the ESP-IDF esp_http_server (its own task, up to 7
  sockets). v2 used the single-threaded WebServer inside loop(): one slow
  phone could block the whole rover loop (sonar, drive, alarms) for seconds.
  - All motor / sensor / alarm work runs in a dedicated control task (priority 6,
  core 1). Network traffic can no longer delay it.
  - Access point accepts 6 stations, drops dead ones after 60 s, 20 MHz channel.
  - Captive-portal helpers: wildcard DNS + the connectivity-check URLs of
  Android, iOS, Windows and Firefox are answered. Phones now treat the
  network as "online" and stop switching to mobile data, which is what made
  the dashboard fail to open or randomly disconnect.
  - Request header limit raised to 1024 bytes (some phones sent longer headers).
  
  DRIVE
  - Targets are computed from (move, speed) every 10 ms inside the control task.
  - Soft start kicks straight past motor stiction; soft stop; reversal stops first.
  - Inner track while steering and the slow zone are scaled BEFORE the stiction
  offset, so they never fall below the minimum duty and stall.
  
  DASHBOARD
  - Every control request is sent in order, latest value wins, with retry
  (drive, pan, scan, light): no pile-ups, no lost "stop" or "light 0".
  - Camera node state (/state) is polled, so pan, scan and light sliders are the
  same on every device. Stream reconnects by itself.
  - Connected-station count is shown in the header.
  
  About HTTPS: see the notes delivered with this file. The Wi-Fi link is WPA2
  encrypted; the page and the camera stream stay on plain http:// on purpose.
  
  Open http://192.168.4.1 (type the http:// part)
*/

#include <WiFi.h>
#include <DNSServer.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include "driver/gpio.h"

// ======================= network =======================
const char* ssid = "MINEGUARD-X";
const char* password = "CHANGE_ME_123";
#define AP_CHANNEL 6 // must match WIFI_CHANNEL in the camera sketch
#define AP_MAX_CLIENTS 6 // camera + 3 dashboards + 2 spare

// ======================= pins =======================
const int L_R = 25, L_L = 26, L_EN = 27; // left driver : forward PWM, reverse PWM, enable
const int R_R = 14, R_L = 13, R_EN = 23; // right driver
const int TF = 16, EF = 19; // front ultrasonic trig / echo
const int TL = 17, EL = 21; // left
const int TR = 18, ER = 22; // right
const int MQ5 = 34;
const int BUZZER = 4;
const int LED_G = -1, LED_Y = -1, LED_R = -1; // set a GPIO number if LEDs are fitted

// ======================= obstacle settings =======================
const float STOP_CM = 18.0f; // forward disabled below this
const float SLOW_CM = 36.0f; // forward limited to SLOW_PCT below this
const float SIDE_CM = 15.0f;
const float CLEAR_HYST_CM = 3.0f;
const int SLOW_PCT = 55;
const bool FRONT_NO_ECHO_BLOCKS = false; // true = treat "no echo" as blocked
const float MIN_VALID_CM = 2.0f;
const float MAX_VALID_CM = 300.0f;
const uint32_t SONAR_TIMEOUT_US = 20000; // about 3.4 m
const uint32_t SONAR_GAP_US = 12000; // quiet time between pings

// ======================= drive settings =======================
#define PWM_FREQ 20000
#define PWM_BITS 8
const int DEFAULT_SPEED_PCT = 75;
const int MIN_DUTY = 60; // duty at 0 % slider, just enough to overcome stiction (tune)
const int ACCEL_STEP = 6; // per 10 ms: full speed in about 0.4 s
const int DECEL_STEP = 20; // per 10 ms: soft stop in about 0.13 s
const float ARC_RATIO = 0.45f; // inner track speed when steering while moving
const bool BRAKE_WHEN_STOPPED = true; // true = hold (motor terminals shorted), false = coast
const bool SWAP_SIDES = true; // true = the driver wired as L_* sits on the physical RIGHT track and R_* on the LEFT
const uint32_t CMD_TIMEOUT_MS = 500; // no command for this long = stop
const uint32_t LINK_TIMEOUT_MS = 3000; // no dashboard request for this long = link lost

// ======================= gas settings =======================
const uint32_t GAS_WARMUP_MS = 30000; // demo value; a real MQ-5 needs minutes (and a long burn-in)
const int GAS_CAUTION_DELTA = 200; // raw ADC counts above clean-air baseline
const int GAS_DANGER_DELTA = 500;
const int GAS_HYST = 40;

#define DEBUG_SERIAL 1

// ======================= state (shared between tasks) =======================
static volatile float frontD = -1, leftD = -1, rightD = -1;
static volatile bool blocked = false, sideWarning = false, linkLost = false, everClient = false;
static volatile float gasEma = 0, gasBase = 0;
static volatile bool gasReady = false, zeroReq = false, stopReq = false;
static volatile uint8_t gasLevel = 0; // 0 normal, 1 caution, 2 danger
static volatile uint8_t alertLvl = 0;
static volatile uint32_t lastClient = 0, lastCommand = 0;

enum Move : uint8_t { M_S = 0, M_F, M_B, M_L, M_R, M_FL, M_FR, M_BL, M_BR };
static const char* MOVE_NAME[9] = { "S", "F", "B", "L", "R", "FL", "FR", "BL", "BR" };
// track factors (left, right) per move, sign = direction, magnitude = share of the chosen speed
static const float FAC[9][2] = {
  { 0, 0 }, { 1, 1 }, { -1, -1 }, { -1, 1 }, { 1, -1 },
  { ARC_RATIO, 1 }, { 1, ARC_RATIO }, { -ARC_RATIO, -1 }, { -1, -ARC_RATIO }
};
static volatile uint32_t cmdWord = 0; // move | (speed pct << 8), written by HTTP, read by control task
static int curL = 0, curR = 0; // control task only

DNSServer dnsServer;
httpd_handle_t httpServer = NULL;

// ======================= PWM helpers =======================
static const uint8_t PWM_PINS[4] = { (uint8_t)L_R, (uint8_t)L_L, (uint8_t)R_R, (uint8_t)R_L };

static void pwmBegin() {
  for (uint8_t i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PWM_PINS[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(i, PWM_FREQ, PWM_BITS);
    ledcAttachPin(PWM_PINS[i], i);
#endif
  }
}

static inline void pwmWrite(uint8_t i, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWM_PINS[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

// ======================= drive (control task only) =======================
static void outputTrack(bool left, int v) {
  uint8_t b = left ? 0 : 2;
  if (v > 0) { pwmWrite(b, v); pwmWrite(b + 1, 0); }
  else if (v < 0) { pwmWrite(b, 0); pwmWrite(b + 1, -v); }
  else { pwmWrite(b, 0); pwmWrite(b + 1, 0); }
  digitalWrite(left ? L_EN : R_EN, (v != 0 || BRAKE_WHEN_STOPPED) ? HIGH : LOW);
}

static void hardStop() {
  cmdWord = 0;
  curL = curR = 0;
  outputTrack(true, 0);
  outputTrack(false, 0);
}

static int dutyFromPct(float pct) {
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return MIN_DUTY + (int)((255 - MIN_DUTY) * pct / 100.0f + 0.5f);
}

static inline int signOf(float x) { return x > 0 ? 1 : (x < 0 ? -1 : 0); }

static int rampTo(int cur, int tgt) {
  if (cur != 0 && tgt != 0 && ((cur > 0) != (tgt > 0))) tgt = 0; // reversing: stop first
  if (cur == tgt) return cur;
  if (tgt == 0 && abs(cur) <= MIN_DUTY) return 0; // below stiction: just stop
  if (cur == 0) { // start: jump past stiction
    if (abs(tgt) <= MIN_DUTY) return tgt;
    return (tgt > 0) ? MIN_DUTY : -MIN_DUTY;
  }
  bool slower = (tgt == 0) || (abs(tgt) < abs(cur));
  int step = slower ? DECEL_STEP : ACCEL_STEP;
  if (cur < tgt) return (cur + step < tgt) ? cur + step : tgt;
  return (cur - step > tgt) ? cur - step : tgt;
}

static void driveTick() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 10) return;
  last = now;

  if (stopReq) { stopReq = false; hardStop(); return; }

  uint32_t w = cmdWord;
  Move m = (Move)(w & 0xFF);
  int pct = (int)((w >> 8) & 0xFF);
  if (m > M_BR) m = M_S;
  if (m != M_S && (now - lastCommand) > CMD_TIMEOUT_MS) { m = M_S; cmdWord = 0; } // soft stop
  bool fwd = (m == M_F || m == M_FL || m == M_FR);
  if (blocked && fwd) { hardStop(); return; }

  float slow = (fwd && frontD > 0 && frontD < SLOW_CM) ? (SLOW_PCT / 100.0f) : 1.0f;
  int tl = 0, tr = 0;
  if (m != M_S) {
    float fl = FAC[m][0], fr = FAC[m][1];
    tl = signOf(fl) * dutyFromPct(pct * fabsf(fl) * slow);
    tr = signOf(fr) * dutyFromPct(pct * fabsf(fr) * slow);
  }

  curL = rampTo(curL, tl);
  curR = rampTo(curR, tr);
  outputTrack(!SWAP_SIDES, curL); // logical left track
  outputTrack(SWAP_SIDES, curR); // logical right track
}

// ======================= ultrasonic (interrupt based) =======================
struct Sonar {
  uint8_t trig, echo;
  volatile uint32_t rise;
  volatile uint32_t width;
  volatile bool done;
  float ring[3];
  uint8_t idx;
  uint8_t misses;
  float dist;
};
Sonar sonar[3] = {
  { (uint8_t)TF, (uint8_t)EF, 0, 0, false, { 999, 999, 999 }, 0, 0, -1 },
  { (uint8_t)TL, (uint8_t)EL, 0, 0, false, { 999, 999, 999 }, 0, 0, -1 },
  { (uint8_t)TR, (uint8_t)ER, 0, 0, false, { 999, 999, 999 }, 0, 0, -1 }
};

void IRAM_ATTR echoISR(void* arg) {
  Sonar* s = (Sonar*)arg;
  if (gpio_get_level((gpio_num_t)s->echo)) s->rise = micros();
  else { s->width = micros() - s->rise; s->done = true; }
}

static float med3(float a, float b, float c) {
  float t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

static void sonarPush(int idx, float d) {
  Sonar &s = sonar[idx];
  if (d < 0) { if (s.misses < 255) s.misses++; } else s.misses = 0;
  s.ring[s.idx] = (d < 0) ? 999.0f : d;
  s.idx = (s.idx + 1) % 3;
  float m = med3(s.ring[0], s.ring[1], s.ring[2]);
  s.dist = (m >= 900.0f) ? -1.0f : m;
}
static void evalObstacles() {
  float f = sonar[0].dist, l = sonar[1].dist, r = sonar[2].dist;
  frontD = f; leftD = l; rightD = r;

  bool close = (f > 0 && f < STOP_CM) || (FRONT_NO_ECHO_BLOCKS && f < 0);
  if (close) blocked = true;
  else if (blocked && (f > STOP_CM + CLEAR_HYST_CM || sonar[0].misses >= 6)) blocked = false;

  float lim = sideWarning ? SIDE_CM + CLEAR_HYST_CM : SIDE_CM;
  sideWarning = (l > 0 && l < lim) || (r > 0 && r < lim);
}

static const uint8_t SONAR_ORDER[4] = { 0, 1, 0, 2 }; // front twice per sweep
static uint8_t sonarStep = 0;
static bool sonarWait = false;
static uint32_t sonarT0 = 0, sonarNext = 0;

static void sonarTick() {
  uint32_t now = micros();
  Sonar &s = sonar[SONAR_ORDER[sonarStep]];
  if (sonarWait) {
    bool done = s.done;
    if (done || (uint32_t)(now - sonarT0) > SONAR_TIMEOUT_US) {
      float d = -1;
      if (done) {
        d = s.width * 0.01715f; // us -> cm (round trip)
        if (d < MIN_VALID_CM || d > MAX_VALID_CM) d = -1;
      }
      sonarPush(SONAR_ORDER[sonarStep], d);
      evalObstacles();
      sonarWait = false;
      sonarStep = (sonarStep + 1) % 4;
      sonarNext = now + SONAR_GAP_US;
    }
  } else if ((int32_t)(now - sonarNext) >= 0) {
    s.done = false;
    digitalWrite(s.trig, HIGH); delayMicroseconds(10); digitalWrite(s.trig, LOW);
    sonarT0 = micros();
    sonarWait = true;
  }
}

// ======================= gas =======================
static void gasTick() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 100) return;
  last = now;

  if (zeroReq) { // ZERO GAS button
    gasBase = gasEma;
    gasReady = true;
    gasLevel = 0;
    zeroReq = false;
  }
  uint32_t acc = 0;
  for (int i = 0; i < 8; i++) acc += analogRead(MQ5);
  float raw = acc / 8.0f;
  float ema = gasEma;
  ema = (ema < 1.0f) ? raw : ema + 0.25f * (raw - ema);
  gasEma = ema;

  if (!gasReady) { // warm-up: no alerts
    if (now >= GAS_WARMUP_MS) { gasBase = ema; gasReady = true; }
    gasLevel = 0;
    return;
  }
  float base = gasBase;
  if (ema < base) { base += 0.02f * (ema - base); gasBase = base; } // follow clean-air drift downward only

  float rise = ema - base;
  uint8_t lv = gasLevel;
  if (lv == 2) { if (rise < GAS_DANGER_DELTA - GAS_HYST) lv = (rise >= GAS_CAUTION_DELTA) ? 1 : 0; }
  else if (rise >= GAS_DANGER_DELTA) lv = 2;
  else if (lv == 1) { if (rise < GAS_CAUTION_DELTA - GAS_HYST) lv = 0; }
  else if (rise >= GAS_CAUTION_DELTA) lv = 1;
  gasLevel = lv;
}

// ======================= alerts =======================
static void alertTick() {
  uint32_t now = millis();
  linkLost = everClient && (now - lastClient > LINK_TIMEOUT_MS);

  uint8_t lvl = 0;
  if (blocked || sideWarning || gasLevel == 1) lvl = 1;
  if (gasLevel == 2 || linkLost) lvl = 2;
  alertLvl = lvl;

  bool on = false;
  if (gasLevel == 2) on = (now % 300) < 150; // fast beeps
  else if (linkLost) on = (now % 2000) < 80; // chirp every 2 s
  else if (gasLevel == 1) on = (now % 1000) < 100; // slow blip
  digitalWrite(BUZZER, on ? HIGH : LOW);

  if (LED_G >= 0) digitalWrite(LED_G, lvl == 0);
  if (LED_Y >= 0) digitalWrite(LED_Y, lvl == 1);
  if (LED_R >= 0) digitalWrite(LED_R, lvl == 2);
}

// ======================= control task =======================
static void ctrlTask(void *) {
  for (;;) {
    sonarTick();
    gasTick();
    alertTick();
    driveTick();
    vTaskDelay(1);
  }
}
// ======================= dashboard =======================
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>
<title>MINEGUARD X</title>
<style>
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;-webkit-tap-highlight-color:transparent}
body{margin:0;background:#0d1620;color:#e8eef3;font:14px system-ui,Arial,sans-serif;height:100vh;overflow:hidden;display:grid;grid-template-rows:auto auto 1fr auto;gap:8px;padding:10px 14px;touch-action:manipulation}
header{display:flex;justify-content:space-between;align-items:center}
h1{font-size:20px;margin:0;color:#f4c542;letter-spacing:.1em}
.pill{padding:5px 14px;border-radius:99px;font-size:12px;font-weight:700;background:#123b25;color:#35c46b}
.pill.off{background:#4a1818;color:#ef4444}
#banner{padding:8px;border-radius:12px;font-weight:700;text-align:center;background:#123b25;color:#35c46b}
#banner.bad{background:#4a1818;color:#ef4444}
#banner.wa{background:#4d3f0a;color:#f4c542}
#banner.in{background:#10283a;color:#5bb8f5}
.main{display:grid;grid-template-columns:1.7fr 1fr 1fr;gap:8px;min-height:0}
.col{display:flex;flex-direction:column;gap:8px;min-height:0}
.card{background:#18242f;border:1px solid #2a3a48;border-radius:14px;padding:10px;min-height:0;display:flex;flex-direction:column}
.grow{flex:1}
.card h3{margin:0 0 6px;font-size:11px;letter-spacing:.14em;color:#8da0b0}
.cam{position:relative;flex:1;min-height:0;background:#000;border-radius:10px;overflow:hidden}
.cam img,.ph{position:absolute;inset:0;width:100%;height:100%;object-fit:contain}
.ph{display:flex;align-items:center;justify-content:center;color:#8da0b0;text-align:center}
.srv{display:flex;gap:8px;align-items:center}
.srv input{flex:1}
.srv b{color:#f4c542;min-width:44px;text-align:right}
.srv span{font-size:11px;color:#8da0b0;letter-spacing:.1em}
.btns{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
.btns3{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
button{border:0;border-radius:10px;background:#f4c542;color:#111;font-weight:700;padding:9px 0;cursor:pointer;touch-action:none}
button:active{filter:brightness(.8)}
.scan{background:#2a3a48;color:#fff}
.scan.on{background:#ef4444}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:300px;margin:auto;width:100%}
.pad button{padding:14px 0;font-size:18px}
.pad .stop{background:#ef4444;color:#fff;font-size:14px}
.hint{text-align:center;color:#8da0b0;font-size:11px;margin-top:6px}
.gbar{height:14px;border-radius:7px;background:#0d1620;position:relative;overflow:hidden}
#gfill{height:100%;width:0;background:#35c46b}
#gc,#gd{position:absolute;top:0;bottom:0;width:2px;display:none}
#gc{background:#f4c542}
#gd{background:#ef4444}
.row{display:flex;justify-content:space-between;margin:8px 0;color:#8da0b0;font-size:12px}
.row b{color:#fff;font-size:15px}
canvas{width:100%;flex:1;min-height:40px}
.foot{display:grid;grid-template-columns:2fr 1.3fr 1fr;gap:8px}
#log{list-style:none;margin:0;padding:0;font-size:12px;color:#8da0b0}
.note{font-size:11px;color:#8da0b0;text-align:center}
@media(max-width:899px){body{height:auto;overflow:auto;display:block}.main{display:flex;flex-direction:column}.cam{aspect-ratio:4/3;flex:none}svg{height:220px}.foot{display:flex;flex-direction:column}}
</style></head>
<body oncontextmenu='return false' onselectstart='return false' ondragstart='return false'>
<header><h1>MINEGUARD X <small style='color:#8da0b0'>MINI</small></h1><span id='pill' class='pill off'>CONNECTING</span></header>
<div id='banner'>CONNECTING...</div>
<div class='main'>
<div class='col'>
<div class='card grow'><h3>LIVE CAMERA</h3><div class='cam'><div class='ph' id='ph'>NO CAMERA SIGNAL</div><img id='cam' style='display:none'></div></div>
<div class='card'><h3>CAMERA PAN (SERVO)</h3>
<div class='srv'><input id='sl' type='range' min='0' max='180' value='90'><b id='sv'>90 deg</b></div>
<div class='btns'><button data-a='0'>LEFT</button><button data-a='90'>CENTER</button><button data-a='180'>RIGHT</button><button id='scan' class='scan'>AUTO SCAN</button></div>
<div class='srv' style='margin-top:8px'><span>LIGHT</span><input id='lt' type='range' min='0' max='100' value='0'><b id='lv'>0%</b></div>
</div>
</div>
<div class='col'>
<div class='card grow'><h3>OBSTACLE RADAR</h3>
<svg viewBox='0 0 300 300' style='flex:1;width:100%'><rect width='300' height='300' rx='10' fill='#0d1620'/>
<g stroke='#2a3a48' stroke-dasharray='3 4' fill='none'><circle cx='150' cy='190' r='47'/><circle cx='150' cy='190' r='94'/><circle cx='150' cy='190' r='140'/></g>
<rect id='bf' x='140' y='168' width='20' height='0' rx='4' fill='#35c46b'/><rect id='bl' x='132' y='179' width='0' height='22' rx='4' fill='#35c46b'/><rect id='br' x='168' y='179' width='0' height='22' rx='4' fill='#35c46b'/>
<rect x='132' y='168' width='36' height='44' rx='8' fill='#f4c542'/>
<text id='tf' x='150' y='16' text-anchor='middle' fill='#fff' font-size='13'>--</text><text id='tl' x='8' y='172' fill='#fff' font-size='13'>--</text><text id='tr' x='292' y='172' text-anchor='end' fill='#fff' font-size='13'>--</text></svg>
<div style='text-align:center;color:#8da0b0;font-size:11px'>Green &gt;36 cm | Yellow 18-36 | Red &lt;18</div>
</div>
</div>
<div class='col'>
<div class='card'><h3>ROVER CONTROL</h3>
<div class='srv' style='margin-bottom:8px'><span>SPEED</span><input id='spd' type='range' min='30' max='100' step='5' value='75'><b id='spv'>75%</b></div>
<div class='pad'><span></span><button data-m='F'>FORWARD</button><span></span><button data-m='L'>LEFT</button><button class='stop' data-m='X'>STOP</button><button data-m='R'>RIGHT</button><span></span><button data-m='B'>BACKWARD</button><span></span></div>
<div class='hint'>Hold to move. Two buttons = curve. Keys: W A S D / arrows, Space = stop.</div>
</div>
<div class='card grow'><h3>GAS RESPONSE (MQ-5, RELATIVE)</h3>
<div class='gbar'><div id='gfill'></div><div id='gc'></div><div id='gd'></div></div>
<div class='row'><span>Raw <b id='g'>--</b></span><span>Base <b id='bs'>--</b></span><span>Rise <b id='rs'>--</b></span></div>
<canvas id='spark' width='480' height='100'></canvas>
<button id='zero' class='scan' style='margin-top:6px'>ZERO GAS (CLEAN AIR ONLY)</button>
<div class='note' style='margin-top:4px'>Not ppm. Not certified.</div>
</div>
</div>
</div>
<div class='foot'>
<div class='card'><h3>EVENTS</h3><ul id='log'><li>Dashboard started</li></ul></div>
<div class='card'><h3>INSPECTION RECORD</h3>
<div class='row' style='margin:2px 0 8px'><span>Next zone <b id='zn'>1</b></span><span>Records <b id='rc'>0</b></span></div>
<div class='btns3'><button id='mark'>MARK ZONE</button><button id='csv' class='scan'>EXPORT CSV</button><button id='clr' class='scan'>CLEAR</button></div>
</div>
<div class='note'>Educational prototype.<br>Not DGMS certified.</div>
</div>
<script>
const $=i=>document.getElementById(i);
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
let pressed=new Set(),active='S',pollBusy=false,fails=0,hist=[],lastSt='',last=null,curTxt='',speed=75;

function req(u,ms,o){const c=new AbortController(),t=setTimeout(()=>c.abort(),ms);return fetch(u,Object.assign({signal:c.signal,cache:'no-store'},o||{})).finally(()=>clearTimeout(t))}
function log(m){const u=$('log'),li=document.createElement('li');li.textContent=new Date().toLocaleTimeString()+'  '+m;u.prepend(li);while(u.children.length>6)u.lastChild.remove()}

/* Ordered sender: one request in flight, the newest value always wins, failed sends are retried. */
function mkSender(fn,retries){
let want,has=false,busy=false;
async function run(){
if(busy)return;busy=true;
while(has){
const v=want;has=false;let ok=false;
for(let i=0;i<=retries&&!ok;i++){
try{await fn(v);ok=true}
catch(e){if(has)break;await sleep(250)}
}
}
busy=false;
}
return v=>{want=v;has=true;run()};
}

/* ---------- rover drive ---------- */
const driveSend=mkSender(async c=>{await req('/cmd?m='+c+'&s='+speed,700)},3);
function send(c){active=(c==='X')?'S':c;driveSend(c)}
function getCmd(){
if(pressed.has('F')&&pressed.has('L'))return 'FL';
if(pressed.has('F')&&pressed.has('R'))return 'FR';
if(pressed.has('B')&&pressed.has('L'))return 'BL';
if(pressed.has('B')&&pressed.has('R'))return 'BR';
if(pressed.has('F'))return 'F';
if(pressed.has('B'))return 'B';
if(pressed.has('L'))return 'L';
if(pressed.has('R'))return 'R';
return 'S';
}
function updateCmd(){const c=getCmd();if(c!==active)send(c)}
function halt(){pressed.clear();if(active!=='S')send('S')}

document.querySelectorAll('button[data-m]').forEach(b=>{
const c=b.dataset.m;
b.addEventListener('pointerdown',e=>{
e.preventDefault();
try{b.setPointerCapture(e.pointerId)}catch(_){}
if(c==='X'){pressed.clear();send('X');return}
pressed.add(c);updateCmd();
});
const off=()=>{if(c==='X')return;pressed.delete(c);updateCmd()};
b.addEventListener('pointerup',off);
b.addEventListener('pointercancel',off);
b.addEventListener('lostpointercapture',off);
});
const KEYMAP={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R',w:'F',s:'B',a:'L',d:'R'};
const keyOf=e=>e.key.length===1?e.key.toLowerCase():e.key;
addEventListener('keydown',e=>{
if(e.target.tagName==='INPUT')return;
const k=keyOf(e);
if(k===' '){e.preventDefault();pressed.clear();send('X');return}
const c=KEYMAP[k];if(!c||e.repeat)return;
e.preventDefault();pressed.add(c);updateCmd();
});
addEventListener('keyup',e=>{const c=KEYMAP[keyOf(e)];if(!c)return;pressed.delete(c);updateCmd()});
addEventListener('blur',halt);
setInterval(()=>{if(active!=='S')driveSend(active)},200);

$('spd').addEventListener('input',e=>{speed=+e.target.value;$('spv').textContent=speed+'%'});
['spd','sl','lt'].forEach(id=>$(id).addEventListener('change',e=>e.target.blur()));
/* ---------- display ---------- */
function col(d){return d<0?'#555':d<18?'#ef4444':d<36?'#f4c542':'#35c46b'}
function bar(id,t,d,horiz,left){
const e=$(id),n=d<0?100:Math.min(d,100);
e.setAttribute('fill',col(d));
if(horiz){const w=n*1.15;e.setAttribute('width',w);if(left)e.setAttribute('x',132-w)}
else{const h=n*1.4;e.setAttribute('height',h);e.setAttribute('y',168-h)}
$(t).textContent=d<0?'no echo':d.toFixed(0)+' cm';
}
function gas(d){
const wm=d.warm>0;
$('g').textContent=d.g;
$('bs').textContent=wm?'--':d.base;
$('rs').textContent=wm?'--':Math.max(0,d.g-d.base);
$('gfill').style.width=Math.min(100,d.g/4095*100)+'%';
$('gfill').style.background=d.gl==2?'#ef4444':d.gl==1?'#f4c542':'#35c46b';
['gc','gd'].forEach((id,i)=>{const e=$(id);e.style.display=wm?'none':'block';e.style.left=Math.min(100,(i?d.dth:d.cth)/4095*100)+'%'});
hist.push(d.g);if(hist.length>60)hist.shift();
}
function spark(d){
const c=$('spark'),x=c.getContext('2d');
x.clearRect(0,0,480,100);
if(hist.length<2)return;
const ready=d.warm<=0;
let lo=Math.min(...hist),hi=Math.max(...hist);
if(ready){lo=Math.min(lo,d.base);hi=Math.max(hi,d.dth)}
lo=Math.max(0,lo-40);hi=hi+40;
const R=hi-lo||1,Y=v=>96-(v-lo)/R*92;
if(ready){
[[d.cth,'#f4c542'],[d.dth,'#ef4444']].forEach(p=>{x.strokeStyle=p[1];x.lineWidth=1;x.setLineDash([4,4]);x.beginPath();x.moveTo(0,Y(p[0]));x.lineTo(480,Y(p[0]));x.stroke()});
x.setLineDash([]);
}
x.strokeStyle='#5bb8f5';x.lineWidth=2;x.beginPath();
hist.forEach((v,i)=>{const px=i/59*480,py=Y(v);i?x.lineTo(px,py):x.moveTo(px,py)});
x.stroke();
}
function render(d,ok){
const B=$('banner'),P=$('pill');
if(!ok){
B.className='bad';B.textContent='LINK LOST';P.className='pill off';P.textContent='OFFLINE';
pressed.clear();active='S';last=null;curTxt='LINK LOST';
if(lastSt!=='L'){log('Link lost');lastSt='L'}
return;
}
P.className='pill';P.textContent='ONLINE \u00b7 '+d.n+' linked';last=d;
bar('bf','tf',d.f,0,0);bar('bl','tl',d.l,1,1);bar('br','tr',d.r,1,0);
gas(d);spark(d);
let s,t,c2='';
if(d.gl==2){s='GD';t='DANGER - GAS RESPONSE HIGH';c2='bad'}
else if(d.gl==1){s='GC';t='CAUTION - GAS RESPONSE RISING';c2='wa'}
else if(d.blocked){s='B';t='CAUTION - FRONT BLOCKED, FORWARD DISABLED';c2='wa'}
else if(d.side){s='S';t='CAUTION - SIDE OBSTACLE NEARBY';c2='wa'}
else if(d.warm>0){s='W';t='GAS SENSOR WARMING UP - '+d.warm+' s';c2='in'}
else{s='O';t='ALL CLEAR'}
B.className=c2;B.textContent=t;curTxt=t;
if(s!==lastSt){log(t);lastSt=s}
}
async function poll(){
if(pollBusy)return;pollBusy=true;
try{const r=await req('/data',1500);if(!r.ok)throw 0;const d=await r.json();fails=0;render(d,true)}
catch(e){if(++fails>=4)render(null,false)}
pollBusy=false;
}
setInterval(poll,500);poll();

$('zero').onclick=async()=>{try{await req('/zero',1500);log('Gas baseline re-zeroed')}catch(e){log('Zero failed')}};

/* ---------- inspection record (stored on this device) ---------- */
let rec=[];try{rec=JSON.parse(localStorage.getItem('mgx')||'[]')}catch(e){}
let zone=rec.length?rec[rec.length-1].z+1:1;
function stat(){$('zn').textContent=zone;$('rc').textContent=rec.length}
function saveRec(){try{localStorage.setItem('mgx',JSON.stringify(rec))}catch(e){}}
$('mark').onclick=()=>{
if(!last){log('No data to record');return}
rec.push({t:new Date().toLocaleString().replace(',',''),z:zone,f:last.f,l:last.l,r:last.r,g:last.g,b:last.base,s:curTxt});
log('Zone '+zone+' recorded');zone++;saveRec();stat();
};
$('csv').onclick=()=>{
if(!rec.length){log('No records to export');return}
const h='time,zone,front_cm,left_cm,right_cm,gas_raw,gas_baseline,status\n';
const body=rec.map(x=>[x.t,x.z,x.f,x.l,x.r,x.g,x.b,x.s].map(v=>'"'+v+'"').join(',')).join('\n');
const a=document.createElement('a');
a.href=URL.createObjectURL(new Blob([h+body],{type:'text/csv'}));
a.download='mineguard_inspection.csv';
document.body.appendChild(a);a.click();a.remove();
};
$('clr').onclick=()=>{if(confirm('Clear all inspection records?')){rec=[];zone=1;saveRec();stat();log('Records cleared')}};
stat();

/* ---------- camera node (192.168.4.50): stream, pan, scan, light ---------- */
const CAMBASE='http://192.168.4.50',STREAM=CAMBASE+':81/stream';
const INVERT_PAN=false; // set true if the camera LEFT/RIGHT is mirrored
const pan=a=>INVERT_PAN?180-a:a;
const creq=(p,ms)=>req(CAMBASE+p,ms||1500,{mode:'cors'}).then(r=>{if(!r.ok)throw new Error('http');return r});
const sendServo=mkSender(a=>creq('/servo?a='+a),6);
const sendScan=mkSender(q=>creq('/scan?'+q),6);
const sendLed=mkSender(v=>creq('/led?v='+v),12);
const touched={sl:0,lt:0,sc:0};
let scanOn=false,camUp=false,camFails=0,zeroV=0,camTimer=0,camShown=false;

const cam=$('cam');
function loadStream(){clearTimeout(camTimer);cam.src=STREAM+'?'+Date.now()}
cam.onload=()=>{camShown=true;cam.style.display='block';$('ph').style.display='none'};
cam.onerror=()=>{camShown=false;cam.style.display='none';$('ph').style.display='flex';clearTimeout(camTimer);camTimer=setTimeout(loadStream,3000)};
loadStream();
document.addEventListener('visibilitychange',()=>{if(document.hidden)halt();else loadStream()});

function scanUI(on){scanOn=on;$('scan').classList.toggle('on',on);$('scan').textContent=on?'STOP SCAN':'AUTO SCAN'}
function setPan(a){
a=Math.max(0,Math.min(180,Math.round(a)));
touched.sl=Date.now();scanUI(false);
$('sl').value=a;$('sv').textContent=a+' deg';
sendServo(pan(a));
}
$('sl').addEventListener('input',e=>setPan(+e.target.value));
document.querySelectorAll('[data-a]').forEach(b=>b.onclick=()=>setPan(+b.dataset.a));
$('scan').onclick=()=>{
touched.sc=touched.sl=Date.now();
if(scanOn){scanUI(false);sendScan('on=0')}
else{scanUI(true);$('sv').textContent='SCAN';sendScan('on=1&spd=45')}
};
$('lt').addEventListener('input',e=>{touched.lt=Date.now();$('lv').textContent=e.target. value+'%';sendLed(+e.target.value)});

/* keep every device in step with the camera node */
async function camPoll(){
try{
const r=await creq('/state',1200),s=await r.json(),n=Date.now();
camFails=0;
if(!camUp){camUp=true;log('Camera node online');loadStream()}
if(n-touched.sl>1500){const a=pan(s.a);$('sl').value=a;$('sv').textContent=s.scan?'SCAN':a+' deg'}
if(n-touched.sc>1500&&scanOn!==!!s.scan)scanUI(!!s.scan);
if(n-touched.lt>1500){$('lt').value=s.led;$('lv').textContent=s.led+'%'}
if(s.v===0&&camShown){if(++zeroV>=2){zeroV=0;loadStream()}}else zeroV=0; // our stream died: reconnect
}catch(e){
if(++camFails>=3&&camUp){camUp=false;log('Camera node offline')}
}
}
setInterval(camPoll,1000);camPoll();
</script></body></html>)rawliteral";

// ======================= HTTP handlers =======================
static void touchClient() { lastClient = millis(); everClient = true; }

static bool qstr(httpd_req_t *req, const char *key, char *out, size_t n) {
  char q[96];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
  return httpd_query_key_value(q, key, out, n) == ESP_OK;
}

static esp_err_t replyText(httpd_req_t *req, const char *type, const char *body) {
  httpd_resp_set_type(req, type);
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}
static esp_err_t hIndex(httpd_req_t *req) {
  touchClient();
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t hCmd(httpd_req_t *req) {
  touchClient();
  char m[8] = "", s[8] = "";
  qstr(req, "m", m, sizeof(m));
  int pct = DEFAULT_SPEED_PCT;
  if (qstr(req, "s", s, sizeof(s))) pct = atoi(s);
  if (pct < 20) pct = 20;
  if (pct > 100) pct = 100;
  lastCommand = millis();

  if (!strcmp(m, "X")) { cmdWord = 0; stopReq = true; return replyText(req, "text/plain", "OK"); }

  Move mv = M_S;
  for (int i = 1; i <= 8; i++) if (!strcmp(m, MOVE_NAME[i])) { mv = (Move)i; break; }
  if (mv == M_S) { cmdWord = 0; return replyText(req, "text/plain", "OK"); } // soft stop

  bool fwd = (mv == M_F || mv == M_FL || mv == M_FR);
  if (fwd && blocked) {
    cmdWord = 0; stopReq = true;
    httpd_resp_set_status(req, "409 Conflict");
    return replyText(req, "text/plain", "Front blocked");
  }
  cmdWord = (uint32_t)mv | ((uint32_t)pct << 8);
  return replyText(req, "text/plain", "OK");
}

static esp_err_t hData(httpd_req_t *req) {
  touchClient();
  uint32_t now = millis();
  int warm = gasReady ? 0 : (int)((GAS_WARMUP_MS > now ? GAS_WARMUP_MS - now : 0) / 1000 + 1);
  float base = gasBase;
  char j[320];
  snprintf(j, sizeof(j),
  "{\"f\":%.1f,\"l\":%.1f,\"r\":%.1f,\"g\":%d,\"base\":%d,\"cth\":%d,\"dth\":%d,"
  "\"gl\":%d,\"warm\":%d,\"blocked\":%s,\"side\":%s,\"lvl\":%d,\"n\":%d}",
  (double)frontD, (double)leftD, (double)rightD, (int)gasEma, (int)base,
  (int)(base + GAS_CAUTION_DELTA), (int)(base + GAS_DANGER_DELTA),
  (int)gasLevel, warm, blocked ? "true" : "false", sideWarning ? "true" : "false",
  (int)alertLvl, (int)WiFi.softAPgetStationNum());
  return replyText(req, "application/json", j);
}

static esp_err_t hZero(httpd_req_t *req) {
  touchClient();
  zeroReq = true;
  return replyText(req, "text/plain", "OK");
}
// ---- connectivity checks: answer "internet OK" so phones keep using this Wi-Fi ----
static esp_err_t hNoContent(httpd_req_t *req) { // Android, Chrome OS
  httpd_resp_set_status(req, "204 No Content");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, NULL, 0);
}
static esp_err_t hApple(httpd_req_t *req) { // iOS, macOS
  return replyText(req, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
}
static esp_err_t hWinConnect(httpd_req_t *req) { return replyText(req, "text/plain", "Microsoft Connect Test"); }
static esp_err_t hWinNcsi(httpd_req_t *req) { return replyText(req, "text/plain", "Microsoft NCSI"); }
static esp_err_t hFirefox(httpd_req_t *req) { return replyText(req, "text/plain", "success\n"); }

// everything else (any other host name that the wildcard DNS sends here) goes to the dashboard
static esp_err_t hPortal(httpd_req_t *req) {
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, NULL, 0);
}

static void addUri(const char *uri, esp_err_t (*fn)(httpd_req_t *)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = HTTP_GET;
  u.handler = fn;
  u.user_ctx = NULL;
  httpd_register_uri_handler(httpServer, &u);
}

static void startHttp() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.max_open_sockets = 7; // the lwIP limit minus its 3 internal sockets
  cfg.lru_purge_enable = true; // new device always gets a socket
  cfg.max_uri_handlers = 20;
  cfg.uri_match_fn = httpd_uri_match_wildcard;
  cfg.recv_wait_timeout = 5;
  cfg.send_wait_timeout = 5;
  cfg.max_req_hdr_len = 1024; // phones can send long headers
  cfg.stack_size = 6144;
  cfg.core_id = 0; // next to the Wi-Fi stack; control task is on core 1

  if (httpd_start(&httpServer, &cfg) != ESP_OK) {
    Serial.println("HTTP server failed to start");
    return;
  }
  addUri("/", hIndex);
  addUri("/cmd", hCmd);
  addUri("/data", hData);
  addUri("/zero", hZero);
  addUri("/generate_204", hNoContent);
  addUri("/gen_204", hNoContent);
  addUri("/favicon.ico", hNoContent);
  addUri("/hotspot-detect.html", hApple);
  addUri("/library/test/success.html", hApple);
  addUri("/connecttest.txt", hWinConnect);
  addUri("/ncsi.txt", hWinNcsi);
  addUri("/success.txt", hFirefox);
  addUri("/*", hPortal); // must stay last
}

// ======================= setup / loop =======================
void setup() {
  Serial.begin(115200);

  pinMode(L_EN, OUTPUT); pinMode(R_EN, OUTPUT);
  pinMode(BUZZER, OUTPUT); digitalWrite(BUZZER, LOW);
  if (LED_G >= 0) pinMode(LED_G, OUTPUT);
  if (LED_Y >= 0) pinMode(LED_Y, OUTPUT);
  if (LED_R >= 0) pinMode(LED_R, OUTPUT);
  pwmBegin();
  hardStop();

  for (int i = 0; i < 3; i++) {
    pinMode(sonar[i].trig, OUTPUT); digitalWrite(sonar[i].trig, LOW);
    pinMode(sonar[i].echo, INPUT);
    attachInterruptArg(digitalPinToInterrupt(sonar[i].echo), echoISR, &sonar[i], CHANGE);
  }

  analogReadResolution(12);
  analogSetPinAttenuation(MQ5, ADC_11db);

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(ssid, password, AP_CHANNEL, 0, AP_MAX_CLIENTS);
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20); // 20 MHz: more robust in crowded venues
  esp_wifi_set_inactive_time(WIFI_IF_AP, 60); // free the slot of a phone that vanished
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  dnsServer.start(53, "*", IPAddress(192, 168, 4, 1)); // every name resolves to the rover
  startHttp();

  lastCommand = lastClient = millis();
  xTaskCreatePinnedToCore(ctrlTask, "ctrl", 4096, NULL, 6, NULL, 1);

  Serial.println("Connect to MINEGUARD-X");
  Serial.println("Open http://192.168.4.1");
}

void loop() {
  dnsServer.processNextRequest();

#if DEBUG_SERIAL
  static uint32_t lastDbg = 0;
  if (millis() - lastDbg > 2000) {
    lastDbg = millis();
    uint32_t w = cmdWord;
    Serial.printf("F %.0f L %.0f R %.0f | gas %.0f base %.0f lvl %d | cmd %s L%d R%d | link %s | sta %d\n",
    (double)frontD, (double)leftD, (double)rightD, (double)gasEma, (double)gasBase,
    (int)gasLevel, MOVE_NAME[(w & 0xFF) <= 8 ? (w & 0xFF) : 0], curL, curR,
    linkLost ? "LOST" : "ok", (int)WiFi.softAPgetStationNum());
  }
#endif
  delay(2);
}
