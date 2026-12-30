/*
  RS-485 test firmware for ETH32POE DIN module, WIFI version (ADM2587E isolated RS-485)
  Board: esp32:esp32:esp32-poe (core 2.0.14)

  UART0 is shared: analog switches U6/U7 are driven by USB plug detect (GPI36)
    USB plugged   -> UART0 = CP2104 (USB console), RS-485 is DISCONNECTED from the CPU
    USB unplugged -> UART0 = ADM2587E (RS-485)
  Therefore everything is controlled over ethernet (HTTP), nothing is ever logged to
  UART0 in RS-485 mode. DE and /RE are tied together on GPIO16 (no local echo).

  HTTP API, see README.md. Test runner for PC: rs485_test.py
*/
#include <WiFi.h>
#include <ETH.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "driver/gpio.h"

#define FW_REV "20261230b"
#define UART UART_NUM_0
const int PIN_TX = 1, PIN_RX = 3, PIN_DE = 16, PIN_USB = 36, PIN_HWID = 34, PIN_VIN = 35;
const int PIN_OC[] = {12, 13, 14};    // open collector outputs, kept off

// ---- frame: A5 5A type pattern seq16 len16 payload crc16 (little endian) ----
const int HDR = 8, MAXLEN = 1024, MAXFRAME = HDR + MAXLEN + 2;
enum { PAT_PRBS, PAT_55, PAT_00, PAT_FF, PAT_N };

struct Stats {
  uint32_t bytes, ok, crcErr, bitErr, trunc, junk, lost, dup, frameErr, parityErr, brk, overflow, echoed;
} st;
struct Job {                          // one TX or PING job, executed by testTask
  char type; uint32_t n; int len, pat; uint32_t gapUs, timeoutMs;
} job;
struct Result { uint32_t sent, ok, timeout; uint32_t us, rttMin, rttMax; uint64_t rttSum; } res;

volatile bool jobRun = false, echoOn = true, force = false, usb = true, rsMode = false;
volatile int32_t pongSeq = -1;
volatile uint32_t pongUs = 0;
int32_t lastSeq = -1;
uint32_t baud = 115200;
String parity = "8N1";
uint8_t rxb[2 * MAXFRAME]; int rxn = 0;
uint8_t junkBuf[64]; uint32_t junkPos = 0;
QueueHandle_t uq;
SemaphoreHandle_t txMux, pongSem;
TaskHandle_t testH;
WebServer srv(80);
String host;
volatile bool ethUp = false;

uint16_t crc16(const uint8_t *d, int n) {      // Modbus CRC
  uint16_t c = 0xFFFF;
  while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = c & 1 ? (c >> 1) ^ 0xA001 : c >> 1; }
  return c;
}
void fillPattern(uint8_t *p, int len, int pat, uint16_t seq) {
  uint32_t x = 0x9E3779B9u ^ (seq * 2654435761u); if (!x) x = 1;
  for (int i = 0; i < len; i++) {
    if (pat == PAT_PRBS) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; p[i] = x >> 24; }
    else p[i] = pat == PAT_55 ? 0x55 : pat == PAT_FF ? 0xFF : 0x00;
  }
}
void sendFrame(char type, int pat, uint16_t seq, int len) {
  static uint8_t f[MAXFRAME];
  xSemaphoreTake(txMux, portMAX_DELAY);
  f[0] = 0xA5; f[1] = 0x5A; f[2] = type; f[3] = pat;
  f[4] = seq; f[5] = seq >> 8; f[6] = len; f[7] = len >> 8;
  fillPattern(f + HDR, len, pat, seq);
  uint16_t c = crc16(f + 2, HDR - 2 + len);
  f[HDR + len] = c; f[HDR + len + 1] = c >> 8;
  uart_write_bytes(UART, f, HDR + len + 2);
  xSemaphoreGive(txMux);
}

// ---- UART mode ----
void uartApply() {
  xSemaphoreTake(txMux, portMAX_DELAY);
  uart_wait_tx_done(UART, pdMS_TO_TICKS(2000));
  rsMode = force || !usb;
  uint32_t b = rsMode ? baud : 115200;
  String p = rsMode ? parity : "8N1";
  uart_set_mode(UART, rsMode ? UART_MODE_RS485_HALF_DUPLEX : UART_MODE_UART);
  if (!rsMode) uart_set_rts(UART, 0);                       // DE low = receive
  uart_set_baudrate(UART, b);
  uart_set_parity(UART, p[1] == 'E' ? UART_PARITY_EVEN : p[1] == 'O' ? UART_PARITY_ODD : UART_PARITY_DISABLE);
  uart_set_stop_bits(UART, p[2] == '2' ? UART_STOP_BITS_2 : UART_STOP_BITS_1);
  uart_set_rx_full_threshold(UART, constrain((int)(b / 2000), 1, 64));   // ~5 ms of data
  uart_set_rx_timeout(UART, 2);
  uart_flush_input(UART);
  rxn = 0;
  xSemaphoreGive(txMux);
}
void consolePrint(const String &s) {                        // USB console only, never RS-485
  if (!rsMode) uart_write_bytes(UART, s.c_str(), s.length());
}
void resetStats() { memset(&st, 0, sizeof st); lastSeq = -1; junkPos = 0; }

// Disconnect DE from UART RTS. A software reset keeps the GPIO matrix, but resets the UART,
// so RTS would go high and the ROM boot log would be transmitted to the bus.
void deRelease(gpio_pull_mode_t pull) {
  gpio_reset_pin((gpio_num_t)PIN_DE);
  gpio_set_direction((gpio_num_t)PIN_DE, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)PIN_DE, pull);
}
void restartClean() { deRelease(GPIO_PULLDOWN_ONLY); delay(5); ESP.restart(); }
// Detect external resistor on DE: compare level with internal ~45k pull-up / pull-down
String deJson() {
  xSemaphoreTake(txMux, portMAX_DELAY);
  uart_wait_tx_done(UART, pdMS_TO_TICKS(2000));
  int up = 0, dn = 0;
  deRelease(GPIO_PULLUP_ONLY); delay(3); for (int i = 0; i < 100; i++) up += digitalRead(PIN_DE);
  deRelease(GPIO_PULLDOWN_ONLY); delay(3); for (int i = 0; i < 100; i++) dn += digitalRead(PIN_DE);
  uart_set_pin(UART, PIN_TX, PIN_RX, PIN_DE, UART_PIN_NO_CHANGE);
  xSemaphoreGive(txMux);
  uartApply();
  const char *v = up < 5 && dn < 5 ? "pull-down" : up > 95 && dn > 95 ? "pull-up" : up > 95 && dn < 5 ? "none" : "unclear";
  return String("{\"external_resistor\":\"") + v + "\",\"high_with_pullup\":" + up + ",\"high_with_pulldown\":" + dn + "}";
}

// ---- receiver ----
void junk(uint8_t b) { st.junk++; junkBuf[junkPos++ % sizeof junkBuf] = b; }
void drop(int n) { memmove(rxb, rxb + n, rxn - n); rxn -= n; }

void parse() {
  while (rxn >= 2) {
    if (rxb[0] != 0xA5 || rxb[1] != 0x5A) { junk(rxb[0]); drop(1); continue; }
    if (rxn < HDR) return;
    int len = rxb[6] | rxb[7] << 8, pat = rxb[3];
    char type = rxb[2];
    uint16_t seq = rxb[4] | rxb[5] << 8;
    if (len > MAXLEN || pat >= PAT_N || !strchr("DPR", type) || !type) { junk(rxb[0]); drop(1); continue; }
    int total = HDR + len + 2;
    if (rxn < total) return;
    if (crc16(rxb + 2, total - 4) == (rxb[total - 2] | rxb[total - 1] << 8)) {
      st.ok++;
      if (type != 'R') {
        if (lastSeq >= 0) {
          uint16_t d = seq - (uint16_t)lastSeq;
          if (d == 0) st.dup++; else if (d < 0x8000) st.lost += d - 1;
        }
        lastSeq = seq;
      }
      if (type == 'P' && echoOn) { sendFrame('R', pat, seq, len); st.echoed++; }
      if (type == 'R') { pongUs = micros(); pongSeq = seq; xSemaphoreGive(pongSem); }
      drop(total);
    } else {
      static uint8_t ref[MAXLEN];
      fillPattern(ref, len, pat, seq);
      uint32_t be = 0;
      for (int i = 0; i < len; i++) be += __builtin_popcount(ref[i] ^ rxb[HDR + i]);
      st.crcErr++;
      if (be <= (uint32_t)len) { st.bitErr += be; drop(total); }   // aligned, isolated bit errors
      else drop(2);                                                 // slipped byte -> resync
    }
  }
}
void rxTask(void *) {
  uart_event_t ev;
  static uint8_t tmp[256];
  uint32_t lastRx = 0;
  for (;;) {
    if (xQueueReceive(uq, &ev, pdMS_TO_TICKS(20))) {
      if (ev.type == UART_FRAME_ERR) st.frameErr++;
      else if (ev.type == UART_PARITY_ERR) st.parityErr++;
      else if (ev.type == UART_BREAK) st.brk++;
      else if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL) { st.overflow++; uart_flush_input(UART); }
      int n;
      while ((n = uart_read_bytes(UART, tmp, sizeof tmp, 0)) > 0) {
        lastRx = millis();
        if (!rsMode) { if (memchr(tmp, '\r', n) || memchr(tmp, '\n', n)) consolePrint(statusJson() + "\r\n"); continue; }
        st.bytes += n;
        if (rxn + n > (int)sizeof rxb) { st.junk += rxn; rxn = 0; }
        memcpy(rxb + rxn, tmp, n); rxn += n;
        parse();
      }
    }
    if (rxn && millis() - lastRx > 30 + 50000 / baud) {             // line idle, incomplete frame
      if (rxn >= 2 && rxb[0] == 0xA5 && rxb[1] == 0x5A) { st.trunc++; drop(2); parse(); if (rxn && rxb[0] != 0xA5) { st.junk += rxn; rxn = 0; } }
      else { junk(rxb[0]); drop(1); parse(); }
    }
  }
}

// ---- transmitter / ping master ----
void testTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    memset(&res, 0, sizeof res); res.rttMin = UINT32_MAX;
    uint32_t t0 = micros();
    for (uint32_t i = 0; i < job.n && jobRun; i++) {
      if (job.type == 'P') {
        xSemaphoreTake(pongSem, 0); pongSeq = -1;
        sendFrame('P', job.pat, i, job.len);
        uart_wait_tx_done(UART, pdMS_TO_TICKS(20000));
        uint32_t t = micros();                                      // RTT from end of our frame
        res.sent++;
        if (xSemaphoreTake(pongSem, pdMS_TO_TICKS(job.timeoutMs)) && pongSeq == (int32_t)(i & 0xFFFF)) {
          uint32_t r = pongUs - t;
          res.ok++; res.rttSum += r; res.rttMin = min(res.rttMin, r); res.rttMax = max(res.rttMax, r);
        } else res.timeout++;
      } else {
        sendFrame('D', job.pat, i, job.len);
        res.sent++;
      }
      if (job.gapUs) {
        uart_wait_tx_done(UART, pdMS_TO_TICKS(20000));
        if (job.gapUs >= 2000) vTaskDelay(pdMS_TO_TICKS(job.gapUs / 1000)); else delayMicroseconds(job.gapUs);
      }
    }
    uart_wait_tx_done(UART, pdMS_TO_TICKS(20000));
    res.us = micros() - t0;
    if (!res.ok) res.rttMin = 0;
    jobRun = false;
  }
}

// ---- HTTP ----
#define KV(k, v) (String(",\"") + k + "\":" + String(v))
#define KS(k, v) (String(",\"") + k + "\":\"" + String(v) + "\"")
String statusJson() {
  String s = "{\"fw\":\"" FW_REV "\"";
  s += KS("host", host) + KS("mac", ETH.macAddress()) + KS("ip", ETH.localIP().toString());
  s += KV("eth_mbps", ethUp ? ETH.linkSpeed() : 0) + KV("full_duplex", ethUp && ETH.fullDuplex() ? 1 : 0);
  s += KV("usb", usb ? 1 : 0) + KV("force", force ? 1 : 0) + KS("uart", rsMode ? (usb ? "test-via-usb" : "rs485") : "usb-console");
  s += KV("baud", baud) + KS("parity", parity) + KV("echo", echoOn ? 1 : 0);
  s += KV("hwid_mv", analogReadMilliVolts(PIN_HWID)) + KV("vin", analogReadMilliVolts(PIN_VIN) / 1000.0 * 9.1967 + 0.3);
  s += KV("uptime_s", millis() / 1000) + KV("reset_reason", (int)esp_reset_reason()) + KV("heap", ESP.getFreeHeap());
  return s + "}";
}
String statsJson() {
  String s = "{\"busy\":" + String(jobRun ? 1 : 0);
  s += KV("bytes", st.bytes) + KV("ok", st.ok) + KV("crc_err", st.crcErr) + KV("bit_err", st.bitErr) + KV("trunc", st.trunc);
  s += KV("junk", st.junk) + KV("lost", st.lost) + KV("dup", st.dup) + KV("frame_err", st.frameErr) + KV("parity_err", st.parityErr);
  s += KV("break", st.brk) + KV("overflow", st.overflow) + KV("echoed", st.echoed);
  s += KV("tx_sent", res.sent) + KV("tx_us", res.us) + KV("ping_ok", res.ok) + KV("ping_timeout", res.timeout);
  s += KV("rtt_min_us", res.rttMin) + KV("rtt_avg_us", res.ok ? (uint32_t)(res.rttSum / res.ok) : 0) + KV("rtt_max_us", res.rttMax);
  String h; uint32_t n = min(junkPos, (uint32_t)sizeof junkBuf);
  for (uint32_t i = junkPos - n; i < junkPos; i++) { char x[4]; sprintf(x, "%02X ", junkBuf[i % sizeof junkBuf]); h += x; }
  return s + KS("junk_hex", h) + "}";
}
void json(const String &s, int code = 200) {
  srv.sendHeader("Cache-Control", "no-store");
  srv.send(code, "application/json", s + "\n");
}
long arg(const char *k, long d) { return srv.hasArg(k) ? srv.arg(k).toInt() : d; }

void startJob(char type) {
  if (jobRun) return json("{\"error\":\"busy\"}", 409);
  if (!rsMode) return json("{\"error\":\"USB plugged, RS-485 disconnected by HW switch\"}", 409);
  job.type = type;
  job.n = constrain(arg("n", 100), 1, 65535);
  job.len = constrain(arg("len", 64), 0, MAXLEN);
  job.pat = constrain(arg("pat", 0), 0, PAT_N - 1);
  job.gapUs = constrain(arg("gap", 0), 0, 1000000);
  job.timeoutMs = constrain(arg("timeout", 200), 1, 30000);
  jobRun = true;
  xTaskNotifyGive(testH);
  json("{\"started\":1}");
}
const char PAGE[] PROGMEM = R"PG(<!DOCTYPE html><meta charset=utf-8><meta name=viewport content="width=device-width"><title>RS-485 test</title>
<style>body{font:15px sans-serif;margin:1em;max-width:60em}pre{background:#eee;padding:.6em;white-space:pre-wrap}button,select,input{font:inherit;margin:.2em}</style>
<h2>RS-485 test</h2>
Baud <input id=b size=8 value=115200><button onclick="g('/cfg?baud='+b.value)">set</button>
<button onclick="g('/tx?n=100&len=64')">send 100 frames</button>
<button onclick="g('/ping?n=100&len=64')">ping 100x</button>
<button onclick="g('/reset')">clear stats</button>
<pre id=s></pre><pre id=t></pre>
<form method=post action=/update enctype=multipart/form-data>FW .bin <input type=file name=fw><button>upload</button></form>
<script>const f=async(u,e)=>{try{e.textContent=JSON.stringify(await(await fetch(u)).json(),null,1).replace(/\n/g,' ')}catch(x){e.textContent=x}}
const g=async u=>{const r=await fetch(u);if(!r.ok)alert(await r.text())}
setInterval(()=>{f('/status',s);f('/stats',t)},1000)</script>)PG";

void httpSetup() {
  srv.on("/", [] { srv.send_P(200, "text/html", PAGE); });
  srv.on("/status", [] { json(statusJson()); });
  srv.on("/stats", [] { json(statsJson()); });
  srv.on("/reset", [] { resetStats(); json("{\"ok\":1}"); });
  srv.on("/stop", [] { jobRun = false; json("{\"ok\":1}"); });
  srv.on("/tx", [] { startJob('D'); });
  srv.on("/ping", [] { startJob('P'); });
  srv.on("/cfg", [] {                   // baud, parity=8N1|8E1|8O1|8N2, echo=0|1, force=0|1
    if (jobRun) return json("{\"error\":\"busy\"}", 409);
    long b = arg("baud", baud);
    String p = srv.hasArg("parity") ? srv.arg("parity") : parity;
    if (b < 300 || b > 5000000 || p.length() != 3 || p[0] != '8' || !strchr("NEO", p[1]) || !strchr("12", p[2]))
      return json("{\"error\":\"bad baud/parity\"}", 400);
    baud = b; parity = p; echoOn = arg("echo", echoOn); force = arg("force", force);
    uartApply(); resetStats();
    json(statusJson());
  });
  srv.on("/wifi", [] {                  // WiFi RF check: scan with the external antenna
    bool started = WiFi.mode(WIFI_STA);
    delay(200);
    uint32_t t0 = millis();
    int n = WiFi.scanNetworks(false, true, false, arg("ms", 300));      // -1 running, -2 failed
    String s = "{\"started\":" + String(started) + KV("result", n) + KV("scan_ms", millis() - t0) + KS("mac", WiFi.macAddress()) + ",\"ap\":[";
    for (int i = 0; i < n; i++) {
      String id = WiFi.SSID(i); id.replace("\\", "\\\\"); id.replace("\"", "\\\"");
      s += String(i ? "," : "") + "{\"rssi\":" + WiFi.RSSI(i) + KV("ch", WiFi.channel(i)) + KS("ssid", id) + "}";
    }
    WiFi.scanDelete(); WiFi.mode(WIFI_OFF);
    json(s + "]}");
  });
  srv.on("/de", [] { jobRun ? json("{\"error\":\"busy\"}", 409) : json(deJson()); });
  srv.on("/reboot", [] {                // mode: clean (default) | sw = DE left on RTS | deep = full GPIO reset, like power-on
    String m = srv.arg("mode");
    json("{\"ok\":1}"); delay(200);
    if (m == "deep") { esp_sleep_enable_timer_wakeup(100000); esp_deep_sleep_start(); }
    if (m == "sw") ESP.restart();
    restartClean();
  });
  srv.on("/update", HTTP_POST, [] {
    bool ok = !Update.hasError();
    json(ok ? "{\"update\":\"ok, rebooting\"}" : String("{\"error\":\"") + Update.errorString() + "\"}", ok ? 200 : 500);
    delay(300); if (ok) restartClean();
  }, [] {
    HTTPUpload &u = srv.upload();
    if (u.status == UPLOAD_FILE_START) { jobRun = false; Update.begin(UPDATE_SIZE_UNKNOWN); }
    else if (u.status == UPLOAD_FILE_WRITE) Update.write(u.buf, u.currentSize);
    else if (u.status == UPLOAD_FILE_END) Update.end(true);
    else Update.abort();
  });
  srv.onNotFound([] { json("{\"error\":\"not found\"}", 404); });
  srv.begin();
}
void netEvent(WiFiEvent_t e) {
  if (e == ARDUINO_EVENT_ETH_START) {
    String m = ETH.macAddress(); m.replace(":", "");
    host = "din485-" + m.substring(8); host.toLowerCase();
    ETH.setHostname(host.c_str());
  } else if (e == ARDUINO_EVENT_ETH_GOT_IP) {
    ethUp = true;
    MDNS.end(); MDNS.begin(host.c_str()); MDNS.addService("http", "tcp", 80);
    consolePrint("\r\nIP " + ETH.localIP().toString() + "  http://" + host + ".local\r\n");
  } else if (e == ARDUINO_EVENT_ETH_DISCONNECTED) { ethUp = false; consolePrint("\r\nETH link down\r\n"); }
}

void setup() {
  digitalWrite(PIN_DE, LOW); pinMode(PIN_DE, OUTPUT); digitalWrite(PIN_DE, LOW);   // no pull-down on PCB
  for (int p : PIN_OC) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  esp_log_level_set("*", ESP_LOG_NONE);
  pinMode(PIN_USB, INPUT);
  usb = digitalRead(PIN_USB);
  txMux = xSemaphoreCreateMutex(); pongSem = xSemaphoreCreateBinary();

  uart_config_t c = {};
  c.baud_rate = 115200; c.data_bits = UART_DATA_8_BITS; c.parity = UART_PARITY_DISABLE;
  c.stop_bits = UART_STOP_BITS_1; c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE; c.source_clk = UART_SCLK_APB;
  uart_param_config(UART, &c);
  uart_driver_install(UART, 8192, 0, 64, &uq, 0);
  uart_set_rts(UART, 0);                                    // low before RTS is routed to DE
  uart_set_pin(UART, PIN_TX, PIN_RX, PIN_DE, UART_PIN_NO_CHANGE);
  uartApply(); resetStats();
  xTaskCreatePinnedToCore(rxTask, "rx", 6144, NULL, 10, NULL, 1);
  xTaskCreatePinnedToCore(testTask, "test", 4096, NULL, 5, &testH, 1);

  consolePrint("\r\nRS-485 test FW " FW_REV ", press Enter for status\r\n");
  WiFi.onEvent(netEvent);
  ETH.begin(0, -1, 23, 18, ETH_PHY_LAN8720, ETH_CLOCK_GPIO17_OUT);
  httpSetup();
}
void loop() {
  srv.handleClient();
  static uint32_t t = 0; static int cnt = 0;
  if (millis() - t >= 10) {                                 // USB plug detect, 100 ms debounce
    t = millis();
    cnt = digitalRead(PIN_USB) != usb ? cnt + 1 : 0;
    if (cnt >= 10) { cnt = 0; usb = !usb; jobRun = false; uartApply(); resetStats(); }
  }
  delay(1);
}
