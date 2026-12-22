/*
 * PS/2 keyboard + PS/2 mouse -> one composite BLE HID device
 * ESP32-S3-N16R8, Arduino core 3.x, NimBLE-Arduino 2.x
 *
 * Mouse:    DATA=GPIO1  CLK=GPIO2
 * Keyboard: DATA=GPIO5  CLK=GPIO6     BOOT (GPIO0) held 3 s = back to boot-menu
 *
 * All NVS access is redirected to the "nvs_ps2" partition. This needs the
 * -Wl,--wrap=... linker flags from the GitHub workflow.
 */
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <esp_partition.h>
#include <esp_ota_ops.h>
#include <esp_mac.h>
#include <soc/gpio_struct.h>
#include <hal/gpio_ll.h>
#include <stdarg.h>

#define PIN_M_DATA 1
#define PIN_M_CLK  2
#define PIN_K_DATA 5
#define PIN_K_CLK  6
#define PIN_BOOT   0
#define PS2_NVS    "nvs_ps2"

// ===================== NVS / flash isolation =====================
extern "C" {
esp_err_t __real_nvs_flash_init_partition(const char*);
esp_err_t __real_nvs_flash_erase_partition(const char*);
esp_err_t __real_nvs_flash_deinit_partition(const char*);
esp_err_t __real_nvs_flash_secure_init_partition(const char*, nvs_sec_cfg_t*);
esp_err_t __real_nvs_open_from_partition(const char*, const char*, nvs_open_mode_t, nvs_handle_t*);
esp_err_t __real_nvs_get_stats(const char*, nvs_stats_t*);
esp_err_t __real_nvs_entry_find(const char*, const char*, nvs_type_t, nvs_iterator_t*);
esp_err_t __real_esp_partition_erase_range(const esp_partition_t*, size_t, size_t);
esp_err_t __real_esp_partition_write(const esp_partition_t*, size_t, const void*, size_t);
esp_err_t __real_esp_partition_write_raw(const esp_partition_t*, size_t, const void*, size_t);
const esp_partition_t* __real_esp_partition_find_first(esp_partition_type_t, esp_partition_subtype_t, const char*);

static bool nvsBad(esp_err_t e) {
  return e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND;
}
// Never return the two "please erase" codes: the Arduino core reacts to them by erasing flash.
static esp_err_t initPs2Nvs() {
  esp_err_t e = __real_nvs_flash_init_partition(PS2_NVS);
  if (nvsBad(e)) {                       // only ever erases nvs_ps2
    e = __real_nvs_flash_erase_partition(PS2_NVS);
    if (e == ESP_OK) e = __real_nvs_flash_init_partition(PS2_NVS);
  }
  return nvsBad(e) ? ESP_FAIL : e;
}
esp_err_t __wrap_nvs_flash_init(void)                      { return initPs2Nvs(); }
esp_err_t __wrap_nvs_flash_init_partition(const char*)     { return initPs2Nvs(); }
esp_err_t __wrap_nvs_flash_init_partition_ptr(const esp_partition_t*) { return initPs2Nvs(); }
esp_err_t __wrap_nvs_flash_erase(void)                     { return __real_nvs_flash_erase_partition(PS2_NVS); }
esp_err_t __wrap_nvs_flash_erase_partition(const char*)    { return __real_nvs_flash_erase_partition(PS2_NVS); }
esp_err_t __wrap_nvs_flash_erase_partition_ptr(const esp_partition_t*) { return __real_nvs_flash_erase_partition(PS2_NVS); }
esp_err_t __wrap_nvs_flash_deinit(void)                    { return __real_nvs_flash_deinit_partition(PS2_NVS); }
esp_err_t __wrap_nvs_flash_deinit_partition(const char*)   { return __real_nvs_flash_deinit_partition(PS2_NVS); }
esp_err_t __wrap_nvs_flash_secure_init(nvs_sec_cfg_t* c)   { return __real_nvs_flash_secure_init_partition(PS2_NVS, c); }
esp_err_t __wrap_nvs_flash_secure_init_partition(const char*, nvs_sec_cfg_t* c) { return __real_nvs_flash_secure_init_partition(PS2_NVS, c); }
esp_err_t __wrap_nvs_open(const char* ns, nvs_open_mode_t m, nvs_handle_t* h) {
  return __real_nvs_open_from_partition(PS2_NVS, ns, m, h);
}
esp_err_t __wrap_nvs_open_from_partition(const char*, const char* ns, nvs_open_mode_t m, nvs_handle_t* h) {
  return __real_nvs_open_from_partition(PS2_NVS, ns, m, h);
}
esp_err_t __wrap_nvs_get_stats(const char*, nvs_stats_t* s) { return __real_nvs_get_stats(PS2_NVS, s); }
esp_err_t __wrap_nvs_entry_find(const char*, const char* ns, nvs_type_t t, nvs_iterator_t* it) {
  return __real_nvs_entry_find(PS2_NVS, ns, t, it);
}

const esp_partition_t* __wrap_esp_partition_find_first(esp_partition_type_t t, esp_partition_subtype_t s, const char* label) {
  if (t == ESP_PARTITION_TYPE_DATA && s == ESP_PARTITION_SUBTYPE_DATA_NVS) label = PS2_NVS;
  return __real_esp_partition_find_first(t, s, label);
}

// Allow-list: this app may only write nvs_ps2 and otadata through the partition API.
static bool mayWrite(const esp_partition_t* p) {
  if (!p || p->type != ESP_PARTITION_TYPE_DATA) return false;
  if (p->subtype == ESP_PARTITION_SUBTYPE_DATA_OTA) return true;
  return strcmp(p->label, PS2_NVS) == 0;
}
esp_err_t __wrap_esp_partition_erase_range(const esp_partition_t* p, size_t o, size_t n) {
  return mayWrite(p) ? __real_esp_partition_erase_range(p, o, n) : ESP_ERR_NOT_ALLOWED;
}
esp_err_t __wrap_esp_partition_write(const esp_partition_t* p, size_t o, const void* d, size_t n) {
  return mayWrite(p) ? __real_esp_partition_write(p, o, d, n) : ESP_ERR_NOT_ALLOWED;
}
esp_err_t __wrap_esp_partition_write_raw(const esp_partition_t* p, size_t o, const void* d, size_t n) {
  return mayWrite(p) ? __real_esp_partition_write_raw(p, o, d, n) : ESP_ERR_NOT_ALLOWED;
}
}  // extern "C"

// ===================== Logging (native USB and UART0) =====================
static void logf(const char* fmt, ...) {
  char b[220];
  va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
  Serial.println(b);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial0.println(b);
#endif
}

// ===================== PS/2 line driver =====================
enum : uint8_t { L_RX, L_INHIBIT, L_TX };
enum : int8_t  { TX_BUSY = 0, TX_OK = 1, TX_FAIL = -1 };

struct Ps2Port {
  uint8_t clk, dat;
  volatile uint8_t mode, bits, head, tail, txByte;
  volatile uint16_t shift;
  volatile int8_t txResult;
  volatile uint32_t lastUs, errors;
  uint32_t txStartUs;
  volatile uint8_t q[64];

  void begin(uint8_t c, uint8_t d);
  void attach();
  bool idle() const { return mode == L_RX && (bits == 0 || micros() - lastUs > 2000); }
  int read() {
    if (head == tail) return -1;
    uint8_t v = q[tail]; tail = (tail + 1) & 63; return v;
  }
  void startTx(uint8_t b) {
    noInterrupts();
    mode = L_INHIBIT; txByte = b; txResult = TX_BUSY; bits = 0;
    gpio_ll_set_level(&GPIO, (gpio_num_t)clk, 0);
    txStartUs = micros();
    interrupts();
  }
  void service() {
    uint32_t dt = micros() - txStartUs;
    if (mode == L_INHIBIT && dt >= 120) {
      gpio_ll_set_level(&GPIO, (gpio_num_t)dat, 0);   // request-to-send
      delayMicroseconds(5);
      bits = 0; mode = L_TX;
      gpio_ll_set_level(&GPIO, (gpio_num_t)clk, 1);   // release, device clocks
    } else if (mode == L_TX && dt > 25000) {
      noInterrupts();
      gpio_ll_set_level(&GPIO, (gpio_num_t)dat, 1);
      mode = L_RX; bits = 0; txResult = TX_FAIL;
      interrupts();
    }
  }
};

static void IRAM_ATTR ps2Isr(void* arg) {
  Ps2Port* p = (Ps2Port*)arg;
  if (p->mode == L_INHIBIT) return;
  uint32_t now = micros();
  if (p->mode == L_TX) {
    uint8_t n = ++p->bits;
    if (n <= 8)       gpio_ll_set_level(&GPIO, (gpio_num_t)p->dat, (p->txByte >> (n - 1)) & 1);
    else if (n == 9)  gpio_ll_set_level(&GPIO, (gpio_num_t)p->dat, !(__builtin_popcount(p->txByte) & 1));
    else if (n == 10) gpio_ll_set_level(&GPIO, (gpio_num_t)p->dat, 1);
    else {            // 11th clock: device ACK = DATA low
      p->txResult = gpio_ll_get_level(&GPIO, (gpio_num_t)p->dat) ? TX_FAIL : TX_OK;
      p->mode = L_RX; p->bits = 0;
    }
    p->lastUs = now;
    return;
  }
  if (p->bits && now - p->lastUs > 300) { p->bits = 0; p->errors++; }
  p->lastUs = now;
  int b = gpio_ll_get_level(&GPIO, (gpio_num_t)p->dat);
  if (p->bits == 0) {                       // start bit must be 0
    if (!b) { p->shift = 0; p->bits = 1; }
    return;
  }
  p->shift |= b << (p->bits - 1);
  if (++p->bits == 11) {
    uint8_t v = p->shift & 0xFF;
    bool parityOk = (__builtin_popcount(v) + ((p->shift >> 8) & 1)) & 1;
    if (parityOk && (p->shift & 0x200)) {
      uint8_t next = (p->head + 1) & 63;
      if (next != p->tail) { p->q[p->head] = v; p->head = next; }
    } else p->errors++;
    p->bits = 0;
  }
}

void Ps2Port::begin(uint8_t c, uint8_t d) { clk = c; dat = d; attach(); }
void Ps2Port::attach() {
  digitalWrite(clk, HIGH); digitalWrite(dat, HIGH);
  pinMode(clk, INPUT | OUTPUT_OPEN_DRAIN);   // external dividers set the level, no internal pulls
  pinMode(dat, INPUT | OUTPUT_OPEN_DRAIN);
  digitalWrite(clk, HIGH); digitalWrite(dat, HIGH);
  mode = L_RX; bits = 0; head = tail = 0;
  attachInterruptArg(clk, ps2Isr, this, FALLING);
}

// ===================== HID state and report queues =====================
static NimBLEHIDDevice* hid;
static NimBLECharacteristic *inKbd, *inMouse, *outKbd;
static volatile bool bleUp = false, bleChanged = false;
static volatile int ledFromHost = -1;

static uint8_t kMods = 0, kKeys[6] = {0};
static uint8_t kq[32][8]; static uint8_t kqH = 0, kqT = 0;

static void kbdQueue(const uint8_t r[8]) {
  if (!bleUp) return;
  uint8_t next = (kqH + 1) & 31;
  if (next == kqT) kqT = (kqT + 1) & 31;      // full: drop oldest, keep newest state
  memcpy(kq[kqH], r, 8); kqH = next;
}
static void kbdPublish() {
  uint8_t r[8] = {kMods, 0};
  memcpy(r + 2, kKeys, 6);
  kbdQueue(r);
}
static void kbdKey(uint8_t usage, bool down) {
  if (!usage) return;
  if (usage >= 0xE0) {
    uint8_t bit = 1 << (usage - 0xE0), old = kMods;
    kMods = down ? (kMods | bit) : (kMods & ~bit);
    if (kMods != old) kbdPublish();
    return;
  }
  for (int i = 0; i < 6; i++)
    if (kKeys[i] == usage) {
      if (!down) { kKeys[i] = 0; kbdPublish(); }
      return;                                 // typematic repeat: host does its own
    }
  if (down)
    for (int i = 0; i < 6; i++)
      if (!kKeys[i]) { kKeys[i] = usage; kbdPublish(); return; }
}
static void kbdReleaseAll() { kMods = 0; memset(kKeys, 0, 6); kbdPublish(); }

static int32_t mX = 0, mY = 0, mW = 0;
static uint8_t mBtn = 0, mBtnSent = 0;
static uint8_t bq[16]; static uint8_t bqH = 0, bqT = 0;   // button changes, so fast clicks survive

static void mouseButtons(uint8_t b) {
  if (b == mBtn) return;
  mBtn = b;
  uint8_t next = (bqH + 1) & 15;
  if (next == bqT) bqT = (bqT + 1) & 15;
  bq[bqH] = b; bqH = next;
}

static void bleFlush() {
  static uint32_t lastK = 0, lastM = 0;
  uint32_t now = millis();
  if (!bleUp) return;
  if (kqH != kqT && now - lastK >= 8) {
    lastK = now;
    if (inKbd->notify(kq[kqT], 8)) kqT = (kqT + 1) & 31;
  }
  bool btn = bqH != bqT;
  if ((btn || mX || mY || mW) && now - lastM >= 10) {
    lastM = now;
    int8_t x = constrain(mX, -127, 127), y = constrain(mY, -127, 127), w = constrain(mW, -127, 127);
    uint8_t b = btn ? bq[bqT] : mBtnSent;
    uint8_t r[4] = {b, (uint8_t)x, (uint8_t)y, (uint8_t)w};
    if (inMouse->notify(r, 4)) {
      mX -= x; mY -= y; mW -= w; mBtnSent = b;
      if (btn) bqT = (bqT + 1) & 15;
    }
  }
}

// ===================== Scan code set 2 -> HID usage =====================
static const uint8_t SET2[0x84] = {
  /*00*/ 0,0x42,0,0x3E,0x3C,0x3A,0x3B,0x45, 0,0x43,0x41,0x3F,0x3D,0x2B,0x35,0,
  /*10*/ 0,0xE2,0xE1,0x88,0xE0,0x14,0x1E,0, 0,0,0x1D,0x16,0x04,0x1A,0x1F,0,
  /*20*/ 0,0x06,0x1B,0x07,0x08,0x21,0x20,0, 0,0x2C,0x19,0x09,0x17,0x15,0x22,0,
  /*30*/ 0,0x11,0x05,0x0B,0x0A,0x1C,0x23,0, 0,0,0x10,0x0D,0x18,0x24,0x25,0,
  /*40*/ 0,0x36,0x0E,0x0C,0x12,0x27,0x26,0, 0,0x37,0x38,0x0F,0x33,0x13,0x2D,0,
  /*50*/ 0,0x87,0x34,0,0x2F,0x2E,0,0, 0x39,0xE5,0x28,0x30,0,0x31,0,0,
  /*60*/ 0,0x64,0,0,0x8A,0,0x2A,0x8B, 0,0x59,0x89,0x5C,0x5F,0,0,0,
  /*70*/ 0x62,0x63,0x5A,0x5D,0x5E,0x60,0x29,0x53, 0x44,0x57,0x5B,0x56,0x55,0x61,0x47,0,
  /*80*/ 0,0,0,0x40 };

static uint8_t set2Ext(uint8_t c) {
  switch (c) {
    case 0x11: return 0xE6; case 0x14: return 0xE4; case 0x1F: return 0xE3; case 0x27: return 0xE7;
    case 0x2F: return 0x65; case 0x37: return 0x66; case 0x4A: return 0x54; case 0x5A: return 0x58;
    case 0x69: return 0x4D; case 0x6B: return 0x50; case 0x6C: return 0x4A; case 0x70: return 0x49;
    case 0x71: return 0x4C; case 0x72: return 0x51; case 0x74: return 0x4F; case 0x75: return 0x52;
    case 0x7A: return 0x4E; case 0x7C: return 0x46; case 0x7D: return 0x4B;
    default: return 0;       // includes the fake shifts E0 12 / E0 59
  }
}

static bool kExt = false, kBrk = false;
static uint8_t kSkip = 0;

static void pausePulse() { kbdKey(0x48, true); kbdKey(0x48, false); }   // Pause has no break code

static void kbdDecode(uint8_t c) {
  if (kSkip) { if (--kSkip == 0) pausePulse(); return; }
  if (c == 0xE1) { kSkip = 7; return; }               // E1 14 77 E1 F0 14 F0 77
  if (c == 0xE0) { kExt = true; return; }
  if (c == 0xF0) { kBrk = true; return; }
  if (c == 0x00 || c == 0xFF) { kbdReleaseAll(); kExt = kBrk = false; return; }  // overrun
  bool ext = kExt, brk = kBrk;
  kExt = kBrk = false;
  if (ext && c == 0x7E) { if (!brk) pausePulse(); return; }   // Ctrl+Pause
  if (!ext && c == 0x84) { kbdKey(0x46, !brk); return; }      // Alt+PrintScreen
  uint8_t u = ext ? set2Ext(c) : (c < sizeof(SET2) ? SET2[c] : 0);
  kbdKey(u, !brk);
}

// ===================== Non-blocking device engine =====================
struct Op { uint8_t tx, nresp; uint16_t ms; };
enum : uint8_t { D_ABSENT, D_INIT, D_READY };

static const Op MOUSE_INIT[] = {
  {0xFF,2,1500},                                        // reset -> AA 00
  {0xF3,0,0},{200,0,0},{0xF3,0,0},{100,0,0},{0xF3,0,0},{80,0,0},
  {0xF2,1,100},                                         // id: 3 = wheel, 0 = 3-byte
  {0xF3,0,0},{100,0,0},{0xF4,0,0} };
static Op KBD_INIT[] = {
  {0xFF,1,1500},{0xF0,0,0},{0x02,0,0},{0xED,0,0},{0x00,0,0},{0xF4,0,0} };
static Op KBD_LED[]   = { {0xED,0,0},{0x00,0,0} };
static Op KBD_PROBE[] = { {0xEE,0,0} };
static const Op MOUSE_PROBE[] = { {0xF2,1,100} };

struct Device {
  Ps2Port port;
  const char* name;
  bool mouse;
  uint8_t state;
  const Op* script; uint8_t len, idx, got, resp[2], retries, phase;  // phase: 0 send,1 wire,2 ack,3 resp
  uint32_t t, retryAt, lowSince;
  bool probing, unplugged;
  uint8_t fails;
  uint8_t id, pkt[4], plen, hotplug; uint32_t lastByte;

  bool busy() const { return script != nullptr; }

  void run(const Op* s, uint8_t n) { script = s; len = n; idx = 0; retries = 0; phase = 0; got = 0; }

  void startInit() {
    state = D_INIT; probing = false; plen = 0; hotplug = 0; id = 0;
    port.head = port.tail;
    if (mouse) run(MOUSE_INIT, sizeof(MOUSE_INIT) / sizeof(Op));
    else       run(KBD_INIT, sizeof(KBD_INIT) / sizeof(Op));
  }

  void gone(const char* why) {
    script = nullptr; state = D_ABSENT;
    retryAt = millis() + (fails > 4 ? 30000 : 3000);   // back off if it never accepts commands
    if (mouse) { mouseButtons(0); mX = mY = mW = 0; plen = 0; }
    else       { kbdReleaseAll(); kExt = kBrk = false; kSkip = 0; }
    if (why) logf("[%s] %s (retrying)", name, why);
  }

  void fail(const char* why) {
    if (probing) {
      script = nullptr; probing = false;
      logf("[test] %s did NOT answer a command: %s", name, why);
      return;
    }
    if (fails < 10) fails++;
    static uint32_t lastMsg[2];
    bool say = millis() - lastMsg[mouse] > 15000;
    if (say) lastMsg[mouse] = millis();
    gone(say ? why : nullptr);
  }

  void done() {
    bool wasInit = state == D_INIT && !probing;
    script = nullptr;
    if (probing) { probing = false; logf("[test] %s answered: host->device path works", name); return; }
    if (wasInit) {
      state = D_READY; fails = 0;
      if (mouse) logf("[mouse] ready, id=%u (%s)", id, id == 3 ? "wheel" : "3-byte");
      else       logf("[keyboard] ready");
    }
  }

  void advance() {
    retries = 0; got = 0; phase = 0;
    if (++idx >= len) done();
  }

  void idleByte(uint8_t c) {
    if (!mouse) {
      if (c == 0xAA && state != D_INIT && !kExt && !kBrk) { logf("[keyboard] re-plugged"); kbdReleaseAll(); startInit(); return; }
      kbdDecode(c);              // works even if the keyboard never accepted a command
      return;
    }
    if (state != D_READY) return;
    uint32_t now = millis();
    if (plen && now - lastByte > 30) plen = 0;
    lastByte = now;
    if (plen == 0 && c == 0xAA) hotplug = 1;
    else if (hotplug == 1 && c == 0x00) hotplug = 2;    // AA 00 then silence = new mouse
    else hotplug = 0;
    if (plen == 0 && !(c & 0x08)) return;               // resync
    pkt[plen++] = c;
    if (plen < (id == 3 ? 4 : 3)) return;
    plen = 0;
    uint8_t s = pkt[0];
    if (!(s & 0xC0)) {
      mX += (int)pkt[1] - ((s & 0x10) ? 256 : 0);
      mY -= (int)pkt[2] - ((s & 0x20) ? 256 : 0);
    }
    if (id == 3) mW -= (int8_t)pkt[3];
    mouseButtons(s & 0x07);
  }

  void scriptByte(uint8_t c) {
    const Op& op = script[idx];
    if (phase == 2) {
      if (c == 0xFA || (op.tx == 0xEE && c == 0xEE)) {
        if (op.nresp) { phase = 3; t = millis(); } else advance();
      } else if (c == 0xFE) {
        if (++retries > 3) fail("kept asking to resend"); else phase = 0;
      } else if (!mouse) kbdDecode(c);
    } else if (phase == 3) {
      if (got < 2) resp[got] = c;
      if (++got >= op.nresp) {
        if (op.tx == 0xFF && resp[0] != 0xAA) { fail("self-test failed"); return; }
        if (op.tx == 0xF2) id = resp[0];
        advance();
      }
    } else idleByte(c);
  }

  void service() {
    port.service();
    uint32_t now = millis();

    // Unplugged = the divider's lower resistor holds both lines low.
    if (port.mode == L_RX && !digitalRead(port.clk) && !digitalRead(port.dat)) {
      if (!lowSince) lowSince = now;
      else if (now - lowSince > 500 && !unplugged) {
        unplugged = true; fails = 0;
        gone(state != D_ABSENT ? "unplugged" : nullptr);
      }
    } else if (port.mode == L_RX) { lowSince = 0; unplugged = false; }

    if (script && phase == 0 && port.idle() && port.head == port.tail) {
      port.startTx(script[idx].tx); phase = 1; t = now;
    } else if (script && phase == 1) {
      if (port.txResult == TX_OK) { phase = 2; t = now; }
      else if (port.txResult == TX_FAIL) fail("no clock/ACK from device");
    }

    for (int c; port.mode == L_RX && (c = port.read()) >= 0;) {
      if (script) scriptByte(c); else idleByte(c);
    }

    if (script && phase == 2 && millis() - t > 100) fail("no ACK byte");
    if (script && phase == 3 && millis() - t > script[idx].ms) fail("no response");

    if (hotplug == 2 && millis() - lastByte > 100 && !script) { logf("[mouse] re-plugged"); startInit(); }

    if (state == D_ABSENT && !script && (int32_t)(now - retryAt) >= 0) {
      retryAt = now + 3000;
      if (digitalRead(port.clk) && port.idle()) startInit();
    }
  }
};

static Device kbd, mouse;

// ===================== BLE =====================
static const uint8_t REPORT_MAP[] = {
  // Keyboard, report ID 1
  0x05,0x01, 0x09,0x06, 0xA1,0x01, 0x85,0x01,
  0x05,0x07, 0x19,0xE0, 0x29,0xE7, 0x15,0x00, 0x25,0x01, 0x75,0x01, 0x95,0x08, 0x81,0x02,
  0x95,0x01, 0x75,0x08, 0x81,0x01,
  0x95,0x05, 0x75,0x01, 0x05,0x08, 0x19,0x01, 0x29,0x05, 0x91,0x02,
  0x95,0x01, 0x75,0x03, 0x91,0x01,
  0x95,0x06, 0x75,0x08, 0x15,0x00, 0x26,0x91,0x00, 0x05,0x07, 0x19,0x00, 0x29,0x91, 0x81,0x00,
  0xC0,
  // Mouse, report ID 2
  0x05,0x01, 0x09,0x02, 0xA1,0x01, 0x85,0x02, 0x09,0x01, 0xA1,0x00,
  0x05,0x09, 0x19,0x01, 0x29,0x03, 0x15,0x00, 0x25,0x01, 0x95,0x03, 0x75,0x01, 0x81,0x02,
  0x95,0x01, 0x75,0x05, 0x81,0x01,
  0x05,0x01, 0x09,0x30, 0x09,0x31, 0x09,0x38, 0x15,0x81, 0x25,0x7F, 0x75,0x08, 0x95,0x03, 0x81,0x06,
  0xC0, 0xC0 };

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    s->updateConnParams(info.getConnHandle(), 6, 12, 0, 300);
    bleUp = true; bleChanged = true;
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    bleUp = false; bleChanged = true;
    NimBLEDevice::startAdvertising();
  }
} serverCb;

class LedCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size()) ledFromHost = v[0];
  }
} ledCb;

static void bleBegin() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  // Static random address unique to this project (top two bits = 11).
  uint8_t addr[6] = { mac[5], mac[4], mac[3], (uint8_t)(mac[2] ^ 0x50), (uint8_t)(mac[1] ^ 0x52),
                      (uint8_t)(0xC0 | ((mac[0] ^ 0x32) & 0x3F)) };
  char name[24];
  snprintf(name, sizeof(name), "PS2 Bridge %02X%02X", mac[4], mac[5]);

  NimBLEDevice::init(name);
  if (!NimBLEDevice::setOwnAddr(addr) || !NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_RANDOM))
    logf("[ble] WARNING: could not set static random address");
  NimBLEDevice::setSecurityAuth(true, false, true);           // bond, no MITM, secure connections
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(&serverCb, false);
  hid = new NimBLEHIDDevice(server);
  inKbd   = hid->getInputReport(1);
  outKbd  = hid->getOutputReport(1);
  inMouse = hid->getInputReport(2);
  outKbd->setCallbacks(&ledCb);
  hid->setManufacturer("DIY");
  hid->setPnp(0x02, 0x303A, 0x5052, 0x0100);
  hid->setHidInfo(0x00, 0x01);
  hid->setReportMap((uint8_t*)REPORT_MAP, sizeof(REPORT_MAP));
  hid->setBatteryLevel(100);
  server->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setAppearance(0x03C0);                                 // generic HID
  adv->addServiceUUID(hid->getHidService()->getUUID());
  adv->enableScanResponse(true);
  adv->setName(name);
  adv->start();
  logf("[ble] advertising as \"%s\"", name);
}

// ===================== Console commands =====================
static void gotoMenu() {
  const esp_partition_t* p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "boot-menu");
  esp_err_t e = p ? esp_ota_set_boot_partition(p) : ESP_ERR_NOT_FOUND;
  if (e != ESP_OK) { logf("[menu] failed: %s", esp_err_to_name(e)); return; }
  logf("[menu] rebooting to boot-menu");
  delay(200);
  ESP.restart();
}

static void measurePin(const char* what, int pin) {
  uint32_t mn = 9999, mx = 0, sum = 0;
  for (int i = 0; i < 200; i++) {
    uint32_t v = analogReadMilliVolts(pin);
    mn = min(mn, v); mx = max(mx, v); sum += v;
    delayMicroseconds(50);
  }
  const char* verdict = mx < 800  ? "no device / no 5 V" :
                        mx < 2300 ? "TOO LOW, logic high unreliable" :
                        mx < 2500 ? "marginal" :
                        mx > 3150 ? "at ADC limit: confirm <=3.6 V with a meter" : "OK";
  logf("[test] %-9s GPIO%d max=%lumV avg=%lumV min=%lumV  %s", what, pin,
       (unsigned long)mx, (unsigned long)(sum / 200), (unsigned long)mn, verdict);
}

static Device* const ALL_DEVS[] = {&kbd, &mouse};
static void dividerTest() {
  detachInterrupt(PIN_M_CLK); detachInterrupt(PIN_K_CLK);
  logf("[test] leave keyboard and mouse untouched");
  measurePin("mouse DAT", PIN_M_DATA); measurePin("mouse CLK", PIN_M_CLK);
  measurePin("kbd DAT", PIN_K_DATA);   measurePin("kbd CLK", PIN_K_CLK);
  kbd.port.attach(); mouse.port.attach();
  for (Device* d : ALL_DEVS) {
    d->script = nullptr;
    if (d->state == D_INIT) { d->state = D_ABSENT; d->retryAt = millis() + 3000; }
  }
  kbd.probing = true;   kbd.run(KBD_PROBE, 1);
  mouse.probing = true; mouse.run(MOUSE_PROBE, 1);
}

static void command(const char* c) {
  if (!strcmp(c, "test")) dividerTest();
  else if (!strcmp(c, "status")) {
    const char* s[] = {"absent", "initialising", "ready"};
    logf("kbd=%s err=%lu | mouse=%s id=%u err=%lu | ble=%s bonds=%d | NVS=%s",
         s[kbd.state], (unsigned long)kbd.port.errors, s[mouse.state], mouse.id,
         (unsigned long)mouse.port.errors, bleUp ? "connected" : "advertising",
         NimBLEDevice::getNumBonds(), PS2_NVS);
  }
  else if (!strcmp(c, "reinit")) { kbd.startInit(); mouse.startInit(); }
  else if (!strcmp(c, "forget")) { NimBLEDevice::deleteAllBonds(); logf("[ble] bonds cleared (nvs_ps2 only)"); }
  else if (!strcmp(c, "menu")) gotoMenu();
  else logf("commands: test, status, reinit, forget, menu");
}

static void console(Stream& s, char* buf, uint8_t& n) {
  while (s.available()) {
    char c = s.read();
    if (c == '\r' || c == '\n') { if (n) { buf[n] = 0; command(buf); n = 0; } }
    else if (n < 15) buf[n++] = c;
  }
}

// ===================== setup / loop =====================
void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
  Serial0.begin(115200);
#endif
  delay(300);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  logf("\nPS/2 -> BLE bridge. Type 'help'.");

  if (!__real_esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, PS2_NVS)) {
    while (true) {
      logf("FATAL: no nvs_ps2 partition. Flash partitions_new.bin at 0x8000.");
      if (digitalRead(PIN_BOOT) == LOW) gotoMenu();
      delay(2000);
    }
  }

  kbd.name = "keyboard"; kbd.mouse = false;
  mouse.name = "mouse";  mouse.mouse = true;
  kbd.port.begin(PIN_K_CLK, PIN_K_DATA);
  mouse.port.begin(PIN_M_CLK, PIN_M_DATA);
  kbd.retryAt = mouse.retryAt = millis() + 800;   // let devices finish power-on self-test

  bleBegin();
}

void loop() {
  kbd.service();
  mouse.service();

  if (bleChanged) {
    bleChanged = false;
    kqH = kqT = 0; bqH = bqT = 0; mX = mY = mW = 0; mBtnSent = 0;
    logf("[ble] %s", bleUp ? "connected" : "disconnected");
  }

  if (ledFromHost >= 0 && kbd.state == D_READY && !kbd.busy()) {
    int h = ledFromHost; ledFromHost = -1;
    // HID: Num, Caps, Scroll  ->  PS/2: Scroll, Num, Caps
    uint8_t v = ((h & 4) ? 1 : 0) | ((h & 1) ? 2 : 0) | ((h & 2) ? 4 : 0);
    KBD_LED[1].tx = v; KBD_INIT[4].tx = v;
    kbd.run(KBD_LED, 2);
  }

  bleFlush();

  static char b1[16]; static uint8_t n1 = 0;
  console(Serial, b1, n1);
#if ARDUINO_USB_CDC_ON_BOOT
  static char b2[16]; static uint8_t n2 = 0;
  console(Serial0, b2, n2);
#endif

  static uint32_t bootDown = 0;
  if (digitalRead(PIN_BOOT) == LOW) {
    if (!bootDown) bootDown = millis();
    else if (millis() - bootDown > 3000) { bootDown = 0; gotoMenu(); }
  } else bootDown = 0;

  delay(1);   // PS/2 bits are captured by interrupts, so a 1 ms tick is enough
}
