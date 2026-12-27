/*
 * NODOv1 - Erko-Electronics
  * In-vehicle CAN bus listener + relay triggering by a learned frame.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Eryk Kozina, Erko-Electronics <office@erkoelectronics.com>
 * https://github.com/erkoelectronics/NODO
 *
 * This program is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version. It is distributed WITHOUT ANY WARRANTY; see the LICENSE file.
 *
  * Hardware: ESP32-S3 + MCP2518FD (SPI) + OLED SSD1306 (I2C) + 3 buttons + 2 relays
  *           + QWIIC connector (separate I2C bus, Wire1: SCL = IO2, SDA = IO3)
  * Libs:     Longan_CANFD, Adafruit SSD1306 / GFX
 *
  * Architecture:
  *   - canTask (core 0): the only one talking to the MCP2518FD. Drains the FIFO, maintains
  *     the ID table, evaluates triggers and drives the relays. Independent of the display.
  *   - loop()  (core 1): buttons, menu, OLED, LED, fuel logs.
  *   - Shared data is protected by canMux (short critical sections).
 */

#include <Arduino.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <SPI.h>
#include <mcp2518fd_can.h>
#include "mcp2518fd_can_dfs.h"

/* ===================== CONFIGURATION ===================== */
// Firmware version - Semantic Versioning (MAJOR.MINOR.PATCH):
//   MAJOR - incompatible changes (e.g. stored settings layout, serial protocol)
//   MINOR - new backward-compatible features
//   PATCH - backward-compatible bug fixes
#define FW_VERSION_MAJOR  0
#define FW_VERSION_MINOR  1
#define FW_VERSION_PATCH  0
#define FW_STR_(x)        #x
#define FW_STR(x)         FW_STR_(x)
#define FW_VERSION        FW_STR(FW_VERSION_MAJOR) "." FW_STR(FW_VERSION_MINOR) "." FW_STR(FW_VERSION_PATCH)

#define CAN_CLOCK         MCP2518FD_40MHz
// Default bus settings (can also be changed in menu Settings > CAN):
// CAN_RATE_DEFAULT - index into the CAN_RATES table (3 = 500 kbit/s)
// CAN_ACK_DEFAULT  - 0 = listen-only: the chip does NOT acknowledge frames (ACK) and sends
//                    no error frames, it is invisible to the car. Note: in this mode the chip
//                    also reports no errors, so with a wrong bitrate it simply stays silent.
//                    1 = normal (with ACK), how the original code worked.
#define CAN_RATE_DEFAULT  3
#define CAN_ACK_DEFAULT   0
// 1 = print every frame to Serial. Diagnostics only - slows down reception.
#define CAN_SERIAL_DUMP   0

// Fuel level decoding. FUEL_CAN_ID = 0 -> no decoding, logs disabled.
// For 29-bit IDs add CAN_EXT_FLAG. Percent = byte * FUEL_SCALE.
#ifndef FUEL_CAN_ID
#define FUEL_CAN_ID       0
#endif
#ifndef FUEL_BYTE
#define FUEL_BYTE         0
#endif
#ifndef FUEL_SCALE
#define FUEL_SCALE        (100.0f / 255.0f)
#endif

#define LEARN_HOLD_MS     3000UL    // holding OK = enter learn mode
#define SCREENSAVER_MS    60000UL
#define SPLASH_MS         2000UL
#define FUEL_LOG_MS       60000UL
#define FUEL_STALE_MS     10000UL   // no fuel frame for longer = no data (e.g. ignition off)
#define FUEL_SETTLE_MS    10000UL   // after wake-up wait until the fuel reading settles
#define FUEL_SAVE_MS      60000UL   // save fuel level to NVS at most this often...
#define FUEL_SAVE_DELTA   1.5f      // ...and only if it changed by at least this much
#define BUS_SILENCE_MS    30000UL   // CAN silence = parked; in Anti-theft mode engages the immobilizer
#define DEBOUNCE_MS       25UL
#define DRAW_PERIOD_MS    100UL
#define CAN_RX_BATCH      200       // max frames per CAN task pass

/* ===================== PINS ===================== */
#define CAN_CS      10
#define CAN_INT     14
#define CAN_STANDBY 4
#define CAN_SCK     12
#define CAN_MISO    13
#define CAN_MOSI    11

#define BTN_LEFT   15
#define BTN_OK     16
#define BTN_RIGHT  17

#define LED_R 37
#define LED_G 36
#define LED_B 35

#define RELAY1 5
#define RELAY2 6

// QWIIC connector (SparkFun Qwiic / Adafruit STEMMA QT compatible, 3.3 V logic).
// Separate I2C bus (Wire1), so external modules cannot disturb the OLED bus (Wire).
// Note: IO3 is an ESP32-S3 strapping pin (JTAG source select) - keep only
// pull-ups on it (as Qwiic modules have), never pull it low at boot.
#define QWIIC_SCL   2
#define QWIIC_SDA   3
#define QWIIC_FREQ  100000UL   // 100 kHz standard mode - safe for long Qwiic cables

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64

/* =====================================================================
  * TRIGGER ENGINE - pure logic, no hardware dependencies.
  * (The section between the markers is unit-tested on PC.)
 * ===================================================================== */
// ==== TRIGGER ENGINE BEGIN ====
#define CAN_EXT_FLAG           0x80000000UL   // bit 31 of the ID = extended frame (29-bit)
#define DOUBLECLICK_WINDOW_MS  3000UL
#define TRIGGER_CFG_VERSION    2
#define COND_TIMEOUT_MS        3000UL  // no condition frame for longer = condition not met

enum TriggerMode : uint8_t {
  TRIG_DISABLED = 0,   // trigger disabled (frame stays stored)
  TRIG_RISE,           // condition just became true
  TRIG_FALL,           // condition just became false
  TRIG_FOLLOW,         // relay on for as long as the condition holds
  TRIG_DOUBLECLICK,    // two rising edges within DOUBLECLICK_WINDOW_MS
  TRIG_MODE_COUNT
};

enum TriggerAction : uint8_t {
  ACT_ON = 0,
  ACT_OFF,
  ACT_TOGGLE,
  ACT_PULSE,
  ACT_COUNT
};

enum TriggerResult : uint8_t {
  TR_NONE = 0,
  TR_FIRE,      // execute cfg.action
  TR_SET_ON,    // FOLLOW mode: turn on
  TR_SET_OFF    // FOLLOW mode: turn off
};

// Additional trigger condition, e.g. "only in Sport mode".
// Met when (data[byteIndex] & mask) == value (or the opposite with invert).
struct TriggerCondition {
  uint8_t  enabled;    // 0 = condition disabled (trigger always works)
  uint8_t  invert;     // 1 = "only when NOT met"
  uint8_t  byteIndex;
  uint8_t  mask;       // 0 = no learned condition
  uint8_t  value;
  uint8_t  reserved[3];
  uint32_t canId;
};

// Trigger: (data[byteIndex] & mask) == value
struct TriggerConfig {
  uint8_t  version;
  uint8_t  mode;       // TriggerMode
  uint8_t  action;     // TriggerAction
  uint8_t  byteIndex;
  uint8_t  mask;       // 0 = no learned frame
  uint8_t  value;
  uint16_t pulseMs;
  uint32_t canId;      // with CAN_EXT_FLAG for 29-bit IDs
  TriggerCondition cond;
};

// Layout from the previous firmware version (v1, no condition) - to read old settings.
struct TriggerConfigV1 {
  uint8_t  version;
  uint8_t  mode;
  uint8_t  action;
  uint8_t  byteIndex;
  uint8_t  mask;
  uint8_t  value;
  uint16_t pulseMs;
  uint32_t canId;
};

struct CondState {
  bool     known;      // condition frame has been seen
  bool     match;
  uint32_t lastMs;
};

static inline void condFeed(const TriggerCondition &c, CondState &st, uint32_t canId,
                            uint8_t len, const uint8_t *data, uint32_t nowMs) {
  if (c.mask == 0 || canId != c.canId || c.byteIndex >= len) return;
  st.known = true;
  st.match = (data[c.byteIndex] & c.mask) == (c.value & c.mask);
  st.lastMs = nowMs;
}

// true = trigger may act. Missing or stale condition frame = NO (fail-safe).
static inline bool condActive(const TriggerCondition &c, const CondState &st, uint32_t nowMs) {
  if (!c.enabled || c.mask == 0) return true;
  if (!st.known || (uint32_t)(nowMs - st.lastMs) > COND_TIMEOUT_MS) return false;
  return c.invert ? !st.match : st.match;
}

struct TriggerState {
  bool     primed;      // frame seen since the last configuration change
  bool     prevMatch;
  uint8_t  clickCount;
  uint32_t clickTime;
};

static inline void triggerReset(TriggerState &st) {
  st.primed = false;
  st.prevMatch = false;
  st.clickCount = 0;
  st.clickTime = 0;
}

static inline void triggerConfigClear(TriggerConfig &cfg) {
  cfg.version   = TRIGGER_CFG_VERSION;
  cfg.mode      = TRIG_DISABLED;
  cfg.action    = ACT_TOGGLE;
  cfg.byteIndex = 0;
  cfg.mask      = 0;
  cfg.value     = 0;
  cfg.pulseMs   = 500;
  cfg.canId     = 0;
  memset(&cfg.cond, 0, sizeof(cfg.cond));
}

// Called for every received frame. The first frame after (re)configuration only
// sets the initial state - no edge is generated (exception: FOLLOW sets the state).
static TriggerResult triggerEvaluate(const TriggerConfig &cfg, TriggerState &st,
                                     uint32_t canId, uint8_t len,
                                     const uint8_t *data, uint32_t nowMs) {
  if (cfg.mode == TRIG_DISABLED || cfg.mask == 0) return TR_NONE;
  if (canId != cfg.canId) return TR_NONE;
  if (cfg.byteIndex >= len) return TR_NONE;

  const bool match = (data[cfg.byteIndex] & cfg.mask) == (cfg.value & cfg.mask);
  const bool first = !st.primed;
  const bool rise  = !first && match && !st.prevMatch;
  const bool fall  = !first && !match && st.prevMatch;
  st.primed = true;
  st.prevMatch = match;

  switch (cfg.mode) {
    case TRIG_RISE:
      return rise ? TR_FIRE : TR_NONE;
    case TRIG_FALL:
      return fall ? TR_FIRE : TR_NONE;
    case TRIG_FOLLOW:
      if (first || rise || fall) return match ? TR_SET_ON : TR_SET_OFF;
      return TR_NONE;
    case TRIG_DOUBLECLICK:
      if (!rise) return TR_NONE;
      if (st.clickCount == 1 && (uint32_t)(nowMs - st.clickTime) <= DOUBLECLICK_WINDOW_MS) {
        st.clickCount = 0;
        return TR_FIRE;
      }
      st.clickCount = 1;
      st.clickTime = nowMs;
      return TR_NONE;
    default:
      return TR_NONE;
  }
}

/* ---- Learning: wait for a change of the selected byte in the selected frame ---- */
enum LearnPhase : uint8_t { LEARN_IDLE = 0, LEARN_ARMED, LEARN_DONE };

struct LearnState {
  uint8_t  phase;
  bool     haveBaseline;
  uint8_t  byteIndex;
  uint8_t  baseline;
  uint8_t  mask;     // bits that changed
  uint8_t  value;    // new state of those bits
  uint32_t canId;
};

// baseline = idle state of the byte (what was visible in the monitor). When it is
// unknown (haveBaseline = false), the first received frame becomes the idle state.
static inline void learnArm(LearnState &ls, uint32_t canId, uint8_t byteIndex,
                            bool haveBaseline, uint8_t baseline) {
  ls.phase = LEARN_ARMED;
  ls.haveBaseline = haveBaseline;
  ls.byteIndex = byteIndex;
  ls.baseline = baseline;
  ls.mask = 0;
  ls.value = 0;
  ls.canId = canId;
}

// First frame differing from the idle state = event.
static void learnFeed(LearnState &ls, uint32_t canId, uint8_t len, const uint8_t *data) {
  if (ls.phase != LEARN_ARMED) return;
  if (canId != ls.canId || ls.byteIndex >= len) return;

  const uint8_t v = data[ls.byteIndex];
  if (!ls.haveBaseline) {
    ls.baseline = v;
    ls.haveBaseline = true;
    return;
  }
  const uint8_t diff = v ^ ls.baseline;
  if (diff != 0) {
    ls.mask  = diff;
    ls.value = v & diff;
    ls.phase = LEARN_DONE;
  }
}
/* ---- Searching for a button / state across the whole bus ----
  * 1) BASELINE: nothing is touched for a few seconds. For each ID we record the bits
  *    that change on their own (counters, checksums, continuous signals) = "noise".
  * 2) DEVICE-GUIDED WINDOWS: N times "PRESS AND HOLD" and "RELEASE" (for a state:
  *    "ON" and "OFF"), each time with a different, random length. A candidate must:
  *    - start deviating from the baseline right after the "press" prompt,
  *    - stay deviated until the end of the window (button held / state on),
  *    - return to the baseline right after "release" and stay there,
  *    - change the same bits every time.
  *    A signal that changes on its own (pulsing counters, clock bits) will not reproduce
  *    three random hold times - practically zero false positives.
  *    The same rule distinguishes a state (e.g. Sport) from a momentary switch.
  *    For a state (e.g. Sport mode) the deviation must still last at the end of the "on"
  *    window - this distinguishes a state frame from a momentary switch frame.
  * Limitations: only the first FINDER_BYTES bytes of a frame and only IDs seen during
  * baseline (a frame sent only at the moment of pressing will not be found).
 */
#define FINDER_MAX_IDS   128
#define FINDER_BYTES     8
#define FINDER_PRESSES   3

enum FinderPhase : uint8_t { FIND_IDLE = 0, FIND_BASELINE, FIND_PRESS };

struct FinderSlot {
  uint32_t id;
  uint8_t  base[FINDER_BYTES];      // baseline state (last value from the baseline phase)
  uint8_t  noise[FINDER_BYTES];     // bits changing on their own
  uint8_t  mask[FINDER_BYTES];      // bits deviated in "press" windows
  uint8_t  value[FINDER_BYTES];     // byte state at the first deviation
  uint8_t  pressHits[FINDER_BYTES]; // bitmap of "press" windows in which the byte deviated
  uint8_t  lateHits[FINDER_BYTES];  // same, but at the end of the window (state held)
  uint8_t  pattern[FINDER_BYTES];   // bits changed at the first deviation - must be
                                    // the same in every window (button yes, counter no)
  uint8_t  bad;                     // bitmap of bytes deviated in a "release" window = rejected
  bool     inBaseline;              // ID seen during the baseline phase
};

struct Finder {
  uint8_t    phase;
  uint16_t   n;
  uint8_t    window;       // window number 0..N-1
  bool       inPress;      // "press" window (true) or "release" (false)
  bool       early;        // start of a "press" window - only then may a deviation begin
  bool       late;         // end part of a "press" window
  bool       check;        // "release" window after the reaction time - a deviation disqualifies
  FinderSlot s[FINDER_MAX_IDS];
};

struct FinderResult {
  bool     found;
  uint8_t  candidates;     // how many bytes met the condition
  uint32_t canId;
  uint8_t  byteIndex;
  uint8_t  mask;
  uint8_t  value;
};

static void finderStart(Finder &f) {
  f.phase = FIND_BASELINE;
  f.n = 0;
  f.window = 0;
  f.inPress = false;
  f.early = false;
  f.late = false;
  f.check = false;
}

static void finderBeginPress(Finder &f) {
  f.phase = FIND_PRESS;
  f.window = 0;
  f.inPress = true;
  f.early = true;
  f.late = false;
  f.check = false;
  for (uint16_t i = 0; i < f.n; i++) {
    FinderSlot &sl = f.s[i];
    sl.bad = 0;
    for (uint8_t b = 0; b < FINDER_BYTES; b++) {
      sl.mask[b] = 0; sl.value[b] = 0; sl.pressHits[b] = 0; sl.lateHits[b] = 0; sl.pattern[b] = 0;
    }
  }
}

// Set by the screen based on its clock: which window is running and whether we are near its end.
static void finderSetWindow(Finder &f, uint8_t window, bool inPress, bool early, bool late, bool check) {
  f.window = window;
  f.inPress = inPress;
  f.early = early;
  f.late = late;
  f.check = check;
}

static void finderFeed(Finder &f, uint32_t id, uint8_t len, const uint8_t *data, uint32_t nowMs) {
  (void)nowMs;
  if (f.phase == FIND_IDLE) return;

  FinderSlot *sl = nullptr;
  for (uint16_t i = 0; i < f.n; i++) {
    if (f.s[i].id == id) { sl = &f.s[i]; break; }
  }
  const uint8_t nb = len < FINDER_BYTES ? len : FINDER_BYTES;

  if (!sl) {
    if (f.n >= FINDER_MAX_IDS) return;
    sl = &f.s[f.n++];
    sl->id = id;
    sl->bad = 0;
    sl->inBaseline = (f.phase == FIND_BASELINE);
    for (uint8_t b = 0; b < FINDER_BYTES; b++) {
      sl->base[b] = b < nb ? data[b] : 0;
      // bytes the frame lacks, and IDs new during the press phase -> ignored
      sl->noise[b] = (sl->inBaseline && b < nb) ? 0x00 : 0xFF;
      sl->mask[b] = sl->value[b] = sl->pressHits[b] = sl->lateHits[b] = sl->pattern[b] = 0;
    }
    return;
  }

  if (f.phase == FIND_BASELINE) {
    for (uint8_t b = 0; b < FINDER_BYTES; b++) {
      if (b < nb) {
        sl->noise[b] |= sl->base[b] ^ data[b];
        sl->base[b] = data[b];
      } else {
        sl->noise[b] = 0xFF;            // shorter frame - byte uncertain
      }
    }
    return;
  }

  // FIND_PRESS
  const uint8_t wbit = (uint8_t)(1u << f.window);
  for (uint8_t b = 0; b < nb; b++) {
    const uint8_t stable = (uint8_t)~sl->noise[b];
    if (!stable) continue;
    const uint8_t diff = (data[b] ^ sl->base[b]) & stable;
    if (!diff) continue;
    if (f.inPress) {
      if (!(sl->pressHits[b] & wbit)) {          // first deviation in this window
        if (!f.early) sl->bad |= (uint8_t)(1u << b);                      // too late after the prompt
        if (!sl->pressHits[b]) { sl->value[b] = data[b]; sl->pattern[b] = diff; }
        else if (diff != sl->pattern[b]) sl->bad |= (uint8_t)(1u << b);   // different pattern = not a button
      }
      sl->pressHits[b] |= wbit;
      if (f.late) sl->lateHits[b] |= wbit;
      sl->mask[b] |= diff;
    } else if (f.check) {
      sl->bad |= (uint8_t)(1u << b);   // change without pressing = not our button
    }
  }
}

static uint8_t popcount8(uint8_t v) { uint8_t c = 0; while (v) { c += v & 1; v >>= 1; } return c; }

// Candidate: in every "press" window it deviated right after the prompt and lasted until
// the end of the window, and in "release" windows it returned to baseline and stayed. With several:
// fewest changed bits, then the lowest ID.
static FinderResult finderEvaluate(const Finder &f) {
  FinderResult r = {false, 0, 0, 0, 0, 0};
  const uint8_t need = (uint8_t)((1u << FINDER_PRESSES) - 1);
  uint8_t bestBits = 9;
  for (uint16_t i = 0; i < f.n; i++) {
    const FinderSlot &sl = f.s[i];
    if (!sl.inBaseline) continue;
    for (uint8_t b = 0; b < FINDER_BYTES; b++) {
      if (sl.bad & (1u << b)) continue;
      if (sl.pressHits[b] != need || sl.lateHits[b] != need || !sl.mask[b]) continue;
      r.candidates++;
      const uint8_t bits = popcount8(sl.mask[b]);
      const uint32_t rawId = sl.id & 0x1FFFFFFFUL;
      if (!r.found || bits < bestBits || (bits == bestBits && rawId < (r.canId & 0x1FFFFFFFUL))) {
        r.found = true;
        bestBits = bits;
        r.canId = sl.id;
        r.byteIndex = b;
        r.mask = sl.mask[b];
        r.value = sl.value[b] & sl.mask[b];
      }
    }
  }
  return r;
}

/* ---- SLCAN (Lawicel) - USB-CAN adapter protocol (SavvyCAN, slcand, Cangaroo) ---- */
static const char HEXCH[] = "0123456789ABCDEF";

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Frame -> SLCAN text, e.g. "t1D6820401000FF000000\r" (with a 4-digit ms timestamp when ts).
// Returns the length, or 0 for frames longer than 8 B (classic SLCAN cannot describe them).
static int slcanFormat(char *out, uint32_t id, uint8_t len, const uint8_t *data,
                       bool ts, uint16_t tsMs) {
  if (len > 8) return 0;
  int n = 0;
  if (id & CAN_EXT_FLAG) {
    out[n++] = 'T';
    const uint32_t raw = id & 0x1FFFFFFFUL;
    for (int i = 7; i >= 0; i--) out[n++] = HEXCH[(raw >> (i * 4)) & 0xF];
  } else {
    out[n++] = 't';
    for (int i = 2; i >= 0; i--) out[n++] = HEXCH[(id >> (i * 4)) & 0xF];
  }
  out[n++] = HEXCH[len];
  for (uint8_t i = 0; i < len; i++) { out[n++] = HEXCH[data[i] >> 4]; out[n++] = HEXCH[data[i] & 0xF]; }
  if (ts) for (int i = 3; i >= 0; i--) out[n++] = HEXCH[(tsMs >> (i * 4)) & 0xF];
  out[n++] = '\r';
  out[n] = 0;
  return n;
}

// "t1238112233..." / "T12345678..." -> frame to transmit. false = syntax error.
static bool slcanParseTx(const char *s, uint32_t &id, uint8_t &len, uint8_t *data) {
  const bool ext = (s[0] == 'T');
  if (s[0] != 't' && s[0] != 'T') return false;
  const int idDigits = ext ? 8 : 3;
  const size_t slen = strlen(s);
  if (slen < (size_t)(idDigits + 2)) return false;
  uint32_t v = 0;
  for (int i = 1; i <= idDigits; i++) { const int h = hexVal(s[i]); if (h < 0) return false; v = (v << 4) | h; }
  const int l = hexVal(s[idDigits + 1]);
  if (l < 0 || l > 8) return false;
  if (slen < (size_t)(idDigits + 2 + l * 2)) return false;   // do not read past the end of the text
  for (int i = 0; i < l; i++) {
    const int hi = hexVal(s[idDigits + 2 + i * 2]), lo = hexVal(s[idDigits + 3 + i * 2]);
    if (hi < 0 || lo < 0) return false;
    data[i] = (uint8_t)((hi << 4) | lo);
  }
  if (ext) { if (v > 0x1FFFFFFFUL) return false; id = v | CAN_EXT_FLAG; }
  else     { if (v > 0x7FF) return false; id = v; }
  len = (uint8_t)l;
  return true;
}

// "S0".."S8" -> bit/s (0 = unknown)
static uint32_t slcanBitrate(char d) {
  static const uint32_t r[] = {10000, 20000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000};
  return (d >= '0' && d <= '8') ? r[d - '0'] : 0;
}

/* ---- Live data parameters: value from 1-2 frame bytes, with scale and offset ---- */
#define LIVE_SIGNALS 6

struct LiveSignal {
  char     name[8];       // empty name = unused slot
  char     unit[6];
  uint8_t  startByte;
  uint8_t  bytes;         // 1 or 2
  uint8_t  bigEndian;     // 2 bytes: 0 = low byte first (Intel), 1 = high byte first (Motorola)
  uint8_t  isSigned;
  uint8_t  decimals;
  uint8_t  reserved;
  uint32_t canId;
  float    scale;
  float    offset;
};

static bool liveDecode(const LiveSignal &sg, uint8_t len, const uint8_t *data, float &out) {
  if (sg.bytes < 1 || sg.bytes > 2 || sg.startByte + sg.bytes > len) return false;
  int32_t raw;
  if (sg.bytes == 1) {
    raw = sg.isSigned ? (int8_t)data[sg.startByte] : data[sg.startByte];
  } else {
    const uint8_t a = data[sg.startByte], b = data[sg.startByte + 1];
    const uint16_t u = sg.bigEndian ? (uint16_t)((a << 8) | b) : (uint16_t)((b << 8) | a);
    raw = sg.isSigned ? (int16_t)u : u;
  }
  out = raw * sg.scale + sg.offset;
  return true;
}

// Command: sig <1-6> <name> <id hex> <byte> <1|2> <le|be|les|bes> <scale> <offset> <unit> [decimals]
//          sig <1-6> del
// Returns the slot number (0-5), -1 = error. del=true for deletion.
static int liveParseCommand(const char *line, LiveSignal &sg, bool &del) {
  char name[16] = {0}, idTxt[16] = {0}, fmt[8] = {0}, unit[16] = {0};
  int slot = 0, startByte = 0, bytes = 0, decimals = 1;
  float scale = 1, offset = 0;
  del = false;
  char word[8] = {0};
  if (sscanf(line, "sig %d %7s", &slot, word) == 2 && strcmp(word, "del") == 0) {
    if (slot < 1 || slot > LIVE_SIGNALS) return -1;
    del = true;
    memset(&sg, 0, sizeof(sg));
    return slot - 1;
  }
  const int n = sscanf(line, "sig %d %15s %15s %d %d %7s %f %f %15s %d",
                       &slot, name, idTxt, &startByte, &bytes, fmt, &scale, &offset, unit, &decimals);
  if (n < 9 || slot < 1 || slot > LIVE_SIGNALS) return -1;
  if (bytes < 1 || bytes > 2 || startByte < 0 || startByte + bytes > 64) return -1;
  if (decimals < 0 || decimals > 3) return -1;
  char *end = nullptr;
  const unsigned long id = strtoul(idTxt, &end, 16);
  if (!end || *end || id > 0x1FFFFFFFUL) return -1;
  bool be, sgn;
  if      (strcmp(fmt, "le") == 0)  { be = false; sgn = false; }
  else if (strcmp(fmt, "be") == 0)  { be = true;  sgn = false; }
  else if (strcmp(fmt, "les") == 0) { be = false; sgn = true;  }
  else if (strcmp(fmt, "bes") == 0) { be = true;  sgn = true;  }
  else return -1;
  memset(&sg, 0, sizeof(sg));
  strncpy(sg.name, name, sizeof(sg.name) - 1);
  strncpy(sg.unit, unit, sizeof(sg.unit) - 1);
  sg.canId = (id > 0x7FF) ? (uint32_t)(id | CAN_EXT_FLAG) : (uint32_t)id;
  sg.startByte = (uint8_t)startByte;
  sg.bytes = (uint8_t)bytes;
  sg.bigEndian = be;
  sg.isSigned = sgn;
  sg.decimals = (uint8_t)decimals;
  sg.scale = scale;
  sg.offset = offset;
  return slot - 1;
}
/* ---- Anti-theft: code = N presses of the learned button ---- */
#define GUARD_CLICK_GAP_MS  1500UL   // a pause after the last press ends code entry
#define GUARD_CFG_VERSION   1
#define GUARD_MAX_CLICKS    5

struct GuardConfig {
  uint8_t  version;
  uint8_t  relay;      // starter immobilizer relay (0 = RL1, 1 = RL2)
  uint8_t  nc;         // 0 = relay ON = start allowed (NO contact), 1 = ON = blocked (NC contact)
  uint8_t  clicks;     // how many presses unlock (1..GUARD_MAX_CLICKS)
  uint8_t  fuelThr;    // fuel alarm threshold in source units (0 = alarm disabled)
  uint8_t  byteIndex;
  uint8_t  mask;       // 0 = code not learned
  uint8_t  value;
  uint32_t canId;
};

struct GuardCodeState {
  bool     primed;
  bool     prevMatch;
  uint8_t  count;      // presses in the current attempt
  uint32_t lastRise;
};

static inline void guardConfigClear(GuardConfig &g) {
  memset(&g, 0, sizeof(g));
  g.version = GUARD_CFG_VERSION;
  g.clicks  = 2;
  g.fuelThr = 10;
}

// For every frame: counts presses of the code button.
static inline void guardFeed(const GuardConfig &g, GuardCodeState &st, uint32_t canId,
                             uint8_t len, const uint8_t *data, uint32_t nowMs) {
  if (g.mask == 0 || canId != g.canId || g.byteIndex >= len) return;
  const bool match = (data[g.byteIndex] & g.mask) == (g.value & g.mask);
  const bool rise = st.primed && match && !st.prevMatch;
  st.primed = true;
  st.prevMatch = match;
  if (!rise) return;
  if (st.count && (uint32_t)(nowMs - st.lastRise) > GUARD_CLICK_GAP_MS) st.count = 0;
  if (st.count < 255) st.count++;
  st.lastRise = nowMs;
}

// Called periodically. true = a correct code was just entered: exactly g.clicks presses,
// followed by a GUARD_CLICK_GAP_MS pause. Too many or too few presses = attempt rejected.
static inline bool guardCodeService(const GuardConfig &g, GuardCodeState &st, uint32_t nowMs) {
  if (st.count == 0 || (uint32_t)(nowMs - st.lastRise) <= GUARD_CLICK_GAP_MS) return false;
  const bool ok = (st.count == g.clicks);
  st.count = 0;
  return ok;
}

/* ---- Fuel drop detector while running: window of recent samples ---- */
#define FUEL_WATCH_SAMPLES 10   // samples every FUEL_LOG_MS -> 10-minute window

struct FuelWatch {
  float   s[FUEL_WATCH_SAMPLES];
  uint8_t n;
  uint8_t head;
};

static inline void fuelWatchReset(FuelWatch &w) { w.n = 0; w.head = 0; }

// Adds a sample. Returns the drop (highest value in the window - current) when >= thr;
// 0 = no alarm. After an alarm the window restarts so that a single drop does not
// trigger an alarm on every following sample.
static inline float fuelWatchAdd(FuelWatch &w, float v, float thr) {
  float mx = v;
  for (uint8_t i = 0; i < w.n; i++) if (w.s[i] > mx) mx = w.s[i];
  w.s[w.head] = v;
  w.head = (uint8_t)((w.head + 1) % FUEL_WATCH_SAMPLES);
  if (w.n < FUEL_WATCH_SAMPLES) w.n++;
  const float drop = mx - v;
  if (thr > 0 && drop >= thr) {
    fuelWatchReset(w);
    w.s[0] = v;
    w.n = 1;
    w.head = 1;
    return drop;
  }
  return 0;
}
// ==== TRIGGER ENGINE END ====

/* ===================== OBJECTS ===================== */
Preferences prefsSettings;   // settings
Preferences prefsFuel;       // fuel session index
Preferences prefsTrig;       // learned triggers
Preferences prefsLive;       // Live data parameter definitions

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
mcp2518fd CAN(CAN_CS);

/* ===================== OPERATING MODES ===================== */
enum WorkMode : uint8_t {
  MODE_ACTIVE = 0,   // listening + triggers drive the relays
  MODE_LISTEN,       // listening only (preview, learning), relays manual only
  MODE_GUARD         // Anti-theft: starter immobilizer + fuel alarm (second relay as in Active)
};
WorkMode currentMode = MODE_ACTIVE;

/* ===================== SETTINGS ===================== */
bool rgbEnabled = true;
bool screenSaverEnabled = false;
bool bluetoothEnabled = false;   // stored flag only - BT is not implemented yet
bool canEnabled = true;

/* ===================== SHARED DATA (canMux) ===================== */
#define MAX_CAN_IDS 128
#define NUM_RELAYS  2

struct CanEntry {
  uint32_t id;
  uint32_t count;
  uint32_t lastMs;
  uint8_t  len;
  uint8_t  data[64];
};

static portMUX_TYPE canMux = portMUX_INITIALIZER_UNLOCKED;

static CanEntry canTable[MAX_CAN_IDS];
static uint16_t canIdCount = 0;
static uint32_t canRxCount = 0;

static TriggerConfig trigCfg[NUM_RELAYS];
static TriggerState  trigState[NUM_RELAYS];
static CondState     condState[NUM_RELAYS];
static bool          condWasActive[NUM_RELAYS];
static bool          triggersArmed = false;
static LearnState    learn;
static Finder        finder;     // button search (approx. 6 kB)

static const uint8_t relayPins[NUM_RELAYS] = {RELAY1, RELAY2};
static bool     relayState[NUM_RELAYS];
static bool     relayPulseActive[NUM_RELAYS];
static uint32_t relayPulseStart[NUM_RELAYS];
static uint16_t relayPulseLen[NUM_RELAYS];

static float fuelPercent = 0.0f;   // fuel level in source units (default %)
static bool  fuelValid = false;    // true only after a fuel frame has been decoded
static uint32_t fuelLastMs = 0;    // time of the last fuel frame
static uint32_t lastRxMs = 0;      // time of the last received frame (silence = parked)
static LiveSignal fuelSig;         // fuel source (copy of a Live data parameter); name[0]==0 = default

static GuardConfig    guardCfg;
static GuardCodeState guardCode;
static volatile bool  guardActive = false;   // Anti-theft mode: immobilizer relay outside of triggers

/* ===================== USB-CAN ADAPTER (SLCAN) ===================== */
// Received frames go to a buffer (canTask), and loop() sends them to the serial port.
#define SLCAN_RX_QUEUE  256
#define SLCAN_TX_QUEUE  16

struct SlcanFrame { uint32_t id; uint32_t ms; uint8_t len; uint8_t data[8]; };

static volatile bool slcanOpen = false;        // host opened the channel (O / L)
static volatile bool slcanListen = false;      // opened with L = forced listen-only
static bool          slcanTimestamps = false;
static SlcanFrame    slcanRx[SLCAN_RX_QUEUE];
static uint16_t      slcanRxHead = 0, slcanRxTail = 0;
static uint32_t      slcanRxDropped = 0;
static SlcanFrame    slcanTx[SLCAN_TX_QUEUE];
static uint8_t       slcanTxHead = 0, slcanTxTail = 0;

// Diagnostic messages on Serial - suppressed while the port acts as an adapter,
// because any extra text would corrupt the SLCAN stream.
#define LOGF(...) do { if (!slcanOpen) Serial.printf(__VA_ARGS__); } while (0)

/* ===================== CAN STATE (written by canTask) ===================== */
struct CanRate { uint32_t code; const char *name; uint32_t bps; };
static const CanRate CAN_RATES[] = {
  {CAN20_100KBPS,  "100k", 100000},
  {CAN20_125KBPS,  "125k", 125000},
  {CAN20_250KBPS,  "250k", 250000},
  {CAN20_500KBPS,  "500k", 500000},
  {CAN20_1000KBPS, "1M",   1000000},
};
static const uint8_t CAN_RATE_COUNT = sizeof(CAN_RATES) / sizeof(CAN_RATES[0]);

static volatile uint8_t canRateIdx = CAN_RATE_DEFAULT;
static volatile bool    canAck = CAN_ACK_DEFAULT;
static volatile uint8_t canChipMode = 0xFF;   // mode read from the chip (diagnostics)
static volatile uint8_t canErrFlags = 0;      // error flags from the chip (diagnostics)

// Automatic bitrate detection (always without ACK - safe for the car)
static volatile bool     canAutoRequest = false;
static volatile bool     canAutoRunning = false;
static volatile int8_t   canAutoProbe = -1;    // bitrate currently being probed
static volatile int8_t   canAutoResult = -2;   // -2 = not run, -1 = no traffic, >=0 = index
static volatile uint32_t canAutoFrames = 0;
static TaskHandle_t canTaskHandle = nullptr;
static volatile bool canReinitRequest = false;
static volatile bool canWantOn = false;
static volatile bool canRunning = false;   // chip responds and is on the bus
static volatile bool canError = false;     // no chip or bus error state
static volatile bool canOverflow = false;  // receive FIFO overflowed (frames lost)

/* ===================== RELAYS (call under canMux) ===================== */
static void relayWriteLocked(uint8_t i, bool on) {
  relayState[i] = on;
  relayPulseActive[i] = false;
  digitalWrite(relayPins[i], on ? HIGH : LOW);
}

static void relayApplyLocked(uint8_t i, TriggerResult res, const TriggerConfig &cfg, uint32_t nowMs) {
  switch (res) {
    case TR_SET_ON:  relayWriteLocked(i, true);  return;
    case TR_SET_OFF: relayWriteLocked(i, false); return;
    case TR_FIRE:    break;
    default:         return;
  }
  switch (cfg.action) {
    case ACT_ON:     relayWriteLocked(i, true);           break;
    case ACT_OFF:    relayWriteLocked(i, false);          break;
    case ACT_TOGGLE: relayWriteLocked(i, !relayState[i]); break;
    case ACT_PULSE:
      relayWriteLocked(i, true);
      relayPulseActive[i] = true;
      relayPulseStart[i]  = nowMs;
      relayPulseLen[i]    = cfg.pulseMs;
      break;
    default: break;
  }
}

static void relayServiceLocked(uint32_t nowMs) {
  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    // unsigned subtraction = immune to millis() overflow
    if (relayPulseActive[i] && (uint32_t)(nowMs - relayPulseStart[i]) >= relayPulseLen[i]) {
      relayWriteLocked(i, false);
    }
  }
}

// Called every 1 ms from canTask. For STATE mode recomputes the relay when the condition
// changes by itself (e.g. leaving Sport mode or the condition frame disappearing).
static void condServiceLocked(uint32_t nowMs) {
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    const bool active = condActive(trigCfg[r].cond, condState[r], nowMs);
    if (active == condWasActive[r]) continue;
    condWasActive[r] = active;
    if (guardActive && r == guardCfg.relay) continue;
    if (triggersArmed && trigCfg[r].mode == TRIG_FOLLOW && trigCfg[r].mask && trigState[r].primed) {
      relayWriteLocked(r, active && trigState[r].prevMatch);
    }
  }
}

static void relayToggleManual(uint8_t i) {
  portENTER_CRITICAL(&canMux);
  relayWriteLocked(i, !relayState[i]);
  portEXIT_CRITICAL(&canMux);
}

/* ===================== FRAME HANDLING (canTask) ===================== */
static void canHandleFrame(uint32_t id, uint8_t len, const uint8_t *data, uint32_t nowMs) {
  portENTER_CRITICAL(&canMux);

  canRxCount++;
  lastRxMs = nowMs;

  // ID table with the latest data
  CanEntry *e = nullptr;
  for (uint16_t i = 0; i < canIdCount; i++) {
    if (canTable[i].id == id) { e = &canTable[i]; break; }
  }
  if (!e && canIdCount < MAX_CAN_IDS) {
    e = &canTable[canIdCount++];
    e->id = id;
    e->count = 0;
  }
  if (e) {
    e->count++;
    e->lastMs = nowMs;
    e->len = len;
    memcpy(e->data, data, len);
  }

  learnFeed(learn, id, len, data);
  finderFeed(finder, id, len, data, nowMs);

  for (uint8_t r = 0; r < NUM_RELAYS; r++) condFeed(trigCfg[r].cond, condState[r], id, len, data, nowMs);
  guardFeed(guardCfg, guardCode, id, len, data, nowMs);

  if (triggersArmed) {
    for (uint8_t r = 0; r < NUM_RELAYS; r++) {
      if (guardActive && r == guardCfg.relay) continue;      // the immobilizer relay is controlled by the code only
      TriggerResult res = triggerEvaluate(trigCfg[r], trigState[r], id, len, data, nowMs);
      if (res == TR_NONE) continue;
      const bool allowed = condActive(trigCfg[r].cond, condState[r], nowMs);
      if (res == TR_FIRE && !allowed) continue;              // e.g. button outside of Sport mode
      if (res == TR_SET_ON && !allowed) res = TR_SET_OFF;    // STATE: on only while the condition is met
      relayApplyLocked(r, res, trigCfg[r], nowMs);
    }
  }

  if (slcanOpen && len <= 8) {
    const uint16_t next = (slcanRxHead + 1) % SLCAN_RX_QUEUE;
    if (next == slcanRxTail) {
      slcanRxDropped++;
    } else {
      SlcanFrame &q = slcanRx[slcanRxHead];
      q.id = id;
      q.ms = nowMs;
      q.len = len;
      memcpy(q.data, data, len);
      slcanRxHead = next;
    }
  }

  if (fuelSig.name[0]) {
    float v;
    if (id == fuelSig.canId && liveDecode(fuelSig, len, data, v)) {
      fuelPercent = v;
      fuelValid = true;
      fuelLastMs = nowMs;
    }
  }
#if FUEL_CAN_ID
  else if (id == (uint32_t)(FUEL_CAN_ID) && len > FUEL_BYTE) {
    float p = data[FUEL_BYTE] * FUEL_SCALE;
    fuelPercent = p < 0 ? 0 : (p > 100 ? 100 : p);
    fuelValid = true;
    fuelLastMs = nowMs;
  }
#endif

  portEXIT_CRITICAL(&canMux);
}

/* ===================== CONTROLLER START / STOP (canTask) ===================== */
static void canBusStart(bool on) {
  canRunning = false;

  const bool ack = canAck && !(slcanOpen && slcanListen);
  const byte mode = !on ? CAN_CONFIGURATION_MODE
                        : (ack ? CAN_NORMAL_MODE : CAN_LISTEN_ONLY_MODE);

  digitalWrite(CAN_STANDBY, on ? LOW : HIGH);   // transceiver: active / standby
  delay(5);

  CAN.setMode(mode);                 // Longan: mode must be set BEFORE begin()
  CAN.begin(CAN_RATES[canRateIdx].code, CAN_CLOCK);   // always returns OK - verified below

  // begin() verifies nothing, so we confirm by reading the mode back from the chip.
  bool ok = false;
  for (int i = 0; i < 100 && !ok; i++) {
    canChipMode = CAN.getMode();
    ok = (canChipMode == mode);
    if (!ok) delay(1);
  }

  portENTER_CRITICAL(&canMux);
  for (uint8_t r = 0; r < NUM_RELAYS; r++) triggerReset(trigState[r]);
  portEXIT_CRITICAL(&canMux);

  canOverflow = false;
  canRunning = ok && on;
  canError = on && !ok;

  if (!on)      LOGF("CAN: %s\n", ok ? "wylaczony" : "wylaczony (uklad nie odpowiada)");
  else if (ok)  LOGF("CAN: OK, %s, %s\n", CAN_RATES[canRateIdx].name, ack ? "z ACK" : "tylko nasluch");
  else          LOGF("CAN: BLAD - MCP2518FD nie odpowiada / nie wszedl w tryb pracy\n");
}

// Probes bitrates one by one in listen-only mode and picks the one at which
// the chip receives the most valid frames (CRC rejects garbage from a wrong bitrate).
static void canAutoDetect() {
  byte buf[64];
  uint32_t best = 0;
  int8_t bestIdx = -1;

  canAutoRunning = true;
  canRunning = false;
  digitalWrite(CAN_STANDBY, LOW);

  for (uint8_t i = 0; i < CAN_RATE_COUNT; i++) {
    canAutoProbe = i;
    CAN.setMode(CAN_LISTEN_ONLY_MODE);
    CAN.begin(CAN_RATES[i].code, CAN_CLOCK);

    uint32_t frames = 0;
    const uint32_t t0 = millis();
    while (millis() - t0 < 500) {
      for (int n = 0; n < CAN_RX_BATCH && CAN.checkReceive() == CAN_MSGAVAIL; n++) {
        unsigned long id; byte ext, rtr, len;
        CAN.readMsgBufID(0, &id, &ext, &rtr, &len, buf);
        frames++;
      }
      vTaskDelay(1);
    }
    LOGF("CAN auto: %s -> %lu ramek\n", CAN_RATES[i].name, (unsigned long)frames);
    if (frames > best) { best = frames; bestIdx = i; }
  }

  canAutoFrames = best;
  if (bestIdx >= 0) canRateIdx = bestIdx;
  canAutoResult = bestIdx;
  canAutoProbe = -1;
  canAutoRunning = false;
  canBusStart(canWantOn);
}

static void canTask(void *) {
  uint32_t lastHealth = 0;
  byte buf[64];

  for (;;) {
    if (canAutoRequest) {
      canAutoRequest = false;
      canAutoDetect();
    }
    if (canReinitRequest) {
      canReinitRequest = false;
      canBusStart(canWantOn);
    }

    int n = 0;
    if (canRunning) {
      // Drain the whole FIFO. Note: readMsgBufID() in this library returns OK
      // even with an empty FIFO - that is why checkReceive() always comes first.
      for (; n < CAN_RX_BATCH && CAN.checkReceive() == CAN_MSGAVAIL; n++) {
        unsigned long id = 0;
        byte ext = 0, rtr = 0, len = 0;
        CAN.readMsgBufID(0, &id, &ext, &rtr, &len, buf);
        if (rtr) continue;               // remote frame carries no data
        if (len > sizeof(buf)) len = sizeof(buf);
        if (ext) id |= CAN_EXT_FLAG;

#if CAN_SERIAL_DUMP
        Serial.printf("RX %08lX [%u]", id, len);
        for (int i = 0; i < len; i++) Serial.printf(" %02X", buf[i]);
        Serial.println();
#endif
        canHandleFrame((uint32_t)id, len, buf, millis());
      }

      const uint32_t now = millis();
      if (now - lastHealth >= 500) {
        lastHealth = now;
        const uint8_t ef = CAN.checkError();
        canErrFlags = ef;
        canChipMode = CAN.getMode();
        canError = (ef & (CAN_RX_BUS_PASSIVE_STATE | CAN_TX_BUS_PASSIVE_STATE | CAN_TX_BUS_OFF_STATE)) != 0;
        // The chip flag is latched until CAN restart. It is also set by
        // a longer flash write (NVS/LittleFS), because it stalls both cores.
        if (CAN.readRxTxStatus() & CAN_RX_FIFO_OVERFLOW_EVENT) canOverflow = true;
      }
    }

    // Transmit frames requested by the adapter (only when ACK is enabled).
    while (canRunning) {
      SlcanFrame tx;
      bool have = false;
      portENTER_CRITICAL(&canMux);
      if (slcanTxTail != slcanTxHead) { tx = slcanTx[slcanTxTail]; slcanTxTail = (slcanTxTail + 1) % SLCAN_TX_QUEUE; have = true; }
      portEXIT_CRITICAL(&canMux);
      if (!have) break;
      CAN.sendMsgBuf(tx.id & 0x1FFFFFFFUL, (tx.id & CAN_EXT_FLAG) ? 1 : 0, 0, tx.len, tx.data, false);
    }

    portENTER_CRITICAL(&canMux);
    relayServiceLocked(millis());
    condServiceLocked(millis());
    portEXIT_CRITICAL(&canMux);

    // Polling every 1 tick (1 ms) is enough: the chip FIFO holds 16 frames, and at
    // 500 kbit/s at most ~4 fit in 1 ms. Intentionally no interrupt on the INT pin.
    vTaskDelay(1);
  }
}

/* ---- Anti-theft: immobilizer state (changed only in loop) ---- */
static bool     guardUnlocked = false;
static uint32_t guardUnlockMs = 0;

// Immobilizer relay: ON when (unlocked XOR NC contact). Call under canMux.
static void guardRelayApplyLocked() {
  relayWriteLocked(guardCfg.relay, guardUnlocked != (guardCfg.nc != 0));
}

/* Sets trigger arming and enables/disables the controller per mode and settings. */
static void applyWorkMode() {
  const bool wantOn = canEnabled;
  const bool guard = currentMode == MODE_GUARD;

  portENTER_CRITICAL(&canMux);
  triggersArmed = wantOn && currentMode != MODE_LISTEN;
  for (uint8_t r = 0; r < NUM_RELAYS; r++) triggerReset(trigState[r]);
  if (guardActive && !guard) relayWriteLocked(guardCfg.relay, false);   // relay goes back to triggers
  if (guard && !guardActive) guardUnlocked = false;                     // entering the mode = locked
  guardActive = guard;
  if (guard) guardRelayApplyLocked();
  portEXIT_CRITICAL(&canMux);

  if (wantOn != canWantOn || (wantOn && !canRunning)) {
    canWantOn = wantOn;
    canReinitRequest = true;
  }
}

/* One line of CAN diagnostics ("can" command on Serial). */
static void canDiagPrint() {
  portENTER_CRITICAL(&canMux);
  const uint32_t rx = canRxCount;
  const uint16_t ids = canIdCount;
  portEXIT_CRITICAL(&canMux);
  Serial.printf("CAN: wl=%d praca=%d predkosc=%s ACK=%d trybUkladu=%u bledy=0x%02X INT=%d RX=%lu ID=%u\n",
                (int)canWantOn, (int)canRunning, CAN_RATES[canRateIdx].name, (int)canAck,
                (unsigned)canChipMode, (unsigned)canErrFlags, digitalRead(CAN_INT),
                (unsigned long)rx, (unsigned)ids);
}

/* ===================== TRIGGERS: SAVE / LOAD ===================== */
static const char *trigKey(uint8_t r) { return r == 0 ? "rl1" : "rl2"; }

static void triggerGet(uint8_t r, TriggerConfig &out) {
  portENTER_CRITICAL(&canMux);
  out = trigCfg[r];
  portEXIT_CRITICAL(&canMux);
}

static void triggerSet(uint8_t r, const TriggerConfig &cfg) {
  portENTER_CRITICAL(&canMux);
  // condition state is cleared only when the condition frame itself changes (not ON/OFF or invert)
  const TriggerCondition &oc = trigCfg[r].cond;
  const bool condChanged = oc.canId != cfg.cond.canId || oc.byteIndex != cfg.cond.byteIndex ||
                           oc.mask != cfg.cond.mask || oc.value != cfg.cond.value;
  trigCfg[r] = cfg;
  triggerReset(trigState[r]);
  if (condChanged) memset(&condState[r], 0, sizeof(condState[r]));
  condWasActive[r] = condActive(cfg.cond, condState[r], millis());
  portEXIT_CRITICAL(&canMux);
  prefsTrig.putBytes(trigKey(r), &cfg, sizeof(cfg));   // survives power-off
}

static void triggersLoad() {
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    TriggerConfig cfg;
    triggerConfigClear(cfg);
    const size_t len = prefsTrig.isKey(trigKey(r)) ? prefsTrig.getBytesLength(trigKey(r)) : 0;
    if (len == sizeof(TriggerConfig)) {
      TriggerConfig stored;
      if (prefsTrig.getBytes(trigKey(r), &stored, sizeof(stored)) == sizeof(stored) &&
          stored.version == TRIGGER_CFG_VERSION &&
          stored.mode < TRIG_MODE_COUNT && stored.action < ACT_COUNT) {
        cfg = stored;
      }
    } else if (len == sizeof(TriggerConfigV1)) {
      // settings from the previous firmware version - migrate, empty condition
      TriggerConfigV1 old;
      if (prefsTrig.getBytes(trigKey(r), &old, sizeof(old)) == sizeof(old) &&
          old.version == 1 && old.mode < TRIG_MODE_COUNT && old.action < ACT_COUNT) {
        cfg.mode = old.mode;
        cfg.action = old.action;
        cfg.byteIndex = old.byteIndex;
        cfg.mask = old.mask;
        cfg.value = old.value;
        cfg.pulseMs = old.pulseMs;
        cfg.canId = old.canId;
        prefsTrig.putBytes(trigKey(r), &cfg, sizeof(cfg));
      }
    }
    trigCfg[r] = cfg;
    triggerReset(trigState[r]);
    memset(&condState[r], 0, sizeof(condState[r]));
    condWasActive[r] = condActive(cfg.cond, condState[r], 0);
  }
}

/* ===================== ANTI-THEFT: SAVE / LOAD ===================== */
static void guardLoad() {
  GuardConfig g;
  guardConfigClear(g);
  if (prefsTrig.isKey("guard") && prefsTrig.getBytesLength("guard") == sizeof(GuardConfig)) {
    GuardConfig st;
    if (prefsTrig.getBytes("guard", &st, sizeof(st)) == sizeof(st) && st.version == GUARD_CFG_VERSION &&
        st.relay < NUM_RELAYS && st.clicks >= 1 && st.clicks <= GUARD_MAX_CLICKS) g = st;
  }
  portENTER_CRITICAL(&canMux);
  guardCfg = g;
  memset(&guardCode, 0, sizeof(guardCode));
  portEXIT_CRITICAL(&canMux);
}

static void guardSet(const GuardConfig &g) {
  portENTER_CRITICAL(&canMux);
  const bool codeChanged = g.canId != guardCfg.canId || g.byteIndex != guardCfg.byteIndex ||
                           g.mask != guardCfg.mask || g.value != guardCfg.value;
  if (guardActive && g.relay != guardCfg.relay) relayWriteLocked(guardCfg.relay, false);  // old one released
  guardCfg = g;
  if (codeChanged) memset(&guardCode, 0, sizeof(guardCode));
  if (guardActive) guardRelayApplyLocked();
  portEXIT_CRITICAL(&canMux);
  prefsTrig.putBytes("guard", &g, sizeof(g));
}

static void guardSetUnlocked(bool unlocked) {
  portENTER_CRITICAL(&canMux);
  guardUnlocked = unlocked;
  if (guardActive) guardRelayApplyLocked();
  portEXIT_CRITICAL(&canMux);
  guardUnlockMs = millis();
  LOGF("ANTYKRADZIEZ: %s\n", unlocked ? "odblokowano" : "zablokowano");
}

/* ---- Fuel source: 0 = default (FUEL_CAN_ID), 1..6 = Live data parameter ---- */
static uint8_t fuelSrc = 0;

/* ===================== FUEL LOGS ===================== */
const int MAX_SESSIONS = 50;
int sessionIndex = 0;
int browseSession = 0;

struct FuelSessionInfo {
  int  session = -1;       // which session is cached
  bool exists = false;
  bool hasData = false;
  unsigned long firstMs = 0, lastMs = 0;
  float lastFuel = 0;
};
static FuelSessionInfo fuelCache;

String getSessionFileName(int idx) {
  char buf[20];
  snprintf(buf, sizeof(buf), "/fuel_%03d.csv", idx);
  return String(buf);
}

static void createSessionFile(int idx) {
  File f = LittleFS.open(getSessionFileName(idx).c_str(), "w");
  if (f) {
    f.println("time_ms,fuel_percent");
    f.close();
  }
  fuelCache.session = -1;
}

void startNewSession() {
  sessionIndex = (sessionIndex < 0) ? 0 : (sessionIndex + 1) % MAX_SESSIONS;
  prefsFuel.putInt("last_session", sessionIndex);
  createSessionFile(sessionIndex);
}

// Single pass over the file: first and last entry. Result is cached,
// so the session screen does not read the file on every refresh.
static const FuelSessionInfo &fuelSessionInfo(int idx) {
  if (fuelCache.session == idx) return fuelCache;

  fuelCache = FuelSessionInfo();
  fuelCache.session = idx;

  String fname = getSessionFileName(idx);
  fuelCache.exists = LittleFS.exists(fname.c_str());
  if (!fuelCache.exists) return fuelCache;

  File f = LittleFS.open(fname.c_str(), "r");
  if (!f) return fuelCache;

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("time_ms")) continue;
    int comma = line.indexOf(',');
    if (comma < 0) continue;

    unsigned long t = strtoul(line.substring(0, comma).c_str(), nullptr, 10);
    if (!fuelCache.hasData) fuelCache.firstMs = t;
    fuelCache.lastMs = t;
    fuelCache.lastFuel = line.substring(comma + 1).toFloat();
    fuelCache.hasData = true;
  }
  f.close();
  return fuelCache;
}

void deleteAllFuelLogs() {
  for (int i = 0; i < MAX_SESSIONS; i++) {
    String fname = getSessionFileName(i);
    if (LittleFS.exists(fname.c_str())) LittleFS.remove(fname.c_str());
  }
  sessionIndex = 0;
  prefsFuel.putInt("last_session", sessionIndex);
  createSessionFile(sessionIndex);
}

// Export fuel logs to Serial as a single CSV file:
//   #BEGIN fuel_export.csv
//   session,time_ms,fuel_percent
//   12,60000,48.6
//   ...
//   #END fuel_export.csv rows=N
// Lines starting with '#' are markers - everything between them can be saved directly as .csv.
// onlySession < 0 = all sessions, oldest first. Returns the number of data rows.
static uint32_t fuelExportToSerial(int onlySession) {
  uint32_t rows = 0;
  Serial.println("#BEGIN fuel_export.csv");
  Serial.println("session,time_ms,fuel_percent");

  for (int k = 1; k <= MAX_SESSIONS; k++) {
    const int idx = (sessionIndex + k) % MAX_SESSIONS;   // current session comes last
    if (onlySession >= 0 && idx != onlySession) continue;

    String fname = getSessionFileName(idx);
    if (!LittleFS.exists(fname.c_str())) continue;
    File f = LittleFS.open(fname.c_str(), "r");
    if (!f) continue;

    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (line.length() == 0 || line.startsWith("time_ms")) continue;
      Serial.print(idx);
      Serial.print(",");
      Serial.println(line);
      rows++;
    }
    f.close();
  }

  Serial.print("#END fuel_export.csv rows=");
  Serial.println(rows);

  // fuel alarms (Anti-theft mode) - separate CSV file
  if (onlySession < 0 && LittleFS.exists("/alarms.csv")) {
    File f = LittleFS.open("/alarms.csv", "r");
    if (f) {
      uint32_t n = 0;
      Serial.println("#BEGIN alarms.csv");
      while (f.available()) {
        String line = f.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) continue;
        Serial.println(line);
        if (!line.startsWith("session")) n++;
      }
      f.close();
      Serial.print("#END alarms.csv rows=");
      Serial.println(n);
    }
  }
  return rows;
}

/* ---- Live data parameters (stored in NVS) ---- */
static LiveSignal liveSig[LIVE_SIGNALS];

static void liveKey(char *key, int i) { key[0] = 's'; key[1] = (char)('1' + i); key[2] = 0; }

static void liveLoad() {
  for (int i = 0; i < LIVE_SIGNALS; i++) {
    char key[3];
    liveKey(key, i);
    memset(&liveSig[i], 0, sizeof(LiveSignal));
    if (prefsLive.isKey(key) && prefsLive.getBytesLength(key) == sizeof(LiveSignal)) {
      prefsLive.getBytes(key, &liveSig[i], sizeof(LiveSignal));
      liveSig[i].name[sizeof(liveSig[i].name) - 1] = 0;
      liveSig[i].unit[sizeof(liveSig[i].unit) - 1] = 0;
    }
  }
}

// Copies the selected Live data parameter as the fuel source (canTask reads only the copy).
static void fuelSigApply() {
  LiveSignal sg;
  memset(&sg, 0, sizeof(sg));
  if (fuelSrc >= 1 && fuelSrc <= LIVE_SIGNALS) sg = liveSig[fuelSrc - 1];
  portENTER_CRITICAL(&canMux);
  fuelSig = sg;
  fuelValid = false;
  portEXIT_CRITICAL(&canMux);
}

static const char *fuelUnit() { return fuelSig.name[0] ? (fuelSig.unit[0] ? fuelSig.unit : "") : "%"; }

static void livePrint(int i) {
  const LiveSignal &sg = liveSig[i];
  if (!sg.name[0]) { Serial.printf("sig %d (pusty)\n", i + 1); return; }
  const char *fmt = sg.bigEndian ? (sg.isSigned ? "bes" : "be") : (sg.isSigned ? "les" : "le");
  Serial.printf("sig %d %s %lX %u %u %s %g %g %s %u\n", i + 1, sg.name,
                (unsigned long)(sg.canId & 0x1FFFFFFFUL), sg.startByte, sg.bytes, fmt,
                (double)sg.scale, (double)sg.offset, sg.unit[0] ? sg.unit : "-", sg.decimals);
}

/* ---- QWIIC (I2C on Wire1) ---- */
// Lists every address on the QWIIC bus that acknowledges. Address 0x3C is free
// here - the OLED sits on its own bus (Wire).
static void qwiicScan() {
  Serial.printf("QWIIC I2C (SCL IO%d, SDA IO%d, %lu kHz):\n", QWIIC_SCL, QWIIC_SDA,
                (unsigned long)(QWIIC_FREQ / 1000));
  uint8_t found = 0;
  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    Wire1.beginTransmission(addr);
    if (Wire1.endTransmission() == 0) {
      Serial.printf("  0x%02X\n", addr);
      found++;
    }
  }
  if (found) Serial.printf("Znaleziono urzadzen: %u\n", found);
  else       Serial.println("  brak urzadzen");
}

static void printHelp() {
  Serial.println("Polecenia (zakoncz Enterem):");
  Serial.println("  export  - logi paliwa jako CSV");
  Serial.println("  can     - stan CAN");
  Serial.println("  ver     - wersja firmware");
  Serial.println("  i2c     - skan magistrali QWIIC (SCL IO2, SDA IO3)");
  Serial.println("  sigs    - lista parametrow Live data");
  Serial.println("  sig <1-6> <nazwa> <id hex> <bajt> <1|2> <le|be|les|bes> <skala> <offset> <jedn> [miejsca po przecinku]");
  Serial.println("          np. sig 1 RPM 0F3 4 2 le 0.25 0 rpm 0");
  Serial.println("  sig <1-6> del - usun parametr");
  Serial.println("Paliwo: parametr Live data jako zrodlo - menu Logi > Paliwo > Zrodlo.");
  Serial.println("Przejsciowka USB-CAN: protokol SLCAN (Lawicel), np. SavvyCAN -> LAWICEL/SLCAN Serial.");
}

/* ---- SLCAN ---- */
static int8_t slcanPendingRate = -1;   // set by Sx, used on open
static int8_t slcanSavedRate = -1;     // device bitrate before opening

static int rateIndexForBps(uint32_t bps) {
  for (uint8_t i = 0; i < CAN_RATE_COUNT; i++) if (CAN_RATES[i].bps == bps) return i;
  return -1;
}

static void slcanReply(const char *txt) { Serial.print(txt); }
static void slcanOk()    { Serial.write('\r'); }
static void slcanError() { Serial.write('\a'); }

static void slcanClose() {
  if (!slcanOpen) return;
  slcanOpen = false;
  if (slcanSavedRate >= 0 && slcanSavedRate != canRateIdx) canRateIdx = slcanSavedRate;
  slcanSavedRate = -1;
  canReinitRequest = true;   // restores the device ACK and bitrate settings
}

static void slcanCommand(const char *c) {
  switch (c[0]) {
    case 'S': {
      const int idx = rateIndexForBps(slcanBitrate(c[1]));
      if (slcanOpen || idx < 0) { slcanError(); return; }
      slcanPendingRate = idx;
      slcanOk();
      return;
    }
    case 'O':
    case 'L':
      if (slcanOpen || !canWantOn) { slcanError(); return; }   // CAN disabled in the device
      portENTER_CRITICAL(&canMux);
      slcanRxHead = slcanRxTail = 0;
      slcanTxHead = slcanTxTail = 0;
      slcanRxDropped = 0;
      portEXIT_CRITICAL(&canMux);
      slcanListen = (c[0] == 'L');
      slcanSavedRate = canRateIdx;
      if (slcanPendingRate >= 0) canRateIdx = slcanPendingRate;
      slcanOpen = true;
      canReinitRequest = true;
      slcanOk();
      return;
    case 'C':
      slcanClose();
      slcanOk();
      return;
    case 'V': slcanReply("V1013\r"); return;
    case 'v': slcanReply("v1013\r"); return;
    case 'N': slcanReply("NNODO\r"); return;
    case 'F': slcanReply("F00\r"); return;
    case 'Z':
      slcanTimestamps = (c[1] == '1');
      slcanOk();
      return;
    case 'M': case 'm': case 'X': case 'W': case 'Q': case 'U':
      slcanOk();               // filters/options - accepted, they do not change operation
      return;
    case 't':
    case 'T': {
      // transmit only with ACK enabled and opened with O (not L)
      SlcanFrame f;
      if (!slcanOpen || slcanListen || !canAck || !slcanParseTx(c, f.id, f.len, f.data)) { slcanError(); return; }
      bool ok = false;
      portENTER_CRITICAL(&canMux);
      const uint8_t next = (slcanTxHead + 1) % SLCAN_TX_QUEUE;
      if (next != slcanTxTail) { slcanTx[slcanTxHead] = f; slcanTxHead = next; ok = true; }
      portEXIT_CRITICAL(&canMux);
      if (!ok) { slcanError(); return; }
      slcanReply(c[0] == 't' ? "z\r" : "Z\r");
      return;
    }
    default:
      slcanError();
      return;
  }
}

// Sends received frames to the host. Writes only as much as the port buffer can hold,
// so as not to block the menu; the rest waits in the queue (256 frames).
static void slcanService() {
  if (!slcanOpen) return;
  char line[32];
  for (int k = 0; k < 64; k++) {
    if (Serial.availableForWrite() < (int)sizeof(line)) break;
    SlcanFrame f;
    bool have = false;
    portENTER_CRITICAL(&canMux);
    if (slcanRxTail != slcanRxHead) { f = slcanRx[slcanRxTail]; slcanRxTail = (slcanRxTail + 1) % SLCAN_RX_QUEUE; have = true; }
    portEXIT_CRITICAL(&canMux);
    if (!have) break;
    const int n = slcanFormat(line, f.id, f.len, f.data, slcanTimestamps, (uint16_t)(f.ms % 60000UL));
    if (n > 0) Serial.write((const uint8_t *)line, n);
  }
}

// Serial port commands (terminated with CR or LF): text (export, can, sig...)
// and SLCAN for the USB-CAN adapter.
static void serialService() {
  static char buf[96];
  static uint8_t n = 0;

  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c != '\n' && c != '\r') {
      if (n < sizeof(buf) - 1) buf[n++] = c;
      continue;
    }
    buf[n] = 0;
    const uint8_t len = n;
    n = 0;
    if (len == 0) continue;

    if (!slcanOpen) {
      if (strcasecmp(buf, "export") == 0) { fuelExportToSerial(-1); continue; }
      if (strcasecmp(buf, "can") == 0)    { canDiagPrint(); continue; }
      if (strcasecmp(buf, "help") == 0)   { printHelp(); continue; }
      if (strcasecmp(buf, "ver") == 0)    { Serial.println("NODOv1 v" FW_VERSION); continue; }
      if (strcasecmp(buf, "i2c") == 0)    { qwiicScan(); continue; }
      if (strcasecmp(buf, "sigs") == 0)   { for (int i = 0; i < LIVE_SIGNALS; i++) livePrint(i); continue; }
      if (strncmp(buf, "sig ", 4) == 0) {
        LiveSignal sg;
        bool del;
        const int slot = liveParseCommand(buf, sg, del);
        if (slot < 0) { Serial.println("Blad skladni. Wpisz: help"); continue; }
        liveSig[slot] = sg;
        char key[3];
        liveKey(key, slot);
        if (del) prefsLive.remove(key);
        else prefsLive.putBytes(key, &sg, sizeof(sg));
        if (slot == fuelSrc - 1) fuelSigApply();   // the changed parameter is the fuel source
        livePrint(slot);
        continue;
      }
    }
    slcanCommand(buf);
  }
}

// Current fuel level. false = no fresh frame (e.g. ignition off).
static bool fuelRead(uint32_t now, float &out) {
  portENTER_CRITICAL(&canMux);
  const bool valid = fuelValid && (uint32_t)(now - fuelLastMs) <= FUEL_STALE_MS;
  out = fuelPercent;
  portEXIT_CRITICAL(&canMux);
  return valid;
}

static void fuelLogService(uint32_t now) {
  static uint32_t lastFuelLog = 0;
  if (now - lastFuelLog < FUEL_LOG_MS) return;
  lastFuelLog = now;

  float fuel;
  if (!fuelRead(now, fuel)) return;   // without a fresh frame we do not save stale values

  File f = LittleFS.open(getSessionFileName(sessionIndex).c_str(), "a");
  if (f) {
    f.print(now);
    f.print(",");
    f.println(fuel, 1);
    f.close();
    if (fuelCache.session == sessionIndex) fuelCache.session = -1;
  } else {
    LOGF("Fuel log open fail\n");
  }
}

/* ===================== ANTI-THEFT: SERVICE ===================== */
enum { FUEL_ALARM_STOP = 0, FUEL_ALARM_LIVE };

struct FuelAlarm {
  bool    pending;     // waiting for confirmation on screen
  uint8_t type;        // FUEL_ALARM_STOP = lost while parked, FUEL_ALARM_LIVE = while running
  float   before, after;
};
static FuelAlarm fuelAlarm;
static FuelWatch fuelWatch;
static float     fuelRef = 0;          // last known level (in NVS, survives power-off)
static bool      fuelRefValid = false;
static float     fuelRefSaved = 0;
static uint32_t  fuelRefSavedMs = 0;

static void fuelRefSave(uint32_t now, bool force) {
  if (!fuelRefValid) return;
  const float d = fabsf(fuelRef - fuelRefSaved);
  if (force ? d < 0.05f : (d < FUEL_SAVE_DELTA || now - fuelRefSavedMs < FUEL_SAVE_MS)) return;
  prefsFuel.putFloat("ref", fuelRef);
  fuelRefSaved = fuelRef;
  fuelRefSavedMs = now;
}

static void fuelAlarmRaise(uint8_t type, float before, float after, uint32_t now) {
  fuelAlarm.pending = true;
  fuelAlarm.type = type;
  fuelAlarm.before = before;
  fuelAlarm.after = after;
  LOGF("ALARM PALIWA (%s): %.1f -> %.1f\n", type == FUEL_ALARM_STOP ? "postoj" : "praca", before, after);
  const bool fresh = !LittleFS.exists("/alarms.csv");
  File f = LittleFS.open("/alarms.csv", fresh ? "w" : "a");
  if (f) {
    if (fresh) f.println("session,time_ms,type,before,after");
    f.print(sessionIndex);
    f.print(",");
    f.print(now);
    f.print(type == FUEL_ALARM_STOP ? ",stop," : ",live,");
    f.print(before, 1);
    f.print(",");
    f.println(after, 1);
    f.close();
  }
}

// Fuel drop: (1) after parking - compared with the last known level (also after
// power-off), (2) while running - drop within a 10-minute window.
// Alarm only in Anti-theft mode; the level is always tracked.
static void fuelGuardService(uint32_t now) {
  static bool     wasValid = false;
  static bool     checked = false;
  static uint32_t validSince = 0;
  static uint32_t lastSample = 0;

  float v;
  if (!fuelRead(now, v)) {
    if (wasValid) {                 // parked: remember the last level
      fuelRefSave(now, true);
      fuelWatchReset(fuelWatch);
    }
    wasValid = false;
    checked = false;
    return;
  }
  if (!wasValid) { wasValid = true; validSince = now; }

  const float thr = (currentMode == MODE_GUARD) ? (float)guardCfg.fuelThr : 0.0f;
  if (!checked) {
    if (now - validSince < FUEL_SETTLE_MS) return;   // reading after wake-up is still settling
    checked = true;
    if (thr > 0 && fuelRefValid && fuelRef - v >= thr) fuelAlarmRaise(FUEL_ALARM_STOP, fuelRef, v, now);
    fuelWatchReset(fuelWatch);
    lastSample = now - FUEL_LOG_MS;
  }
  fuelRef = v;
  fuelRefValid = true;
  if (now - lastSample >= FUEL_LOG_MS) {
    lastSample = now;
    const float drop = fuelWatchAdd(fuelWatch, v, thr);
    if (drop > 0) fuelAlarmRaise(FUEL_ALARM_LIVE, v + drop, v, now);
  }
  fuelRefSave(now, false);
}

// The button code unlocks; CAN silence (parked) locks again.
static void guardService(uint32_t now) {
  portENTER_CRITICAL(&canMux);
  const bool codeOk = guardCodeService(guardCfg, guardCode, now);
  const uint32_t rx = lastRxMs;
  portEXIT_CRITICAL(&canMux);
  if (currentMode != MODE_GUARD) return;

  if (codeOk && !guardUnlocked) guardSetUnlocked(true);
  if (guardUnlocked) {
    const uint32_t ref = (int32_t)(rx - guardUnlockMs) > 0 ? rx : guardUnlockMs;
    if (now - ref > BUS_SILENCE_MS) guardSetUnlocked(false);
  }
}

/* ===================== LED ===================== */
enum { LED_OFF, LED_RED, LED_GREEN, LED_BLUE, LED_YELLOW, LED_WHITE, LED_CYAN };

void ledSet(uint8_t color) {
  if (!rgbEnabled) color = LED_OFF;
  digitalWrite(LED_R, (color == LED_RED || color == LED_YELLOW || color == LED_WHITE) ? HIGH : LOW);
  digitalWrite(LED_G, (color == LED_GREEN || color == LED_YELLOW || color == LED_WHITE || color == LED_CYAN) ? HIGH : LOW);
  digitalWrite(LED_B, (color == LED_BLUE || color == LED_WHITE || color == LED_CYAN) ? HIGH : LOW);
}

static int8_t finderLed = -1;   // hint color during learning (-1 = none)

void updateLedMode() {
  if (finderLed >= 0) { ledSet((uint8_t)finderLed); return; }   // hint during learning
  const uint32_t ms = millis();
  if (fuelAlarm.pending) { ledSet((ms / 200) & 1 ? LED_RED : LED_OFF); return; }   // fuel alarm
  uint8_t base = LED_GREEN;
  if (currentMode == MODE_LISTEN) base = LED_BLUE;
  else if (currentMode == MODE_GUARD)   // locked: short red blink every 2 s like an immobilizer
    base = guardUnlocked ? LED_CYAN : ((ms % 2000) < 120 ? LED_RED : LED_OFF);

  // CAN error = blinking yellow
  if (canError && ((millis() / 500) & 1)) base = LED_YELLOW;
  ledSet(base);
}

/* ===================== BUTTONS ===================== */
struct Button {
  uint8_t  pin;
  bool     stable;      // debounced state
  bool     lastRaw;
  bool     pressedEvt;  // one-shot event: pressed
  bool     longFired;
  uint32_t lastChange;
  uint32_t pressedAt;
};

static Button btnUp   = {BTN_RIGHT, false, false, false, false, 0, 0};
static Button btnDown = {BTN_LEFT,  false, false, false, false, 0, 0};
static Button btnOk   = {BTN_OK,    false, false, false, false, 0, 0};

static void buttonUpdate(Button &b, uint32_t now) {
  const bool raw = !digitalRead(b.pin);
  b.pressedEvt = false;
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastChange = now;
  }
  if (raw != b.stable && now - b.lastChange >= DEBOUNCE_MS) {
    b.stable = raw;
    if (raw) {
      b.pressedEvt = true;
      b.pressedAt = now;
      b.longFired = false;
    }
  }
}

// events of the current loop() pass
static bool evUp, evDown, evOk, evOkLong, evBack;
static bool uiWaitRelease = false;   // ignore buttons until all are released

static bool anyButtonHeld() { return btnUp.stable || btnDown.stable || btnOk.stable; }

static void readButtons(uint32_t now) {
  buttonUpdate(btnUp, now);
  buttonUpdate(btnDown, now);
  buttonUpdate(btnOk, now);

  evUp = evDown = evOk = evOkLong = evBack = false;

  if (uiWaitRelease) {
    if (!anyButtonHeld()) uiWaitRelease = false;
    return;
  }

  evUp   = btnUp.pressedEvt;
  evDown = btnDown.pressedEvt;
  evOk   = btnOk.pressedEvt;

  if (btnOk.stable && !btnOk.longFired && now - btnOk.pressedAt >= LEARN_HOLD_MS) {
    btnOk.longFired = true;
    evOkLong = true;
  }

  // LEFT + RIGHT together = back
  if (btnUp.stable && btnDown.stable) {
    evBack = true;
    evUp = evDown = false;
    uiWaitRelease = true;
  }
}

/* ===================== LANGUAGE ===================== */
// 0 = Polish, 1 = English. Texts without Polish diacritics (the OLED font lacks them).
static uint8_t uiLang = 0;
#define L(pl, en) (uiLang ? (en) : (pl))

/* ===================== MENU ===================== */
enum MenuState {
  MENU_MAIN,
  MENU_MODE,
  MENU_LOGI,
  MENU_LOGI_CAN_LIVE,
  MENU_CAN_ID_LIST,
  MENU_CAN_MONITOR,
  MENU_LEARN,
  MENU_LEARN_ASSIGN,
  MENU_FINDER,
  MENU_CONDITION,
  MENU_LIVE,
  MENU_GUARD,
  MENU_ALARM,
  MENU_LANG,
  MENU_LOGI_FUEL,
  MENU_LOGI_FUEL_SESSIONS,
  MENU_LOGI_FUEL_VIEW,
  MENU_OUTPUTS,
  MENU_TRIGGER,
  MENU_SETTINGS,
  MENU_BT_SETTINGS,
  MENU_SCREEN_SETTINGS,
  MENU_CAN_SETTINGS,
  MENU_INFO,
  MENU_RESET_CONFIRM
};

static MenuState menuState = MENU_MAIN;
static int  menuIndex = 0;
static bool drawNow = false;    // drawing allowed in this pass
static bool uiDirty = true;     // force drawing in the next pass

static int      listOffset = 0;         // ID list scrolling
static uint32_t selectedCanId = 0;      // ID in the monitor
static int      byteCursorIndex = 0;    // selected byte
static int      byteScrollOffset = 0;
static bool     learnWaitRelease = false;
static uint8_t  trigRelay = 0;          // trigger being edited
static uint8_t  finderTarget = 0;       // learning: 0 = button (Outputs), 1 = trigRelay condition, 2 = anti-theft code
static const int VISIBLE_ROWS = 5;

static int listTop = 0;   // first visible row of a scrolling list

static void gotoMenu(MenuState s, int idx = 0) {
  menuState = s;
  menuIndex = idx;
  listTop = 0;
  uiDirty = true;
}

static bool     finderNew = false;      // new learning - screen restarts the baseline countdown from zero

// The only entry point to learning (button / condition / code search).
static void finderOpen(uint8_t target) {
  portENTER_CRITICAL(&canMux);
  finderStart(finder);
  portEXIT_CRITICAL(&canMux);
  finderTarget = target;
  finderNew = true;
  LOGF("SZUKAJ: start (tlo), cel %u\n", target);
  gotoMenu(MENU_FINDER);
}

// Scrolling list: `rows` rows starting at height y. Cursor always visible.
static void drawListAt(int y, int rows, const char *const *items, int count) {
  if (menuIndex < listTop) listTop = menuIndex;
  if (menuIndex >= listTop + rows) listTop = menuIndex - rows + 1;
  if (listTop > count - rows) listTop = count > rows ? count - rows : 0;
  for (int i = 0; i < rows && listTop + i < count; i++) {
    display.setCursor(0, y + i * 8);
    display.print(listTop + i == menuIndex ? "> " : "  ");
    display.print(items[listTop + i]);
  }
}

static void menuNav(int count) {
  if (evUp && menuIndex > 0) menuIndex--;
  if (evDown && menuIndex < count - 1) menuIndex++;
}

static void beginScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
}

static void drawMenu(const char *title, const char *const *items, int count) {
  if (!drawNow) return;
  beginScreen();
  display.println(title);
  for (int i = 0; i < count; i++) {
    display.print(i == menuIndex ? "> " : "  ");
    display.println(items[i]);
  }
  display.display();
}

static void formatCanId(char *out, size_t n, uint32_t id) {
  if (id & CAN_EXT_FLAG) snprintf(out, n, "0x%08lX", (unsigned long)(id & 0x1FFFFFFFUL));
  else                   snprintf(out, n, "0x%03lX", (unsigned long)id);
}

static void drawBar(int y, int h, float percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  const int w = (int)((SCREEN_WIDTH - 20) * percent / 100.0f);
  display.drawRect(10, y, SCREEN_WIDTH - 20, h, SSD1306_WHITE);
  display.fillRect(10, y, w, h, SSD1306_WHITE);
}

/* ---- copies of CAN data for the screen ---- */
static uint16_t canCount() {
  portENTER_CRITICAL(&canMux);
  const uint16_t n = canIdCount;
  portEXIT_CRITICAL(&canMux);
  return n;
}

static bool canIdAt(uint16_t idx, uint32_t &id) {
  bool ok = false;
  portENTER_CRITICAL(&canMux);
  if (idx < canIdCount) { id = canTable[idx].id; ok = true; }
  portEXIT_CRITICAL(&canMux);
  return ok;
}

static bool canEntryById(uint32_t id, uint8_t &len, uint8_t *data) {
  bool ok = false;
  portENTER_CRITICAL(&canMux);
  for (uint16_t i = 0; i < canIdCount; i++) {
    if (canTable[i].id == id) {
      len = canTable[i].len;
      memcpy(data, canTable[i].data, len);
      ok = true;
      break;
    }
  }
  portEXIT_CRITICAL(&canMux);
  return ok;
}

static void learnCancel() {
  portENTER_CRITICAL(&canMux);
  learn.phase = LEARN_IDLE;
  portEXIT_CRITICAL(&canMux);
}

/* ---- names for the trigger menu ---- */
static const char *trigModeName(uint8_t m) {
  switch (m) {
    case TRIG_RISE:        return L("ZBOCZE +", "EDGE +");
    case TRIG_FALL:        return L("ZBOCZE -", "EDGE -");
    case TRIG_FOLLOW:      return L("STAN", "STATE");
    case TRIG_DOUBLECLICK: return L("2x KLIK", "2x CLICK");
    default:               return L("WYL", "OFF");
  }
}

static const char *trigActionName(uint8_t a) {
  switch (a) {
    case ACT_ON:    return L("WLACZ", "ON");
    case ACT_OFF:   return L("WYLACZ", "OFF");
    case ACT_PULSE: return L("IMPULS", "PULSE");
    default:        return L("PRZELACZ", "TOGGLE");
  }
}

static uint16_t nextPulseMs(uint16_t cur) {
  static const uint16_t steps[] = {100, 250, 500, 1000, 2000, 5000};
  const int n = sizeof(steps) / sizeof(steps[0]);
  for (int i = 0; i < n; i++) {
    if (steps[i] > cur) return steps[i];
  }
  return steps[0];
}

/* ===================== SCREENS ===================== */
static void screenMain() {
  const char *const items[] = {L("Tryb pracy", "Work mode"), L("Antykradziez", "Anti-theft"), L("Logi", "Logs"),
                               L("Wyjscia", "Outputs"), L("Ustawienia", "Settings")};
  menuNav(5);
  if (evOk) {
    static const MenuState target[] = {MENU_MODE, MENU_GUARD, MENU_LOGI, MENU_OUTPUTS, MENU_SETTINGS};
    // in Work mode the cursor starts on the currently selected mode
    gotoMenu(target[menuIndex], target[menuIndex] == MENU_MODE ? (int)currentMode : 0);
    return;
  }
  const char *title = currentMode != MODE_GUARD ? "MENU"
                    : guardUnlocked ? L("MENU  [ODBLOKOWANY]", "MENU  [UNLOCKED]") : L("MENU  [ZABLOKOWANY]", "MENU  [LOCKED]");
  drawMenu(title, items, 5);
}

/* ---- Anti-theft ---- */
static const char *guardMsg = nullptr;   // short message in the status line
static uint32_t    guardMsgMs = 0;

static void guardNote(const char *msg) { guardMsg = msg; guardMsgMs = millis(); uiDirty = true; }

static void guardStartLearn() { finderOpen(2); }

static uint8_t nextFuelThr(uint8_t cur) {
  static const uint8_t steps[] = {0, 5, 10, 15, 20, 30, 50};
  const int n = sizeof(steps) / sizeof(steps[0]);
  for (int i = 0; i < n; i++) if (steps[i] > cur) return steps[i];
  return steps[0];
}

static void screenGuard() {
  GuardConfig g;
  portENTER_CRITICAL(&canMux);
  g = guardCfg;
  portEXIT_CRITICAL(&canMux);
  const bool on = currentMode == MODE_GUARD;
  const int count = 7;
  menuNav(count);

  if (evBack) { gotoMenu(MENU_MAIN, 1); return; }
  if (evOk) {
    switch (menuIndex) {
      case 0:
        if (!on) {
          if (g.mask == 0) { guardNote(L("Najpierw naucz kod", "Learn the code first")); break; }
          currentMode = MODE_GUARD;
          prefsSettings.putUChar("wmode", (uint8_t)currentMode);
          applyWorkMode();
          guardNote(L("Tryb wlaczony", "Mode enabled"));
        } else {
          guardSetUnlocked(!guardUnlocked);
        }
        break;
      case 1: guardStartLearn(); return;
      case 2: g.clicks = g.clicks >= GUARD_MAX_CLICKS ? 1 : g.clicks + 1; guardSet(g); break;
      case 3: g.relay = (g.relay + 1) % NUM_RELAYS; guardSet(g); break;
      case 4: g.nc = !g.nc; guardSet(g); break;
      case 5: g.fuelThr = nextFuelThr(g.fuelThr); guardSet(g); break;
      default: gotoMenu(MENU_MAIN, 1); return;
    }
  }

  if (!drawNow) return;
  char code[24], clicks[24], relay[24], thr[24];
  if (g.mask == 0) snprintf(code, sizeof(code), "%s", L("Kod: naucz >", "Code: learn >"));
  else snprintf(code, sizeof(code), L("Kod: %lX B%u >", "Code: %lX B%u >"), (unsigned long)(g.canId & 0x1FFFFFFFUL), g.byteIndex);
  snprintf(clicks, sizeof(clicks), L("Klikniec: %u", "Clicks: %u"), g.clicks);
  snprintf(relay, sizeof(relay), L("Przekaznik: RL%u", "Relay: RL%u"), g.relay + 1);
  if (g.fuelThr == 0) snprintf(thr, sizeof(thr), "%s", L("Alarm paliwa: WYL", "Fuel alarm: OFF"));
  else snprintf(thr, sizeof(thr), L("Alarm paliwa: %u%s", "Fuel alarm: %u%s"), g.fuelThr, fuelUnit());
  const char *items[] = {
    !on ? L("Wlacz tryb", "Enable mode") : guardUnlocked ? L("Zablokuj teraz", "Lock now") : L("Odblokuj", "Unlock"),
    code, clicks, relay,
    g.nc ? L("Styk: NC", "Contact: NC") : L("Styk: NO", "Contact: NO"),
    thr,
    L("Powrot", "Back")
  };

  beginScreen();
  display.println(L("ANTYKRADZIEZ", "ANTI-THEFT"));
  if (guardMsg && millis() - guardMsgMs < 3000) display.println(guardMsg);
  else if (!on) display.println(L("Tryb: wylaczony", "Mode: off"));
  else display.println(guardUnlocked ? L("Stan: ODBLOKOWANY", "State: UNLOCKED") : L("Stan: ZABLOKOWANY", "State: LOCKED"));
  drawListAt(16, 6, items, count);
  display.display();
}

static void screenAlarm() {
  if (evOk || evBack) { fuelAlarm.pending = false; gotoMenu(MENU_MAIN); return; }
  if (!drawNow) return;
  char line[24];
  beginScreen();
  display.setTextSize(2);
  display.println(L("ALARM", "ALARM"));
  display.setTextSize(1);
  display.println(L("Ubylo paliwa!", "Fuel dropped!"));
  snprintf(line, sizeof(line), "%.1f -> %.1f %s", fuelAlarm.before, fuelAlarm.after, fuelUnit());
  display.println(line);
  display.println(fuelAlarm.type == FUEL_ALARM_STOP ? L("w czasie postoju", "while parked") : L("w ciagu 10 minut", "within 10 minutes"));
  display.println();
  display.print(L("OK = potwierdz", "OK = confirm"));
  display.display();
}

static void screenMode() {
  menuNav(4);
  if (evOk) {
    if (menuIndex == 3) { gotoMenu(MENU_MAIN); return; }
    if (menuIndex == MODE_GUARD && guardCfg.mask == 0) {
      // without a learned code the immobilizer could not be released with the in-car button
      guardNote(L("Najpierw naucz kod", "Learn the code first"));
      gotoMenu(MENU_GUARD, 1);
      return;
    }
    currentMode = (WorkMode)menuIndex;
    prefsSettings.putUChar("wmode", (uint8_t)currentMode);
    applyWorkMode();
  }
  const char *title = currentMode == MODE_ACTIVE ? L("TRYB: AKTYWNY", "MODE: ACTIVE")
                    : currentMode == MODE_LISTEN ? L("TRYB: NASLUCH", "MODE: LISTEN") : L("TRYB: ANTYKRADZIEZ", "MODE: ANTI-THEFT");
  // asterisk next to the currently active mode
  const char *items[] = {
    currentMode == MODE_ACTIVE ? L("Aktywny *", "Active *")         : L("Aktywny", "Active"),
    currentMode == MODE_LISTEN ? L("Nasluch *", "Listen *")         : L("Nasluch", "Listen"),
    currentMode == MODE_GUARD  ? L("Antykradziez *", "Anti-theft *") : L("Antykradziez", "Anti-theft"),
    L("Powrot", "Back")
  };
  drawMenu(title, items, 4);
}

static void screenLogi() {
  const char *const items[] = {L("Uczenie", "Teach"), "Live data", L("Paliwo", "Fuel"), L("Powrot", "Back")};
  menuNav(4);
  if (evOk) {
    if (menuIndex == 0) gotoMenu(MENU_LOGI_CAN_LIVE);
    else if (menuIndex == 1) gotoMenu(MENU_LIVE);
    else if (menuIndex == 2) gotoMenu(MENU_LOGI_FUEL);
    else gotoMenu(MENU_MAIN, 2);
    return;
  }
  drawMenu(L("LOGI", "LOGS"), items, 4);
}

// Vehicle parameters computed from the latest frames (definitions: "sig" command on Serial).
static void screenLive() {
  if (evOk || evUp || evDown || evBack) { gotoMenu(MENU_LOGI, 1); return; }
  if (!drawNow) return;

  beginScreen();
  display.println("LIVE DATA");
  int shown = 0;
  const uint32_t now = millis();
  for (int i = 0; i < LIVE_SIGNALS; i++) {
    const LiveSignal &sg = liveSig[i];
    if (!sg.name[0]) continue;
    shown++;

    uint8_t len = 0;
    uint8_t data[64];
    uint32_t age = UINT32_MAX;
    bool have = false;
    portENTER_CRITICAL(&canMux);
    for (uint16_t k = 0; k < canIdCount; k++) {
      if (canTable[k].id == sg.canId) {
        len = canTable[k].len;
        memcpy(data, canTable[k].data, len);
        age = now - canTable[k].lastMs;
        have = true;
        break;
      }
    }
    portEXIT_CRITICAL(&canMux);

    char val[12] = "--";
    float v;
    if (have && age <= 2000 && liveDecode(sg, len, data, v)) snprintf(val, sizeof(val), "%.*f", sg.decimals, (double)v);
    char line[24];
    snprintf(line, sizeof(line), "%-7.7s%7.7s %.5s", sg.name, val, sg.unit);
    display.println(line);
  }
  if (shown == 0) {
    display.println();
    display.println(L("Brak parametrow.", "No parameters."));
    display.println(L("Dodaj przez Serial", "Add over Serial"));
    display.println(L("poleceniem sig,", "with command sig,"));
    display.println(L("opis: help", "details: help"));
  }
  display.display();
}

static void screenCanLive() {
  if (evOk) { listOffset = 0; gotoMenu(MENU_CAN_ID_LIST); return; }
  if (evUp || evDown) { gotoMenu(MENU_LOGI); return; }
  if (!drawNow) return;

  portENTER_CRITICAL(&canMux);
  const uint32_t rx = canRxCount;
  const uint16_t ids = canIdCount;
  portEXIT_CRITICAL(&canMux);

  char line[24];
  beginScreen();
  snprintf(line, sizeof(line), "CAN %s %s%s", CAN_RATES[canRateIdx].name,
           (canAck && !(slcanOpen && slcanListen)) ? "ACK" : L("NASLUCH", "LISTEN"), slcanOpen ? " USB" : "");
  display.println(line);
  display.print("RX: ");
  display.println(rx);
  display.print("ID: ");
  display.print(ids);
  if (ids >= MAX_CAN_IDS) display.print(" (max)");
  display.println();
  display.print(L("Stan: ", "State: "));
  if (canAutoRunning)      display.println(L("WYKRYWANIE", "DETECTING"));
  else if (!canWantOn)     display.println(L("WYLACZONY", "DISABLED"));
  else if (!canRunning)    display.println(L("BRAK UKLADU", "NO CHIP"));
  else if (canError)       display.println(L("BLAD MAGISTR.", "BUS ERROR"));
  else if (canOverflow)    display.println("OK (OVF)");   // frames lost since CAN start
  else                     display.println("OK");
  // raw chip state: mode (3 = listen-only, 0 = normal, 4 = configuration),
  // error flags, INT pin level (0 = chip has frames to read)
  snprintf(line, sizeof(line), L("tryb%u bl%02X INT%d", "mode%u err%02X INT%d"), (unsigned)canChipMode, (unsigned)canErrFlags, digitalRead(CAN_INT));
  display.println(line);
  display.println(L("OK = Lista ID", "OK = ID list"));
  display.println(L("L / P = Powrot", "L / R = Back"));
  display.display();
}

static void screenCanIdList() {
  const int count = canCount();

  if (evBack) { gotoMenu(MENU_LOGI_CAN_LIVE); return; }

  if (count > 0) {
    if (menuIndex > count - 1) menuIndex = count - 1;
    menuNav(count);
    if (menuIndex < listOffset) listOffset = menuIndex;
    if (menuIndex >= listOffset + VISIBLE_ROWS) listOffset = menuIndex - VISIBLE_ROWS + 1;

    uint32_t id;
    if (evOk && canIdAt(menuIndex, id)) {
      selectedCanId = id;
      byteCursorIndex = 0;
      byteScrollOffset = 0;
      gotoMenu(MENU_CAN_MONITOR);
      return;
    }
  }

  if (!drawNow) return;
  beginScreen();
  display.print(L("LISTA CAN ID (", "CAN ID LIST ("));
  display.print(count);
  display.println(")");
  display.println(L("L+P = Powrot", "L+R = Back"));

  if (count == 0) {
    display.println();
    display.println(L("Brak ramek...", "No frames..."));
  } else {
    for (int i = 0; i < VISIBLE_ROWS; i++) {
      uint32_t id;
      if (!canIdAt(listOffset + i, id)) break;
      char txt[14];
      formatCanId(txt, sizeof(txt), id);
      display.print(listOffset + i == menuIndex ? "> " : "  ");
      display.println(txt);
    }
  }
  display.display();
}

static void screenCanMonitor() {
  uint8_t len = 0;
  uint8_t data[64];
  const bool have = canEntryById(selectedCanId, len, data);
  if (!have) len = 0;

  if (evBack) { gotoMenu(MENU_CAN_ID_LIST); listOffset = 0; return; }

  if (len > 0) {
    if (evUp && byteCursorIndex > 0) byteCursorIndex--;
    if (evDown && byteCursorIndex < len - 1) byteCursorIndex++;
    if (byteCursorIndex > len - 1) byteCursorIndex = len - 1;
    if (byteCursorIndex < byteScrollOffset) byteScrollOffset = byteCursorIndex;
    if (byteCursorIndex >= byteScrollOffset + VISIBLE_ROWS)
      byteScrollOffset = byteCursorIndex - VISIBLE_ROWS + 1;

    // holding OK = learning on the selected byte
    if (evOkLong) {
      learnWaitRelease = true;
      gotoMenu(MENU_LEARN);
      return;
    }
  } else {
    byteCursorIndex = 0;
    byteScrollOffset = 0;
  }

  if (!drawNow) return;
  char txt[14];
  formatCanId(txt, sizeof(txt), selectedCanId);

  beginScreen();
  display.print(txt);
  display.print(" L");
  display.println(len);

  if (len == 0) {
    display.setCursor(0, 20);
    display.println(L("Czekam na dane...", "Waiting for data..."));
  } else {
    const int end = min((int)len, byteScrollOffset + VISIBLE_ROWS);
    for (int i = byteScrollOffset; i < end; i++) {
      display.setCursor(0, 10 + (i - byteScrollOffset) * 9);   // below the header
      char line[32];
      char bits[9];
      for (int b = 0; b < 8; b++) bits[b] = (data[i] & (0x80 >> b)) ? '1' : '0';
      bits[8] = 0;
      snprintf(line, sizeof(line), "%sB%d: %02X %s", i == byteCursorIndex ? "> " : "  ", i, data[i], bits);
      display.print(line);
    }
  }
  display.setCursor(0, 56);
  display.print(L("OK 3s=ucz  L+P=wroc", "OK 3s=learn L+R=back"));
  display.display();
}

static void screenLearn() {
  // 1) wait until the user releases OK after holding
  if (learnWaitRelease) {
    if (!anyButtonHeld()) {
      learnWaitRelease = false;
      uint8_t len = 0;
      uint8_t data[64];
      const bool have = canEntryById(selectedCanId, len, data) && byteCursorIndex < len;
      portENTER_CRITICAL(&canMux);
      learnArm(learn, selectedCanId, (uint8_t)byteCursorIndex, have, have ? data[byteCursorIndex] : 0);
      portEXIT_CRITICAL(&canMux);
      LOGF("LEARN: start\n");
    }
  } else {
    // 2) armed: canTask catches the first byte change
    portENTER_CRITICAL(&canMux);
    const uint8_t phase = learn.phase;
    portEXIT_CRITICAL(&canMux);

    if (phase == LEARN_DONE) {
      LOGF("LEARN: wykryto zmiane\n");
      gotoMenu(MENU_LEARN_ASSIGN);
      return;
    }
    if (evUp || evDown || evOk) {   // any button = cancel
      learnCancel();
      LOGF("LEARN: anulowano\n");
      gotoMenu(MENU_CAN_MONITOR);
      return;
    }
  }

  if (!drawNow) return;
  char txt[14];
  formatCanId(txt, sizeof(txt), selectedCanId);

  beginScreen();
  display.println(L("TRYB UCZENIA", "LEARN MODE"));
  display.print(txt);
  display.print(L("  bajt ", "  byte "));
  display.println(byteCursorIndex);
  display.println();
  if (learnWaitRelease) {
    display.println(L("Pusc przycisk OK", "Release OK button"));
  } else {
    display.println(L("Wywolaj zdarzenie", "Trigger the event"));
    display.println(L("w aucie...", "in the vehicle..."));
    display.println();
    display.println(L("Przycisk = anuluj", "Button = cancel"));
  }
  display.display();
}

static bool learnFromFinder = false;   // assignment after "Find button" - Cancel returns to Outputs

static void screenLearnAssign() {
  const char *const items[] = {L("Zapisz -> RL1", "Save -> RL1"), L("Zapisz -> RL2", "Save -> RL2"),
                               L("Zapisz -> Kod", "Save -> Code"), L("Anuluj", "Cancel")};
  menuNav(4);

  portENTER_CRITICAL(&canMux);
  const LearnState ls = learn;
  portEXIT_CRITICAL(&canMux);

  if (evOk) {
    if (menuIndex < NUM_RELAYS) {
      TriggerConfig cfg;
      triggerConfigClear(cfg);
      cfg.canId     = ls.canId;
      cfg.byteIndex = ls.byteIndex;
      cfg.mask      = ls.mask;
      cfg.value     = ls.value;
      cfg.mode      = TRIG_RISE;
      cfg.action    = ACT_TOGGLE;
      triggerSet(menuIndex, cfg);
      LOGF("LEARN: zapisano RL%d ID=%08lX B%u maska=%02X wart=%02X\n",
                    menuIndex + 1, (unsigned long)cfg.canId, cfg.byteIndex, cfg.mask, cfg.value);
      trigRelay = menuIndex;
      learnCancel();
      gotoMenu(MENU_TRIGGER);     // mode and action can be chosen right away
    } else if (menuIndex == NUM_RELAYS) {   // anti-theft code
      GuardConfig g;
      portENTER_CRITICAL(&canMux);
      g = guardCfg;
      portEXIT_CRITICAL(&canMux);
      g.canId = ls.canId;
      g.byteIndex = ls.byteIndex;
      g.mask = ls.mask;
      g.value = ls.value;
      guardSet(g);
      learnCancel();
      guardNote(L("Kod zapisany", "Code saved"));
      gotoMenu(MENU_GUARD, 1);
    } else {
      learnCancel();
      if (learnFromFinder) gotoMenu(MENU_OUTPUTS, 4);
      else gotoMenu(MENU_CAN_MONITOR);
    }
    learnFromFinder = false;
    return;
  }

  if (!drawNow) return;
  char txt[14];
  formatCanId(txt, sizeof(txt), ls.canId);
  char line[24];

  beginScreen();
  display.println(learnFromFinder ? L("ZNALEZIONO PRZYCISK", "BUTTON FOUND") : L("WYKRYTO ZMIANE", "CHANGE DETECTED"));
  display.print(txt);
  display.print(" B");
  display.println(ls.byteIndex);
  snprintf(line, sizeof(line), L("maska %02X wart %02X", "mask %02X val %02X"), ls.mask, ls.value);
  display.println(line);
  // live preview - press the button before saving and check it is the right one
  {
    uint8_t len = 0;
    uint8_t data[64];
    if (canEntryById(ls.canId, len, data) && ls.byteIndex < len)
      display.println((data[ls.byteIndex] & ls.mask) == ls.value ? L("Teraz: WCISNIETY", "Now: PRESSED") : L("Teraz: puszczony", "Now: released"));
    else
      display.println(L("Teraz: brak ramki", "Now: no frame"));
  }
  for (int i = 0; i < 4; i++) {
    display.print(i == menuIndex ? "> " : "  ");
    display.println(items[i]);
  }
  display.display();
}

#define FINDER_BASELINE_MS  10000UL  // baseline learning - do not touch anything
// "Press and hold" / "release" windows have random length (see learning engine description).
#define FINDER_BTN_HOLD_MIN 2000UL
#define FINDER_BTN_HOLD_MAX 4500UL
#define FINDER_BTN_REL_MIN  2500UL
#define FINDER_BTN_REL_MAX  4500UL
#define FINDER_BTN_REACT_MS 1500UL   // reaction time after the prompt (press and release)
#define FINDER_ST_HOLD_MIN  4000UL   // same for a state (e.g. Sport mode)
#define FINDER_ST_HOLD_MAX  7000UL
#define FINDER_ST_REACT_MS  2500UL
#define FINDER_LATE_MS      700UL    // end of window: button / state must still be active

static void finderExit() {
  if (finderTarget == 1) gotoMenu(MENU_CONDITION, 0);
  else if (finderTarget == 2) gotoMenu(MENU_GUARD, 1);
  else gotoMenu(MENU_OUTPUTS, 4);
}

static uint32_t finderRandom(uint32_t lo, uint32_t hi) { return lo + esp_random() % (hi - lo + 1); }

static void screenFinder() {
  static bool failed = false;
  static uint32_t baseStart = 0;     // start of baseline learning
  static uint32_t winStart = 0;      // start of the current window
  static uint32_t winLen = 0;
  static uint8_t  win = 0;           // window number 0..N-1
  static bool     press = true;      // "press" / "release" window
  static uint8_t  lastPhase = FIND_IDLE;
  const uint32_t now = millis();
  const bool stateMode = (finderTarget == 1);
  const uint32_t react = stateMode ? FINDER_ST_REACT_MS : FINDER_BTN_REACT_MS;

  portENTER_CRITICAL(&canMux);
  const uint8_t  phase = finder.phase;
  const uint16_t ids = finder.n;
  portEXIT_CRITICAL(&canMux);

  if (finderNew || (phase == FIND_BASELINE && lastPhase != FIND_BASELINE)) {   // new learning
    finderNew = false;
    failed = false;
    baseStart = now;
  }
  lastPhase = phase;

  if (failed) {
    finderLed = -1;
    if (evOk || evUp || evDown || evBack) { failed = false; lastPhase = FIND_IDLE; finderExit(); return; }
  } else {
    if (evBack) {                               // L+R = cancel
      portENTER_CRITICAL(&canMux);
      finder.phase = FIND_IDLE;
      portEXIT_CRITICAL(&canMux);
      finderLed = -1;
      lastPhase = FIND_IDLE;
      finderExit();
      return;
    }

    if (phase == FIND_BASELINE) {
      finderLed = LED_OFF;
      if (now - baseStart >= FINDER_BASELINE_MS) {
        portENTER_CRITICAL(&canMux);
        finderBeginPress(finder);
        portEXIT_CRITICAL(&canMux);
        win = 0;
        press = true;
        winStart = now;
        winLen = stateMode ? finderRandom(FINDER_ST_HOLD_MIN, FINDER_ST_HOLD_MAX)
                           : finderRandom(FINDER_BTN_HOLD_MIN, FINDER_BTN_HOLD_MAX);
        LOGF("SZUKAJ: tlo gotowe, %u ID\n", ids);
        uiDirty = true;
      }
    } else if (phase == FIND_PRESS) {
      const uint32_t t = now - winStart;
      if (t >= winLen) {                         // end of window -> next
        if (press) {
          press = false;
          winLen = stateMode ? finderRandom(FINDER_ST_HOLD_MIN, FINDER_ST_HOLD_MAX)
                             : finderRandom(FINDER_BTN_REL_MIN, FINDER_BTN_REL_MAX);
        } else if (win + 1 < FINDER_PRESSES) {
          win++;
          press = true;
          winLen = stateMode ? finderRandom(FINDER_ST_HOLD_MIN, FINDER_ST_HOLD_MAX)
                             : finderRandom(FINDER_BTN_HOLD_MIN, FINDER_BTN_HOLD_MAX);
        } else {                                 // last "release" window passed -> result
          portENTER_CRITICAL(&canMux);
          const FinderResult r = finderEvaluate(finder);
          finder.phase = FIND_IDLE;
          portEXIT_CRITICAL(&canMux);
          finderLed = -1;
          lastPhase = FIND_IDLE;

          LOGF("SZUKAJ: kandydatow %u\n", r.candidates);
          if (r.found) {
            LOGF("SZUKAJ: ID=%08lX B%u maska=%02X wart=%02X\n",
                 (unsigned long)r.canId, r.byteIndex, r.mask, r.value);
            if (stateMode) {
              TriggerConfig cfg;
              triggerGet(trigRelay, cfg);
              cfg.cond.enabled = 1;
              cfg.cond.invert = 0;
              cfg.cond.canId = r.canId;
              cfg.cond.byteIndex = r.byteIndex;
              cfg.cond.mask = r.mask;
              cfg.cond.value = r.value;
              triggerSet(trigRelay, cfg);
              gotoMenu(MENU_CONDITION, 0);
              return;
            }
            if (finderTarget == 2) {
              GuardConfig g;
              portENTER_CRITICAL(&canMux);
              g = guardCfg;
              portEXIT_CRITICAL(&canMux);
              g.canId = r.canId;
              g.byteIndex = r.byteIndex;
              g.mask = r.mask;
              g.value = r.value;
              guardSet(g);
              guardNote(L("Kod zapisany", "Code saved"));
              gotoMenu(MENU_GUARD, 1);
              return;
            }
            portENTER_CRITICAL(&canMux);
            learn.phase = LEARN_DONE;
            learn.canId = r.canId;
            learn.byteIndex = r.byteIndex;
            learn.mask = r.mask;
            learn.value = r.value;
            portEXIT_CRITICAL(&canMux);
            learnFromFinder = true;
            gotoMenu(MENU_LEARN_ASSIGN);
            return;
          }
          failed = true;
          uiDirty = true;
        }
        if (!failed) { winStart = now; uiDirty = true; }
      }
      if (!failed) {
        const uint32_t tw = now - winStart;
        portENTER_CRITICAL(&canMux);
        finderSetWindow(finder, win, press,
                        press && tw < react,                         // deviation may start
                        press && tw + FINDER_LATE_MS >= winLen,       // must still last
                        !press && tw >= react);                       // after the release time
        portEXIT_CRITICAL(&canMux);
        finderLed = press ? LED_WHITE : LED_OFF;
      }
    }
  }

  if (!drawNow) return;
  beginScreen();
  display.println(stateMode ? L("NAUKA WARUNKU", "LEARN CONDITION")
                  : finderTarget == 2 ? L("NAUKA KODU", "LEARN CODE") : L("SZUKAJ PRZYCISKU", "FIND BUTTON"));
  if (failed) {
    display.println();
    display.println(L("Nie znaleziono.", "Not found."));
    display.println(L("Powtorz i trzymaj", "Repeat and hold"));
    display.println(stateMode ? L("stan az do WYLACZ.", "state until TURN OFF") : L("przycisk az do PUSC.", "button until RELEASE"));
    display.println();
    display.println();
    display.print(L("OK = powrot", "OK = back"));
  } else if (!canRunning) {
    display.println();
    display.println(L("CAN nie pracuje!", "CAN not running!"));
    display.println(L("Ustawienia > CAN", "Settings > CAN"));
    display.println();
    display.print(L("L+P = anuluj", "L+R = cancel"));
  } else if (phase == FIND_BASELINE) {
    const uint32_t el = now - baseStart;
    const uint32_t left = el >= FINDER_BASELINE_MS ? 0 : (FINDER_BASELINE_MS - el + 999) / 1000;
    display.println();
    display.println(L("Niczego nie ruszaj.", "Don't touch anything"));
    display.print(L("Ucze sie tla... ", "Learning idle... "));
    display.println(left);
    display.print("ID: ");
    display.println(ids);
    display.println();
    display.print(L("L+P = anuluj", "L+R = cancel"));
  } else {
    display.print(L("Krok ", "Step "));
    display.print(win + 1);
    display.print("/");
    display.println(FINDER_PRESSES);
    display.setTextSize(2);
    display.setCursor(0, 20);
    if (stateMode) display.print(press ? L("WLACZ", "TURN ON") : L("WYLACZ", "TURN OFF"));
    else           display.print(press ? L("WCISNIJ", "PRESS") : L("PUSC", "RELEASE"));
    display.setTextSize(1);
    display.setCursor(0, 40);
    if (stateMode) display.print(press ? L("stan (np. Sport)", "state (e.g. Sport)") : L("stan", "state"));
    else           display.print(press ? L("i trzymaj", "and hold") : L("przycisk", "the button"));
    display.setCursor(0, 56);
    display.print(L("L+P = anuluj", "L+R = cancel"));
  }
  display.display();
}

static void screenFuel() {
  static long exportedRows = -1;    // result of the last export, -1 = none yet
  menuNav(6);

  if (evOk) {
    if (menuIndex == 1) {
      browseSession = sessionIndex;
      gotoMenu(MENU_LOGI_FUEL_SESSIONS);
      return;
    } else if (menuIndex == 2) {
      beginScreen();
      display.println(L("PALIWO", "FUEL"));
      display.println();
      display.println(L("Eksport na Serial...", "Exporting to Serial"));
      display.display();
      exportedRows = (long)fuelExportToSerial(-1);
    } else if (menuIndex == 3) {
      deleteAllFuelLogs();
      exportedRows = -1;
      menuIndex = 0;
    } else if (menuIndex == 4) {
      fuelSrc = (fuelSrc + 1) % (LIVE_SIGNALS + 1);
      prefsSettings.putUChar("fuelSrc", fuelSrc);
      fuelSigApply();
    } else if (menuIndex == 5) {
      gotoMenu(MENU_LOGI, 2);
      return;
    }
  }

  if (!drawNow) return;
  float fuel;
  const bool valid = fuelRead(millis(), fuel);

  char src[24];
  if (fuelSrc == 0) snprintf(src, sizeof(src), "%s", FUEL_CAN_ID ? L("Zrodlo: domyslne", "Source: default") : L("Zrodlo: brak", "Source: none"));
  else if (liveSig[fuelSrc - 1].name[0]) snprintf(src, sizeof(src), L("Zrodlo: L%u %s", "Source: L%u %s"), fuelSrc, liveSig[fuelSrc - 1].name);
  else snprintf(src, sizeof(src), L("Zrodlo: L%u pusty", "Source: L%u empty"), fuelSrc);
  const char *const items[] = {L("Bargraf Live", "Live bar"), L("Sesje", "Sessions"), L("Eksport Serial", "Export Serial"),
                               L("Usun Logi", "Delete logs"), src, L("Powrot", "Back")};

  beginScreen();
  display.println(L("PALIWO", "FUEL"));
  drawListAt(8, 5, items, 6);
  display.setCursor(0, 48);
  if (menuIndex == 0) {
    if (valid) {
      display.print("Fuel: ");
      display.print(fuel, fuelSig.name[0] ? fuelSig.decimals : 0);
      display.print(" ");
      display.println(fuelUnit());
      if (strcmp(fuelUnit(), "%") == 0) drawBar(57, 7, fuel);
    } else {
      display.println(L("Fuel: brak danych", "Fuel: no data"));
    }
  } else if (menuIndex == 2 && exportedRows >= 0) {
    display.print(L("Wierszy: ", "Rows: "));
    display.print(exportedRows);
  }
  display.display();
}

static void screenFuelSessions() {
  if (evBack) { gotoMenu(MENU_LOGI_FUEL); return; }
  if (evUp)   browseSession = (browseSession + MAX_SESSIONS - 1) % MAX_SESSIONS;
  if (evDown) browseSession = (browseSession + 1) % MAX_SESSIONS;
  if (evOk) { gotoMenu(MENU_LOGI_FUEL_VIEW); return; }

  if (!drawNow) return;
  const FuelSessionInfo &info = fuelSessionInfo(browseSession);

  beginScreen();
  display.println(L("SESJE PALIWA", "FUEL SESSIONS"));
  display.print(L("Sesja: ", "Session: "));
  display.print(browseSession);
  display.print("/");
  display.println(MAX_SESSIONS - 1);
  display.print(L("Plik: ", "File: "));
  display.println(info.exists ? L("TAK", "YES") : L("NIE", "NO"));

  if (info.hasData) {
    display.print("Fuel: ");
    display.print(info.lastFuel, 1);
    display.println(" %");
    display.print(L("Czas: ", "Time: "));
    display.print((info.lastMs - info.firstMs) / 60000UL);
    display.println(" min");
  } else {
    display.println(L("Brak danych", "No data"));
    display.println();
  }
  display.println();
  display.println(L("OK=Podglad L+P=Wroc", "OK=View L+R=Back"));
  display.display();
}

static void screenFuelView() {
  if (evOk) {    // OK = export to Serial and go back
    fuelExportToSerial(browseSession);
    gotoMenu(MENU_LOGI_FUEL_SESSIONS);
    return;
  }
  if (evUp || evDown) { gotoMenu(MENU_LOGI_FUEL_SESSIONS); return; }

  if (!drawNow) return;
  const FuelSessionInfo &info = fuelSessionInfo(browseSession);

  beginScreen();
  display.println(L("PODGLAD SESJI PALIWA", "FUEL SESSION VIEW"));
  display.print(L("SESJA: ", "SESSION: "));
  display.println(browseSession);

  if (info.hasData) {
    display.print("TIME: ");
    display.print(info.lastMs / 1000);
    display.println(" s");
    display.print("FUEL: ");
    display.print(info.lastFuel, 1);
    display.println(" %");
    display.println(L("OK = eksport Serial", "OK = export Serial"));
    drawBar(52, 10, info.lastFuel);
  } else {
    display.println(L("BRAK DANYCH", "NO DATA"));
  }
  display.display();
}

static void screenOutputs() {
  menuNav(6);
  if (evOk) {
    if (menuIndex < NUM_RELAYS) {
      if (!(guardActive && menuIndex == guardCfg.relay)) relayToggleManual(menuIndex);   // the immobilizer cannot be bypassed
    } else if (menuIndex < 2 * NUM_RELAYS) {
      trigRelay = menuIndex - NUM_RELAYS;
      gotoMenu(MENU_TRIGGER);
      return;
    } else if (menuIndex == 2 * NUM_RELAYS) {
      finderOpen(0);
      return;
    } else {
      gotoMenu(MENU_MAIN, 3);
      return;
    }
  }

  portENTER_CRITICAL(&canMux);
  const bool r1 = relayState[0], r2 = relayState[1];
  const int8_t locked = guardActive ? (int8_t)guardCfg.relay : -1;
  portEXIT_CRITICAL(&canMux);

  const char *items[] = {
    locked == 0 ? L("RL1: BLOKADA", "RL1: LOCK") : r1 ? L("RL1: WLACZONY", "RL1: ON") : L("RL1: WYLACZONY", "RL1: OFF"),
    locked == 1 ? L("RL2: BLOKADA", "RL2: LOCK") : r2 ? L("RL2: WLACZONY", "RL2: ON") : L("RL2: WYLACZONY", "RL2: OFF"),
    L("Wyzwalacz RL1", "Trigger RL1"),
    L("Wyzwalacz RL2", "Trigger RL2"),
    L("Szukaj przycisku", "Find button"),
    L("Powrot", "Back")
  };
  drawMenu(L("WYJSCIA", "OUTPUTS"), items, 6);
}

static void screenTrigger() {
  TriggerConfig cfg;
  triggerGet(trigRelay, cfg);
  const bool learned = cfg.mask != 0;
  const int count = learned ? 6 : 1;   // without a learned frame there is only "Back"

  if (menuIndex > count - 1) menuIndex = count - 1;
  menuNav(count);

  if (evOk) {
    if (!learned || menuIndex == 5) { gotoMenu(MENU_OUTPUTS, NUM_RELAYS + trigRelay); return; }
    if (menuIndex == 3) { gotoMenu(MENU_CONDITION); return; }
    if (menuIndex == 0)      cfg.mode = (cfg.mode + 1) % TRIG_MODE_COUNT;
    else if (menuIndex == 1) cfg.action = (cfg.action + 1) % ACT_COUNT;
    else if (menuIndex == 2) cfg.pulseMs = nextPulseMs(cfg.pulseMs);
    else if (menuIndex == 4) { triggerConfigClear(cfg); menuIndex = 0; }
    triggerSet(trigRelay, cfg);
  }

  if (!drawNow) return;
  char line[24];

  beginScreen();
  display.print(L("WYZWALACZ RL", "TRIGGER RL"));
  display.println(trigRelay + 1);

  if (cfg.mask == 0) {
    display.println(L("Brak ramki.", "No frame."));
    display.println(L("Naucz: Logi>Uczenie", "Learn: Logs>Teach"));
    display.println(L("lista ID, OK 3s", "ID list, OK 3s"));
    display.println();
    display.println(L("> Powrot", "> Back"));
  } else {
    snprintf(line, sizeof(line), L("%lX B%u M%02X W%02X", "%lX B%u M%02X V%02X"),
             (unsigned long)(cfg.canId & 0x1FFFFFFFUL), cfg.byteIndex, cfg.mask, cfg.value);
    display.println(line);

    char pulse[12];
    snprintf(pulse, sizeof(pulse), "%u ms", cfg.pulseMs);
    const char *labels[] = {L("Tryb: ", "Mode: "), L("Akcja: ", "Action: "), L("Impuls: ", "Pulse: "), L("Warunek: ", "Condition: "), L("Usun", "Delete"), L("Powrot", "Back")};
    const char *values[] = {
      trigModeName(cfg.mode),
      cfg.mode == TRIG_FOLLOW ? "-" : trigActionName(cfg.action),   // STATE does not use an action
      pulse,
      cfg.cond.mask == 0 ? L("BRAK >", "NONE >") : (cfg.cond.enabled ? L("WL >", "ON >") : L("WYL >", "OFF >")),
      "", ""
    };
    for (int i = 0; i < 6; i++) {
      display.print(i == menuIndex ? "> " : "  ");
      display.print(labels[i]);
      display.println(values[i]);
    }
  }
  display.display();
}

static void screenCondition() {
  TriggerConfig cfg;
  triggerGet(trigRelay, cfg);
  TriggerCondition &c = cfg.cond;
  const bool learned = c.mask != 0;
  const int count = learned ? 5 : 2;

  if (menuIndex > count - 1) menuIndex = count - 1;
  menuNav(count);

  if (evBack) { gotoMenu(MENU_TRIGGER, 3); return; }
  if (evOk) {
    const int item = learned ? menuIndex : (menuIndex == 0 ? 2 : 4);   // mapping to the full list
    switch (item) {
      case 0: c.enabled = !c.enabled; triggerSet(trigRelay, cfg); break;
      case 1: c.invert = !c.invert; triggerSet(trigRelay, cfg); break;
      case 2:
        finderOpen(1);
        return;
      case 3: memset(&c, 0, sizeof(c)); triggerSet(trigRelay, cfg); menuIndex = 0; break;
      default: gotoMenu(MENU_TRIGGER, 3); return;
    }
  }

  if (!drawNow) return;
  beginScreen();
  display.print(L("WARUNEK RL", "CONDITION RL"));
  display.println(trigRelay + 1);

  if (!learned) {
    display.println(L("Brak warunku.", "No condition."));
    display.println(L("Np. przycisk dziala", "E.g. button works"));
    display.println(L("tylko w trybie Sport.", "only in Sport mode."));
    display.println();
    display.println(menuIndex == 0 ? L("> Naucz warunek", "> Learn condition") : L("  Naucz warunek", "  Learn condition"));
    display.println(menuIndex == 1 ? L("> Powrot", "> Back") : L("  Powrot", "  Back"));
  } else {
    char line[24];
    snprintf(line, sizeof(line), L("%lX B%u M%02X W%02X", "%lX B%u M%02X V%02X"),
             (unsigned long)(c.canId & 0x1FFFFFFFUL), c.byteIndex, c.mask, c.value);
    display.println(line);

    portENTER_CRITICAL(&canMux);
    const CondState st = condState[trigRelay];
    portEXIT_CRITICAL(&canMux);
    const bool fresh = st.known && millis() - st.lastMs <= COND_TIMEOUT_MS;
    display.print(L("Teraz: ", "Now: "));
    if (!fresh) display.println(L("brak ramki", "no frame"));
    else display.println((c.invert ? !st.match : st.match) ? L("SPELNIONY", "MET") : L("NIESPELNIONY", "NOT MET"));

    const char *items[] = {
      c.enabled ? L("Warunek: WL", "Condition: ON") : L("Warunek: WYL", "Condition: OFF"),
      c.invert ? L("Odwroc: TAK", "Invert: YES") : L("Odwroc: NIE", "Invert: NO"),
      L("Naucz ponownie", "Learn again"),
      L("Usun warunek", "Delete condition"),
      L("Powrot", "Back")
    };
    for (int i = 0; i < 5; i++) {
      display.print(i == menuIndex ? "> " : "  ");
      display.println(items[i]);
    }
  }
  display.display();
}

static void screenSettings() {
  // "Jezyk / Language" always in both languages - easy to find when a foreign one is set
  const char *const items[] = {"Bluetooth", L("Ekran", "Display"), "CAN", "Info", "Reset",
                               "Jezyk / Language", L("Powrot", "Back")};
  menuNav(7);
  if (evOk) {
    switch (menuIndex) {
      case 0: gotoMenu(MENU_BT_SETTINGS); break;
      case 1: gotoMenu(MENU_SCREEN_SETTINGS); break;
      case 2: gotoMenu(MENU_CAN_SETTINGS); break;
      case 3: gotoMenu(MENU_INFO); break;
      case 4: gotoMenu(MENU_RESET_CONFIRM, 1); break;   // cursor defaults to "NO"
      case 5: gotoMenu(MENU_LANG, uiLang); break;       // cursor on the current language
      default: gotoMenu(MENU_MAIN, 4); break;
    }
    return;
  }
  drawMenu(L("USTAWIENIA", "SETTINGS"), items, 7);
}

static void screenLang() {
  menuNav(3);
  if (evOk) {
    if (menuIndex < 2) {
      uiLang = (uint8_t)menuIndex;
      prefsSettings.putUChar("lang", uiLang);
    } else {
      gotoMenu(MENU_SETTINGS, 5);
      return;
    }
  }
  const char *const items[] = {
    uiLang == 0 ? "Polski *" : "Polski",
    uiLang == 1 ? "English *" : "English",
    L("Powrot", "Back")
  };
  drawMenu("JEZYK / LANGUAGE", items, 3);
}

static void screenBtSettings() {
  menuNav(2);
  if (evOk) {
    if (menuIndex == 0) {
      bluetoothEnabled = !bluetoothEnabled;
      prefsSettings.putBool("bluetooth", bluetoothEnabled);
    } else {
      gotoMenu(MENU_SETTINGS, 0);
      return;
    }
  }
  const char *items[] = {bluetoothEnabled ? L("BT: WLACZONY", "BT: ON") : L("BT: WYLACZONY", "BT: OFF"), L("Powrot", "Back")};
  drawMenu("BLUETOOTH", items, 2);
}

static void screenScreenSettings() {
  menuNav(3);
  if (evOk) {
    if (menuIndex == 0) {
      screenSaverEnabled = !screenSaverEnabled;
      prefsSettings.putBool("screenSaver", screenSaverEnabled);
    } else if (menuIndex == 1) {
      rgbEnabled = !rgbEnabled;
      prefsSettings.putBool("rgbLed", rgbEnabled);
    } else {
      gotoMenu(MENU_SETTINGS, 1);
      return;
    }
  }
  const char *items[] = {
    screenSaverEnabled ? L("WYGASZACZ: 1 MIN", "SCREENSAVER: 1 MIN") : L("WYGASZACZ: OFF", "SCREENSAVER: OFF"),
    rgbEnabled ? "LED RGB: ON" : "LED RGB: OFF",
    L("Powrot", "Back")
  };
  drawMenu(L("EKRAN", "DISPLAY"), items, 3);
}

static void screenCanSettings() {
  static bool autoPending = false;   // waiting for the autodetect result to save it

  if (autoPending && !canAutoRunning && !canAutoRequest) {
    autoPending = false;
    if (canAutoResult >= 0) prefsSettings.putUChar("canRate", canRateIdx);
    uiDirty = true;
  }

  menuNav(5);
  if (evOk && !canAutoRunning && !autoPending) {
    if (menuIndex == 0) {
      canEnabled = !canEnabled;
      prefsSettings.putBool("can", canEnabled);
      applyWorkMode();   // re-enabling initializes the controller right away
    } else if (menuIndex == 1) {
      canRateIdx = (canRateIdx + 1) % CAN_RATE_COUNT;
      prefsSettings.putUChar("canRate", canRateIdx);
      canAutoResult = -2;
      canReinitRequest = true;
    } else if (menuIndex == 2) {
      canAutoResult = -2;
      autoPending = true;
      canAutoRequest = true;
    } else if (menuIndex == 3) {
      canAck = !canAck;
      prefsSettings.putBool("canAck", canAck);
      canReinitRequest = true;
    } else {
      gotoMenu(MENU_SETTINGS, 2);
      return;
    }
  }

  if (!drawNow) return;
  char rate[20];
  snprintf(rate, sizeof(rate), L("Predkosc: %s", "Speed: %s"), CAN_RATES[canRateIdx].name);
  const char *items[] = {
    canEnabled ? L("CAN: WLACZONY", "CAN: ON") : L("CAN: WYLACZONY", "CAN: OFF"),
    rate,
    L("Auto-wykrywanie", "Auto-detect"),
    canAck ? L("ACK ramek: TAK", "Frame ACK: YES") : L("ACK ramek: NIE", "Frame ACK: NO"),
    L("Powrot", "Back")
  };

  beginScreen();
  display.println("CAN");
  for (int i = 0; i < 5; i++) {
    display.print(i == menuIndex ? "> " : "  ");
    display.println(items[i]);
  }
  display.setCursor(0, 50);
  if (canAutoRunning || autoPending) {
    display.print(L("Szukam... ", "Searching... "));
    if (canAutoProbe >= 0) display.print(CAN_RATES[canAutoProbe].name);
  } else if (canAutoResult >= 0) {
    display.print(L("Wykryto ", "Found "));
    display.print(CAN_RATES[canAutoResult].name);
    display.print(" (");
    display.print((unsigned long)canAutoFrames);
    display.print(")");
  } else if (canAutoResult == -1) {
    display.print(L("Brak ruchu na CAN", "No CAN traffic"));
  }
  display.display();
}

static void screenInfo() {
  if (evOk || evUp || evDown) { gotoMenu(MENU_SETTINGS, 3); return; }
  if (!drawNow) return;
  beginScreen();
  display.println("Firmware: " FW_VERSION);
  display.println();
  display.println("Erko-Electronics");
  display.println("Eryk Kozina");
  display.println();
  display.println("tel. 883 960 490");
  display.display();
}

static void screenResetConfirm() {
  const char *const items[] = {L("TAK", "YES"), L("NIE", "NO")};
  menuNav(2);
  if (evOk) {
    if (menuIndex == 0) ESP.restart();
    gotoMenu(MENU_SETTINGS, 4);
    return;
  }
  drawMenu("RESET?", items, 2);
}

/* ===================== SETUP ===================== */
// Startup stage on Serial - if startup hangs somewhere, you can see where.
static void bootStage(const char *txt) {
  Serial.print("START: ");
  Serial.println(txt);
}

void setup() {
  // Relays first - so they do not "float" during startup.
  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    pinMode(relayPins[i], OUTPUT);
    digitalWrite(relayPins[i], LOW);
  }

  pinMode(BTN_LEFT, INPUT_PULLUP);
  pinMode(BTN_OK, INPUT_PULLUP);
  pinMode(BTN_RIGHT, INPUT_PULLUP);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  ledSet(LED_WHITE);              // first sign of life

  Serial.begin(115200);
  Serial.println();
  Serial.println("NODOv1 START, firmware v" FW_VERSION);
  Serial.print("Reset reason: ");
  Serial.println((int)esp_reset_reason());

  // ---- display ----
  Wire.begin(9, 8);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("OLED: brak odpowiedzi");

  // ---- QWIIC: second I2C bus for external modules ----
  if (!Wire1.begin(QWIIC_SDA, QWIIC_SCL, QWIIC_FREQ)) Serial.println("QWIIC: blad inicjalizacji I2C");
  display.setRotation(2);
  beginScreen();
  display.setCursor(14, 24);
  display.println("ERKO-ELECTRONICS");
  display.setCursor(44, 38);
  display.println("NODOv1");
  display.display();

  // ---- settings ----
  bootStage("ustawienia");
  prefsSettings.begin("settings", false);
  screenSaverEnabled = prefsSettings.getBool("screenSaver", false);
  rgbEnabled         = prefsSettings.getBool("rgbLed", true);
  bluetoothEnabled   = prefsSettings.getBool("bluetooth", false);
  canEnabled         = prefsSettings.getBool("can", true);
  uint8_t rate       = prefsSettings.getUChar("canRate", CAN_RATE_DEFAULT);
  canRateIdx         = rate < CAN_RATE_COUNT ? rate : CAN_RATE_DEFAULT;
  canAck             = prefsSettings.getBool("canAck", CAN_ACK_DEFAULT);
  uiLang             = prefsSettings.getUChar("lang", 0) ? 1 : 0;
  // "wmode" since the version with Anti-theft mode. Old key "workMode": 2 meant
  // "Inactive" (removed) - such a device starts in Active mode, not locked.
  uint8_t m;
  if (prefsSettings.isKey("wmode")) {
    m = prefsSettings.getUChar("wmode", (uint8_t)MODE_ACTIVE);
  } else {
    m = prefsSettings.getUChar("workMode", (uint8_t)MODE_ACTIVE);
    if (m != MODE_LISTEN) m = MODE_ACTIVE;
  }
  currentMode        = (m <= MODE_GUARD) ? (WorkMode)m : MODE_ACTIVE;
  fuelSrc            = prefsSettings.getUChar("fuelSrc", 0);
  if (fuelSrc > LIVE_SIGNALS) fuelSrc = 0;

  prefsLive.begin("live", false);
  liveLoad();
  fuelSigApply();

  prefsTrig.begin("triggers", false);
  triggersLoad();
  guardLoad();
  if (currentMode == MODE_GUARD && guardCfg.mask == 0) currentMode = MODE_ACTIVE;   // code erased
  learn.phase = LEARN_IDLE;

  // ---- CAN: separate task, independent of the display ----
  bootStage("CAN");
  pinMode(CAN_STANDBY, OUTPUT);
  digitalWrite(CAN_STANDBY, HIGH);
  pinMode(CAN_CS, OUTPUT);
  digitalWrite(CAN_CS, HIGH);
  pinMode(CAN_INT, INPUT);
  SPI.begin(CAN_SCK, CAN_MISO, CAN_MOSI);

  xTaskCreatePinnedToCore(canTask, "can", 6144, nullptr, 5, &canTaskHandle, 0);
  applyWorkMode();

  // ---- files ----
  bootStage("pliki");
  if (!LittleFS.begin(true)) Serial.println("Blad LittleFS (nawet po formatowaniu)");
  else                       Serial.println("LittleFS OK");

  prefsFuel.begin("fuel_log", false);
  sessionIndex = prefsFuel.getInt("last_session", -1);
  if (prefsFuel.isKey("ref")) {
    fuelRef = fuelRefSaved = prefsFuel.getFloat("ref", 0);
    fuelRefValid = true;
  }
  startNewSession();
  browseSession = sessionIndex;

  bootStage("gotowy");
}

/* ===================== LOOP ===================== */
void loop() {
  static bool splashActive = true;
  static bool saverActive = false;
  static uint32_t lastActivity = 0;
  static uint32_t lastDraw = 0;

  const uint32_t now = millis();
  readButtons(now);

  const bool anyEvent = evUp || evDown || evOk || evOkLong || evBack;
  if (anyEvent) {
    lastActivity = now;
    uiDirty = true;
  }

  fuelLogService(now);
  fuelGuardService(now);
  guardService(now);
  serialService();
  slcanService();

  // ---- splash screen: disappears after SPLASH_MS or on a button press ----
  if (splashActive) {
    if (now >= SPLASH_MS || anyButtonHeld()) {
      splashActive = false;
      uiWaitRelease = true;
      lastActivity = now;
      uiDirty = true;
    }
    delay(2);
    return;
  }

  // ---- screen saver: turns off only the display and LED, CAN and relays keep running ----
  if (menuState == MENU_LEARN || menuState == MENU_FINDER) lastActivity = now;   // do not blank during learning
  // fuel alarm: wakes the display and shows a message (does not interrupt learning)
  if (fuelAlarm.pending && menuState != MENU_ALARM && menuState != MENU_LEARN && menuState != MENU_FINDER) {
    if (saverActive) {
      saverActive = false;
      display.ssd1306_command(SSD1306_DISPLAYON);
    }
    lastActivity = now;
    gotoMenu(MENU_ALARM);
  }
  if (saverActive) {
    if (anyButtonHeld()) {
      saverActive = false;
      uiWaitRelease = true;     // the waking button does not trigger a menu action
      lastActivity = now;
      uiDirty = true;
      display.ssd1306_command(SSD1306_DISPLAYON);
    }
    delay(5);
    return;   // also on wake-up: the event from this pass does not reach the menu
  } else if (screenSaverEnabled && now - lastActivity > SCREENSAVER_MS) {
    saverActive = true;
    display.clearDisplay();
    display.display();
    display.ssd1306_command(SSD1306_DISPLAYOFF);
    digitalWrite(LED_R, LOW);
    digitalWrite(LED_G, LOW);
    digitalWrite(LED_B, LOW);
    return;
  }

  drawNow = uiDirty || (now - lastDraw >= DRAW_PERIOD_MS);
  if (drawNow) {
    lastDraw = now;
    uiDirty = false;
  }

  switch (menuState) {
    case MENU_MAIN:               screenMain(); break;
    case MENU_MODE:               screenMode(); break;
    case MENU_LOGI:               screenLogi(); break;
    case MENU_LOGI_CAN_LIVE:      screenCanLive(); break;
    case MENU_CAN_ID_LIST:        screenCanIdList(); break;
    case MENU_CAN_MONITOR:        screenCanMonitor(); break;
    case MENU_LEARN:              screenLearn(); break;
    case MENU_LEARN_ASSIGN:       screenLearnAssign(); break;
    case MENU_FINDER:             screenFinder(); break;
    case MENU_CONDITION:          screenCondition(); break;
    case MENU_LIVE:               screenLive(); break;
    case MENU_GUARD:              screenGuard(); break;
    case MENU_ALARM:              screenAlarm(); break;
    case MENU_LANG:               screenLang(); break;
    case MENU_LOGI_FUEL:          screenFuel(); break;
    case MENU_LOGI_FUEL_SESSIONS: screenFuelSessions(); break;
    case MENU_LOGI_FUEL_VIEW:     screenFuelView(); break;
    case MENU_OUTPUTS:            screenOutputs(); break;
    case MENU_TRIGGER:            screenTrigger(); break;
    case MENU_SETTINGS:           screenSettings(); break;
    case MENU_BT_SETTINGS:        screenBtSettings(); break;
    case MENU_SCREEN_SETTINGS:    screenScreenSettings(); break;
    case MENU_CAN_SETTINGS:       screenCanSettings(); break;
    case MENU_INFO:               screenInfo(); break;
    case MENU_RESET_CONFIRM:      screenResetConfirm(); break;
  }

  updateLedMode();
  delay(2);
}
