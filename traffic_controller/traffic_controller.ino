/*==============================================================================
  Intelligent Real-Time Traffic Light Control,
  Emergency Vehicle Priority and Fault Monitoring System
  Target: ESP32 (ZY-ESP32 dev board)  |  Arduino core for ESP32

  SUBSYSTEMS
    1. Adaptive traffic control  - 4x IR vehicle sensors, corridor based
    2. Emergency vehicle priority- 2x KY-038 sound sensors (siren detection)
    3. Fault monitoring          - ZMPT101B AC mains sensor + SIM800L GSM

  ALERT SEQUENCE (as specified)
    fault/restore detected -> VOICE CALL the operator for 15 s
                           -> HANG UP
                           -> SEND a short, detailed SMS
    Every AT command and every module reply is echoed to the USB serial
    monitor with [GSM TX] / [GSM RX] tags so the link can be debugged live.

  ------------------------------------------------------------------------
  WIRING  (fixed by the hardware build - do not change without re-wiring)
  ------------------------------------------------------------------------
    KY-038 #1 AO -> GPIO34      (corridor A siren : Roads 1 & 3)
    KY-038 #2 AO -> GPIO35      (corridor B siren : Roads 2 & 4)   DO unused
    IR1..IR4     -> GPIO32, 33, 27, 14
    Road 1 R/Y/G -> GPIO4,  16, 17
    Road 2 R/Y/G -> GPIO18, 19, 21
    Road 3 R/Y/G -> GPIO22, 23, 12      <-- GREEN MOVED 13 -> 12, see below
    Road 4 R/Y/G -> GPIO2,  15, 5
    SIM800L TXD  -> GPIO13      (ESP32 receives) <-- MOVED 12 -> 13
    SIM800L RXD  -> GPIO26      (ESP32 transmits)
    SIM800L VCC  -> EXTERNAL 4.0-4.2 V @ 2 A  (NEVER the ESP32 3V3 rail)
    ZMPT101B OUT -> GPIO25

  ------------------------------------------------------------------------
  HARDWARE HAZARDS WORTH KNOWING (they cause confusing failures)
  ------------------------------------------------------------------------
  * GPIO12 (MTDI) MUST BE LOW WHILE THE ESP32 BOOTS. It selects the flash
    supply voltage: high means "1.8 V flash". These boards have 3.3 V flash,
    so a high GPIO12 makes the chip read nothing but 0xFF and loop forever:

        rst:0x10 (RTCWDT_RTC_RESET),boot:0x33 (SPI_FAST_FLASH_BOOT)
        invalid header: 0xffffffff      <- the classic symptom

    A healthy boot prints boot:0x13. The 0x20 difference IS the GPIO12 bit.

    The SIM800L TXD line idles HIGH, so it must never sit on GPIO12 - as soon
    as the modem is powered, the board stops booting. The original wiring plan
    put it there, so the assignment has been swapped:

        SIM800L TXD  : GPIO12 -> GPIO13   (GPIO13 has no strapping role)
        Road 3 GREEN : GPIO13 -> GPIO12   (an LED to ground holds it LOW,
                                           which is exactly what boot wants)

    Move those two wires to match. This relies on the light module being
    common-cathode / active-high (LED_ACTIVE_HIGH 1 below). If yours is
    common-anode it would pull GPIO12 high instead - in that case leave the
    lamps alone, keep the modem off GPIO12, and either power the SIM800L a
    second after the ESP32 or permanently remove the constraint by burning
    the flash-voltage fuse:  espefuse.py set_flash_voltage 3.3V  (IRREVERSIBLE).
  * GPIO2 and GPIO15 (Road 4 red / yellow) are also strapping pins. If the
    board will not enter download mode, unplug those two LEDs while flashing.
  * GPIO34 / GPIO35 are INPUT ONLY and have no internal pull resistors -
    correct for the analog sound sensors, but they can never drive anything.
  * GPIO25 (mains sensing) is on ADC2. ADC2 stops working while Wi-Fi is
    active, so DO NOT add Wi-Fi to this sketch without moving that sensor.
  * SIM800L browns out on transmit bursts. If it resets during a call, the
    supply is the cause - check AT+CBC in the boot log (see below).

  ------------------------------------------------------------------------
  FIRST-RUN TUNING (serial monitor @ 115200)
  ------------------------------------------------------------------------
    Type  V  to stream live mains and siren readings.
      * With mains connected, turn the ZMPT101B's blue multiturn pot until
        "rms" sits WELL above MAINS_RMS_THRESHOLD - aim for 150+, not 61.
        It is a 10-turn trimmer; people give up after half a turn and assume
        the board is dead. Keep turning.
      * Set SIREN_MARGIN from the ambient figures printed at boot.
    Type  T  to test the whole call + SMS path without waiting for a fault.
    Type  R then F (or D) to fire a real fault alert with no mains wiring.
    Type  ?  for the full command list.
==============================================================================*/

#include <Arduino.h>
#include <stdarg.h>

/*==============================================================================
  1. USER CONFIGURATION
==============================================================================*/

// --- Who gets alerted, and where this controller physically lives ----------
// #define ALERT_PHONE   "+263771393916"          // international format
#define ALERT_PHONE   "+263783381553"          // international format
// The site name is quoted inside every SMS. The longest message (the mains
// failure alert) is 153 characters with the 29-character name below, so keep
// this to 36 characters or fewer and the alert still travels as ONE SMS.
// Go longer and it is split into a multipart message - the serial log prints
// the character count of every body it sends, so you can always check.
#define SITE_NAME     "Main Intersection, Harare CBD"

// --- Alert behaviour -------------------------------------------------------
#define CALL_RING_MS        15000UL   // ring the operator for 15 s ...
#define POST_HANGUP_MS       2000UL   // ... settle, then send the SMS
#define SMS_RETRY_COUNT          2    // attempts per message

// --- Traffic timing (milliseconds) ----------------------------------------
#define T_GREEN_MIN          5000UL   // shortest green a corridor may get
#define T_GREEN_PER_ROAD     4000UL   // added per road that is demanding
#define T_GREEN_MAX         20000UL   // hard cap when the other side waits
#define T_YELLOW             3000UL   // mandatory amber on every green->red
#define T_ALL_RED            1500UL   // safety clearance between phases
#define T_EMERGENCY_HOLD     5000UL   // green held after the siren stops
#define T_EMERGENCY_MAX     60000UL   // failsafe cap on emergency mode

// --- Sensor polarity -------------------------------------------------------
#define IR_ACTIVE_LOW            1    // most IR obstacle modules pull LOW
#define LED_ACTIVE_HIGH          1    // 0 if your light module sinks current

/*----------------------------------------------------------------------------
  Mains detection (ZMPT101B on GPIO25, 12-bit ADC, 0..4095)

  DETECTION IS BY RMS, NOT PEAK-TO-PEAK.
  RMS is the standard deviation of the samples, so the DC bias cancels out on
  its own and every sample in the window contributes. Peak-to-peak is decided
  by just two samples, so a single ADC glitch fakes a whole waveform. RMS is
  what makes an unplugged pin read as dead WITHOUT needing a pull-down: a
  floating input is sampled by the ADC's sample-and-hold capacitor, which has
  nothing driving it, so consecutive readings barely move - tiny variance,
  tiny RMS, correctly reported as a fault.

  A pull-down is therefore OPTIONAL here. Fit one only if you also want to
  tell "sensor unplugged" apart from "no AC" (see the MID band below).
----------------------------------------------------------------------------*/
#define MAINS_WINDOW_MS         100   // 5 cycles at 50 Hz
#define MAINS_RMS_THRESHOLD      60   // RMS counts above which AC is present
#define MAINS_FAIL_CONFIRM_MS  3000UL // absent this long -> declare failure
#define MAINS_OK_CONFIRM_MS    5000UL // present this long -> declare restore

/*
  The DC average of the window ("mid") tells a live sensor from a dead pin:

      mains present : big RMS                          -> MAINS_OK
      mains absent  : tiny RMS, mid still at mid-rail  -> MAINS_FAIL
      wire pulled   : tiny RMS, mid outside that band  -> MAINS_SENSOR_LOST

  The third case is only DEPENDABLE if a pull-down resistor holds the pin at
  0 V when nothing drives it. 1 kOhm from GPIO25 to GND works fine - the
  module's op-amp output drives it easily. Without a resistor a floating pin
  can settle anywhere; if it happens to land inside the band the event is
  reported as MAINS_FAIL instead. You still get the call and the SMS - only
  the wording is less specific. Nothing is missed either way.

  After fitting a resistor, press V and check that "mid" still sits around
  1800-2100 while the sensor is connected. If it has collapsed well below
  that, the resistor is loading the module too hard - remove it and rely on
  RMS alone.
*/
#define MAINS_MID_MIN          1200   // sensor counts as alive between
#define MAINS_MID_MAX          2900   // these two DC levels

// --- Siren detection (KY-038 AO, envelope of the audio) --------------------
#define SIREN_WINDOW_MS          40   // envelope window
#define SIREN_MARGIN            250   // counts above the calibrated ambient
#define SIREN_SUSTAIN_MS        700UL // loud this long = siren, not a horn
#define SIREN_CALIBRATE_MS     2000UL // ambient measurement at boot

// --- GSM link --------------------------------------------------------------
// GPIO13, not GPIO12: a powered SIM800L holds TXD high and GPIO12 high at
// boot means "1.8 V flash", which stops the ESP32 booting at all. See the
// header. Road 3's green lamp took GPIO12 over in exchange.
#define PIN_GSM_RX  13                // ESP32 RX  <- SIM800L TXD
#define PIN_GSM_TX  26                // ESP32 TX  -> SIM800L RXD
#define GSM_BAUD    9600
#define GSM_SERIAL  Serial1

/*==============================================================================
  2. PIN MAP
==============================================================================*/

#define PIN_SOUND_A 34                // corridor A = Roads 1 & 3
#define PIN_SOUND_B 35                // corridor B = Roads 2 & 4
#define PIN_MAINS   25

static const uint8_t IR_PIN[4] = { 32, 33, 27, 14 };

// [road][0]=red [1]=yellow [2]=green
static const uint8_t LIGHT_PIN[4][3] = {
  {  4, 16, 17 },   // Road 1
  { 18, 19, 21 },   // Road 2
  { 22, 23, 12 },   // Road 3  - green on GPIO12 (swapped with the modem RX)
  {  2, 15,  5 }    // Road 4
};

// Roads 1 & 3 never conflict, neither do 2 & 4 -> two corridors.
static const uint8_t CORRIDOR_ROAD[2][2] = { { 0, 2 }, { 1, 3 } };
static const char*   CORRIDOR_NAME[2]    = { "A (Roads 1&3)", "B (Roads 2&4)" };

/*==============================================================================
  3. STATE
==============================================================================*/

enum Lamp    { LAMP_OFF, LAMP_RED, LAMP_YELLOW, LAMP_GREEN };
enum Phase   { PH_IDLE_RED, PH_GREEN, PH_YELLOW, PH_CLEARANCE };
enum AlertId { ALERT_NONE, ALERT_POWER_FAIL, ALERT_POWER_RESTORED,
               ALERT_SENSOR_LOST, ALERT_TEST };

// What the ZMPT101B pin is telling us. Kept as three states rather than a
// bool so a disconnected sensor is reported as a sensor fault, not silently
// mistaken for a power cut - and so it can never be missed either.
enum MainsState { MAINS_OK, MAINS_FAIL, MAINS_SENSOR_LOST };

// --- traffic ---------------------------------------------------------------
static Phase    g_phase          = PH_IDLE_RED;
static uint32_t g_phaseStart     = 0;
static uint32_t g_greenDuration  = T_GREEN_MIN;
static uint8_t  g_corridor       = 0;      // corridor currently being served
static uint8_t  g_lastServed     = 1;      // for fair alternation
static bool     g_greenRoad[4]   = { false, false, false, false };
static Lamp     g_lamp[4]        = { LAMP_RED, LAMP_RED, LAMP_RED, LAMP_RED };

// --- vehicle demand --------------------------------------------------------
static bool     g_demand[4]      = { false, false, false, false };
static uint8_t  g_demandStreak[4]= { 0, 0, 0, 0 };

// --- emergency -------------------------------------------------------------
static bool     g_emgActive      = false;
static uint8_t  g_emgCorridor    = 0;
static uint32_t g_emgStart       = 0;
static uint32_t g_emgLastHeard   = 0;
static bool     g_emgForced      = false;  // asserted over serial / Python

// --- sound envelope, one struct per corridor -------------------------------
struct SoundChannel {
  uint8_t  pin;
  uint16_t vMin, vMax;
  uint16_t samples;
  uint32_t windowStart;
  uint16_t p2p;              // last completed envelope
  uint16_t ambient;          // calibrated quiet level
  uint32_t loudMs;           // how long we have been continuously loud
  bool     siren;
};
static SoundChannel g_sound[2] = {
  { PIN_SOUND_A, 4095, 0, 0, 0, 0, 120, 0, false },
  { PIN_SOUND_B, 4095, 0, 0, 0, 0, 120, 0, false }
};

// --- mains -----------------------------------------------------------------
static uint16_t g_mainsMin = 4095, g_mainsMax = 0;
static uint32_t g_mainsWindowStart = 0;
static uint32_t g_mainsSum   = 0;            // running sums for a single-pass
static uint64_t g_mainsSumSq = 0;            // RMS: var = E[x^2] - E[x]^2
static uint32_t g_mainsN     = 0;
static float    g_mainsRms   = 0.0f;         // the value detection acts on
static uint16_t g_mainsMid   = 0;            // DC average of the window
static uint16_t g_mainsP2P = 0;              // kept for the diagnostic display
static uint16_t g_mainsLastMin = 0;          // raw window, shows WHY a
static uint16_t g_mainsLastMax = 0;          // reading looks the way it does
static int8_t   g_mainsOverride = -1;        // -1 = real sensor, else a forced MainsState
static MainsState g_mainsState    = MAINS_OK;   // debounced, published
static MainsState g_mainsRawState = MAINS_OK;   // instantaneous
static bool     g_mainsPresent = true;       // convenience mirror of the above
static uint32_t g_mainsChangeAt = 0;
static uint32_t g_outageStart   = 0;
static bool     g_recoveredFromSensor = false;  // shapes the restore message

// --- alerting --------------------------------------------------------------
static AlertId  g_pendingAlert   = ALERT_NONE;
static bool     g_alertBusy      = false;
static uint32_t g_alertsSent     = 0;
static uint32_t g_alertsFailed   = 0;

// --- GSM -------------------------------------------------------------------
static bool     g_gsmReady    = false;
static bool     g_callEnded   = false;
static int      g_lastRssiDbm = 0;
static char     g_operator[32]= "unknown";
static uint32_t g_gsmBaud     = GSM_BAUD;

// --- misc ------------------------------------------------------------------
static bool     g_verbose     = false;       // 'V' streams live sensor values
static uint32_t g_verboseNext = 0;

/*==============================================================================
  4. SMALL UTILITIES
==============================================================================*/

// "01:23:45" from a millisecond span.
static void formatDuration(uint32_t ms, char* out, size_t n) {
  uint32_t s = ms / 1000UL;
  snprintf(out, n, "%02lu:%02lu:%02lu",
           (unsigned long)(s / 3600UL),
           (unsigned long)((s / 60UL) % 60UL),
           (unsigned long)(s % 60UL));
}

static void logLine(const char* tag, const char* msg) {
  char up[16];
  formatDuration(millis(), up, sizeof(up));
  Serial.printf("[%s] %-8s %s\n", up, tag, msg);
}

static void logMsg(const char* tag, const char* fmt, ...) {
  char buf[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  logLine(tag, buf);
}

/*==============================================================================
  5. LAMP OUTPUT
==============================================================================*/

static inline void writeLamp(uint8_t pin, bool on) {
#if LED_ACTIVE_HIGH
  digitalWrite(pin, on ? HIGH : LOW);
#else
  digitalWrite(pin, on ? LOW : HIGH);
#endif
}

static void applyLamp(uint8_t road, Lamp lamp) {
  g_lamp[road] = lamp;
  writeLamp(LIGHT_PIN[road][0], lamp == LAMP_RED);
  writeLamp(LIGHT_PIN[road][1], lamp == LAMP_YELLOW);
  writeLamp(LIGHT_PIN[road][2], lamp == LAMP_GREEN);
}

static void allRoadsRed() {
  for (uint8_t r = 0; r < 4; r++) applyLamp(r, LAMP_RED);
}

// Walks every lamp once at boot so a miswired LED is obvious immediately.
static void lampTest() {
  const char* colour[3] = { "RED", "YELLOW", "GREEN" };
  logLine("BOOT", "Lamp test - watch each head in turn");
  for (uint8_t r = 0; r < 4; r++) {
    for (uint8_t c = 0; c < 3; c++) {
      for (uint8_t k = 0; k < 4; k++) writeLamp(LIGHT_PIN[r][k % 3], false);
      writeLamp(LIGHT_PIN[r][c], true);
      logMsg("BOOT", "  Road %u %s  (GPIO%u)", r + 1, colour[c], LIGHT_PIN[r][c]);
      delay(250);
    }
    for (uint8_t c = 0; c < 3; c++) writeLamp(LIGHT_PIN[r][c], false);
  }
  allRoadsRed();
}

/*==============================================================================
  6. SENSORS  (all non-blocking - they are polled from systemTick())
==============================================================================*/

static void sampleVehicleDemand() {
  for (uint8_t i = 0; i < 4; i++) {
    int raw = digitalRead(IR_PIN[i]);
#if IR_ACTIVE_LOW
    bool present = (raw == LOW);
#else
    bool present = (raw == HIGH);
#endif
    // three consecutive agreeing reads before the state is accepted
    if (present == g_demand[i]) {
      g_demandStreak[i] = 0;
    } else if (++g_demandStreak[i] >= 3) {
      g_demand[i] = present;
      g_demandStreak[i] = 0;
    }
  }
}

static void sampleSound() {
  uint32_t now = millis();
  for (uint8_t c = 0; c < 2; c++) {
    SoundChannel& s = g_sound[c];
    uint16_t v = analogRead(s.pin);
    if (v < s.vMin) s.vMin = v;
    if (v > s.vMax) s.vMax = v;
    s.samples++;

    if (now - s.windowStart < SIREN_WINDOW_MS) continue;

    uint32_t span = now - s.windowStart;
    s.windowStart = now;

    if (s.samples >= 15) {                 // enough samples to trust it
      s.p2p = s.vMax - s.vMin;
      if (s.p2p > (uint16_t)(s.ambient + SIREN_MARGIN)) {
        s.loudMs += span;
      } else {
        s.loudMs = 0;
      }
      s.siren = (s.loudMs >= SIREN_SUSTAIN_MS);
    }
    s.vMin = 4095; s.vMax = 0; s.samples = 0;
  }
}

// Measures the quiet ambient level so SIREN_MARGIN is relative, not absolute.
static void calibrateSound() {
  logLine("BOOT", "Calibrating sound sensors - keep the area quiet");
  uint16_t peak[2] = { 0, 0 };
  uint32_t t0 = millis();
  while (millis() - t0 < SIREN_CALIBRATE_MS) {
    for (uint8_t c = 0; c < 2; c++) {
      uint16_t mn = 4095, mx = 0;
      uint32_t w = millis();
      while (millis() - w < SIREN_WINDOW_MS) {
        uint16_t v = analogRead(g_sound[c].pin);
        if (v < mn) mn = v;
        if (v > mx) mx = v;
      }
      uint16_t p2p = mx - mn;
      if (p2p > peak[c]) peak[c] = p2p;
    }
  }
  for (uint8_t c = 0; c < 2; c++) {
    g_sound[c].ambient     = peak[c];
    g_sound[c].loudMs      = 0;
    g_sound[c].siren       = false;
    g_sound[c].windowStart = millis();
    logMsg("BOOT", "  Corridor %s ambient p2p = %u -> trigger above %u",
         CORRIDOR_NAME[c], peak[c], peak[c] + SIREN_MARGIN);
  }
}

/*
  Classification shared by the boot seed and the running sampler.
    big RMS                      -> AC is there            -> MAINS_OK
    tiny RMS, DC at mid-rail     -> sensor alive, no AC     -> MAINS_FAIL
    tiny RMS, DC outside the band-> nothing driving the pin -> MAINS_SENSOR_LOST
*/
static MainsState classifyMains(float rms, uint16_t mid) {
  if (rms >= (float)MAINS_RMS_THRESHOLD) return MAINS_OK;
  if (mid < MAINS_MID_MIN || mid > MAINS_MID_MAX) return MAINS_SENSOR_LOST;
  return MAINS_FAIL;
}

static void sampleMains() {
  uint32_t now = millis();
  uint32_t v = analogRead(PIN_MAINS);

  if (v < g_mainsMin) g_mainsMin = v;
  if (v > g_mainsMax) g_mainsMax = v;
  g_mainsSum   += v;
  g_mainsSumSq += (uint64_t)v * v;      // 64-bit: thousands of 4095^2 terms
  g_mainsN++;

  if (now - g_mainsWindowStart < MAINS_WINDOW_MS) return;
  g_mainsWindowStart = now;

  if (g_mainsN >= 50) {                 // enough samples for the statistics
    double mean = (double)g_mainsSum / g_mainsN;
    double var  = (double)g_mainsSumSq / g_mainsN - mean * mean;
    if (var < 0) var = 0;               // guard against rounding going negative
    g_mainsRms = (float)sqrt(var);
    g_mainsMid = (uint16_t)mean;
    g_mainsLastMin = g_mainsMin;
    g_mainsLastMax = g_mainsMax;
    g_mainsP2P = g_mainsMax - g_mainsMin;
  }
  g_mainsMin = 4095; g_mainsMax = 0;
  g_mainsSum = 0; g_mainsSumSq = 0; g_mainsN = 0;

  MainsState raw = classifyMains(g_mainsRms, g_mainsMid);
  if (g_mainsOverride >= 0) raw = (MainsState)g_mainsOverride;

  if (raw != g_mainsRawState) {
    g_mainsRawState = raw;
    g_mainsChangeAt = now;
  }

  // Debounce before publishing. Coming back up is held longer than going down,
  // so a flickering supply cannot spam the operator with restore messages.
  uint32_t need = (raw == MAINS_OK) ? MAINS_OK_CONFIRM_MS : MAINS_FAIL_CONFIRM_MS;
  if (g_mainsRawState == g_mainsState || (now - g_mainsChangeAt) < need) return;

  MainsState prev = g_mainsState;
  g_mainsState   = g_mainsRawState;
  g_mainsPresent = (g_mainsState == MAINS_OK);

  switch (g_mainsState) {
    case MAINS_OK:
      g_recoveredFromSensor = (prev == MAINS_SENSOR_LOST);
      logMsg("MAINS", "RESTORED - %s (rms=%.1f, mid=%u)",
             g_recoveredFromSensor ? "sensor feed is back" : "AC is back",
             g_mainsRms, g_mainsMid);
      g_pendingAlert = ALERT_POWER_RESTORED;
      break;

    case MAINS_FAIL:
      g_outageStart  = now;
      logMsg("MAINS", "AC LOST - sensor alive, no waveform (rms=%.1f, mid=%u)",
             g_mainsRms, g_mainsMid);
      g_pendingAlert = ALERT_POWER_FAIL;
      break;

    case MAINS_SENSOR_LOST:
      g_outageStart  = now;
      logMsg("MAINS", "SENSOR FEED LOST - nothing driving the pin, wire out or "
             "board dead (rms=%.1f, mid=%u)", g_mainsRms, g_mainsMid);
      g_pendingAlert = ALERT_SENSOR_LOST;
      break;
  }
}

/*==============================================================================
  7. TRAFFIC DECISION ENGINE

  Invariants held by this FSM:
    * Roads are served as corridors {1,3} and {2,4}; the two corridors are
      never green at the same time.
    * Every green -> red transition passes through yellow, then an all-red
      clearance interval. Emergency pre-emption is no exception.
    * Within a serving corridor a road only gets green if it has demand
      (or the corridor is under emergency priority). A road may be ADDED to
      the green set mid-phase (red -> green is safe) but never removed until
      the whole phase ends through yellow.
==============================================================================*/

static bool corridorDemand(uint8_t c) {
  return g_demand[CORRIDOR_ROAD[c][0]] || g_demand[CORRIDOR_ROAD[c][1]];
}

static uint8_t corridorDemandCount(uint8_t c) {
  return (g_demand[CORRIDOR_ROAD[c][0]] ? 1 : 0) +
         (g_demand[CORRIDOR_ROAD[c][1]] ? 1 : 0);
}

static bool anyDemand() { return corridorDemand(0) || corridorDemand(1); }

static void updateEmergency() {
  uint32_t now = millis();
  bool heard[2] = { g_sound[0].siren, g_sound[1].siren };

  if (g_emgActive) {
    if (heard[g_emgCorridor] || g_emgForced) g_emgLastHeard = now;
    bool cleared = (now - g_emgLastHeard) > T_EMERGENCY_HOLD && !g_emgForced;
    bool expired = (now - g_emgStart)     > T_EMERGENCY_MAX;
    if (cleared || expired) {
      g_emgActive = false;
      if (expired) g_emgForced = false;   // the failsafe cap overrides a manual hold
      logMsg("EMERG", "Priority released on corridor %s (%s)",
           CORRIDOR_NAME[g_emgCorridor], expired ? "timeout" : "siren cleared");
    }
    return;
  }

  // Not in emergency: latch onto whichever corridor is louder.
  int8_t pick = -1;
  if (heard[0] && heard[1]) pick = (g_sound[0].p2p >= g_sound[1].p2p) ? 0 : 1;
  else if (heard[0])        pick = 0;
  else if (heard[1])        pick = 1;

  if (pick < 0) return;

  g_emgActive    = true;
  g_emgCorridor  = (uint8_t)pick;
  g_emgStart     = now;
  g_emgLastHeard = now;
  logMsg("EMERG", "SIREN on corridor %s (p2p=%u) - pre-empting",
       CORRIDOR_NAME[pick], g_sound[pick].p2p);
}

static void startGreen(uint8_t corridor) {
  g_corridor   = corridor;
  g_lastServed = corridor;
  g_phase      = PH_GREEN;
  g_phaseStart = millis();

  bool emg = g_emgActive && g_emgCorridor == corridor;

  for (uint8_t i = 0; i < 4; i++) g_greenRoad[i] = false;
  for (uint8_t k = 0; k < 2; k++) {
    uint8_t road = CORRIDOR_ROAD[corridor][k];
    // Under emergency both roads of the corridor open: the sound sensor
    // tells us the corridor, not which of its two approaches.
    if (emg || g_demand[road]) g_greenRoad[road] = true;
  }

  uint8_t n = corridorDemandCount(corridor);
  g_greenDuration = T_GREEN_MIN + (uint32_t)n * T_GREEN_PER_ROAD;
  if (g_greenDuration > T_GREEN_MAX) g_greenDuration = T_GREEN_MAX;

  for (uint8_t r = 0; r < 4; r++) applyLamp(r, g_greenRoad[r] ? LAMP_GREEN : LAMP_RED);

  logMsg("TRAF", "GREEN corridor %s%s  roads[%c%c%c%c]  %lu ms",
       CORRIDOR_NAME[corridor], emg ? " [EMERGENCY]" : "",
       g_greenRoad[0] ? '1' : '-', g_greenRoad[1] ? '2' : '-',
       g_greenRoad[2] ? '3' : '-', g_greenRoad[3] ? '4' : '-',
       (unsigned long)(emg ? 0 : g_greenDuration));
}

static void startYellow() {
  g_phase      = PH_YELLOW;
  g_phaseStart = millis();
  for (uint8_t r = 0; r < 4; r++)
    if (g_greenRoad[r]) applyLamp(r, LAMP_YELLOW);
  logLine("TRAF", "YELLOW");
}

static void startClearance() {
  g_phase      = PH_CLEARANCE;
  g_phaseStart = millis();
  allRoadsRed();
  for (uint8_t i = 0; i < 4; i++) g_greenRoad[i] = false;
}

static void startIdle() {
  g_phase      = PH_IDLE_RED;
  g_phaseStart = millis();
  allRoadsRed();
  logLine("TRAF", "ALL RED - no demand");
}

static void trafficFsm() {
  uint32_t now     = millis();
  uint32_t elapsed = now - g_phaseStart;
  uint8_t  other   = g_corridor ^ 1;

  switch (g_phase) {

    case PH_IDLE_RED:
      if (g_emgActive)      { startGreen(g_emgCorridor); break; }
      if (!anyDemand())     break;
      // Alternate away from whoever was served last when both sides wait.
      if (corridorDemand(0) && corridorDemand(1)) startGreen(g_lastServed ^ 1);
      else                                        startGreen(corridorDemand(0) ? 0 : 1);
      break;

    case PH_GREEN: {
      // Emergency on the OTHER corridor: truncate this green immediately.
      if (g_emgActive && g_emgCorridor != g_corridor) {
        logLine("EMERG", "Cutting current green short for the priority corridor");
        startYellow();
        break;
      }
      // Emergency on THIS corridor: open both approaches and hold.
      if (g_emgActive && g_emgCorridor == g_corridor) {
        for (uint8_t k = 0; k < 2; k++) {
          uint8_t road = CORRIDOR_ROAD[g_corridor][k];
          if (!g_greenRoad[road]) { g_greenRoad[road] = true; applyLamp(road, LAMP_GREEN); }
        }
        break;                      // held until updateEmergency() releases
      }
      // A road that gains demand mid-phase joins the green (red->green is safe).
      for (uint8_t k = 0; k < 2; k++) {
        uint8_t road = CORRIDOR_ROAD[g_corridor][k];
        if (g_demand[road] && !g_greenRoad[road]) {
          g_greenRoad[road] = true;
          applyLamp(road, LAMP_GREEN);
          logMsg("TRAF", "Road %u joined the running green", road + 1);
        }
      }
      if (elapsed < T_GREEN_MIN) break;          // minimum green is absolute

      bool waiting  = corridorDemand(other);
      bool finished = !corridorDemand(g_corridor);

      if (waiting && (elapsed >= g_greenDuration || finished)) { startYellow(); break; }
      if (!waiting && finished)                                { startYellow(); break; }
      if (elapsed >= T_GREEN_MAX && waiting)                   { startYellow(); break; }
      break;
    }

    case PH_YELLOW:
      if (elapsed >= T_YELLOW) startClearance();
      break;

    case PH_CLEARANCE:
      if (elapsed < T_ALL_RED) break;
      if (g_emgActive)        { startGreen(g_emgCorridor); break; }
      if (corridorDemand(other)) startGreen(other);
      else if (corridorDemand(g_corridor)) startGreen(g_corridor);
      else startIdle();
      break;
  }
}

/*==============================================================================
  8. SYSTEM TICK

  Called from loop() AND from inside every GSM wait loop, so the intersection
  keeps running normally while a 15 second call is in progress.
  It must never block and must never itself start an alert - it only queues
  one in g_pendingAlert, which loop() consumes.
==============================================================================*/

static void systemTick() {
  sampleVehicleDemand();
  sampleSound();
  sampleMains();
  updateEmergency();
  trafficFsm();
}

/*==============================================================================
  9. GSM LAYER - every byte in both directions is echoed to the serial monitor
==============================================================================*/

static char     s_line[160];        // partial line assembly, survives calls
static uint8_t  s_lineLen = 0;
static char     s_acc[640];         // accumulated response for match testing
static uint16_t s_accLen = 0;

static void gsmPrintLine(const char* text) {
  if (!*text) return;
  Serial.printf("        [GSM RX] %s\n", text);
}

static void gsmNoteTerminalCode(const char* line) {
  if (strstr(line, "NO CARRIER") || strstr(line, "NO ANSWER") ||
      strstr(line, "BUSY")       || strstr(line, "NO DIALTONE")) {
    g_callEnded = true;
  }
}

/*
  Reads the modem until `expect` appears in the response, or an ERROR is
  reported, or the timeout expires. `expect` may be NULL to simply drain and
  print for a fixed period. Traffic control keeps running throughout.
*/
static bool gsmWait(const char* expect, uint32_t timeoutMs) {
  s_accLen = 0; s_acc[0] = '\0';
  uint32_t start = millis();

  for (;;) {
    systemTick();

    while (GSM_SERIAL.available()) {
      char c = (char)GSM_SERIAL.read();

      if (s_accLen < sizeof(s_acc) - 1) { s_acc[s_accLen++] = c; s_acc[s_accLen] = '\0'; }

      if (c == '\r') continue;
      if (c == '\n') {
        s_line[s_lineLen] = '\0';
        gsmPrintLine(s_line);
        gsmNoteTerminalCode(s_line);
        s_lineLen = 0;
      } else if (s_lineLen < sizeof(s_line) - 1) {
        s_line[s_lineLen++] = c;
        s_line[s_lineLen] = '\0';
      }
    }

    if (expect && strstr(s_acc, expect)) {
      if (s_lineLen) {                       // e.g. the bare ">" SMS prompt
        s_line[s_lineLen] = '\0';
        gsmPrintLine(s_line);
        s_lineLen = 0;
      }
      return true;
    }
    if (expect && (strstr(s_acc, "ERROR") || strstr(s_acc, "+CME ERROR") ||
                   strstr(s_acc, "+CMS ERROR"))) {
      return false;
    }
    if (millis() - start >= timeoutMs) {
      if (s_lineLen) { s_line[s_lineLen] = '\0'; gsmPrintLine(s_line); s_lineLen = 0; }
      return (expect == NULL);               // draining always "succeeds"
    }
  }
}

static bool gsmCmd(const char* cmd, const char* expect, uint32_t timeoutMs) {
  while (GSM_SERIAL.available()) GSM_SERIAL.read();   // drop stale bytes
  Serial.printf("        [GSM TX] %s\n", cmd);
  GSM_SERIAL.print(cmd);
  GSM_SERIAL.print("\r\n");
  bool ok = gsmWait(expect, timeoutMs);
  if (!ok) Serial.printf("        [GSM !!] no \"%s\" within %lu ms\n",
                         expect ? expect : "", (unsigned long)timeoutMs);
  return ok;
}

// Copies the first response line that starts with `key` out of the accumulator.
static bool gsmExtract(const char* key, char* out, size_t n) {
  const char* p = strstr(s_acc, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ') p++;
  size_t i = 0;
  while (*p && *p != '\r' && *p != '\n' && i < n - 1) out[i++] = *p++;
  out[i] = '\0';
  return true;
}

// The SIM800L ships in autobaud mode and can latch onto an odd rate after a
// brownout, which looks exactly like a dead module. Try the usual suspects.
static bool gsmAutoBaud() {
  static const uint32_t rates[] = { 9600, 115200, 38400, 57600, 19200, 4800 };
  for (uint8_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
    logMsg("GSM", "Probing SIM800L at %lu baud...", (unsigned long)rates[i]);
    GSM_SERIAL.begin(rates[i], SERIAL_8N1, PIN_GSM_RX, PIN_GSM_TX);
    delay(150);
    for (uint8_t attempt = 0; attempt < 3; attempt++) {
      if (gsmCmd("AT", "OK", 1200)) {
        g_gsmBaud = rates[i];
        logMsg("GSM", "Modem answered at %lu baud", (unsigned long)rates[i]);
        if (rates[i] != GSM_BAUD) {
          char buf[24];
          snprintf(buf, sizeof(buf), "AT+IPR=%u", GSM_BAUD);
          gsmCmd(buf, "OK", 2000);
          GSM_SERIAL.begin(GSM_BAUD, SERIAL_8N1, PIN_GSM_RX, PIN_GSM_TX);
          delay(150);
          if (gsmCmd("AT", "OK", 1500)) {
            g_gsmBaud = GSM_BAUD;
            logMsg("GSM", "Baud fixed at %u", GSM_BAUD);
          }
        }
        return true;
      }
    }
  }
  return false;
}

static void gsmDecodeSignal() {
  char v[32];
  if (!gsmExtract("+CSQ:", v, sizeof(v))) return;
  int rssi = atoi(v);
  if (rssi == 99) { logLine("GSM", "  Signal: not detectable"); g_lastRssiDbm = 0; return; }
  g_lastRssiDbm = -113 + 2 * rssi;
  const char* q = rssi >= 20 ? "excellent" : rssi >= 15 ? "good"
                 : rssi >= 10 ? "workable"  : "MARGINAL - reposition antenna";
  logMsg("GSM", "  Signal: %d dBm (raw %d) - %s", g_lastRssiDbm, rssi, q);
}

static bool gsmDecodeRegistration() {
  char v[32];
  if (!gsmExtract("+CREG:", v, sizeof(v))) return false;
  const char* comma = strchr(v, ',');
  int stat = comma ? atoi(comma + 1) : -1;
  const char* meaning;
  switch (stat) {
    case 0: meaning = "not registered, not searching"; break;
    case 1: meaning = "registered, home network";      break;
    case 2: meaning = "searching for a network";       break;
    case 3: meaning = "registration DENIED - check the SIM/account"; break;
    case 5: meaning = "registered, roaming";           break;
    default: meaning = "unknown";                      break;
  }
  logMsg("GSM", "  Registration: %d (%s)", stat, meaning);
  return (stat == 1 || stat == 5);
}

static void gsmDecodeBattery() {
  char v[40];
  if (!gsmExtract("+CBC:", v, sizeof(v))) return;
  const char* p = strrchr(v, ',');
  if (!p) return;
  int mv = atoi(p + 1);
  logMsg("GSM", "  Module supply: %d mV %s", mv,
       mv < 3600 ? "*** TOO LOW - it will reset when transmitting ***" : "(ok)");
}

/*
  Full, chatty initialisation. Everything here is printed so a bad SIM, a weak
  antenna or a sagging power supply is visible in the boot log.
*/
static bool gsmInit() {
  Serial.println();
  Serial.println("============ SIM800L INITIALISATION ============");
  logLine("GSM", "Powering up / waiting for the modem to settle");
  delay(2500);

  if (!gsmAutoBaud()) {
    logLine("GSM", "!! No response on any baud rate. Work through this list:");
    logLine("GSM", "!!  1. Is the modem actually POWERED? Look at its NET LED:");
    logLine("GSM", "!!       dark            = no power / dead supply");
    logLine("GSM", "!!       blink ~1/sec    = powered, searching for a network");
    logLine("GSM", "!!       blink ~1/3sec   = powered AND registered  (this is good)");
    logLine("GSM", "!!     A blinking LED means the fault is the UART, not the modem.");
    logLine("GSM", "!!  2. COMMON GROUND. The modem battery GND and the ESP32 GND must");
    logLine("GSM", "!!     be joined. Separate supplies with no shared ground is the");
    logLine("GSM", "!!     single most common cause of exactly this symptom.");
    logLine("GSM", "!!  3. TX/RX not swapped: SIM800L TXD -> GPIO13 (ESP32 receives),");
    logLine("GSM", "!!     SIM800L RXD <- GPIO26 (ESP32 transmits). They cross over.");
    logLine("GSM", "!!  4. Supply 4.0-4.2 V able to deliver 2 A bursts, short thick");
    logLine("GSM", "!!     leads, and ideally 1000uF across the modem VCC/GND.");
    Serial.println("================================================\n");
    g_gsmReady = false;
    return false;
  }

  gsmCmd("ATE0",        "OK", 2000);   // echo off - we print our own TX
  gsmCmd("AT+CMEE=2",   "OK", 2000);   // verbose errors instead of bare ERROR
  gsmCmd("ATI",         "OK", 3000);   // module identity / firmware

  if (gsmCmd("AT+CPIN?", "OK", 8000)) {
    char v[32];
    if (gsmExtract("+CPIN:", v, sizeof(v)))
      logMsg("GSM", "  SIM status: %s", v);
  } else {
    logLine("GSM", "  !! SIM not ready - is the card inserted the right way round?");
  }

  gsmCmd("AT+CCID", "OK", 3000);       // SIM serial, proves the card is read

  // Wait for the network, reporting signal and registration each pass.
  bool registered = false;
  for (uint8_t attempt = 1; attempt <= 20 && !registered; attempt++) {
    logMsg("GSM", "Network attempt %u/20", attempt);
    if (gsmCmd("AT+CSQ", "OK", 3000)) gsmDecodeSignal();
    if (gsmCmd("AT+CREG?", "OK", 3000)) registered = gsmDecodeRegistration();
    if (!registered) { uint32_t t = millis(); while (millis() - t < 2000) systemTick(); }
  }

  if (registered) {
    if (gsmCmd("AT+COPS?", "OK", 8000)) {
      char v[64];
      if (gsmExtract("+COPS:", v, sizeof(v))) {
        const char* q1 = strchr(v, '"');
        if (q1) {
          const char* q2 = strchr(q1 + 1, '"');
          size_t n = q2 ? (size_t)(q2 - q1 - 1) : 0;
          if (n && n < sizeof(g_operator)) { memcpy(g_operator, q1 + 1, n); g_operator[n] = '\0'; }
        }
        logMsg("GSM", "  Operator: %s", g_operator);
      }
    }
  } else {
    logLine("GSM", "  !! Never registered. Weak signal, no airtime, or the");
    logLine("GSM", "  !! SIM needs its PIN disabled on a phone first.");
  }

  if (gsmCmd("AT+CBC", "OK", 3000)) gsmDecodeBattery();

  gsmCmd("AT+CMGF=1",      "OK", 3000);   // SMS text mode
  gsmCmd("AT+CSCS=\"GSM\"", "OK", 3000);  // plain GSM character set
  gsmCmd("AT+CNMI=0,0,0,0,0", "OK", 3000);// no unsolicited SMS dumps
  gsmCmd("AT+CLIP=1",      "OK", 3000);   // caller/call progress reporting
  gsmCmd("AT+CSMP=17,167,0,0", "OK", 3000);// default validity period

  g_gsmReady = registered;
  logMsg("GSM", "Initialisation %s - alerts go to %s",
       registered ? "COMPLETE" : "INCOMPLETE (alerts will be attempted anyway)",
       ALERT_PHONE);
  Serial.println("================================================\n");
  return registered;
}

/*------------------------------------------------------------------------------
  Voice call: ring for CALL_RING_MS, then hang up.
------------------------------------------------------------------------------*/
static bool gsmPlaceCall() {
  char cmd[40];
  snprintf(cmd, sizeof(cmd), "ATD%s;", ALERT_PHONE);

  g_callEnded = false;
  logMsg("ALERT", "Calling %s and holding for %lu s",
       ALERT_PHONE, (unsigned long)(CALL_RING_MS / 1000UL));

  if (!gsmCmd(cmd, "OK", 12000)) {
    logLine("ALERT", "!! Dial rejected by the modem - skipping to the SMS");
    gsmCmd("ATH", "OK", 5000);
    return false;
  }

  uint32_t t0 = millis();
  uint32_t nextPoll = t0 + 5000;
  while (millis() - t0 < CALL_RING_MS) {
    gsmWait(NULL, 200);                       // drain + print, keeps lights alive
    if (g_callEnded) {
      logMsg("ALERT", "Call ended early after %lu s (answered, rejected or unreachable)",
           (unsigned long)((millis() - t0) / 1000UL));
      break;
    }
    if ((int32_t)(millis() - nextPoll) >= 0) {
      nextPoll += 5000;
      gsmCmd("AT+CLCC", "OK", 2000);          // live call state, for the log
    }
  }

  logLine("ALERT", "Hanging up");
  gsmCmd("ATH", "OK", 5000);
  return true;
}

/*------------------------------------------------------------------------------
  SMS: the body is printed, with its length, before it is committed.
------------------------------------------------------------------------------*/
static bool gsmSendSmsOnce(const char* body) {
  char cmd[48];
  snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"", ALERT_PHONE);

  gsmCmd("AT+CMGF=1", "OK", 3000);

  while (GSM_SERIAL.available()) GSM_SERIAL.read();
  Serial.printf("        [GSM TX] %s\n", cmd);
  GSM_SERIAL.print(cmd);
  GSM_SERIAL.print("\r\n");

  if (!gsmWait(">", 10000)) {
    logLine("ALERT", "!! No \">\" prompt from the modem");
    GSM_SERIAL.write(27);                     // ESC - abandon the message
    gsmWait(NULL, 500);
    return false;
  }

  Serial.println("        [GSM TX] --- message body ---");
  Serial.println(body);
  Serial.printf("        [GSM TX] --- %u characters%s ---\n",
                (unsigned)strlen(body),
                strlen(body) > 160 ? " (OVER 160: will be sent as multipart)" : "");

  GSM_SERIAL.print(body);
  GSM_SERIAL.write(26);                       // Ctrl-Z commits the message

  if (!gsmWait("+CMGS:", 45000)) {
    logLine("ALERT", "!! Network did not confirm the message");
    return false;
  }
  gsmWait("OK", 3000);
  return true;
}

static bool gsmSendSms(const char* body) {
  for (uint8_t attempt = 1; attempt <= SMS_RETRY_COUNT; attempt++) {
    logMsg("ALERT", "Sending SMS (attempt %u/%u)", attempt, SMS_RETRY_COUNT);
    if (gsmSendSmsOnce(body)) { logLine("ALERT", "SMS accepted by the network"); return true; }
    if (attempt < SMS_RETRY_COUNT) { uint32_t t = millis(); while (millis() - t < 3000) systemTick(); }
  }
  return false;
}

/*==============================================================================
  10. ALERT MESSAGES AND ORCHESTRATION

  Bodies are deliberately kept under 160 characters so each one travels as a
  single SMS. If you lengthen SITE_NAME, watch the character count printed in
  the serial log.
==============================================================================*/

static void buildAlertBody(AlertId id, char* out, size_t n) {
  char up[16];
  formatDuration(millis(), up, sizeof(up));

  switch (id) {
    case ALERT_POWER_FAIL:
      snprintf(out, n,
        "TRAFFIC FAULT: AC MAINS LOST\n"
        "Loc: %s\n"
        "Lights OFF, ctrl on battery.\n"
        "Cause: outage/MCB trip/cut cable\n"
        "Dispatch maint. Up %s",
        SITE_NAME, up);
      break;

    case ALERT_POWER_RESTORED: {
      char dur[16];
      formatDuration(g_outageStart ? (millis() - g_outageStart) : 0, dur, sizeof(dur));
      if (g_recoveredFromSensor) {
        snprintf(out, n,
          "TRAFFIC OK: SENSOR FEED BACK\n"
          "Loc: %s\n"
          "Mains sensing restored.\n"
          "Was offline for %s\n"
          "Verify the wiring is secure.",
          SITE_NAME, dur);
      } else {
        snprintf(out, n,
          "TRAFFIC OK: AC MAINS RESTORED\n"
          "Loc: %s\n"
          "Lights ONLINE, normal mode.\n"
          "Outage lasted %s\n"
          "No action needed.",
          SITE_NAME, dur);
      }
      break;
    }

    case ALERT_SENSOR_LOST:
      snprintf(out, n,
        "TRAFFIC FAULT: SENSOR OFFLINE\n"
        "Loc: %s\n"
        "Cause: cut/loose wire or dead board\n"
        "Power state UNKNOWN.\n"
        "Check site now. Up %s",
        SITE_NAME, up);
      break;

    case ALERT_TEST:
      snprintf(out, n,
        "TRAFFIC TEST: comms check\n"
        "Loc: %s\n"
        "Call+SMS path OK, %d dBm.\n"
        "No fault. Up %s",
        SITE_NAME, g_lastRssiDbm, up);
      break;

    default:
      snprintf(out, n, "TRAFFIC: unclassified event at %s", SITE_NAME);
      break;
  }
}

static const char* alertName(AlertId id) {
  switch (id) {
    case ALERT_POWER_FAIL:      return "AC MAINS FAILURE";
    case ALERT_POWER_RESTORED:  return "SERVICE RESTORED";
    case ALERT_SENSOR_LOST:     return "MAINS SENSOR OFFLINE";
    case ALERT_TEST:            return "TEST";
    default:                    return "NONE";
  }
}

/*
  The specified sequence: call for 15 s, hang up, then SMS.
  Traffic control continues throughout - systemTick() runs inside every wait.
*/
static void runAlert(AlertId id) {
  if (id == ALERT_NONE || g_alertBusy) return;
  g_alertBusy = true;

  Serial.println();
  Serial.println("**************** OPERATOR ALERT ****************");
  logMsg("ALERT", "Event: %s", alertName(id));
  logMsg("ALERT", "Site : %s", SITE_NAME);

  gsmCmd("AT+CSQ", "OK", 3000);
  gsmDecodeSignal();

  gsmPlaceCall();

  uint32_t t = millis();
  while (millis() - t < POST_HANGUP_MS) systemTick();

  char body[240];
  buildAlertBody(id, body, sizeof(body));

  if (gsmSendSms(body)) {
    g_alertsSent++;
    logMsg("ALERT", "%s delivered to %s", alertName(id), ALERT_PHONE);
  } else {
    g_alertsFailed++;
    logMsg("ALERT", "!! %s FAILED after %d attempts", alertName(id), SMS_RETRY_COUNT);
  }

  Serial.println("************************************************\n");
  g_alertBusy = false;
}

/*==============================================================================
  11. SERIAL CONSOLE - debugging aids
==============================================================================*/

static void printStatus() {
  char up[16];
  formatDuration(millis(), up, sizeof(up));
  const char* phaseName[] = { "ALL-RED", "GREEN", "YELLOW", "CLEARANCE" };

  Serial.println();
  Serial.println("---------------- STATUS ----------------");
  Serial.printf("  Uptime      : %s\n", up);
  Serial.printf("  Site        : %s\n", SITE_NAME);
  Serial.printf("  Phase       : %s, corridor %s\n", phaseName[g_phase], CORRIDOR_NAME[g_corridor]);
  Serial.printf("  Lights      : R1=%d R2=%d R3=%d R4=%d   (0=off 1=red 2=amber 3=green)\n",
                g_lamp[0], g_lamp[1], g_lamp[2], g_lamp[3]);
  Serial.printf("  Vehicles    : IR1=%d IR2=%d IR3=%d IR4=%d\n",
                g_demand[0], g_demand[1], g_demand[2], g_demand[3]);
  Serial.printf("  Siren A     : p2p=%4u ambient=%4u %s\n",
                g_sound[0].p2p, g_sound[0].ambient, g_sound[0].siren ? "<< DETECTED" : "");
  Serial.printf("  Siren B     : p2p=%4u ambient=%4u %s\n",
                g_sound[1].p2p, g_sound[1].ambient, g_sound[1].siren ? "<< DETECTED" : "");
  Serial.printf("  Emergency   : %s%s\n", g_emgActive ? "ACTIVE on corridor " : "idle",
                g_emgActive ? CORRIDOR_NAME[g_emgCorridor] : "");
  const char* mainsName[] = { "PRESENT", "*** AC FAILED ***", "*** SENSOR OFFLINE ***" };
  Serial.printf("  Mains       : %s%s\n", mainsName[g_mainsState],
                g_mainsOverride >= 0 ? "  [SIMULATED]" : "");
  Serial.printf("                rms=%.1f (AC above %u), mid=%u (alive %u..%u), raw %u..%u\n",
                g_mainsRms, MAINS_RMS_THRESHOLD, g_mainsMid,
                MAINS_MID_MIN, MAINS_MID_MAX, g_mainsLastMin, g_mainsLastMax);
  Serial.printf("  GSM         : %s @ %lu baud, operator %s, %d dBm\n",
                g_gsmReady ? "registered" : "NOT registered",
                (unsigned long)g_gsmBaud, g_operator, g_lastRssiDbm);
  Serial.printf("  Alerts      : %lu sent, %lu failed, target %s\n",
                (unsigned long)g_alertsSent, (unsigned long)g_alertsFailed, ALERT_PHONE);
  Serial.println("----------------------------------------\n");
}

static void printHelp() {
  Serial.println();
  Serial.println("--------------- COMMANDS ---------------");
  Serial.println("  ?  this list");
  Serial.println("  S  status snapshot");
  Serial.println("  V  toggle live sensor streaming (for threshold tuning)");
  Serial.println("  T  test the full alert path now (15 s call + SMS)");
  Serial.println("  R  simulate mains PRESENT       -> fires the restore alert");
  Serial.println("  F  simulate AC FAILURE          -> fires the power-fault alert");
  Serial.println("  D  simulate SENSOR DISCONNECTED -> fires the sensor-fault alert");
  Serial.println("     (press R, wait for it to settle, then F or D, for a real demo)");
  Serial.println("  N  drop the simulation, use the real ZMPT101B again");
  Serial.println("  G  re-run the SIM800L initialisation and diagnostics");
  Serial.println("  A  raw AT command follows, e.g.  A AT+CSQ");
  Serial.println("  C  recalibrate the sound sensors");
  Serial.println("  1  force emergency on corridor A (Roads 1&3)");
  Serial.println("  2  force emergency on corridor B (Roads 2&4)");
  Serial.println("  0  clear a forced emergency");
  Serial.println("     (1/2/0 are also what the Python siren recogniser sends)");
  Serial.println("----------------------------------------\n");
}

static void handleSerial() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (!line.length()) return;

  char c = toupper(line.charAt(0));
  switch (c) {
    case '?': printHelp(); break;
    case 'S': printStatus(); break;

    case 'V':
      g_verbose = !g_verbose;
      logMsg("CMD", "Live sensor stream %s", g_verbose ? "ON" : "OFF");
      break;

    case 'T':
      logLine("CMD", "Manual alert test requested");
      g_pendingAlert = ALERT_TEST;
      break;

    case 'G': gsmInit(); break;

    // Fault simulation. These drive the REAL detection path - the debounce
    // timer runs, the state change is declared, and the genuine alert fires.
    // Nothing is faked except the sensor reading itself.
    case 'F':
      g_mainsOverride = MAINS_FAIL;
      logMsg("CMD", "Simulating AC FAILURE - alert in %lu s unless already down",
             (unsigned long)(MAINS_FAIL_CONFIRM_MS / 1000UL));
      if (!g_mainsPresent)
        logLine("CMD", "  (already not OK - press R, let it settle, then F)");
      break;

    case 'D':
      g_mainsOverride = MAINS_SENSOR_LOST;
      logMsg("CMD", "Simulating SENSOR DISCONNECT - alert in %lu s",
             (unsigned long)(MAINS_FAIL_CONFIRM_MS / 1000UL));
      break;

    case 'R':
      g_mainsOverride = MAINS_OK;
      logMsg("CMD", "Simulating MAINS PRESENT - restore alert in %lu s if it was down",
             (unsigned long)(MAINS_OK_CONFIRM_MS / 1000UL));
      break;

    case 'N':
      g_mainsOverride = -1;
      logLine("CMD", "Mains override cleared - back to the real ZMPT101B reading");
      break;

    case 'A': {                                   // pass a raw AT through
      String at = line.substring(1);
      at.trim();
      if (at.length()) gsmCmd(at.c_str(), "OK", 8000);
      else logLine("CMD", "Usage: A AT+CSQ");
      break;
    }

    case 'C': calibrateSound(); break;

    case '1':
    case '2': {
      uint8_t corridor = (c == '1') ? 0 : 1;
      g_emgForced    = true;
      g_emgActive    = true;
      g_emgCorridor  = corridor;
      g_emgStart     = millis();
      g_emgLastHeard = millis();
      logMsg("CMD", "Emergency FORCED on corridor %s", CORRIDOR_NAME[corridor]);
      break;
    }

    case '0':
      g_emgForced = false;
      logLine("CMD", "Forced emergency cleared (it will release shortly)");
      break;

    default:
      logMsg("CMD", "Unknown command '%c' - press ? for help", c);
      break;
  }
}

static void streamVerbose() {
  if (!g_verbose || millis() < g_verboseNext) return;
  g_verboseNext = millis() + 500;
  const char* ms[] = { "OK  ", "FAIL", "LOST" };
  Serial.printf("  mains rms=%6.1f mid=%4u raw %4u..%4u [%s]%s  sirenA=%4u/%4u  sirenB=%4u/%4u  IR=%d%d%d%d\n",
                g_mainsRms, g_mainsMid, g_mainsLastMin, g_mainsLastMax,
                ms[g_mainsState],
                g_mainsOverride >= 0 ? " SIM" : "   ",
                g_sound[0].p2p, g_sound[0].ambient + SIREN_MARGIN,
                g_sound[1].p2p, g_sound[1].ambient + SIREN_MARGIN,
                g_demand[0], g_demand[1], g_demand[2], g_demand[3]);
}

/*==============================================================================
  12. SETUP / LOOP
==============================================================================*/

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);        // keeps readStringUntil() from stalling the loop
  delay(400);

  Serial.println("\n\n================================================");
  Serial.println(" Intelligent Traffic Light Control, Emergency");
  Serial.println(" Vehicle Priority and Fault Monitoring System");
  Serial.println("================================================");
  Serial.printf(" Site   : %s\n", SITE_NAME);
  Serial.printf(" Alerts : %s  (15 s call, then SMS)\n", ALERT_PHONE);
  Serial.println("================================================\n");

  // Lights - drive everything red before anything else can happen.
  for (uint8_t r = 0; r < 4; r++)
    for (uint8_t c = 0; c < 3; c++) {
      pinMode(LIGHT_PIN[r][c], OUTPUT);
      writeLamp(LIGHT_PIN[r][c], false);
    }
  allRoadsRed();

  // Vehicle sensors.
  for (uint8_t i = 0; i < 4; i++) pinMode(IR_PIN[i], INPUT_PULLUP);

  // Analog inputs. 11 dB attenuation gives the full ~0-3.3 V span.
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOUND_A, ADC_11db);
  analogSetPinAttenuation(PIN_SOUND_B, ADC_11db);
  analogSetPinAttenuation(PIN_MAINS,   ADC_11db);

  lampTest();
  calibrateSound();

  // Seed the mains state from what is actually there right now, so a boot
  // during an outage does not immediately fire a "restored" alert.
  {
    uint16_t mn = 4095, mx = 0;
    uint32_t sum = 0, n = 0;
    uint64_t sumSq = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < 400) {
      uint32_t v = analogRead(PIN_MAINS);
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      sum += v; sumSq += (uint64_t)v * v; n++;
    }
    double mean = n ? (double)sum / n : 0;
    double var  = n ? (double)sumSq / n - mean * mean : 0;
    if (var < 0) var = 0;

    g_mainsLastMin = mn;
    g_mainsLastMax = mx;
    g_mainsP2P     = mx - mn;
    g_mainsRms     = (float)sqrt(var);
    g_mainsMid     = (uint16_t)mean;

    g_mainsState    = classifyMains(g_mainsRms, g_mainsMid);
    g_mainsRawState = g_mainsState;
    g_mainsPresent  = (g_mainsState == MAINS_OK);
    if (!g_mainsPresent) g_outageStart = millis();

    const char* what = g_mainsState == MAINS_OK   ? "PRESENT"
                     : g_mainsState == MAINS_FAIL ? "ABSENT (sensor alive, no AC)"
                                                  : "SENSOR OFFLINE (nothing driving the pin)";
    logMsg("BOOT", "Mains at power-up: %s", what);
    logMsg("BOOT", "  rms=%.1f (AC above %u)  mid=%u (alive %u..%u)  raw %u..%u  n=%lu",
           g_mainsRms, MAINS_RMS_THRESHOLD, g_mainsMid,
           MAINS_MID_MIN, MAINS_MID_MAX, mn, mx, (unsigned long)n);
  }

  g_mainsWindowStart  = millis();
  g_sound[0].windowStart = g_sound[1].windowStart = millis();
  g_pendingAlert = ALERT_NONE;                  // never alert on the boot state

  gsmInit();

  startIdle();
  printHelp();
  logLine("BOOT", "Running.");
}

void loop() {
  systemTick();          // sensors + traffic FSM, always first
  handleSerial();
  streamVerbose();

  // Alerts are started only here, never from inside systemTick(), so the
  // call/SMS sequence can never re-enter itself.
  if (g_pendingAlert != ALERT_NONE && !g_alertBusy) {
    AlertId id = g_pendingAlert;
    g_pendingAlert = ALERT_NONE;
    runAlert(id);
  }
}
