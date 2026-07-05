/*
 * ============================================================
 *  SMART BAG SECURITY SYSTEM — Competition Ready v3.0
 *  Arduino UNO R4 WiFi | State Machine + Servo Surveillance
 *                      | Built-in BLE via ArduinoBLE
 * ============================================================
 *  HARDWARE CONNECTIONS:
 *
 *  [BAG SENSORS]
 *   HC-SR04 (zip)  : TRIG → D3,  ECHO → D2
 *   Moisture sensor: A0   (analog, dry=HIGH, wet=LOW)
 *
 *  [SURVEILLANCE TURRET]
 *   Servo motor    : Signal → D10  (PWM)
 *   HC-SR04 (scan) : TRIG → D4,  ECHO → D5
 *
 *  [CONTROLS & OUTPUT]
 *   Buzzer         : D6
 *   Override button: D7  (INPUT_PULLUP, other end to GND)
 *   RTC DS1307     : SDA → A4, SCL → A5  (I2C)
 *   LCD 16x2       : I2C address 0x27    (I2C, same bus)
 *   Bluetooth      : BUILT-IN on R4 WiFi — NO external module needed
 *                    D8 and D9 are now free.
 *
 * ============================================================
 *  LIBRARIES REQUIRED  (install via Library Manager):
 *    - RTClib             by Adafruit
 *    - LiquidCrystal_I2C  by Frank de Brabander
 *    - ArduinoBLE         by Arduino  ← new, replaces SoftwareSerial BT
 *    - Servo              (built-in Arduino)
 *    - Wire               (built-in)
 *
 *  FIRMWARE NOTE:
 *    Update the R4 WiFi ESP32 radio firmware to v0.2.0 or later:
 *    Arduino IDE → Tools → "Update WiFi Radio Firmware"
 *    This is required to enable BLE on the onboard ESP32-S3.
 *
 * ============================================================
 *  BLE PHONE APP SETUP:
 *    Use "nRF Connect" (Android/iOS) or "LightBlue" (iOS/Android).
 *    1. Scan for and connect to "SmartBag-Security"
 *    2. Open service: 19B10000-E8F2-537E-4F6C-D104768A1214
 *    3. Enable Notify on characteristic:
 *                     19B10001-E8F2-537E-4F6C-D104768A1214
 *    4. All alert messages arrive as real-time UTF-8 notifications.
 *    (In nRF Connect: tap the triple-arrow "Notify" icon on the char)
 * ============================================================
 *
 *  SERVO SURVEILLANCE BEHAVIOUR:
 *   IDLE         → Servo sweeps 0°–180° slowly, continuously
 *                  scanning for nearby objects.
 *   SURV_ALERT   → Servo locks on detection angle; BT sends
 *                  angle of detected person.
 *   BAG ALERT /
 *   WATER_ALERT  → Servo locks at last scanned angle.
 *   OWNER_MODE   → Servo centres at 90° and holds still.
 *   MISUSE       → Servo does rapid full sweep (threat scan).
 * ============================================================
 */

#include <Wire.h>
#include <RTClib.h>
#include <LiquidCrystal_I2C.h>
#include <ArduinoBLE.h>        // Built-in BLE on R4 WiFi (replaces SoftwareSerial)
#include <Servo.h>

// ─────────────────────────────────────────────
//  PIN DEFINITIONS
// ─────────────────────────────────────────────
#define PIN_BAG_TRIG     3    // Bag HC-SR04 trigger
#define PIN_BAG_ECHO     2    // Bag HC-SR04 echo
#define PIN_SRV_TRIG     4    // Surveillance HC-SR04 trigger
#define PIN_SRV_ECHO     5    // Surveillance HC-SR04 echo
#define PIN_BUZZER       6    // Active buzzer (moved from D4)
#define PIN_BUTTON       7    // Override button (moved from D5)
#define PIN_SERVO       10    // Servo PWM signal
#define PIN_MOISTURE     A0   // Moisture sensor analog input

// ─────────────────────────────────────────────
//  TUNABLE PARAMETERS
// ─────────────────────────────────────────────

// Bag ultrasonic — zip detection
// SENSOR FACES OPPOSITE FABRIC WALL — logic is inverted vs outward-facing:
//   Zip CLOSED → opposite wall is NEAR  → short distance → bag secure (no alarm)
//   Zip OPEN   → opposite wall moves FAR → long distance  → bag opened (alarm!)
//
// HOW TO CALIBRATE:
//   Open Serial Monitor, watch the "BAG raw" cm values.
//   1. Close bag fully → note reading (e.g. 8 cm)  → set DIST_CLOSED_CM ~3 cm above it
//   2. Open bag fully  → note reading (e.g. 35 cm) → set DIST_OPEN_CM   ~5 cm below it
//   Keep at least 5 cm gap between both thresholds for clean hysteresis.
#define DIST_CLOSED_CM        12    // cm: confirmed CLOSED if dist < this
#define DIST_OPEN_CM          25    // cm: confirmed OPEN   if dist > this
#define US_BAG_MAX_CM        200    // cm: above this = true noise (no echo), discard
//   200 cm cap deliberately accepts large readings so real "open" distances
//   (which can be 30–60 cm) are NOT filtered out as noise.
#define US_BAG_SAMPLES         5    // consecutive consistent readings before state change
#define US_BAG_INTERVAL       80    // ms between bag sensor polls

// Surveillance ultrasonic — proximity detection
#define SURV_DETECT_CM        40    // cm: person near  if dist < this
#define SURV_CLEAR_CM         50    // cm: area clear   if dist > this
#define SURV_SAMPLES           4    // consecutive consistent readings
#define SURV_INTERVAL        120    // ms between surveillance polls
#define SURV_MAX_VALID_CM    300    // above this = noise, ignore

// Servo sweep
#define SERVO_SWEEP_MIN        0    // degrees
#define SERVO_SWEEP_MAX      180    // degrees
#define SERVO_SWEEP_STEP       3    // degrees per step (normal)
#define SERVO_FAST_STEP        5    // degrees per step (threat scan)
#define SERVO_SWEEP_MS        22    // ms between normal steps
#define SERVO_FAST_MS          8    // ms between threat-scan steps
#define SERVO_CENTRE          90    // degrees: owner-mode rest position
#define SERVO_SLEW_STEP        3    // degrees per step when slewing to lock

// Moisture
#define MOISTURE_WET_THR     400    // ADC < this → wet
#define MOISTURE_DRY_THR     550    // ADC > this → dry (hysteresis)
#define MOISTURE_SAMPLES       4
#define MOISTURE_INTERVAL    200    // ms

// Button
#define BTN_DEBOUNCE_MS       40
#define BTN_LONG_PRESS_MS   2000
// Misuse = any short press while system is armed

// LCD
#define LCD_REFRESH_MS       500

// ─────────────────────────────────────────────
//  SERIAL PLOTTER (TESTING / CALIBRATION ONLY)
// ─────────────────────────────────────────────
// Set to 1 to stream live sensor values to the Arduino IDE Serial Plotter
// (Tools > Serial Plotter, or Ctrl+Shift+L). Set to 0 for normal operation
// (plain Serial Monitor logging) — the two are best used one at a time,
// since raw debug prints would otherwise clutter the plotter's output.
#define ENABLE_SERIAL_PLOTTER   1
#define PLOTTER_INTERVAL_MS   100    // ms between plotter samples

// Buzzer (non-blocking)
#define BUZ_SHORT_ON         350
#define BUZ_SHORT_OFF        70
#define BUZ_LONG_ON          600
#define BUZ_LONG_OFF         400

// Misuse auto-clear
#define MISUSE_ALERT_DUR    5000    // ms

// ─────────────────────────────────────────────
//  STATE MACHINE
// ─────────────────────────────────────────────
enum SystemState : uint8_t {
  ST_IDLE        = 0,   // secure, servo scanning
  ST_ALERT       = 1,   // bag opened
  ST_WATER_ALERT = 2,   // moisture detected
  ST_OWNER_MODE  = 3,   // owner bypass
  ST_MISUSE      = 4,   // unauthorised button press
  ST_SURV_ALERT  = 5    // person detected by servo sensor
};

// ─────────────────────────────────────────────
//  BLE SERVICE & CHARACTERISTIC
//  Service  UUID : 19B10000-E8F2-537E-4F6C-D104768A1214
//  Char     UUID : 19B10001-E8F2-537E-4F6C-D104768A1214
//  The characteristic is Read + Notify so the phone app
//  receives messages the instant they are written.
// ─────────────────────────────────────────────
#define BLE_DEVICE_NAME      "Sanctum-IQ"
#define BLE_SERVICE_UUID     "19B10000-E8F2-537E-4F6C-D104768A1214"
#define BLE_CHAR_UUID        "19B10001-E8F2-537E-4F6C-D104768A1214"
#define BLE_MSG_MAX_LEN       60    // max bytes per BLE notification

BLEService        bagService(BLE_SERVICE_UUID);
BLECharacteristic alertChar(BLE_CHAR_UUID,
                             BLERead | BLENotify,
                             BLE_MSG_MAX_LEN);

bool g_bleConnected = false;   // tracks central connection state

// ─────────────────────────────────────────────
//  OBJECTS
// ─────────────────────────────────────────────
RTC_DS1307         rtc;
LiquidCrystal_I2C  lcd(0x27, 16, 2);
Servo              survServo;

// ─────────────────────────────────────────────
//  GLOBALS
// ─────────────────────────────────────────────
SystemState g_state     = ST_IDLE;
SystemState g_prevState = ST_IDLE;

// ── Bag ultrasonic ──
uint8_t  g_usOpenCount   = 0;
uint8_t  g_usClosedCount = 0;
bool     g_bagOpen       = false;
uint32_t g_usLastTime    = 0;

// ── Surveillance sensor ──
uint8_t  g_survDetCount  = 0;
uint8_t  g_survClrCount  = 0;
bool     g_personNear    = false;
uint32_t g_survLastTime  = 0;

// ── Servo ──
int      g_servoAngle    = SERVO_CENTRE;
int      g_servoDir      = SERVO_SWEEP_STEP;  // direction of sweep
uint32_t g_servoLastMove = 0;
int      g_lockAngle     = SERVO_CENTRE;      // angle where target found
bool     g_servoLocked   = false;             // true = hold / slew to lock

// ── Moisture ──
uint8_t  g_moistWetCnt   = 0;
uint8_t  g_moistDryCnt   = 0;
bool     g_isWet         = false;
uint32_t g_moistLastTime = 0;

// ── Button ──
bool     g_btnLastRaw    = HIGH;
bool     g_btnStable     = HIGH;
uint32_t g_btnDebTime    = 0;
uint32_t g_btnPressStart = 0;
bool     g_btnActive     = false;
bool     g_longHandled   = false;

// ── Buzzer ──
bool     g_buzOn         = false;
uint32_t g_buzLast       = 0;
uint8_t  g_buzCount      = 0;
uint8_t  g_buzTotal      = 0;
uint32_t g_buzOnMs       = BUZ_SHORT_ON;
uint32_t g_buzOffMs      = BUZ_SHORT_OFF;

// ── LCD ──
uint32_t g_lcdLast       = 0;
char     g_lcd0[17]      = "";
char     g_lcd1[17]      = "";

// ── Owner mode ──
bool     g_ownerMode     = false;

// ── Misuse timer ──
uint32_t g_misuseStart      = 0;

// ── Surveillance alert reset flag ──
// Set by changeState() when leaving ST_SURV_ALERT so the static
// variables inside the loop() case reset cleanly on next entry.
bool     g_survAlertReset   = false;

// ── Serial Plotter (testing only) ──
// Latest raw sensor readings, cached here purely so updatePlotter()
// can print them without re-triggering the ultrasonic sensors itself.
long     g_bagDistCM     = -1;
long     g_survDistCM    = -1;
int      g_moistRaw      = 0;
uint32_t g_plotterLast   = 0;

// ─────────────────────────────────────────────
//  FORWARD DECLARATIONS
// ─────────────────────────────────────────────
void  changeState(SystemState s);
void  updateBagSensor();
void  updateSurveillance();
void  updateServo();
void  updateMoisture();
void  updateButton();
void  updateBuzzer();
void  updateLCD();
void  triggerBuzzer(uint8_t beeps, uint32_t onMs, uint32_t offMs);
void  stopBuzzer();
long  measureCM(uint8_t trig, uint8_t echo);
void  btSend(const char* msg);
void  lcdWrite(const char* r0, const char* r1);
void  updatePlotter();

// ─────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────
void setup() {
  Serial.begin(9600);
  // Note: no btSerial.begin() — BLE is handled by ArduinoBLE

  pinMode(PIN_BAG_TRIG, OUTPUT);
  pinMode(PIN_BAG_ECHO, INPUT);
  pinMode(PIN_SRV_TRIG, OUTPUT);
  pinMode(PIN_SRV_ECHO, INPUT);
  pinMode(PIN_BUZZER,   OUTPUT);
  pinMode(PIN_BUTTON,   INPUT_PULLUP);
  digitalWrite(PIN_BUZZER, LOW);

  // Servo — attach and centre before anything else
  survServo.attach(PIN_SERVO);
  survServo.write(SERVO_CENTRE);
  g_servoAngle = SERVO_CENTRE;
  delay(600);  // let servo physically reach centre

  Wire.begin();
  lcd.init();
  lcd.backlight();

  // ── RTC ──
  if (!rtc.begin()) {
    lcdWrite("RTC ERROR", "Check wiring");
    while (true) delay(1000);
  }
  if (!rtc.isrunning()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  // ── BLE init ──
  lcdWrite("SmartBag v3.0", "BLE starting...");
  if (!BLE.begin()) {
    lcdWrite("BLE FAILED", "Check firmware");
    Serial.println("ERROR: BLE.begin() failed — update R4 WiFi radio firmware");
    while (true) delay(1000);
  }

  BLE.setLocalName(BLE_DEVICE_NAME);
  BLE.setAdvertisedService(bagService);
  bagService.addCharacteristic(alertChar);
  BLE.addService(bagService);

  // Register connection/disconnection callbacks
  BLE.setEventHandler(BLEConnected,    onBLEConnect);
  BLE.setEventHandler(BLEDisconnected, onBLEDisconnect);

  // Write an initial value so characteristic is readable before first event
  alertChar.writeValue("STATUS:IDLE - Bag secured");

  BLE.advertise();
  Serial.println("BLE advertising as \"" BLE_DEVICE_NAME "\"");

  lcdWrite("SmartBag v3.0", "Initializing...");
  delay(1000);

  changeState(ST_IDLE);
  g_lcdLast = millis();
}

// ─────────────────────────────────────────────
//  BLE EVENT CALLBACKS
// ─────────────────────────────────────────────
void onBLEConnect(BLEDevice central) {
  g_bleConnected = true;
  Serial.print("BLE connected: ");
  Serial.println(central.address());
}

void onBLEDisconnect(BLEDevice central) {
  g_bleConnected = false;
  Serial.print("BLE disconnected: ");
  Serial.println(central.address());
  BLE.advertise();   // restart advertising so phone can reconnect
}

// ─────────────────────────────────────────────
//  MAIN LOOP
// ─────────────────────────────────────────────
void loop() {
  BLE.poll();          // MUST be called regularly — drives BLE stack
  updateButton();
  updateBagSensor();
  updateSurveillance();
  updateServo();
  updateMoisture();
  updateBuzzer();
  updateLCD();

#if ENABLE_SERIAL_PLOTTER
  updatePlotter();
#endif

  switch (g_state) {

    case ST_IDLE:
      break;

    case ST_ALERT:
      if (!g_bagOpen && !g_isWet && !g_personNear) {
        changeState(ST_IDLE);
      } else if (g_personNear) {
        changeState(ST_SURV_ALERT);
      }
      break;

    case ST_WATER_ALERT:
      if (!g_isWet) {
        if      (g_personNear) changeState(ST_SURV_ALERT);
        else if (g_bagOpen)    changeState(ST_ALERT);
        else                   changeState(ST_IDLE);
      }
      break;

    case ST_OWNER_MODE:
      break;

    case ST_MISUSE:
      if (millis() - g_misuseStart >= MISUSE_ALERT_DUR) {
        changeState(ST_IDLE);
      }
      break;

    case ST_SURV_ALERT: {
      // Two-phase exit:
      // Phase 1 (first 3 s): servo locked on suspect angle — hold + alarm visible.
      // Phase 2: servo unlocks and sweeps away. We manually sample the surveillance
      //   sensor here (updateSurveillance() skips while in ST_SURV_ALERT to avoid
      //   the servo being locked on the target causing permanent "person near" reads).
      //   Once SURV_SAMPLES consecutive clear readings confirm the area is empty,
      //   g_personNear is cleared and we transition to the appropriate next state.

      static uint32_t survHoldStart    = 0;
      static bool     survPhase2       = false;
      static uint8_t  survClearConfirm = 0;
      static uint32_t survClearTime    = 0;

      // Reset statics when changeState() flagged a fresh entry
      if (g_survAlertReset) {
        survHoldStart    = millis();
        survPhase2       = false;
        survClearConfirm = 0;
        survClearTime    = 0;
        g_survAlertReset = false;
      }

      if (!survPhase2) {
        // Phase 1: keep servo locked, wait 3 s
        if (millis() - survHoldStart >= 3000UL) {
          survPhase2    = true;
          g_servoLocked = false;   // release servo to sweep
        }
        break;
      }

      // Phase 2: servo sweeping — sample sensor to confirm clear
      if (millis() - survClearTime >= SURV_INTERVAL) {
        survClearTime = millis();
        long dc = measureCM(PIN_SRV_TRIG, PIN_SRV_ECHO);
        if (dc > SURV_CLEAR_CM && dc <= SURV_MAX_VALID_CM) {
          survClearConfirm++;
        } else {
          survClearConfirm = 0;   // any close reading resets the count
        }
      }

      if (survClearConfirm >= SURV_SAMPLES) {
        g_personNear     = false;
        g_survDetCount   = 0;
        g_survClrCount   = 0;
        if      (g_isWet)   changeState(ST_WATER_ALERT);
        else if (g_bagOpen) changeState(ST_ALERT);
        else                changeState(ST_IDLE);
      }
      break;
    }
  }
}

// ─────────────────────────────────────────────
//  STATE CHANGE
// ─────────────────────────────────────────────
void changeState(SystemState ns) {
  if (ns == g_state) return;
  g_prevState    = g_state;
  g_state        = ns;
  g_servoLocked  = false;
  stopBuzzer();

  switch (ns) {

    case ST_IDLE:
      // Reset owner mode flag
      g_ownerMode = false;
      // ── Critical: flush all filter counters ──────────────────────────
      // If we're coming from OWNER_MODE the bag sensor may have been
      // accumulating counts while owner was interacting. Without this reset
      // the system would immediately re-alert the moment owner mode exits.
      g_usOpenCount    = 0;
      g_usClosedCount  = 0;
      g_survDetCount   = 0;
      g_survClrCount   = 0;
      g_moistWetCnt    = 0;
      g_moistDryCnt    = 0;
      // Also reset the physical sensor state flags so the system
      // requires a fresh FULL set of stable readings before alarming.
      g_bagOpen        = false;
      g_personNear     = false;
      g_isWet          = false;
      // ────────────────────────────────────────────────────────────────
      lcdWrite("  SECURE        ", "Monitoring...   ");
      btSend("STATUS:IDLE - Bag secured, scanning");
      break;

    case ST_ALERT:
      triggerBuzzer(3, BUZ_SHORT_ON, BUZ_SHORT_OFF);
      lcdWrite("!! BAG OPENED !!", "Intrusion Alert ");
      btSend("ALERT:BAG OPENED");
      g_servoLocked = true;
      g_lockAngle   = g_servoAngle;
      break;

    case ST_WATER_ALERT:
      triggerBuzzer(5, BUZ_SHORT_ON, BUZ_SHORT_OFF);
      lcdWrite("!! WATER ALERT!!", "Moisture Detctd ");
      btSend("ALERT:WATER DETECTED");
      g_servoLocked = true;
      g_lockAngle   = g_servoAngle;
      break;

    case ST_OWNER_MODE:
      g_ownerMode   = true;
      g_servoLocked = true;
      g_lockAngle   = SERVO_CENTRE;
      lcdWrite("  OWNER MODE    ", "System Bypassed ");
      btSend("STATUS:OWNER MODE ON");
      break;

    case ST_MISUSE:
      g_misuseStart = millis();
      g_servoLocked = false;   // rapid sweep
      triggerBuzzer(6, BUZ_SHORT_ON, BUZ_SHORT_OFF);
      lcdWrite("!! MISUSE !!    ", "Unauth Press!   ");
      btSend("ALERT:MISUSE DETECTED - Unauthorized button press");
      break;

    case ST_SURV_ALERT: {
      g_survAlertReset = true;    // signal loop() statics to reinitialise
      g_servoLocked    = true;
      g_lockAngle      = g_servoAngle;   // freeze on detection angle
      triggerBuzzer(4, BUZ_SHORT_ON, BUZ_SHORT_OFF);
      lcdWrite("!! SURV ALERT !!", "Person Detected!");
      // BT message includes the detection angle for context
      char msg[48];
      snprintf(msg, sizeof(msg),
               "ALERT:SURVEILLANCE - Person at %d deg", g_lockAngle);
      btSend(msg);
      break;
    }
  }
}

// ─────────────────────────────────────────────
//  BAG ULTRASONIC — zip detection
// ─────────────────────────────────────────────
void updateBagSensor() {
  if (millis() - g_usLastTime < US_BAG_INTERVAL) return;
  g_usLastTime = millis();

  long d = measureCM(PIN_BAG_TRIG, PIN_BAG_ECHO);
  g_bagDistCM = d;   // cache for Serial Plotter / calibration
#if !ENABLE_SERIAL_PLOTTER
  Serial.print("BAG raw cm: "); Serial.println(d);   // calibration aid — remove after tuning
#endif
  if (d <= 0 || d > US_BAG_MAX_CM) return;           // true noise / timeout → skip

  // Inverted: short dist = closed (fabric wall near), long dist = open (fabric wall far)
  if      (d < DIST_CLOSED_CM) { g_usClosedCount++; g_usOpenCount   = 0; }
  else if (d > DIST_OPEN_CM)   { g_usOpenCount++;   g_usClosedCount = 0; }
  // Dead-band [DIST_CLOSED_CM .. DIST_OPEN_CM]: hold current state (hysteresis)

  if (!g_bagOpen && g_usOpenCount >= US_BAG_SAMPLES) {
    g_bagOpen     = true;
    g_usOpenCount = 0;
    if (g_state != ST_OWNER_MODE  &&
        g_state != ST_WATER_ALERT &&
        g_state != ST_MISUSE      &&
        g_state != ST_SURV_ALERT) {
      changeState(ST_ALERT);
    }
  } else if (g_bagOpen && g_usClosedCount >= US_BAG_SAMPLES) {
    g_bagOpen       = false;
    g_usClosedCount = 0;
    // Transition handled in loop()
  }
}

// ─────────────────────────────────────────────
//  SURVEILLANCE SENSOR — servo-mounted HC-SR04
// ─────────────────────────────────────────────
void updateSurveillance() {
  if (millis() - g_survLastTime < SURV_INTERVAL) return;
  g_survLastTime = millis();

  // Do NOT poll while locked on a target — the servo is pointing directly
  // at where the person was detected, so the sensor always reads short
  // distance and g_personNear would never be able to clear.
  // Also skip in owner mode (surveillance intentionally off).
  if (g_state == ST_OWNER_MODE || g_state == ST_SURV_ALERT) return;

  long d = measureCM(PIN_SRV_TRIG, PIN_SRV_ECHO);
  g_survDistCM = d;   // cache for Serial Plotter
  if (d <= 0 || d > SURV_MAX_VALID_CM) return;

  if      (d < SURV_DETECT_CM) { g_survDetCount++; g_survClrCount = 0; }
  else if (d > SURV_CLEAR_CM)  { g_survClrCount++; g_survDetCount = 0; }

  if (!g_personNear && g_survDetCount >= SURV_SAMPLES) {
    g_personNear   = true;
    g_survDetCount = 0;
    g_survClrCount = 0;
    // Don't trigger inside misuse (already alarming)
    if (g_state != ST_MISUSE) {
      changeState(ST_SURV_ALERT);
    }
  }
  // NOTE: g_personNear is cleared by clearSurvAlert() after the servo
  // sweeps away and the sensor gets a confirmed clear reading — see loop().
}

// ─────────────────────────────────────────────
//  SERVO CONTROLLER — non-blocking
// ─────────────────────────────────────────────
void updateServo() {
  // Choose interval based on state
  uint32_t interval;
  int      step;
  if (g_state == ST_MISUSE) {
    interval = SERVO_FAST_MS;
    step     = SERVO_FAST_STEP;
  } else {
    interval = SERVO_SWEEP_MS;
    step     = SERVO_SWEEP_STEP;
  }

  if (millis() - g_servoLastMove < interval) return;
  g_servoLastMove = millis();

  // ── LOCKED: slew smoothly toward lock angle then hold ──
  if (g_servoLocked) {
    if (g_servoAngle < g_lockAngle) {
      g_servoAngle = min(g_servoAngle + SERVO_SLEW_STEP, g_lockAngle);
      survServo.write(g_servoAngle);
    } else if (g_servoAngle > g_lockAngle) {
      g_servoAngle = max(g_servoAngle - SERVO_SLEW_STEP, g_lockAngle);
      survServo.write(g_servoAngle);
    }
    // At target: hold, no write needed
    return;
  }

  // ── SWEEP: bounces between SERVO_SWEEP_MIN and SERVO_SWEEP_MAX ──
  g_servoAngle += (g_servoDir > 0 ? step : -step);

  if (g_servoAngle >= SERVO_SWEEP_MAX) {
    g_servoAngle = SERVO_SWEEP_MAX;
    g_servoDir   = -1;
  } else if (g_servoAngle <= SERVO_SWEEP_MIN) {
    g_servoAngle = SERVO_SWEEP_MIN;
    g_servoDir   = 1;
  }

  survServo.write(g_servoAngle);
}

// ─────────────────────────────────────────────
//  MOISTURE — filtered, non-blocking
// ─────────────────────────────────────────────
void updateMoisture() {
  if (millis() - g_moistLastTime < MOISTURE_INTERVAL) return;
  g_moistLastTime = millis();

  int raw = analogRead(PIN_MOISTURE);
  g_moistRaw = raw;   // cache for Serial Plotter

  if      (raw < MOISTURE_WET_THR) { g_moistWetCnt++; g_moistDryCnt = 0; }
  else if (raw > MOISTURE_DRY_THR) { g_moistDryCnt++; g_moistWetCnt = 0; }

  if (!g_isWet && g_moistWetCnt >= MOISTURE_SAMPLES) {
    g_isWet      = true;
    g_moistWetCnt = 0;
    if (g_state != ST_OWNER_MODE && g_state != ST_MISUSE) {
      changeState(ST_WATER_ALERT);
    }
  } else if (g_isWet && g_moistDryCnt >= MOISTURE_SAMPLES) {
    g_isWet      = false;
    g_moistDryCnt = 0;
  }
}

// ─────────────────────────────────────────────
//  BUTTON — debounced, long/short press
// ─────────────────────────────────────────────
void updateButton() {
  bool raw = digitalRead(PIN_BUTTON);

  if (raw != g_btnLastRaw) {
    g_btnDebTime = millis();
    g_btnLastRaw = raw;
  }
  if (millis() - g_btnDebTime < BTN_DEBOUNCE_MS) return;

  if (g_btnStable != raw) {
    g_btnStable = raw;

    if (g_btnStable == LOW) {          // just pressed
      g_btnPressStart = millis();
      g_btnActive     = true;
      g_longHandled   = false;
    } else {                           // just released
      if (g_btnActive && !g_longHandled) {
        // Short press while armed → MISUSE
        if (g_state != ST_OWNER_MODE) {
          changeState(ST_MISUSE);
        }
        // In owner mode: ignored (owner interacting normally)
      }
      g_btnActive = false;
    }
  }

  // Detect long press while held
  if (g_btnStable == LOW && g_btnActive && !g_longHandled) {
    if (millis() - g_btnPressStart >= BTN_LONG_PRESS_MS) {
      g_longHandled = true;
      if (g_state == ST_OWNER_MODE) {
        btSend("STATUS:OWNER MODE OFF");
        changeState(ST_IDLE);
      } else {
        changeState(ST_OWNER_MODE);
      }
    }
  }
}

// ─────────────────────────────────────────────
//  BUZZER — non-blocking pattern player
// ─────────────────────────────────────────────
void triggerBuzzer(uint8_t beeps, uint32_t onMs, uint32_t offMs) {
  g_buzTotal = beeps;
  g_buzCount = beeps;
  g_buzOnMs  = onMs;
  g_buzOffMs = offMs;
  g_buzOn    = true;
  g_buzLast  = millis();
  digitalWrite(PIN_BUZZER, HIGH);
}

void stopBuzzer() {
  g_buzCount = 0;
  g_buzOn    = false;
  digitalWrite(PIN_BUZZER, LOW);
}

void updateBuzzer() {
  if (g_buzCount == 0) return;
  uint32_t now = millis();

  if (g_buzOn) {
    if (now - g_buzLast >= g_buzOnMs) {
      digitalWrite(PIN_BUZZER, LOW);
      g_buzOn  = false;
      g_buzLast = now;
      g_buzCount--;
      // Loop continuously for sustained alert states
      if (g_buzCount == 0 &&
          (g_state == ST_ALERT       ||
           g_state == ST_WATER_ALERT ||
           g_state == ST_SURV_ALERT)) {
        g_buzCount = g_buzTotal;
      }
    }
  } else {
    if (now - g_buzLast >= g_buzOffMs && g_buzCount > 0) {
      digitalWrite(PIN_BUZZER, HIGH);
      g_buzOn  = true;
      g_buzLast = now;
    }
  }
}

// ─────────────────────────────────────────────
//  LCD — flicker-free content-diff refresh
// ─────────────────────────────────────────────
void updateLCD() {
  if (millis() - g_lcdLast < LCD_REFRESH_MS) return;
  g_lcdLast = millis();

  char r0[17], r1[17];
  DateTime now = rtc.now();

  // ===== TIME =====
  snprintf(r0, sizeof(r0), "%02d:%02d:%02d",
           now.hour(),
           now.minute(),
           now.second());

  // ===== SUBJECT / STATUS =====
  if (g_state == ST_IDLE) {

    int h = now.hour();
    const char* meeting = "No Meeting";

    // Office meeting schedule
if (h >= 9 && h < 10)
  meeting = "Team Meeting";
else if (h >= 10 && h < 11)
  meeting = "Client Call";
else if (h >= 11 && h < 12)
  meeting = "Project Review";
else if (h >= 12 && h < 13)
  meeting = "Lunch Break";
else if (h >= 14 && h < 15)
  meeting = "HR Meeting";
else if (h >= 15 && h < 16)
  meeting = "Board Meeting";
else if (h >= 16 && h < 17)
  meeting = "Daily Report";
    snprintf(r1, sizeof(r1), "%s", meeting);

  }
  else if (g_state == ST_ALERT) {
    snprintf(r1, sizeof(r1), "ZIP OPEN ALERT");
  }
  else if (g_state == ST_WATER_ALERT) {
    snprintf(r1, sizeof(r1), "WATER DETECTED");
  }
  else if (g_state == ST_OWNER_MODE) {
    snprintf(r1, sizeof(r1), "OWNER MODE");
  }
  else if (g_state == ST_MISUSE) {
    snprintf(r1, sizeof(r1), "UNAUTH ACCESS");
  }
  else if (g_state == ST_SURV_ALERT) {
    snprintf(r1, sizeof(r1), "PERSON DETECT");
  }

  // ===== Flicker-free LCD =====
  if (strcmp(r0, g_lcd0) != 0) {
    lcd.setCursor(0, 0);
    lcd.print("                ");
    lcd.setCursor(0, 0);
    lcd.print(r0);

    strncpy(g_lcd0, r0, 16);
    g_lcd0[16] = '\0';
  }

  if (strcmp(r1, g_lcd1) != 0) {
    lcd.setCursor(0, 1);
    lcd.print("                ");
    lcd.setCursor(0, 1);
    lcd.print(r1);

    strncpy(g_lcd1, r1, 16);
    g_lcd1[16] = '\0';
  }
}

// ─────────────────────────────────────────────
//  SERIAL PLOTTER — testing / calibration only
// ─────────────────────────────────────────────
// Prints "label:value" pairs on one line, which the Arduino IDE's
// Serial Plotter (Tools > Serial Plotter) auto-detects and draws as
// separate, labeled traces — handy for watching sensor thresholds
// live while you tune DIST_CLOSED_CM, SURV_DETECT_CM, MOISTURE_WET_THR, etc.
//
// HOW TO USE:
//   1. Make sure ENABLE_SERIAL_PLOTTER is set to 1 (near the top of the file).
//   2. Upload, then open Tools > Serial Plotter (NOT the regular Serial Monitor).
//   3. Set the plotter's baud rate to 9600 to match Serial.begin(9600).
//   4. Watch BagDist_cm / SurvDist_cm / Moisture move as you open the bag,
//      wave a hand in front of the turret sensor, or touch the moisture pins.
//   5. When done testing, set ENABLE_SERIAL_PLOTTER back to 0 to restore
//      normal plain-text Serial Monitor logging.
//
// State/flag values are scaled up (*10 / *100) purely so they're visible
// on the same graph as the 0-300 cm distance traces instead of hugging
// the bottom axis at 0-5.
void updatePlotter() {
  if (millis() - g_plotterLast < PLOTTER_INTERVAL_MS) return;
  g_plotterLast = millis();

  Serial.print("BagDist_cm:");   Serial.print(g_bagDistCM);
  Serial.print(",SurvDist_cm:"); Serial.print(g_survDistCM);
  Serial.print(",Moisture:");    Serial.print(g_moistRaw);
  Serial.print(",ServoAngle:");  Serial.print(g_servoAngle);
  Serial.print(",State_x10:");   Serial.print(g_state * 10);
  Serial.print(",BagOpen_x100:");    Serial.print(g_bagOpen    ? 100 : 0);
  Serial.print(",PersonNear_x100:"); Serial.print(g_personNear ? 100 : 0);
  Serial.print(",Wet_x100:");        Serial.print(g_isWet      ? 100 : 0);
  Serial.println();
}

// ─────────────────────────────────────────────
//  HELPERS
// ─────────────────────────────────────────────

/*
 * measureCM — reusable for any HC-SR04 pair.
 * The two sensors have staggered poll intervals (80 ms vs 120 ms)
 * so their pulseIn calls never overlap. Returns -1 on timeout/noise.
 */
long measureCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long dur = pulseIn(echo, HIGH, 25000UL);  // 25 ms timeout
  if (dur == 0) return -1;
  return dur / 58L;
}

/*
 * btSend — sends a UTF-8 alert string over BLE (Notify) and Serial.
 *
 * ArduinoBLE's BLECharacteristic::writeValue() updates the value
 * AND automatically sends a Notify to any subscribed central, so
 * the phone receives it instantly without polling.
 *
 * Messages longer than BLE_MSG_MAX_LEN are silently truncated by
 * the library; all current messages are well within the limit.
 */
void btSend(const char* msg) {
  Serial.println(msg);                   // always mirror to Serial
  if (g_bleConnected) {
    alertChar.writeValue(msg);           // BLE notify → phone
  }
}

// Full-clear LCD write (used only in setup / error)
void lcdWrite(const char* r0, const char* r1) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(r0);
  lcd.setCursor(0, 1); lcd.print(r1);
  strncpy(g_lcd0, r0, 16); g_lcd0[16] = '\0';
  strncpy(g_lcd1, r1, 16); g_lcd1[16] = '\0';
}
