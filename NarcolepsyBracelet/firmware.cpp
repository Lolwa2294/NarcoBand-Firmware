// Narcolepsy bracelet firmware — Seeed XIAO ESP32-C3, NimBLE-Arduino 2.x.
// BLE peripheral implementing ios-app/BLE-PROTOCOL.md (v1): 9-byte sensor packet notified
// at 1 Hz, 2-byte control commands, on-device sleep detector, vibration motor.
// v2 (SCREENING-PROTOCOL.md): narcolepsy screening engine (nap test, sleep stages, SOREMP,
// cataplexy-like events, risk score) on a 20-byte characteristic, plus demo replays.
// v3: Bluetooth text console (Nordic UART service) so any phone terminal app, e.g.
// Bluefruit Connect > UART, shows readable results and sends one-letter commands.
// Wristband build: MAX30102 (I2C) for heart rate, MPU-6050, DS18B20 on D0, Grove GSR on D1.
// Libraries: NimBLE-Arduino 2.x, OneWire, DallasTemperature. No MAX3010x library needed.

#include <Arduino.h>
#include <stdarg.h>
#include <Wire.h>
#include <NimBLEDevice.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#include "config.h"
#include "packet.h"
#include "heart_rate.h"
#include "sleep_detector.h"
#include "screening.h"
#include "scenario.h"

// ======================= State =======================

static NimBLEServer* server = nullptr;
static NimBLECharacteristic* sensorChr = nullptr;
static NimBLECharacteristic* screenChr = nullptr;
static NimBLECharacteristic* uartTx = nullptr;      // phone text console, band -> phone
static volatile uint32_t connectedAt = 0;          // send the command list shortly after a connect
static bool phoneLines = true;                     // per-second status line on the phone ('q' toggles)

// Nordic UART service: understood by Bluefruit Connect (UART), nRF Connect, nRF Toolbox, LightBlue.
static const char* NUS_SERVICE = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* NUS_RX      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";   // phone writes commands here
static const char* NUS_TX      = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";   // band notifies text here
constexpr uint8_t CMD_HELP = 0xF0, CMD_TOGGLE_LINES = 0xF1;               // console-only opcodes
static QueueHandle_t commandQueue;      // BLE callback -> loop(); no delays in the BLE task
static uint8_t seq = 0;
static char deviceName[16];

struct Readings { int hr = 0; float tempC = 0, condUS = 0; int movement = 0; bool movementValid = false;
                  int battery = 0; bool charging = false; };

static SleepDetector<BASELINE_WINDOW_S> sleepDetector(
    SLEEP_HR_DROP, SLEEP_STILL_MAX, SLEEP_STILL_SECONDS, WAKE_MOVEMENT_MIN, BASELINE_MIN_S, ACK_GRACE_S);

// Screening: one engine for the wearer, a separate one for demo replays, so a replay
// never disturbs the live session.
static nb::NarcoScreen liveScreen, replayScreen;
static nb::ScenarioPlayer player;
static bool viewReplay = false;            // true from a replay command until stop / next command
static uint8_t replaySpeed = REPLAY_SPEED_DEFAULT;
static uint8_t screenSeq = 0;
static void serialCommand(int c);

// ======================= Vibration motor =======================

class Motor {
 public:
  enum class Mode { Off, Alert, Buzz, Pulses };
  void begin() { pinMode(PIN_MOTOR, OUTPUT); set(false); }
  void alert(bool local) { mode_ = Mode::Alert; start_ = millis(); local_ = local; }
  void buzz(uint32_t ms) { mode_ = Mode::Buzz; start_ = millis(); buzzMs_ = ms; local_ = false; }
  void pulses(uint8_t n, uint16_t onMs, uint16_t offMs) { mode_ = Mode::Pulses; start_ = millis(); count_ = n; on_ms_ = onMs; off_ms_ = offMs; local_ = false; }
  void stop() { mode_ = Mode::Off; set(false); }
  bool busy() const { return mode_ != Mode::Off; }
  bool alertIsLocal() const { return mode_ == Mode::Alert && local_; }
  // True while the motor runs or just stopped (its vibration shows up on the IMU).
  bool disturbsImu() const { return on_ || millis() - offAt_ < 250; }

  void update() {
    const uint32_t t = millis() - start_;
    switch (mode_) {
      case Mode::Off: set(false); break;
      case Mode::Alert: set(t % (ALERT_ON_MS + ALERT_OFF_MS) < ALERT_ON_MS); break;
      case Mode::Buzz: if (t < buzzMs_) set(true); else stop(); break;
      case Mode::Pulses: {
        const uint32_t period = (uint32_t)on_ms_ + off_ms_;
        if (t / period >= count_) stop(); else set(t % period < on_ms_);
        break;
      }
    }
  }

 private:
  void set(bool on) {
    if (on == on_) return;
    on_ = on; digitalWrite(PIN_MOTOR, on ? HIGH : LOW);
    if (!on) offAt_ = millis();
  }
  Mode mode_ = Mode::Off;
  bool on_ = true, local_ = false;   // on_=true so begin() drives the pin low once
  uint32_t start_ = 0, buzzMs_ = 0, offAt_ = 0;
  uint8_t count_ = 0; uint16_t on_ms_ = 0, off_ms_ = 0;
};
static Motor motor;

// ======================= BLE =======================

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo& info) override {
    Serial.printf("[ble] connected %s\n", info.getAddress().toString().c_str());
    connectedAt = millis() | 1;
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
    Serial.printf("[ble] disconnected (reason %d), advertising\n", reason);
  }
};

class ControlCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() == 0) return;
    uint8_t cmd[2] = {v.data()[0], (uint8_t)(v.size() > 1 ? v.data()[1] : 0)};
    xQueueSend(commandQueue, cmd, 0);
  }
};

// One-letter commands, shared by the USB Serial Monitor and the phone console.
static bool charToCmd(int c, uint8_t& op, uint8_t& arg) {
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  arg = 0;
  switch (c) {
    case 'n': op = nb::CMD_START_NAP_TEST; return true;
    case 'h': op = nb::CMD_REPLAY; arg = 0; return true;
    case 'r': op = nb::CMD_REPLAY; arg = 1; return true;
    case 'x': op = nb::CMD_STOP_TEST; return true;
    case 'z': op = nb::CMD_RESET_SESSION; return true;
    case 'b': op = nb::CMD_BUZZ; arg = 30; return true;            // 300 ms test buzz
    case 'a': op = nb::CMD_ACK_AWAKE; return true;
    case '?': op = CMD_HELP; return true;
    case 'q': op = CMD_TOGGLE_LINES; return true;
    case '1': case '2': case '3': case '4': case '5': case '6':
      op = nb::CMD_REPLAY_SPEED; arg = (uint8_t)((c - '0') * 10); return true;
    default: return false;
  }
}

class UartRxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    for (size_t i = 0; i < v.size(); ++i) {
      uint8_t cmd[2];
      if (charToCmd(v.data()[i], cmd[0], cmd[1])) xQueueSend(commandQueue, cmd, 0);
    }
  }
};

// ---- text output: USB Serial and the phone console ----
static char uartBuf[3072];
static size_t uartHead = 0, uartTail = 0;
static void uartWrite(const char* s) {
  while (*s) {
    const size_t next = (uartHead + 1) % sizeof uartBuf;
    if (next == uartTail) return;                  // full: drop the rest rather than block
    uartBuf[uartHead] = *s++; uartHead = next;
  }
}
// Sends queued text in 20-byte notifications (fits every phone's default MTU), paced so the
// BLE stack never runs out of buffers.
static void uartPump() {
  static uint32_t last = 0;
  if (millis() - last < 20) return;
  last = millis();
  if (!uartTx || !server || server->getConnectedCount() == 0) { uartTail = uartHead; return; }
  for (int k = 0; k < 2 && uartTail != uartHead; ++k) {
    uint8_t chunk[20]; size_t n = 0;
    while (n < sizeof chunk && uartTail != uartHead) { chunk[n++] = (uint8_t)uartBuf[uartTail]; uartTail = (uartTail + 1) % sizeof uartBuf; }
    uartTx->setValue(chunk, n);
    uartTx->notify();
  }
}
static void say(const char* fmt, ...) {            // both outputs
  char line[220]; va_list ap; va_start(ap, fmt); vsnprintf(line, sizeof line, fmt, ap); va_end(ap);
  Serial.print(line); uartWrite(line);
}
static void phone(const char* fmt, ...) {          // phone console only
  char line[220]; va_list ap; va_start(ap, fmt); vsnprintf(line, sizeof line, fmt, ap); va_end(ap);
  uartWrite(line);
}
static void printHelp() {
  say("\n== Narcolepsy band %s ==\n", FIRMWARE_VERSION);
  say("r  narcolepsy demo   h  healthy demo\n");
  say("n  20-min nap test   x  stop / live\n");
  say("z  reset score       b  buzz test\n");
  say("a  I'm awake         q  status lines on/off\n");
  say("1-6 demo speed x10   ?  this list\n");
  say("Demo replays use synthetic data. Not a medical device.\n\n");
}

static void setupBle() {
  const uint64_t mac = ESP.getEfuseMac();  // byte 0 of the MAC is the lowest byte
  snprintf(deviceName, sizeof deviceName, "NB-C3-%02X%02X", (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  NimBLEDevice::init(deviceName);

  server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  server->advertiseOnDisconnect(true);

  NimBLEService* svc = server->createService(nb::SERVICE_UUID);
  sensorChr = svc->createCharacteristic(nb::SENSOR_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  screenChr = svc->createCharacteristic(nb::SCREEN_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* ctl = svc->createCharacteristic(nb::CONTROL_UUID, NIMBLE_PROPERTY::WRITE);
  ctl->setCallbacks(new ControlCallbacks());
  svc->start();

  NimBLEService* nus = server->createService(NUS_SERVICE);
  uartTx = nus->createCharacteristic(NUS_TX, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* rx = nus->createCharacteristic(NUS_RX, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new UartRxCallbacks());
  nus->start();

  NimBLEService* dis = server->createService("180A");
  dis->createCharacteristic("2A24", NIMBLE_PROPERTY::READ)->setValue(MODEL_NAME);
  dis->createCharacteristic("2A26", NIMBLE_PROPERTY::READ)->setValue(FIRMWARE_VERSION);
  dis->start();

  // 128-bit UUID (18 B) + flags (3 B) leave no room for the name in 31 bytes,
  // so the name goes in the scan response (iOS scans actively and reads it).
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData advData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(NimBLEUUID(nb::SERVICE_UUID));
  NimBLEAdvertisementData scanData;
  scanData.setName(deviceName);
  adv->enableScanResponse(true);  // must precede the setters (it clears the "data set" flag)
  adv->setAdvertisementData(advData);
  adv->setScanResponseData(scanData);
  adv->setMinInterval(160);  // 100 ms (units of 0.625 ms)
  adv->setMaxInterval(400);  // 250 ms
  adv->start();
  Serial.printf("[ble] advertising as %s\n", deviceName);
}

static bool phoneConnected() { return server && server->getConnectedCount() > 0; }

// ======================= Sensors =======================

#if !SIMULATE

static HeartRateDetector hrDetector(HR_MIN_BPM, HR_MAX_BPM, HR_MIN_AMPLITUDE, HR_TIMEOUT_MS);
static OneWire oneWire(PIN_ONEWIRE);
static DallasTemperature ds18b20(&oneWire);
static DeviceAddress tempAddr;
static bool tempOk = false, mpuOk = false, ppgOk = false;
static float lastTempC = 0;

// --- I2C helpers (shared bus: MAX30102 0x57, MPU-6050 0x68) ---
static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static int i2cRead8(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)addr, 1) != 1) return -1;
  return Wire.read();
}

// --- MAX30102 (raw registers, no library) ---
// SpO2 mode (red + IR), 400 Hz averaged by 4 = 100 samples/s, 18-bit, 16384 nA range.
// Same settings as the test sketch: setup(0x7F, 4, 2, 400, 411, 16384).
static uint32_t ppgClockMs = 0;   // advances 10 ms per sample, so beat timing follows the sensor clock
static uint32_t lastPpgAt = 0, lastIr = 0;
static uint8_t ppgLed = PPG_LED_CURRENT;
static bool ppgWasOnSkin = false;

static bool ppgBegin() {
  if (i2cRead8(MAX_ADDR, 0xFF) != 0x15) return false;          // part ID
  i2cWrite(MAX_ADDR, 0x09, 0x40);                              // reset
  for (int i = 0; i < 20 && (i2cRead8(MAX_ADDR, 0x09) & 0x40); ++i) delay(5);
  return i2cWrite(MAX_ADDR, 0x08, 0x50)                        // FIFO: average 4, rollover on
      && i2cWrite(MAX_ADDR, 0x0A, 0x6F)                        // 16384 nA, 400 Hz, 411 us pulses
      && i2cWrite(MAX_ADDR, 0x0C, ppgLed)                      // red LED
      && i2cWrite(MAX_ADDR, 0x0D, ppgLed)                      // IR LED
      && i2cWrite(MAX_ADDR, 0x04, 0) && i2cWrite(MAX_ADDR, 0x05, 0) && i2cWrite(MAX_ADDR, 0x06, 0)
      && i2cWrite(MAX_ADDR, 0x09, 0x03);                       // SpO2 mode: red + IR
}

// Reads every sample waiting in the 32-deep FIFO. Each sample is 6 bytes: red (3) then IR (3).
static void samplePpg() {
  if (!ppgOk) return;
  const int wr = i2cRead8(MAX_ADDR, 0x04), ovf = i2cRead8(MAX_ADDR, 0x05), rd = i2cRead8(MAX_ADDR, 0x06);
  if (wr < 0 || rd < 0) return;
  int n = (wr - rd) & 0x1F;
  if (n == 0 && ovf > 0) n = 32;                               // FIFO full (pointers wrapped)
  while (n > 0) {
    const int chunk = n > 16 ? 16 : n;                         // 96 bytes fits the I2C buffer
    Wire.beginTransmission(MAX_ADDR); Wire.write(0x07);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MAX_ADDR, chunk * 6) != chunk * 6) return;
    for (int i = 0; i < chunk; ++i) {
      uint8_t b[6];
      for (int k = 0; k < 6; ++k) b[k] = Wire.read();
      const uint32_t ir = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFF;
      lastIr = ir;
      ppgClockMs += PPG_SAMPLE_MS;
      hrDetector.addSample(-(float)ir, ppgClockMs);            // more blood = less IR: invert so beats are peaks
    }
    lastPpgAt = millis();
    n -= chunk;
  }
}

static bool ppgContact() { return ppgOk && lastIr >= PPG_CONTACT_IR && millis() - lastPpgAt < 1000; }

// Once a second: restart the pulse filter when the sensor goes back on skin, and nudge the LED
// brightness so the IR level stays between PPG_IR_LOW and PPG_IR_HIGH (works for any skin).
static void ppgManage() {
  const bool onSkin = ppgContact();
  if (onSkin && !ppgWasOnSkin) hrDetector.restart(ppgClockMs);
  ppgWasOnSkin = onSkin;
  static uint32_t lastAdjust = 0;
  if (!PPG_LED_AUTO || !onSkin || millis() - lastAdjust < 2000) return;
  lastAdjust = millis();
  const float level = hrDetector.dcLevel();
  uint8_t next = ppgLed;
  if (level > PPG_IR_HIGH && ppgLed > 0x10) next = ppgLed - 0x10;
  else if (level < PPG_IR_LOW && ppgLed < 0xEF) next = ppgLed + 0x10;
  if (next != ppgLed) {
    ppgLed = next;
    i2cWrite(MAX_ADDR, 0x0C, ppgLed); i2cWrite(MAX_ADDR, 0x0D, ppgLed);
    hrDetector.restart(ppgClockMs);
  }
}
static const char* ppgQualityName() {
  if (!ppgContact()) return "no contact";
  switch (hrDetector.quality(ppgClockMs)) {
    case HeartRateDetector::Quality::Good: return "good";
    case HeartRateDetector::Quality::Noisy: return "moving";
    case HeartRateDetector::Quality::Weak: return "weak";
    case HeartRateDetector::Quality::Searching: return "finding";
    default: return "none";
  }
}
static float currentRmssd() { return ppgContact() ? hrDetector.rmssd() : 0; }

// --- MPU-6050 (raw registers, no library; also works with MPU-6500 clones) ---
static bool mpuWrite(uint8_t reg, uint8_t val) { return i2cWrite(MPU_ADDR, reg, val); }
static bool mpuBegin() {
  if (!mpuWrite(0x6B, 0x80)) return false;   // PWR_MGMT_1: reset
  delay(100);
  return mpuWrite(0x6B, 0x01)    // wake, gyro clock
      && mpuWrite(0x1A, 0x04)    // CONFIG: DLPF ~20 Hz
      && mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: ±2 g (16384 LSB/g)
}
static bool mpuReadAccelG(float& ax, float& ay, float& az) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;
  int16_t r[3];
  for (int i = 0; i < 3; ++i) { const uint8_t hi = Wire.read(), lo = Wire.read(); r[i] = (int16_t)((hi << 8) | lo); }
  ax = r[0] / 16384.0f; ay = r[1] / 16384.0f; az = r[2] / 16384.0f;
  return true;
}

// Movement: RMS of |a| minus its slow average (gravity), over one second, scaled to 0..100.
static float gravityG = 1.0f, moveSumSq = 0;
static uint32_t moveN = 0;
static int lastMovement = 0;

static void sampleImu() {
  float ax, ay, az;
  if (!mpuOk || !mpuReadAccelG(ax, ay, az)) return;
  const float mag = sqrtf(ax * ax + ay * ay + az * az);
  gravityG += 0.05f * (mag - gravityG);
  if (motor.disturbsImu()) return;  // don't count our own vibration
  const float d = mag - gravityG;
  moveSumSq += d * d; ++moveN;
}

// GSR: calibrated millivolts converted to the 10-bit, 3.3 V scale the Seeed formula expects.
static float gsrSum = 0; static uint32_t gsrN = 0;
static void sampleGsr() { gsrSum += analogReadMilliVolts(PIN_GSR) * (1024.0f / 3300.0f); ++gsrN; }

static float conductanceFromRaw10(float raw) {
  if (raw >= GSR_OPEN_RAW10 - 1) return 0;                              // open electrodes
  const float ohms = ((1024.0f + 2.0f * raw) * 10000.0f) / (GSR_OPEN_RAW10 - raw);
  return ohms > 0 ? 1e6f / ohms * GSR_GAIN : 0;
}

static void setupSensors() {
  analogReadResolution(12);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);

  // DS18B20 first, before the MAX30102 LEDs start pulsing on the shared supply.
  ds18b20.begin();
  tempOk = ds18b20.getAddress(tempAddr, 0);
  if (tempOk) {
    ds18b20.setResolution(tempAddr, 11);          // 0.125 °C, 375 ms conversion
    ds18b20.setWaitForConversion(false);
    ds18b20.requestTemperaturesByAddress(tempAddr);
  }

  mpuOk = mpuBegin();
  ppgOk = ppgBegin();
  if (PIN_CHARGE_SENSE >= 0) pinMode(PIN_CHARGE_SENSE, INPUT);
  Serial.printf("[sensors] MAX30102 %s, MPU-6050 %s, DS18B20 %s\n",
                ppgOk ? "ok" : "MISSING", mpuOk ? "ok" : "MISSING", tempOk ? "ok" : "MISSING");
}

static void sampleFast() {
  while (Serial.available()) serialCommand(Serial.read());
  static uint32_t lastPpg = 0, lastImu = 0, lastGsr = 0;
  const uint32_t ms = millis();
  if (ms - lastPpg >= PPG_POLL_MS) { lastPpg = ms; samplePpg(); }
  if (ms - lastImu >= IMU_PERIOD_MS) { lastImu = ms; sampleImu(); }
  if (ms - lastGsr >= GSR_PERIOD_MS) { lastGsr = ms; sampleGsr(); }
}

static int batteryPercent(float mv) {
  static const uint16_t table[][2] = {  // LiPo resting voltage -> %
      {4200, 100}, {4110, 90}, {4020, 80}, {3950, 70}, {3870, 60}, {3840, 50},
      {3800, 40}, {3770, 30}, {3730, 20}, {3690, 10}, {3610, 5}, {3400, 0}};
  if (mv >= table[0][0]) return 100;
  for (size_t i = 1; i < sizeof table / sizeof table[0]; ++i)
    if (mv >= table[i][0])
      return table[i][1] + (int)((mv - table[i][0]) * (table[i - 1][1] - table[i][1]) / (table[i - 1][0] - table[i][0]));
  return 0;
}

static Readings readAll() {
  Readings r;
  ppgManage();
  r.hr = ppgContact() ? hrDetector.bpm(ppgClockMs) : 0;

  if (tempOk) {
    float c = DEVICE_DISCONNECTED_C;
    for (int i = 0; i < 3 && c == DEVICE_DISCONNECTED_C; ++i) c = ds18b20.getTempC(tempAddr);  // re-read if corrupted
    if (c > -100 && c != 85.0f) lastTempC = c * TEMP_GAIN + TEMP_OFFSET_C;
    ds18b20.requestTemperaturesByAddress(tempAddr);  // async, ready by the next packet
  }
  r.tempC = lastTempC;

  r.condUS = gsrN ? conductanceFromRaw10(gsrSum / gsrN) : 0;
  gsrSum = 0; gsrN = 0;

  r.movementValid = mpuOk && moveN > 0;
  if (moveN) lastMovement = (int)lroundf(fminf(sqrtf(moveSumSq / moveN) / MOVE_FULL_SCALE_G, 1.0f) * 100);
  moveSumSq = 0; moveN = 0;
  r.movement = lastMovement;

  if (HAS_BATTERY_DIVIDER) {
    uint32_t mv = 0;
    for (int i = 0; i < 16; ++i) mv += analogReadMilliVolts(PIN_BATTERY);
    const float vbat = mv / 16.0f * BATTERY_DIVIDER;
    static float vbatSmoothed = 0;
    vbatSmoothed = vbatSmoothed == 0 ? vbat : vbatSmoothed + 0.1f * (vbat - vbatSmoothed);
    r.battery = vbatSmoothed < 2500 ? 100 : batteryPercent(vbatSmoothed);  // USB only
  } else {
    r.battery = 100;
  }
  r.charging = PIN_CHARGE_SENSE >= 0 && digitalRead(PIN_CHARGE_SENSE) == HIGH;
  return r;
}

#else  // ======================= SIMULATE =======================
// Fake physiology that walks through awake -> drowsy -> asleep -> awake, so the real sleep
// detector raises the flag on its own. Serial commands: 's' = start dozing now, 'w' = wake.

enum class SimPhase { Awake, Dozing, Waking };
static SimPhase simPhase = SimPhase::Awake;
static uint32_t simPhaseStart = 0;           // seconds
static uint32_t simSeconds = 0;
static uint32_t simAwakeSeconds = 180;       // first doze after 3 min (baseline needs 2 min)
static float simBattery = 86;

static void simSetPhase(SimPhase p) { simPhase = p; simPhaseStart = simSeconds;
  Serial.printf("[sim] phase -> %s\n", p == SimPhase::Awake ? "awake" : p == SimPhase::Dozing ? "dozing" : "waking"); }
static float noise(float a) { return a * ((float)random(-1000, 1001) / 1000.0f); }

static void setupSensors() { randomSeed(esp_random()); Serial.println("[sim] SIMULATE build: no sensors read"); }
static float currentRmssd() { return 35 + noise(5); }
static const char* ppgQualityName() { return "sim"; }
static void sampleFast() {
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == 's') simSetPhase(SimPhase::Dozing);
    else if (c == 'w') simSetPhase(SimPhase::Waking);
    else serialCommand(c);
  }
}

static Readings readAll() {
  Readings r;
  ++simSeconds;
  const uint32_t t = simSeconds - simPhaseStart;
  switch (simPhase) {
    case SimPhase::Awake:
      r.hr = (int)lroundf(72 + 3 * sinf(simSeconds / 20.0f) + noise(2));
      r.movement = 10 + (int)(15 + noise(15));
      if (t >= simAwakeSeconds) { simAwakeSeconds = 300; simSetPhase(SimPhase::Dozing); }
      break;
    case SimPhase::Dozing: {  // HR falls to ~57 over 20 s, no movement
      const float k = fminf(t / 20.0f, 1.0f);
      r.hr = (int)lroundf(72 - 15 * k + noise(1));
      r.movement = (int)fabsf(noise(2));
      if (t >= 120) simSetPhase(SimPhase::Waking);  // nobody acknowledged: wake up on our own
      break;
    }
    case SimPhase::Waking:
      r.hr = 78 + (int)noise(3);
      r.movement = 45 + (int)noise(10);
      if (t >= 5) simSetPhase(SimPhase::Awake);
      break;
  }
  const bool dozing = simPhase == SimPhase::Dozing;
  r.tempC = 33.5f + (dozing ? fminf(t / 60.0f, 1.0f) * 0.3f : 0) + noise(0.05f);
  r.condUS = (dozing ? 3.2f : 4.0f) + 0.3f * sinf(simSeconds / 45.0f) + noise(0.05f);
  r.movementValid = !motor.disturbsImu();
  simBattery = simBattery > 5 ? simBattery - 0.002f : 86;  // ~1 % per 8 min
  r.battery = (int)simBattery;
  r.charging = false;
  return r;
}
#endif

// ======================= Commands =======================

static void handleCommand(uint8_t op, uint8_t arg) {
  switch (op) {
    case nb::CMD_STOP_VIBRATION:  motor.stop(); break;
    case nb::CMD_ALERT_VIBRATION: motor.alert(false); break;
    case nb::CMD_BUZZ:            motor.buzz(arg ? arg * 10u : BUZZ_DEFAULT_MS); break;
    case nb::CMD_ACK_AWAKE:
      motor.stop();
      sleepDetector.acknowledge();
#if SIMULATE
      simSetPhase(SimPhase::Waking);
#endif
      break;
    case nb::CMD_START_NAP_TEST:
      player.stop(); viewReplay = false;
      liveScreen.startTest((uint16_t)(arg ? arg : NAP_TEST_MAX_WAIT_MIN) * 60);
      say("[screen] NAP TEST started: lie down, eyes closed, up to %u min\n", arg ? arg : NAP_TEST_MAX_WAIT_MIN);
      break;
    case nb::CMD_STOP_TEST:
      liveScreen.stopTest(); player.stop(); viewReplay = false;
      say("[screen] stopped, back to live monitoring\n");
      break;
    case nb::CMD_REPLAY:
      replayScreen.resetSession();
      replayScreen.startTest(NAP_TEST_MAX_WAIT_MIN * 60);
      player.start(arg ? nb::Scenario::Narcolepsy : nb::Scenario::Healthy);
      viewReplay = true;
      say("[screen] DEMO (synthetic data): %s nap at %ux\n", arg ? "narcolepsy-like" : "healthy", replaySpeed);
      break;
    case nb::CMD_RESET_SESSION:
      liveScreen.resetSession(); player.stop(); viewReplay = false;
      say("[screen] session reset: score back to 0\n");
      break;
    case nb::CMD_REPLAY_SPEED:
      replaySpeed = arg < 1 ? 1 : (arg > 60 ? 60 : arg);
      say("[screen] demo speed %ux\n", replaySpeed);
      break;
    case CMD_HELP: printHelp(); return;
    case CMD_TOGGLE_LINES:
      phoneLines = !phoneLines;
      say("[screen] status lines %s\n", phoneLines ? "on" : "off ('q' to turn on)");
      return;
    default: Serial.printf("[ctl] unknown opcode 0x%02X\n", op); return;
  }
  Serial.printf("[ctl] %02X %02X\n", op, arg);
}

// USB Serial Monitor: same one-letter commands as the phone console (see charToCmd).
static void serialCommand(int c) {
  uint8_t op, arg;
  if (charToCmd(c, op, arg)) handleCommand(op, arg);
}

// ======================= Screening output =======================

static const char* levelName(uint8_t l) { return l == nb::RISK_HIGH ? "HIGH" : l == nb::RISK_MODERATE ? "MODERATE" : "LOW"; }

static void screeningFeedback(uint8_t ev, bool replay, const nb::NarcoScreen& s) {
#if SCREEN_FEEDBACK
  if (motor.busy()) return;                        // never cut short an alert or an app buzz
  const bool inTest = s.testState() == nb::TestState::Waiting || s.testState() == nb::TestState::Scoring;
  if (ev & nb::EV_TEST_DONE) {
    const uint8_t l = s.riskLevel();
    if (l == nb::RISK_HIGH) motor.pulses(3, 600, 300);
    else if (l == nb::RISK_MODERATE) motor.pulses(2, 400, 300);
    else motor.pulses(1, 200, 0);
  } else if (replay || !inTest) {
    if (ev & nb::EV_SOREMP) motor.pulses(3, 150, 150);
    else if (ev & nb::EV_CATAPLEXY) motor.pulses(2, 250, 200);
    else if (ev & nb::EV_SLEEP_PREDICTED) motor.pulses(1, 150, 0);
  }
#endif
}

static void logEvents(uint8_t ev, const nb::NarcoScreen& s, bool replay) {
  const char* tag = replay ? "[demo]" : "[screen]";
  const unsigned t = s.elapsed();
  if (ev & nb::EV_CATAPLEXY)      say("%s %4us  cataplexy-like event (sudden stillness, heart rate stayed up)\n", tag, t);
  const bool scoring = s.testState() == nb::TestState::Scoring;
  const bool firstOnset = scoring && s.sleepLatency() != nb::NONE16 && t <= s.sleepLatency() + 60u + 60u;
  if ((ev & nb::EV_SLEEP_PREDICTED) && !scoring) say("%s %4us  drowsy: sleep onset predicted\n", tag, t);
  if (ev & nb::EV_SLEEP_ONSET) {
    if (firstOnset) say("%s %4us  SLEEP ONSET, latency %.1f min\n", tag, t, s.sleepLatency() / 60.0f);
    else if (scoring) say("%s %4us  back asleep\n", tag, t);
    else say("%s %4us  SLEEP ATTACK: fell asleep outside a nap test\n", tag, t);
  }
  if (ev & nb::EV_SOREMP)         say("%s %4us  SOREMP: REM-like sleep %.1f min after onset\n", tag, t, s.remLatency() / 60.0f);
  if (ev & nb::EV_TEST_DONE) {
    say("%s ===== NAP TEST RESULT %s=====\n", tag, replay ? "(synthetic demo data) " : "");
    if (s.sleepLatency() == nb::NONE16) say("%s   sleep latency : no sleep\n", tag);
    else say("%s   sleep latency : %.1f min %s\n", tag, s.sleepLatency() / 60.0f, s.sleepLatency() <= 480 ? "(short: <= 8 min)" : "(normal)");
    say("%s   SOREMP        : %s\n", tag, s.sorempThisTest() ? "YES" : "no");
    say("%s   cataplexy-like: %u   sleep attacks: %u   naps: %u   SOREMPs: %u\n", tag,
                  s.cataplexyCount(), s.sleepAttacks(), s.napsDone(), s.sorempCount());
    say("%s   RISK SCORE    : %u / 100  ->  %s\n", tag, s.risk(), levelName(s.riskLevel()));
  }
}

static void sendScreen(const nb::NarcoScreen& s, uint8_t mode, uint8_t ev, uint8_t speed) {
  const nb::ScreenPacket p = nb::encodeScreen(mode, (uint8_t)s.testState(), (uint8_t)s.stage(), s.elapsed(),
      s.sleepLatency(), s.remLatency(), s.sorempCount() + (s.testState() == nb::TestState::Scoring && s.sorempThisTest() ? 1 : 0),
      s.napsDone(), s.cataplexyCount(), s.sleepAttacks(), s.risk(), s.riskLevel(), s.rmssd(), ev, speed, screenSeq++);
  screenChr->setValue(p.b, nb::SCREEN_LEN);
  if (phoneConnected()) screenChr->notify();
}

// ======================= Main =======================

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.printf("\nNarcolepsy bracelet firmware %s%s\n", FIRMWARE_VERSION, SIMULATE ? " (SIMULATE)" : "");
  printHelp();
  commandQueue = xQueueCreate(8, 2);
  motor.begin();
  setupSensors();
  setupBle();
}

void loop() {
  uint8_t cmd[2];
  while (xQueueReceive(commandQueue, cmd, 0) == pdTRUE) handleCommand(cmd[0], cmd[1]);

  sampleFast();
  motor.update();
  uartPump();
  if (connectedAt && millis() - connectedAt > 1500) { connectedAt = 0; printHelp(); }

  static uint32_t lastPacket = 0;
  const uint32_t now = millis();
  if (now - lastPacket < PACKET_PERIOD_MS) return;
  lastPacket = now;

  Readings r = readAll();

  // ---- screening: live engine every second; replay engine runs replaySpeed steps ----
  const nb::ScreenInput liveIn{r.hr, currentRmssd(), r.movement, r.movementValid, r.condUS, r.tempC};
  const uint8_t liveEv = liveScreen.update(liveIn);
  uint8_t repEv = 0;
  nb::ScreenInput repIn{};
  if (viewReplay && player.running()) {
    for (int i = 0; i < replaySpeed && player.running(); ++i) {
      repIn = player.next();
      repEv |= replayScreen.update(repIn);
      if (repEv & nb::EV_TEST_DONE) { player.stop(); break; }
    }
  }
  const nb::NarcoScreen& shown = viewReplay ? replayScreen : liveScreen;
  const uint8_t shownEv = viewReplay ? repEv : liveEv;
  const uint8_t mode = viewReplay
      ? (player.scenario() == nb::Scenario::Narcolepsy ? nb::MODE_REPLAY_NARCOLEPSY : nb::MODE_REPLAY_HEALTHY)
      : ((liveScreen.testState() == nb::TestState::Waiting || liveScreen.testState() == nb::TestState::Scoring) ? nb::MODE_NAP_TEST : nb::MODE_LIVE);
  logEvents(shownEv, shown, viewReplay);
  screeningFeedback(shownEv, viewReplay, shown);
  if (viewReplay && repIn.hr > 0) {   // while replaying, the normal packet carries the replay's signals
    r.hr = repIn.hr; r.tempC = repIn.tempC; r.condUS = repIn.gsr; r.movement = repIn.movement;
  }

  switch (sleepDetector.update(liveIn.hr, liveIn.movement, liveIn.movementValid)) {
    case SleepDetector<BASELINE_WINDOW_S>::Event::FellAsleep:
      say("[sleep] ASLEEP detected (send 'a' if you're awake)\n");
#if LOCAL_ALERT_WHEN_DISCONNECTED
      if (!phoneConnected()) motor.alert(true);
#endif
      break;
    case SleepDetector<BASELINE_WINDOW_S>::Event::Woke:
      say("[sleep] movement: awake again\n");
      if (motor.alertIsLocal()) motor.stop();
      break;
    default: break;
  }

  const bool asleepFlag = viewReplay ? replayScreen.asleep() : sleepDetector.asleep();
  const nb::Packet p = nb::encode(r.hr, r.tempC, r.condUS, r.movement, r.battery,
                                  asleepFlag, r.charging, seq++);
  sensorChr->setValue(p.b, nb::PACKET_LEN);
  if (phoneConnected()) sensorChr->notify();
  sendScreen(shown, mode, shownEv, viewReplay ? replaySpeed : 1);

  if (viewReplay) {   // compact demo line instead of the raw sensor line
    Serial.printf("[demo] %4us  %-8s hr %3d  move %3d  gsr %4.2f | latency %s  SOREMP %s  cataplexy %u | risk %3u %s%s\n",
                  shown.elapsed(), nb::stageName(shown.stage()), r.hr, r.movement, r.condUS,
                  shown.sleepLatency() == nb::NONE16 ? "  -  " : String(shown.sleepLatency() / 60.0f, 1).c_str(),
                  shown.sorempThisTest() ? "yes" : "no ", shown.cataplexyCount(), shown.risk(), levelName(shown.riskLevel()),
                  player.running() ? "" : "  (finished: 'x' = back to live)");
    if (phoneLines)
      phone("DEMO %02u:%02u %-8s HR %d | lat %s SOREMP %s | %u %s\n", shown.elapsed() / 60, shown.elapsed() % 60,
            nb::stageName(shown.stage()), r.hr,
            shown.sleepLatency() == nb::NONE16 ? "-" : String(shown.sleepLatency() / 60.0f, 1).c_str(),
            shown.sorempThisTest() ? "yes" : "no", shown.risk(), levelName(shown.riskLevel()));
    return;
  }

  Serial.printf("hr %3d  base %5.1f  temp %5.2f  gsr %5.2f  move %3d  bat %3d  still %2lu  %s  | %-8s rmssd %3.0f risk %3u",
                r.hr, sleepDetector.baseline(), r.tempC, r.condUS, r.movement, r.battery,
                (unsigned long)sleepDetector.stillSeconds(), sleepDetector.asleep() ? "ASLEEP" : "awake ",
                nb::stageName(liveScreen.stage()), liveScreen.rmssd(), liveScreen.risk());
  if (mode == nb::MODE_NAP_TEST) Serial.printf(" | NAP TEST %4us", liveScreen.elapsed());
  if (phoneLines) {
    if (mode == nb::MODE_NAP_TEST)
      phone("NAP %02u:%02u %-8s HR %d move %d | lat %s | %u %s\n", liveScreen.elapsed() / 60, liveScreen.elapsed() % 60,
            nb::stageName(liveScreen.stage()), r.hr, r.movement,
            liveScreen.sleepLatency() == nb::NONE16 ? "-" : String(liveScreen.sleepLatency() / 60.0f, 1).c_str(),
            liveScreen.risk(), levelName(liveScreen.riskLevel()));
    else {
      char hrTxt[24];
      if (r.hr > 0) snprintf(hrTxt, sizeof hrTxt, "%d", r.hr);
      else snprintf(hrTxt, sizeof hrTxt, "--(%s)", ppgQualityName());
      phone("HR %s move %d %.1fC %.2fuS | %s | %u %s\n", hrTxt, r.movement, r.tempC, r.condUS,
            nb::stageName(liveScreen.stage()), liveScreen.risk(), levelName(liveScreen.riskLevel()));
    }
  }
#if !SIMULATE
  Serial.printf("  ir %6lu led %02X pi %.3f%% ppg %s", (unsigned long)lastIr, ppgLed, hrDetector.perfusionIndex(), ppgQualityName());
#endif
  Serial.printf("  |");
  for (uint8_t b : p.b) Serial.printf(" %02X", b);
  Serial.println();
}
