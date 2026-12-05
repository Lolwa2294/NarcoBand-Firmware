// Pins, timings and calibration constants. Edit here, not in the sketch.
#pragma once
#include <Arduino.h>

#define FIRMWARE_VERSION "1.4.0"   // reported in Device Information 0x2A26 (wrist PPG v2, screening, phone console)
#define MODEL_NAME       "XIAO ESP32-C3"

// Build without sensors: streams fake data and runs the real sleep detector on it.
// PlatformIO env "xiao_sim" sets this; in the Arduino IDE change 0 to 1.
#ifndef SIMULATE
#define SIMULATE 0
#endif

// ---------------- Pins (Seeed XIAO ESP32-C3, wristband wiring) ----------------
//   D0       DS18B20 DQ, 4.7 kΩ pull-up to 3V3
//   D1 (A1)  Grove GSR SIG                         (ADC1)
//   D2 (A2)  battery divider middle, optional      (ADC1)
//   D10      vibration motor module signal (S / IN), HIGH = vibrate
//   D4 / D5  I2C SDA / SCL: MAX30102 (0x57) + MPU-6050 (0x68)
//   D6       MAX30102 INT: wired but not needed, the FIFO is polled
constexpr int PIN_ONEWIRE  = D0;
constexpr int PIN_GSR      = A1;
constexpr int PIN_BATTERY  = A2;
constexpr int PIN_MOTOR    = D10;
constexpr int PIN_I2C_SDA  = D4;
constexpr int PIN_I2C_SCL  = D5;
// Optional charge sense: USB 5V -> 100k/100k divider -> this pin (HIGH while USB is present).
// The XIAO has no charge-status pin, so leave -1 if not wired (charging flag is then always 0).
constexpr int PIN_CHARGE_SENSE = -1;

// ---------------- Timing ----------------
constexpr uint32_t PACKET_PERIOD_MS = 1000;  // 1 Hz notify
constexpr uint32_t PPG_SAMPLE_MS    = 10;    // MAX30102 runs at 100 samples/s (400 Hz averaged by 4)
constexpr uint32_t PPG_POLL_MS      = 40;    // read its FIFO this often (FIFO holds 320 ms)
constexpr uint32_t IMU_PERIOD_MS    = 20;    // 50 Hz accelerometer
constexpr uint32_t GSR_PERIOD_MS    = 100;   // 10 Hz, averaged per packet

// ---------------- Heart rate (MAX30102, IR channel) ----------------
constexpr uint8_t  MAX_ADDR          = 0x57;
constexpr uint8_t  PPG_LED_CURRENT   = 0xAF;    // starting LED brightness (your wrist settled at 0xAF)
// Automatic brightness: while on skin, keep the IR level inside this window (of 262143).
constexpr bool     PPG_LED_AUTO      = true;
constexpr uint32_t PPG_IR_LOW        = 90000;
constexpr uint32_t PPG_IR_HIGH       = 200000;
// IR above this means the sensor is on skin. Use the test sketch: it prints the open-air IR and
// the IR on your skin; put a value about halfway between them here.
constexpr uint32_t PPG_CONTACT_IR    = 70000;
constexpr int      HR_MIN_BPM        = 35;
constexpr int      HR_MAX_BPM        = 200;
constexpr float    HR_MIN_AMPLITUDE  = 50.0f;   // smallest pulse (filtered IR counts); your wrist gives ~130
constexpr uint32_t HR_TIMEOUT_MS     = 4000;    // no beat for this long -> hr 0

// ---------------- Skin temperature (DS18B20) ----------------
constexpr float TEMP_OFFSET_C = 0.0f;   // add after a 2-point check against a reference thermometer
constexpr float TEMP_GAIN     = 1.0f;

// ---------------- Skin conductance (Grove GSR) ----------------
// Seeed formula on a 10-bit scale: R = ((1024 + 2*raw) * 10000) / (open - raw)  [Ω].
// `open` is the reading with the electrodes NOT touching skin. Re-measure it if you change the trimmer or the wiring.
constexpr float GSR_OPEN_MV    = 1912.0f;   // measured 2026-10-31 with the GSR test sketch (open air)
constexpr float GSR_OPEN_RAW10 = GSR_OPEN_MV * 1024.0f / 3300.0f;
constexpr float GSR_GAIN       = 1.0f;   // multiply µS by this after a check with a known resistor

// ---------------- Movement (MPU-6050) ----------------
constexpr uint8_t MPU_ADDR          = 0x68;  // AD0 low
constexpr float   MOVE_FULL_SCALE_G = 0.30f; // RMS dynamic acceleration that reads as 100

// ---------------- Battery ----------------
// Set to true once two equal resistors (100k-220k) run from BAT+ to GND with the middle on D2.
// While false, the packet reports 100 % so the app does not show a false low-battery warning.
constexpr bool  HAS_BATTERY_DIVIDER = false;
constexpr float BATTERY_DIVIDER     = 2.0f;

// ---------------- Sleep detector ----------------
constexpr float    SLEEP_HR_DROP          = 0.15f;  // HR >= 15 % below the awake baseline
constexpr int      SLEEP_STILL_MAX        = 3;      // movement index <= this counts as still
constexpr uint32_t SLEEP_STILL_SECONDS    = 30;     // both conditions for this long -> asleep
constexpr int      WAKE_MOVEMENT_MIN      = 20;     // movement index >= this clears the flag
constexpr uint32_t BASELINE_WINDOW_S      = 600;    // rolling 10-minute awake baseline
constexpr uint32_t BASELINE_MIN_S         = 120;    // need this much awake HR before detecting
constexpr uint32_t ACK_GRACE_S            = 60;     // after "I'm awake", don't re-arm for this long

// If no phone is connected when sleep is detected, vibrate on our own (the app can't).
#define LOCAL_ALERT_WHEN_DISCONNECTED 1

// ---------------- Narcolepsy screening (screening.h, scenario.h) ----------------
constexpr uint8_t  NAP_TEST_MAX_WAIT_MIN = 20;   // MSLT: end the nap after 20 min with no sleep
constexpr uint8_t  REPLAY_SPEED_DEFAULT  = 15;   // demo replay: 15 simulated s per real s (~1-2 min per nap)
// Buzz on screening events: always during a replay; in live use only for "sleep predicted"
// and cataplexy-like events (never during a nap test, so it doesn't wake the sleeper).
#define SCREEN_FEEDBACK 1

// Vibration alert pattern (BLE-PROTOCOL.md suggests 400 on / 300 off).
constexpr uint32_t ALERT_ON_MS  = 400;
constexpr uint32_t ALERT_OFF_MS = 300;
constexpr uint32_t BUZZ_DEFAULT_MS = 200; // "02 00"
