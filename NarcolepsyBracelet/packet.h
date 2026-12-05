// Sensor packet + control opcodes. Must match ios-app/BLE-PROTOCOL.md and
// ios-app/NarcolepsyBracelet/Model/BraceletProtocol.swift byte for byte.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace nb {

constexpr const char* SERVICE_UUID = "4E420001-6B1D-4C5E-9A4F-2B7C3D8E9F10";
constexpr const char* SENSOR_UUID  = "4E420002-6B1D-4C5E-9A4F-2B7C3D8E9F10";
constexpr const char* CONTROL_UUID = "4E420003-6B1D-4C5E-9A4F-2B7C3D8E9F10";
constexpr const char* SCREEN_UUID  = "4E420004-6B1D-4C5E-9A4F-2B7C3D8E9F10";  // v2: screening results

constexpr size_t PACKET_LEN = 9;

constexpr uint8_t FLAG_ASLEEP   = 0x01;  // bit0
constexpr uint8_t FLAG_CHARGING = 0x02;  // bit1, bits 2..7 reserved (0)

// Control characteristic: byte 0 = opcode, byte 1 = argument.
constexpr uint8_t CMD_STOP_VIBRATION  = 0x00;
constexpr uint8_t CMD_ALERT_VIBRATION = 0x01;
constexpr uint8_t CMD_BUZZ            = 0x02;  // arg = duration in 10 ms units
constexpr uint8_t CMD_ACK_AWAKE       = 0x10;
// v2 screening commands
constexpr uint8_t CMD_START_NAP_TEST  = 0x20;  // arg = max minutes to wait for sleep (0 = default 20)
constexpr uint8_t CMD_STOP_TEST       = 0x21;  // stop a nap test or a replay
constexpr uint8_t CMD_REPLAY          = 0x22;  // arg = 0 healthy demo nap, 1 narcolepsy-like demo nap
constexpr uint8_t CMD_RESET_SESSION   = 0x23;  // clear naps, SOREMPs, events and the risk score
constexpr uint8_t CMD_REPLAY_SPEED    = 0x24;  // arg = 1..60 simulated seconds per real second

struct Packet { uint8_t b[PACKET_LEN]; };

// Round half away from zero (same as Swift .rounded() / lroundf), constexpr so the
// layout can be checked with static_assert below.
constexpr long roundHalfAway(double v) { return v >= 0 ? (long)(v + 0.5) : -(long)(-v + 0.5); }
constexpr long clampL(long v, long lo, long hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Encodes one reading. Little-endian, 9 bytes:
// 0 u8 hr | 1 i16 temp centi-°C | 3 u16 conductance centi-µS | 5 u8 movement 0..100
// 6 u8 battery % | 7 u8 flags | 8 u8 seq
constexpr Packet encode(int hrBpm, double skinTempC, double conductanceUS, int movement,
                        int batteryPct, bool asleep, bool charging, uint8_t seq) {
  // Same clamping as SensorPacket.encode in Swift (Int16(clamping:) / UInt16(clamping:) / UInt8(clamping:)).
  const uint16_t t = (uint16_t)(int16_t)clampL(roundHalfAway(skinTempC * 100.0), -32768, 32767);
  const uint16_t g = (uint16_t)clampL(roundHalfAway(conductanceUS * 100.0), 0, 65535);
  return Packet{{
      (uint8_t)clampL(hrBpm, 0, 255),
      (uint8_t)(t & 0xFF), (uint8_t)(t >> 8),
      (uint8_t)(g & 0xFF), (uint8_t)(g >> 8),
      (uint8_t)clampL(movement, 0, 100),
      (uint8_t)clampL(batteryPct, 0, 100),
      (uint8_t)((asleep ? FLAG_ASLEEP : 0) | (charging ? FLAG_CHARGING : 0)),
      seq,
  }};
}

// ---- Compile-time proof that the layout matches the Swift parser's unit tests ----
// NarcolepsyBraceletTests.parsesLittleEndianPacket: Data([72, 0x16, 0x0D, 0x90, 0x01, 12, 86, 0x01, 9])
constexpr bool equals(const Packet& p, const uint8_t (&e)[PACKET_LEN]) {
  for (size_t i = 0; i < PACKET_LEN; ++i) if (p.b[i] != e[i]) return false;
  return true;
}
constexpr uint8_t kSwiftVector1[PACKET_LEN] = {72, 0x16, 0x0D, 0x90, 0x01, 12, 86, 0x01, 9};
static_assert(equals(encode(72, 33.50, 4.00, 12, 86, true, false, 9), kSwiftVector1),
              "packet layout differs from BLE-PROTOCOL.md example / Swift test");
// parsesNegativeTemperature: -250 centi-°C -> 0x06 0xFF
constexpr uint8_t kSwiftVector2[PACKET_LEN] = {60, 0x06, 0xFF, 0, 0, 0, 50, 0, 0};
static_assert(equals(encode(60, -2.50, 0.0, 0, 50, false, false, 0), kSwiftVector2),
              "negative temperature must be two's-complement little-endian i16");
// roundTrip: hr 55, 33.4 °C, 3.6 µS, movement 0, battery 86, asleep, seq 200 -> 3340 / 360
constexpr uint8_t kSwiftVector3[PACKET_LEN] = {55, 0x0C, 0x0D, 0x68, 0x01, 0, 86, 0x01, 200};
static_assert(equals(encode(55, 33.4, 3.6, 0, 86, true, false, 200), kSwiftVector3),
              "round-trip vector differs");
// Charging is bit1, reserved bits stay 0.
static_assert(encode(0, 0, 0, 0, 0, true, true, 0).b[7] == 0x03, "flags layout");
static_assert(encode(0, 0, 0, 0, 0, false, false, 0).b[7] == 0x00, "reserved flag bits must be 0");

// ---- v2 screening packet: 20 bytes, notified at 1 Hz on SCREEN_UUID (little-endian) ----
//  0 u8  version (2)
//  1 u8  mode: 0 live monitoring, 1 live nap test, 2 replay healthy, 3 replay narcolepsy-like
//  2 u8  test state: 0 none, 1 waiting for sleep, 2 asleep (scoring), 3 finished
//  3 u8  stage: 0 unknown, 1 wake, 2 drowsy, 3 light, 4 deep, 5 REM-like
//  4 u16 test time, s (simulated time in replay)
//  6 u16 sleep latency, s (0xFFFF = not asleep yet)
//  8 u16 REM latency after sleep onset, s (0xFFFF = none)
// 10 u8  SOREMPs this session        11 u8 naps finished this session
// 12 u8  cataplexy-like events       13 u8 sleep attacks (sleep outside a test)
// 14 u8  risk score 0..100           15 u8 risk level: 0 low, 1 moderate, 2 high
// 16 u8  RMSSD, ms (clamped 255)     17 u8 event bits this second (EV_* in screening.h)
// 18 u8  replay speed (1 = live)     19 u8 sequence number
constexpr size_t SCREEN_LEN = 20;
constexpr uint8_t SCREEN_VERSION = 2;
enum ScreenMode : uint8_t { MODE_LIVE = 0, MODE_NAP_TEST = 1, MODE_REPLAY_HEALTHY = 2, MODE_REPLAY_NARCOLEPSY = 3 };

struct ScreenPacket { uint8_t b[SCREEN_LEN]; };
constexpr ScreenPacket encodeScreen(uint8_t mode, uint8_t testState, uint8_t stage, uint16_t elapsedS,
                                    uint16_t sleepLatS, uint16_t remLatS, uint8_t soremps, uint8_t naps,
                                    uint8_t cataplexy, uint8_t attacks, uint8_t risk, uint8_t level,
                                    double rmssdMs, uint8_t events, uint8_t speed, uint8_t seqNo) {
  return ScreenPacket{{
      SCREEN_VERSION, mode, testState, stage,
      (uint8_t)(elapsedS & 0xFF), (uint8_t)(elapsedS >> 8),
      (uint8_t)(sleepLatS & 0xFF), (uint8_t)(sleepLatS >> 8),
      (uint8_t)(remLatS & 0xFF), (uint8_t)(remLatS >> 8),
      soremps, naps, cataplexy, attacks, (uint8_t)(risk > 100 ? 100 : risk), level,
      (uint8_t)clampL(roundHalfAway(rmssdMs), 0, 255), events, speed, seqNo,
  }};
}
// Layout check: replay narcolepsy, scoring, REM-like, 417 s, latency 157 s, REM latency 231 s,
// 1 SOREMP, 0 naps, 1 cataplexy, 0 attacks, risk 75 high, RMSSD 30 ms, SOREMP event, 15x, seq 7.
constexpr uint8_t kScreenVector[SCREEN_LEN] = {2, 3, 2, 5, 0xA1, 0x01, 0x9D, 0x00, 0xE7, 0x00, 1, 0, 1, 0, 75, 2, 30, 0x02, 15, 7};
constexpr bool equalsScreen(const ScreenPacket& p, const uint8_t (&e)[SCREEN_LEN]) {
  for (size_t i = 0; i < SCREEN_LEN; ++i) if (p.b[i] != e[i]) return false;
  return true;
}
static_assert(equalsScreen(encodeScreen(3, 2, 5, 417, 157, 231, 1, 0, 1, 0, 75, 2, 30.0, 0x02, 15, 7), kScreenVector),
              "screening packet layout differs from SCREENING-PROTOCOL.md");

}  // namespace nb
