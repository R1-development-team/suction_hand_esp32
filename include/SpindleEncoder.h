#pragma once

#include <float.h>
#include <stdint.h>

// 24H404H070: 100 A periods per motor turn, both edges of both channels.
constexpr int COUNTS_PER_MOTOR_TURN = 400;
constexpr uint32_t ENCODER_TIMEOUT_MS = 100;

// 9-tooth motor gear and 89-tooth output gear. A leading B is positive by default.
#ifndef SPINDLE_MOTOR_TURNS_PER_OUTPUT_TURN
#define SPINDLE_MOTOR_TURNS_PER_OUTPUT_TURN (89.0 / 9.0)
#endif
constexpr double MOTOR_TURNS = SPINDLE_MOTOR_TURNS_PER_OUTPUT_TURN;
static_assert(MOTOR_TURNS == 0 || (MOTOR_TURNS >= 1 && MOTOR_TURNS <= DBL_MAX) ||
              (MOTOR_TURNS <= -1 && MOTOR_TURNS >= -DBL_MAX), "Expected a signed reduction ratio or zero");

struct EncoderSample {
  int64_t counts;
  bool valid;

  double motorDegrees() const {
    return counts * (360.0 / COUNTS_PER_MOTOR_TURN);
  }

  bool spindleDegrees(double motorTurnsPerOutputTurn, double &degrees) const {
    if (!valid || motorTurnsPerOutputTurn == 0.0) return false;
    degrees = motorDegrees() / motorTurnsPerOutputTurn;
    return true;
  }
};

// The caller serializes access across the interrupt and the main loop.
class SpindleEncoder {
 public:
  void setSpeed(int percent, uint8_t ab, uint32_t nowMs) {
    // Stopping just before the next telemetry tick must not revive a stale reading.
    if (running && percent == 0) sample(nowMs);
    if (!running && percent > 0) {
      counts = 0;
      previous = ab;
      changed = 0;
      observed = false;
      fault = false;
      lastPairMs = nowMs;
    }
    running = percent > 0;
  }

  // Direction reversal briefly disables PWM. Keep counting coast and do not clear faults.
  void excludeBrakeTime(uint32_t elapsedMs) {
    lastPairMs += elapsedMs;
  }

  // One GPIO snapshot, A in bit 1 and B in bit 0. A leading B is positive.
  inline __attribute__((always_inline)) void edge(uint8_t ab) {
    if (fault || ab == previous) return;
    const uint8_t diff = previous ^ ab;
    if (diff == 3) {  // Both bits changed: at least one transition was missed.
      fault = true;
      return;
    }
    counts += (previous >> 1) == (ab & 1) ? 1 : -1;
    changed |= diff;
    previous = ab;
  }

  EncoderSample sample(uint32_t nowMs) {
    if (changed == 3) {
      observed = true;
      lastPairMs = nowMs;
      changed = 0;
    }
    if (running && nowMs - lastPairMs >= ENCODER_TIMEOUT_MS) fault = true;
    return {counts, observed && !fault};
  }

 private:
  int64_t counts = 0;
  uint32_t lastPairMs = 0;
  uint8_t previous = 0;
  uint8_t changed = 0;
  bool running = false;
  bool observed = false;
  bool fault = true;
};
