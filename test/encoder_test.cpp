#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "SpindleEncoder.h"

// A leads B going forward: 00 → 10 → 11 → 01 → 00.
static void cycle(SpindleEncoder &encoder, bool forward = true) {
  encoder.edge(forward ? 2 : 1);
  encoder.edge(3);
  encoder.edge(forward ? 1 : 2);
  encoder.edge(0);
}

int main() {
  SpindleEncoder encoder;
  // Idle activity and a lone toggling channel must not look like a valid 0° reading.
  cycle(encoder);
  assert(!encoder.sample(0).valid);
  encoder.setSpeed(10, 0, 1);
  assert(!encoder.sample(2).valid);
  for (int i = 0; i < 10; ++i) {
    encoder.edge(2);
    encoder.edge(0);
  }
  assert(!encoder.sample(12).valid);

  // 4x resolution, no wrap at one turn and no re-zero on a speed change.
  for (int i = 0; i < 50; ++i) cycle(encoder);
  encoder.setSpeed(50, 0, 15);
  for (int i = 0; i < 50; ++i) cycle(encoder);
  EncoderSample first = encoder.sample(20);
  assert(first.valid && first.counts == 400 && first.motorDegrees() == 360.0);
  double degrees = 0;
  assert(!first.spindleDegrees(0., degrees));
  assert(first.spindleDegrees(-10., degrees) && degrees == -36.);
  // 89:9 requires fractional division. A single motor revolution is 36.4045° at the tool.
  assert(first.spindleDegrees(MOTOR_TURNS, degrees) && fabs(degrees - 36.404494382) < 1e-8);
  assert(first.spindleDegrees(-MOTOR_TURNS, degrees) && fabs(degrees + 36.404494382) < 1e-8);
  // 89 forward motor turns give 9 output turns. Reverse through zero to -9 turns.
  SpindleEncoder geared;
  geared.setSpeed(40, 0, 0);
  for (int i = 0; i < 8900; ++i) cycle(geared);
  assert(geared.sample(10).spindleDegrees(MOTOR_TURNS, degrees) && fabs(degrees - 3240.) < 1e-8);
  for (int i = 0; i < 17800; ++i) cycle(geared, false);
  assert(geared.sample(20).spindleDegrees(MOTOR_TURNS, degrees) && fabs(degrees + 3240.) < 1e-8);
  for (int i = 0; i < 100; ++i) cycle(encoder);
  assert(encoder.sample(30).motorDegrees() == 720.);

  // Reversal subtracts motion, even without a new commanded direction.
  for (int i = 0; i < 150; ++i) cycle(encoder, false);
  assert(encoder.sample(40).motorDegrees() == 180.);
  encoder.setSpeed(0, 0, 41);
  cycle(encoder, false);  // Coast after the stop command.
  assert(encoder.sample(45).counts == 196);
  EncoderSample stopped = encoder.sample(1000);
  assert(stopped.valid && stopped.counts == 196);

  // Restart from a nonzero phase, ignore duplicate samples, and latch lost edges.
  encoder.setSpeed(50, 3, 1010);
  assert(!encoder.sample(1011).valid);
  encoder.edge(2);
  encoder.edge(2);
  encoder.edge(0);
  EncoderSample reverse = encoder.sample(1020);
  assert(reverse.valid && reverse.counts == -2);
  encoder.edge(3);
  assert(!encoder.sample(1030).valid);
  cycle(encoder);
  assert(!encoder.sample(1040).valid);

  // Missing pulses while driven invalidate the turn, including across millis wrap.
  encoder.setSpeed(0, 0, 1050);
  encoder.setSpeed(20, 0, UINT32_MAX - 12);
  cycle(encoder);
  assert(encoder.sample(UINT32_MAX - 9).valid);
  assert(encoder.sample(89).valid);
  assert(!encoder.sample(90).valid);
  cycle(encoder);
  assert(!encoder.sample(100).valid);
  // An unplugged sensor cannot start reporting late in an already running turn.
  encoder.setSpeed(0, 0, 101);
  encoder.setSpeed(30, 0, 110);
  assert(!encoder.sample(210).valid);
  cycle(encoder);
  assert(!encoder.sample(220).valid);
  // Stopping at the timeout cannot revive a stale angle.
  encoder.setSpeed(0, 0, 230);
  encoder.setSpeed(30, 0, 240);
  cycle(encoder);
  assert(encoder.sample(250).valid);
  encoder.setSpeed(0, 0, 350);
  assert(!encoder.sample(360).valid);

  // A commanded direction reversal has a quiet 200 ms brake before actual motion resumes.
  encoder.setSpeed(30, 0, 365);
  cycle(encoder);
  assert(encoder.sample(370).valid);
  encoder.excludeBrakeTime(200);
  assert(encoder.sample(580).valid);
  cycle(encoder, false);
  assert(encoder.sample(590).counts == 0);
  assert(!encoder.sample(690).valid);
  encoder.excludeBrakeTime(200);
  cycle(encoder);
  assert(!encoder.sample(900).valid);
  puts("PASS: quadrature, ratio, reversal, stop/restart, faults and timer wrap");
}
