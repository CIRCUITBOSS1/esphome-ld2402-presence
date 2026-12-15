// Test harness for common/mellow_ld2402_core.h.
// Built with the real ESP32-C6 compiler family (RISC-V, -Os) and run in rv32_sim.py.
#include "../../common/mellow_ld2402_core.h"

extern "C" {
// the compiler may call these for copying and clearing
void *memcpy(void *dest, const void *src, unsigned n) {
  unsigned char *d = (unsigned char *) dest;
  const unsigned char *s = (const unsigned char *) src;
  while (n--) *d++ = *s++;
  return dest;
}
void *memset(void *dest, int value, unsigned n) {
  unsigned char *d = (unsigned char *) dest;
  while (n--) *d++ = (unsigned char) value;
  return dest;
}
}

using namespace mellow_ld2402;

Radar H_RADAR;
uint8_t H_RX[512];       // bytes "from the radar" for h_feed
uint8_t H_TX[32];        // bytes the driver wants to send, after h_tick
uint32_t H_OUT[24];      // the driver's state, after h_state
char H_FIRMWARE[16];

extern "C" {

void h_init() { H_RADAR = Radar(); }

void h_feed(uint32_t count, uint32_t now) {
  for (uint32_t i = 0; i < count; i++) H_RADAR.feed(H_RX[i], now);
}

// One turn of the clock. Returns how many bytes were put in H_TX.
uint32_t h_tick(uint32_t now) {
  H_RADAR.tick(now);
  const uint32_t count = H_RADAR.tx_len;
  for (uint32_t i = 0; i < count; i++) H_TX[i] = H_RADAR.tx[i];
  H_RADAR.tx_len = 0;
  return count;
}

void h_set_basic(uint32_t distance_dm, uint32_t delay_s, uint32_t now) {
  H_RADAR.set_basic((uint16_t) distance_dm, (uint16_t) delay_s, now);
}

void h_set_factors(uint32_t trigger, uint32_t hold, uint32_t micro) {
  H_RADAR.set_factors((uint16_t) trigger, (uint16_t) hold, (uint16_t) micro);
}

void h_press(uint32_t now) { H_RADAR.press_calibrate(now); }

uint32_t h_countdown(uint32_t now) { return H_RADAR.countdown_left_s(now); }

void h_clear_flags() {
  H_RADAR.calibration_finished = false;
  H_RADAR.settings_applied = false;
}

void h_state() {
  const Radar &r = H_RADAR;
  H_OUT[0] = r.target;
  H_OUT[1] = r.distance_cm;
  H_OUT[2] = r.motion_peak;
  H_OUT[3] = r.still_peak;
  H_OUT[4] = r.motion_gate;
  H_OUT[5] = r.still_gate;
  H_OUT[6] = r.engineering;
  H_OUT[7] = r.power_state;
  H_OUT[8] = r.phase;
  H_OUT[9] = r.progress;
  H_OUT[10] = r.outcome;
  H_OUT[11] = r.outcome_gates;
  H_OUT[12] = r.calibration_finished;
  H_OUT[13] = r.settings_applied;
  H_OUT[14] = r.frames;
  H_OUT[15] = r.bad_frames;
  H_OUT[16] = r.failed_jobs;
  H_OUT[17] = r.job;
  H_OUT[18] = r.started;
  for (unsigned i = 0; i < sizeof(H_FIRMWARE); i++) H_FIRMWARE[i] = r.firmware[i];
}

}  // extern "C"
