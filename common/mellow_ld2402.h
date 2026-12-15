#pragma once
// MELLOW - HLK-LD2402 presence radar for ESPHome
//
// The driver itself is mellow_ld2402_core.h (plain C++, tested in tools/ld2402_sim).
// This file only connects it to an ESPHome serial port and puts its state in words.

#include "mellow_ld2402_core.h"

#include <cmath>
#include <cstdio>
#include <string>

#include "esphome/components/uart/uart.h"

namespace mellow_ld2402 {

inline Radar RADAR;

// Call often (every 20 ms): moves the bytes both ways and turns the driver's clock.
inline void loop(esphome::uart::UARTComponent *port, uint32_t now) {
  uint8_t chunk[64];
  size_t budget = 1024;  // never stay here long, whatever arrives
  while (budget > 0) {
    size_t waiting = port->available();
    if (waiting == 0) break;
    if (waiting > sizeof(chunk)) waiting = sizeof(chunk);
    if (waiting > budget) waiting = budget;
    if (!port->read_array(chunk, waiting)) break;
    for (size_t i = 0; i < waiting; i++) RADAR.feed(chunk[i], now);
    budget -= waiting;
  }
  RADAR.tick(now);
  if (RADAR.tx_len != 0) {
    port->write_array(RADAR.tx, RADAR.tx_len);
    RADAR.tx_len = 0;
  }
}

inline bool someone() {
  return RADAR.target == TARGET_MOVING || RADAR.target == TARGET_STILL || RADAR.target == TARGET_PRESENT;
}

inline const char *state_text() {
  switch (RADAR.target) {
    case TARGET_CLEAR:
      return "Clear";
    case TARGET_MOVING:
      return "Moving";
    case TARGET_STILL:
      return "Still";
    case TARGET_PRESENT:
      return "Present";
    default:
      return "Unknown";
  }
}

// One line that always says what the radar is doing and what to do next.
inline std::string status_text(bool calibrated, uint32_t now) {
  char text[96];
  switch (RADAR.phase) {
    case PHASE_NO_ANSWER:
      return "No answer from the radar - check power and wiring";
    case PHASE_COUNTDOWN:
      snprintf(text, sizeof(text), "Leave the room - starting in %u s", (unsigned) RADAR.countdown_left_s(now));
      return text;
    case PHASE_CALIBRATING:
      snprintf(text, sizeof(text), "Calibrating %u %% - keep the room empty", (unsigned) RADAR.progress);
      return text;
    case PHASE_STARTING:
      return "Starting";
    default:
      break;
  }
  if (RADAR.outcome != CAL_NONE && now - RADAR.outcome_ms < 120000u) {  // shown for two minutes
    if (RADAR.outcome == CAL_OK) return "Calibration done";
    if (RADAR.outcome == CAL_MOVEMENT) return "Something moved during calibration - repeat with the room empty";
    return "Calibration failed - try again";
  }
  if (!calibrated) return "Ready - not calibrated for this room yet";
  return RADAR.engineering ? "Ready" : "Ready (simple reports only)";
}

// The radar gives signal strength as a plain number; decibels are easier to read and compare.
inline float decibels(uint32_t raw) { return raw == 0 ? 0.0f : 10.0f * log10f((float) raw); }

}  // namespace mellow_ld2402
