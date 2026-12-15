#pragma once
// MELLOW - driver core for the Hi-Link HLK-LD2402 24 GHz presence radar
//
// Pure C++: no ESP-IDF, no ESPHome. The same file is compiled for the ESP32 and run
// in tools/ld2402_sim against a model of the radar built from the manufacturer's
// manual (HLK-LD2402 User Manual, chapter 5; linked in the README). Section numbers below refer
// to that manual.
//
// What it does
//   - reads the radar's reports: someone moving / someone still / nobody, the
//     distance, and the signal strength of every range gate (5.6.2)
//   - also understands the plain text the radar sends in its factory mode (5.6.1)
//   - sends the settings (range, clear delay) and makes the radar keep them
//   - runs the radar's own automatic threshold generation ("calibration", 5.2.9)
//     with a countdown so the room can be left, follows its progress, reports
//     whether something moved meanwhile, and saves the result in the radar
//   - never blocks: every call returns at once; replies are awaited with timeouts
//
// The owner calls feed() for every byte received, tick() regularly, and sends the
// bytes found in tx[] (tx_len of them) to the radar.

#include <cstdint>

namespace mellow_ld2402 {

constexpr uint32_t BOOT_WAIT_MS = 1500;             // let the radar start before talking to it
constexpr uint32_t ACK_TIMEOUT_MS = 600;            // how long to wait for the reply to one command
constexpr uint8_t ATTEMPTS = 3;                     // times a command is sent before giving up on it
constexpr uint32_t COMMAND_GAP_MS = 40;             // pause between two commands
constexpr uint32_t POLL_GAP_MS = 500;               // pause between two progress questions
constexpr uint32_t CALIBRATION_TIMEOUT_MS = 180000; // longest a calibration may take
constexpr uint32_t COUNTDOWN_MS = 10000;            // time to leave the room
constexpr uint32_t SILENCE_MS = 5000;               // no report this long = radar not answering
constexpr uint32_t RETRY_START_MS = 10000;          // how often a silent radar is tried again
constexpr uint32_t SLOW_RETRY_MS = 300000;          // ... and a radar that answers but will not give full reports
constexpr uint32_t POWER_CHECK_MS = 20000;          // the radar tests its supply for 10 s after power-up
constexpr uint32_t SETTINGS_DEBOUNCE_MS = 1500;     // wait for the last change before sending settings
constexpr int GATES = 16;                           // range gates, 0.7 m each

enum Target : uint8_t {
  TARGET_UNKNOWN = 0,
  TARGET_CLEAR = 1,    // nobody
  TARGET_MOVING = 2,   // someone, moving
  TARGET_STILL = 3,    // someone, still (breathing, small movements)
  TARGET_PRESENT = 4,  // someone, kind not known (radar is in its plain text mode)
};

enum Phase : uint8_t {
  PHASE_STARTING = 0,
  PHASE_RUNNING = 1,
  PHASE_COUNTDOWN = 2,    // calibration requested, waiting for the room to be left
  PHASE_CALIBRATING = 3,
  PHASE_NO_ANSWER = 4,
};

enum Outcome : uint8_t {
  CAL_NONE = 0,
  CAL_OK = 1,
  CAL_MOVEMENT = 2,  // finished, but the radar saw movement while it was learning
  CAL_FAILED = 3,
};

enum Job : uint8_t { JOB_NONE = 0, JOB_START, JOB_APPLY, JOB_CALIBRATE, JOB_POWER };

enum Step : uint8_t {
  STEP_ENABLE = 0,   // 5.2.2  must come first, the radar ignores everything else without it
  STEP_VERSION,      // 5.2.1
  STEP_SET_BASIC,    // 5.2.7  range and clear delay
  STEP_READ_3F,      // 5.5.1  older radars only store their settings when parameter 0x3F is written
  STEP_WRITE_3F,     // 5.5.2
  STEP_SAVE,         // 5.3    newer radars: "save parameters"
  STEP_AUTO,         // 5.2.9  start automatic threshold generation
  STEP_PROGRESS,     // 5.2.10
  STEP_INTERFERENCE, // 5.2.11
  STEP_READ_POWER,   // 5.2.6  parameter 0x0005
  STEP_MODE,         // 5.2.8  report in "engineering" form: state, distance and all gates
  STEP_END,          // 5.2.3
  STEP_DONE,
};

struct Radar {
  // ---- settings (set by the owner) ------------------------------------------
  uint16_t max_distance_dm{60};  // range in tenths of a metre, 7..100
  uint16_t clear_delay_s{15};    // how long "someone" is held after the last sign of them
  uint16_t coef_trigger{30};     // calibration factors, times ten (5.2.9), 10..200
  uint16_t coef_hold{20};
  uint16_t coef_micro{30};

  // ---- what the radar reports -----------------------------------------------
  Target target{TARGET_UNKNOWN};
  uint16_t distance_cm{0};
  uint32_t motion_peak{0};       // strongest moving-target signal of all gates (raw)
  uint32_t still_peak{0};        // strongest small-movement signal of all gates (raw)
  uint8_t motion_gate{0};
  uint8_t still_gate{0};
  bool engineering{false};       // last report was in the full form
  char firmware[16]{0};
  uint8_t power_state{0};        // 0 not known, 1 supply clean, 2 supply noisy

  // ---- state of the driver ---------------------------------------------------
  Phase phase{PHASE_STARTING};
  uint8_t progress{0};           // calibration progress in percent
  Outcome outcome{CAL_NONE};
  uint16_t outcome_gates{0};     // gates where the radar saw movement while calibrating
  uint32_t outcome_ms{0};
  uint32_t countdown_ms{0};
  bool calibration_finished{false};  // set once when a calibration ends; the owner clears it
  bool settings_applied{false};      // set once when new settings are in the radar; the owner clears it
  uint32_t frames{0};            // good reports received
  uint32_t bad_frames{0};        // reports thrown away (damaged)
  uint32_t failed_jobs{0};

  // ---- bytes to send ------------------------------------------------------------
  uint8_t tx[32]{0};
  uint8_t tx_len{0};

  // ---- internals -------------------------------------------------------------------
  uint32_t window{0};
  uint8_t rx_mode{0};            // 0 hunting for a start, 1 length, 2 body, 3 end
  bool rx_is_ack{false};
  uint16_t rx_len{0};
  uint16_t rx_pos{0};
  uint8_t rx_body[140]{0};
  uint32_t rx_tail{0};
  char line[24]{0};
  uint8_t line_len{0};

  Job job{JOB_NONE};
  uint8_t step_index{0};
  uint8_t attempts{0};
  bool waiting{false};
  bool job_failed{false};
  uint32_t send_at_ms{0};
  uint32_t deadline_ms{0};
  uint32_t job_started_ms{0};
  bool have_3f{false};
  uint32_t value_3f{0};
  bool interference{false};

  bool started{false};
  bool want_start{true};
  bool want_calibrate{false};
  bool want_power{true};
  bool settings_dirty{false};
  uint32_t settings_ms{0};
  uint16_t applied_distance_dm{0};
  uint16_t applied_delay_s{0};
  uint16_t sent_distance_dm{0};
  uint16_t sent_delay_s{0};
  uint32_t boot_ms{0};
  bool have_boot{false};
  uint32_t last_report_ms{0};
  uint32_t last_start_try_ms{0};
  uint8_t start_tries{0};        // set-ups the radar accepted since its last full report

  // ---- for the owner ------------------------------------------------------------------
  void set_basic(uint16_t distance_dm, uint16_t delay_s, uint32_t now) {
    if (distance_dm < 7) distance_dm = 7;
    if (distance_dm > 100) distance_dm = 100;
    const bool changed = distance_dm != max_distance_dm || delay_s != clear_delay_s;
    max_distance_dm = distance_dm;
    clear_delay_s = delay_s;
    if (distance_dm != applied_distance_dm || delay_s != applied_delay_s) {
      // May be called again and again with the same values: only a real change restarts the wait.
      if (changed || !settings_dirty) settings_ms = now;
      settings_dirty = true;
    }
  }

  void set_factors(uint16_t trigger, uint16_t hold, uint16_t micro) {
    coef_trigger = clamp_factor(trigger);
    coef_hold = clamp_factor(hold);
    coef_micro = clamp_factor(micro);
  }

  // Press once: countdown, then calibrate. Press again during the countdown: cancel.
  void press_calibrate(uint32_t now) {
    if (phase == PHASE_COUNTDOWN) {
      phase = started ? PHASE_RUNNING : PHASE_STARTING;
      return;
    }
    if (phase == PHASE_CALIBRATING) return;
    phase = PHASE_COUNTDOWN;
    countdown_ms = now;
    outcome = CAL_NONE;
  }

  uint8_t countdown_left_s(uint32_t now) const {
    const uint32_t gone = now - countdown_ms;
    return gone >= COUNTDOWN_MS ? 0 : (uint8_t) ((COUNTDOWN_MS - gone + 999u) / 1000u);
  }

  // ---- receiving --------------------------------------------------------------------
  void feed(uint8_t byte, uint32_t now) {
    window = (window << 8) | byte;
    switch (rx_mode) {
      case 0:
        if (window == 0xFDFCFBFAu || window == 0xF4F3F2F1u) {
          rx_is_ack = window == 0xFDFCFBFAu;
          rx_mode = 1;
          rx_pos = 0;
          rx_len = 0;
          line_len = 0;
          return;
        }
        if (byte == '\n') {
          line[line_len] = 0;
          text_line(now);
          line_len = 0;
        } else if (byte != '\r') {
          if (line_len < sizeof(line) - 1) {
            line[line_len++] = (char) byte;
          } else {
            line_len = 0;
          }
        }
        return;
      case 1:
        rx_len |= (uint16_t) (byte << (8 * rx_pos));
        if (++rx_pos == 2) {
          if (rx_len == 0 || rx_len > sizeof(rx_body)) {
            bad_frames++;
            rx_mode = 0;
          } else {
            rx_mode = 2;
            rx_pos = 0;
          }
        }
        return;
      case 2:
        rx_body[rx_pos++] = byte;
        if (rx_pos == rx_len) {
          rx_mode = 3;
          rx_pos = 0;
          rx_tail = 0;
        }
        return;
      default:
        rx_tail = (rx_tail << 8) | byte;
        if (++rx_pos == 4) {
          rx_mode = 0;
          if (rx_tail == (rx_is_ack ? 0x04030201u : 0xF8F7F6F5u)) {
            if (rx_is_ack) {
              ack_frame(now);
            } else {
              report_frame(now);
            }
          } else {
            bad_frames++;
          }
        }
        return;
    }
  }

  // ---- the clock ----------------------------------------------------------------------
  void tick(uint32_t now) {
    if (!have_boot) {
      have_boot = true;
      boot_ms = now;
      last_report_ms = now;
    }
    if (now - boot_ms < BOOT_WAIT_MS) return;

    if (phase == PHASE_COUNTDOWN && now - countdown_ms >= COUNTDOWN_MS) {
      phase = PHASE_CALIBRATING;
      progress = 0;
      want_calibrate = true;
    }

    if (job == JOB_NONE) {
      if (want_calibrate) {
        want_calibrate = false;
        begin(JOB_CALIBRATE, now);
      } else if (want_start) {
        want_start = false;
        last_start_try_ms = now;
        begin(JOB_START, now);
      } else if (settings_dirty && started && (int32_t) (now - settings_ms) >= (int32_t) SETTINGS_DEBOUNCE_MS) {
        settings_dirty = false;
        if (max_distance_dm != applied_distance_dm || clear_delay_s != applied_delay_s) begin(JOB_APPLY, now);
      } else if (want_power && started && now - boot_ms >= POWER_CHECK_MS) {
        want_power = false;
        begin(JOB_POWER, now);
      }
    }
    if (job != JOB_NONE) {
      run_job(now);
      return;
    }

    // Nothing in hand: watch that the radar keeps reporting.
    if (now - last_report_ms > SILENCE_MS) {
      target = TARGET_UNKNOWN;
      if (phase == PHASE_RUNNING || phase == PHASE_STARTING) phase = PHASE_NO_ANSWER;
      if (now - last_start_try_ms >= RETRY_START_MS) want_start = true;
    } else if ((!engineering || !started) &&
               now - last_start_try_ms >= (start_tries < 3 ? RETRY_START_MS : SLOW_RETRY_MS)) {
      // The radar talks but is not set up: it was plugged in late, or restarted and fell back to
      // its plain text form. Set it up again; if that keeps not helping, only try now and then.
      want_start = true;
    }
  }

  // ---- everything below is internal --------------------------------------------------------
  static uint16_t clamp_factor(uint16_t factor) {
    if (factor < 10) return 10;
    if (factor > 200) return 200;
    return factor;
  }

  static const Step *steps_of(Job which) {
    static const Step START[] = {STEP_ENABLE, STEP_VERSION, STEP_SET_BASIC, STEP_MODE, STEP_END, STEP_DONE};
    static const Step APPLY[] = {STEP_ENABLE, STEP_SET_BASIC, STEP_READ_3F, STEP_WRITE_3F, STEP_SAVE, STEP_MODE, STEP_END, STEP_DONE};
    static const Step CALIBRATE[] = {STEP_ENABLE, STEP_AUTO, STEP_PROGRESS, STEP_INTERFERENCE, STEP_READ_3F,
                                     STEP_WRITE_3F, STEP_SAVE, STEP_MODE, STEP_END, STEP_DONE};
    static const Step POWER[] = {STEP_ENABLE, STEP_READ_POWER, STEP_MODE, STEP_END, STEP_DONE};
    switch (which) {
      case JOB_START:
        return START;
      case JOB_APPLY:
        return APPLY;
      case JOB_CALIBRATE:
        return CALIBRATE;
      default:
        return POWER;
    }
  }

  // A step the job cannot do without. If one of the others fails the job carries on.
  static bool required(Step step) {
    return step == STEP_ENABLE || step == STEP_SET_BASIC || step == STEP_AUTO || step == STEP_PROGRESS;
  }

  static uint16_t command_of(Step step) {
    switch (step) {
      case STEP_ENABLE:
        return 0x00FF;
      case STEP_VERSION:
        return 0x0000;
      case STEP_SET_BASIC:
      case STEP_WRITE_3F:
        return 0x0007;
      case STEP_READ_3F:
      case STEP_READ_POWER:
        return 0x0008;
      case STEP_SAVE:
        return 0x00FD;
      case STEP_AUTO:
        return 0x0009;
      case STEP_PROGRESS:
        return 0x000A;
      case STEP_INTERFERENCE:
        return 0x0014;
      case STEP_MODE:
        return 0x0012;
      default:
        return 0x00FE;
    }
  }

  Step current() const { return steps_of(job)[step_index]; }

  void begin(Job which, uint32_t now) {
    job = which;
    step_index = 0;
    attempts = 0;
    waiting = false;
    job_failed = false;
    have_3f = false;
    interference = false;
    send_at_ms = now;
    job_started_ms = now;
  }

  void put16(uint16_t value) {
    tx[tx_len++] = (uint8_t) (value & 0xFF);
    tx[tx_len++] = (uint8_t) (value >> 8);
  }

  void put32(uint32_t value) {
    put16((uint16_t) (value & 0xFFFF));
    put16((uint16_t) (value >> 16));
  }

  void send(Step step) {
    tx_len = 0;
    tx[tx_len++] = 0xFD;
    tx[tx_len++] = 0xFC;
    tx[tx_len++] = 0xFB;
    tx[tx_len++] = 0xFA;
    const uint8_t length_at = tx_len;
    put16(0);
    put16(command_of(step));
    switch (step) {
      case STEP_ENABLE:
        put16(0x0001);
        break;
      case STEP_SET_BASIC:
        sent_distance_dm = max_distance_dm;
        sent_delay_s = clear_delay_s;
        put16(0x0001);
        put32(sent_distance_dm);
        put16(0x0004);
        put32(sent_delay_s);
        break;
      case STEP_READ_3F:
        put16(0x003F);
        break;
      case STEP_WRITE_3F:
        put16(0x003F);
        put32(value_3f);
        break;
      case STEP_AUTO:
        put16(coef_trigger);
        put16(coef_hold);
        put16(coef_micro);
        break;
      case STEP_READ_POWER:
        put16(0x0005);
        break;
      case STEP_MODE:
        put16(0x0000);
        put32(0x00000004);
        break;
      default:
        break;
    }
    const uint16_t length = (uint16_t) (tx_len - length_at - 2);
    tx[length_at] = (uint8_t) (length & 0xFF);
    tx[length_at + 1] = (uint8_t) (length >> 8);
    tx[tx_len++] = 0x04;
    tx[tx_len++] = 0x03;
    tx[tx_len++] = 0x02;
    tx[tx_len++] = 0x01;
  }

  void next_step(uint32_t now, uint32_t gap) {
    step_index++;
    attempts = 0;
    waiting = false;
    send_at_ms = now + gap;
  }

  void step_failed(uint32_t now) {
    const Step step = current();
    if (step == STEP_ENABLE) {  // the radar did not let us in: nothing more can be done now
      job_failed = true;
      finish(now);
      return;
    }
    if (required(step)) {
      job_failed = true;
      const Step *steps = steps_of(job);
      while (steps[step_index] != STEP_MODE) step_index++;  // still put the radar back to work
      attempts = 0;
      waiting = false;
      send_at_ms = now + COMMAND_GAP_MS;
      return;
    }
    next_step(now, COMMAND_GAP_MS);
  }

  void run_job(uint32_t now) {
    Step step = current();
    if (step == STEP_WRITE_3F && !have_3f) {
      next_step(now, 0);
      step = current();
    }
    if (step == STEP_DONE) {
      finish(now);
      return;
    }
    if (waiting) {
      if ((int32_t) (now - deadline_ms) < 0) return;
      waiting = false;
      if (step == STEP_PROGRESS) {
        if (now - job_started_ms > CALIBRATION_TIMEOUT_MS) {
          step_failed(now);
          return;
        }
        if (attempts < 2 * ATTEMPTS) return;  // a lost answer or two while learning is not the end
        step_failed(now);
        return;
      }
      if (attempts >= ATTEMPTS) step_failed(now);
      return;
    }
    if ((int32_t) (now - send_at_ms) < 0) return;
    if (step == STEP_PROGRESS && now - job_started_ms > CALIBRATION_TIMEOUT_MS) {
      step_failed(now);  // still answering, but never finishing
      return;
    }
    if (tx_len != 0) return;  // the previous command has not been taken away yet
    send(step);
    attempts++;
    waiting = true;
    deadline_ms = now + ACK_TIMEOUT_MS;
  }

  void finish(uint32_t now) {
    const Job done = job;
    job = JOB_NONE;
    last_report_ms = now;  // the radar is silent while it is being set up: start the silence clock afresh
    if (job_failed) failed_jobs++;
    switch (done) {
      case JOB_START:
        if (!job_failed) {
          started = true;
          if (start_tries < 255) start_tries++;  // counted until a full report shows that it worked
          applied_distance_dm = sent_distance_dm;  // what the radar was given, even if the
          applied_delay_s = sent_delay_s;          // owner has changed its mind since
          if (phase == PHASE_STARTING || phase == PHASE_NO_ANSWER) phase = PHASE_RUNNING;
        } else if (phase == PHASE_STARTING) {
          phase = PHASE_NO_ANSWER;
        }
        break;
      case JOB_APPLY:
        if (!job_failed) {
          applied_distance_dm = sent_distance_dm;  // what the radar was given, even if the
          applied_delay_s = sent_delay_s;          // owner has changed its mind since
          settings_applied = true;
        } else {
          settings_dirty = true;  // try again a little later
          settings_ms = now + RETRY_START_MS - SETTINGS_DEBOUNCE_MS;
        }
        break;
      case JOB_CALIBRATE:
        outcome = job_failed ? CAL_FAILED : (interference ? CAL_MOVEMENT : CAL_OK);
        outcome_ms = now;
        calibration_finished = true;
        phase = started ? PHASE_RUNNING : PHASE_STARTING;
        break;
      default:
        break;
    }
  }

  void copy_firmware(const uint8_t *text, uint16_t length) {
    if (length > sizeof(firmware) - 1) length = sizeof(firmware) - 1;
    for (uint16_t i = 0; i < length; i++) {
      firmware[i] = (text[i] >= 0x20 && text[i] < 0x7F) ? (char) text[i] : '?';
    }
    firmware[length] = 0;
  }

  static uint16_t get16(const uint8_t *at) { return (uint16_t) (at[0] | (at[1] << 8)); }

  static uint32_t get32(const uint8_t *at) {
    return (uint32_t) at[0] | ((uint32_t) at[1] << 8) | ((uint32_t) at[2] << 16) | ((uint32_t) at[3] << 24);
  }

  // A reply to a command: command word (with 0x0100 added), status, then the answer.
  void ack_frame(uint32_t now) {
    if (rx_len < 4) return;
    if (job == JOB_NONE || !waiting) return;
    const Step step = current();
    if (get16(rx_body) != (uint16_t) (command_of(step) | 0x0100)) return;  // an answer to something older
    const uint16_t status = get16(rx_body + 2);
    const uint8_t *data = rx_body + 4;
    const uint16_t count = (uint16_t) (rx_len - 4);
    waiting = false;

    switch (step) {
      case STEP_VERSION:
        if (status == 0 && count >= 2) {
          uint16_t length = get16(data);
          if (length > count - 2) length = (uint16_t) (count - 2);
          copy_firmware(data + 2, length);
        } else if (status != 0 && status == count) {
          copy_firmware(data, count);  // some radars leave the status out: length, then the text
        }
        next_step(now, COMMAND_GAP_MS);
        return;
      case STEP_READ_3F:
        if (status == 0 && count >= 4) {
          value_3f = get32(data);
          have_3f = true;
        }
        next_step(now, COMMAND_GAP_MS);
        return;
      case STEP_READ_POWER:
        if (status == 0 && count >= 4) {
          const uint32_t value = get32(data);
          power_state = value <= 2 ? (uint8_t) value : 0;
        }
        next_step(now, COMMAND_GAP_MS);
        return;
      case STEP_PROGRESS:
        if (status != 0 || count < 2) {
          step_failed(now);
          return;
        }
        progress = get16(data) > 100 ? 100 : (uint8_t) get16(data);
        attempts = 0;
        if (progress >= 100) {
          next_step(now, COMMAND_GAP_MS);
        } else {
          send_at_ms = now + POLL_GAP_MS;  // ask again in a moment
        }
        return;
      case STEP_INTERFERENCE:  // here the status itself is the answer: 0 = nothing moved
        interference = status != 0;
        outcome_gates = count >= 2 ? get16(data) : 0;
        next_step(now, COMMAND_GAP_MS);
        return;
      default:
        if (status != 0) {
          step_failed(now);
        } else {
          next_step(now, COMMAND_GAP_MS);
        }
        return;
    }
  }

  // A full report: state, distance, then the signal of 16 gates for moving and 16 for still targets.
  void report_frame(uint32_t now) {
    if (rx_len < 3) {
      bad_frames++;
      return;
    }
    const uint8_t state = rx_body[0];
    if (state > 2) {
      bad_frames++;
      return;
    }
    target = state == 0 ? TARGET_CLEAR : (state == 1 ? TARGET_MOVING : TARGET_STILL);
    distance_cm = get16(rx_body + 1);
    if (rx_len >= 3 + GATES * 8) {
      uint32_t best_motion = 0, best_still = 0;
      uint8_t gate_motion = 0, gate_still = 0;
      for (int gate = 0; gate < GATES; gate++) {
        const uint32_t motion = get32(rx_body + 3 + gate * 4);
        const uint32_t still = get32(rx_body + 3 + (GATES + gate) * 4);
        if (motion > best_motion) {
          best_motion = motion;
          gate_motion = (uint8_t) gate;
        }
        if (still > best_still) {
          best_still = still;
          gate_still = (uint8_t) gate;
        }
      }
      motion_peak = best_motion;
      still_peak = best_still;
      motion_gate = gate_motion;
      still_gate = gate_still;
    }
    engineering = true;
    start_tries = 0;
    report_seen(now);
  }

  // The factory form: "OFF" when nobody is there, "distance:123" (centimetres) when someone is.
  void text_line(uint32_t now) {
    if (line_len == 3 && line[0] == 'O' && line[1] == 'F' && line[2] == 'F') {
      target = TARGET_CLEAR;
      distance_cm = 0;
      engineering = false;
      report_seen(now);
      return;
    }
    static const char PREFIX[] = "distance:";
    for (int i = 0; i < 9; i++) {
      if (line_len <= 9 || line[i] != PREFIX[i]) return;
    }
    uint32_t value = 0;
    for (uint8_t i = 9; i < line_len; i++) {
      if (line[i] < '0' || line[i] > '9') return;
      value = value * 10u + (uint32_t) (line[i] - '0');
      if (value > 2000u) return;
    }
    target = TARGET_PRESENT;
    distance_cm = (uint16_t) value;
    engineering = false;
    report_seen(now);
  }

  void report_seen(uint32_t now) {
    frames++;
    last_report_ms = now;
    if (phase == PHASE_NO_ANSWER || (phase == PHASE_STARTING && started)) phase = PHASE_RUNNING;
  }
};

}  // namespace mellow_ld2402
