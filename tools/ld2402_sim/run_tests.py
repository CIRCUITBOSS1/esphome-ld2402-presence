"""Checks for the LD2402 radar driver (common/mellow_ld2402_core.h).

Run from this folder after building the harness (see build.bat):
    python run_tests.py

The driver is compiled with the ESP32-C6 compiler family and run instruction by
instruction in rv32_sim.py, next to this file. On the other end of the "wire" sits a model
of the radar written here from the manufacturer's manual (chapter 5): it answers
commands, reports targets, and can be made slow, deaf, old or noisy.

Every command the driver sends is compared byte for byte with the example frames
printed in the manual wherever the manual prints one.
"""

import json
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rv32_sim  # noqa: E402

STATE_NAMES = ["target", "distance_cm", "motion_peak", "still_peak", "motion_gate", "still_gate",
               "engineering", "power_state", "phase", "progress", "outcome", "outcome_gates",
               "calibration_finished", "settings_applied", "frames", "bad_frames", "failed_jobs",
               "job", "started"]
UNKNOWN, CLEAR, MOVING, STILL, PRESENT = range(5)
STARTING, RUNNING, COUNTDOWN, CALIBRATING, NO_ANSWER = range(5)
CAL_NONE, CAL_OK, CAL_MOVEMENT, CAL_FAILED = range(4)

COMMAND_HEAD = bytes.fromhex("FDFCFBFA")
COMMAND_TAIL = bytes.fromhex("04030201")
REPORT_HEAD = bytes.fromhex("F4F3F2F1")
REPORT_TAIL = bytes.fromhex("F8F7F6F5")


def hexed(text):
    return bytes.fromhex(text.replace(" ", ""))


# Frames exactly as printed in the manual.
MANUAL = {
    "enable": hexed("FDFCFBFA 0400 FF00 0100 04030201"),
    "version": hexed("FDFCFBFA 0200 0000 04030201"),
    "mode": hexed("FDFCFBFA 0800 1200 0000 04000000 04030201"),
    "auto": hexed("FDFCFBFA 0800 0900 1E0014001E00 04030201"),
    "progress": hexed("FDFCFBFA 0200 0A00 04030201"),
    "interference": hexed("FDFCFBFA 0200 1400 04030201"),
    "read_3f": hexed("FDFCFBFA 0400 0800 3F00 04030201"),
    "write_3f": hexed("FDFCFBFA 0800 0700 3F00 A0860100 04030201"),
    "save": hexed("FDFCFBFA 0200 FD00 04030201"),
    "end": hexed("FDFCFBFA 0200 FE00 04030201"),
}
MANUAL_SAMPLE_REPORT = hexed("""
    F4 F3 F2 F1 83 00 01 66 00 F6 11 00 00 6C 0A 00 00 3D
    02 00 00 A3 02 00 00 20 03 00 00 50 06 00 00 57 03 00 00 48 01 00 00 F3 01 00 00
    3B 01 00 00 07 01 00 00 00 01 00 00 D2 00 00 00 23 01 00 00 F3 00 00 00 F4 00 00
    00 B1 27 03 00 F3 0B 01 00 70 3E 00 00 8E 12 00 00 C5 08 00 00 3F 10 00 00 25
    03 00 00 7A 06 00 00 7F 08 00 00 7E 07 00 00 FB 05 00 00 64 04 00 00 F3 04 00
    00 2D 04 00 00 F9 03 00 00 43 04 00 00 F8 F7 F6 F5""".replace("\n", " "))


def command(word, payload=b""):
    body = word.to_bytes(2, "little") + payload
    return COMMAND_HEAD + len(body).to_bytes(2, "little") + body + COMMAND_TAIL


def set_basic_frame(distance_dm, delay_s):
    payload = (1).to_bytes(2, "little") + distance_dm.to_bytes(4, "little")
    payload += (4).to_bytes(2, "little") + delay_s.to_bytes(4, "little")
    return command(0x0007, payload)


def report(state, distance_cm, motion, still):
    body = bytes([state]) + distance_cm.to_bytes(2, "little")
    body += b"".join(value.to_bytes(4, "little") for value in list(motion) + list(still))
    return REPORT_HEAD + len(body).to_bytes(2, "little") + body + REPORT_TAIL


# ------------------------------------------------------------------ the radar model
class RadarModel:
    def __init__(self, version="v3.3.2", has_save=True, has_engineering=True, version_status=True):
        self.version = version
        self.has_save = has_save
        self.has_engineering = has_engineering
        self.version_status = version_status
        self.alive = True
        self.auto_duration_ms = 6000
        self.auto_stuck_at = None        # percent at which the learning hangs
        self.auto_refused = False
        self.interference = (0, 0)       # status, gate bitmap
        self.drop = {}                   # command word -> number of times to ignore it
        self.state = 0
        self.distance_cm = 0
        self.report_every_ms = 100
        self.random = random.Random(7)
        self.commands = []               # (time, raw frame)
        self.badly_formed = 0
        self.saves = 0
        self.power_on()

    def power_on(self):
        self.config = False
        self.engineering = False
        self.params = {0x0001: 100, 0x0004: 5, 0x0005: 1}
        for gate in range(16):
            self.params[0x0010 + gate] = 3000 + gate
            self.params[0x0030 + gate] = 2000 + gate
        self.params[0x003F] = 100000
        self.auto_started = None
        self.auto_factors = None
        self.buffer = b""
        self.next_report = 0

    def words(self):
        return [frame for _, frame in self.commands]

    def ack(self, word, payload):
        body = (word | 0x0100).to_bytes(2, "little") + payload
        return COMMAND_HEAD + len(body).to_bytes(2, "little") + body + COMMAND_TAIL

    def receive(self, data, now):
        """Bytes from the driver. Returns the radar's answer."""
        if not self.alive:
            return b""
        self.buffer += data
        answer = b""
        while True:
            start = self.buffer.find(COMMAND_HEAD)
            if start < 0:
                self.buffer = self.buffer[-3:]
                return answer
            self.buffer = self.buffer[start:]
            if len(self.buffer) < 6:
                return answer
            length = int.from_bytes(self.buffer[4:6], "little")
            if len(self.buffer) < 6 + length + 4:
                return answer
            frame = self.buffer[:6 + length + 4]
            self.buffer = self.buffer[len(frame):]
            if frame[-4:] != COMMAND_TAIL or length < 2:
                self.badly_formed += 1
                continue
            self.commands.append((now, frame))
            answer += self.handle(int.from_bytes(frame[6:8], "little"), frame[8:-4], now)

    def handle(self, word, payload, now):
        ok = (0).to_bytes(2, "little")
        fail = (1).to_bytes(2, "little")
        if self.drop.get(word, 0) > 0:
            self.drop[word] -= 1
            return b""
        if word == 0x00FF:
            self.config = True
            return self.ack(word, ok + hexed("0200 2000"))
        if not self.config:
            return b""                   # the radar ignores everything until it is enabled
        if word == 0x00FE:
            self.config = False
            self.next_report = now + self.report_every_ms
            return self.ack(word, ok)
        if word == 0x0000:
            text = self.version.encode()
            head = ok if self.version_status else b""
            return self.ack(word, head + len(text).to_bytes(2, "little") + text)
        if word == 0x0008:
            values = b""
            for index in range(0, len(payload), 2):
                values += self.params.get(int.from_bytes(payload[index:index + 2], "little"), 0).to_bytes(4, "little")
            return self.ack(word, ok + values)
        if word == 0x0007:
            if len(payload) % 6 != 0 or not payload:
                return self.ack(word, fail)
            for index in range(0, len(payload), 6):
                self.params[int.from_bytes(payload[index:index + 2], "little")] = \
                    int.from_bytes(payload[index + 2:index + 6], "little")
            return self.ack(word, ok)
        if word == 0x0012:
            if not self.has_engineering:
                return self.ack(word, fail)
            self.engineering = payload == hexed("0000 04000000")
            return self.ack(word, ok)
        if word == 0x0009:
            if self.auto_refused:
                return self.ack(word, fail)
            self.auto_started = now
            self.auto_factors = tuple(int.from_bytes(payload[i:i + 2], "little") for i in (0, 2, 4))
            return self.ack(word, ok)
        if word == 0x000A:
            percent = 0
            if self.auto_started is not None:
                percent = min(100, (now - self.auto_started) * 100 // self.auto_duration_ms)
                if self.auto_stuck_at is not None:
                    percent = min(percent, self.auto_stuck_at)
            return self.ack(word, ok + percent.to_bytes(2, "little"))
        if word == 0x0014:
            status, gates = self.interference
            return self.ack(word, status.to_bytes(2, "little") + gates.to_bytes(2, "little"))
        if word == 0x00FD:
            if not self.has_save:
                return b""               # older radars do not know this command
            self.saves += 1
            return self.ack(word, ok)
        return b""

    def reports(self, now):
        """What the radar says by itself at this moment."""
        if not self.alive or self.config or now < self.next_report:
            return b""
        self.next_report = now + self.report_every_ms
        if self.engineering:
            motion = [self.random.randrange(100, 9000) for _ in range(16)]
            still = [self.random.randrange(100, 9000) for _ in range(16)]
            return report(self.state, self.distance_cm, motion, still)
        if self.state == 0:
            return b"OFF\r\n"
        return f"distance:{self.distance_cm}\r\n".encode()


# ------------------------------------------------------------------ the test bench
class Bench:
    def __init__(self, model=None, start_ms=1000):
        self.machine = rv32_sim.Machine(HERE)
        self.machine.call("h_init")
        self.model = model
        self.now = start_ms & 0xFFFFFFFF
        self.to_driver = b""
        self.longest_tx = 0
        self.progress_seen = []
        self.phases_seen = []

    def feed(self, data):
        for index in range(0, len(data), 512):
            piece = data[index:index + 512]
            self.machine.write_bytes("H_RX", piece)
            self.machine.call("h_feed", len(piece), self.now)

    def state(self):
        self.machine.call("h_state")
        values = dict(zip(STATE_NAMES, self.machine.read_words("H_OUT", len(STATE_NAMES))))
        values["firmware"] = self.machine.read_bytes("H_FIRMWARE", 16).split(b"\0")[0].decode()
        return values

    def tick(self):
        count = self.machine.call("h_tick", self.now)
        self.longest_tx = max(self.longest_tx, count)
        return self.machine.read_bytes("H_TX", count) if count else b""

    def run(self, milliseconds, watch=False):
        for _ in range(milliseconds // 10):
            self.now = (self.now + 10) & 0xFFFFFFFF
            incoming = self.to_driver
            self.to_driver = b""
            if self.model is not None:
                incoming += self.model.reports(self.now)
            if incoming:
                self.feed(incoming)
            sent = self.tick()
            if sent and self.model is not None:
                self.to_driver += self.model.receive(sent, self.now)
            if watch:
                state = self.state()
                if not self.progress_seen or self.progress_seen[-1] != state["progress"]:
                    self.progress_seen.append(state["progress"])
                if not self.phases_seen or self.phases_seen[-1] != state["phase"]:
                    self.phases_seen.append(state["phase"])

    def call(self, name, *arguments):
        return self.machine.call(name, *arguments)


RESULTS = []


def check(name, condition, detail=""):
    RESULTS.append({"check": name, "passed": bool(condition), "detail": str(detail)})
    print(("  ok    " if condition else "  FAIL  ") + name + (f"   [{detail}]" if detail and not condition else ""))


def started_bench(model=None, start_ms=1000):
    bench = Bench(model or RadarModel(), start_ms)
    bench.run(4000)
    return bench


# ------------------------------------------------------------------ the checks
def test_reports():
    print("Reading the radar's reports")
    bench = Bench()
    check("manual's sample report is 141 bytes", len(MANUAL_SAMPLE_REPORT) == 141, len(MANUAL_SAMPLE_REPORT))
    bench.feed(MANUAL_SAMPLE_REPORT)
    state = bench.state()
    body = MANUAL_SAMPLE_REPORT[6:-4]
    energies = [int.from_bytes(body[3 + 4 * i:7 + 4 * i], "little") for i in range(32)]
    check("sample: someone moving at 102 cm", (state["target"], state["distance_cm"]) == (MOVING, 102), state)
    check("sample: strongest moving signal 4598 in gate 0",
          (state["motion_peak"], state["motion_gate"]) == (max(energies[:16]), 0) and state["motion_peak"] == 4598, state)
    check("sample: strongest still signal matches",
          (state["still_peak"], state["still_gate"]) == (max(energies[16:]), energies[16:].index(max(energies[16:]))), state)

    bench.feed(b"OFF\r\n")
    check("text 'OFF' = nobody", bench.state()["target"] == CLEAR)
    bench.feed(b"distance:123\r\n")
    state = bench.state()
    check("text 'distance:123' = someone at 123 cm", (state["target"], state["distance_cm"]) == (PRESENT, 123), state)
    before = bench.state()
    bench.feed(b"distance:abc\r\ndistance:\r\nhello\r\n" + b"x" * 80 + b"\r\ndistance:99999\r\n")
    after = bench.state()
    check("nonsense text changes nothing", (after["target"], after["distance_cm"], after["frames"]) ==
          (before["target"], before["distance_cm"], before["frames"]), after)

    # split into pieces of every size, with noise in between
    rng = random.Random(11)
    bench = Bench()
    stream = b""
    last = None
    for _ in range(300):
        last = (rng.randrange(3), rng.randrange(0, 1100))
        stream += bytes(rng.randrange(0x80, 0xF0) for _ in range(rng.randrange(0, 12)))
        stream += report(last[0], last[1], [rng.randrange(1 << 20) for _ in range(16)],
                         [rng.randrange(1 << 20) for _ in range(16)])
    position = 0
    while position < len(stream):
        size = rng.randrange(1, 70)
        bench.feed(stream[position:position + size])
        position += size
    state = bench.state()
    check("300 reports in random pieces with noise between: all read",
          state["frames"] == 300 and state["bad_frames"] == 0, state)
    check("last report wins", (state["target"] - 1, state["distance_cm"]) == last, (state, last))

    bench = Bench()
    good = report(2, 345, range(16), range(16))
    damaged = bytearray(good)
    damaged[-1] ^= 0xFF
    bench.feed(bytes(damaged))
    state = bench.state()
    check("report with a damaged end is thrown away", state["frames"] == 0 and state["bad_frames"] == 1, state)
    bench.feed(good[:60] + good + good + good)
    state = bench.state()
    check("a report cut short costs at most two, then reading resumes",
          state["frames"] >= 2 and (state["target"], state["distance_cm"]) == (STILL, 345), state)
    bench.feed(REPORT_HEAD + (0).to_bytes(2, "little") + REPORT_HEAD + (5000).to_bytes(2, "little") + good)
    state2 = bench.state()
    check("impossible lengths are refused and reading resumes", state2["frames"] == state["frames"] + 1, state2)
    bench.feed(report(7, 100, range(16), range(16)))
    state3 = bench.state()
    check("unknown state number is refused", state3["frames"] == state2["frames"] and state3["target"] == STILL, state3)


def test_start():
    print("Starting up")
    model = RadarModel()
    model.state, model.distance_cm = 1, 250
    bench = Bench(model)
    bench.run(1400)
    check("nothing is sent while the radar boots", not model.commands)
    state = bench.state()
    check("factory text reports are understood meanwhile", (state["target"], state["distance_cm"]) == (PRESENT, 250), state)
    bench.run(2600)
    expected = [MANUAL["enable"], MANUAL["version"], set_basic_frame(60, 15), MANUAL["mode"], MANUAL["end"]]
    check("start commands are the manual's frames, in order", model.words() == expected,
          [frame.hex() for frame in model.words()])
    state = bench.state()
    check("running, version read", state["phase"] == RUNNING and state["firmware"] == "v3.3.2", state)
    check("radar took range 6.0 m and delay 15 s", (model.params[1], model.params[4]) == (60, 15), model.params)
    check("full reports now: someone moving at 250 cm",
          (state["engineering"], state["target"], state["distance_cm"]) == (1, MOVING, 250), state)
    check("settings unchanged since start are not sent twice", state["job"] == 0 and len(model.commands) == 5)

    model = RadarModel(version="1.2.3", version_status=False)
    bench = started_bench(model)
    check("version answer without a status is read too", bench.state()["firmware"] == "1.2.3", bench.state())

    model = RadarModel()
    model.drop = {0x00FF: 2}
    bench = started_bench(model)
    check("two lost answers to 'enable' are survived", bench.state()["phase"] == RUNNING and bench.state()["failed_jobs"] == 0,
          bench.state())

    print("Supply check")
    model = RadarModel()
    bench = started_bench(model)
    seen = len(model.commands)
    bench.run(18000)
    expected = [MANUAL["enable"], command(0x0008, (5).to_bytes(2, "little")), MANUAL["mode"], MANUAL["end"]]
    check("supply check asks parameter 5 once", model.words()[seen:] == expected, [f.hex() for f in model.words()[seen:]])
    check("clean supply reported", bench.state()["power_state"] == 1)
    model = RadarModel()
    model.params[5] = 2
    bench = started_bench(model)
    model.params[5] = 2
    bench.run(18000)
    check("noisy supply reported", bench.state()["power_state"] == 2, bench.state())
    return


def test_settings():
    print("Changing settings")
    model = RadarModel()
    bench = started_bench(model)
    seen = len(model.commands)
    for distance in (40, 38, 36, 35):       # a slider being dragged
        bench.call("h_set_basic", distance, 30, bench.now)
        bench.run(300)
    bench.run(4000)
    expected = [MANUAL["enable"], set_basic_frame(35, 30), MANUAL["read_3f"], MANUAL["write_3f"], MANUAL["save"],
                MANUAL["mode"], MANUAL["end"]]
    check("a dragged slider is sent once, then stored (manual's frames)", model.words()[seen:] == expected,
          [f.hex() for f in model.words()[seen:]])
    state = bench.state()
    check("radar has 3.5 m / 30 s, driver says so", (model.params[1], model.params[4], state["settings_applied"]) == (35, 30, 1),
          state)
    check("radar reports again afterwards", state["phase"] == RUNNING and state["target"] != UNKNOWN, state)
    bench.call("h_set_basic", 3, 30, bench.now)
    bench.run(4000)
    check("range below the radar's minimum is held at 0.7 m", model.params[1] == 7, model.params[1])
    bench.call("h_set_basic", 500, 30, bench.now)
    bench.run(4000)
    check("range above the radar's maximum is held at 10 m", model.params[1] == 100, model.params[1])

    model = RadarModel()
    bench = started_bench(model)
    seen = len(model.commands)
    for _ in range(300):                    # the owner repeats the same wish 50 times a second
        bench.call("h_set_basic", 44, 12, bench.now)
        bench.run(20)
    sets = [frame for frame in model.words()[seen:] if frame[6:8] == bytes.fromhex("0700") and frame[8:10] == bytes.fromhex("0100")]
    check("the same wish repeated 50 times a second is sent once",
          sets == [set_basic_frame(44, 12)] and bench.state()["job"] == 0, [f.hex() for f in sets])
    bench.call("h_set_basic", 20, 12, bench.now)
    bench.run(1520)                         # the job is now on its way ...
    bench.call("h_set_basic", 21, 12, bench.now)   # ... and the wish changes in the middle of it
    bench.run(6000)
    check("a change in the middle of sending is not lost", model.params[1] == 21, model.params[1])

    model = RadarModel(version="v3.0.3", has_save=False)
    bench = started_bench(model)
    bench.call("h_set_basic", 50, 20, bench.now)
    bench.run(7000)
    state = bench.state()
    check("older radar without 'save': settings still applied",
          (model.params[1], model.params[4], state["settings_applied"], state["failed_jobs"]) == (50, 20, 1, 0), state)

    model = RadarModel()
    bench = started_bench(model)
    model.drop = {0x0007: 99}
    bench.call("h_set_basic", 45, 20, bench.now)
    bench.run(6000)
    state = bench.state()
    check("radar that will not take a setting: reported, radar put back to work",
          state["failed_jobs"] == 1 and state["settings_applied"] == 0 and model.config is False, state)
    model.drop = {}
    bench.run(12000)
    check("... and the setting is tried again later", model.params[1] == 45 and bench.state()["settings_applied"] == 1,
          (model.params[1], bench.state()))


def test_calibration():
    print("Calibration")
    model = RadarModel()
    bench = started_bench(model)
    seen = len(model.commands)
    bench.call("h_press", bench.now)
    check("countdown starts at 10 s", bench.state()["phase"] == COUNTDOWN and bench.call("h_countdown", bench.now) == 10)
    bench.run(4500)
    check("countdown shows 6 s after 4.5 s", bench.call("h_countdown", bench.now) == 6, bench.call("h_countdown", bench.now))
    check("nothing sent during the countdown", len(model.commands) == seen)
    bench.run(5600)
    check("learning starts when the countdown ends", bench.state()["phase"] == CALIBRATING, bench.state())
    bench.run(12000, watch=True)
    words = model.words()[seen:]
    polls = [frame for frame in words if frame == MANUAL["progress"]]
    others = [frame for frame in words if frame != MANUAL["progress"]]
    expected = [MANUAL["enable"], MANUAL["auto"], MANUAL["interference"], MANUAL["read_3f"], MANUAL["write_3f"],
                MANUAL["save"], MANUAL["mode"], MANUAL["end"]]
    check("calibration commands are the manual's frames, in order", others[:len(expected)] == expected,
          [f.hex() for f in others])
    check("progress was asked about twice a second", 10 <= len(polls) <= 14, len(polls))
    check("progress only went up, to 100 %", bench.progress_seen == sorted(bench.progress_seen) and
          bench.progress_seen[-1] == 100, bench.progress_seen)
    state = bench.state()
    check("result: good, stored in the radar, back at work",
          (state["outcome"], state["calibration_finished"], state["phase"], model.saves) == (CAL_OK, 1, RUNNING, 1), state)
    check("radar reports again afterwards", state["target"] != UNKNOWN and model.engineering, state)

    model = RadarModel()
    bench = started_bench(model)
    bench.call("h_set_factors", 45, 30, 45)
    model.interference = (1, 0x0006)
    bench.call("h_press", bench.now)
    bench.run(22000)
    state = bench.state()
    check("chosen sensitivity reaches the radar", model.auto_factors == (45, 30, 45), model.auto_factors)
    check("movement while learning is reported with its gates",
          (state["outcome"], state["outcome_gates"]) == (CAL_MOVEMENT, 6), state)

    model = RadarModel()
    bench = started_bench(model)
    seen = len(model.commands)
    bench.call("h_press", bench.now)
    bench.run(3000)
    bench.call("h_press", bench.now)
    bench.run(12000)
    state = bench.state()
    check("second press during the countdown cancels", state["phase"] == RUNNING and len(model.commands) == seen and
          state["outcome"] == CAL_NONE, state)

    model = RadarModel()
    bench = started_bench(model)
    bench.call("h_press", bench.now)
    bench.run(12000)
    bench.call("h_press", bench.now)
    bench.run(10000)
    state = bench.state()
    check("a press while learning does not disturb it", state["outcome"] == CAL_OK and
          sum(1 for frame in model.words() if frame == MANUAL["auto"]) == 1, state)

    model = RadarModel()
    bench = started_bench(model)
    model.drop = {0x000A: 2}
    bench.call("h_press", bench.now)
    bench.run(24000)
    check("two lost progress answers are survived", bench.state()["outcome"] == CAL_OK, bench.state())

    model = RadarModel()
    model.auto_refused = True
    bench = started_bench(model)
    seen = len(model.commands)
    bench.call("h_press", bench.now)
    bench.run(13000)
    state = bench.state()
    check("radar refusing to learn: failure reported, radar put back to work",
          state["outcome"] == CAL_FAILED and state["phase"] == RUNNING and model.words()[-2:] == [MANUAL["mode"], MANUAL["end"]]
          and model.saves == 0, state)

    model = RadarModel()
    model.auto_stuck_at = 50
    bench = started_bench(model)
    bench.call("h_press", bench.now)
    bench.run(185000)
    state = bench.state()
    check("learning that hangs at 50 % still running after 3 min", state["phase"] == CALIBRATING and state["progress"] == 50, state)
    bench.run(10000)
    state = bench.state()
    check("... is given up after that, radar put back to work",
          state["outcome"] == CAL_FAILED and state["phase"] == RUNNING and model.config is False, state)

    model = RadarModel()
    bench = started_bench(model)
    bench.call("h_press", bench.now)
    bench.run(11000)
    model.alive = False                     # cable pulled while learning
    bench.run(12000)
    state = bench.state()
    check("radar unplugged while learning: failure reported", state["outcome"] == CAL_FAILED, state)


def test_faults():
    print("Faults")
    model = RadarModel()
    model.alive = False
    bench = Bench(model)
    bench.run(5000)
    state = bench.state()
    check("silent radar: 'no answer' within 5 s", state["phase"] == NO_ANSWER and state["target"] == UNKNOWN, state)
    bench.run(60000)
    check("silent radar: command buffer never over 32 bytes", bench.longest_tx <= 32, bench.longest_tx)
    model.alive = True
    model.state, model.distance_cm = 2, 180
    bench.run(13000)
    state = bench.state()
    check("radar plugged in later: found and set up within 13 s",
          (state["phase"], state["engineering"], state["target"], state["distance_cm"]) == (RUNNING, 1, STILL, 180), state)

    model = RadarModel()
    model.state, model.distance_cm = 1, 90
    bench = started_bench(model)
    bench.call("h_set_basic", 42, 25, bench.now)
    bench.run(5000)
    model.power_on()                        # the radar alone loses power and forgets
    bench.run(13000)
    state = bench.state()
    check("radar restarted alone: set up again by itself within 13 s",
          (state["engineering"], model.params[1], model.params[4]) == (1, 42, 25), (state, model.params[1], model.params[4]))

    model = RadarModel()
    model.state = 1
    bench = started_bench(model)
    model.alive = False
    bench.run(4500)
    check("reports stop: last state kept for 4.5 s", bench.state()["target"] == MOVING, bench.state())
    bench.run(1500)
    state = bench.state()
    check("reports stop: 'unknown' and 'no answer' after 5 s", state["target"] == UNKNOWN and state["phase"] == NO_ANSWER, state)
    model.alive = True
    bench.run(12000)
    check("reports resume: running again", bench.state()["phase"] == RUNNING and bench.state()["target"] == MOVING, bench.state())

    model = RadarModel(has_engineering=False)
    model.state, model.distance_cm = 1, 333
    bench = started_bench(model)
    bench.run(30000)
    state = bench.state()
    check("radar without the full report form: presence and distance still given",
          (state["phase"], state["target"], state["distance_cm"]) == (RUNNING, PRESENT, 333), state)
    tries = sum(1 for frame in model.words() if frame == MANUAL["version"])
    bench.run(120000)
    check("... and it is not pestered: three set-up attempts, then left in peace",
          tries == 3 and sum(1 for frame in model.words() if frame == MANUAL["version"]) == 3,
          (tries, sum(1 for frame in model.words() if frame == MANUAL["version"])))

    model = RadarModel()
    model.state, model.distance_cm = 2, 77
    bench = Bench(model, start_ms=0xFFFFFFFF - 6000)   # the millisecond clock rolls over to zero after 49.7 days
    bench.run(4000)
    bench.call("h_press", bench.now)
    bench.run(24000)
    state = bench.state()
    check("clock roll-over in the middle of a calibration is harmless",
          (state["outcome"], state["phase"], state["target"], state["distance_cm"]) == (CAL_OK, RUNNING, STILL, 77), state)
    check("the model never saw a badly formed command", model.badly_formed == 0)


def main():
    test_reports()
    test_start()
    test_settings()
    test_calibration()
    test_faults()
    failed = [result for result in RESULTS if not result["passed"]]
    (HERE / "results.json").write_text(json.dumps({"checks": len(RESULTS), "failed": len(failed), "results": RESULTS}, indent=1))
    print(f"\n{len(RESULTS) - len(failed)} of {len(RESULTS)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
