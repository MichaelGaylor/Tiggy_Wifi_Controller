#!/usr/bin/env python3
"""
Tests of the galvo output: the controller telling a scan head where to put
its two mirrors, over XY2-100, in place of driving the X and Y motors.

Runs against tools/firmware_sim.py (the firmware's own motion code on a PC):

    python tools/firmware_sim.py --quiet &
    python tools/galvo_test.py

The simulator sends the words as the ESP32-S3 does - a ring of blocks, each
made again as soon as it has gone out - and has a scan head on the end of
them, which is given the three signals a clock period at a time and nothing
else: it finds the words by the sync signal and takes each one whose control
bits and parity are right.  The tests move X and Y the way a host does and
look at where that scan head has been told to put its mirrors.

(With tools/tiggy_sim.py, which is a model and has no words to send, the
tests that look at the words themselves are left out.)
"""

import argparse
import bisect
import struct
import sys
import time

from protocol_conformance import Client, Sim, ramp_move

GALVO_MODE, GALVO_COUNTS, GALVO_CHECK, GALVO_LATE, INVERT_DIR = 0x0602, 0x0603, 0x0604, 0x0605, 0x0301
CHECK_NONE, CHECK_GOOD, CHECK_NOT_ON, CHECK_MOVING = 0, 1, 2, 10
STATUS_GALVO = 0x10
MIDDLE = 0x8000
LAG_US = 320                # a ring of four blocks of eight words
IDLE, RUN, JOG, HOMING, ALARM, ESTOP = 0, 1, 3, 4, 6, 7


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-k", default="", help="only run tests whose name contains this")
    args = ap.parse_args()

    sim = Sim()
    c = Client("127.0.0.1")
    c.connect()
    info = c.handshake()
    words = "taken" in sim(cmd="get").get("galvo", {})      # the simulator has a scan head to look at
    results = []
    stream_no = [40]

    def test(name, fn, needs_words=False):
        if args.k and args.k not in name:
            return
        if needs_words and not words:
            results.append((name, "skipped"))
            print("SKIP  %s" % name)
            return
        try:
            fn()
            results.append((name, "ok"))
            print("ok    %s" % name)
        except Exception as e:                      # one failed test must not hide the others
            results.append((name, "FAIL: %s" % e))
            print("FAIL  %s: %s" % (name, e))

    def new_stream():
        stream_no[0] = (stream_no[0] + 1) & 0xFF
        c.flush(stream_no[0])
        return stream_no[0]

    def recover():
        sim(cmd="set", estop=0, probe=0, limits=0, probe_z=None, loss=0, dup=0, reorder=0)
        c.io.update(misc=0, spindle=0, rpm=0, coolant=0, flags=0x03)
        c.send(3, struct.pack("<B3x", 0xFF))
        for n in range(30):
            s = c.pump(0.1)
            if s and s["state"] in (ALARM, ESTOP):
                c.send(7)
            elif s and s["state"] == IDLE and not s["jog"]:
                return s
            elif s and n == 10:
                c.send(4)
        raise AssertionError("the controller did not come back to IDLE: %s" % c.status)

    def restart_with(settings):
        """Store settings; a controller restarts to take up the ones that need it."""
        for key, value in settings.items():
            c.cfg_set(key, 0, value)
        try:
            c.tcp_call(0x45)
            c.tcp.settimeout(3.0)
            while c.tcp.recv(256):                  # the controller closes the connection as it restarts
                pass
        except OSError:
            pass
        c.tcp.close()
        c.tcp = None
        end = time.perf_counter() + 10.0
        while True:
            try:
                c.connect()
                c.handshake()
                break
            except OSError:
                assert time.perf_counter() < end, "the controller did not come back after the restart"
                time.sleep(0.2)
        c.status = None
        c.wait(lambda s: s["state"] == IDLE, 3.0, "IDLE after the restart")
        return recover()

    def move(steps, seconds=0.5):
        c.stream(new_stream(), ramp_move(steps, seconds))
        return c.wait(lambda s: s["state"] == IDLE and s["queued_ms"] == 0, seconds + 5.0, "the move to finish")

    def go_to(x, y, seconds=0.5):
        pos = c.pump(0.1)["pos"]
        if pos[0] != x or pos[1] != y:
            move([x - pos[0], y - pos[1], 0, 0, 0, 0], seconds)

    def galvo():
        return sim(cmd="get")["galvo"]

    def mirrors(settle=0.05):
        c.pump(settle)                              # (what the mirrors are told lags the axes by a third of a millisecond)
        g = galvo()
        return g["x"], g["y"]

    def count(steps, per_step, reverse=False):
        v = MIDDLE + (-steps if reverse else steps) * per_step
        return max(0, min(65535, v))

    # ------------------------------------------------------------------ tests
    def t_off():
        """Without the setting X and Y are motors, as they always were."""
        s = restart_with({GALVO_MODE: 0, GALVO_COUNTS: 4})
        assert not s["flags"] & STATUS_GALVO, "the status says the galvo output is running"
        assert c.cfg_get(GALVO_MODE) == 0 and c.cfg_get(GALVO_COUNTS) == 4, "the settings were not kept"
        sim(cmd="clear")
        s = move([400, -300, 0, 0, 0, 0])
        g = sim(cmd="get")
        assert g["steps"][0] == 400 and g["steps"][1] == 300, "X and Y made %s steps" % g["steps"][:2]
        assert not g["galvo"]["on"], "the galvo output is on"
        move([-400, 300, 0, 0, 0, 0])

    def t_on():
        """The setting takes effect with a restart, and the status says that it has."""
        c.cfg_set(GALVO_MODE, 0, 1)
        s = c.pump(0.3)
        assert not s["flags"] & STATUS_GALVO, "the galvo output began without a restart"
        s = restart_with({GALVO_MODE: 1, GALVO_COUNTS: 4})
        assert s["flags"] & STATUS_GALVO, "the status does not say the galvo output is running"
        assert s["pos"][0] == 0 and s["pos"][1] == 0, "X and Y do not begin at 0: %s" % s["pos"][:2]
        assert s["homed"] & 3 == 3, "the mirrors do not count as homed (homed %02X)" % s["homed"]
        assert c.cfg_get(GALVO_MODE) == 1, "the setting reads back as %d" % c.cfg_get(GALVO_MODE)
        if words:
            g = galvo()
            assert g["on"] and g["counts_per_step"] == 4, "the simulator's galvo output: %s" % g
            assert (g["x"], g["y"]) == (MIDDLE, MIDDLE), "the mirrors begin at %d, %d, not in the middle" % (g["x"], g["y"])
            assert g["taken"] > 1000 and g["refused"] == 0, "words taken %d, refused %d" % (g["taken"], g["refused"])

    def t_move():
        """A streamed move takes the mirrors where it takes the axes, and no step pulse leaves a pin."""
        recover()
        go_to(0, 0)
        sim(cmd="clear")
        before = galvo()
        s = move([1500, -900, 0, 0, 0, 0])
        assert s["pos"][0] == 1500 and s["pos"][1] == -900, "the axes are at %s" % s["pos"][:2]
        x, y = mirrors()
        g = sim(cmd="get")
        assert (x, y) == (count(1500, 4), count(-900, 4)), "the mirrors are at %d, %d, not %d, %d" % (
            x, y, count(1500, 4), count(-900, 4))
        assert g["steps"][0] == 0 and g["steps"][1] == 0, "step pulses left the pins of X and Y: %s" % g["steps"][:2]
        assert g["galvo"]["refused"] == before["refused"] == 0, "the scan head refused %d words" % g["galvo"]["refused"]
        go_to(0, 0)
        assert mirrors() == (MIDDLE, MIDDLE), "back at 0 the mirrors are at %s" % (mirrors(),)

    def t_path():
        """All the way along a move the mirrors are where the axes were a third of a millisecond before,
        and not one word is missing from the stream."""
        recover()
        go_to(0, 0)
        best = None
        for axis in (0, 1):
            sim(cmd="trace", axis=axis)
            sim(cmd="galvo_trace", on=1)
            steps = [0] * 6
            steps[axis] = 3000 if axis == 0 else -3000
            move(steps, 0.6)
            c.pump(0.05)
            tr = sim(cmd="trace_read")
            heard = sim(cmd="galvo_read")["galvo"]
            sim(cmd="galvo_trace", on=0)
            sim(cmd="trace", axis=-1)
            assert len(tr["pos"]) == 3000, "%d steps of the axis recorded" % len(tr["pos"])
            assert len(heard) > 50000, "%d words recorded" % len(heard)
            gaps = set(round(heard[i + 1][0] - heard[i][0]) for i in range(len(heard) - 1))
            assert gaps == {10}, "the words do not follow each other every 10 microseconds: gaps of %s" % sorted(gaps)

            def worst(lag):
                w = 0
                for t, x, y in heard:
                    i = bisect.bisect_right(tr["t"], t - lag)
                    at = tr["pos"][i - 1] if i else 0
                    w = max(w, abs((x, y)[axis] - count(at, 4)))
                return w

            err = worst(LAG_US)
            assert err <= 2 * 4 + 1, "the %s mirror is up to %d counts from where the axis was %d us before" % (
                "XY"[axis], err, LAG_US)
            other = set(h[2 - axis] for h in heard)
            assert other == {MIDDLE}, "the other mirror moved: %s" % sorted(other)[:5]
            # and that is the lag: a block sooner or later fits worse
            assert worst(LAG_US - 160) > err and worst(LAG_US + 160) > err, "the lag is not %d us (errors %d, %d, %d)" % (
                LAG_US, worst(LAG_US - 160), err, worst(LAG_US + 160))
            best = err if best is None else max(best, err)
            steps[axis] = -steps[axis]
            move(steps, 0.6)
        print("        worst error along the path: %d counts of 65536" % best)

    def t_other_axes():
        """Z is a motor still."""
        recover()
        sim(cmd="clear")
        s0 = c.pump(0.1)
        move([0, 0, 500, 0, 0, 0])
        g = sim(cmd="get")
        assert g["steps"][2] == 500, "Z made %d steps" % g["steps"][2]
        move([0, 0, -500, 0, 0, 0])
        assert c.pump(0.1)["pos"][2] == s0["pos"][2], "Z did not come back"

    def t_jog():
        """Jogging moves a mirror like any axis."""
        recover()
        go_to(0, 0)
        c.send(2, struct.pack("<BbBBI", 1, 1, 0, 0, 3000))
        c.wait(lambda s: s["state"] == JOG, 1.0, "the jog to begin")
        c.pump(0.4)
        c.send(3, struct.pack("<B3x", 1))
        s = c.wait(lambda s: s["state"] == IDLE and not s["jog"], 3.0, "the jog to stop")
        assert s["pos"][1] > 500, "Y jogged only to %d" % s["pos"][1]
        x, y = mirrors()
        assert (x, y) == (MIDDLE, count(s["pos"][1], 4)), "the mirrors are at %d, %d with Y at %d" % (x, y, s["pos"][1])
        go_to(0, 0)

    def t_home_mirrors():
        """A mirror has nothing to home: a home command for X is answered at once, and nothing moves."""
        recover()
        go_to(500, -200)
        before = mirrors()
        del c.home_done[:]
        c.send(8, struct.pack("<B3x", 0x01))
        seen = set()
        end = time.perf_counter() + 1.0
        while time.perf_counter() < end and not c.home_done:
            seen.add(c.pump(0.02)["state"])
        assert c.home_done == [(0x01, 1)], "homing complete: %s" % c.home_done
        assert HOMING not in seen, "the controller went homing"
        s = c.pump(0.2)
        assert s["pos"][0] == 500 and s["pos"][1] == -200, "X and Y are at %s" % s["pos"][:2]
        assert s["homed"] & 3 == 3 and s["state"] == IDLE, "homed %02X, state %d" % (s["homed"], s["state"])
        assert mirrors() == before, "the mirrors moved from %s to %s" % (before, mirrors())

    def t_home_with_motor():
        """Homed together with a motor, the motor goes to its switch and the mirror stays where it is."""
        recover()
        go_to(500, -200)
        before = mirrors()
        del c.home_done[:]
        c.cfg_set(0x0022, 2, 60000)
        payload = struct.pack("<BBBB18I6B2x", 0x05, 0x00, 1, 0, *([3000] * 6 + [300] * 6 + [200] * 6 + list(range(6))))
        c.send(8, payload)
        c.wait(lambda s: s["state"] == HOMING, 1.0, "HOMING state")
        s = c.wait(lambda s: s["state"] != HOMING, 30.0, "homing to finish")
        assert s["state"] == IDLE and s["homed"] & 7 == 7, "homing failed: %s" % s
        assert s["pos"][2] == 0, "Z is at %d after homing" % s["pos"][2]
        assert s["pos"][0] == 500 and s["pos"][1] == -200, "X and Y are at %s" % s["pos"][:2]
        c.pump(0.2)
        assert c.home_done == [(0x05, 1)], "homing complete: %s" % c.home_done
        assert mirrors() == before, "the mirrors moved from %s to %s" % (before, mirrors())
        go_to(0, 0)

    def t_no_switches():
        """A mirror has no limit switch: whatever is on the X input stops nothing.  Z's switch still does."""
        recover()
        c.stream(new_stream(), [([20, 0, 0, 0, 0, 0], 10000, 0)] * 100 + [([-20, 0, 0, 0, 0, 0], 10000, 0)] * 99 +
                 [([-20, 0, 0, 0, 0, 0], 10000, 2)])
        c.wait(lambda s: s["state"] == RUN, 2.0, "motion to start")
        sim(cmd="set", limits=1)
        s = c.wait(lambda s: s["state"] != RUN and s["queued_ms"] == 0, 6.0, "the move to finish")
        assert s["state"] == IDLE and s["alarm"] == 0, "state %d, alarm %d with the X input operated" % (s["state"], s["alarm"])
        sim(cmd="set", limits=0)
        c.stream(new_stream(), [([20, 0, 0, 0, 0, 0], 10000, 0)] * 100)
        c.wait(lambda s: s["state"] == RUN, 2.0, "motion to start")
        sim(cmd="set", limits=4)
        s = c.wait(lambda s: s["state"] == ALARM, 1.0, "ALARM on Z's switch")
        assert s["alarm"] == 3, "alarm code %d" % s["alarm"]
        recover()
        go_to(0, 0)

    def t_field_edge():
        """Past the end of the field the mirror waits at the end, and comes back with the axis."""
        recover()
        go_to(0, 0)
        s = move([9000, -9000, 0, 0, 0, 0], 1.2)             # the field ends at 8192 steps of 4 counts
        assert s["pos"][0] == 9000 and s["pos"][1] == -9000, "the axes are at %s" % s["pos"][:2]
        assert mirrors() == (65535, 0), "off the field the mirrors are at %s" % (mirrors(),)
        move([-1000, 1000, 0, 0, 0, 0])
        assert mirrors() == (count(8000, 4), count(-8000, 4)), "back on the field the mirrors are at %s" % (mirrors(),)
        go_to(0, 0, 1.2)
        assert mirrors() == (MIDDLE, MIDDLE), "back at 0 the mirrors are at %s" % (mirrors(),)
        assert galvo()["refused"] == 0, "the scan head refused %d words" % galvo()["refused"]

    def t_reverse():
        """The direction inversion of an axis turns its mirror the other way."""
        recover()
        go_to(600, 250)
        assert mirrors() == (count(600, 4), count(250, 4)), "the mirrors are at %s" % (mirrors(),)
        c.cfg_set(INVERT_DIR, 0, 0x01)
        assert mirrors() == (count(600, 4, True), count(250, 4)), "with X reversed the mirrors are at %s" % (mirrors(),)
        c.cfg_set(INVERT_DIR, 0, 0x02)
        assert mirrors() == (count(600, 4), count(250, 4, True)), "with Y reversed the mirrors are at %s" % (mirrors(),)
        c.cfg_set(INVERT_DIR, 0, 0x00)
        assert mirrors() == (count(600, 4), count(250, 4)), "put back, the mirrors are at %s" % (mirrors(),)
        go_to(0, 0)

    def t_estop():
        """An emergency stop leaves the mirrors where they are, and the words do not stop."""
        recover()
        go_to(0, 0)
        c.stream(new_stream(), [([20, 10, 0, 0, 0, 0], 10000, 0)] * 100)
        c.wait(lambda s: s["state"] == RUN and s["pos"][0] > 300, 3.0, "motion")
        c.send(4)
        s = c.wait(lambda s: s["state"] == ESTOP, 1.0, "ESTOP")
        s = c.pump(0.2)
        at = mirrors()
        assert at == (count(s["pos"][0], 4), count(s["pos"][1], 4)), "stopped at %s the mirrors are at %s" % (s["pos"][:2], at)
        g0 = galvo()
        c.pump(0.5)
        g1 = galvo()
        assert g1["taken"] - g0["taken"] > 30000 and g1["refused"] == 0, "in half a second %d words came, %d refused" % (
            g1["taken"] - g0["taken"], g1["refused"])
        assert (g1["x"], g1["y"]) == at, "the mirrors drifted from %s to %s" % (at, (g1["x"], g1["y"]))
        recover()
        go_to(0, 0)

    def t_counts():
        """Counts per step: more of them, more travel for a step; a number that cannot be is the usual 16."""
        recover()
        go_to(0, 0)
        restart_with({GALVO_COUNTS: 64})
        move([100, -50, 0, 0, 0, 0])
        assert mirrors() == (count(100, 64), count(-50, 64)), "at 64 counts a step the mirrors are at %s" % (mirrors(),)
        go_to(0, 0)
        restart_with({GALVO_COUNTS: 0})
        move([100, -50, 0, 0, 0, 0])
        assert mirrors() == (count(100, 16), count(-50, 16)), "at 0 counts a step the mirrors are at %s" % (mirrors(),)
        go_to(0, 0)

    def checked():
        """Have the controller check its galvo signals: (how it went, words read back good, clock in kHz)."""
        c.cfg_set(GALVO_CHECK, 2, 1)
        v = c.cfg_get(GALVO_CHECK)
        return v >> 24, (v >> 12) & 0xFFF, v & 0xFFF

    def t_check():
        """The controller's check of its own signals, as a host asks for it and reads how it went."""
        recover()
        go_to(0, 0)
        restart_with({GALVO_COUNTS: 8})
        restart_with({GALVO_COUNTS: 16})
        assert c.cfg_get(GALVO_CHECK) >> 24 == CHECK_NONE, "a check is reported that nobody asked for since the restart"
        result, good, khz = checked()
        assert result == CHECK_GOOD, "the check says %d" % result
        assert good > 0 and khz == 2000, "%d words read back good, the clock at %d kHz" % (good, khz)
        assert c.cfg_get(GALVO_LATE) == 0, "words were sent late"
        c.stream(new_stream(), ramp_move([1500, 0, 0, 0, 0, 0], 1.0))
        c.wait(lambda s: s["state"] == RUN, 2.0, "the move to begin")
        result = checked()[0]
        assert result == CHECK_MOVING, "asked for while moving, the check says %d" % result
        c.wait(lambda s: s["state"] == IDLE and s["queued_ms"] == 0, 6.0, "the move to finish")
        assert mirrors()[0] == count(1500, 16), "the check asked for while moving disturbed the move: X mirror at %d" % mirrors()[0]
        go_to(0, 0)

    def t_off_again():
        """Turned off, X and Y are motors again, and unhomed ones."""
        recover()
        go_to(0, 0)
        s = restart_with({GALVO_MODE: 0, GALVO_COUNTS: 16})
        assert not s["flags"] & STATUS_GALVO, "the status still says the galvo output is running"
        if words:
            assert checked()[0] == CHECK_NOT_ON, "with the galvo output off its check says %d" % checked()[0]
        assert s["homed"] & 3 == 0, "X and Y still count as homed (homed %02X)" % s["homed"]
        sim(cmd="clear")
        move([200, 200, 0, 0, 0, 0])
        g = sim(cmd="get")
        assert g["steps"][0] == 200 and g["steps"][1] == 200, "X and Y made %s steps" % g["steps"][:2]
        move([-200, -200, 0, 0, 0, 0])

    if info["fw"] < (1 << 24) | (4 << 16):
        print("The controller's firmware is older than 1.4.0: it has no galvo output.")
        return 1
    test("off: X and Y are motors", t_off)
    test("on: after a restart, and the status says so", t_on)
    test("a streamed move takes the mirrors with it, and no step pulse leaves a pin", t_move, needs_words=True)
    test("the mirrors follow the path, a third of a millisecond behind, with no word missing", t_path, needs_words=True)
    test("the other axes are motors still", t_other_axes)
    test("jogging moves a mirror", t_jog, needs_words=True)
    test("homing a mirror: nothing to do, and said at once", t_home_mirrors)
    test("homing a mirror together with a motor", t_home_with_motor)
    test("a mirror has no limit switch", t_no_switches)
    test("past the end of the field the mirror waits at the end", t_field_edge, needs_words=True)
    test("direction inversion turns a mirror the other way", t_reverse, needs_words=True)
    test("emergency stop: the mirrors stay, the words go on", t_estop, needs_words=True)
    test("counts per step", t_counts, needs_words=True)
    test("the controller's check of its signals, asked for by a host", t_check, needs_words=True)
    test("off again: X and Y are motors, and not homed", t_off_again)

    try:
        recover()
    except AssertionError:
        pass
    failed = [r for r in results if r[1].startswith("FAIL")]
    print("\n%d passed, %d failed, %d skipped" % (
        sum(1 for r in results if r[1] == "ok"), len(failed), sum(1 for r in results if r[1] == "skipped")))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
