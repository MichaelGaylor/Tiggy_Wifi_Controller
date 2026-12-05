#!/usr/bin/env python3
"""
Tests of firmware behaviour that the protocol conformance suite does not
reach: G-code mode's speed-described moves, feed hold, homing started
locally, a host that falls behind, a laser's power carried by the motion,
and the quality of the pulse train.

Runs against tools/firmware_sim.py (the firmware's own motion code on a PC):

    python tools/firmware_sim.py --quiet &
    python tools/firmware_selftest.py
"""

import math
import struct
import sys
import time

from protocol_conformance import Client, Sim, ramp_move

RUN, HOLD, IDLE = "RUN", "HOLD", "IDLE"


def main():
    sim = Sim()
    c = Client("127.0.0.1")
    results = []

    def test(name, fn):
        try:
            fn()
            results.append((name, "ok"))
            print("ok    %s" % name)
        except Exception as e:                      # one failed test must not hide the others
            results.append((name, "FAIL: %s" % e))
            print("FAIL  %s: %s" % (name, e))

    def get():
        return sim(cmd="get")

    def wait(cond, timeout, what):
        end = time.perf_counter() + timeout
        s = get()
        while time.perf_counter() < end:
            s = get()
            if cond(s):
                return s
            c.pump(0.01)                                # keeps the host heartbeat going
        raise AssertionError("timed out waiting for %s (state %s, alarm %s, pos %s)"
                             % (what, s["state"], s["alarm"], s["pos"][:3]))

    def idle():
        if get()["state"] in (RUN, HOLD):               # a failed test left something playing: abort it
            c.send(4)
            c.pump(0.2)
        if get()["state"] in ("ESTOP", "ALARM"):
            sim(cmd="set", estop=0, limits=0, probe=0, probe_z=None)
            c.send(7)
            c.pump(0.2)
        # the simulated machine: switches far away unless a test wants them, axes in the middle
        sim(cmd="set", lim_lo=[-4000000] * 6, lim_hi=[4000000] * 6)
        return wait(lambda s: s["state"] == IDLE and not s["busy"], 5.0, "controller idle")

    def legacy(steps, entry, exit_, accel, duration_us=0):
        assert sim(cmd="legacy", steps=steps, entry=entry, exit=exit_, accel=accel, duration_us=duration_us)["ok"]

    # ----------------------------------------------------------------- tests
    def t_legacy_triangle():
        p0 = idle()["pos"]
        sim(cmd="clear")
        t0 = time.perf_counter()
        legacy([2000, 1000, 0, 0, 0, 0], 0, 0, 20000)
        wait(lambda s: s["state"] == RUN, 1.0, "move to start")
        s = wait(lambda s: s["state"] == IDLE and not s["busy"], 5.0, "move to finish")
        took = time.perf_counter() - t0
        d = [s["pos"][i] - p0[i] for i in range(6)]
        assert d == [2000, 1000, 0, 0, 0, 0], "position delta %s" % d
        expect = 2 * math.sqrt(2000 / 20000.0)          # accelerate half way, decelerate the rest
        assert expect - 0.05 <= took <= expect + 0.25, "took %.3f s, expected about %.3f s" % (took, expect)
        peak = math.sqrt(20000.0 * 2000)
        assert s["min_gap_us"][0] >= 0.9e6 / peak, "X stepped faster than the profile allows: %s us" % s["min_gap_us"][0]

    def t_legacy_cruise_speed():
        p0 = idle()["pos"]
        sim(cmd="clear")
        t0 = time.perf_counter()
        legacy([4000, 0, 0, 0, 0, 0], 0, 0, 20000, duration_us=2000000)     # cruise at 2000 steps/s
        s = wait(lambda s: s["state"] == IDLE and not s["busy"] and s["pos"][0] != p0[0], 6.0, "move to finish")
        took = time.perf_counter() - t0
        assert s["pos"][0] - p0[0] == 4000, "moved %d" % (s["pos"][0] - p0[0])
        assert 2.0 <= took <= 2.4, "took %.3f s, expected about 2.1 s" % took
        assert s["min_gap_us"][0] >= 480, "cruise speed exceeded: step gap %s us" % s["min_gap_us"][0]

    def t_legacy_chain():
        p0 = idle()["pos"]
        sim(cmd="clear")
        t0 = time.perf_counter()
        legacy([1000, 500, 0, 0, 0, 0], 0, 2000, 20000, duration_us=500000)
        legacy([2000, 1000, 0, 0, 0, 0], 2000, 2000, 20000, duration_us=1000000)
        legacy([1000, 500, 0, 0, 0, 0], 2000, 0, 20000, duration_us=500000)
        s = wait(lambda s: s["state"] == IDLE and not s["busy"] and s["pos"][0] - p0[0] == 4000, 6.0, "moves to finish")
        took = time.perf_counter() - t0
        assert s["pos"][1] - p0[1] == 2000, "Y moved %d" % (s["pos"][1] - p0[1])
        assert 2.0 <= took <= 2.4, "took %.3f s, expected about 2.1 s (no stop between the moves)" % took
        assert s["min_gap_us"][0] >= 480, "speed spike at a junction: step gap %s us" % s["min_gap_us"][0]

    def t_feed_hold():
        p0 = idle()["pos"]
        legacy([-4000, 0, 0, 0, 0, 0], 0, 0, 20000, duration_us=2000000)
        wait(lambda s: s["state"] == RUN and s["feed"] > 1500, 2.0, "cruise")
        sim(cmd="hold")
        s = wait(lambda s: s["state"] == HOLD and s["feed"] == 0, 1.0, "standstill after hold")
        held = s["pos"][0]
        assert held != p0[0] and held - p0[0] != -4000, "hold did not stop mid-move"
        c.pump(0.3)
        assert get()["pos"][0] == held, "axis moved while held"
        sim(cmd="resume")
        s = wait(lambda s: s["state"] == IDLE and not s["busy"], 5.0, "move to finish after resume")
        assert s["pos"][0] - p0[0] == -4000, "moved %d in total" % (s["pos"][0] - p0[0])

    def stop_gaps():
        """Times between the traced axis's last steps, in microseconds."""
        t = sim(cmd="trace_read")["t"]
        assert len(t) > 20, "no steps traced"
        return [b - a for a, b in zip(t, t[1:])]

    def cruise(steps_per_s=2000, moves=3):
        """Speed-described moves of X at a steady speed, as an older host or G-code mode queues them."""
        for n in range(moves):
            legacy([2 * steps_per_s, 0, 0, 0, 0, 0], 0 if n == 0 else steps_per_s, steps_per_s if n < moves - 1 else 0,
                   20000, duration_us=2000000)
        wait(lambda s: s["state"] == RUN and s["feed"] > 0.95 * steps_per_s, 2.0, "cruise")
        c.pump(0.2)

    def t_feed_hold_slows_down():
        # only a moment of such a move is ever in the step engine's queue: the stop must not end with it
        idle()
        sim(cmd="trace", axis=0)
        cruise()
        sim(cmd="hold")
        wait(lambda s: s["state"] == HOLD and s["feed"] == 0, 1.0, "standstill after hold")
        last = stop_gaps()[-1]
        assert last >= 2500, "the axis stopped dead from %d steps/s on a feed hold" % (1e6 / last)
        sim(cmd="resume")
        wait(lambda s: s["state"] == IDLE and not s["busy"], 8.0, "moves to finish after resume")

    def t_old_host_stop():
        # a host older than protocol 1.2 stops by its reset packet (the Stop button of TiggyUGS)
        p0 = idle()["pos"]
        sim(cmd="trace", axis=0)
        cruise()
        c.send(7)
        s = wait(lambda s: s["state"] == IDLE and not s["busy"], 2.0, "standstill after the reset")
        moved = s["pos"][0] - p0[0]
        assert 0 < moved < 12000, "moved %d of 12000 steps" % moved
        last = stop_gaps()[-1]
        assert last >= 2500, "the axis stopped dead from %d steps/s" % (1e6 / last)
        c.pump(0.4)
        assert get()["pos"][0] == s["pos"][0], "moved again after the stop: the queue was not dropped"
        legacy([-moved, 0, 0, 0, 0, 0], 0, 0, 20000)        # and it takes motion again
        s = wait(lambda s: s["state"] == IDLE and not s["busy"] and s["pos"][0] == p0[0], 8.0, "the way back")

    def t_old_host_room():
        # such a host paces itself by the room the status report shows, so that has to be the room in
        # the queue its segments wait in
        idle()
        s0 = c.pump(0.2)
        assert s0["buf_total"] > 100 and s0["buf_avail"] == s0["buf_total"], "idle: %d of %d free" % (
            s0["buf_avail"], s0["buf_total"])
        seg = struct.pack("<6iIIIIHBB", 200, 0, 0, 0, 0, 0, 500000, 0, 0, 20000 * 100, 0, 0, 0)   # 0.5 s each
        for n in range(5):
            c.send(1, struct.pack("<B3x", 8) + seg * 8)
        s = c.pump(0.3)
        used = s["buf_total"] - s["buf_avail"]
        assert 36 <= used <= 40, "40 segments sent, the status shows %d waiting" % used
        c.send(7)
        s = wait(lambda s: s["state"] == IDLE and not s["busy"], 2.0, "standstill after the reset")
        s = c.pump(0.3)
        assert s["buf_avail"] == s["buf_total"], "queue not empty after the stop"

    def t_local_home():
        idle()
        sim(cmd="set", phys=[-1000, 0, 0, 0, 0, 0], lim_lo=[-4000] * 6, lim_hi=[200000] * 6)
        assert sim(cmd="home", mask=1)["ok"], "home command refused"

        wait(lambda s: s["state"] == "HOMING", 1.0, "homing to start")
        s = wait(lambda s: s["state"] != "HOMING", 30.0, "homing to finish")
        assert s["state"] == IDLE, "homing ended in %s" % s["state"]
        assert s["pos"][0] == 0, "X is %d after homing" % s["pos"][0]
        off = s["phys"][0] - (-4000)                    # switch at -4000, pull-off 100 steps
        assert 100 <= off <= 140, "X stands %d steps from its switch, expected just over 100" % off

    def t_starved_stream():
        idle()
        for a in range(3):
            c.cfg_set(0x0010 + a, 2, 40000)
            c.cfg_set(0x0020 + a, 2, 20000)
        c.send_io()
        st = (c.pump(0.2)["stream"] + 1) & 0xFF
        c.flush(st)
        p0 = c.pump(0.1)["pos"]
        segs = ramp_move([3000, 0, 0, 0, 0, 0], 1.0)
        sent = sum(seg[0][0] for seg in segs[:120])
        c.stream(st, segs[:120])                        # 0.6 s of a 1 s move, then the host stalls
        s = c.wait(lambda s: s["sflags"] & 2, 2.0, "starvation to be reported")
        assert s["state"] == 1, "state %d when the data ran low: expected to be holding the move" % s["state"]
        assert 0 < s["pos"][0] - p0[0] < sent, "ran low at %d of %d steps" % (s["pos"][0] - p0[0], sent)
        s = c.pump(1.2)                                 # nothing more comes: what was sent is played out

        assert s["state"] == 0 and s["queued_ms"] == 0, "not at rest after the stall: %s" % s
        assert s["pos"][0] - p0[0] == sent, "played %d of the %d steps received" % (s["pos"][0] - p0[0], sent)
        c.stream(st, segs)                              # the host comes back
        s = c.wait(lambda s: s["state"] == 0 and s["queued_ms"] == 0, 5.0, "move to finish")
        assert s["pos"][0] - p0[0] == 3000, "moved %d in total" % (s["pos"][0] - p0[0])

    def t_brief_stall():
        idle()
        c.send_io()
        st = (c.pump(0.2)["stream"] + 1) & 0xFF
        c.flush(st)
        sim(cmd="clear")
        p0 = c.pump(0.1)["pos"]
        segs = ramp_move([3000, 0, 0, 0, 0, 0], 1.0)
        c.stream(st, segs[:120])
        c.pump(0.15)                                    # a hiccup shorter than the wait: the move carries on
        c.stream(st, segs)
        s = c.wait(lambda s: s["state"] == 0 and s["queued_ms"] == 0, 5.0, "move to finish")
        assert s["pos"][0] - p0[0] == 3000, "moved %d in total" % (s["pos"][0] - p0[0])


    def t_laser():
        """A host that sets the laser flag gives every segment a power: the spindle output has
        it while that segment is played, and nothing whenever nothing is."""
        power = 39321                                   # 60 % of full
        slow, fast = [5, 0, 0, 0, 0, 0], [10, 0, 0, 0, 0, 0]
        row = [(fast, 10000, 0, 0, power)] * 99 + [(fast, 10000, 2, 0, power)]     # 1 s: all of it queued at once

        def begin():
            idle()
            c.send_io()
            st = (c.pump(0.2)["stream"] + 1) & 0xFF
            c.flush(st)
            sim(cmd="laser_trace")
            return st

        def laser():
            return get()["outputs"]["laser"]

        def played():
            c.wait(lambda s: s["state"] == 0 and s["queued_ms"] == 0, 6.0, "move to finish")
            return sim(cmd="laser_read")["laser"]

        c.io["flags"] |= 0x10                           # the spindle output is a laser's power ...
        c.io["spindle"] = 1                             # ... and it may fire
        try:
            # on for the segments that carry a power, where they begin and end
            st = begin()
            x0 = get()["phys"][0]
            c.stream(st, [(slow, 5000, 0, 0, 0)] * 100 + [(slow, 5000, 0, 0, power)] * 200
                     + [(slow, 5000, 0, 0, 0)] * 99 + [(slow, 5000, 2, 0, 0)])
            rows = played()
            assert [r[1] for r in rows] == [power, 0], "the laser's power went %s" % [r[1] for r in rows]
            assert abs(rows[0][2] - x0 - 500) <= 1 and abs(rows[1][2] - x0 - 1500) <= 1, \
                "on at step %d and off at step %d: 500 and 1500 were asked for" % (rows[0][2] - x0, rows[1][2] - x0)
            o = get()["outputs"]
            assert o["laser"] == 0 and o["duty"] == 0, "on with nothing moving: %s" % o

            # feed hold: it comes down with the speed, is out at rest, and comes back with the motion
            st = begin()
            c.stream(st, row)
            wait(lambda s: s["outputs"]["laser"] == power, 1.0, "the laser to come on")
            assert abs(get()["outputs"]["duty"] - power / 65535.0) < 0.001, "duty %s" % get()["outputs"]["duty"]
            sim(cmd="hold")
            s = wait(lambda s: s["state"] == HOLD and s["feed"] == 0, 1.0, "standstill after hold")
            assert s["outputs"]["laser"] == 0, "burning at a standstill in feed hold"
            c.pump(0.2)
            assert laser() == 0, "came on again in feed hold"
            sim(cmd="resume")
            wait(lambda s: s["outputs"]["laser"] == power, 1.0, "the laser to come back")
            rows = played()
            assert rows[-1][1] == 0 and laser() == 0, "left on at the end"
            assert any(0 < r[1] < power for r in rows), "its power did not come down with the speed"

            # E-stop: out at once, and not back by itself
            st = begin()
            c.stream(st, row)
            wait(lambda s: s["outputs"]["laser"] == power, 1.0, "the laser to come on")
            sim(cmd="set", estop=1)
            s = wait(lambda s: s["state"] == "ESTOP", 1.0, "E-stop")
            assert s["outputs"]["laser"] == 0 and s["outputs"]["duty"] == 0, "burning in E-stop: %s" % s["outputs"]
            sim(cmd="set", estop=0)
            c.send(7)
            c.pump(0.4)                                 # (several I/O packets that still say it may fire)
            assert laser() == 0, "fired by itself after the reset"

            # not let fire (the host's laser output off): the same moves, and nothing
            c.io["spindle"] = 0
            st = begin()
            c.stream(st, row)
            assert not played(), "it fired with its output off"
        finally:
            c.io["flags"] &= ~0x10
            c.io["spindle"] = 0
            c.send_io()
            c.pump(0.2)
        # a host that says nothing of a laser: that field of a segment means nothing to it
        c.io["spindle"] = 1
        try:
            st = begin()
            c.stream(st, row)
            assert not played(), "a spindle's host fired a laser"
            assert get()["outputs"]["laser_mode"] == 0
        finally:
            c.io["spindle"] = 0
            c.send_io()
            c.pump(0.2)

    def t_pulse_spacing():
        idle()
        for a in range(3):
            c.cfg_set(0x0010 + a, 2, 60000)
        c.cfg_set(0x0100, 1, 5)                         # 5 us step pulse
        c.send_io()
        st = (c.pump(0.2)["stream"] + 1) & 0xFF
        c.flush(st)
        sim(cmd="clear")
        p0 = c.pump(0.1)["pos"]
        # 50 kHz on X with Y and Z at awkward ratios to it: more than the
        # interrupt can do, so it must be played a little slower - but exactly
        segs = [([250, 173, -97, 0, 0, 0], 5000, 0)] * 100 + [([250, 173, -97, 0, 0, 0], 5000, 2)]
        c.stream(st, segs)
        s = c.wait(lambda s: s["state"] == 0 and s["queued_ms"] == 0, 5.0, "move to finish")
        d = [s["pos"][i] - p0[i] for i in range(3)]
        assert d == [25250, 17473, -9797], "position delta %s" % d
        g = get()["min_gap_us"]
        # every step: 5 us high and at least 5 us low
        assert min(g[:3]) >= 10, "steps of one axis %s us apart: closer than the pulse timing allows" % g[:3]

        st2 = (st + 1) & 0xFF
        c.flush(st2)
        back = ramp_move([-d[0], -d[1], -d[2], 0, 0, 0], 1.5)
        c.stream(st2, back)
        c.wait(lambda s: s["state"] == 0 and s["queued_ms"] == 0, 6.0, "return move")

    c.connect()
    c.handshake()
    c.send_io()
    c.pump(0.2)
    idle()
    for a in range(3):                                  # known tuning whatever ran before
        c.cfg_set(0x0010 + a, 2, 20000)
        c.cfg_set(0x0020 + a, 2, 20000)
    c.cfg_set(0x0323, 2, 100)

    test("speed-described move: distance, duration, no overspeed", t_legacy_triangle)
    test("speed-described move: honours its cruise speed", t_legacy_cruise_speed)
    test("speed-described moves join without stopping", t_legacy_chain)
    test("feed hold ramps to a stop and resumes exactly", t_feed_hold)
    test("feed hold slows right down before it stops", t_feed_hold_slows_down)
    test("older host: its reset stops the motion and drops the rest", t_old_host_stop)
    test("older host: the status shows the room in its queue", t_old_host_room)
    test("homing started locally (G-code mode)", t_local_home)
    test("starved stream: holds, then plays out what it has, then continues", t_starved_stream)
    test("brief stall in a stream is ridden out", t_brief_stall)
    test("laser: its power is the segment's, and none whenever nothing is played", t_laser)

    test("pulse spacing at 50 kHz on three axes", t_pulse_spacing)

    # leave the simulated machine as it was found
    sim(cmd="set", lim_lo=[-4000] * 6, lim_hi=[200000] * 6, phys=[0] * 6)

    failed = [r for r in results if r[1] != "ok"]
    print("\n%d passed, %d failed" % (len(results) - len(failed), len(failed)))

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
