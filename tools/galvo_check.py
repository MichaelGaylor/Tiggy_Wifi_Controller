#!/usr/bin/env python3
"""
The galvo output of a controller: turn it on or off, see how it is, and have
the controller check its own signals.

With the galvo output on, an ESP32-S3 controller no longer drives motors on X
and Y.  It tells a laser scan head where to put its two mirrors instead, in
XY2-100, on the four terminals the two motors had:

    X step terminal        CLOCK        2 MHz
    X direction terminal   SYNC
    Y step terminal        CHANNEL X    the mirror that X moves
    Y direction terminal   CHANNEL Y    the mirror that Y moves

DISCONNECT THE X AND Y MOTOR DRIVES FIRST.  A drive left on those terminals
is sent the clock and the words as step pulses.  Nothing else may be on them
either: the link wire of spindle_loopback_test.py, if it is still on the
board, would put the 2 MHz clock into the spindle sensor's input.  (A scan
head takes each signal as a pair of wires, which a line driver such as the
AM26C31 makes of them: see the README.)

    python tools/galvo_check.py 192.168.1.50                  how it is
    python tools/galvo_check.py 192.168.1.50 --on             on (the controller restarts)
    python tools/galvo_check.py 192.168.1.50 --on --counts 8  ...with 8 counts of the field's 65536 to a step
    python tools/galvo_check.py 192.168.1.50 --off            X and Y are motors again (it restarts)
    python tools/galvo_check.py 192.168.1.50 --bench          the controller checks its signals

The check is for a board on the bench with NO SCAN HEAD connected, which is
what --bench says: for half a second the controller sends a test pattern in
place of the mirrors' positions - a scan head would throw its mirrors about -
and for most of that time with the clock two hundred times too slow, slow
enough for the processor to read every bit back off its own pins at each fall
of the clock, as a scan head reads them.  Before that it counts the clock and
the sync signal at their real speed.  Nothing needs to be wired: the pins are
read where they are driven.  What the check cannot see is anything beyond the
pins - buffers, a line driver, the cable - and the words at full speed, of
which it has only the count.

(tools/firmware_sim.py answers the check as well, from the scan head it has
on the end of its words: enough to try this program, and no test of a board.)
"""

import argparse
import sys
import time

from protocol_conformance import Client

GALVO_MODE, GALVO_COUNTS, GALVO_CHECK, GALVO_LATE = 0x0602, 0x0603, 0x0604, 0x0605
STATUS_GALVO = 0x10
IDLE = 0

RESULT = {
    0: "no check has been made since the controller started",
    1: "good: every word read back was the word sent",
    2: "the galvo output is not on",
    3: "the check was made from the wrong place in the firmware (a fault in the firmware)",
    4: "nothing on the clock pin: the signals do not reach the terminals",
    5: "a signal changed as the clock fell, which is when a scan head reads it",
    6: "a word was wrong: its length, its control bits or its parity",
    7: "the words were good, but not the positions that were sent",
    8: "the words were not made anew: the output's interrupt does not come",
    9: "at speed the clock is not 2 MHz, or the words are not 100000 a second",
    10: "not made: the machine was moving",
}


def version(fw):
    return "%d.%d.%d" % (fw >> 24, (fw >> 16) & 0xFF, fw & 0xFFFF)


def reconnect(c, seconds):
    """The controller restarts to take up the setting: wait for it to go and to come back."""
    try:
        c.tcp.settimeout(3.0)
        while c.tcp.recv(256):
            pass
    except OSError:
        pass
    c.tcp.close()
    c.tcp = None
    end = time.perf_counter() + seconds
    while True:
        try:
            c.connect()
            return c.handshake()
        except (OSError, AssertionError):
            if time.perf_counter() > end:
                raise SystemExit("The controller did not come back within %d seconds of restarting." % seconds)
            time.sleep(0.5)


def report(c, info):
    """Say how the galvo output is.  True if it is running."""
    c.status = None
    s = c.wait(lambda s: True, 3.0, "a status report")
    running = bool(s["flags"] & STATUS_GALVO)
    wanted, counts = c.cfg_get(GALVO_MODE), c.cfg_get(GALVO_COUNTS)
    print("%s, firmware %s" % (info["name"], version(info["fw"])))
    if running:
        if not 1 <= counts <= 64:
            counts = 16
        print("The galvo output is ON: X and Y are a scan head's mirrors, %d counts of the field's 65536 to a step" % counts)
        print("(the field is %d steps across, the middle of it where X and Y are 0)." % (65536 // counts))
        late = c.cfg_get(GALVO_LATE)
        print("Times its words were made late since it started: %d%s" % (
            late, "" if not late else "  <-- each time the mirrors may have stood still for up to a third of a millisecond"))
    elif wanted == 1:
        print("The galvo output is asked for and is NOT running: this board cannot (it takes an ESP32-S3),")
        print("or the X and Y terminals are not four different pins that can be outputs, or it is an I/O module.")
    else:
        print("The galvo output is off: X and Y are motors.")
    return running


def check(c, info):
    print("Checking the signals at the pins (half a second)...")
    if "sim" in info["name"].lower():
        print("  (a simulator: it has no pins, and answers for the scan head on the end of its words)")
    c.tcp.settimeout(8.0)
    c.cfg_set(GALVO_CHECK, 2, 1)
    value = c.cfg_get(GALVO_CHECK)
    result, words, khz = value >> 24, (value >> 12) & 0xFFF, value & 0xFFF
    print("  %s" % RESULT.get(result, "an answer this program does not know (%d)" % result))
    if result not in (0, 2, 3, 10):
        print("  words read back good: %d%s" % (words, " or more" if words == 0xFFF else ""))
        print("  clock at speed: %s" % ("%d kHz (it should be 2000)" % khz if khz else "could not be counted"))
    return result == 1


def run(c, info, args):
    if args.on or args.off:
        s = c.wait(lambda s: True, 3.0, "a status report")
        if s["state"] != IDLE:
            print("Not changed: the controller is not idle (state %d)." % s["state"])
            return 1
        c.cfg_set(GALVO_MODE, 0, 1 if args.on else 0)
        if args.counts is not None:
            c.cfg_set(GALVO_COUNTS, 0, args.counts)
        r = c.tcp_call(0x45)
        assert r and r[0] == 0x24, "the controller did not acknowledge storing the settings"
        want = bool(args.on)
        if bool(s["flags"] & STATUS_GALVO) != want or args.counts is not None:
            print("Stored. Waiting for the controller to restart...")
            info = reconnect(c, 40)

    running = report(c, info)
    if args.on and running:
        print("The X and Y step and direction terminals now carry CLOCK, SYNC, CHANNEL X and CHANNEL Y.")
    if not args.bench:
        return 0 if (running or not args.on) else 1
    if not running:
        print("Nothing to check.")
        return 1
    return 0 if check(c, info) else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip")
    ap.add_argument("--on", action="store_true", help="turn the galvo output on (the controller restarts)")
    ap.add_argument("--off", action="store_true", help="turn it off: X and Y are motors again (the controller restarts)")
    ap.add_argument("--counts", type=int, metavar="N", help="with --on: counts of the field's 65536 to a step, 1 to 64 (usual: 16)")
    ap.add_argument("--bench", action="store_true",
                    help="yes: no scan head is connected - have the controller check its signals")
    args = ap.parse_args()
    if args.on and args.off:
        ap.error("--on or --off, not both")
    if args.counts is not None and not (args.on and 1 <= args.counts <= 64):
        ap.error("--counts goes with --on and is 1 to 64")

    c = Client(args.ip)
    c.connect()
    info = c.handshake()
    if info["fw"] < (1 << 24) | (4 << 16):
        print("%s has firmware %s: the galvo output came with 1.4.0." % (info["name"], version(info["fw"])))
        return 1
    try:
        return run(c, info, args)
    finally:
        c.io["flags"] = 0x02                # leaving: the controller is not to wait for more from this program
        try:
            c.send_io()
        except OSError:
            pass


if __name__ == "__main__":
    sys.exit(main())
