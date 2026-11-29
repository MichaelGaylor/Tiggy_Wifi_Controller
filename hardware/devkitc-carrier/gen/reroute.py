#!/usr/bin/env python3
"""
Routes a few nets of the routed board again, for when the router has left one unconnected.

    python gen/reroute.py [--tracklayer DIR] --first NET [NET ...] [--then NET [NET ...]]
    python gen/build.py --keep-routing

Tracklayer settles a clash between two nets by moving those two.  A pin that the tracks of
other nets have fenced in is beyond that: it stays unconnected however many passes are made.
This takes the tracks of every net named off build/routed.kicad_pcb, routes the --first nets
with that room to themselves (the ones that were fenced in), then the --then nets round them.
The rest of the board is left as it was, so it takes a minute or two, not an hour.

A net is named by the last part of its name: C_DIR for "/Drives B, C/C_DIR".  The routing as it
was is kept as build/routed-before.kicad_pcb, and nothing is changed if a net is still left over.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.normpath(os.path.join(HERE, ".."))


def short(name):
    return name.rsplit("/", 1)[-1]


def rip(src, dst, names):
    """Run by KiCad's Python: the board without the tracks and vias of these nets."""
    import pcbnew
    board = pcbnew.LoadBoard(src)
    known = {short(net.GetNetname()) for net in board.GetNetInfo().NetsByNetcode().values()}
    unknown = sorted(set(names) - known)
    if unknown:
        sys.exit("no such net on the board: " + ", ".join(unknown))
    taken = 0
    for item in list(board.GetTracks()):
        if short(item.GetNetname()) in names:
            board.Remove(item)
            taken += 1
    pcbnew.SaveBoard(dst, board)
    print("%d tracks and vias taken off" % taken)


def main():
    sys.path.insert(0, HERE)
    import build as b
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--first", nargs="+", required=True, metavar="NET", help="the nets to route first: those that were fenced in")
    ap.add_argument("--then", nargs="+", default=[], metavar="NET", help="the nets to route round them afterwards")
    ap.add_argument("--tracklayer", default=os.environ.get("TRACKLAYER", ""), help="Tracklayer's source directory, if it is not installed")
    ap.add_argument("--route-args", default=b.ROUTE_ARGS, help="options for Tracklayer (default: %(default)s)")
    args = ap.parse_args()
    both = sorted(set(args.first) & set(args.then))
    if both:
        sys.exit("named twice: " + ", ".join(both))
    build = os.path.join(PROJECT, "build")
    routed, pro = os.path.join(build, "routed.kicad_pcb"), os.path.join(build, "unrouted.kicad_pro")
    if not (os.path.isfile(routed) and os.path.isfile(pro)):
        sys.exit("nothing to work on: build.py has not routed the board yet")
    env = dict(os.environ)
    if args.tracklayer:
        env["PYTHONPATH"] = args.tracklayer + os.pathsep + env.get("PYTHONPATH", "")

    stage = os.path.join(build, "reroute-0.kicad_pcb")
    out = b.run([b.find_kicad()[1], os.path.abspath(__file__), "--rip", routed, stage] + args.first + args.then)
    print("    ", re.search(r"\d+ tracks and vias taken off", out).group(0))     # (among chatter from KiCad's Python)
    log = ""
    for n, nets in enumerate([args.first, args.then], 1):
        if not nets:
            continue
        result = os.path.join(build, "reroute-%d.kicad_pcb" % n)
        if os.path.exists(result):
            os.remove(result)
        patterns = [p for net in nets for p in (net, "*/" + net)]
        print("routing", ", ".join(nets))
        r = subprocess.run([sys.executable, "-m", "tracklayer", stage, "-o", result, "--pro", pro]
                           + args.route_args.split() + ["--nets"] + patterns,
                           cwd=PROJECT, env=env, capture_output=True, text=True)
        text = r.stdout + r.stderr
        log += text
        with open(os.path.join(build, "reroute.log"), "w", encoding="utf-8") as f:
            f.write(log)
        summary = [line for line in text.strip().splitlines() if line.startswith(("finished", "unrouted"))]
        print("    ", "\n     ".join(summary or text.strip().splitlines()[-3:]))
        if r.returncode or not os.path.isfile(result):
            sys.exit("still not routed - build/routed.kicad_pcb is as it was.  Name more of the nets round the pin (build/reroute.log)")
        stage = result
    shutil.copyfile(routed, os.path.join(build, "routed-before.kicad_pcb"))
    shutil.copyfile(stage, routed)
    print("build/routed.kicad_pcb replaced.  Now: python gen/build.py --keep-routing")
    return 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["--rip"]:
        rip(sys.argv[2], sys.argv[3], set(sys.argv[4:]))
    else:
        sys.exit(main())
