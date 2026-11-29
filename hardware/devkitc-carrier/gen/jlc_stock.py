#!/usr/bin/env python3
"""
Asks JLCPCB whether the parts in design.py's LCSC table are in stock, and which are basic parts.

    python gen/jlc_stock.py [--boards N]

For each part number: how many the boards need, what JLCPCB has, and whether it is in its basic
library (no loading fee) or an extended part.  Ends with an error if a part is short for N boards
(default 10) or is no longer listed.  It reads the same pages JLCPCB's own parts search does, so
it needs the internet, and may need mending if JLCPCB changes them.
"""
import argparse
import json
import os
import sys
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design  # noqa: E402

URL = "https://cart.jlcpcb.com/shoppingCart/smtGood/getComponentDetail?componentCode="


def detail(number):
    req = urllib.request.Request(URL + number, headers={"User-Agent": "Mozilla/5.0", "Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=40) as r:
        return json.loads(r.read().decode("utf-8", "replace")).get("data") or {}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--boards", type=int, default=10, help="how many boards are to be assembled (default %(default)s)")
    args = ap.parse_args()
    need, what = {}, {}
    for p in design.PARTS:
        number = p["fields"].get("LCSC")
        if number:
            need[number] = need.get(number, 0) + 1
            what.setdefault(number, []).append(p["value"])
    short = extended = 0
    print("%-10s %5s %10s  %-9s %-24s %s" % ("number", "need", "in stock", "library", "JLCPCB calls it", "here"))
    for number in sorted(need, key=lambda n: int(n[1:])):
        d = detail(number)
        if not d:
            print("%-10s %5d %10s  NOT LISTED ANY MORE" % (number, need[number] * args.boards, "-"))
            short += 1
            continue
        stock, basic = d.get("stockCount") or 0, d.get("componentLibraryType") == "base"
        extended += not basic
        low = stock < need[number] * args.boards
        short += low
        print("%-10s %5d %10d  %-9s %-24s %s%s" % (
            number, need[number] * args.boards, stock, "basic" if basic else "extended", (d.get("componentModelEn") or "")[:24],
            ", ".join(sorted(set(what[number]))), "   <-- NOT ENOUGH" if low else ""))
    print("%d part numbers for %d boards: %d basic, %d extended%s" % (
        len(need), args.boards, len(need) - extended, extended, "; %d SHORT" % short if short else "; all in stock"))
    return 1 if short else 0


if __name__ == "__main__":
    sys.exit(main())
