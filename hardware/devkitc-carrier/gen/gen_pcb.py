"""Builds the unrouted board from the netlist KiCad exported from the schematic.

Run with KiCad's own Python:   python.exe gen_pcb.py netlist.net board.kicad_pcb
Parts go where design.py puts them; nets, references and the link to each schematic symbol come
from the netlist, so the board cannot drift from the schematic.
"""
import math
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import annotate  # noqa: E402
import design  # noqa: E402
from sexp import find, first, parse  # noqa: E402

KICAD_FP = os.path.join(os.environ.get("KICAD_SHARE", r"C:\Program Files\KiCad\10.0\share\kicad"), "footprints")
PROJECT = os.path.normpath(os.path.join(HERE, ".."))
OX, OY = 50.0, 40.0                                     # the board's top left corner on the sheet


def mm(v):
    return pcbnew.FromMM(float(v))


def pt(x, y):
    return pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))


def turn(dx, dy, rot):
    """A footprint-local offset as it lies on the board after KiCad's rotation."""
    a = math.radians(rot)
    return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)


def read_netlist(path):
    with open(path, encoding="utf-8") as f:
        root = parse(f.read())
    comps = {}
    for c in find(first(root, "components"), "comp"):
        # where its symbol is: the page (nothing for the first one), then the symbol itself
        page = str(first(first(c, "sheetpath"), "tstamps")[1])
        comps[str(first(c, "ref")[1])] = dict(value=str(first(c, "value")[1]), footprint=str(first(c, "footprint")[1]),
                                              path=page + str(first(c, "tstamps")[1]))
    pin_net = {}
    for n in find(first(root, "nets"), "net"):
        name = str(first(n, "name")[1])
        for node in find(n, "node"):
            pin_net[(str(first(node, "ref")[1]), str(first(node, "pin")[1]))] = name
    return comps, pin_net


def number(ref):
    """A reference as (letters, number), for sorting."""
    letters = ref.rstrip("0123456789")
    return letters, int(ref[len(letters):] or 0)


def ranges(refs):
    """"R56-R65" for a run of three or more references in sequence, commas between the rest."""
    out, run = [], []
    for ref in list(refs) + [None]:
        if run and ref and number(ref)[0] == number(run[-1])[0] and number(ref)[1] == number(run[-1])[1] + 1:
            run.append(ref)
            continue
        if len(run) > 2:
            out.append("%s-%s" % (run[0], run[-1]))
        else:
            out += run
        run = [ref]
    return ", ".join(out)


def text(board, s, x, y, size=0.8, rot=0, h=None, layer=pcbnew.F_SilkS, bold=False, v=None):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    t.SetBold(bold)
    t.SetTextThickness(mm(size * 0.15))
    t.SetTextAngleDegrees(rot)
    t.SetHorizJustify(h if h is not None else pcbnew.GR_TEXT_H_ALIGN_CENTER)
    t.SetVertJustify(v if v is not None else pcbnew.GR_TEXT_V_ALIGN_CENTER)
    t.SetPosition(pt(x, y))
    board.Add(t)
    return t


def zone(board, corners, layers):
    z = pcbnew.ZONE(board)
    ls = pcbnew.LSET()
    for layer in layers:
        ls.AddLayer(layer)
    z.SetLayerSet(ls)
    o = z.Outline()
    o.NewOutline()
    for x, y in corners:
        o.Append(mm(OX + x), mm(OY + y))
    board.Add(z)
    return z


def main(netlist, out):
    comps, pin_net = read_netlist(netlist)
    by_ref = {p["ref"]: p for p in design.PARTS}
    packed = {ref for refs, at in design.LEGENDS for ref in refs}
    assert set(comps) == set(by_ref), sorted(set(comps) ^ set(by_ref))

    board = pcbnew.BOARD()
    board.SetCopperLayerCount(design.LAYERS)
    tb = board.GetTitleBlock()
    tb.SetTitle("Tiggy DevKitC carrier")
    tb.SetRevision(design.REV)

    nets = {}
    for name in sorted(set(pin_net.values())):
        nets[name] = pcbnew.NETINFO_ITEM(board, name)
        board.Add(nets[name])

    for ref in sorted(comps, key=lambda r: (r.rstrip("0123456789"), int(r[len(r.rstrip("0123456789")):] or 0))):
        part, comp = by_ref[ref], comps[ref]
        assert comp["footprint"] == part["fp"], (ref, comp["footprint"], part["fp"])
        lib, name = part["fp"].split(":")
        libdir = os.path.join(PROJECT, lib + ".pretty") if lib == "tiggy" else os.path.join(KICAD_FP, lib + ".pretty")
        fp = pcbnew.FootprintLoad(libdir, name)
        assert fp is not None, part["fp"]
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(comp["value"])
        for field, text_ in part["fields"].items():     # JLCPCB's part number
            fp.SetField(field, text_)
            fp.GetField(field).SetVisible(False)
        smd = bool(fp.GetAttributes() & pcbnew.FP_SMD)
        if smd != ("LCSC" in part["fields"]):           # every part JLCPCB is to place, and no other
            sys.exit("%s (%s, %s) is %s: %s in design.py" % (
                ref, part["value"], part["fp"], "surface-mounted and has no JLCPCB part number" if smd else "not surface-mounted",
                "give it one in LCSC" if smd else "take it out of LCSC"))
        fp.SetPath(pcbnew.KIID_PATH(comp["path"]))
        x, y, rot = part["pcb"]
        fp.SetPosition(pt(x, y))
        fp.SetOrientationDegrees(rot)
        for pad in fp.Pads():
            net = pin_net.get((ref, pad.GetNumber()))
            if net:
                pad.SetNet(nets[net])
        small = ref[0] in "RCDL" or ref.startswith("OK") or ref.startswith("Q") or ref.startswith("U")
        tiny = ref[0] in "RCDQL" or "SOT-23-6" in part["fp"]   # no room on the board for its reference
        fp.Value().SetLayer(annotate.VALUES)            # (annotate.place() says where both are written)
        r = fp.Reference()
        r.SetTextSize(pcbnew.VECTOR2I(mm(0.7 if small else 1.0), mm(0.7 if small else 1.0)))
        r.SetTextThickness(mm(0.1 if small else 0.15))
        if ref.startswith("H"):
            r.SetVisible(False)
        if ref.startswith("A") or tiny or "PinHeader" in part["fp"] or "IDC" in part["fp"]:
            r.SetLayer(annotate.REFS)                   # sockets, jumpers: the silkscreen says what they are; small
                                                        # parts: on the assembly drawing, not across their pads
        if ref.startswith("A"):
            fp.Value().SetLayer(pcbnew.F_Fab)           # what the module is: on both pages of the drawing
        if ref in design.TERMINALS:                     # a connector's reference goes inside its outline
            wide = "MSTB" in part["fp"]
            dx, dy = turn(-2.3 if wide else (-0.5 if len(design.TERMINALS[ref]) > 4 else -1.7 + 0.4 * (len(ref) - 2)),
                          6.0 if wide else 6.9, rot)
            r.SetPosition(pt(x + dx, y + dy))
            r.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
            r.SetTextThickness(mm(0.12))
            r.SetTextAngleDegrees(0 if rot == 180 else 90)
        if ref[0] == "K":                               # the relays: inside the outline, over the middle
            c = fp.GetBoundingBox(False).GetCenter()
            r.SetPosition(pcbnew.VECTOR2I(c.x, c.y - mm(4.2)))
            r.SetTextAngleDegrees(0)
        if ref[0] == "U" and not tiny:                  # the ICs: where the part will sit, along it
            r.SetPosition(pt(x, y))
            r.SetTextAngleDegrees(90 if rot % 180 == 0 else 0)
        board.Add(fp)

    # outline
    e = pcbnew.PCB_SHAPE(board)
    e.SetShape(pcbnew.SHAPE_T_RECT)
    e.SetStart(pt(0, 0))
    e.SetEnd(pt(design.BOARD_W, design.BOARD_H))
    e.SetLayer(pcbnew.Edge_Cuts)
    e.SetWidth(mm(0.1))
    board.Add(e)

    # 0 V.  For routing it is a pour on the back only: the router works on the two outside layers,
    # and seeing the pour there it gives every surface-mounted 0 V pad a via.  finish_pcb.py then
    # puts it on the front and on the layers inside as well.
    w, h = design.BOARD_W, design.BOARD_H
    inner = [pcbnew.In1_Cu, pcbnew.In2_Cu][:design.LAYERS - 2]
    z = zone(board, [(0.4, 0.4), (w - 0.4, 0.4), (w - 0.4, h - 0.4), (0.4, h - 0.4)], [pcbnew.B_Cu])
    z.SetNet(nets["GND"])
    z.SetZoneName("0V")
    z.SetLocalClearance(mm(0.3))
    z.SetMinThickness(mm(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)   # reliefs for the pins to be soldered by hand only
    z.SetThermalReliefGap(mm(0.3))
    z.SetThermalReliefSpokeWidth(mm(0.5))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)

    # no copper below the DevKitC's aerial, on any layer
    ax, ay = design.DK_X, design.DK_Y
    k = zone(board, [(ax + 1.4, ay - 8.4), (ax + 21.5, ay - 8.4), (ax + 21.5, ay - 1.6), (ax + 1.4, ay - 1.6)],
             [pcbnew.F_Cu, pcbnew.B_Cu] + inner)
    k.SetIsRuleArea(True)
    k.SetZoneName("aerial")
    k.SetDoNotAllowZoneFills(True)
    k.SetDoNotAllowTracks(False)
    k.SetDoNotAllowVias(False)
    k.SetDoNotAllowPads(False)
    k.SetDoNotAllowFootprints(False)

    # no copper pour on the front under the relays and their terminals (drawn in KiCad, by hand),
    # and no plane inside
    xs, ys = [x for x, y in design.RELAY_NO_POUR], [y for x, y in design.RELAY_NO_POUR]
    square = [(min(xs), min(ys)), (max(xs), min(ys)), (max(xs), max(ys)), (min(xs), max(ys))]
    for corners, layers, name in [(design.RELAY_NO_POUR, [pcbnew.F_Cu], "")] + [(square, inner, "relays")] * bool(inner):
        k = zone(board, corners, layers)
        k.SetIsRuleArea(True)
        k.SetZoneName(name)
        k.SetDoNotAllowZoneFills(True)
        k.SetDoNotAllowTracks(False)
        k.SetDoNotAllowVias(False)
        k.SetDoNotAllowPads(False)
        k.SetDoNotAllowFootprints(False)

    left, right = pcbnew.GR_TEXT_H_ALIGN_LEFT, pcbnew.GR_TEXT_H_ALIGN_RIGHT
    # parts too close together for their values to be written beside them: a list on the drawing's second page
    for refs, (lx, ly) in design.LEGENDS:
        values = {}
        for ref in sorted(refs, key=number):
            values.setdefault(by_ref[ref]["value"], []).append(ref)
        for i, (value, same) in enumerate(sorted(values.items(), key=lambda kv: number(kv[1][0]))):
            text(board, "%s  %s" % (ranges(same), value), lx, ly + 1.3 * i, size=0.8, h=right, layer=annotate.VALUES)

    # what each terminal is: beside it, clear of the connector's body
    for ref, names in design.TERMINALS.items():
        x, y, rot = by_ref[ref]["pcb"]
        pitch = 5.08 if "MSTB" in by_ref[ref]["fp"] else 3.81
        inx, iny = turn(0, -1, rot)                      # away from the plug
        for i, name in enumerate(names):
            px, py = turn(pitch * i, 0, rot)
            if abs(iny) > 0.5:                           # connector on the top edge: text below the pin
                text(board, name, x + px, y + py + iny * 3.4, size=0.7 if len(name) > 3 else 0.8)
            elif pitch > 5:                              # relays, supply: up the gap between part and plug
                text(board, name, x + px + inx * 3.8, y + py, size=0.7, rot=90)
            else:
                text(board, name, x + px + inx * 2.5, y + py, h=left if inx > 0 else right)
    for ref, title in [(plug, axis + " DRIVE") for axis, plug in design.DRIVES] + [("J8", "ENCODER"), ("J12", "SPINDLE")]:
        x, y, rot = by_ref[ref]["pcb"]
        n = len(design.TERMINALS[ref])
        text(board, title, x - 3.81 * (n - 1) / 2.0, y + 4.75, size=0.9)
    # the jumpers: which way for which terminal layout
    jx, jy = design.JUMPERS
    across = design.JUMPER_PITCH * (len(design.SELECT) - 1)
    text(board, "6 AXES", jx - 2.6, jy, size=0.9, h=right)
    text(board, "4 AXES + RELAYS", jx - 2.6, jy + 5.08, size=0.9, h=right)
    text(board, "B, C DRIVES OR RELAYS", jx + across / 2.0, jy - 3.3, size=0.8)
    text(board, "Set all four the same way", jx + across / 2.0, jy + 8.3, size=0.7)
    text(board, "LIMITS", 11.0, 27.9, size=1.0, h=left)
    text(board, "INPUTS", 11.0, 54.5, size=1.0, h=left)
    text(board, "Tiggy Engineering\n6 Axis Controller", 12.6, 88.4, size=2.0, h=left, bold=True, v=pcbnew.GR_TEXT_V_ALIGN_BOTTOM)
    text(board, "Rev %s" % design.REV, 13.0, 90.0, size=1.1, h=left)
    text(board, "PARALLEL PORT", design.LPT_X + 28.6, design.LPT_Y - 7.2, size=0.9)
    # the lamps: the axis beside each row, what the two columns are below them
    lx, rows = design.LAMP_X, design.LAMP_ROWS
    for axis, y in zip("XYZABC", rows):
        text(board, axis, lx - 2.45, y, size=0.8)
    text(board, "STEP", lx, rows[-1] + 1.85, size=0.8)
    text(board, "DIR", lx + design.LAMP_DIR, rows[-1] + 1.85, size=0.8)
    text(board, "EN", design.EXTRA_X - 4.8, rows[4], size=0.8, h=right)
    text(board, "CP", design.EXTRA_X - 4.8, rows[5], size=0.8, h=right)

    # the assembly drawing: a page of references and a page of values
    w, h = design.BOARD_W, design.BOARD_H
    cramped = annotate.place(board, (OX, OY, OX + w, OY + h), listed=packed, fixed=[r for r in comps if r.startswith("A")])
    if cramped:
        print("assembly drawing, no room beside the part (written small, inside its outline): "
              + ", ".join("%s on the page of %s" % (r, page) for page, r, size in cramped))

    pcbnew.SaveBoard(out, board, True)                  # True: leave the project file alone
    print("board written: %d footprints, %d nets" % (len(comps), len(nets)))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
