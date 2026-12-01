"""Draws the schematic: one page for each function of the board, the parts of a function laid out
the way its signals flow and joined by wires.

What is connected to what comes from design.py; this file only says where each part is drawn.  A
part is asked for by what it does ("the resistor between STEP_X and GND"), never by its number, and
build.py then compares the nets of the drawing with design.py pin for pin, so a slip of the pen
here cannot change the circuit unnoticed.

Positions are in steps of 2.54 mm (P), x to the right and y downwards.  Names on wires that leave
a page are global labels; KiCad writes the pages they lead to beside them.
"""
import os

import design
import draw
import symlib
from sexp import Q, dump

SCH_VERSION = "20260306"
PROJECT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
KICAD_SYMBOLS = os.path.join(os.environ.get("KICAD_SHARE", r"C:\Program Files\KiCad\10.0\share\kicad"), "symbols")
U = 2.54
BY_REF = {p["ref"]: p for p in design.PARTS}
uid = draw.uid
ROOT = uid("root")



def from_controller(net):
    """What the ESP32 drives (the rest it reads): the arrow of a label shows which way a signal goes."""
    return net.startswith(("STEP_", "DIR_", "OUT", "IO")) or net in ("ENABLE", "SPINDLE", "CPUMP", "ETH_MOSI", "ETH_SCLK", "ETH_CS", "EN")


def P(x, y):
    return (round(x * U, 4), round(y * U, 4))


def _gate(off, unit):
    if all(abs(dx) < 0.01 for dx, dy in off.values()):         # the supply pins of a logic IC
        return (6.4, -1.2, 6.4, 1.3, "left")
    return (-3.8, -5.3, 1.7, 4.9, "left")


def _connector(off, unit):
    top = min(dy for dx, dy in off.values())
    return (0.0, top - 2.7, 0.0, top - 4.7, None)


CAPTIONS = {
    "Connector_Generic:Conn_01x02": _connector, "Connector_Generic:Conn_01x03": _connector,
    "Connector_Generic:Conn_01x04": _connector, "Connector_Generic:Conn_01x06": _connector,
    "Connector_Generic:Conn_02x13_Odd_Even": _connector,
    "74xx:74AHCT541": (-7.62, -19.3, 1.7, -19.3, "left"),
    "74xx:74AHCT125": _gate, "74xx:74HC14": _gate,
    "Amplifier_Operational:LM358": (1.0, -5.7, 1.0, 5.7, "left"),
    "Isolator:LTV-817S": (-5.08, -5.6, -5.08, 5.7, "left"),
    "Relay:G5LE-1": (8.5, -8.3, 13.5, -8.3, "left"),
    "Transistor_FET:AO3400A": (5.0, -1.3, 5.0, 1.3, "left"), "Transistor_FET:2N7002": (5.0, -1.3, 5.0, 1.3, "left"),
    "Diode:BAT54S": (0.0, 3.3, 0.0, 5.2, None),
    "Regulator_Switching:AP63205WU": (-7.62, -6.6, -2.2, -6.6, "left"),
    "tiggy:ESP32-S3-DevKitC-1": (-10.16, -29.2, -4.5, -29.2, "left"),
    "tiggy:USR-ES1": (-7.62, -8.9, -2.5, -8.9, "left"),
    "Jumper:Jumper_3_Bridged12": (-5.0, -2.2, -5.0, 2.6, "right"),
}

_drawn = set()


def pick(prefix, a, b, group=None, value=None):
    """The two-pin part between nets a and b (the next one not yet drawn): (reference, pin on a, pin on b)."""
    for p in design.PARTS:
        ref = p["ref"]
        if ref in _drawn or ref.rstrip("0123456789") != prefix or len(p["pins"]) != 2:
            continue
        if (group and p["group"] != group) or (value and p["value"] != value):
            continue
        (n1, v1), (n2, v2) = p["pins"].items()
        if (v1, v2) == (a, b):
            _drawn.add(ref)
            return ref, n1, n2
        if (v2, v1) == (a, b):
            _drawn.add(ref)
            return ref, n2, n1
    raise KeyError("no %s left between %s and %s" % (prefix, a, b))


def with_pin(sym, pin, net):
    """The part with this symbol whose pin is on the net."""
    hits = [p["ref"] for p in design.PARTS if p["sym"] == sym and p["pins"].get(str(pin)) == net]
    assert len(hits) == 1, (sym, pin, net, hits)
    return hits[0]


class Sheet(draw.Page):
    def two(self, prefix, a, b, at, towards, group=None, value=None, text=None):
        """Draw the two-pin part between nets a and b with its a end at the point, the other end
        towards "R", "L", "U" or "D".  Returns where the b end is."""
        ref, pa, pb = pick(prefix, a, b, group, value)
        return self.put(ref, pa, at, towards, text=text)[pb]

    def gnd(self, at, towards="D"):
        self.power("GND", at, {"D": 0, "R": 90, "U": 180, "L": 270}[towards])

    def sup(self, kind, at, towards="U"):
        self.power(kind, at, {"U": 0, "L": 90, "D": 180, "R": 270}[towards])

    def to_gnd(self, prefix, net, at, **kw):
        """A part from the point down to 0 V."""
        self.gnd(self.two(prefix, net, "GND", at, "D", **kw))

    def from_sup(self, prefix, kind, net, at, **kw):
        """A part from the point up to a supply."""
        self.sup(kind, self.two(prefix, net, kind, at, "U", **kw))

    def signal(self, net, at, side):
        """The name of a signal that comes from, or goes to, another page."""
        out = from_controller(net)
        if self.key != "controller":
            out = not out
        self.glabel(net, at, 180 if side == "L" else 0, "output" if out else "input")

    def terminals(self, ref, pins, side):
        """What is printed on the board beside each terminal, beside the connector's symbol."""
        for i, name in enumerate(design.TERMINALS[ref]):
            x, y = pins[str(i + 1)]
            if side == "L":
                self.text(name, (x - 7.3, y), justify="right")
            else:
                self.text(name, (x + 7.3, y), justify="left")


# ---------------------------------------------------------------------------
def page_controller(pg):
    a = pg.place("A1", *P(56, 40))
    nets = BY_REF["A1"]["pins"]
    for i in range(44):
        num = str(i + 1)
        left, p = i < 22, a[str(i + 1)]
        net = nets.get(num)
        if net is None:
            pg.nc(p)
        elif net not in ("GND", "+3V3"):
            end = (p[0] - 4 * U, p[1]) if left else (p[0] + 4 * U, p[1])
            pg.wire(p, end)
            if net == "5V_ESP":
                pg.glabel(net, end, 180, "input")
            else:
                pg.signal(net, end, "L" if left else "R")
    pg.wire(a["1"], P(47, 30), P(47, 28))                   # 3.3 V: out of the DevKitC's own regulator
    pg.wire(a["2"], P(49, 31), P(49, 30))
    pg.sup("+3V3", P(47, 28))
    pg.wire(a["22"], P(49, 51), P(49, 53))
    pg.gnd(P(49, 53))
    pg.wire(a["23"], P(63, 30))
    pg.gnd(P(63, 30), "R")
    pg.wire(a["43"], P(63, 50), P(63, 53))
    pg.wire(a["44"], P(63, 51))
    pg.gnd(P(63, 53))
    pg.text("The pins are in the order of the DevKitC's two headers, the aerial at the top.", P(40, 57.5))
    pg.text("Pins without a name here are not used (the cross): the USB serial port, the memory, the LED, USB.", P(40, 59))
    pg.text("IO40, IO11, IO39, IO12: the B and C drives, or the relays and the charge pump - jumpers, page \"Drives B, C\".",
            P(40, 60.5))

    for i in range(4):                                      # the fixing holes
        pg.place("H%d" % (i + 1), *P(10 + 4 * i, 60))
    pg.text("Fixing holes", P(8, 57))


def page_supply(pg):
    y = 20                                                  # 12 to 24 V in
    j = pg.place("J1", *P(12, y), mirror="y")
    pg.terminals("J1", j, "L")
    f = pg.two("F", "VIN_IN", "VIN_F", P(18, y), "R")
    pg.wire(j["1"], P(18, y))
    pg.label("VIN_IN", P(14.5, y))
    k = pg.two("D", "VIN_F", "VIN", P(25, y), "R")
    pg.wire(f, P(25, y))
    pg.label("VIN_F", P(21.5, y))
    pg.wire(j["2"], P(15, y + 1), P(15, y + 3))
    pg.gnd(P(15, y + 3))

    pg.wire(k, P(47, y))                                    # the 12-24 V rail
    pg.sup("VIN", P(31, y))
    pg.to_gnd("D", "VIN", P(34, y))
    pg.to_gnd("C", "VIN", P(41, y), value="100u 35V")
    pg.sup("PWR_FLAG", P(47, y))
    pg.text("Fuse (it resets itself), a diode against a supply connected the wrong way round, a surge diode.", P(12, y + 6))

    y = 36                                                  # 5 V: the step-down regulator
    pg.sup("VIN", P(14, y))
    pg.to_gnd("C", "VIN", P(18, y), value="10u 50V")
    pg.to_gnd("C", "VIN", P(24, y), value="10u 50V")
    u = pg.place("U1", *P(38, y + 1))                       # IN and SW on the rail, EN and FB two steps below
    pg.wire(P(14, y), u["3"])
    r = pg.two("R", "VIN", "REG_EN", P(30, y + 2), "R", text="below")
    pg.wire(P(30, y), P(30, y + 2))
    pg.wire(r, u["2"])
    pg.gnd(u["4"])
    c = pg.two("C", "REG_BST", "REG_SW", P(44, y + 1), "R", text="below")
    pg.wire(u["6"], P(44, y + 1))
    pg.wire(c, P(47, y))
    coil = pg.two("L", "REG_SW", "+5V", P(48, y), "R")
    pg.wire(u["5"], P(48, y))
    pg.label("REG_SW", P(42.5, y))
    pg.wire(u["1"], P(43, y + 2), P(43, y + 4), P(53, y + 4), P(53, y))    # the output, back to the regulator

    d = pg.two("D", "+5V", "5V_ESP", P(82, y), "R")         # 5 V rail
    pg.wire(coil, P(82, y))
    pg.to_gnd("C", "+5V", P(56, y), group="Supply", value="22u 10V")
    pg.to_gnd("C", "+5V", P(62, y), group="Supply", value="22u 10V")
    pg.sup("+5V", P(68, y))
    pg.sup("PWR_FLAG", P(71, y))
    lamp = pg.two("R", "+5V", "PWR_LED", P(75, y), "D")
    pg.to_gnd("D", "PWR_LED", lamp)
    pg.wire(d, P(87, y))
    pg.glabel("5V_ESP", P(87, y), 0, "output")
    pg.text("lit: 5 V is there", P(70, y + 9))
    pg.text("so that the DevKitC's USB socket", P(79, y + 2.5))
    pg.text("cannot feed the relays", P(79, y + 4))
    pg.text("AP63205: 5 V at up to 2 A from 3.8 to 32 V in, switching at 1.1 MHz.", P(14, y + 8))
    pg.text("On the board its parts sit against its pins: the 10 uF at pins 3 and 4, the coil at pin 5, the 100 nF over pins 6 and 5.",
            P(14, y + 9.5))

    y = 52                                                  # 3.3 V, and telling KiCad what is a supply
    pg.sup("+3V3", P(22, y))
    pg.wire(P(22, y), P(22, y + 1), P(27, y + 1))
    pg.to_gnd("C", "+3V3", P(22, y + 1), group="Supply")
    pg.sup("PWR_FLAG", P(27, y + 1))
    pg.text("3.3 V comes from the DevKitC's own regulator (Controller page).", P(30, y + 3))
    pg.sup("PWR_FLAG", P(22, y + 11))
    pg.wire(P(22, y + 11), P(22, y + 13))
    pg.gnd(P(22, y + 13))
    pg.text("0 V: two planes inside the board, and poured round the tracks on both sides.", P(30, y + 12.5))


def page_drives(pg):
    u = pg.place("U2", *P(52, 38))
    nets = BY_REF["U2"]["pins"]
    for i in range(8):
        y, x = 33 + i, 18 + 3.5 * i
        net = nets[str(2 + i)]
        pg.wire(P(16, y), u[str(2 + i)])
        pg.signal(net, P(16, y), "L")
        pg.wire(P(x, y), P(x, 44))
        pg.two("R", net, "GND", P(x, 44), "D")              # held low while the ESP32 is in reset
    pg.wire(P(18, 47), P(52, 47))
    pg.wire(u["1"], P(46, 42), P(46, 47))                   # both output enables: always on
    pg.wire(u["19"], P(46, 43))
    pg.wire(u["10"], P(52, 47))
    pg.gnd(P(52, 47))
    pg.sup("+5V", P(52, 25))
    pg.wire(P(52, 25), u["20"])
    pg.wire(P(52, 26), P(58, 26))
    pg.to_gnd("C", "+5V", P(58, 26), group="Drives")

    conn = {"X": ("J2", 24), "Y": ("J3", 32), "Z": ("J4", 40), "A": ("J5", 48)}
    pins = {}
    for axis, (ref, yc) in conn.items():
        pins[axis] = pg.place(ref, *P(78, yc), mirror="x")  # (pin 1 at the bottom, so that no two wires cross)
        pg.terminals(ref, pins[axis], "R")
        pg.gnd(pins[axis]["4"], "L")
        en = pins[axis]["3"]                                # each drive's enable from a buffer of its own
        pg.wire((73 * U, en[1]), en)
        pg.glabel("%s_EN" % axis, (73 * U, en[1]), 180, "input")
    turn_at = {"X_DIR": 59, "X_STEP": 60, "Y_DIR": 61, "Y_STEP": 62, "Z_DIR": 62, "Z_STEP": 61, "A_DIR": 60, "A_STEP": 59}
    for i in range(8):
        net = nets[str(18 - i)]
        to = pins[net[0]]["1" if net.endswith("STEP") else "2"]
        x = turn_at[net]
        pg.wire(u[str(18 - i)], P(x, 33 + i), (x * U, to[1]), to)
        # and on to the parallel port: direction from above its plug, step from below, so that nothing crosses
        ty = to[1] + (2 if net.endswith("STEP") else -3) * U
        pg.wire((64 * U, to[1]), (64 * U, ty), (65 * U, ty))
        pg.glabel(net, (65 * U, ty), 0, "output")
    pg.text("The B and C drives, for six axes: page \"Drives B, C\".", P(16, 56))
    pg.text("The same eight outputs go to the parallel port's header, each through 100 ohm there.", P(16, 57.5))


def page_bc(pg):
    """The B and C drives, and the four jumpers that give their pins to them or to the relays."""
    what = {"STEP_B": "B step", "DIR_B": "B direction", "STEP_C": "C step", "DIR_C": "C direction",
            "OUT1": "relay 1", "OUT2": "relay 2", "OUT3": "relay 3", "CPUMP": "charge pump"}
    out = {}
    for k, (pin, six, four) in enumerate(design.SELECT):
        r = 13 + 13 * k
        j = pg.place(with_pin("Jumper:Jumper_3_Bridged12", 2, pin), *P(30, r + 4), rot=270)   # 1 above, 3 below
        pg.wire(P(16, r + 4), j["2"])
        pg.glabel(pin, P(16, r + 4), 180, "input")
        g = pg.place("U6", *P(50, r + 2), unit=k + 1)
        a, oe, y = sorted(g, key=lambda n: g[n][0])         # input, output enable, output
        pg.wire(j["1"], g[a])
        pg.to_gnd("R", six, P(43, r + 2))                   # low with four axes, and while the ESP32 is in reset
        pg.label(six, P(43.5, r + 2))
        pg.gnd(g[oe])
        pg.wire(j["3"], P(33, r + 6))
        pg.glabel(four, P(33, r + 6), 0, "output")
        pg.text("six axes: " + what[six], P(31, r + 1.5))
        pg.text("four axes: " + what[four], P(31, r + 8.6))
        out[six] = g[y]

    for axis, ref, yc in (("B", "J13", 22), ("C", "J14", 48)):
        p = pg.place(ref, *P(82, yc))                       # terminals at x = 80: step, direction, enable, 0 V
        pg.terminals(ref, p, "R")
        pg.gnd(p["4"], "L")
        s, d = out["STEP_" + axis], out["DIR_" + axis]
        pg.wire(s, (66 * U, s[1]), (66 * U, p["1"][1]), p["1"])
        pg.wire(d, (64 * U, d[1]), (64 * U, p["2"][1]), p["2"])
        for net, at, dy in (("%s_STEP" % axis, s, -1.5), ("%s_DIR" % axis, d, 1.5)):   # and on to its lamp
            pg.wire((60 * U, at[1]), (60 * U, at[1] + dy * U))
            pg.glabel(net, (60 * U, at[1] + dy * U), 0, "output")
        pg.wire((76 * U, p["3"][1]), p["3"])
        pg.glabel("%s_EN" % axis, (76 * U, p["3"][1]), 180, "input")

    s = pg.place("U6", *P(97, 34), unit=5)
    pg.sup("+5V", P(97, 27))
    pg.wire(P(97, 27), s["14"])
    pg.wire(P(97, 28), P(106, 28), P(106, 32.5))
    c = pg.two("C", "+5V", "GND", P(106, 32.5), "D", group="Drives B, C")
    pg.wire(c, P(106, 40), P(97, 40))
    pg.wire(s["7"], P(97, 40))
    pg.gnd(P(97, 40))

    pg.text("Four links, all set the same way and to match the firmware's terminal layout.  Towards \"6 AXES\" (as drawn, and as", P(14, 65))
    pg.text("a new controller is set): six drives.  Towards \"4 AXES + RELAYS\": four drives, three relays and the charge pump.", P(14, 66.5))
    pg.text("With six axes the limit switches of B and C go to terminals A and B of the spindle sensor plug.", P(14, 68))


def page_enable(pg):
    u = pg.place("U7", *P(52, 38))                          # inputs at x = 47, rows 33 to 40; outputs at x = 57
    pg.wire(P(18, 33), u["2"])
    pg.signal("ENABLE", P(18, 33), "L")
    pg.to_gnd("R", "ENABLE", P(30, 33))                     # off while the ESP32 is in reset
    pg.wire(P(42, 33), P(42, 40))
    for n in range(3, 10):
        pg.wire(P(42, 31 + n), u[str(n)])
    for i, name in enumerate(["%s_EN" % axis for axis in "XYZABC"] + ["EN_5V"]):
        pg.wire(u[str(18 - i)], P(64, 33 + i))
        pg.glabel(name, P(64, 33 + i), 0, "output")
    pg.wire(u["11"], P(60, 40), P(60, 44))                  # the last one lights the lamp
    lamp = pg.two("R", "LAMP_EN", "LAMP_EN_A", P(60, 44), "R")
    k = pg.two("D", "LAMP_EN_A", "GND", lamp, "R")
    pg.wire(k, P(68, 44), P(68, 46))
    pg.gnd(P(68, 46))
    pg.text("lit: the enable output is high", P(60, 49))
    pg.wire(u["1"], P(44, 42), P(44, 47), P(52, 47))        # both output enables: always on
    pg.wire(u["19"], P(44, 43))
    pg.wire(u["10"], P(52, 47))
    pg.gnd(P(52, 47))
    pg.sup("+5V", P(52, 25))
    pg.wire(P(52, 25), u["20"])
    pg.wire(P(52, 26), P(58, 26))
    pg.to_gnd("C", "+5V", P(58, 26), group="Enable")
    pg.text("A buffer for each drive, so that no output has more than one drive's enable input to supply.", P(16, 54))
    pg.text("The seventh is the parallel port's (through 100 ohm there); the last has only the lamp to feed.", P(16, 55.5))


def page_lamps(pg):
    """A lamp on the step and on the direction output of each of the six drives."""
    for x, kind, title in ((18, "STEP", "Step"), (62, "DIR", "Direction")):
        pg.text(title, P(x, 16.5), size=1.8, bold=True)
        for i, axis in enumerate("XYZABC"):
            y = 21 + 6 * i
            net = "%s_%s" % (axis, kind)
            pg.wire(P(x, y), P(x + 6, y))
            pg.glabel(net, P(x, y), 180, "input")
            k = pg.two("D", net + "_A", "GND", pg.two("R", net, net + "_A", P(x + 6, y), "R"), "R")
            pg.wire(k, P(x + 16, y))
        pg.wire(P(x + 16, 21), P(x + 16, 54))               # 0 V down the right of the column
        pg.gnd(P(x + 16, 54))
    pg.text("Green, step: a step pulse lasts a few microseconds, so this lamp glows with the speed of the axis -", P(14, 61))
    pg.text("bright in a fast move, too dim to see at a crawl.  Yellow, direction: lit while the output is high.", P(14, 62.5))
    pg.text("Every lamp is on the 5 V output of a buffer, none on a pin of the ESP32.  The lamps of enable and of the", P(14, 64.5))
    pg.text("charge pump: pages \"Drive enable\" and \"Spindle speed\".  On the board all fourteen stand together, beside the jumpers.",
            P(14, 66))


def _input(pg, x0, y0, n, name, net, terminal, via=None):
    """One opto-isolated input, drawn left to right from x0, its lamp and resistor on the line y0."""
    pg.sup("VIN", P(x0 - 1, y0))
    r = pg.two("R", "VIN", "IN_%s_A" % name, P(x0, y0), "R")
    pg.wire(P(x0 - 1, y0), P(x0, y0))
    d = pg.two("D", "IN_%s_A" % name, "IN_%s_B" % name, P(x0 + 4, y0), "R")
    pg.wire(r, P(x0 + 4, y0))
    o = pg.place("OK%d" % n, *P(x0 + 12, y0 + 1))
    pg.wire(d, o["1"])
    pg.wire(terminal, *((via or []) + [o["2"]]))
    pg.wire(o["4"], P(x0 + 26, y0))
    pg.signal(net, P(x0 + 26, y0), "R")
    pg.from_sup("R", "+3V3", net, P(x0 + 18, y0))
    pg.to_gnd("C", net, P(x0 + 22, y0))
    pg.wire(o["3"], P(x0 + 15, y0 + 3))
    pg.gnd(P(x0 + 15, y0 + 3))


def page_inputs(pg):
    ch = {name: (i + 1, name, net) for i, (name, net) in enumerate(design.CHANNELS)}
    j = pg.place("J6", *P(10, 39), mirror="y")              # limits: terminals at x = 12, y = 37 to 42
    pg.terminals("J6", j, "L")
    pg.wire(j["1"], P(13, 37), P(13, 35))
    pg.sup("VIN", P(13, 35))
    pg.gnd(j["2"], "R")
    _input(pg, 22, 17, *ch["X"], j["3"], [P(15, 39), P(15, 19)])
    _input(pg, 22, 28, *ch["Y"], j["4"], [P(17, 40), P(17, 30)])
    _input(pg, 22, 39, *ch["Z"], j["5"])
    _input(pg, 22, 50, *ch["A"], j["6"], [P(15, 42), P(15, 52)])

    j = pg.place("J7", *P(60, 30), mirror="y")              # the other inputs: x = 62, y = 28 to 33
    pg.terminals("J7", j, "L")
    pg.wire(j["1"], P(63, 28), P(63, 26))
    pg.sup("VIN", P(63, 26))
    pg.gnd(j["2"], "R")
    pg.wire(j["6"], P(63, 33), P(63, 35))
    pg.gnd(P(63, 35))
    _input(pg, 72, 17, *ch["AUX1"], j["3"], [P(65, 30), P(65, 19)])
    _input(pg, 72, 29, *ch["ESTOP"], j["4"])
    _input(pg, 72, 41, *ch["PROBE"], j["5"], [P(65, 32), P(65, 43)])
    pg.text("Each input: a switch or an NPN sensor between its terminal and 0V lights the lamp", P(58, 58))
    pg.text("and pulls the ESP32's pin low.  The +V terminals are for sensors that need a supply.", P(58, 59.5))


def page_sensor(pg):
    j = pg.place("J8", *P(10, 32), mirror="y")              # terminals at x = 12, y = 30 to 35
    pg.terminals("J8", j, "L")
    pg.wire(j["1"], P(13, 30), P(13, 28))
    pg.sup("+5V", P(13, 28))
    pg.gnd(j["2"], "R")
    pg.wire(j["6"], P(13, 35), P(13, 37))
    pg.gnd(P(13, 37))
    rows = (("A", 21, "3", [P(15, 32), P(15, 21)], (1, 2)), ("B", 33, "4", [], (3, 4)),
            ("Z", 45, "5", [P(15, 34), P(15, 45)], (6, 5)))
    for ch, y, pin, via, units in rows:
        t, f = "ENC_%s_T" % ch, "ENC_%s_F" % ch
        pg.wire(j[pin], *(via + [P(26, y)]))
        pg.from_sup("R", "+5V", t, P(22, y), text="left")   # pull-up: open-collector sensors
        r = pg.two("R", t, f, P(26, y), "R")
        d = pg.place(with_pin("Diode:BAT54S", 3, f), *P(33, y + 3), rot=180)
        pg.wire(P(33, y), d["3"])                           # clamp to 0 V and 5 V
        pg.sup("+5V", pg.wire(d["2"], P(29, y + 3)))
        pg.gnd(pg.wire(d["1"], P(37, y + 3)))
        g1 = pg.place("U4", *P(41, y), unit=units[0])
        g2 = pg.place("U4", *P(50, y), unit=units[1])
        ins = sorted(g1, key=lambda n: g1[n][0])            # (input, output) of the gate
        ins2 = sorted(g2, key=lambda n: g2[n][0])
        pg.wire(r, g1[ins[0]])
        pg.wire(g1[ins[1]], g2[ins2[0]])
        pg.wire(g2[ins2[1]], P(57, y))
        pg.signal("ENC_%s" % ch, P(57, y), "R")
    w = pg.place("U4", *P(84, 31), unit=7)
    pg.sup("+3V3", P(84, 24))
    pg.wire(P(84, 24), w["14"])
    pg.wire(P(84, 25), P(93, 25), P(93, 29.5))
    c = pg.two("C", "+3V3", "GND", P(93, 29.5), "D", group="Spindle sensor")
    pg.wire(c, P(93, 37), P(84, 37))
    pg.wire(w["7"], P(84, 37))
    pg.gnd(P(84, 37))
    pg.text("A, B: an encoder's two tracks.  Z: its index, or one pulse per turn from a single sensor.", P(12, 54))
    pg.text("Sensors with open-collector (NPN) or 5 V push-pull outputs; up to 24 V on a terminal does no harm.", P(12, 55.5))
    pg.text("With no sensor fitted the three are spare inputs 2 to 4.", P(12, 57))
    pg.text("With six axes: A and B are the limit switches of the B and C axes (a switch to 0V), Z a spare input or one pulse per turn.",
            P(12, 58.5))


def page_relays(pg):
    for n in (1, 2, 3):
        t = 15 + 17 * (n - 1)
        coil = "RLY%d_K" % n
        k = pg.place("K%d" % n, *P(48, t + 3), mirror="x")  # coil at x = 46, contacts 49 to 51
        lamp = pg.two("R", "+5V", "RLY%d_L" % n, P(30, t), "D")
        pg.two("D", "RLY%d_L" % n, coil, lamp, "D")
        d = pg.two("D", coil, "+5V", P(39, t + 4.5), "U", text="left")   # takes the coil's current at switch-off
        pg.wire(d, P(39, t))
        pg.wire(P(39, t + 4.5), P(39, t + 6))
        pg.wire(P(30, t), k["2"])
        pg.sup("+5V", P(39, t))
        pg.wire(P(30, t + 6), k["5"])
        pg.label(coil, P(40, t + 6))
        q = pg.place("Q%d" % n, *P(45, t + 9))
        pg.wire(k["5"], q["3"])
        pg.gnd(q["2"])
        pg.wire(P(20, t + 9), q["1"])
        pg.signal("OUT%d" % n, P(20, t + 9), "L")
        pg.to_gnd("R", "OUT%d" % n, P(35, t + 9))           # off while the ESP32 is in reset
        j = pg.place("J%d" % (8 + n), *P(68, t + 3))
        pg.terminals("J%d" % (8 + n), j, "R")
        pg.wire(k["1"], P(50, t - 1), P(58, t - 1), P(58, t + 3), j["2"])
        pg.wire(k["3"], P(51, t + 7), P(54, t + 7), P(54, t + 2), j["1"])
        pg.wire(k["4"], P(49, t + 8), P(60, t + 8), P(60, t + 4), j["3"])
        pg.label("RLY%d_NO" % n, P(61, t + 2))
        pg.label("RLY%d_COM" % n, P(61, t + 3))
        pg.label("RLY%d_NC" % n, P(61, t + 4))
    pg.sup("+5V", P(86, 20))
    pg.wire(P(86, 20), P(86, 21), P(92, 21))
    pg.to_gnd("C", "+5V", P(86, 21), group="Outputs", value="10u")
    pg.to_gnd("C", "+5V", P(92, 21), group="Outputs", value="100n")
    pg.text("beside the relays", P(86, 27.5))
    pg.text("Contacts: 30 V at most on this", P(84, 34))
    pg.text("revision of the board.", P(84, 35.5))


def page_spindle(pg):
    y = 26                                                  # speed: PWM, buffered to 5 V, then smoothed and doubled
    b = pg.place("U3", *P(25, y), unit=2)
    pg.wire(P(14, y), b["5"])
    pg.signal("SPINDLE", P(14, y), "L")
    pg.to_gnd("R", "SPINDLE", P(18, y))
    pg.gnd(b["4"])
    f = pg.two("R", "PWM_5V", "PWM_F", P(33, y), "R")
    pg.wire(b["6"], P(33, y))
    pg.label("PWM_5V", P(28.5, y))
    a = pg.place("U5", *P(47, y + 1), unit=1)
    pg.wire(f, a["3"])
    pg.to_gnd("C", "PWM_F", P(39, y))
    p = pg.place("U5", *P(47, y + 1), unit=3, text="hide")
    pg.sup("VIN", P(46, y - 7))
    pg.wire(P(46, y - 7), p["8"])
    pg.wire(P(46, y - 6), P(52, y - 6))
    pg.to_gnd("C", "VIN", P(52, y - 6), value="100n 50V")
    pg.wire(p["4"], P(46, y + 5))
    pg.gnd(P(46, y + 5))
    j = pg.place("J12", *P(68, y + 3))                      # terminals at x = 66, y + 1 to y + 6
    pg.terminals("J12", j, "R")
    r = pg.two("R", "AO_OUT", "AO_T", P(54, y + 1), "R")
    pg.wire(a["1"], P(54, y + 1))
    pg.wire(r, j["1"])
    pg.label("AO_T", P(58, y + 1))
    fb = pg.two("R", "AO_OUT", "AO_FB", P(49, y + 8), "L", text="below")
    pg.wire(P(52, y + 1), P(52, y + 8), P(49, y + 8))
    pg.wire(fb, P(43, y + 8), P(43, y + 2), a["2"])
    pg.to_gnd("R", "AO_FB", P(43, y + 8))
    pg.wire(P(31, y), P(31, y + 14), P(60, y + 14), P(60, y + 3), j["3"])
    pg.gnd(j["2"], "L")
    pg.sup("+5V", j["5"], "L")
    pg.gnd(j["6"], "L")
    pg.text("10 k, 4u7: ripple under 1 %", P(31.5, y - 4.5))
    pg.text("at 1 kHz", P(31.5, y - 3.2))
    pg.text("gain 2: 0 to 10 V", P(47.5, y + 12))

    y2 = 48                                                 # charge pump: a square wave while the controller is well
    c = pg.place("U3", *P(25, y2), unit=3)
    pg.wire(P(14, y2), c["9"])
    pg.signal("CPUMP", P(14, y2), "L")
    pg.to_gnd("R", "CPUMP", P(18, y2))
    pg.gnd(c["10"])
    pg.wire(c["8"], P(62, y2), P(62, y + 4), j["4"])
    pg.wire(P(62, y2), P(66, y2))                           # and to the parallel port
    pg.glabel("CP_O", P(66, y2), 0, "output")
    lamp = pg.two("R", "CP_O", "CP_A", P(36, y2), "D")      # its lamp
    pg.to_gnd("D", "CP_A", lamp)
    pg.text("lit: the charge pump", P(42, y2 + 4.5))
    pg.text("is running", P(42, y2 + 5.8))

    s = pg.place("U5", *P(47, 60), unit=2)                  # the amplifier's other half, parked
    pg.wire(s["5"], P(42, 59))
    pg.gnd(P(42, 59))
    pg.wire(s["6"], P(43, 61), P(43, 64), P(52, 64), P(52, 60), s["7"])
    pg.text("spare half, parked", P(54, 60.5))
    pg.text("The 0-10V output needs 12 V or more at the supply terminal to reach 10 V.", P(14, 68))
    pg.text("The charge pump is there with four axes only (jumpers, page \"Drives B, C\").", P(14, 69.5))

    w = pg.place("U3", *P(88, 27), unit=5)                  # the rest of U3
    pg.sup("+5V", P(88, 20))
    pg.wire(P(88, 20), w["14"])
    pg.wire(P(88, 21), P(97, 21), P(97, 25.5))
    c = pg.two("C", "+5V", "GND", P(97, 25.5), "D", group="Spindle speed")
    pg.wire(c, P(97, 33), P(88, 33))
    pg.wire(w["7"], P(88, 33))
    pg.gnd(P(88, 33))
    pg.text("U3's other two gates: page \"Parallel port\".", P(82, 37))
    pg.text("(The parallel port has a PWM buffer of its own, so that nothing on its pin 1", P(14, 71))
    pg.text("can draw current from PWM_5V, which the 0-10V output is made from.)", P(14, 72.5))


def page_ethernet(pg):
    m = pg.place("A2", *P(64, 32))                          # left pins at x = 60, right at x = 68, y = 30 to 35
    pg.wire(m["1"], P(59, 30))
    pg.wire(m["2"], P(59, 31), P(59, 30))
    pg.gnd(P(59, 30), "L")
    pg.wire(m["3"], P(57, 32), P(57, 20), P(42, 20))
    pg.signal("ETH_MOSI", P(42, 20), "L")
    pg.wire(m["4"], P(56, 33), P(56, 27), P(42, 27))
    pg.signal("ETH_SCLK", P(42, 27), "L")
    pg.from_sup("R", "+3V3", "ETH_SCLK", P(50, 27))         # GPIO0 must be high when the ESP32 starts
    pg.wire(m["5"], P(55, 34), P(55, 41), P(42, 41))        # chip select, from GPIO47
    pg.signal("ETH_CS", P(42, 41), "L")
    pg.from_sup("R", "+3V3", "ETH_CS", P(48, 41))           # not selected while the ESP32 is in reset
    pg.nc(m["6"])                                           # the interrupt output: the firmware asks the chip instead

    pg.signal("EN", P(42, 14), "L")                         # the module's reset follows the ESP32's
    pg.wire(P(42, 14), P(82, 14), P(82, 22))
    r = pg.two("R", "EN", "ETH_RST", P(82, 22), "D")
    pg.wire(r, P(82, 34), m["11"])
    pg.gnd(m["7"], "R")
    pg.wire(m["8"], P(72, 31), P(72, 26))
    pg.wire(m["9"], P(70, 32), P(70, 31))
    pg.sup("+3V3", P(72, 26))
    pg.wire(P(72, 28), P(76, 28))
    pg.to_gnd("C", "+3V3", P(76, 28), group="Ethernet")
    pg.nc(m["10"])
    pg.wire(m["12"], P(70, 35), P(70, 42), P(78, 42))
    pg.signal("ETH_MISO", P(78, 42), "R")
    pg.to_gnd("R", "ETH_MISO", P(73, 42))                   # GPIO46 must be low when the ESP32 starts

    pg.text("Chip select comes from GPIO47 (firmware 1.2).  Its pull-up keeps the module off the bus while the ESP32", P(12, 52))
    pg.text("is in reset, so that the module's data output cannot hold GPIO46 high while the ESP32 reads it as a", P(12, 53.5))
    pg.text("start-up option.  The module's interrupt output is not connected: the firmware asks the chip instead.", P(12, 55))


def page_lpt(pg):
    """The ribbon header, and the outputs that go to it."""
    j = pg.place("J15", *P(64, 34), mirror="x")             # odd pins at x = 62, even at x = 67; pins 1, 2 at y = 40
    at = {d: j[str(design.header_pin(d))] for d in range(1, 26)}
    drives = dict(design.LPT_OUT)                           # D pin: the 5 V output that drives it
    packs = {"RN2": pg.place("RN2", *P(49, 33), rot=90, text=(-5.08, -6.0, 0.6, -6.0, "left")),
             "RN1": pg.place("RN1", *P(49, 37), rot=90, text=(-5.08, 8.8, 0.6, 8.8, "left"))}
    for d in range(9, 1, -1):                               # step and direction, in the order of the header's pins
        rn, k = ("RN2", d - 5) if d > 5 else ("RN1", d - 1)
        a = packs[rn][str(9 - k)]
        pg.wire((36 * U, a[1]), a)
        pg.glabel(drives[d], (36 * U, a[1]), 180, "input")
        pg.wire(packs[rn][str(k)], at[d])
    pg.text("the outputs of the drive plugs", P(27, 30.3))

    def out(y, d, unit=None):
        """One of the other four outputs: its 100 ohm, after a gate of U3 where the board has no 5 V output
        to take already; returns where its wire to the header starts."""
        if unit:
            g = pg.place("U3", *P(40, y), unit=unit)
            a, oe, o = sorted(g, key=lambda n: g[n][0])     # input, output enable, output
            pg.wire(P(24, y), g[a])
            pg.signal(BY_REF["U3"]["pins"][a], P(24, y), "L")
            pg.gnd(g[oe])
            pg.wire(g[o], P(46, y))
        else:
            pg.wire(P(36, y), P(46, y))
            pg.glabel(drives[d], P(36, y), 180, "input")
        return pg.two("R", drives[d], "DB%d" % d, P(46, y), "R")

    gate = {BY_REF["U3"]["pins"][n]: unit for n, unit in (("3", 1), ("11", 4))}       # what a gate makes: its unit
    pg.wire(out(13, 16, gate[drives[16]]), P(73, 13), P(73, 38), at[16])    # over the top of the header, to its even pins
    pg.wire(out(20, 17), P(72, 20), P(72, 37), at[17])
    pg.wire(out(52, 1, gate[drives[1]]), P(58, 52), P(58, 40), at[1])
    pg.wire(out(59, 14), P(71, 59), P(71, 40), at[14])      # and round below it

    for d in (10, 11, 12, 13):                              # the inputs: to the next page
        pg.wire(at[d], (59 * U, at[d][1]))
        pg.glabel("DB%d" % d, (59 * U, at[d][1]), 180, "output")
    pg.wire(at[15], P(74.5, 39))
    pg.glabel("DB15", P(74.5, 39), 0, "output")
    for d in range(18, 26):                                 # 0 V
        pg.wire(at[d], (71 * U, at[d][1]))
    pg.wire(P(71, 36), P(71, 26.5), P(76, 26.5), P(76, 29))   # over the two wires that come down beside the header
    pg.gnd(P(76, 29))
    pg.nc(j["26"])
    for d in range(1, 26):                                  # beside each pin, the pin of the D connector it goes to
        if d <= 13:
            pg.text("D%d" % d, (61.7 * U, at[d][1] - 0.3), size=1.0, justify="right bottom")
        else:
            pg.text("D%d" % d, (67.3 * U, at[d][1] - 0.3), size=1.0)

    pg.text("The 25-way D connector at the other end of the ribbon:", P(78, 36), bold=True)
    pin = ["1", "2, 3", "4, 5", "6, 7", "8, 9", "10", "11", "12, 13", "14", "15", "16", "17", "18 to 25"]
    what = ["spindle speed (PWM)", "X step, direction", "Y step, direction", "Z step, direction", "A step, direction",
            "emergency stop (in)", "probe (in)", "home X, home Y (in)", "drive enable", "home Z (in)",
            "relay 1's signal", "charge pump", "0 V"]
    for i, (a, b) in enumerate(zip(pin, what)):
        pg.text(a, P(86, 37.6 + 1.4 * i), justify="right bottom")
        pg.text(b, P(87, 37.6 + 1.4 * i))
    pg.text("D1 to D25 at the header: the pin of the 25-way D connector that each pin goes to through a ribbon lead.", P(14, 63.5),
            bold=True)
    pg.text("Nothing is crossed: the header's row that starts at pin 1 is D1 to D13 in order, and its other row is D14 to D25.",
            P(14, 65))
    pg.text("(A header is numbered across its two rows, 1 facing 2, and a D connector along them: header pin 2 is D14, pin 3 is D2.)",
            P(14, 66.5))
    pg.text("A PC's printer-port lead (26-way ribbon to a 25-way D socket) fits, and the control box's cable goes into that.", P(14, 68))
    pg.text("Step and direction, enable and charge pump are the outputs the board has already, each through 100 ohm here.",
            P(14, 69.5))
    pg.text("Charge pump and relay 1's signal: with four axes (jumpers, page \"Drives B, C\").  The inputs: next page.", P(14, 71))


def page_lpt_inputs(pg):
    """The parallel port's five inputs: each works the ESP32 pin of the board's own input of the same name."""
    works = dict(design.LPT_IN)
    unit_of = {"1": 1, "3": 2, "5": 3, "9": 4, "11": 5, "13": 6}       # a gate's input pin -> the symbol's unit
    pins = BY_REF["U8"]["pins"]
    for i, d in enumerate((10, 11, 12, 13, 15)):
        y = 16 + 11 * i
        t, f, net = "DB%d" % d, "DB%d_F" % d, works[d]
        pg.glabel(t, P(14, y), 180, "input")
        pg.from_sup("R", "+5V", t, P(20, y), text="left")   # as a PC's port has: a switch to 0 V is enough
        r = pg.two("R", f, t, P(27, y), "L")
        pg.wire(P(14, y), r)
        dd = pg.place(with_pin("Diode:BAT54S", 3, f), *P(31, y + 3), rot=180)
        pg.wire(P(31, y), dd["3"])                          # clamp to 0 V and 5 V
        pg.sup("+5V", pg.wire(dd["2"], P(27, y + 3)))
        pg.gnd(pg.wire(dd["1"], P(35, y + 3)))
        pg.to_gnd("C", f, P(38, y))
        g = pg.place("U8", *P(44, y), unit=unit_of[[n for n in unit_of if pins.get(n) == f][0]])
        a, out = sorted(g, key=lambda n: g[n][0])
        pg.wire(P(27, y), g[a])
        q = pg.place(with_pin("Transistor_FET:AO3400A", 1, "DB%d_G" % d), *P(53, y))
        pg.wire(g[out], q["1"])
        pg.gnd(q["2"])
        pg.wire(q["3"], P(54, y - 3), P(60, y - 3))
        pg.signal(net, P(60, y - 3), "R")
        pg.text("D connector pin %d: %s" % (d, design.LPT_NAMES[d]), P(70, y - 2.6))
        pg.text("(its pull-up: page \"Inputs\")", P(70, y - 1.2))

    w = pg.place("U8", *P(100, 22), unit=7)                 # the rest of U8
    pg.sup("+3V3", P(100, 15))
    pg.wire(P(100, 15), w["14"])
    pg.wire(P(100, 16), P(107, 16), P(107, 20.5))
    c = pg.two("C", "+3V3", "GND", P(107, 20.5), "D", group="Parallel port inputs")
    pg.wire(c, P(107, 28), P(100, 28))
    pg.wire(w["7"], P(100, 28))
    pg.gnd(P(100, 28))
    spare = pg.place("U8", *P(100, 38), unit=2)
    a, out = sorted(spare, key=lambda n: spare[n][0])
    pg.wire(spare[a], P(96, 38), P(96, 39))
    pg.gnd(P(96, 39))
    pg.nc(spare[out])
    pg.text("one gate not used", P(96, 43))
    pg.text("A switch to 0 V, an open-collector output or a 5 V logic output works an input, as on a PC's port.  Each joins the", P(14, 67))
    pg.text("ESP32 pin of the board's own input of the same name, which stays in use; these five are not opto-isolated.", P(14, 68.5))
    pg.text("The firmware can turn the sense of each over (active low or high).", P(14, 70))


# (key, title, file, note, drawn by)
PAGES = [
    ("controller", "Controller", None,
     "ESP32-S3-DevKitC-1 (the version with octal memory) on two socket strips.\n"
     "Firmware environment esp32s3-devkitc, terminal layout \"six axes\" or \"four axes\".", page_controller),
    ("supply", "Supply", "supply.kicad_sch",
     "12 to 24 V in; 5 V for the board from a step-down switching regulator.", page_supply),
    ("drives", "Drives", "drives.kicad_sch",
     "Step and direction for the X, Y, Z and A drives, as 5 V push-pull outputs.", page_drives),
    ("bc", "Drives B, C", "drives-b-c.kicad_sch",
     "Four pins of the ESP32 are either the B and C drives (six axes) or the relays and the charge pump (four axes).\n"
     "A jumper for each chooses.", page_bc),
    ("enable", "Drive enable", "drive-enable.kicad_sch",
     "The enable signal to the six drives, as 5 V push-pull outputs, and its lamp.", page_enable),
    ("lamps", "Lamps", "lamps.kicad_sch",
     "A lamp on the step output and one on the direction output of each drive.", page_lamps),
    ("inputs", "Inputs", "inputs.kicad_sch",
     "Seven opto-isolated inputs: four limit switches, emergency stop, probe, one spare.", page_inputs),
    ("sensor", "Spindle sensor", "spindle-sensor.kicad_sch",
     "Three fast inputs for an encoder on the spindle (screw cutting), squared up by Schmitt triggers on 3.3 V.", page_sensor),
    ("relays", "Relays", "relays.kicad_sch",
     "Three relays on the auxiliary outputs 1 to 3, each with a lamp.  With four axes only: page \"Drives B, C\".", page_relays),
    ("spindle", "Spindle speed", "spindle-speed.kicad_sch",
     "The spindle's speed as PWM and as 0 to 10 V for a frequency converter, and the charge pump signal with its lamp.",
     page_spindle),
    ("ethernet", "Ethernet", "ethernet.kicad_sch",
     "Socket for a USR-ES1 (W5500) module.", page_ethernet),
    ("lpt", "Parallel port", "parallel-port.kicad_sch",
     "A 26-way ribbon header in the order of a PC's printer port, for a control box that was made for one.\n"
     "This page: the header and its outputs, most of them the outputs the board has already.", page_lpt),
    ("lptin", "Parallel port inputs", "parallel-port-inputs.kicad_sch",
     "The five inputs of the parallel port: 5 V receivers that work the ESP32's inputs beside the opto-isolated ones.",
     page_lpt_inputs),
]


def sheet_uuid(key):
    return uid("sheet", key)


def build():
    """Returns {file name: text} for the root page and the others."""
    _drawn.clear()
    libs = [KICAD_SYMBOLS, PROJECT]
    pages = []
    for number, (key, title, file, note, fn) in enumerate(PAGES, 1):
        path = "/" + ROOT if number == 1 else "/%s/%s" % (ROOT, sheet_uuid(key))
        pg = Sheet(key, title, design.NAME, path, libs, BY_REF, number=number, note=note, captions=CAPTIONS)
        fn(pg)
        pages.append(pg)

    # every part, and every unit of it, drawn once
    drawn = [x for pg in pages for x in pg.placed]
    assert len(drawn) == len(set(drawn)), sorted(x for x in drawn if drawn.count(x) > 1)
    want = {(p["ref"], u) for p in design.PARTS for u in symlib.units(symlib.load(libs, p["sym"]))}
    assert set(drawn) == want, "not drawn: %s; not in the design: %s" % (sorted(want - set(drawn)), sorted(set(drawn) - want))

    # the other pages, as a list down the right of the first
    sheets = []
    root = pages[0]
    root.text("The other pages", P(86, 14.5), size=1.8, bold=True)
    for number, (key, title, file, note, fn) in enumerate(PAGES[1:], 2):
        x, y = P(86, 17 + 4.0 * (number - 2))
        sheets.append(["sheet", ["at", x, y], ["size", 14 * U, 2.5 * U], ["exclude_from_sim", "no"], ["in_bom", "yes"],
                       ["on_board", "yes"], ["dnp", "no"], ["fields_autoplaced", "yes"],
                       ["stroke", ["width", 0.1524], ["type", "solid"]], ["fill", ["color", 0, 0, 0, "0.0000"]],
                       ["uuid", sheet_uuid(key)],
                       ["property", Q("Sheetname"), Q(title), ["at", x, round(y - 0.7, 4), 0],
                        draw.font(1.27, "left bottom")],
                       ["property", Q("Sheetfile"), Q(file), ["at", x, round(y + 2.5 * U + 0.6, 4), 0], ["hide", "yes"],
                        draw.font(1.27, "left top")],
                       ["instances", ["project", Q(design.NAME), ["path", Q("/" + ROOT), ["page", Q(str(number))]]]]])
        root.text("page %d" % number, (x + 1.5, y + 1.25 * U), justify="left")

    out = {}
    for number, (pg, (key, title, file, note, fn)) in enumerate(zip(pages, PAGES), 1):
        block = ["title_block", ["title", Q("Tiggy DevKitC carrier - %s" % title)], ["rev", Q(design.REV)],
                 ["comment", 1, Q("Six axes, or four and three relays; Ethernet, spindle sensor, opto-isolated inputs")],
                 ["comment", 2, Q("Drawn by gen/gen_sch.py from gen/design.py - change it there")]]
        tree = pg.tree(SCH_VERSION, ROOT if number == 1 else uid("pagefile", key), block, sheets if number == 1 else ())
        out[file or design.NAME + ".kicad_sch"] = dump(tree) + "\n"
    return out


if __name__ == "__main__":
    files = build()
    for name, text in files.items():
        with open(os.path.join(PROJECT, name), "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
    print("schematic drawn: %d parts on %d pages" % (len(design.PARTS), len(files)))
