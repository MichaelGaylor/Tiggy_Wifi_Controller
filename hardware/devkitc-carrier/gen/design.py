"""
Tiggy DevKitC carrier, revision A: the circuit and the placement, in one place.

Everything else is generated from this file (see build.py): the project's own
symbol and footprint library, the schematic, and - from the netlist KiCad exports
from that schematic - the board.

A part is  P(ref, symbol, value, footprint, pins, group, pcb)
  pins   {pin number: net name}; a pin left out is not connected
  group  the block of the schematic it is drawn in
  pcb    (x, y, rotation) in mm from the board's top left corner, rotation in
         degrees counter-clockwise as KiCad shows it
"""

NAME = "tiggy-devkitc-carrier"
REV = "A"
BOARD_W, BOARD_H = 182.0, 95.0
RX = 37.0                                               # the relays and the supply, along the right edge

PARTS = []


def P(ref, sym, value, fp, pins, group, pcb, **fields):
    assert ref not in [p["ref"] for p in PARTS], ref
    PARTS.append(dict(ref=ref, sym=sym, value=value, fp=fp, pins={str(k): v for k, v in pins.items()},
                      group=group, pcb=pcb, fields=fields))


R0402 = "Resistor_SMD:R_0402_1005Metric"
R0603 = "Resistor_SMD:R_0603_1608Metric"
R0805 = "Resistor_SMD:R_0805_2012Metric"
R1206 = "Resistor_SMD:R_1206_3216Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C1206 = "Capacitor_SMD:C_1206_3216Metric"
LED0805 = "LED_SMD:LED_0805_2012Metric"
LED0805_BARE = "tiggy:LED_0805_NoOutline"               # the same less its outline on the silkscreen (gen_lib.py)
SOT23 = "Package_TO_SOT_SMD:SOT-23"
MC4 = "Connector_Phoenix_MC:PhoenixContact_MC_1,5_4-G-3.81_1x04_P3.81mm_Horizontal"
MC6 = "Connector_Phoenix_MC:PhoenixContact_MC_1,5_6-G-3.81_1x06_P3.81mm_Horizontal"
MSTB2 = "Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_2-G-5,08_1x02_P5.08mm_Horizontal"
MSTB3 = "Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_3-G-5,08_1x03_P5.08mm_Horizontal"
SOIC14 = "Package_SO:SOIC-14_3.9x8.7mm_P1.27mm"
SOIC20W = "Package_SO:SOIC-20W_7.5x12.8mm_P1.27mm"
HEADER3 = "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical"

_n = {}


def ref(prefix):
    _n[prefix] = _n.get(prefix, 0) + 1
    return "%s%d" % (prefix, _n[prefix])


def R(value, a, b, group, pcb, fp=R0603):
    P(ref("R"), "Device:R", value, fp, {1: a, 2: b}, group, pcb)


def C(value, a, b, group, pcb, fp=C0603):
    P(ref("C"), "Device:C", value, fp, {1: a, 2: b}, group, pcb)


def LED(value, anode, cathode, group, pcb, fp=LED0805):
    P(ref("D"), "Device:LED", value, fp, {2: anode, 1: cathode}, group, pcb)


# ---------------------------------------------------------------------------
# The ESP32-S3-DevKitC-1 (octal memory: firmware environment esp32s3-devkitc).
# Pin numbers of the symbol: 1-22 are header J1 from the aerial end, 23-44
# header J3 from the aerial end.
#
# The firmware has two terminal layouts for it.  With "six axes" GPIO 40, 11,
# 39 and 12 are step and direction of the B and C drives; with "four axes" they
# are relay 3, relay 1, the charge pump and relay 2.  Four jumpers (SELECT,
# below) send each of them one way or the other.
# ---------------------------------------------------------------------------
DEVKIT_J1 = ["3V3", "3V3", "RST", "IO4", "IO5", "IO6", "IO7", "IO15", "IO16", "IO17", "IO18", "IO8", "IO3", "IO46",
             "IO9", "IO10", "IO11", "IO12", "IO13", "IO14", "5V", "GND"]
DEVKIT_J3 = ["GND", "TX", "RX", "IO1", "IO2", "IO42", "IO41", "IO40", "IO39", "IO38", "IO37", "IO36", "IO35", "IO0",
             "IO45", "IO48", "IO47", "IO21", "IO20", "IO19", "GND", "GND"]
GPIO_NET = {
    "3V3": "+3V3", "5V": "5V_ESP", "GND": "GND", "RST": "EN",
    "IO1": "STEP_X", "IO2": "STEP_Y", "IO42": "STEP_Z", "IO41": "STEP_A",
    "IO3": "DIR_X", "IO4": "DIR_Y", "IO38": "DIR_Z", "IO10": "DIR_A",
    "IO8": "ENABLE", "IO9": "SPINDLE",
    "IO40": "IO40", "IO11": "IO11", "IO39": "IO39", "IO12": "IO12",      # to the jumpers
    "IO5": "LIM_X", "IO6": "LIM_Y", "IO7": "LIM_Z", "IO15": "LIM_A",
    "IO14": "PROBE", "IO13": "ESTOP", "IO18": "AUX1",
    "IO16": "ENC_A", "IO17": "ENC_B", "IO21": "ENC_Z",
    "IO45": "ETH_MOSI", "IO46": "ETH_MISO", "IO0": "ETH_SCLK", "IO47": "ETH_CS",
    # not used: TX, RX (the USB serial port), IO35-37 (memory), IO48 (LED), IO19/20 (USB)
}
# (pin of the ESP32, what it is with six axes, what it is with four)
SELECT = [("IO40", "STEP_B", "OUT3"), ("IO11", "DIR_B", "OUT1"), ("IO39", "STEP_C", "CPUMP"), ("IO12", "DIR_C", "OUT2")]

DK_X, DK_Y = 46.57, 33.66                               # header J1 pin 1 (aerial end, left row)
DK_ROW = 22.86


def dk_pin(name):
    """Board position of a DevKitC header pin, by its name."""
    if name in DEVKIT_J1:
        return DK_X, DK_Y + 2.54 * DEVKIT_J1.index(name)
    return DK_X + DK_ROW, DK_Y + 2.54 * DEVKIT_J3.index(name)


pins = {}
for i, n in enumerate(DEVKIT_J1 + DEVKIT_J3):
    if n in GPIO_NET:
        pins[i + 1] = GPIO_NET[n]
P("A1", "tiggy:ESP32-S3-DevKitC-1", "ESP32-S3-DevKitC-1", "tiggy:ESP32-S3-DevKitC-1_Socket", pins, "Controller",
  (DK_X, DK_Y, 0))

# ---------------------------------------------------------------------------
# Supply: 12 to 24 V in, 5 V for the board, the DevKitC fed through a diode so
# that its USB port never supplies the relays.
#
# The 5 V comes from a step-down regulator, an AP63205 (Diodes Inc.: 3.8 to
# 32 V in, 35 V at most, 5 V out at up to 2 A, 1.1 MHz).  Its data sheet asks
# for 10 uF at the input, 100 nF from BST to SW, two 22 uF at the output and a
# coil of 2.2 to 10 uH (4.7 uH in its table; 6.8 uH here, for less ripple at
# this board's load of an ampere at most) rated 35 % above the load: 2.7 A
# covers the regulator's full 2 A.
#
# On the board the parts sit as the data sheet draws them: the input
# capacitors against pins 3 (IN) and 4 (GND), the coil against pin 5 (SW),
# the 100 nF over pins 6 and 5, the output capacitors at the coil's far end.
# ---------------------------------------------------------------------------
G = "Supply"
P("J1", "Connector_Generic:Conn_01x02", "12-24V", MSTB2, {1: "VIN_IN", 2: "GND"}, G, (RX + 134.4, 80.9, 90))
P("F1", "Device:Polyfuse", "1.1A 33V", "Fuse:Fuse_1812_4532Metric", {1: "VIN_IN", 2: "VIN_F"}, G, (RX + 126.8, 88.6, 0))
P(ref("D"), "Diode:SS34", "SS34", "Diode_SMD:D_SMA", {2: "VIN_F", 1: "VIN"}, G, (RX + 119.2, 88.6, 180))
P(ref("D"), "Device:D_TVS", "SMBJ28CA", "Diode_SMD:D_SMB", {1: "VIN", 2: "GND"}, G, (RX + 125.6, 72.0, 90))
P(ref("C"), "Device:C_Polarized", "100u 35V", "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm", {1: "VIN", 2: "GND"}, G,
  (RX + 109.0, 89.3, 0))
REG_X, REG_Y = RX + 110.5, 78.0                        # the regulator; its parts are placed from it
_first = len(PARTS)
C("10u 50V", "VIN", "GND", G, (REG_X, REG_Y + 2.95, 0), C1206)      # across pins 3 and 4
C("10u 50V", "VIN", "GND", G, (REG_X, REG_Y + 5.4, 0), C1206)
P("U1", "Regulator_Switching:AP63205WU", "AP63205WU", "Package_TO_SOT_SMD:TSOT-23-6",
  {3: "VIN", 2: "REG_EN", 4: "GND", 5: "REG_SW", 6: "REG_BST", 1: "+5V"}, G, (REG_X, REG_Y, 0))
R("100k", "VIN", "REG_EN", G, (REG_X - 3.2, REG_Y + 0.825, 90))    # on whenever there is a supply
C("100n", "REG_BST", "REG_SW", G, (REG_X + 2.4, REG_Y - 2.55, 0))
P("L1", "Device:L", "6.8uH 2.7A", "Inductor_SMD:L_Sunlord_SWPA5040S", {1: "REG_SW", 2: "+5V"}, G,
  (REG_X + 5.3, REG_Y + 1.1, 0))
C("22u 10V", "+5V", "GND", G, (REG_X + 10.5, REG_Y - 0.1, 0), C1206)
C("22u 10V", "+5V", "GND", G, (REG_X + 10.5, REG_Y + 2.3, 0), C1206)
REGULATOR = [p["ref"] for p in PARTS[_first:]]          # too close together for their values to be written beside them:
LEGENDS = [(REGULATOR, (REG_X - 5.5, REG_Y - 8.2))]     # a list of values on the assembly drawing, its top right corner here
# Vias through the two 0 V planes beside the regulator's capacitors, more than the one the router
# gives a group of pads: the data sheet asks for them there, to take heat to the back of the board,
# and they shorten the way back to pin 4.
GND_VIAS = [(REG_X + 3.2, REG_Y + 4.4), (REG_X + 3.2, REG_Y + 6.0), (REG_X + 13.3, REG_Y + 1.1)]
P(ref("D"), "Diode:SS34", "SS34", "Diode_SMD:D_SMA", {2: "+5V", 1: "5V_ESP"}, G, (58.0, 90.0, 0))
R("1k", "+5V", "PWR_LED", G, (RX + 117.5, 69.6, 0))
LED("green", "PWR_LED", "GND", G, (RX + 113.5, 69.6, 0))
C("10u", "+3V3", "GND", G, (75.4, 81.0, 90), C1206)        # beside the Ethernet module's 3.3 V pins

# ---------------------------------------------------------------------------
# Step and direction for the drives, 5 V push-pull: X, Y, Z and A always, B and
# C when the jumpers are set for six axes.  The pull-downs keep the outputs
# quiet while the ESP32 is in reset (and B and C quiet with four axes).
# ---------------------------------------------------------------------------
G = "Drives"
U2 = (94.5, 20.4)
P("U2", "74xx:74AHCT541", "74AHCT541", SOIC20W, {
    1: "GND", 19: "GND", 20: "+5V", 10: "GND",
    2: "DIR_X", 3: "STEP_X", 4: "DIR_Y", 5: "STEP_Y", 6: "DIR_Z", 7: "STEP_Z", 8: "DIR_A", 9: "STEP_A",
    18: "X_DIR", 17: "X_STEP", 16: "Y_DIR", 15: "Y_STEP", 14: "Z_DIR", 13: "Z_STEP", 12: "A_DIR", 11: "A_STEP",
}, G, (U2[0], U2[1], 90))
C("100n", "+5V", "GND", G, (86.4, 18.0, 90))
DRIVES = [("X", "J2"), ("Y", "J3"), ("Z", "J4"), ("A", "J5"), ("B", "J13"), ("C", "J14")]
for i, (axis, plug) in enumerate(DRIVES):
    P(plug, "Connector_Generic:Conn_01x04", "%s drive" % axis, MC4,
      {1: "%s_STEP" % axis, 2: "%s_DIR" % axis, 3: "%s_EN" % axis, 4: "GND"}, "Drives" if axis in "XYZA" else "Drives B, C",
      (75.97 + 18.57 * i, 8.6, 180))
# pull-downs, each beside the DevKitC pin it belongs to, inside the socket rows: the signal's end
# towards the pin, the 0 V end towards the open middle of the board
for name in ("IO1", "IO2", "IO42", "IO41", "IO38"):
    x, y = dk_pin(name)
    R("10k", GPIO_NET[name], "GND", G, (x - 3.6, y, 180))
for name in ("IO4", "IO8", "IO3", "IO9", "IO10"):
    x, y = dk_pin(name)
    R("10k", GPIO_NET[name], "GND", G, (x + 3.6, y, 0))

# Enable: a buffer for each drive, so that none has more than one drive's input to supply, one
# for the parallel port and one for the lamp
G = "Enable"
P("U7", "74xx:74AHCT541", "74AHCT541", SOIC20W, {
    1: "GND", 19: "GND", 20: "+5V", 10: "GND",
    2: "ENABLE", 3: "ENABLE", 4: "ENABLE", 5: "ENABLE", 6: "ENABLE", 7: "ENABLE", 8: "ENABLE", 9: "ENABLE",
    18: "X_EN", 17: "Y_EN", 16: "Z_EN", 15: "A_EN", 14: "B_EN", 13: "C_EN", 12: "EN_5V", 11: "LAMP_EN",
}, G, (112.0, 20.4, 90))
C("100n", "+5V", "GND", G, (103.9, 18.0, 90))

# B and C, and the jumpers that give them their four pins: one three-pin header
# for each pin, side by side, so that the four links are all moved the same way
G = "Drives B, C"
P("U6", "74xx:74AHCT125", "74AHCT125", SOIC14, {
    1: "GND", 2: "STEP_B", 3: "B_STEP", 4: "GND", 5: "DIR_B", 6: "B_DIR",
    10: "GND", 9: "STEP_C", 8: "C_STEP", 13: "GND", 12: "DIR_C", 11: "C_DIR", 14: "+5V", 7: "GND",
}, G, (129.0, 20.4, 90))
C("100n", "+5V", "GND", G, (122.8, 19.0, 90))
JUMPERS, JUMPER_PITCH = (96.0, 40.0), 5.08               # pin 1 of the first: pin 1 six axes, pin 3 four
for i, (pin, six, four) in enumerate(SELECT):
    P("JP%d" % (2 + i), "Jumper:Jumper_3_Bridged12", "3-pin header, jumper", HEADER3, {2: pin, 1: six, 3: four}, G,
      (JUMPERS[0] + JUMPER_PITCH * i, JUMPERS[1], 0))
    R("10k", six, "GND", G, (125.2 + 2.54 * i, 26.6, 270))
LEGENDS.append((["JP%d" % (2 + i) for i in range(len(SELECT))], (JUMPERS[0] - 2.6, JUMPERS[1] + 2.54)))

# ---------------------------------------------------------------------------
# Inputs: seven opto-couplers.  A switch or an NPN sensor between the terminal
# and 0 V lights the channel's LED and pulls the ESP32's input low.
# ---------------------------------------------------------------------------
G = "Inputs"
CHANNELS = [("X", "LIM_X"), ("Y", "LIM_Y"), ("Z", "LIM_Z"), ("A", "LIM_A"), ("AUX1", "AUX1"), ("ESTOP", "ESTOP"),
            ("PROBE", "PROBE")]
for i, (name, net) in enumerate(CHANNELS):
    y = 31.2 + 6.9 * i
    R("4k7", "VIN", "IN_%s_A" % name, G, (17.5, y - 1.27, 0), R1206)
    LED("yellow", "IN_%s_A" % name, "IN_%s_B" % name, G, (22.7, y - 1.27, 180))
    P("OK%d" % (i + 1), "Isolator:LTV-817S", "LTV-817S", "Package_DIP:SMDIP-4_W9.53mm",
      {1: "IN_%s_B" % name, 2: "IN_%s" % name, 3: "GND", 4: net}, G, (31.3, y, 0))
    R("10k", "+3V3", net, G, (39.8, y - 1.6, 0))
    C("10n", net, "GND", G, (39.8, y + 1.6, 0))
P("J6", "Connector_Generic:Conn_01x06", "Limits", MC6,
  {1: "VIN", 2: "GND", 3: "IN_X", 4: "IN_Y", 5: "IN_Z", 6: "IN_A"}, G, (8.6, 31.5, 270))
P("J7", "Connector_Generic:Conn_01x06", "Inputs", MC6,
  {1: "VIN", 2: "GND", 3: "IN_AUX1", 4: "IN_ESTOP", 5: "IN_PROBE", 6: "GND"}, G, (8.6, 57.5, 270))

# ---------------------------------------------------------------------------
# Spindle sensor: three fast inputs with 5 V pull-ups, clamped, squared up by
# Schmitt triggers running on 3.3 V.  Without a sensor they are auxiliary
# inputs 2 to 4.
# ---------------------------------------------------------------------------
G = "Spindle sensor"
P("J8", "Connector_Generic:Conn_01x06", "Encoder", MC6,
  {1: "+5V", 2: "GND", 3: "ENC_A_T", 4: "ENC_B_T", 5: "ENC_Z_T", 6: "GND"}, G, (31.2, 8.6, 180))
P("U4", "74xx:74HC14", "74LVC14", "Package_SO:SOIC-14_3.9x8.7mm_P1.27mm", {
    1: "ENC_A_F", 2: "ENC_A_N", 3: "ENC_A_N", 4: "ENC_A",
    5: "ENC_B_F", 6: "ENC_B_N", 9: "ENC_B_N", 8: "ENC_B",
    13: "ENC_Z_F", 12: "ENC_Z_N", 11: "ENC_Z_N", 10: "ENC_Z",      # (each pair of gates side by side)
    14: "+3V3", 7: "GND",
}, G, (37.5, 21.6, 0))
C("100n", "+3V3", "GND", G, (42.6, 17.0, 90))
for i, ch in enumerate("ABZ"):
    x = 23.58 - 3.81 * i
    R("2k2", "+5V", "ENC_%s_T" % ch, G, (x, 16.4, 90))
    R("4k7", "ENC_%s_T" % ch, "ENC_%s_F" % ch, G, (x, 20.5, 270), R0805)
    P(ref("D"), "Diode:BAT54S", "BAT54S", SOT23, {1: "GND", 2: "+5V", 3: "ENC_%s_F" % ch}, G,
      (x, 24.8, 90))

# ---------------------------------------------------------------------------
# Relays on auxiliary outputs 1 to 3 (with four axes), and the spindle's speed
# as 0 to 10 V.
# ---------------------------------------------------------------------------
G = "Outputs"
for i in range(3):
    n = i + 1
    y = 22.62 + 18.5 * i
    P("K%d" % n, "Relay:G5LE-1", "G5LE-1 5V", "Relay_THT:Relay_SPDT_Omron-G5LE-1",
      {1: "RLY%d_COM" % n, 2: "+5V", 5: "RLY%d_K" % n, 3: "RLY%d_NO" % n, 4: "RLY%d_NC" % n}, G, (RX + 109.0, y, 90))
    P("J%d" % (9 + i), "Connector_Generic:Conn_01x03", "Relay %d" % n, MSTB3,
      {1: "RLY%d_NO" % n, 2: "RLY%d_COM" % n, 3: "RLY%d_NC" % n}, G, (RX + 134.4, y + 5.08, 90))
    # a MOSFET, not a Darlington: the coil gets its full 5 V
    P("Q%d" % n, "Transistor_FET:AO3400A", "AO3400A", SOT23, {1: "OUT%d" % n, 2: "GND", 3: "RLY%d_K" % n}, G,
      (RX + 103.4, y - 6.2, 0))
    # its gate is held low while the ESP32 is in reset, and when the jumpers are set for six axes
    R("10k", "OUT%d" % n, "GND", G, (RX + 99.8, y - 6.2, 180))
    P(ref("D"), "Diode:1N4148WS", "1N4148WS", "Diode_SMD:D_SOD-323", {1: "+5V", 2: "RLY%d_K" % n}, G,
      (RX + 103.4, y - 2.4, 90))
    LED("red", "RLY%d_L" % n, "RLY%d_K" % n, G, (RX + 103.4, y + 1.6, 270))
    R("1k", "+5V", "RLY%d_L" % n, G, (RX + 103.4, y + 5.4, 90))
C("10u", "+5V", "GND", G, (RX + 97.6, 30.0, 0), C1206)
C("100n", "+5V", "GND", G, (RX + 99.0, 49.6, 0))

G = "Spindle speed"
# 5 V buffers for the spindle's PWM and for the charge pump; the other two gates are the parallel
# port's: relay 1's signal, and the PWM again (PWM_5V is what the 0-10 V output is made from, so
# nothing that might draw current from it is hung on it)
P("U3", "74xx:74AHCT125", "74AHCT125", SOIC14, {
    4: "GND", 5: "SPINDLE", 6: "PWM_5V", 10: "GND", 9: "CPUMP", 8: "CP_O",
    1: "GND", 2: "SPINDLE", 3: "PWM_PORT", 13: "GND", 12: "OUT1", 11: "OUT1_5V", 14: "+5V", 7: "GND",
}, G, (79.0, 20.4, 90))
C("100n", "+5V", "GND", G, (72.8, 19.0, 90))
R("10k", "CPUMP", "GND", G, (86.4, 22.4, 90))              # low while the jumpers are set for six axes
P("U5", "Amplifier_Operational:LM358", "LM358", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", {
    3: "PWM_F", 2: "AO_FB", 1: "AO_OUT", 5: "GND", 6: "AO_NC", 7: "AO_NC", 8: "VIN", 4: "GND",
}, G, (51.2, 20.2, 0))
R("10k", "PWM_5V", "PWM_F", G, (57.8, 20.4, 0))
C("4u7", "PWM_F", "GND", G, (57.8, 22.4, 0))               # with the 10 k: ripple under 1 % at 1 kHz
R("10k", "AO_OUT", "AO_FB", G, (46.6, 18.9, 270))          # beside the amplifier's pins 1 and 2
R("10k", "AO_FB", "GND", G, (44.3, 19.725, 180))
R("100R", "AO_OUT", "AO_T", G, (51.2, 15.8, 0))
C("100n 50V", "VIN", "GND", G, (57.8, 17.6, 0))
P("J12", "Connector_Generic:Conn_01x06", "Spindle", MC6,
  {1: "AO_T", 2: "GND", 3: "PWM_5V", 4: "CP_O", 5: "+5V", 6: "GND"}, G, (57.4, 8.6, 180))

# ---------------------------------------------------------------------------
# Ethernet: a socket for a USR-ES1 (W5500) module.  Chip select comes from
# GPIO47 (firmware 1.2; a W5500 needs it at the beginning and the end of every
# transfer).  Its pull-up keeps the module off the bus while the ESP32 is in
# reset, so that the module's data output cannot hold the ESP32's GPIO46 high
# while that is being read as a boot option.  The module's interrupt output is
# not connected: the firmware asks the chip instead.
# ---------------------------------------------------------------------------
G = "Ethernet"
ETH_X, ETH_Y = 99.16, 85.1                              # module header J1 pin 1, module turned jack down
P("A2", "tiggy:USR-ES1", "USR-ES1 (W5500)", "tiggy:USR-ES1_Socket", {
    1: "GND", 2: "GND", 3: "ETH_MOSI", 4: "ETH_SCLK", 5: "ETH_CS",
    7: "GND", 8: "+3V3", 9: "+3V3", 11: "ETH_RST", 12: "ETH_MISO",
}, G, (ETH_X, ETH_Y, 180))
x, y = dk_pin("IO0")
R("4k7", "+3V3", "ETH_SCLK", G, (x - 3.6, y, 0))        # GPIO0 must be high at reset
x, y = dk_pin("IO47")
R("10k", "+3V3", "ETH_CS", G, (x - 3.6, y, 0))         # not selected while the ESP32 is in reset
x, y = dk_pin("IO46")
R("10k", "ETH_MISO", "GND", G, (x + 3.6, y, 0))
R("1k", "EN", "ETH_RST", G, (56.6, 41.2, 0))
C("100n", "+3V3", "GND", G, (ETH_X - 16.56, 80.0, 90))

# ---------------------------------------------------------------------------
# Parallel port: a 26-way ribbon header for a control box that was made for a
# PC's printer port.  The header is wired as a PC's own, so the lead of a PC
# (ribbon to a D socket on a bracket) fits and the box's own cable goes into
# that.  Nothing is crossed in such a lead: the header's row that starts at
# pin 1 is the D connector's pins 1 to 13 in order and its other row is 14 to
# 25.  Only the numbering differs - a header's goes across its two rows (1
# facing 2), a D connector's along them - so the header's pin 2 is D pin 14 and
# its pin 3 is D pin 2: header_pin() below.  Everything here goes by the pin
# of the D connector.  What is on each of them:
#
#    1  spindle speed (PWM)     2-9  step and direction of X, Y, Z, A
#   10  emergency stop (in)     11  probe (in)      12, 13, 15  home X, Y, Z (in)
#   14  drive enable            16  relay 1's signal        17  charge pump
#   18-25  0 V
#
# Outputs: 5 V push-pull, as a PC's port, each through 100 ohm of its own.
# They are the outputs the board has already - the buffer of the drive plugs
# for step and direction, the charge pump's - and gates that were spare: one
# of the enable buffer, two of U3 for the PWM and relay 1's signal.  (A second
# set of buffers
# for the port would share the ESP32's pins and the 5 V supply with the first,
# so it would not keep a fault on the ribbon away from the plugs.)
# Inputs: 4k7 to 5 V on each, as a PC's port has, then a Schmitt
# trigger and a transistor that pulls the ESP32's pin low - the same pin as
# the opto-isolated input of the same name, which stays as it is.  They cannot
# simply join the terminals of those inputs: a terminal stands at the 12-24 V
# supply, and that would go into the 5 V logic of the box.
# ---------------------------------------------------------------------------
G = "Parallel port"
LPT_OUT = [(1, "PWM_PORT"), (2, "X_STEP"), (3, "X_DIR"), (4, "Y_STEP"), (5, "Y_DIR"), (6, "Z_STEP"), (7, "Z_DIR"),
           (8, "A_STEP"), (9, "A_DIR"), (14, "EN_5V"), (16, "OUT1_5V"), (17, "CP_O")]    # (D pin, the 5 V output that drives it)
LPT_IN = [(10, "ESTOP"), (11, "PROBE"), (12, "LIM_X"), (13, "LIM_Y"), (15, "LIM_Z")]     # (D pin, the input it works)
LPT_NAMES = {1: "spindle speed (PWM)", 2: "X step", 3: "X direction", 4: "Y step", 5: "Y direction", 6: "Z step",
             7: "Z direction", 8: "A step", 9: "A direction", 10: "emergency stop", 11: "probe", 12: "home X",
             13: "home Y", 14: "drive enable", 15: "home Z", 16: "relay 1's signal", 17: "charge pump"}


def header_pin(d):
    """The header's pin for a pin of the D connector (a ribbon takes the D's two rows alternately)."""
    return 2 * d - 1 if d <= 13 else 2 * (d - 13)


LPT_X, LPT_Y = 106.7, 89.6                              # header pin 1; the odd pins along the bottom edge
pins = {header_pin(d): "DB%d" % d for d, _ in LPT_OUT + LPT_IN}
pins.update({header_pin(d): "GND" for d in range(18, 26)})
P("J15", "Connector_Generic:Conn_02x13_Odd_Even", "Parallel port", "Connector_IDC:IDC-Header_2x13_P2.54mm_Vertical",
  pins, G, (LPT_X, LPT_Y, 90))
drives = dict(LPT_OUT)
for n, first in ((1, 2), (2, 6)):                       # step and direction: four resistors in a package, beside the header
    pins = {}
    for k in range(1, 5):
        pins[k], pins[9 - k] = "DB%d" % (first + k - 1), drives[first + k - 1]
    P("RN%d" % n, "Device:R_Pack04", "100R x4", "Resistor_SMD:R_Array_Convex_4x0603", pins, G,
      (LPT_X + 6.8 + 5.1 * (n - 1), LPT_Y - 7.9, 90))
for i, d in enumerate((1, 14, 16, 17)):                 # the other four outputs
    R("100R", "DB%d" % d, drives[d], G, (LPT_X - 3.5 + 2.0 * i, LPT_Y - 7.9, 90))

G = "Parallel port inputs"
LPT_RX, LPT_RY = LPT_X + 27.5, 52.0                     # the first receiver's pull-up; the others below it
GATES = {13: (13, 12), 12: (1, 2), 11: (11, 10), 10: (5, 6), 15: (9, 8)}    # D pin: (input, output) of its Schmitt trigger
pins = {14: "+3V3", 7: "GND", 3: "GND"}                 # (the sixth gate is not used: its input to 0 V)
for d, (a, y) in GATES.items():
    pins[a], pins[y] = "DB%d_F" % d, "DB%d_G" % d
P("U8", "74xx:74HC14", "74LVC14", SOIC14, pins, G, (LPT_RX - 14.9, LPT_RY + 7.1, 0))    # (room for a via beside each diode)
C("100n", "+3V3", "GND", G, (LPT_RX - 14.9, LPT_RY + 0.6, 0))
works = dict(LPT_IN)
for i, d in enumerate((13, 12, 11, 10, 15)):            # (the header's pins from the right, then pin 4 from the left)
    y = LPT_RY + 3.55 * i
    R("4k7", "+5V", "DB%d" % d, G, (LPT_RX, y, 90))                 # as a PC's port has
    R("4k7", "DB%d_F" % d, "DB%d" % d, G, (LPT_RX - 2.5, y, 0))
    C("10n", "DB%d_F" % d, "GND", G, (LPT_RX - 5.0, y, 90))
    P(ref("D"), "Diode:BAT54S", "BAT54S", SOT23, {1: "GND", 2: "+5V", 3: "DB%d_F" % d}, G, (LPT_RX - 7.9, y, 0))
    P("Q%d" % (4 + i), "Transistor_FET:AO3400A", "AO3400A", SOT23, {1: "DB%d_G" % d, 2: "GND", 3: works[d]}, G,
      (LPT_RX - 25.2, y - 0.8, 180))
LEGENDS.append(([p["ref"] for p in PARTS if p["group"].startswith("Parallel port") and p["ref"].rstrip("0123456789") in "CDQR"],
                (LPT_X + 0.6, LPT_RY - 1.8)))

# ---------------------------------------------------------------------------
# Lamps: one on the step and one on the direction output of each drive, one on
# the enable signal and one on the charge pump, together beside the jumpers.
# Each is on a 5 V output of a buffer, none on a pin of the ESP32; the enable
# lamp has the enable buffer's last gate to itself, so it loads no drive.
#
# A step pulse is a few microseconds long, so a step lamp is lit for a small
# part of the time: it glows with the speed of the axis and cannot be seen at a
# crawl.  It is the green LED (the most light for the current) on the lowest
# resistor the output should be asked to feed beside a drive: 470 ohm.
#
# A row for each axis: step lamp, its resistor, room for the two signals to
# come up from the back of the board, the direction lamp's resistor, the lamp.
# The twelve resistors in the rows are 0402, the only ones on the board: with
# 0603 there is no room left between them for the signals.
# ---------------------------------------------------------------------------
G = "Lamps"
LAMP_X, LAMP_Y, LAMP_PITCH = 126.655, 36.65, 1.96       # the X step lamp; the rows below it, as close as the LEDs go
LAMP_DIR = 8.745                                        # the direction lamps, from the step lamps
LAMP_ROWS = [round(LAMP_Y + LAMP_PITCH * i, 2) for i in range(6)]
_first = len(PARTS)
for axis, y in zip("XYZABC", LAMP_ROWS):                # (the lamps of a colour one after another: their numbers run on)
    LED("green", "%s_STEP_A" % axis, "GND", G, (LAMP_X, y, 0), LED0805_BARE)
EXTRA_X = round(LAMP_X - 7.0, 3)                        # enable and charge pump: left of the last two rows
LED("green", "LAMP_EN_A", "GND", "Enable", (EXTRA_X, LAMP_ROWS[4], 180), LED0805_BARE)
LED("green", "CP_A", "GND", "Spindle speed", (EXTRA_X, LAMP_ROWS[5], 180), LED0805_BARE)
for axis, y in zip("XYZABC", LAMP_ROWS):
    LED("yellow", "%s_DIR_A" % axis, "GND", G, (round(LAMP_X + LAMP_DIR, 3), y, 180), LED0805_BARE)
for axis, y in zip("XYZABC", LAMP_ROWS):
    R("470R", "%s_STEP_A" % axis, "%s_STEP" % axis, G, (round(LAMP_X + 2.7, 3), y, 0), R0402)
for axis, y in zip("XYZABC", LAMP_ROWS):
    R("1k", "%s_DIR" % axis, "%s_DIR_A" % axis, G, (round(LAMP_X + LAMP_DIR - 2.7, 3), y, 0), R0402)
R("1k", "LAMP_EN", "LAMP_EN_A", "Enable", (round(EXTRA_X - 3.23, 3), LAMP_ROWS[4], 0))
R("1k", "CP_O", "CP_A", "Spindle speed", (round(EXTRA_X - 3.23, 3), LAMP_ROWS[5], 0))
LAMP_PARTS = [p["ref"] for p in PARTS[_first:]]
LEGENDS.append((LAMP_PARTS, (JUMPERS[0] + 28.0, JUMPERS[1] - 11.5)))

G = "Mechanical"
for i, (x, y) in enumerate([(4.5, 4.5), (BOARD_W - 4.5, 4.5), (4.5, BOARD_H - 4.5), (BOARD_W - 4.5, BOARD_H - 4.5)]):
    P("H%d" % (i + 1), "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", {}, G, (x, y, 0))

# ---------------------------------------------------------------------------
# JLCPCB's part number ("LCSC") for every surface-mounted part, for having the
# boards assembled there.  A part of its basic library wherever it has one (no
# loading fee); where it has none, the extended part with plenty in stock.
# Every one was in stock on 2026-12-01: gen/jlc_stock.py asks again.  The
# through-hole parts have none: sockets, plugs, relays, jumpers and the big
# capacitor are fitted by hand.
# ---------------------------------------------------------------------------
LCSC = {                                                # (value, footprint): number
    ("100R", R0603): "C22775",
    ("470R", R0402): "C25117",
    ("1k", R0402): "C11702",
    ("1k", R0603): "C21190",
    ("2k2", R0603): "C4190",
    ("4k7", R0603): "C23162",
    ("10k", R0603): "C25804",
    ("100k", R0603): "C25803",
    ("4k7", R0805): "C17673",
    ("4k7", R1206): "C17936",
    ("100R x4", "Resistor_SMD:R_Array_Convex_4x0603"): "C25506",       # extended: 4D03WGJ0101T5E
    ("10n", C0603): "C57112",
    ("100n", C0603): "C14663",                          # 50 V X7R, so the same part for "100n 50V"
    ("100n 50V", C0603): "C14663",
    ("4u7", C0603): "C19666",                           # 16 V
    ("10u", C1206): "C13585",                           # 50 V, the same part as "10u 50V"
    ("10u 50V", C1206): "C13585",
    ("22u 10V", C1206): "C12891",                       # 25 V
    ("SS34", "Diode_SMD:D_SMA"): "C8678",
    ("1N4148WS", "Diode_SMD:D_SOD-323"): "C2128",
    ("BAT54S", SOT23): "C19726",                        # extended: BAT54SLT1G
    ("SMBJ28CA", "Diode_SMD:D_SMB"): "C115825",         # extended
    ("green", LED0805): "C2297",
    ("green", LED0805_BARE): "C2297",
    ("yellow", LED0805): "C2296",
    ("yellow", LED0805_BARE): "C2296",
    ("red", LED0805): "C84256",
    ("1.1A 33V", "Fuse:Fuse_1812_4532Metric"): "C70119",                # extended: mSMD110-33V
    ("6.8uH 2.7A", "Inductor_SMD:L_Sunlord_SWPA5040S"): "C36411",       # extended: SWPA5040S6R8MT
    ("LTV-817S", "Package_DIP:SMDIP-4_W9.53mm"): "C109227",             # LTV-817S-TA1-C
    ("AO3400A", SOT23): "C20917",
    ("AP63205WU", "Package_TO_SOT_SMD:TSOT-23-6"): "C2071056",          # extended: AP63205WU-7
    ("74AHCT541", SOIC20W): "C2682058",                 # extended: SN74AHCT541DWR
    ("74AHCT125", SOIC14): "C155176",                   # extended: SN74AHCT125DR
    ("74LVC14", SOIC14): "C133541",                     # extended: SN74LVC14ADR
    ("LM358", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm"): "C7950",          # LM358DR2G
}
for _p in PARTS:                                        # a field of the symbol and of the footprint, and a column of the parts list
    if (_p["value"], _p["fp"]) in LCSC:
        _p["fields"]["LCSC"] = LCSC[(_p["value"], _p["fp"])]
assert set(LCSC) <= {(_p["value"], _p["fp"]) for _p in PARTS}, sorted(set(LCSC) - {(_p["value"], _p["fp"]) for _p in PARTS})

# Four layers of copper.  The tracks are on the two outside ones; the two inside are 0 V planes
# with nothing else on them, and 0 V is poured round the tracks on both outsides as well.  Every
# via and every through-hole pin of 0 V reaches the planes, so 0 V does not depend on what the
# tracks leave of the outside layers.  (As a two-layer board the back was the 0 V plane and
# carried tracks too, and the tracks to the lamps cut it into pieces.)
LAYERS = 4

# The front of the board under the relays and their terminals: no copper pour there.  Corners as
# drawn in KiCad, by hand.  The two planes inside keep out of the same area (its outline squared
# up); the 0 V pour of the back stays, as it was.
RELAY_NO_POUR = [(146.0, 14.2), (181.8, 13.8), (181.6, 68.4), (143.4, 68.0), (143.2, 14.2), (146.2, 14.2)]

# Supply nets that need telling KiCad's rule check they are driven
POWER_FLAGS = ["GND", "VIN", "+5V", "+3V3"]

# Net classes: (name, track width, clearance, via diameter, via drill, [net patterns])
NETCLASSES = [
    ("Default", 0.25, 0.2, 0.6, 0.3, []),
    ("Power", 0.5, 0.2, 0.8, 0.4, ["+5V", "+3V3", "VIN", "VIN_IN", "VIN_F", "5V_ESP", "GND", "RLY?_K", "REG_SW"]),
    ("Relay", 1.2, 1.0, 1.2, 0.6, ["RLY?_COM", "RLY?_NO", "RLY?_NC"]),
]

# Terminal names for the silkscreen: connector reference -> text for each pin
TERMINALS = {
    "J1": ["+12-24V", "0V"],
    "J2": ["STEP", "DIR", "EN", "0V"], "J3": ["STEP", "DIR", "EN", "0V"],
    "J4": ["STEP", "DIR", "EN", "0V"], "J5": ["STEP", "DIR", "EN", "0V"],
    "J13": ["STEP", "DIR", "EN", "0V"], "J14": ["STEP", "DIR", "EN", "0V"],
    "J6": ["+V", "0V", "X", "Y", "Z", "A"],
    "J7": ["+V", "0V", "IN1", "ESTOP", "PROBE", "0V"],
    "J8": ["5V", "0V", "A", "B", "Z", "0V"],
    "J9": ["NO1", "COM1", "NC1"], "J10": ["NO2", "COM2", "NC2"], "J11": ["NO3", "COM3", "NC3"],
    "J12": ["0-10V", "0V", "PWM", "CP", "5V", "0V"],
}
