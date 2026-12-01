# Tiggy DevKitC carrier (revision A)

A carrier board for an **ESP32-S3-DevKitC-1** running the Tiggy firmware (environment `esp32s3-devkitc`, octal-memory modules such as N16R8), for either of the firmware's terminal layouts: **six axes**, or **four axes** with three relays, a charge pump and a spindle encoder. Four jumpers choose. A ribbon header takes a control box that was made for a PC's parallel port. KiCad 10 project, four layers, 182 x 95 mm.

![The board, component side](tiggy-devkitc-carrier-top.png)

> **Status: not yet built.** The schematic passes KiCad's electrical rule check and the routed board its design rule check (no violations, nothing unconnected, board and schematic in agreement), but no board has been made or powered. Check it against your own parts before ordering - above all the Ethernet module's pin order (below) and the relays.

## What is on it

| | |
|---|---|
| Controller | ESP32-S3-DevKitC-1 on two 22-pin sockets. A second row of holes takes the 25.4 mm wide boards sold under the same name. |
| Supply | 12 to 24 V DC (no more than 28 V: above that the surge diode begins to conduct), fused (resettable) and protected against reverse connection. A step-down regulator (Diodes AP63205: up to 32 V in, 2 A out) makes 5 V; the DevKitC is fed through a diode, so its USB port never supplies the relays and the two supplies cannot fight. |
| Drives | Six plugs - X, Y, Z, A, B, C - each with STEP, DIR, EN and 0 V: 5 V push-pull outputs (74AHCT541 / 74AHCT125), a buffer of its own for every signal of every drive. B and C work with the jumpers set for six axes. |
| Jumpers | Four, side by side in the middle of the board: the B and C drives, or the relays and the charge pump ([below](#six-axes-or-four)). |
| Inputs | Seven opto-isolated inputs with an LED each: limit/home X, Y, Z, A, auxiliary input 1, E-stop, probe. A switch or an NPN sensor between the terminal and 0 V operates the input; the supply voltage is brought out for sensors. |
| Spindle sensor | Its own six-way plug: 5 V, 0 V, A, B, Z. Encoder with or without index, or a single sensor on Z. 5 V pull-ups (open-collector sensors connect directly), Schmitt triggers, good for the 250 000 lines a second the firmware reads. Without a sensor the three are auxiliary inputs 2 to 4. With six axes, A and B are the limit/home inputs of the B and C axes. |
| Outputs | Three relays (Omron G5LE-1, 5 V coil) on auxiliary outputs 1 to 3, each switched by a MOSFET so the coil gets its full 5 V; changeover contacts on three-way plugs, an LED each. With the jumpers set for four axes. |
| Spindle speed | The spindle PWM as 0 to 10 V for a frequency converter (needs 12 V or more at the supply terminal), and as a 5 V PWM signal. The charge pump output (four axes) is on the same plug. |
| Lamps | Fourteen LEDs together beside the jumpers: step (green) and direction (yellow) of each of the six drives, drive enable, charge pump. With the lamp on each input, on each relay and on the 5 V supply, everything the board does can be seen on it ([below](#the-lamps)). |
| Parallel port | A 26-way ribbon header in the order of a PC's printer port, for a control box that was made for one: step and direction of X, Y, Z and A, enable, charge pump, spindle PWM and relay 1's signal out; emergency stop, probe and three home switches in ([below](#parallel-port)). |
| Ethernet | Socket for a **USR-ES1** W5500 module (the "W5500 Lite", WIZ820io pin order), wired as firmware 1.2 has it: chip select on GPIO 47, the interrupt output not connected. |

Plugs are Phoenix MC 1,5/..-G-3,81 (signals) and MSTBA 2,5/..-G-5,08 (supply, relays), or the many compatible "15EDG" parts.

The regulator's coil (L1) is a shielded 6.8 µH part 5 x 5 mm in size, with a saturation current of 2.7 A or more: the data sheet's rule of 35 % above the load, taken for the regulator's full 2 A (the board itself draws about one). Changjiang's FNR5040S6R8MT and Sunlord's SWPA5040S6R8MT share the pads; distributors list them at 3.4 A and 2.9 A - check the figure for the one you buy. The capacitors round the regulator are X5R or X7R; the two at its input are rated 50 V. The values are those of the AP63205's data sheet, except that its table has 4.7 µH for the coil and allows 2.2 to 10 µH.

## Six axes or four

The DevKitC has not the pins for six drives and for relays and an encoder as well, so the firmware has two terminal layouts, and six of the pins have a different job in each:

| DevKitC pin | Six axes | Four axes |
|---|---|---|
| GPIO 40 | B step | Relay 3 |
| GPIO 11 | B direction | Relay 1 |
| GPIO 39 | C step | Charge pump |
| GPIO 12 | C direction | Relay 2 |
| GPIO 16 | B limit/home (terminal A of the spindle sensor plug) | Encoder A, or auxiliary input 3 |
| GPIO 17 | C limit/home (terminal B of the spindle sensor plug) | Encoder B, or auxiliary input 4 |

The first four go through the jumper block (JP2 to JP5). Put **all four links towards `6 AXES`, or all four towards `4 AXES + RELAYS`**, and set the controller's terminal layout to the same: in the Mach3 plugin on the Terminals tab, otherwise with the protocol tester (`tools/protocol_test_gui.py`). The spindle sensor is chosen in the same place. A new controller is set for six axes.

Whichever side is not chosen is held off by pull-down resistors: with six axes the relays stay released and the charge pump terminal stays low; with four the B and C plugs are quiet.

If the links and the firmware do not agree nothing is damaged, but outputs do the wrong thing: links for six axes with the firmware on four puts the charge pump's square wave on the C drive's step input, and links for four with the firmware on six operates the relays whenever B or C moves. So set both before connecting anything to the B and C plugs or to the relays.

With six axes there is no charge pump, no relay and no encoder - the firmware has no pins left for them. A single sensor giving one pulse per turn still works, on terminal Z of the spindle sensor plug. The limit switches of B and C go on that plug's A and B terminals: a switch or an NPN sensor to 0 V, as on the other inputs, but these two are not opto-isolated.

## Parallel port

For a machine whose control box has a 25-way parallel-port connector: the box and its cable stay, and the controller takes the place of the PC's port. The header (J15, on the bottom edge) is wired as a PC motherboard's own printer-port header, so the lead sold for a PC, a 26-way ribbon with a 25-way D socket on a bracket, fits it, and the box's cable goes into that. The triangle on the board marks pin 1, the ribbon's marked edge.

Nothing is crossed in such a lead: the row of the header that starts at the triangle is the D connector's pins 1 to 13 in order, and the other row is its pins 14 to 25. The pin of the D connector at each place of the header, seen from above with the board's edge at the bottom:

```
 14  15  16  17  18  19  20  21  22  23  24  25   -
  1   2   3   4   5   6   7   8   9  10  11  12  13
  ^ triangle                                (board edge)
```

A ribbon header's own pin numbers go across its two rows, 1 facing 2, where a D connector's go along them: so the header's pin 2 is D connector pin 14, and its pin 3 is D connector pin 2. The schematic shows both, the header's own number on each pin and the D connector's (D1 to D25) beside it; the table below goes by the D connector. The last place of the second row (the header's pin 26) is not connected: a PC's own header has no pin there and some leads have that hole blocked, so for such a lead pull pin 26 out of the header before it is soldered in.

| D connector pin | | D connector pin | |
|---|---|---|---|
| 1 | Spindle speed (PWM, 5 V) | 10 | Emergency stop (in) |
| 2, 3 | X step, direction | 11 | Probe (in) |
| 4, 5 | Y step, direction | 12 | Home X (in) |
| 6, 7 | Z step, direction | 13 | Home Y (in) |
| 8, 9 | A step, direction | 15 | Home Z (in) |
| 14 | Drive enable | 18 to 25 | 0 V |
| 16 | Relay 1's signal | | |
| 17 | Charge pump | | |

- **The outputs** are 5 V push-pull, as a PC's port, each through 100 ohm of its own. Most are the board's own outputs: step and direction come from the buffer that feeds the X, Y, Z and A plugs, enable from a spare gate of the enable buffer, and the charge pump from the output that feeds its terminal. Relay 1's signal and the spindle's PWM have gates of their own - the PWM so that whatever is on pin 1 cannot draw current from the output the 0-10 V signal is made from. An axis is meant to be driven from its plug or through the ribbon, one or the other.
- **The inputs** have 4.7 k to 5 V each, as a PC's port has, so a switch to 0 V, an open-collector output or a 5 V logic output works them. Each goes through a Schmitt trigger and a transistor to the ESP32 pin of the board's own input of the same name; the screw terminals for those inputs stay in use, and either one operates the input. These five are not opto-isolated - a parallel port never was.
- **Which way up a signal is** - a switch that opens or closes, an enable that is high or low - is set in the control software, signal by signal (in Mach3: Ports and Pins, the *Active Low* column).
- **Charge pump (17) and relay 1's signal (16)** are there with the jumpers and the firmware set for **four axes**; with six those two pins stay low. A is an axis of its own: for a gantry with two motors on Y, make A a slave of Y in the control software.
- The inputs are **not wired across the screw terminals** of the opto-isolated inputs, although they work the same pins: a terminal stands at the 12-24 V supply through its lamp, and that would go into the 5 V logic of the box.

## Which pin does what

| DevKitC pin | Function | | DevKitC pin | Function |
|---|---|---|---|---|
| GPIO 1 / 3 | X step / direction | | GPIO 5, 6, 7, 15 | Limit/home X, Y, Z, A |
| GPIO 2 / 4 | Y step / direction | | GPIO 18 | Auxiliary input 1 |
| GPIO 42 / 38 | Z step / direction | | GPIO 13 | E-stop |
| GPIO 41 / 10 | A step / direction | | GPIO 14 | Probe |
| GPIO 40 / 11 | B step / direction, or relays 3 and 1 | | GPIO 16, 17 | Encoder A, B (or auxiliary inputs 3, 4), or limit/home B, C |
| GPIO 39 / 12 | C step / direction, or charge pump and relay 2 | | GPIO 21 | Index / single sensor (or auxiliary input 2) |
| GPIO 8 | Drive enable | | GPIO 9 | Spindle PWM |
| GPIO 45, 46, 0, 47 | Ethernet MOSI, MISO, clock, chip select | | | |

These are the firmware's own maps (`firmware/main/pin_config.h`, `pin_layout.c`) for its two terminal layouts, so no pin numbers have to be entered: only the layout is chosen.

## Four layers

The tracks are on the two outside layers, where they can be seen and moved. The two inside are 0 V planes with nothing else on them, and 0 V is poured round the tracks on both outsides as well; every via and every through-hole pin of 0 V reaches the planes. As a two-layer board the back had to be the 0 V plane and carry tracks as well, and when the lamps were added their tracks cut that plane into pieces.

No copper of any layer lies under the DevKitC's aerial. Under the relays and their terminals the front is kept clear of the 0 V pour and the two planes inside keep out as well; the pour of the back is there, as it was on two layers.

## The lamps

Beside the jumpers, a row for each axis - X, Y, Z, A, B, C - with its **STEP** lamp on the left and its **DIR** lamp on the right, and to the left of the last two rows **EN** (drive enable) and **CP** (charge pump).

- **DIR** is lit while the direction output is high, **EN** while the enable output is high.
- **CP** is lit while the charge pump signal is running (four axes; with six that pin is the C drive's step).
- **STEP** glows with the speed of the axis. A step pulse lasts a few microseconds (3 as the firmware is set), so the lamp is lit for a small part of the time: bright in a rapid move, faint at a cutting feed, not to be seen at a crawl. It shows that steps are leaving the board; it does not count them.

Every lamp is on the 5 V output of a buffer, none on a pin of the ESP32. The enable lamp has the enable buffer's eighth gate to itself; the others take 2 to 5 mA from the output they show. The twelve resistors in the rows are 0402, the only ones on the board: the rows are too close together for 0603.

## Four things done on purpose

- **Every drive's enable has a buffer of its own.** The firmware has one enable pin for all the drives, but a drive's enable input takes some 10 mA, and six of them are more than one logic output is rated for.
- **The Ethernet module is off the bus while the ESP32 is in reset.** Its chip select comes from GPIO 47 and has a pull-up, so the module is not selected until the firmware selects it. A selected module drives its data output onto GPIO 46, and GPIO 46 is one of the pins the ESP32 reads as a boot option: held high there it can stop the board entering download mode through the UART port. The module's reset follows the ESP32's; its interrupt output is not connected (the firmware asks the chip instead).
- **GPIO 0 has a pull-up** (4.7 k). It is the Ethernet clock, and the DevKitC has no pull-up of its own on it - only the one inside the chip - while it must be high at reset.
- **The outputs to the drives are held low while the ESP32 is in reset** (10 k on every buffer input), so no stray steps at power-on.

## Limits of this revision

- Relay contacts are laid out for **low voltage only** (tracks 1.2 mm, 1 mm clearance). Switch mains with an external relay or contactor.
- The spindle sensor inputs need a **74LVC14** (U4). A 74HC14 fits the footprint but is not 5 V tolerant on a 3.3 V supply.
- With six axes the limit/home inputs of B and C are the spindle sensor's inputs: protected like them (24 V on a terminal does no harm), but not opto-isolated.
- A short on the 5 V sensor supply resets the board (the regulator limits the current); there is no separate fuse for it.
- The parallel port's inputs and outputs are 5 V logic referred to the board's 0 V, with no isolation: the control box and this board share their 0 V through the ribbon.
- With USB alone the ESP32 runs, but the drive outputs, relays and inputs need the 12-24 V supply.

## Having it assembled by JLCPCB

Every surface-mounted part carries JLCPCB's part number in a field named `LCSC`, on its symbol in the schematic and on its footprint on the board, and the parts list ([`tiggy-devkitc-carrier-bom.csv`](tiggy-devkitc-carrier-bom.csv)) has it as a column. The numbers are kept in one table, `LCSC` in [`gen/design.py`](gen/design.py), and the build stops if a surface-mounted part has none.

There are 32 part numbers for the 174 surface-mounted parts. JLCPCB's basic library is used wherever it has the part, which is 23 of them. The other nine it has only as extended parts, with a loading fee each: the regulator (AP63205WU-7), the three kinds of logic IC (74AHCT541, 74AHCT125, 74LVC14), the BAT54S, the surge diode, the fuse, the coil and the 4 x 100 ohm resistor array. Every one was in stock on 1 December 2026.

```
python gen/jlc_stock.py --boards 10
```

asks JLCPCB again: what it has of each, whether it is still a basic part, and it ends with an error if one is short for that many boards.

The through-hole parts have no number and are meant to be fitted by hand: the two module sockets, the plugs, the relays, the jumpers, the ribbon header and the 100 uF capacitor.

Order the board itself as four layers, 1.6 mm. Nothing on it depends on the spacing of the layers, so JLCPCB's standard stack-up will do.

## How the project is made

Everything is generated from [`gen/design.py`](gen/design.py), which holds the circuit (every part, every net) and where each part sits:

```
python gen/build.py --tracklayer path/to/Tracklayer
```

writes the project's own library (the two module sockets), the schematic, runs KiCad's electrical rule check, exports the netlist and compares it with `design.py`, places the parts on the board from that netlist, routes it with [Tracklayer](https://github.com/MichaelGaylor/Tracklayer), fills the 0 V copper of the four layers, adds the vias through it that `design.py` asks for beside the regulator, joins with a via any patch of the 0 V pour of an outside layer that the tracks have cut off from the rest, and runs KiCad's design rule check with the schematic compared against the board. The build ends with an error if any of the checks finds a fault. Reports are written to `build/`. It needs KiCad 10 (`kicad-cli` and the Python that comes with it; where KiCad is not in `C:\Program Files\KiCad\10.0`, set `KICAD_BIN` and `KICAD_SHARE` to its `bin` and `share/kicad` directories) and takes a little over an hour, nearly all of it routing. `--keep-routing` reuses the last routing when no pad has moved and nothing is connected differently. `--tracks-from-board` takes the tracks of the board as it stands in the project instead: use it after moving tracks by hand in KiCad, or where there is no `build/`. It also carries a board on when `design.py` has gained parts: every track that is there stays where it is, and only the new connections are routed, which takes a few minutes. The board here has been through that - its tracks were tidied by hand in KiCad after the router, and the lamps were added afterwards without one of those tracks moving.

The router can leave a net unconnected; the build then names it and ends at the design rule check. [`gen/reroute.py`](gen/reroute.py) puts that right without the hour: it takes the tracks of the nets it is given off the routed board and routes them again, the ones named first before the others, with the rest of the board left as it was. The board here was finished that way. Routed from nothing (Tracklayer as it stood in November 2026), it came out with C_DIR unconnected at U6, the pin fenced in by its neighbours' tracks, and

```
python gen/reroute.py --tracklayer path/to/Tracklayer --first C_DIR DIR_C --then C_EN B_DIR A_STEP C_STEP
python gen/build.py --keep-routing
```

routed those six again in under two minutes.

The schematic has a page for each function - controller, supply, drives, the B and C drives with the jumpers, drive enable, lamps, inputs, spindle sensor, relays, spindle speed, Ethernet, the parallel port and its inputs - each drawn as a circuit, with wires. A name in a pointed box is a signal that goes to another page; the page it goes to is written beside it. Where each part is drawn is in [`gen/gen_sch.py`](gen/gen_sch.py); what it is connected to stays in `design.py`, and the build fails if the drawing and `design.py` ever disagree about a single pin. Hand edits to a `.kicad_sch` or to the `.kicad_pcb` are lost at the next build - all but tracks, which `--tracks-from-board` carries over: change the files in `gen/`, or stop using the generator and carry on in KiCad. (The wording of the silkscreen and the area under the relays that is kept clear of copper on the front were first done by hand in KiCad and are in `gen/` now.)

The assembly drawing ([`tiggy-devkitc-carrier-assembly.pdf`](tiggy-devkitc-carrier-assembly.pdf)) is two pages off the board: the part outlines and the silkscreen with every reference, then the same with every value. [`gen/annotate.py`](gen/annotate.py) writes each one inside its part's outline where that is big enough and beside it where it is not, clear of the other parts, the other labels, the holes and the silkscreen. Where parts stand too close together for that (round the regulator, the lamps, and the parallel port's inputs), their values are in a list on the second page. The references are on layer `Eco1.User` of the board and the values on `Eco2.User`. The parts list is [`tiggy-devkitc-carrier-bom.csv`](tiggy-devkitc-carrier-bom.csv).

Dimensions used for the sockets: Espressif's drawing of the ESP32-S3-DevKitC-1 v1.1 (25.40 x 62.74 mm, rows 22.86 mm apart, last pin 8.00 mm from the USB end) and USR IOT's data sheet of the USR-ES1 (two rows of six pins 20.32 mm apart; left row seen from above with the socket away from you: GND, GND, MOSI, SCLK, SCS, INT; right row: GND, 3.3 V, 3.3 V, NC, RST, MISO). The module sold as "W5500 Lite" (HanRun HR961160C socket) is the same: its seller's dimension drawing gives the same 23 x 25 mm board, the same rows 20.32 mm apart and the same two rows of names, and photographs of it show the row marked G, G, MO, SCK, CS, INT on that same side.
