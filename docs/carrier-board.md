# Tiggy DevKitC carrier board (revision A): connecting it

A carrier board for an **ESP32-S3-DevKitC-1** running the Tiggy firmware (environment `esp32s3-devkitc`, octal-memory modules such as N16R8), for either of the firmware's terminal layouts: **six axes**, or **four axes** with three relays, a charge pump and a spindle encoder. Four jumpers choose. A ribbon header takes a control box that was made for a PC's parallel port. The board is 182 x 95 mm.

> **Status: revision A, not yet tested.** The first boards have been ordered; none has been powered yet. This page says how the board is meant to be connected and will be corrected from the first ones built.

This page is the connection guide. The board's design files are not part of this repository.

## What is on it

| | |
|---|---|
| Controller | ESP32-S3-DevKitC-1 on two 22-pin sockets. A second row of holes takes the 25.4 mm wide boards sold under the same name. |
| Supply | 12 to 24 V DC (no more than 28 V), fused (resettable) and protected against reverse connection. The board makes its own 5 V; the DevKitC's USB port never supplies the relays, and the two supplies cannot fight. |
| Drives | Six plugs - X, Y, Z, A, B, C - each with STEP, DIR, EN and 0 V: 5 V push-pull outputs, a buffer of its own for every signal of every drive. B and C work with the jumpers set for six axes. |
| Jumpers | Four, side by side in the middle of the board: the B and C drives, or the relays and the charge pump ([below](#six-axes-or-four)). |
| Inputs | Seven opto-isolated inputs with a lamp each: limit/home X, Y, Z, A, auxiliary input 1, E-stop, probe. A switch or an NPN sensor between the terminal and 0 V operates the input; the supply voltage is brought out for sensors. |
| Spindle sensor | Its own six-way plug: 5 V, 0 V, A, B, Z. Encoder with or without index, or a single sensor on Z. 5 V pull-ups (open-collector sensors connect directly). Without a sensor the three are auxiliary inputs 2 to 4. With six axes, A and B are the limit/home inputs of the B and C axes. |
| Outputs | Three relays (5 V coil) on auxiliary outputs 1 to 3, changeover contacts on three-way plugs, a lamp each. With the jumpers set for four axes. |
| Spindle speed | The spindle PWM as 0 to 10 V for a frequency converter (needs 12 V or more at the supply terminal), and as a 5 V PWM signal. The charge pump output (four axes) is on the same plug. |
| Lamps | Fourteen together beside the jumpers: step (green) and direction (yellow) of each of the six drives, drive enable, charge pump. With the lamp on each input, on each relay and on the 5 V supply, everything the board does can be seen on it ([below](#the-lamps)). |
| Parallel port | A 26-way ribbon header in the order of a PC's printer port, for a control box that was made for one: step and direction of X, Y, Z and A, enable, charge pump, spindle PWM and relay 1's signal out; emergency stop, probe and three home switches in ([below](#parallel-port)). |
| Ethernet | Socket for a **USR-ES1** W5500 module (the "W5500 Lite", WIZ820io pin order), wired as firmware 1.2 has it: chip select on GPIO 47. |

Plugs are Phoenix MC 1,5/..-G-3,81 (signals) and MSTBA 2,5/..-G-5,08 (supply, relays), or the many compatible "15EDG" parts.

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

The first four go through the jumper block. Put **all four links towards `6 AXES`, or all four towards `4 AXES + RELAYS`**, and set the controller's terminal layout to the same: in the Mach3 plugin on the Terminals tab, otherwise with the protocol tester (`tools/protocol_test_gui.py`). The spindle sensor is chosen in the same place. A new controller is set for six axes.

Whichever side is not chosen is held off: with six axes the relays stay released and the charge pump terminal stays low; with four the B and C plugs are quiet.

If the links and the firmware do not agree nothing is damaged, but outputs do the wrong thing: links for six axes with the firmware on four puts the charge pump's square wave on the C drive's step input, and links for four with the firmware on six operates the relays whenever B or C moves. So set both before connecting anything to the B and C plugs or to the relays.

With six axes there is no charge pump, no relay and no encoder - the firmware has no pins left for them. A single sensor giving one pulse per turn still works, on terminal Z of the spindle sensor plug. The limit switches of B and C go on that plug's A and B terminals: a switch or an NPN sensor to 0 V, as on the other inputs, but these two are not opto-isolated.

## Parallel port

For a machine whose control box has a 25-way parallel-port connector: the box and its cable stay, and the controller takes the place of the PC's port. The header (on the bottom edge) is wired as a PC motherboard's own printer-port header, so the lead sold for a PC, a 26-way ribbon with a 25-way D socket on a bracket, fits it, and the box's cable goes into that. The triangle on the board marks pin 1, the ribbon's marked edge.

Nothing is crossed in such a lead: the row of the header that starts at the triangle is the D connector's pins 1 to 13 in order, and the other row is its pins 14 to 25. The pin of the D connector at each place of the header, seen from above with the board's edge at the bottom:

```
 14  15  16  17  18  19  20  21  22  23  24  25   -
  1   2   3   4   5   6   7   8   9  10  11  12  13
  ^ triangle                                (board edge)
```

The last place of the second row is not connected: a PC's own header has no pin there and some leads have that hole blocked.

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

- **The outputs** are 5 V push-pull, as a PC's port. An axis is meant to be driven from its plug or through the ribbon, one or the other.
- **The inputs** are pulled up to 5 V, as a PC's port has them, so a switch to 0 V, an open-collector output or a 5 V logic output works them. Each works the board's own input of the same name; the screw terminals for those inputs stay in use, and either one operates the input. These five are not opto-isolated - a parallel port never was.
- **Which way up a signal is** - a switch that opens or closes, an enable that is high or low - is set in the control software, signal by signal (in Mach3: Ports and Pins, the *Active Low* column).
- **Charge pump (17) and relay 1's signal (16)** are there with the jumpers and the firmware set for **four axes**; with six those two pins stay low. A is an axis of its own: for a gantry with two motors on Y, make A a slave of Y in the control software.
- Do **not wire these inputs across the screw terminals** of the opto-isolated inputs, although they work the same inputs: a terminal stands at the 12-24 V supply through its lamp, and that would go into the 5 V logic of the box.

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

## The lamps

Beside the jumpers, a row for each axis - X, Y, Z, A, B, C - with its **STEP** lamp on the left and its **DIR** lamp on the right, and to the left of the last two rows **EN** (drive enable) and **CP** (charge pump).

- **DIR** is lit while the direction output is high, **EN** while the enable output is high.
- **CP** is lit while the charge pump signal is running (four axes; with six that pin is the C drive's step).
- **STEP** glows with the speed of the axis. A step pulse lasts a few microseconds (3 as the firmware is set), so the lamp is lit for a small part of the time: bright in a rapid move, faint at a cutting feed, not to be seen at a crawl. It shows that steps are leaving the board; it does not count them.

## Limits of this revision

- Relay contacts are for **low voltage only**. Switch mains with an external relay or contactor.
- With six axes the limit/home inputs of B and C are the spindle sensor's inputs: protected like them (24 V on a terminal does no harm), but not opto-isolated.
- A short on the 5 V sensor supply resets the board; there is no separate fuse for it.
- The parallel port's inputs and outputs are 5 V logic referred to the board's 0 V, with no isolation: the control box and this board share their 0 V through the ribbon.
- With USB alone the ESP32 runs, but the drive outputs, relays and inputs need the 12-24 V supply.
- The drive outputs are held low while the ESP32 is in reset, so there are no stray steps at power-on.
