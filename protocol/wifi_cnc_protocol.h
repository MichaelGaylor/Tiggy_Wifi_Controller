/*
 * WiFi CNC Controller - Shared Protocol Definition
 *
 * This header defines the complete communication protocol between the host
 * (Mach3 plugin or future LinuxCNC HAL) and the ESP32 motion controller.
 *
 * Written in C99 for portability across:
 *   - ESP-IDF (xtensa-gcc / riscv-gcc)
 *   - MSVC (Mach3 plugin, Win32)
 *   - GCC/Linux (future LinuxCNC HAL)
 *
 * All structures are packed to ensure identical layout across compilers.
 * All multi-byte fields are little-endian (native for both ESP32 and x86).
 *
 * Revision history
 *   1.0  Initial protocol.
 *   1.1  Status report extended (I/O state, spindle encoder, I/O module).
 *   1.2  Reliable motion over UDP.  Everything added in 1.2 is optional and
 *        wire-compatible: a device advertises WCNC_CAP_STREAM_V2, and a host
 *        opts in per packet.  Hosts written for 1.0/1.1 keep working.
 *          - Timed segments (WCNC_SEG_FLAG_TIMED): steps are played back
 *            evenly over exactly duration_us.  This is what a host that has
 *            already planned its trajectory (Mach3, LinuxCNC) needs.
 *          - Sequenced streams (WCNC_MOTION_FLAG_SEQUENCED): segments carry
 *            consecutive segment_id values, the device accepts them strictly
 *            in order and reports the next id it expects, so a lost or
 *            duplicated datagram can never lose or repeat motion.
 *          - Stream flush with a stream id, so stale packets from an
 *            aborted run are ignored.
 *          - Host watchdog: a host that sets WCNC_IO_FLAG_WATCHDOG must keep
 *            sending IO_CONTROL packets; if they stop, the device stops
 *            motion and switches its outputs off.
 *          - Jog deadman, ramped jog, self-contained home command,
 *            discovery request/response.
 *          - Spindle-synchronised segments (WCNC_SEG_FLAG_SPINDLE_SYNC), for
 *            screw cutting on a lathe: a device with a spindle sensor
 *            advertises WCNC_CAP_SPINDLE_SYNC and plays such segments by the
 *            angle the spindle has turned through instead of by the clock.
 *   1.3  Laser power carried by the motion (WCNC_IO_FLAG_LASER): each timed
 *        segment says what the laser is to give while it is played, so the
 *        beam comes on with the move and never before it, and is off the
 *        moment nothing is moving.  Optional and wire-compatible like the
 *        rest: a host asks for it in its IO_CONTROL packets, and may do so
 *        when the device's firmware is 1.3.0 or newer.
 *        Firmware 1.3.1: a jog may name axes that go with it
 *        (wcnc_jog_packet_t.with_mask) - a slave with its master - so that
 *        they start, run and stop as one, in step.  A host uses it when the
 *        device's firmware is 1.3.1 or newer; older firmware jogs the one
 *        axis only.
 *   1.4  A galvo scan head in place of the X and Y motors
 *        (WCNC_CFG_GALVO_MODE): the device tells the head's two mirrors
 *        where to stand, over XY2-100 on the terminals of X and Y, and X and
 *        Y are otherwise moved as before.  WCNC_STATUS_GALVO in the status
 *        report says that it is doing so: a host that treats X and Y as
 *        mirrors goes by that flag, and one that knows nothing of it works
 *        as it did.
 */

#ifndef WIFI_CNC_PROTOCOL_H
#define WIFI_CNC_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/* ===================================================================
 * Protocol Constants
 * =================================================================== */

#define WCNC_MAGIC              0x574D4333  /* "WMC3" in little-endian */
#define WCNC_PROTOCOL_VERSION   1

#define WCNC_MAX_AXES           6
#define WCNC_MAX_SEGMENTS_PER_PACKET  8

/* Network ports */
#define WCNC_UDP_MOTION_PORT    58427   /* PC -> ESP32: motion segments */
#define WCNC_UDP_STATUS_PORT    58428   /* ESP32 -> PC: status reports */
#define WCNC_TCP_CONTROL_PORT   58429   /* Bidirectional: config, handshake */

/* Device name max length */
#define WCNC_DEVICE_NAME_LEN    32
#define WCNC_CONFIG_VALUE_LEN   64
#define WCNC_SSID_MAX_LEN       32
#define WCNC_PASSWORD_MAX_LEN   64

/* Version packing: major(8).minor(8).patch(16) */
#define WCNC_MAKE_VERSION(maj, min, pat) \
    (((uint32_t)(maj) << 24) | ((uint32_t)(min) << 16) | ((uint32_t)(pat)))

#define WCNC_FIRMWARE_VERSION   WCNC_MAKE_VERSION(1, 4, 0)

/* ===================================================================
 * Packet Types
 * =================================================================== */

typedef enum {
    /* PC -> ESP32 (UDP motion channel) */
    WCNC_PKT_MOTION_SEGMENT    = 0x01,
    WCNC_PKT_JOG_COMMAND       = 0x02,
    WCNC_PKT_JOG_STOP          = 0x03,
    WCNC_PKT_ESTOP             = 0x04,
    WCNC_PKT_FEED_HOLD         = 0x05,
    WCNC_PKT_FEED_RESUME       = 0x06,
    WCNC_PKT_RESET             = 0x07,   /* Leave E-stop / alarm.  While speed-described segments
                                            (hosts older than 1.2) are playing: slow to a stop and
                                            drop them - such a host has no WCNC_PKT_STREAM_FLUSH. */
    WCNC_PKT_HOME_COMMAND      = 0x08,
    WCNC_PKT_IO_CONTROL        = 0x09,   /* Real-time output control (UDP) */
    WCNC_PKT_STREAM_FLUSH      = 0x0A,   /* v1.2: stop, discard queued motion, start a new stream */
    WCNC_PKT_DISCOVER          = 0x0B,   /* v1.2: who is there? (may be broadcast) */

    /* ESP32 -> PC (UDP status channel) */
    WCNC_PKT_STATUS_REPORT     = 0x20,
    WCNC_PKT_ALARM             = 0x21,
    WCNC_PKT_HOME_COMPLETE     = 0x22,
    WCNC_PKT_PROBE_RESULT      = 0x23,
    WCNC_PKT_ACK               = 0x24,
    WCNC_PKT_DISCOVER_RESP     = 0x25,   /* v1.2: reply to WCNC_PKT_DISCOVER */

    /* Bidirectional (TCP control channel) */
    WCNC_PKT_HANDSHAKE_REQ     = 0x40,
    WCNC_PKT_HANDSHAKE_RESP    = 0x41,
    WCNC_PKT_CONFIG_GET        = 0x42,
    WCNC_PKT_CONFIG_SET        = 0x43,
    WCNC_PKT_CONFIG_RESP       = 0x44,
    WCNC_PKT_CONFIG_SAVE       = 0x45,
    WCNC_PKT_FIRMWARE_INFO     = 0x46,
    WCNC_PKT_PING              = 0x50,
    WCNC_PKT_PONG              = 0x51,
} wcnc_packet_type_t;

/* ===================================================================
 * Machine States
 * =================================================================== */

typedef enum {
    WCNC_STATE_IDLE             = 0,
    WCNC_STATE_RUN              = 1,
    WCNC_STATE_HOLD             = 2,
    WCNC_STATE_JOG              = 3,
    WCNC_STATE_HOMING           = 4,
    WCNC_STATE_PROBING          = 5,
    WCNC_STATE_ALARM            = 6,
    WCNC_STATE_ESTOP            = 7,
    WCNC_STATE_DISCONNECTED     = 8,
} wcnc_machine_state_t;

/* ===================================================================
 * Alarm Codes
 * =================================================================== */

typedef enum {
    WCNC_ALARM_NONE             = 0,
    WCNC_ALARM_LIMIT_X          = 1,
    WCNC_ALARM_LIMIT_Y          = 2,
    WCNC_ALARM_LIMIT_Z          = 3,
    WCNC_ALARM_LIMIT_A          = 4,
    WCNC_ALARM_LIMIT_B          = 5,
    WCNC_ALARM_LIMIT_C          = 6,
    WCNC_ALARM_PROBE_FAIL       = 10,
    WCNC_ALARM_BUFFER_UNDERRUN  = 11,
    WCNC_ALARM_ESTOP_ACTIVE     = 20,
    WCNC_ALARM_WATCHDOG         = 30,
    WCNC_ALARM_HOST_LOST        = 31,   /* v1.2: host watchdog expired while active */
    WCNC_ALARM_HOME_FAIL        = 40,   /* v1.2: homing switch not found or did not release */
} wcnc_alarm_code_t;

/* ===================================================================
 * Motion Segment Flags
 * =================================================================== */

#define WCNC_SEG_FLAG_RAPID         0x01   /* G0 rapid move */
#define WCNC_SEG_FLAG_LAST          0x02   /* Last segment of a G-code block */
#define WCNC_SEG_FLAG_PROBE         0x04   /* Probe move: stop on contact */
#define WCNC_SEG_FLAG_EXACT_STOP    0x08   /* Decelerate to zero at end */
#define WCNC_SEG_FLAG_TIMED         0x10   /* v1.2: constant rate. Emit steps[] evenly over
                                              exactly duration_us; entry/exit_speed_sqr and
                                              acceleration are ignored. A timed segment with
                                              no steps is a dwell of duration_us. */
#define WCNC_SEG_FLAG_SUBSTEP       0x20   /* v1.2, with TIMED: steps[] are in units of
                                              1/WCNC_SUBSTEP_SCALE of a step. The device keeps
                                              the fraction of a step left over on each axis and
                                              carries it into the next segment, so a host can
                                              describe any velocity exactly and the pulses stay
                                              evenly spaced across segment boundaries. An axis
                                              steps each time its accumulated position passes a
                                              whole step; the accumulator starts half-way
                                              (WCNC_SUBSTEP_SCALE / 2) on a new stream. */
#define WCNC_SEG_FLAG_SPINDLE_SYNC  0x40   /* v1.2, with TIMED, devices with
                                              WCNC_CAP_SPINDLE_SYNC: play the segment in step
                                              with the spindle.  The host plans the move for a
                                              spindle speed of its choosing (the reference) and
                                              puts that speed, in 1/1000 rpm, in 'acceleration'.
                                              The device then advances through the segment by
                                              the angle the spindle really turns: one revolution
                                              plays 60 s / reference speed of the segment, so
                                              the axes keep their place on the work whatever
                                              the spindle's speed does, and stand still if it
                                              stops.  Consecutive segments with this flag and
                                              the same reference form one run, with no slip
                                              between them.  A run is played in step with the
                                              spindle or not at all: if a stop breaks into it,
                                              the queue runs dry in it or the axes cannot keep
                                              up, the device stops and drops the rest of the
                                              stream (WCNC_STREAM_SYNC_LOST).  Only the tail of
                                              a run - the end of the stream, flagged
                                              WCNC_SEG_FLAG_LAST, arriving a moment late - is
                                              still finished, by the clock.  So a host keeps a
                                              run supplied, and ends it either with more
                                              segments or with WCNC_SEG_FLAG_LAST. */
#define WCNC_SEG_FLAG_INDEX_START   0x80   /* v1.2, with SPINDLE_SYNC: this segment begins a
                                              new run, and the run begins as the spindle next
                                              passes its index position.  Every run started
                                              this way puts the axes at the same place for the
                                              same angle of the spindle, which is what makes
                                              successive passes of a thread line up.  Without
                                              this flag a run begins at once, wherever the
                                              spindle happens to be. */
#define WCNC_SUBSTEP_SCALE          256
#define WCNC_SYNC_MIN_MILLI_RPM     4000   /* lowest reference speed a device accepts (4 rpm) */

/* ===================================================================
 * Motion Packet Flags (wcnc_motion_packet_t.flags, v1.2)
 * =================================================================== */

#define WCNC_MOTION_FLAG_SEQUENCED  0x01   /* Segments carry consecutive segment_id values.
                                              The device accepts a segment only when its id
                                              equals the id it expects next (reported in the
                                              status report) and its packet's stream_id is
                                              the active stream. Anything else is ignored,
                                              and the host re-sends from the expected id. */

/* Stream flush modes (wcnc_stream_flush_packet_t.mode) */
#define WCNC_FLUSH_DECELERATE       0      /* Ramp to a stop, then discard the queue */
#define WCNC_FLUSH_IMMEDIATE        1      /* Stop at once, then discard the queue */

/* IO control flags (wcnc_io_control_packet_t.flags, v1.2) */
#define WCNC_IO_FLAG_WATCHDOG        0x01  /* Host promises to keep sending IO_CONTROL (at
                                              least every WCNC_HOST_WATCHDOG_MS / 4). If
                                              packets from this host stop for
                                              WCNC_HOST_WATCHDOG_MS the device stops motion
                                              and clears its outputs. */
#define WCNC_IO_FLAG_REPLY_TO_SOURCE 0x02  /* Send status reports to the UDP source port of
                                              this packet instead of WCNC_UDP_STATUS_PORT
                                              (lets a host behind NAT receive status). */
#define WCNC_IO_FLAG_CHARGE_PUMP     0x04  /* With WATCHDOG: run the charge pump output while
                                              set. (Without WATCHDOG the charge pump follows
                                              WCNC_CFG_CHARGE_PUMP_FREQ as in protocol 1.1.) */
#define WCNC_IO_FLAG_LIMIT_OVERRIDE  0x08  /* Do not raise a limit alarm while set, so the
                                              operator can jog an axis off its switch. */
#define WCNC_IO_FLAG_LASER           0x10  /* v1.3: the spindle output drives a laser.  While
                                              set and spindle_state is not 0, the output is a
                                              PWM signal (at WCNC_CFG_SPINDLE_PWM_FREQ) whose
                                              duty is what the segment being played asks for
                                              (wcnc_motion_segment_t.entry_speed_sqr), changed
                                              at the moment that segment begins.  It falls with
                                              the playback rate while motion is being slowed
                                              (feed hold, a starved queue) and is nothing when
                                              nothing is being played, during a jog, homing, a
                                              move played by the spindle, and in any fault.
                                              spindle_rpm is not used.  Without the flag the
                                              output is the spindle's, as before. */

#define WCNC_LASER_FULL             65535u /* laser power of a segment: the whole of the output */

#define WCNC_HOST_WATCHDOG_MS       1000

/* Jog flags (wcnc_jog_packet_t.flags, v1.2) */
#define WCNC_JOG_FLAG_DEADMAN       0x01   /* Host repeats this packet while the jog should
                                              continue; the axis ramps to a stop if it is not
                                              refreshed within WCNC_JOG_DEADMAN_MS. */
#define WCNC_JOG_FLAG_AGAINST       0x02   /* Firmware 1.3.1: the axes of with_mask run the other
                                              way from the axis itself (the two motors of a
                                              differential, turned against each other) */
#define WCNC_JOG_DEADMAN_MS         500

/* Home command flags (wcnc_home_ex_packet_t.flags, v1.2) */
#define WCNC_HOME_FLAG_PARAMS       0x01   /* dir_mask and the rate/pulloff fields are valid
                                              and override the stored homing configuration */

/* ===================================================================
 * Status Flags
 * =================================================================== */

#define WCNC_STATUS_WIFI_CONNECTED  0x01
#define WCNC_STATUS_HOST_CONNECTED  0x02
#define WCNC_STATUS_MOTION_ACTIVE   0x04
#define WCNC_STATUS_HOMING_ACTIVE   0x08
#define WCNC_STATUS_GALVO           0x10   /* v1.4: the galvo output is running (WCNC_CFG_GALVO_MODE):
                                              X and Y are the mirrors of a scan head */

/* Stream flags (wcnc_status_report_t.stream_flags, v1.2) */
#define WCNC_STREAM_PROBE_TRIPPED   0x01   /* A probe segment of the active stream hit the
                                              probe; position_steps is the contact position */
#define WCNC_STREAM_UNDERRUN        0x02   /* Queue ran dry while a sequenced stream was moving */
#define WCNC_STREAM_FLUSHING        0x04   /* Decelerating before a flush completes */
#define WCNC_STREAM_WAIT_INDEX      0x08   /* Holding a WCNC_SEG_FLAG_INDEX_START segment until
                                              the spindle passes its index position */
#define WCNC_STREAM_SPINDLE_SYNC    0x10   /* Playing in step with the spindle */
#define WCNC_STREAM_SYNC_LOST       0x20   /* A run played in step with the spindle was broken
                                              into (feed hold or flush in the middle of it, the
                                              queue ran dry, the axes fell behind the spindle).
                                              The device has stopped and dropped what was left
                                              of the stream, as after WCNC_STREAM_PROBE_TRIPPED;
                                              position_steps is where it stopped.  Set until
                                              the next flush. */

/* ===================================================================
 * Capability Flags (reported in handshake)
 * =================================================================== */

#define WCNC_CAP_CHARGE_PUMP       0x01
#define WCNC_CAP_MISC_OUTPUTS      0x02
#define WCNC_CAP_MISC_INPUTS       0x04
#define WCNC_CAP_SPINDLE_PWM       0x08
#define WCNC_CAP_SPINDLE_ENCODER   0x10   /* Has spindle encoder (PCNT-based) */
#define WCNC_CAP_IO_MODULE         0x20   /* Running in I/O expansion module mode */
#define WCNC_CAP_STREAM_V2         0x40   /* v1.2: timed segments, sequenced streams, stream
                                             flush, host watchdog, ramped jog, discovery */
#define WCNC_CAP_SPINDLE_SYNC      0x80   /* v1.2: plays WCNC_SEG_FLAG_SPINDLE_SYNC segments
                                             (has a working spindle sensor that tells where in
                                             the revolution the spindle is: an encoder, or a
                                             single sensor giving one pulse per revolution) */

/* ===================================================================
 * Configuration Keys
 * =================================================================== */

typedef enum {
    /* Per-axis steps/mm (float) - base + axis index */
    WCNC_CFG_STEPS_PER_MM_X    = 0x0001,
    WCNC_CFG_STEPS_PER_MM_Y    = 0x0002,
    WCNC_CFG_STEPS_PER_MM_Z    = 0x0003,
    WCNC_CFG_STEPS_PER_MM_A    = 0x0004,
    WCNC_CFG_STEPS_PER_MM_B    = 0x0005,
    WCNC_CFG_STEPS_PER_MM_C    = 0x0006,

    /* Per-axis max rate in steps/sec (uint32) */
    WCNC_CFG_MAX_RATE_X         = 0x0010,
    WCNC_CFG_MAX_RATE_Y         = 0x0011,
    WCNC_CFG_MAX_RATE_Z         = 0x0012,
    WCNC_CFG_MAX_RATE_A         = 0x0013,
    WCNC_CFG_MAX_RATE_B         = 0x0014,
    WCNC_CFG_MAX_RATE_C         = 0x0015,

    /* Per-axis acceleration in steps/sec^2 (uint32) */
    WCNC_CFG_ACCEL_X            = 0x0020,
    WCNC_CFG_ACCEL_Y            = 0x0021,
    WCNC_CFG_ACCEL_Z            = 0x0022,
    WCNC_CFG_ACCEL_A            = 0x0023,
    WCNC_CFG_ACCEL_B            = 0x0024,
    WCNC_CFG_ACCEL_C            = 0x0025,

    /* Timing parameters */
    WCNC_CFG_STEP_PULSE_US      = 0x0100,  /* uint16: step pulse width */
    WCNC_CFG_DIR_SETUP_US       = 0x0101,  /* uint16: dir setup time before step */
    WCNC_CFG_STEP_IDLE_DELAY_MS = 0x0102,  /* uint16: disable steppers after idle */
    WCNC_CFG_STATUS_INTERVAL_MS = 0x0103,  /* uint16: status report interval */

    /* WiFi (string) */
    WCNC_CFG_WIFI_SSID          = 0x0200,
    WCNC_CFG_WIFI_PASSWORD      = 0x0201,
    WCNC_CFG_IP_MODE            = 0x0210,  /* uint8: 0=DHCP, 1=static */
    WCNC_CFG_STATIC_IP          = 0x0211,  /* uint32: IPv4 address */
    WCNC_CFG_STATIC_GATEWAY     = 0x0212,  /* uint32: gateway address */
    WCNC_CFG_STATIC_NETMASK     = 0x0213,  /* uint32: subnet mask */

    /* Inversion bitmasks (uint8, bit per axis) */
    WCNC_CFG_INVERT_STEP        = 0x0300,
    WCNC_CFG_INVERT_DIR         = 0x0301,
    WCNC_CFG_INVERT_ENABLE      = 0x0302,
    WCNC_CFG_INVERT_LIMIT       = 0x0310,
    WCNC_CFG_INVERT_HOME        = 0x0311,  /* uint8: home switch inversion bitmask */
    WCNC_CFG_INVERT_ESTOP       = 0x0312,  /* uint8: 0=active low, 1=active high */
    WCNC_CFG_INVERT_PROBE       = 0x0313,  /* uint8: 0=active low, 1=active high */
    WCNC_CFG_LIMIT_ENABLE_MASK  = 0x0314,  /* uint8 (v1.2): limit inputs that raise an alarm when
                                              active during motion (bit per input, default 0x3F).
                                              Clear a bit for an input used only for homing. */
    WCNC_CFG_INPUT_DEBOUNCE_MS  = 0x0315,  /* uint16 (v1.2): time in ms a switch, probe, E-stop or
                                              auxiliary input must hold a new level before it is
                                              reported (1..100, default 5).  The probe latch and
                                              the homing switch stop act on the first edge. */


    /* Homing */
    WCNC_CFG_HOMING_DIR_MASK    = 0x0320,  /* uint8: 1=positive direction */
    WCNC_CFG_HOMING_SEEK_RATE   = 0x0321,  /* uint32: steps/sec */
    WCNC_CFG_HOMING_FEED_RATE   = 0x0322,  /* uint32: steps/sec (slow) */
    WCNC_CFG_HOMING_PULLOFF     = 0x0323,  /* uint32: pulloff in steps */

    /* Output control */
    WCNC_CFG_CHARGE_PUMP_FREQ   = 0x0400,  /* uint16: Hz, 0=disabled */
    WCNC_CFG_SPINDLE_PWM_FREQ   = 0x0430,  /* uint16: Hz */
    WCNC_CFG_SPINDLE_MAX_RPM    = 0x0431,  /* uint32: max RPM at 100% duty */
    WCNC_CFG_SPINDLE_PWM_ENABLE = 0x0432,  /* uint8 (v1.2): 0=spindle pin is on/off, 1=PWM speed */
    WCNC_CFG_SPINDLE_MIN_DUTY   = 0x0433,  /* uint8 (v1.2): minimum PWM duty in percent when running */

    /* Pin assignments (uint8 = GPIO number, requires reboot to take effect) */
    WCNC_CFG_PIN_STEP_X         = 0x0500,
    WCNC_CFG_PIN_STEP_Y         = 0x0501,
    WCNC_CFG_PIN_STEP_Z         = 0x0502,
    WCNC_CFG_PIN_STEP_A         = 0x0503,
    WCNC_CFG_PIN_STEP_B         = 0x0504,
    WCNC_CFG_PIN_STEP_C         = 0x0505,
    WCNC_CFG_PIN_DIR_X          = 0x0506,
    WCNC_CFG_PIN_DIR_Y          = 0x0507,
    WCNC_CFG_PIN_DIR_Z          = 0x0508,
    WCNC_CFG_PIN_DIR_A          = 0x0509,
    WCNC_CFG_PIN_DIR_B          = 0x050A,
    WCNC_CFG_PIN_DIR_C          = 0x050B,
    WCNC_CFG_PIN_ENABLE         = 0x050C,
    WCNC_CFG_PIN_LIMIT_X        = 0x050D,
    WCNC_CFG_PIN_LIMIT_Y        = 0x050E,
    WCNC_CFG_PIN_LIMIT_Z        = 0x050F,
    WCNC_CFG_PIN_LIMIT_A        = 0x0510,
    WCNC_CFG_PIN_LIMIT_B        = 0x0511,
    WCNC_CFG_PIN_LIMIT_C        = 0x0512,
    WCNC_CFG_PIN_PROBE          = 0x0513,
    WCNC_CFG_PIN_ESTOP          = 0x0514,
    WCNC_CFG_PIN_SPINDLE        = 0x0515,
    WCNC_CFG_PIN_LED            = 0x0516,
    WCNC_CFG_PIN_CHARGE_PUMP    = 0x0517,
    WCNC_CFG_PIN_MISC_OUT0      = 0x0518,
    WCNC_CFG_PIN_MISC_OUT1      = 0x0519,
    WCNC_CFG_PIN_MISC_OUT2      = 0x051A,  /* v1.2: 0xFF = output not fitted */
    WCNC_CFG_PIN_MISC_OUT3      = 0x051B,
    WCNC_CFG_PIN_MISC_OUT4      = 0x051C,

    /* Spindle encoder */
    WCNC_CFG_PIN_ENCODER_A      = 0x0520,  /* uint8: GPIO for quadrature channel A */
    WCNC_CFG_PIN_ENCODER_B      = 0x0521,  /* uint8: GPIO for quadrature channel B */
    WCNC_CFG_PIN_ENCODER_INDEX  = 0x0522,  /* uint8: GPIO for index pulse (0xFF=none) */
    WCNC_CFG_ENCODER_PPR        = 0x0523,  /* uint16: pulses per revolution (per channel) */
    WCNC_CFG_ENCODER_MODE       = 0x0524,  /* uint8: 0=quadrature encoder on A and B, with an
                                              index pulse if its pin is set; 1=single sensor on
                                              the index pin, giving PPR pulses per revolution
                                              (1 for screw cutting: with more, only the speed
                                              is measured); 2=quadrature encoder without index
                                              pulse (v1.2) */
    WCNC_CFG_ENCODER_FILTER_NS  = 0x0525,  /* uint16: PCNT glitch filter (ns) */

    /* Misc input pin assignments */
    WCNC_CFG_PIN_MISC_IN0       = 0x0530,
    WCNC_CFG_PIN_MISC_IN1       = 0x0531,
    WCNC_CFG_PIN_MISC_IN2       = 0x0532,
    WCNC_CFG_PIN_MISC_IN3       = 0x0533,

    /* Device mode */
    WCNC_CFG_DEVICE_MODE        = 0x0600,  /* uint8: 0=motion controller, 1=I/O module */
    WCNC_CFG_MACHINE_LAYOUT     = 0x0601,  /* uint8 (v1.2): what the terminals are used for,
                                              0=six axes, 1=four axes (X, Y, Z, A): the B and C
                                              terminals become the spindle sensor's inputs,
                                              auxiliary inputs, a charge pump and auxiliary
                                              outputs.  A sensor terminal the sensor does not
                                              need is an auxiliary input.  It decides the pin of
                                              every function that has not been given one with
                                              WCNC_CFG_PIN_*; takes effect after a restart. */
    WCNC_CFG_GALVO_MODE         = 0x0602,  /* uint8 (v1.4): 0=X and Y drive motors, 1=X and Y are
                                              the two mirrors of a galvo scan head, told where to
                                              stand over XY2-100.  The four terminals of X and Y
                                              then carry its signals - X step: CLOCK, X direction:
                                              SYNC, Y step: CHANNEL X, Y direction: CHANNEL Y - to
                                              be made differential by a line driver (AM26C31) on
                                              the way to the scan head.  X and Y are moved exactly
                                              as before, by segments and by jogging, but position 0
                                              is the middle of the field, they have no switches and
                                              nothing to home (they always count as homed, and a
                                              home command leaves them out), and past an end of
                                              the field a mirror waits at the end.  The direction
                                              inversion of X and Y (WCNC_CFG_INVERT_DIR) turns a
                                              mirror the other way; their step inversion means
                                              nothing.  ESP32-S3 boards only; takes effect after a
                                              restart, and WCNC_STATUS_GALVO says that it has. */
    WCNC_CFG_GALVO_COUNTS       = 0x0603,  /* uint8 (v1.4): how many of the scan head's 65536
                                              positions one step of X or Y is, 1..64 (anything
                                              else is taken as 16).  More gives more speed - a
                                              mirror can be given no more steps a second than a
                                              motor - and a coarser grid for the ends of moves;
                                              between them the mirror is led position by
                                              position whatever this is.  Takes effect after a
                                              restart. */
    WCNC_CFG_GALVO_CHECK        = 0x0604,  /* uint32 (v1.4), not a setting.  Written (any value,
                                              with nothing moving): the device reads its galvo
                                              signals back from its own pins and sees that they
                                              are XY2-100.  For a board on the bench with no scan
                                              head connected: it takes half a second, in which the
                                              positions sent are a test pattern and the clock runs
                                              two hundred times too slow.  Read: how the last one
                                              went - bits 31..24: 0 none made, 1 good, 2 the galvo
                                              output is not on, 4 nothing on the clock pin, 5 a
                                              signal changed as the clock fell, 6 a word wrong, 7
                                              the positions not those sent, 8 the words not made
                                              anew, 9 clock or word rate wrong at speed, 10 not
                                              made because the machine was moving (3: a fault in
                                              the firmware); bits 23..12: words read back good;
                                              bits 11..0: the clock counted on its pin at its real
                                              speed, in kHz (2000), 0 if it could not be counted. */
    WCNC_CFG_GALVO_LATE         = 0x0605,  /* uint32 (v1.4), read only: how many times since it
                                              started the galvo output made its words late - so
                                              late that some went out a second time unchanged, or
                                              all but did (the mirrors then stand still for up to
                                              a third of a millisecond, and catch up).  It should
                                              stay 0. */

    /* I/O module configuration */
    WCNC_CFG_IO_PIN_COUNT       = 0x0610,  /* uint8: number of I/O channels */
    WCNC_CFG_IO_DIR_MASK        = 0x0611,  /* uint16: 1=output, 0=input per channel */
    WCNC_CFG_IO_PULLUP_MASK     = 0x0612,  /* uint16: 1=enable pullup per channel */
    WCNC_CFG_IO_INVERT_MASK     = 0x0613,  /* uint16: 1=invert per channel */
    /* I/O module pin GPIO assignments: 0x0620..0x062F (up to 16 channels) */
    WCNC_CFG_IO_PIN_BASE        = 0x0620,  /* uint8: GPIO for I/O channel 0 */

    /* Ethernet (W5500 SPI) pin configuration */
    WCNC_CFG_PIN_ETH_MOSI       = 0x0700,  /* uint8: SPI MOSI GPIO */
    WCNC_CFG_PIN_ETH_MISO       = 0x0701,  /* uint8: SPI MISO GPIO */
    WCNC_CFG_PIN_ETH_SCLK       = 0x0702,  /* uint8: SPI clock GPIO */
    WCNC_CFG_PIN_ETH_CS         = 0x0703,  /* uint8: chip select GPIO.  (The module's interrupt output is
                                            * not used: the chip is asked instead.) */
    WCNC_CFG_PIN_ETH_INT        = WCNC_CFG_PIN_ETH_CS,     /* the name this key had while that pin was the interrupt */
    WCNC_CFG_PIN_ETH_SPI_HOST   = 0x0704,  /* uint8: SPI host (2=SPI2, 3=SPI3) */
} wcnc_config_key_t;

/* Configuration value types */
typedef enum {
    WCNC_VAL_UINT8   = 0,
    WCNC_VAL_UINT16  = 1,
    WCNC_VAL_UINT32  = 2,
    WCNC_VAL_INT32   = 3,
    WCNC_VAL_FLOAT   = 4,
    WCNC_VAL_STRING  = 5,
} wcnc_value_type_t;

/* ===================================================================
 * Packed Structures - All protocol packets
 * =================================================================== */

#ifdef _MSC_VER
  #pragma pack(push, 1)
  #define WCNC_PACKED
#else
  #define WCNC_PACKED __attribute__((packed))
#endif

/* --- Packet Header (all packets start with this) --- */

typedef struct WCNC_PACKED {
    uint32_t magic;             /* WCNC_MAGIC */
    uint8_t  version;           /* WCNC_PROTOCOL_VERSION */
    uint8_t  packet_type;       /* wcnc_packet_type_t */
    uint16_t payload_length;    /* Bytes after header */
    uint32_t sequence;          /* Monotonically increasing per channel */
    uint32_t timestamp_us;      /* Microseconds since connection/boot */
    uint16_t checksum;          /* CRC-16/CCITT (header+payload, this field=0 during calc) */
} wcnc_header_t;

/* --- Motion Segment --- */

typedef struct WCNC_PACKED {
    int32_t  steps[WCNC_MAX_AXES];  /* Step count per axis (signed = direction) */
    uint32_t duration_us;            /* Timed segment: its exact duration in microseconds.
                                        Otherwise, if not 0: the time the move would take
                                        at its cruise speed (it is not played faster). */
    uint32_t entry_speed_sqr;        /* Entry speed^2 * 1000 (steps/sec)^2.  Timed segment
                                        from a host that sets WCNC_IO_FLAG_LASER (v1.3): the
                                        laser's power while this segment is played, 0 (off)
                                        to WCNC_LASER_FULL */
    uint32_t exit_speed_sqr;         /* Exit speed^2 * 1000 */
    uint32_t acceleration;           /* steps/sec^2 * 100.  Spindle-synchronised segment:
                                        the spindle speed it was planned for, rpm * 1000 */
    uint16_t segment_id;             /* For tracking / debugging */
    uint8_t  flags;                  /* WCNC_SEG_FLAG_* */
    uint8_t  reserved;
} wcnc_motion_segment_t;

/* Motion packet: header + array of segments */
typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  segment_count;          /* 1..WCNC_MAX_SEGMENTS_PER_PACKET */
    uint8_t  flags;                  /* WCNC_MOTION_FLAG_* (v1.2; 0 from older hosts) */
    uint8_t  stream_id;              /* Stream these segments belong to (v1.2, sequenced only) */
    uint8_t  reserved;
    wcnc_motion_segment_t segments[WCNC_MAX_SEGMENTS_PER_PACKET];
} wcnc_motion_packet_t;

/* --- Status Report --- */

typedef struct WCNC_PACKED {
    int32_t  position_steps[WCNC_MAX_AXES];
    uint16_t buffer_available;       /* Free slots in the motion queue in use: of timed segments,
                                        or - while a host older than 1.2 (or G-code mode) is
                                        feeding them - of speed-described segments, which is
                                        what such a host paces itself by */
    uint16_t buffer_total;           /* Capacity of that queue */
    uint8_t  state;                  /* wcnc_machine_state_t */
    uint8_t  alarm_code;             /* wcnc_alarm_code_t */
    uint8_t  limit_switches;         /* Bitmask: bit 0=X, bit 5=C */
    uint8_t  probe_state;            /* 0=open, 1=triggered */
    uint8_t  homing_state;           /* Bitmask of axes currently homing */
    uint8_t  home_switches;          /* Bitmask: bit 0=X home .. bit 5=C home (home inversion applied) */
    uint8_t  estop_input;            /* Physical E-Stop pin state: 0=clear, 1=active */
    uint8_t  flags;                  /* WCNC_STATUS_* flags */
    uint16_t current_segment_id;
    uint32_t uptime_ms;
    int32_t  feed_rate;              /* Current feed rate in steps/sec */
    /* --- Extended fields (v1.1, 4 bytes) --- */
    uint8_t  misc_outputs;           /* Bitmask of current misc output states */
    uint8_t  misc_inputs;            /* Bitmask of misc inputs: bit set = input pulled low
                                        (a switch to ground is closed) */
    uint8_t  spindle_state;          /* 0=off, 1=CW, 2=CCW */
    uint8_t  coolant_state;          /* bit 0=flood, bit 1=mist */
    /* --- Spindle encoder (v1.1, 8 bytes) --- */
    uint16_t spindle_rpm;            /* Current RPM (0-65535) */
    uint16_t spindle_position;       /* Angular position: 0-65535 = 0-360 degrees */
    uint32_t spindle_index_count;    /* Cumulative index pulse count since boot */
    /* --- I/O module (v1.1, 4 bytes) --- */
    uint16_t io_inputs;              /* I/O module: level of each input channel, bit set =
                                        pin high (after the module's own invert mask) */
    uint16_t io_outputs;             /* Digital output states (up to 16 channels) */
    /* --- Reliable motion stream (v1.2, 8 bytes) --- */
    uint16_t next_segment_id;        /* segment_id the device will accept next */
    uint8_t  stream_id;              /* Active motion stream */
    uint8_t  stream_flags;           /* WCNC_STREAM_* */
    uint8_t  homed_mask;             /* Axes whose last homing cycle succeeded */
    uint8_t  jog_mask;               /* Axes currently jogging (including ramp-down) */
    uint16_t queued_ms;              /* Motion time still queued, in ms (saturates at 65535) */
} wcnc_status_report_t;

/* Size of the status report as sent by protocol 1.1 devices. Hosts must accept
 * any report at least this long and treat missing trailing fields as zero. */
#define WCNC_STATUS_REPORT_V11_SIZE  62

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    wcnc_status_report_t report;
} wcnc_status_packet_t;

/* --- Jog Command --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  axis;                   /* 0=X .. 5=C */
    int8_t   direction;              /* -1 or +1 */
    uint8_t  flags;                  /* WCNC_JOG_FLAG_* (v1.2) */
    uint8_t  with_mask;              /* Firmware 1.3.1: bitmask of other axes that jog with this
                                        one from the same instant, step for step (a slave with
                                        its master; WCNC_JOG_FLAG_AGAINST: the other way round).
                                        Together they go no faster than the slowest of them may
                                        and ramp at the least of their accelerations.  Stopping
                                        the axis stops them; one that is later jogged by a packet
                                        of its own has left the others.  0: the axis alone. */
    uint32_t speed;                  /* Steps per second */
} wcnc_jog_packet_t;

/* --- Jog Stop --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  axis;                   /* 0=X .. 5=C, or 0xFF = all axes */
    uint8_t  reserved[3];
} wcnc_jog_stop_packet_t;

/* --- Home Command --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  axis_mask;              /* Bitmask of axes to home */
    uint8_t  reserved[3];
} wcnc_home_packet_t;

/* Self-contained home command (v1.2). The first payload bytes line up with
 * wcnc_home_packet_t, so a 1.1 device simply homes axis_mask with its stored
 * configuration. All axes in axis_mask are homed together (use it for a
 * master axis and its slave); home unrelated axes with separate commands. */
typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  axis_mask;              /* Bitmask of axes to home together */
    uint8_t  dir_mask;               /* Bit set = search in the positive direction */
    uint8_t  flags;                  /* WCNC_HOME_FLAG_* */
    uint8_t  reserved;
    uint32_t seek_rate[WCNC_MAX_AXES];   /* Fast search rate, steps/sec */
    uint32_t latch_rate[WCNC_MAX_AXES];  /* Slow re-approach rate, steps/sec */
    uint32_t pulloff[WCNC_MAX_AXES];     /* Back-off distance from the switch, steps */
    uint8_t  switch_input[WCNC_MAX_AXES];/* Limit/home input (0..5) that homes each axis.
                                            WCNC_HOME_NO_SWITCH: the axis has no switch of its
                                            own and copies the lowest-numbered axis in
                                            axis_mask that has one. */
    uint8_t  reserved2[2];
} wcnc_home_ex_packet_t;

#define WCNC_HOME_NO_SWITCH  0xFF

/* --- IO Control (PC -> ESP32, UDP) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  misc_outputs;           /* Bitmask: bit 0..4 misc output states */
    uint8_t  spindle_state;          /* 0=off, 1=CW, 2=CCW */
    uint16_t spindle_rpm;            /* Target RPM (0..max_rpm) */
    uint8_t  coolant_state;          /* bit 0=flood, bit 1=mist */
    uint8_t  flags;                  /* WCNC_IO_FLAG_* (v1.2) */
    uint16_t io_outputs;             /* I/O module mode: output states, bit per channel (v1.2).
                                        Zero from older hosts, which drive channels 0-7
                                        through misc_outputs. */
} wcnc_io_control_packet_t;

/* --- Stream Flush (PC -> ESP32, UDP, v1.2) ---
 * Stops any motion from the current stream, discards everything queued and
 * makes stream_id the active stream with next_segment_id = 0. A flush whose
 * stream_id is already active is ignored, so the host may repeat it until
 * the status report shows the new stream_id. */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  stream_id;              /* New stream id (must differ from the active one) */
    uint8_t  mode;                   /* WCNC_FLUSH_* */
    uint8_t  reserved[2];
} wcnc_stream_flush_packet_t;

/* --- Discovery (UDP, v1.2) ---
 * WCNC_PKT_DISCOVER is a header-only packet sent to WCNC_UDP_MOTION_PORT,
 * usually as a broadcast. The device answers the sender's address and source
 * port and does not change which host it is working for. */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint32_t firmware_version;
    uint8_t  capabilities;           /* WCNC_CAP_* */
    uint8_t  device_mode;            /* 0=motion controller, 1=I/O module */
    uint8_t  host_connected;         /* 1 if a host currently owns the device */
    uint8_t  num_axes;
    uint8_t  mac[6];                 /* Station MAC address */
    uint8_t  reserved[2];
    char     device_name[WCNC_DEVICE_NAME_LEN];
} wcnc_discover_resp_t;

/* --- Home Complete --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint8_t  axis_mask;              /* Bitmask of axes that completed homing */
    uint8_t  success;                /* 1=success, 0=failed */
    uint8_t  reserved[2];
} wcnc_home_complete_packet_t;

/* --- Probe Result --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    int32_t  position_steps[WCNC_MAX_AXES]; /* Position at probe contact */
    uint8_t  success;                /* 1=contact made, 0=no contact */
    uint8_t  reserved[3];
} wcnc_probe_result_packet_t;

/* --- ACK (for critical commands) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint32_t acked_sequence;         /* Sequence number being acknowledged */
    uint8_t  acked_type;             /* Packet type being acknowledged */
    uint8_t  reserved[3];
} wcnc_ack_packet_t;

/* --- E-Stop (minimal packet for fastest processing) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    /* No payload - header alone triggers E-Stop */
} wcnc_estop_packet_t;

/* --- Feed Hold / Resume / Reset (header-only packets) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
} wcnc_control_packet_t;

/* --- Handshake Request (PC -> ESP32, TCP) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint32_t host_version;           /* Host software version */
    char     host_name[WCNC_DEVICE_NAME_LEN]; /* Host identifier */
} wcnc_handshake_req_t;

/* --- Handshake Response (ESP32 -> PC, TCP) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint32_t firmware_version;
    uint8_t  num_axes;
    uint8_t  capabilities;           /* WCNC_CAP_* flags */
    uint16_t buffer_capacity;        /* Segment ring buffer size */
    uint32_t max_step_rate;          /* Max aggregate steps/sec */
    char     device_name[WCNC_DEVICE_NAME_LEN];
    /* --- v1.1 extension --- */
    uint8_t  device_mode;            /* 0=motion controller, 1=I/O module */
    uint8_t  encoder_ppr_hi;         /* Encoder PPR high byte */
    uint8_t  encoder_ppr_lo;         /* Encoder PPR low byte */
    uint8_t  io_channel_count;       /* Number of I/O channels (I/O module mode) */
} wcnc_handshake_resp_t;

/* --- Config Get/Set (TCP) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint16_t key;                    /* wcnc_config_key_t */
    uint16_t value_type;             /* wcnc_value_type_t */
    uint8_t  value[WCNC_CONFIG_VALUE_LEN];
} wcnc_config_packet_t;

/* --- Ping / Pong (TCP keepalive) --- */

typedef struct WCNC_PACKED {
    wcnc_header_t header;
    uint32_t ping_id;                /* Echoed back in pong */
} wcnc_ping_packet_t;

#ifdef _MSC_VER
  #pragma pack(pop)
#endif

/* ===================================================================
 * CRC-16/CCITT Calculation
 * =================================================================== */

static inline uint16_t wcnc_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    size_t i;
    for (i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        int j;
        for (j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc = crc << 1;
        }
    }
    return crc;
}

/* Compute checksum for a complete packet.
 * The checksum field in the header must be 0 during computation. */
static inline uint16_t wcnc_compute_checksum(const void *packet, size_t total_len)
{
    return wcnc_crc16((const uint8_t *)packet, total_len);
}

/* Validate a received packet's checksum.
 * Returns 1 if valid, 0 if invalid. */
static inline int wcnc_validate_packet(const void *packet, size_t total_len)
{
    if (total_len < sizeof(wcnc_header_t)) return 0;

    const wcnc_header_t *hdr = (const wcnc_header_t *)packet;
    if (hdr->magic != WCNC_MAGIC) return 0;
    if (hdr->version != WCNC_PROTOCOL_VERSION) return 0;

    /* Save and zero checksum field for computation */
    uint16_t received_crc = hdr->checksum;
    uint8_t *buf = (uint8_t *)packet;
    size_t crc_offset = offsetof(wcnc_header_t, checksum);
    uint8_t saved[2] = { buf[crc_offset], buf[crc_offset + 1] };
    buf[crc_offset] = 0;
    buf[crc_offset + 1] = 0;

    uint16_t computed_crc = wcnc_crc16(buf, total_len);

    /* Restore */
    buf[crc_offset] = saved[0];
    buf[crc_offset + 1] = saved[1];

    return (computed_crc == received_crc) ? 1 : 0;
}

/* Fill header fields and compute checksum.
 * Call this after all payload fields are set. */
static inline void wcnc_finalize_packet(void *packet, uint8_t type,
                                         uint16_t payload_len,
                                         uint32_t sequence,
                                         uint32_t timestamp_us)
{
    wcnc_header_t *hdr = (wcnc_header_t *)packet;
    hdr->magic = WCNC_MAGIC;
    hdr->version = WCNC_PROTOCOL_VERSION;
    hdr->packet_type = type;
    hdr->payload_length = payload_len;
    hdr->sequence = sequence;
    hdr->timestamp_us = timestamp_us;
    hdr->checksum = 0;
    hdr->checksum = wcnc_crc16((const uint8_t *)packet,
                                sizeof(wcnc_header_t) + payload_len);
}

#ifdef __cplusplus
}
#endif

#endif /* WIFI_CNC_PROTOCOL_H */
