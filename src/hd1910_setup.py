# SPDX-License-Identifier: GPL-3.0-or-later
"""Set up Feetech HD-1910 servos for Microban (replaces the Dynamixel Wizard steps).

Connect ONE new servo at a time (factory ID is 1, factory baud 1 Mbps), then:

    python src/hd1910_setup.py scan                       # list servos on the bus
    python src/hd1910_setup.py set-id 1 11                # change ID 1 -> 11 (left hip yaw)
    python src/hd1910_setup.py configure 11               # Microban register values
    python src/hd1910_setup.py center 11                  # move to neutral (raw 2048) before fitting the horn
    python src/hd1910_setup.py watch 11                   # torque off, print the angle while you turn it
    python src/hd1910_setup.py dump 11                    # print registers 0..70

Use --port /dev/ttyUSB0 for a USB adapter (FE-URT-1 / FE-URT-2); the default is the
Raspberry Pi UART used by the robot.
"""

from __future__ import annotations

import argparse
import math
import time

from constants import ID_TO_MOTOR, MOTOR_TO_ID, HD1910_PD_DEFAULT
import feetech_hls as hls

# Register values written by `configure` (OpenMicroDuck hardware readback, firmware 3.46).
# Address 7 is the "Second ID" on the HD-1910 (checked in Feetech FD 1.9.8.3, fw 3.46),
# not a return delay. Write the factory value back so servos configured by an older
# version of this script (which wrote 0 there) get their factory value back.
EEPROM_CONFIG = [
    (hls.ADDR_SECOND_ID, bytes([253])),
    (hls.ADDR_RESPONSE_LEVEL, b"\x00"),          # answer READ/PING only (like XL330 level 1)
    (hls.ADDR_MIN_ANGLE, hls.u16(0)),
    (hls.ADDR_MAX_ANGLE, hls.u16(4095)),
    (hls.ADDR_MAX_TEMP, bytes([70])),
    (hls.ADDR_MAX_VOLTAGE, bytes([84])),          # 8.4 V: full 2S pack
    (hls.ADDR_MIN_VOLTAGE, bytes([40])),          # 4.0 V
    (hls.ADDR_MAX_TORQUE, hls.u16(980)),
    (hls.ADDR_PROTECTION_CURRENT, hls.u16(500)),  # 3.25 A
    (hls.ADDR_MODE, bytes([4])),                  # pure position PD
]


def name_of(servo_id: int) -> str:
    return ID_TO_MOTOR.get(servo_id, "-")


def cmd_scan(bus: hls.FeetechBus, args) -> None:
    ids = range(0, 254) if args.all else sorted(set(MOTOR_TO_ID.values()) | {1})
    found = []
    for servo_id in ids:
        if bus.ping(servo_id):
            model = int.from_bytes(bus.read(servo_id, hls.ADDR_MODEL, 2), "little")
            fw = bus.read(servo_id, 0, 2)
            found.append(servo_id)
            print(f"  ID {servo_id:3d}  model 0x{model:04X}  firmware {fw[0]}.{fw[1]}  {name_of(servo_id)}")
    missing = [i for i in MOTOR_TO_ID.values() if i not in found]
    print(f"{len(found)} servo(s) found." + (f" Missing Microban IDs: {missing}" if missing else ""))


def cmd_set_id(bus: hls.FeetechBus, args) -> None:
    old, new = args.old, args.new
    if not bus.ping(old):
        raise SystemExit(f"No servo answers at ID {old}")
    if bus.ping(new):
        raise SystemExit(f"ID {new} is already used on the bus")
    bus.write(old, hls.ADDR_LOCK, b"\x00")
    time.sleep(0.01)
    bus.write(old, hls.ADDR_ID, bytes([new]))
    time.sleep(0.05)
    bus.write(new, hls.ADDR_LOCK, b"\x01")
    time.sleep(0.01)
    print(f"ID {old} -> {new} ({name_of(new)}): {'OK' if bus.ping(new) else 'FAILED'}")


def cmd_configure(bus: hls.FeetechBus, args) -> None:
    ctrl = hls.HD1910Controller(bus=bus)
    ids = list(MOTOR_TO_ID.values()) if args.ids == ["all"] else [int(i) for i in args.ids]
    for servo_id in ids:
        if not bus.ping(servo_id):
            print(f"  ID {servo_id}: no answer, skipped")
            continue
        bus.write(servo_id, hls.ADDR_LOCK, b"\x00")
        time.sleep(0.01)
        for address, data in EEPROM_CONFIG:
            bus.write(servo_id, address, data)
            time.sleep(0.01)
        bus.write(servo_id, hls.ADDR_LOCK, b"\x01")
        time.sleep(0.01)
        ctrl.sync_write_pd([servo_id], [HD1910_PD_DEFAULT[0]], [HD1910_PD_DEFAULT[1]])
        mode = bus.read(servo_id, hls.ADDR_MODE, 1)[0]
        vmax = bus.read(servo_id, hls.ADDR_MAX_VOLTAGE, 1)[0]
        print(f"  ID {servo_id} ({name_of(servo_id)}): mode {mode}, max voltage {vmax / 10:.1f} V")


def cmd_center(bus: hls.FeetechBus, args) -> None:
    ctrl = hls.HD1910Controller(bus=bus)
    ids = [int(i) for i in args.ids]
    ctrl.sync_write_torque_enable(ids, [True] * len(ids))
    ctrl.sync_write_goal_position(ids, [0.0] * len(ids))
    time.sleep(1.0)
    for servo_id, pos in zip(ids, ctrl.sync_read_present_position(ids)):
        print(f"  ID {servo_id}: {math.degrees(pos):+.1f} deg from neutral")
    print("Torque is still on: fit the horn now, then run `watch` or power off.")


def cmd_watch(bus: hls.FeetechBus, args) -> None:
    ctrl = hls.HD1910Controller(bus=bus)
    ids = [int(i) for i in args.ids]
    ctrl.sync_write_torque_enable(ids, [False] * len(ids))
    print("Torque off. Turn the horn by hand; Ctrl-C to stop.")
    print("Turn the horn COUNTER-CLOCKWISE (seen from the horn side). If raw goes DOWN,")
    print("keep HD1910_DIRECTION = -1.0 in constants.py; if raw goes UP, set it to +1.0.")
    try:
        while True:
            pos = ctrl.sync_read_present_position(ids)
            vel = ctrl.sync_read_present_velocity(ids)
            cur = ctrl.sync_read_present_current(ids)
            volt = ctrl.sync_read_present_input_voltage(ids)
            line = "  ".join(
                f"[{i}] raw {hls.HD1910Controller.rad_to_raw(p):4d} {math.degrees(p):+7.1f}deg "
                f"{v:+5.2f}rad/s {c:+.2f}A {u / 10:.1f}V"
                for i, p, v, c, u in zip(ids, pos, vel, cur, volt)
            )
            print("\r" + line, end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


def cmd_dump(bus: hls.FeetechBus, args) -> None:
    data = bus.read(args.id, 0, 71)
    for start in range(0, 71, 10):
        row = " ".join(f"{b:3d}" for b in data[start:start + 10])
        print(f"  {start:3d}: {row}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("scan"); p.add_argument("--all", action="store_true", help="ping IDs 0-253")
    p = sub.add_parser("set-id"); p.add_argument("old", type=int); p.add_argument("new", type=int)
    p = sub.add_parser("configure"); p.add_argument("ids", nargs="+", help="IDs, or 'all'")
    p = sub.add_parser("center"); p.add_argument("ids", nargs="+")
    p = sub.add_parser("watch"); p.add_argument("ids", nargs="+")
    p = sub.add_parser("dump"); p.add_argument("id", type=int)
    args = parser.parse_args()

    bus = hls.FeetechBus.open(args.port, args.baud, timeout=0.01)
    {
        "scan": cmd_scan, "set-id": cmd_set_id, "configure": cmd_configure,
        "center": cmd_center, "watch": cmd_watch, "dump": cmd_dump,
    }[args.cmd](bus, args)


if __name__ == "__main__":
    main()
