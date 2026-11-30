"""
Servo setup and calibration for Momoo Mini.

1) Give each servo its ID (new servos all come as ID 1). Connect ONE servo at a time:
       python3 calibrate.py --set-id 5          (the joint table is in config.py)
2) Check all 10 answer:
       python3 calibrate.py --scan
3) Zero pose: with the robot assembled and powered, torque is switched off; hold Momoo Mini
   in its standing pose (legs like in the pictures, head straight) and press Enter.
   The positions are saved to offsets.json.
       python3 calibrate.py --zero
4) Test: moves every joint a little, one by one, and back. Check each moves the right way;
   if one goes the wrong way, flip its sign in config.JOINTS.
       python3 calibrate.py --test
"""
import argparse
import json
import time

import config
from scs_bus import SCSBus


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--set-id", type=int)
    ap.add_argument("--scan", action="store_true")
    ap.add_argument("--zero", action="store_true")
    ap.add_argument("--test", action="store_true")
    ap.add_argument("--list", action="store_true", help="print the joint -> servo ID table")
    a = ap.parse_args()
    if a.list:
        for n, (sid, d) in config.JOINTS.items():
            print(f"ID {sid:2d}  {n:18s} direction {d:+d}  range {config.JOINT_RANGE[n]}")
        return
    bus = SCSBus(config.SERVO_PORT, config.SERVO_BAUD)
    if a.set_id:
        found = [i for i in range(1, 30) if bus.ping(i)]
        if len(found) != 1:
            raise SystemExit(f"Connect exactly one servo (found {found}).")
        bus.set_id(found[0], a.set_id)
        print(f"servo {found[0]} -> ID {a.set_id}: {'OK' if bus.ping(a.set_id) else 'FAILED'}")
    if a.scan:
        for n, (sid, d) in config.JOINTS.items():
            print(f"{n:12s} ID {sid:2d}: {'OK  position ' + str(bus.read_pos(sid)) if bus.ping(sid) else 'NOT FOUND'}")
    if a.zero:
        for sid, _ in config.JOINTS.values():
            bus.torque(sid, False)
        input("Torque off. Hold Momoo Mini in its standing pose, then press Enter...")
        offs = {n: bus.read_pos(sid) for n, (sid, d) in config.JOINTS.items()}
        missing = [n for n, v in offs.items() if v is None]
        if missing:
            raise SystemExit(f"No answer from: {missing}")
        json.dump(offs, open(config.OFFSETS_FILE, "w"), indent=1)
        print("saved", config.OFFSETS_FILE, offs)
    if a.test:
        offs = json.load(open(config.OFFSETS_FILE))
        for n, (sid, d) in config.JOINTS.items():
            print(f"{n}: + direction")
            for v in (0.25, 0.0):
                bus.sync_goal({sid: offs[n] + d * v * config.TICKS_PER_RAD}, move_time_ms=400)
                time.sleep(0.6)


if __name__ == "__main__":
    main()
