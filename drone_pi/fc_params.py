"""
Back up and apply Pixhawk (ArduPilot) parameters over the Pi's serial link. Props off, drone disarmed.

    ~/yolo/bin/python fc_params.py --port /dev/ttyAMA0,57600 backup
    ~/yolo/bin/python fc_params.py --port /dev/ttyAMA0,57600 apply hexa_real.parm --skip RNGFND,SERIAL4,EK3_RNG --reboot

apply: always saves a full backup first (~/fc_backup_<date_time>.parm), sets only parameters this firmware has
(names it doesn't know, e.g. metre vs centimetre variants, are listed and skipped), reads each one back to
confirm, and with --reboot restarts the Pixhawk so serial-port and frame changes take effect.
Restore a backup the same way: apply ~/fc_backup_....parm
"""

import argparse
import time
from pathlib import Path

from pymavlink import mavutil


def connect(port):
    dev, baud = port.split(",") if "," in port else (port, "57600")
    m = mavutil.mavlink_connection(dev, baud=int(baud), source_system=1, source_component=191)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        raise SystemExit(f"no heartbeat on {port}: check the link with check_pixhawk_link.py")
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        raise SystemExit("the drone is ARMED: disarm before changing parameters")
    return m


def read_all(m):
    m.mav.param_request_list_send(m.target_system, m.target_component)
    params, total, t_last = {}, None, time.time()
    while time.time() - t_last < 3:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if p is None:
            continue
        params[p.param_id] = p.param_value
        total, t_last = p.param_count, time.time()
        if total and len(params) >= total:
            break
    # fetch any the stream dropped, by index
    for i in range(total or 0):
        if len(params) >= total:
            break
        m.mav.param_request_read_send(m.target_system, m.target_component, b"", i)
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if p:
            params[p.param_id] = p.param_value
    if not total or len(params) < total:
        raise SystemExit(f"read only {len(params)} of {total} parameters: link too noisy, try again")
    return params


def backup(m):
    params = read_all(m)
    path = Path.home() / f"fc_backup_{time.strftime('%Y%m%d_%H%M%S')}.parm"
    path.write_text("".join(f"{k} {v:g}\n" for k, v in sorted(params.items())))
    print(f"backup: {len(params)} parameters -> {path}")
    return params


def set_param(m, name, value):
    for _ in range(3):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value),
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        t_end = time.time() + 2
        while time.time() < t_end:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if p and p.param_id == name:
                if abs(p.param_value - float(value)) < 1e-4 * max(1, abs(float(value))):
                    return True
                break
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyAMA0,921600", help="device,baud")
    ap.add_argument("action", choices=("backup", "apply"))
    ap.add_argument("file", nargs="?", help=".parm file for apply")
    ap.add_argument("--skip", default="", help="comma-separated name prefixes to leave untouched")
    ap.add_argument("--reboot", action="store_true", help="reboot the Pixhawk after applying")
    args = ap.parse_args()

    m = connect(args.port)
    current = backup(m)
    if args.action == "backup":
        return
    if not args.file:
        raise SystemExit("apply needs a .parm file")
    skip = tuple(s.strip() for s in args.skip.split(",") if s.strip())
    wanted = []
    for line in Path(args.file).read_text().splitlines():
        line = line.split("#")[0].strip()
        if line:
            name, value = line.replace(",", " ").split()[:2]
            wanted.append((name, float(value)))

    changed, same, unknown, skipped, failed = [], [], [], [], []
    for name, value in wanted:
        if name.startswith(skip):
            skipped.append(name)
        elif name not in current:
            unknown.append(name)
        elif abs(current[name] - value) < 1e-4 * max(1, abs(value)):
            same.append(name)
        elif set_param(m, name, value):
            changed.append(f"{name} {current[name]:g} -> {value:g}")
        else:
            failed.append(name)
    print(f"changed ({len(changed)}):")
    for c in changed:
        print("   ", c)
    print(f"already right: {', '.join(same) or '-'}")
    print(f"skipped on request: {', '.join(skipped) or '-'}")
    print(f"not in this firmware (ignored): {', '.join(unknown) or '-'}")
    if failed:
        raise SystemExit(f"FAILED to set: {', '.join(failed)}")
    if args.reboot:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
        print("Pixhawk rebooting (about 10 s)")


if __name__ == "__main__":
    main()
