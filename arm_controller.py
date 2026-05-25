#!/usr/bin/env python3
"""
arm_controller.py — Serial USB keyboard controller for 5-DOF ESP32 robotic arm
─────────────────────────────────────────────────────────────────────────────
Each joint has a dedicated key pair (upper row = increase, lower row = decrease):

  Q/A → Base      W/S → Shoulder    E/D → Elbow
  R/F → Wrist     T/G → Gripper

Modes
  ports     List available serial ports to find your ESP32
  control   Direct per-joint keyboard control + keyframe recording
  play      Load a recorded JSON session and replay it on the arm
  show      Pretty-print a recorded JSON file

Usage examples
  python arm_controller.py ports
  python arm_controller.py control --port COM5
  python arm_controller.py control --port /dev/ttyUSB0 --step 10
  python arm_controller.py control --port COM5 --record session.json
  python arm_controller.py play session.json --port COM5
  python arm_controller.py play session.json --port COM5 --delay 0.3
  python arm_controller.py show session.json
"""

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("❌  pyserial not installed — run: pip install pyserial")

try:
    import readchar
except ImportError:
    sys.exit("❌  readchar not installed — run: pip install readchar")

# ─── Joint definitions ────────────────────────────────────────────────────────
# channel index matches the PCA9685 channel in the firmware

JOINTS = {
    "base":     {"channel": 0, "min": 0,  "max": 180, "home": 90},
    "shoulder": {"channel": 1, "min": 0,  "max": 180, "home": 90},
    "elbow":    {"channel": 2, "min": 0,  "max": 180, "home": 90},
    "wrist":    {"channel": 3, "min": 0,  "max": 180, "home": 90},
    "gripper":  {"channel": 4, "min": 32, "max": 90,  "home": 90},
}

JOINT_KEYS = list(JOINTS.keys())

# Per-joint key bindings: key → (joint_name, delta_direction)
KEY_MAP: dict[str, tuple[str, int]] = {
    "q": ("base",     +1),  "a": ("base",     -1),
    "w": ("shoulder", +1),  "s": ("shoulder", -1),
    "e": ("elbow",    +1),  "d": ("elbow",    -1),
    "r": ("wrist",    +1),  "f": ("wrist",    -1),
    "t": ("gripper",  +1),  "g": ("gripper",  -1),
}

BAUD_RATE = 115200

KEYBINDINGS = """
  ┌──────────────────────────────────────────────────────────────────────┐
  │  JOINT CONTROLS  (UPPER key = increase °,  LOWER key = decrease °)   │
  │  ─────────────────────────────────────────────────────────────────   │
  │   Q/A  Base        W/S  Shoulder     E/D  Elbow                      │
  │   R/F  Wrist       T/G  Gripper                                      │
  │                                                                      │
  │  ACTIONS                                                             │
  │  ─────────────────────────────────────────────────────────────────   │
  │   SPACE  record frame    H  all joints home    U  undo last frame    │
  │   P      print frames    ESC / CTRL-C  quit & save                   │
  └──────────────────────────────────────────────────────────────────────┘
"""

# ─── Colors ───────────────────────────────────────────────────────────────────

COLORS = {
    "reset":   "\033[0m",
    "bold":    "\033[1m",
    "green":   "\033[92m",
    "yellow":  "\033[93m",
    "cyan":    "\033[96m",
    "red":     "\033[91m",
    "magenta": "\033[95m",
    "grey":    "\033[90m",
}

def c(text, *codes):
    return "".join(COLORS[k] for k in codes) + str(text) + COLORS["reset"]


# ─── Serial arm driver ────────────────────────────────────────────────────────

class SerialArm:
    """
    Talks to the ESP32 over USB serial using newline-delimited JSON.

    Python sends:  {"joint": <channel>, "angle": <degrees>}
    ESP32 replies: {"ok": true,  "joint": <channel>, "angle": <degrees>}
                   {"ok": false, "error": "<reason>"}

    Home command:  {"home": true}
    ESP32 replies: {"ok": true, "home": true}
    """

    def __init__(self, port: str, baud: int = BAUD_RATE, dry_run: bool = False):
        self.dry_run = dry_run
        self.angles  = {j: JOINTS[j]["home"] for j in JOINTS}
        self._ser    = None

        if dry_run:
            return

        try:
            self._ser = serial.Serial(port, baud, timeout=2)
        except serial.SerialException as e:
            sys.exit(c(f"\n❌  Could not open {port}: {e}\n"
                       f"    Run `python arm_controller.py ports` to list available ports.", "red"))

        # Wait for the firmware ready signal {"ready": true}
        print(c(f"  Connecting to ESP32 on {port} @ {baud} baud ...", "grey"))
        deadline = time.time() + 8
        while time.time() < deadline:
            raw = self._ser.readline().decode(errors="ignore").strip()
            if raw:
                try:
                    msg = json.loads(raw)
                    if msg.get("ready"):
                        print(c("  ✓ ESP32 ready\n", "green"))
                        return
                except json.JSONDecodeError:
                    pass  # ignore non-JSON boot messages
        print(c("  ⚠  No ready signal received — proceeding anyway\n", "yellow"))

    def _send(self, payload: dict) -> dict:
        """Send a JSON command and return the parsed response."""
        if self.dry_run:
            return {"ok": True}

        line = json.dumps(payload) + "\n"
        self._ser.write(line.encode())
        self._ser.flush()

        raw = self._ser.readline().decode(errors="ignore").strip()
        if not raw:
            return {"ok": False, "error": "timeout — no response from ESP32"}
        try:
            return json.loads(raw)
        except json.JSONDecodeError:
            return {"ok": False, "error": f"bad JSON from ESP32: {raw!r}"}

    def set_joint(self, joint: str, angle: int) -> bool:
        """Clamp angle, update local state, send command. Returns True on success."""
        cfg   = JOINTS[joint]
        angle = clamp_joint_angle(joint, angle)
        self.angles[joint] = angle

        resp = self._send({"joint": cfg["channel"], "angle": angle})
        if not resp.get("ok"):
            print(c(f"  ⚠  {resp.get('error', 'unknown error')}", "red"))
            return False
        return True

    def go_home(self) -> bool:
        """Send home command and reset local angle state."""
        resp = self._send({"home": True})
        if resp.get("ok"):
            for j, cfg in JOINTS.items():
                self.angles[j] = cfg["home"]
            return True
        print(c(f"  ⚠  Home failed: {resp.get('error', '?')}", "red"))
        return False

    def snapshot(self) -> dict:
        return {
            "timestamp": datetime.now().isoformat(timespec="milliseconds"),
            "angles":    dict(self.angles),
        }

    def close(self):
        if self._ser and self._ser.is_open:
            self._ser.close()


# ─── Display helpers ──────────────────────────────────────────────────────────

def _keys_for(joint: str) -> tuple[str, str]:
    inc = dec = "?"
    for k, (j, d) in KEY_MAP.items():
        if j == joint:
            if d > 0: inc = k
            else:     dec = k
    return inc, dec


def clamp_joint_angle(joint: str, angle: int) -> int:
    cfg = JOINTS[joint]
    return max(cfg["min"], min(cfg["max"], angle))


def _joint_lines(arm: SerialArm, last_joint: str) -> list[str]:
    lines = []
    for joint in JOINT_KEYS:
        cfg    = JOINTS[joint]
        angle  = arm.angles[joint]
        pct    = (angle - cfg["min"]) / max(cfg["max"] - cfg["min"], 1)
        bar_w  = 20
        filled = int(pct * bar_w)
        bar    = "█" * filled + "░" * (bar_w - filled)
        active = joint == last_joint

        marker  = c("▶ ", "yellow", "bold") if active else "  "
        jname   = c(f"{joint:<10}", "yellow" if active else "reset")
        angle_s = c(f"{angle:>4}°", "green")
        bar_s   = c(f"[{bar}]", "cyan" if active else "grey")
        inc_k, dec_k = _keys_for(joint)
        keys_s  = c(f"{inc_k.upper()}/{dec_k.upper()}", "grey")
        lines.append(f"{marker}{jname} {angle_s}  {bar_s}  {keys_s}")
    return lines


def first_render(arm: SerialArm, last_joint: str, frames: list, step: int, port: str):
    lines = [
        "",
        c(" 5-DOF ARM CONTROLLER", "bold", "cyan"),
        c(f" port={port}   step={step}°   frames={len(frames)}   "
          f"dry-run={'yes' if arm.dry_run else 'no'}", "grey"),
        "",
        *_joint_lines(arm, last_joint),
        "",
        c("  SPACE=record  H=home  U=undo  P=print  ESC=quit", "grey"),
        "",
    ]
    print("\n".join(lines))


def render_status(arm: SerialArm, last_joint: str, frames: list, step: int, port: str):
    lines = [
        "",
        c(" 5-DOF ARM CONTROLLER", "bold", "cyan"),
        c(f" port={port}   step={step}°   frames={len(frames)}   "
          f"dry-run={'yes' if arm.dry_run else 'no'}", "grey"),
        "",
        *_joint_lines(arm, last_joint),
        "",
        c("  SPACE=record  H=home  U=undo  P=print  ESC=quit", "grey"),
        "",
    ]
    output    = "\n".join(lines)
    num_lines = output.count("\n") + 1
    sys.stdout.write(f"\033[{num_lines}A\033[J")
    sys.stdout.write(output + "\n")
    sys.stdout.flush()


def print_frames(frames: list):
    print(c(f"\n  ── {len(frames)} recorded frames ──", "cyan", "bold"))
    for i, f in enumerate(frames):
        angles_str = "  ".join(f"{j}={f['angles'][j]}°" for j in JOINT_KEYS)
        print(c(f"  [{i+1:>3}]", "yellow"), f["timestamp"], " ", angles_str)
    print()


# ─── Session I/O ──────────────────────────────────────────────────────────────

def save_session(frames: list, path: str, port: str):
    session = {
        "meta": {
            "created":     datetime.now().isoformat(timespec="seconds"),
            "port":        port,
            "frame_count": len(frames),
            "joints":      JOINT_KEYS,
        },
        "frames": frames,
    }
    Path(path).write_text(json.dumps(session, indent=2))
    print(c(f"  💾  {len(frames)} frames saved → {path}", "green", "bold"))


def load_session(path: str) -> dict:
    p = Path(path)
    if not p.exists():
        sys.exit(c(f"❌  File not found: {path}", "red"))
    try:
        return json.loads(p.read_text())
    except json.JSONDecodeError as e:
        sys.exit(c(f"❌  Invalid JSON in session file: {e}", "red"))


# ─── Ports mode ───────────────────────────────────────────────────────────────

def mode_ports(_args):
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print(c("\n  No serial ports found.\n", "yellow"))
        return

    print(c(f"\n  Found {len(ports)} serial port(s):\n", "cyan", "bold"))
    for p in sorted(ports):
        hint = ""
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").lower()
        if any(k in desc + hwid for k in ("cp210", "ch340", "ftdi", "esp32", "uart", "usb")):
            hint = c("  ← likely ESP32", "yellow", "bold")
        print(f"  {c(p.device, 'green')}  {c(p.description, 'grey')}{hint}")
    print()


# ─── Control mode ─────────────────────────────────────────────────────────────

def mode_control(args):
    arm        = SerialArm(args.port, dry_run=args.dry_run)
    last_joint = JOINT_KEYS[0]
    frames     = []
    step       = args.step

    print(c(KEYBINDINGS, "grey"))
    if args.dry_run:
        print(c("  [DRY RUN] — no serial commands will be sent\n", "yellow"))

    first_render(arm, last_joint, frames, step, args.port)

    try:
        while True:
            key     = readchar.readkey()
            changed = False
            msg     = ""

            # ── Joint controls ────────────────────────────────────────────────
            if key in KEY_MAP:
                joint, direction = KEY_MAP[key]
                ok = arm.set_joint(joint, arm.angles[joint] + direction * step)
                last_joint = joint
                changed    = True
                arrow = "↑" if direction > 0 else "↓"
                msg = (
                    c(f"  {joint} {arrow} {arm.angles[joint]}°", "green")
                    if ok else c("  ⚠ command failed", "red")
                )

            # ── Actions ───────────────────────────────────────────────────────
            elif key == " ":
                snap = arm.snapshot()
                frames.append(snap)
                changed = True
                msg = c(f"  ● Frame {len(frames)} recorded @ {snap['timestamp']}", "magenta", "bold")

            elif key in ("h", "H"):
                ok = arm.go_home()
                last_joint = JOINT_KEYS[0]
                changed = True
                msg = c("  ⌂ All joints → home", "cyan") if ok else c("  ⚠ home failed", "red")

            elif key in ("u", "U"):
                if frames:
                    frames.pop()
                    msg = c(f"  ↩ Frame removed  ({len(frames)} remaining)", "yellow")
                else:
                    msg = c("  ↩ No frames to undo", "grey")
                changed = True

            elif key in ("p", "P"):
                print_frames(frames)
                continue

            elif key in (readchar.key.ESC, readchar.key.CTRL_C):
                break

            else:
                continue

            if changed:
                render_status(arm, last_joint, frames, step, args.port)
            if msg:
                print(msg)

    finally:
        arm.close()

    # ── Save on exit ──────────────────────────────────────────────────────────
    print(c("\n  Exiting controller...", "grey"))
    if frames and args.record:
        save_session(frames, args.record, args.port)
    elif frames:
        auto_path = f"session_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
        ans = input(c(f"\n  Save {len(frames)} frames to {auto_path}? [Y/n] ", "cyan"))
        if ans.strip().lower() != "n":
            save_session(frames, auto_path, args.port)

    print(c("  Done.\n", "green"))


# ─── Play mode ────────────────────────────────────────────────────────────────

def mode_play(args):
    session = load_session(args.file)
    frames  = session.get("frames", [])
    meta    = session.get("meta", {})

    if not frames:
        sys.exit(c("❌  Session has no frames.", "red"))

    arm = SerialArm(args.port, dry_run=args.dry_run)

    print(c(f"\n  ▶  Playing {len(frames)} frames from {args.file}", "cyan", "bold"))
    print(c(f"     Recorded: {meta.get('created', '?')}   delay: {args.delay}s\n", "grey"))
    if args.dry_run:
        print(c("  [DRY RUN] — no serial commands\n", "yellow"))

    try:
        current_angles = dict(arm.angles)
        for i, frame in enumerate(frames):
            angles = {
                joint: clamp_joint_angle(joint, int(angle))
                for joint, angle in frame["angles"].items()
                if joint in JOINTS
            }
            ts     = frame.get("timestamp", "")
            print(c(f"  [{i+1:>3}/{len(frames)}]", "yellow"), c(ts, "grey"))

            ok_by_joint = play_smooth_pose(
                arm,
                current_angles,
                angles,
                step=args.smooth_step,
                step_delay=args.smooth_delay,
            )
            current_angles.update(angles)

            for joint, angle in angles.items():
                ok     = ok_by_joint.get(joint, True)
                status = c("✓", "green") if ok else c("✗", "red")
                cfg    = JOINTS[joint]
                pct    = (angle - cfg["min"]) / max(cfg["max"] - cfg["min"], 1)
                bar_w  = 15
                bar    = "█" * int(pct * bar_w) + "░" * (bar_w - int(pct * bar_w))
                print(f"       {status}  {joint:<10} {angle:>4}°  {c(bar, 'cyan')}")

            if i < len(frames) - 1:
                time.sleep(args.delay)
    finally:
        arm.close()

    print(c("\n  ✅  Playback complete.\n", "green", "bold"))


# ─── Playback smoothing ───────────────────────────────────────────────────────

def play_smooth_pose(arm: SerialArm, start: dict, target: dict, step: int, step_delay: float) -> dict:
    """Move from start to target through small interpolated angle steps."""
    joints = [joint for joint in JOINT_KEYS if joint in target]
    if not joints:
        return {}

    step = max(step, 1)
    max_delta = max(abs(int(target[joint]) - int(start.get(joint, arm.angles[joint]))) for joint in joints)
    steps = max(1, (max_delta + step - 1) // step)
    ok_by_joint = {joint: True for joint in joints}

    for n in range(1, steps + 1):
        ratio = n / steps
        for joint in joints:
            begin = int(start.get(joint, arm.angles[joint]))
            end = int(target[joint])
            angle = round(begin + (end - begin) * ratio)
            if arm.angles.get(joint) == angle and n < steps:
                continue
            ok_by_joint[joint] = arm.set_joint(joint, angle) and ok_by_joint[joint]

        if n < steps and step_delay > 0:
            time.sleep(step_delay)

    return ok_by_joint


# ─── Show mode ────────────────────────────────────────────────────────────────

def mode_show(args):
    session = load_session(args.file)
    meta    = session.get("meta", {})
    frames  = session.get("frames", [])

    print(c(f"\n  SESSION: {args.file}", "cyan", "bold"))
    print(c(f"  Created:  {meta.get('created', '?')}", "grey"))
    print(c(f"  Port:     {meta.get('port', '?')}", "grey"))
    print(c(f"  Frames:   {meta.get('frame_count', len(frames))}", "grey"))
    print(c(f"  Joints:   {', '.join(meta.get('joints', JOINT_KEYS))}", "grey"))
    print()
    print_frames(frames)


# ─── CLI ──────────────────────────────────────────────────────────────────────

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="arm_controller",
        description="Serial USB keyboard controller for 5-DOF ESP32 robotic arm",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    sub = parser.add_subparsers(dest="mode", required=True)

    # ── ports ────────────────────────────────────────────────────────────────
    sub.add_parser("ports", help="List available serial ports")

    # ── control ──────────────────────────────────────────────────────────────
    p_ctrl = sub.add_parser("control", help="Live keyboard control over serial USB")
    p_ctrl.add_argument(
        "--port", required=True,
        help="Serial port of the ESP32 (e.g. COM3, /dev/ttyUSB0)"
    )
    p_ctrl.add_argument(
        "--step", type=int, default=5,
        help="Degrees to move per keypress (default: 5)"
    )
    p_ctrl.add_argument(
        "--record", metavar="FILE",
        help="JSON file to save recorded frames (auto-named if omitted)"
    )
    p_ctrl.add_argument(
        "--dry-run", action="store_true",
        help="Simulate control without sending serial commands"
    )

    # ── play ─────────────────────────────────────────────────────────────────
    p_play = sub.add_parser("play", help="Replay a recorded JSON session over serial USB")
    p_play.add_argument("file", help="Path to recorded session JSON")
    p_play.add_argument(
        "--port", required=True,
        help="Serial port of the ESP32"
    )
    p_play.add_argument(
        "--delay", type=float, default=0.5,
        help="Seconds between frames during playback (default: 0.5)"
    )
    p_play.add_argument(
        "--smooth-step", type=int, default=2,
        help="Maximum degrees per interpolated playback step (default: 2)"
    )
    p_play.add_argument(
        "--smooth-delay", type=float, default=0.03,
        help="Seconds between interpolated playback steps (default: 0.03)"
    )
    p_play.add_argument(
        "--dry-run", action="store_true",
        help="Simulate playback without sending serial commands"
    )

    # ── show ─────────────────────────────────────────────────────────────────
    p_show = sub.add_parser("show", help="Pretty-print a recorded session file")
    p_show.add_argument("file", help="Path to recorded session JSON")

    return parser


def main():
    parser = build_parser()
    args   = parser.parse_args()
    dispatch = {
        "ports":   mode_ports,
        "control": mode_control,
        "play":    mode_play,
        "show":    mode_show,
    }
    dispatch[args.mode](args)


if __name__ == "__main__":
    main()
