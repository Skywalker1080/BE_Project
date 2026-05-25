#!/usr/bin/env python3
"""
Voice/Text-Controlled 5-DOF Arm Agent
Ollama plans actions, local tools execute them on the ESP32 arm.
"""

import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

from dotenv import load_dotenv

try:
    import pyttsx3
except ImportError:
    pyttsx3 = None

try:
    import speech_recognition as sr
except ImportError:
    sr = None

from arm_controller import JOINTS, SerialArm, clamp_joint_angle, load_session, play_smooth_pose


load_dotenv()

DEFAULT_PORT = os.getenv("ESP32_PORT", "COM5")
SESSION_DIR = Path(os.getenv("ARM_SESSION_DIR", "."))
DEFAULT_MODEL = os.getenv("OLLAMA_MODEL", "gemma4:31b-cloud")
DEFAULT_OLLAMA_URL = os.getenv("OLLAMA_URL", "http://localhost:11434")

TOOL_DECLARATIONS = [
    {
        "name": "move_joint",
        "description": "Move one arm joint to an absolute angle in degrees.",
        "parameters": {
            "type": "object",
            "properties": {
                "joint": {
                    "type": "string",
                    "enum": list(JOINTS.keys()),
                    "description": "Joint name: base, shoulder, elbow, wrist, or gripper.",
                },
                "angle": {
                    "type": "integer",
                    "description": "Target angle in degrees. It will be clamped to the safe range.",
                },
            },
            "required": ["joint", "angle"],
        },
    },
    {
        "name": "move_joint_delta",
        "description": "Move one arm joint by a relative number of degrees.",
        "parameters": {
            "type": "object",
            "properties": {
                "joint": {"type": "string", "enum": list(JOINTS.keys())},
                "delta": {
                    "type": "integer",
                    "description": "Signed degrees to add to the current joint angle.",
                },
            },
            "required": ["joint", "delta"],
        },
    },
    {
        "name": "home_arm",
        "description": "Move all joints to their configured home position.",
        "parameters": {"type": "object", "properties": {}},
    },
    {
        "name": "play_arm_session",
        "description": "Play a recorded arm movement session JSON file.",
        "parameters": {
            "type": "object",
            "properties": {
                "session_file": {
                    "type": "string",
                    "description": "Session filename such as session.json or wave_session.json.",
                },
                "smooth_step": {
                    "type": "integer",
                    "description": "Max degrees per interpolated step. Smaller is smoother.",
                },
                "smooth_delay": {
                    "type": "number",
                    "description": "Seconds between interpolated steps.",
                },
                "delay": {
                    "type": "number",
                    "description": "Seconds to pause between recorded frames.",
                },
            },
            "required": ["session_file"],
        },
    },
    {
        "name": "list_arm_sessions",
        "description": "List recorded session files available for playback.",
        "parameters": {"type": "object", "properties": {}},
    },
    {
        "name": "get_arm_status",
        "description": "Get current port, dry-run state, joint angles, and sessions.",
        "parameters": {"type": "object", "properties": {}},
    },
]

OLLAMA_TOOLS = [
    {
        "type": "function",
        "function": declaration,
    }
    for declaration in TOOL_DECLARATIONS
]

SYSTEM_PROMPT = (
    "You control a real 5-DOF robotic arm through tools. "
    "Use move_joint for absolute joint angles, move_joint_delta for relative movement, "
    "home_arm for homing, and play_arm_session for saved recordings. "
    "Joint safe ranges are: "
    + ", ".join(f"{j} {cfg['min']}..{cfg['max']}" for j, cfg in JOINTS.items())
    + ". Prefer small movements when the user is imprecise. "
    "For physical safety, explain what you are going to do in short plain language. "
    "When the user asks to physically move the arm, call the best matching tool."
)


COLORS = {
    "reset": "\033[0m",
    "bold": "\033[1m",
    "cyan": "\033[96m",
    "green": "\033[92m",
    "yellow": "\033[93m",
    "grey": "\033[90m",
    "red": "\033[91m",
}


def c(text, *codes):
    return "".join(COLORS.get(k, "") for k in codes) + str(text) + COLORS["reset"]


class ArmTools:
    def __init__(self, port: str, dry_run: bool = False):
        self.port = port
        self.dry_run = dry_run
        self.arm: SerialArm | None = None

    def connect(self) -> SerialArm:
        if self.arm is None:
            self.arm = SerialArm(self.port, dry_run=self.dry_run)
        return self.arm

    def close(self):
        if self.arm is not None:
            self.arm.close()
            self.arm = None

    def move_joint(self, joint: str, angle: int) -> str:
        if joint not in JOINTS:
            return f"Invalid joint '{joint}'. Valid joints: {', '.join(JOINTS)}"

        angle = clamp_joint_angle(joint, int(angle))
        ok = self.connect().set_joint(joint, angle)
        return f"{joint} moved to {angle} degrees" if ok else f"Failed to move {joint}"

    def move_joint_delta(self, joint: str, delta: int) -> str:
        if joint not in JOINTS:
            return f"Invalid joint '{joint}'. Valid joints: {', '.join(JOINTS)}"

        arm = self.connect()
        target = clamp_joint_angle(joint, arm.angles[joint] + int(delta))
        ok = arm.set_joint(joint, target)
        return f"{joint} moved by {delta} degrees to {target}" if ok else f"Failed to move {joint}"

    def home_arm(self) -> str:
        ok = self.connect().go_home()
        return "Arm moved to home position" if ok else "Failed to home arm"

    def play_arm_session(
        self,
        session_file: str,
        smooth_step: int = 2,
        smooth_delay: float = 0.03,
        delay: float = 0.5,
    ) -> str:
        session_path = SESSION_DIR / session_file
        if not session_path.exists():
            return f"Session file not found: {session_path}"

        session = load_session(str(session_path))
        frames = session.get("frames", [])
        if not frames:
            return f"Session has no frames: {session_file}"

        arm = self.connect()
        current_angles = dict(arm.angles)

        for i, frame in enumerate(frames):
            target = {
                joint: clamp_joint_angle(joint, int(angle))
                for joint, angle in frame.get("angles", {}).items()
                if joint in JOINTS
            }
            play_smooth_pose(arm, current_angles, target, step=smooth_step, step_delay=smooth_delay)
            current_angles.update(target)
            if i < len(frames) - 1 and delay > 0:
                time.sleep(delay)

        return f"Played {session_file} with {len(frames)} frames"

    def list_arm_sessions(self) -> str:
        sessions = sorted(path.name for path in SESSION_DIR.glob("*.json"))
        return "Available sessions: " + (", ".join(sessions) if sessions else "none")

    def get_arm_status(self) -> str:
        angles = self.connect().angles if self.arm is not None else {j: cfg["home"] for j, cfg in JOINTS.items()}
        angle_text = ", ".join(f"{joint}={angle}" for joint, angle in angles.items())
        mode = "dry-run" if self.dry_run else "live"
        return f"Arm status: port={self.port}, mode={mode}, angles: {angle_text}. {self.list_arm_sessions()}"

    def execute(self, tool_name: str, args: dict | None = None) -> str:
        args = args or {}
        if tool_name == "move_joint":
            return self.move_joint(args.get("joint", ""), args.get("angle", 0))
        if tool_name == "move_joint_delta":
            return self.move_joint_delta(args.get("joint", ""), args.get("delta", 0))
        if tool_name == "home_arm":
            return self.home_arm()
        if tool_name == "play_arm_session":
            return self.play_arm_session(
                args.get("session_file", "session.json"),
                int(args.get("smooth_step", 2)),
                float(args.get("smooth_delay", 0.03)),
                float(args.get("delay", 0.5)),
            )
        if tool_name == "list_arm_sessions":
            return self.list_arm_sessions()
        if tool_name == "get_arm_status":
            return self.get_arm_status()
        return f"Unknown tool: {tool_name}"


def init_tts(enabled: bool):
    if not enabled or pyttsx3 is None:
        return None
    try:
        engine = pyttsx3.init()
        engine.setProperty("rate", 150)
        engine.setProperty("volume", 0.9)
        return engine
    except Exception as exc:
        print(c(f"TTS disabled: {exc}", "yellow"))
        return None


def listen_for_command() -> str:
    if sr is None:
        print(c("SpeechRecognition is not installed. Use --text mode.", "red"))
        return ""

    recognizer = sr.Recognizer()
    with sr.Microphone() as source:
        print("\nListening... speak now")
        recognizer.adjust_for_ambient_noise(source, duration=0.5)
        try:
            audio = recognizer.listen(source, timeout=10)
            text = recognizer.recognize_google(audio)
            print(c(f"You said: {text}", "cyan"))
            return text.strip()
        except sr.UnknownValueError:
            print(c("Could not understand audio", "yellow"))
        except sr.RequestError as exc:
            print(c(f"Speech recognition error: {exc}", "red"))
        except Exception as exc:
            print(c(f"Microphone error: {exc}", "red"))
    return ""


class OllamaClient:
    def __init__(self, base_url: str, model: str):
        self.base_url = base_url.rstrip("/")
        self.model = model

    def chat(self, user_input: str) -> dict:
        payload = {
            "model": self.model,
            "stream": False,
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_input},
            ],
            "tools": OLLAMA_TOOLS,
        }
        data = json.dumps(payload).encode("utf-8")
        request = urllib.request.Request(
            f"{self.base_url}/api/chat",
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )

        try:
            with urllib.request.urlopen(request, timeout=120) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.URLError as exc:
            raise RuntimeError(
                f"Could not reach Ollama at {self.base_url}. "
                "Start it with `ollama serve` and make sure the model is pulled."
            ) from exc


def extract_tool_calls(response: dict) -> list[tuple[str, dict]]:
    calls = []
    message = response.get("message", {})

    for tool_call in message.get("tool_calls", []) or []:
        function = tool_call.get("function", {})
        name = function.get("name")
        args = function.get("arguments", {})
        if isinstance(args, str):
            try:
                args = json.loads(args)
            except json.JSONDecodeError:
                args = {}
        if name:
            calls.append((name, args))

    return calls


def process_user_input(model: OllamaClient, arm_tools: ArmTools, user_input: str) -> str:
    response = model.chat(user_input)
    tool_calls = extract_tool_calls(response)

    if not tool_calls:
        content = response.get("message", {}).get("content", "")
        return content or "I did not choose an arm action."

    results = []
    for tool_name, args in tool_calls:
        print(c(f"Executing tool: {tool_name} {args}", "grey"))
        results.append(arm_tools.execute(tool_name, args))

    return "; ".join(results)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Ollama voice/text agent for the ESP32 robotic arm")
    parser.add_argument("--port", default=DEFAULT_PORT, help="ESP32 serial port")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="Ollama model name")
    parser.add_argument("--ollama-url", default=DEFAULT_OLLAMA_URL, help="Ollama base URL")
    parser.add_argument("--dry-run", action="store_true", help="Do not send serial commands")
    parser.add_argument("--text", action="store_true", help="Type commands instead of using microphone")
    parser.add_argument("--no-tts", action="store_true", help="Disable spoken responses")
    return parser


def main():
    args = build_parser().parse_args()
    arm_tools = ArmTools(args.port, dry_run=args.dry_run)
    model = OllamaClient(args.ollama_url, args.model)
    tts_engine = init_tts(not args.no_tts)

    print("\n" + "=" * 70)
    print(c("5-DOF ARM AGENT", "bold", "cyan"))
    print(c(f"Ollama: {args.ollama_url}   Model: {args.model}", "grey"))
    print(c(f"Port: {args.port}   Mode: {'dry-run' if args.dry_run else 'live'}", "grey"))
    print(c("Try: move wrist up 10 degrees, close gripper, home the arm, play session.json", "yellow"))
    print(c("Type or say 'quit' to stop.", "grey"))
    print("=" * 70 + "\n")

    try:
        while True:
            user_input = input("You> ").strip() if args.text else listen_for_command()
            if not user_input:
                continue
            if user_input.lower() in ("quit", "exit", "stop", "bye"):
                break

            try:
                response = process_user_input(model, arm_tools, user_input)
            except Exception as exc:
                response = f"Agent error: {exc}"

            print(c(f"Agent> {response}\n", "cyan"))
            if tts_engine is not None:
                try:
                    tts_engine.say(response)
                    tts_engine.runAndWait()
                except Exception:
                    pass
    finally:
        arm_tools.close()


if __name__ == "__main__":
    main()
