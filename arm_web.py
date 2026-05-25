#!/usr/bin/env python3
"""Local web dashboard for controlling the 5-DOF arm through arm_agent.py."""

import argparse
import atexit
import json
import threading
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from arm_agent import (
    ArmTools,
    DEFAULT_MODEL,
    DEFAULT_OLLAMA_URL,
    DEFAULT_PORT,
    OllamaClient,
    SESSION_DIR,
    process_user_input,
)
from arm_controller import JOINTS


WEB_DIR = Path(__file__).parent / "web"


class ArmWebApp:
    def __init__(self, port: str, model: str, ollama_url: str, dry_run: bool):
        self.port = port
        self.model_name = model
        self.ollama_url = ollama_url
        self.dry_run = dry_run
        self.arm_tools = ArmTools(port, dry_run=dry_run)
        self.model = OllamaClient(ollama_url, model)
        self.lock = threading.RLock()

    def close(self):
        with self.lock:
            self.arm_tools.close()

    def sessions(self):
        return sorted(path.name for path in SESSION_DIR.glob("*.json"))

    def angles(self):
        if self.arm_tools.arm is not None:
            return dict(self.arm_tools.arm.angles)
        return {joint: cfg["home"] for joint, cfg in JOINTS.items()}

    def status(self):
        return {
            "port": self.port,
            "model": self.model_name,
            "ollama_url": self.ollama_url,
            "dry_run": self.dry_run,
            "connected": self.arm_tools.arm is not None,
            "camera_url": "http://192.168.4.1/",
            "joints": JOINTS,
            "angles": self.angles(),
            "sessions": self.sessions(),
        }

    def run_action(self, path: str, payload: dict):
        with self.lock:
            if path == "/api/move":
                result = self.arm_tools.move_joint(payload.get("joint", ""), payload.get("angle", 0))
            elif path == "/api/delta":
                result = self.arm_tools.move_joint_delta(payload.get("joint", ""), payload.get("delta", 0))
            elif path == "/api/home":
                result = self.arm_tools.home_arm()
            elif path == "/api/play":
                result = self.arm_tools.play_arm_session(
                    payload.get("session_file", "session.json"),
                    int(payload.get("smooth_step", 2)),
                    float(payload.get("smooth_delay", 0.03)),
                    float(payload.get("delay", 0.5)),
                )
            elif path == "/api/prompt":
                prompt = str(payload.get("prompt", "")).strip()
                if not prompt:
                    return {"ok": False, "error": "Prompt is empty", "status": self.status()}
                result = process_user_input(self.model, self.arm_tools, prompt)
            else:
                return {"ok": False, "error": f"Unknown endpoint: {path}", "status": self.status()}

            return {"ok": True, "result": result, "status": self.status()}


def make_handler(app: ArmWebApp):
    class ArmRequestHandler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(WEB_DIR), **kwargs)

        def log_message(self, format, *args):
            return

        def send_json(self, data, status=HTTPStatus.OK):
            body = json.dumps(data).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def read_json(self):
            length = int(self.headers.get("Content-Length", "0"))
            if length == 0:
                return {}
            raw = self.rfile.read(length).decode("utf-8")
            return json.loads(raw) if raw else {}

        def do_GET(self):
            parsed = urlparse(self.path)
            if parsed.path == "/api/status":
                self.send_json({"ok": True, "status": app.status()})
                return
            super().do_GET()

        def do_POST(self):
            parsed = urlparse(self.path)
            try:
                payload = self.read_json()
                response = app.run_action(parsed.path, payload)
                self.send_json(response, HTTPStatus.OK if response.get("ok") else HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self.send_json(
                    {"ok": False, "error": str(exc), "status": app.status()},
                    HTTPStatus.INTERNAL_SERVER_ERROR,
                )

    return ArmRequestHandler


def build_parser():
    parser = argparse.ArgumentParser(description="Local web dashboard for the ESP32 robotic arm")
    parser.add_argument("--port", default=DEFAULT_PORT, help="ESP32 serial port")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="Ollama model name")
    parser.add_argument("--ollama-url", default=DEFAULT_OLLAMA_URL, help="Ollama base URL")
    parser.add_argument("--dry-run", action="store_true", help="Do not send serial commands")
    parser.add_argument("--host", default="127.0.0.1", help="Web server host")
    parser.add_argument("--web-port", type=int, default=8765, help="Web server port")
    return parser


def main():
    args = build_parser().parse_args()
    app = ArmWebApp(args.port, args.model, args.ollama_url, args.dry_run)
    atexit.register(app.close)

    server = ThreadingHTTPServer((args.host, args.web_port), make_handler(app))
    url = f"http://{args.host}:{args.web_port}/"
    mode = "dry-run" if args.dry_run else "live"
    print(f"Arm web dashboard running at {url}")
    print(f"Port={args.port}  Mode={mode}  Ollama={args.ollama_url}  Model={args.model}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping arm web dashboard.")
    finally:
        app.close()
        server.server_close()


if __name__ == "__main__":
    main()
