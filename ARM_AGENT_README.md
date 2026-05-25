# Ollama Voice/Text 5-DOF Arm Agent

Ollama can control the ESP32 robotic arm through local Python tools. It can play recorded sessions and move individual joints.

## Setup

Install dependencies:

```bash
pip install -r requirements_agent.txt
```

Create `.env` in this folder:

```env
ESP32_PORT=COM5
OLLAMA_URL=http://localhost:11434
OLLAMA_MODEL=gemma4:31b-cloud
```

Install and start Ollama, then pull a model:

```bash
ollama pull gemma4:31b-cloud
ollama serve
```

## Run

Voice mode:

```bash
python arm_agent.py --port COM5
```

Text mode:

```bash
python arm_agent.py --port COM5 --text
```

Choose another local model:

```bash
python arm_agent.py --text --model qwen2.5
```

Safe dry run:

```bash
python arm_agent.py --text --dry-run
```

## Web Dashboard

Start the local browser dashboard:

```bash
python arm_web.py --dry-run
```

Open:

```text
http://127.0.0.1:8765/
```

For live arm control:

```bash
python arm_web.py --port COM5
```

## Available Tools

| Tool | What it does | Example prompt |
| --- | --- | --- |
| `move_joint` | Moves one joint to an exact angle | `Move wrist to 110 degrees` |
| `move_joint_delta` | Moves one joint relative to now | `Raise shoulder 10 degrees` |
| `home_arm` | Moves all joints to home | `Go home` |
| `play_arm_session` | Plays a recorded JSON session | `Play session.json` |
| `list_arm_sessions` | Lists available sessions | `What sessions do you have?` |
| `get_arm_status` | Shows port, mode, pose, sessions | `Are you ready?` |

Joint names are `base`, `shoulder`, `elbow`, `wrist`, and `gripper`.

## Recording Sessions

Record with the controller:

```bash
python arm_controller.py control --port COM5 --record my_action.json
```

Then ask the agent:

```text
Play my_action.json
```

## Notes

- No cloud LLM API key is required. The agent calls your local Ollama server.
- Use an Ollama model with tool-calling support for best results.
- Use `--dry-run` before live testing new prompts.
- The agent clamps joint commands to the safe ranges in `arm_controller.py`.
- If the microphone is unreliable, use `--text`.
