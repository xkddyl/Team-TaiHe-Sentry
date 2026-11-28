# New Computer Codex Prompt

Use the following prompt on a new computer. It intentionally contains no
dependency on the original machine, username, user home, chat history, or
Codex account.

```text
You are continuing the Team TaiHe RoboMaster 2027 engineering project.

Repository:
https://github.com/xkddyl/Team-TaiHe-Sentry

Start by authenticating your own GitHub account and cloning the repository.
Do not use or request credentials from another developer.

git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry

Read, in this order:
- AGENTS.md
- README.md
- project_memory/PROJECT_CONTEXT.md
- project_memory/CURRENT_STATE.json
- project_memory/TASK_QUEUE.json
- project_memory/CHECKPOINT.json
- project_memory/NEXT_ACTION.md
- project_memory/KNOWN_ISSUES.md
- REMOTE_CHECKPOINT_INDEX.json
- CHECKPOINT_SYNC_STATUS.json
- GITHUB_HANDOFF3_ASSETS_REFERENCE.json

Confirm the current remote branches and choose the latest remote V015.4
development branch identified by project_memory/CHECKPOINT.json. Do not assume
the V015.4 branch is merged into main.

Set ISAAC_SIM_ROOT to a compatible local Isaac Sim installation, then run:

export ISAAC_SIM_ROOT=/path/to/compatible/isaac-sim
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
./RESUME_DEVELOPMENT.sh

Large immutable V015.3 assets are referenced from the
v015.3-handoff.2 Release by size and SHA-256. The v015.3-handoff.3 checkpoint
freezes the corrected recovery source.

Continue the highest-priority task in project_memory/TASK_QUEUE.json. Do not
redo completed work. Preserve FAIL, BLOCKED, NOT_TESTED, and
PASS_WITH_LIMITS evidence. Use Headless modes by default. Before stop or mode
change, command zero planar velocity and zero yaw rate and verify zero wheel
targets. Never use Ground Truth in estimator, mapping, loop-closure, pose-graph,
or relocalization inputs. Do not claim cross-device recovery unless it was
actually executed on a second physical computer.
```
