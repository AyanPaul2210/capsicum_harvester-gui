# capsicum_harvester desktop GUI

Native PySide6 app on the laptop. Talks to the Pi 5 over Tailscale.

**Phase 1 only:** Tailscale-SSH + docker control + log streaming.
Phase 2 (rosbridge + E-STOP) and phase 3 (W/S/Z/A/D/C drive + MJPEG) are
stubbed as placeholder tabs.

## Prerequisites

- Tailscale installed on the laptop, signed in to the same tailnet as the Pi.
  Confirm with `tailscale status` — the Pi should show as `100.111.18.27`.
- Tailscale SSH enabled on the Pi: `sudo tailscale up --ssh`. Confirm from
  the laptop with `tailscale ssh <user>@100.111.18.27 -- true`.
- The Pi has this repo cloned at `~/ros2_ws/src/capsicum_harvester` (matches
  the volume mount the existing `README.md` documents).
- The Pi has the `caprobo` Docker image already built (per the top-level
  `README.md`).
- The deploy scripts at `deploy/start_pi.sh` and `deploy/stop_pi.sh` are
  executable on the Pi (`chmod +x deploy/*.sh` after `git pull`).

## Install (Windows / PowerShell)

```powershell
cd D:\Projects\capsicum_harvester
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r gui\requirements.txt
```

## Run

```powershell
# from the repo root, with the venv active
$env:PI_USER = "<your Pi linux user>"   # default: pi
python -m gui
```

## Configuration

Override via environment variables:

| Var            | Default                                   | Meaning                                     |
|----------------|-------------------------------------------|---------------------------------------------|
| `PI_HOST`      | `100.111.18.27`                           | Tailscale IP of the Pi.                     |
| `PI_USER`      | `pi`                                      | Linux user on the Pi (used for tailscale ssh).|
| `PI_REPO_PATH` | `$HOME/ros2_ws/src/capsicum_harvester`    | Path to this repo on the Pi.                |
