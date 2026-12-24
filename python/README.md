# ATLAS Python Desktop Suite (No Browser Needed)

This folder contains the **complete ATLAS software in pure Python** so you can run it as a real desktop window on Windows, macOS, Linux, or your Raspberry Pi 5 — completely separate from any browser.

## Files
- `atlas_app.py` — **Main native desktop application** (`tkinter` GUI: 5 rooms, Start → Finish, Explore Field, Follow Character, manual teleop, live lidar & SLAM map, frontier targets, ESP32 PID chart, watchdog test, PGM+YAML map export)
- `atlas_core.py` — Core robotics engine (precomputed-trig 360° lidar, 6-sector clearances, occupancy grid, BFS frontier detection, clearance-weighted A* planner, follow controller, closed-loop ESP32 PID simulator)
- `atlas_character.py` — Walking character model (`patrol`, `figure8`, `circle`, `click`, `idle`)
- `atlas_worlds.py` — All 5 worlds (`atlas_world`, `follow_room`, `warehouse`, `hospital`, `campus`)
- `atlas_start_finish_sim.py` — Terminal/CLI runner (add `--headless` or use optional `matplotlib`)

## How to Run (Desktop Application)

No `pip install` needed on Windows or macOS — just Python 3.9+.

### Windows
Double-click `run_atlas.bat` in the repo root, or run in Command Prompt / PowerShell:
```powershell
python python\atlas_app.py
```

### macOS / Linux / Raspberry Pi 5
On Ubuntu/Debian/Raspberry Pi OS, install Tk once if missing:
```bash
sudo apt install -y python3-tk
```
Then double-click or run:
```bash
./run_atlas.sh
```
Or launch directly into **Follow Character** mode in the clean Follow Room:
```bash
python3 python/atlas_app.py --follow
```

## Optional: Turn Into a Single Clickable App (`.exe` / binary)
```bash
pip install pyinstaller
pyinstaller --onefile --windowed --name ATLAS python/atlas_app.py
```
Your standalone app will appear in `dist/ATLAS` (or `dist/ATLAS.exe` on Windows).

## Controls Inside the App
- **Auto Run**: Runs Start → Finish using clearance-weighted A* planning
- **Explore**: Autonomously maps the entire field using frontier clustering
- **Follow**: Switches into the clean **Follow Room** where ATLAS tracks the walking character (`Patrol`, `Fig-8`, `Circle`, `Click`, `Hold`)
- **Click on Floor**: Moves the character there in Follow mode, or sets the Finish goal otherwise
- **Drive Manually**: `W/A/S/D`, `Arrow keys`, or `i , j l` (`Space` stops)
- **Export Map**: Saves ROS 2 `nav2_map_server` compatible `.pgm` + `.yaml` files into `python/maps/`

## Quick Headless Tests (No Window Needed)
```bash
python3 python/atlas_app.py --world follow_room --follow --headless
python3 python/atlas_app.py --world warehouse --headless
python3 python/atlas_app.py --world atlas_world --explore --headless
```
