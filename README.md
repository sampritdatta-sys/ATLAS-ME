# ATLAS — Autonomous Robot (Python Simulator + ROS 2 Pi 5 + ESP32)

Run everything locally in **Python** on your laptop and directly on your **Raspberry Pi 5 + ESP32** — no web browser needed.

## Repository Layout
- **`python/`** — Standalone desktop simulators (pure Python):
  - `atlas_3d.py` — Single-window 3D MuJoCo physics simulator (`pip install mujoco`)
  - `atlas_app.py` — 2D Tkinter simulator (zero external dependencies)
  - `atlas_core.py`, `atlas_worlds.py`, `atlas_character.py`, `atlas_start_finish_sim.py`
  - Launchers: `run_atlas_3d.bat` / `.sh` and `run_atlas.bat` / `.sh`
- **`ros2_ws/src/`** — Ready-to-build ROS 2 Jazzy workspace for Raspberry Pi 5:
  - `atlas_description/` — URDF/Xacro, Gazebo SDF worlds, `ros_gz_bridge` config
  - `atlas_slam/` — SLAM Toolbox config & launch
  - `atlas_navigation/` — Nav2 config, real robot bringup (`real_robot_bringup.launch.py`), and `real_robot_nav.launch.py`
  - `atlas_firmware_test/` — `esp32_serial_bridge.py`, `fake_esp32_node.py`, `wander_search_node.py`, `lidar_follow_node.py`, plus ESP32 firmware
- **`hardware/`** — ESP32 firmware (`esp32_pid_cytron.ino`) and wiring/calibration guide (`WIRING_AND_SETUP.md`)
- **`pi5_setup.sh`** — One-shot Ubuntu 24.04 + ROS 2 Jazzy installer & `colcon build` script

> **Languages:** All robotics, simulation, and hardware code is **Python**, **C++ (Arduino ESP32)**, **YAML/XML/URDF/SDF**, and **Shell**. `src/` only exists for the optional hosted browser preview / ZIP exporter and is excluded from GitHub language stats via `.gitattributes`.

## Quick Start

### 1. Run the 3D Simulator on Windows / Linux / macOS
```bash
pip install mujoco
python python/atlas_3d.py
```
(Or double-click `run_atlas_3d.bat` on Windows.)

### 2. Deploy Directly to Raspberry Pi 5 (No ZIP Download Needed)
```bash
git clone <your-repo-url>
cd <repo-folder>
chmod +x pi5_setup.sh && ./pi5_setup.sh
```
See [`hardware/WIRING_AND_SETUP.md`](hardware/WIRING_AND_SETUP.md) for the exact ESP32 pinout, Amazon India default motor parameters (`JGB37-520 12V 1:30 11 PPR`, `65 mm` wheel, `220 mm` track, `MPU6050 0x68`), and launch commands.
