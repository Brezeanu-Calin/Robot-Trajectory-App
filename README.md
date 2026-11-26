# Tracked Robot Trajectory Controller

> Python GUI controller for a Bluetooth-controlled tracked robot. Draw custom paths on a scaled 5×5m grid, simplify trajectories via Ramer-Douglas-Peucker, and stream distance/angle commands over serial with real-time path playback.

A Python desktop application for drawing custom trajectories and controlling a differential-drive tracked robot over Bluetooth serial. Designed to map a **5m × 5m** physical workspace onto an interactive canvas, convert freehand paths into optimized waypoint commands, and visualize execution in real time.

## Features

* **Interactive 5m × 5m Workspace:** 500×500 px canvas with a 0.5m grid scale (1 px = 10 mm) and live total path distance calculation.
* **Path Simplification (RDP):** Uses the Ramer-Douglas-Peucker algorithm to filter hand-drawn jitter into clean straight segments and turns, overlaying the simplified path in red.
* **Firmware-Aware Command Chunking:** Automatically translates waypoints into CSV-formatted distance (`MFD`) and angle (`RLA`/`RRA`) commands with PWM duty parameters, batching them into 10-command `BEGIN`/`END`/`RUN` blocks to match microcontroller buffer limits.
* **Real-Time Playback & Safety:** Displays an animated directional indicator tracking the robot's heading and position upon execution, alongside an instant emergency `STOP` override.

## Requirements

* Python 3.8+
* `pyserial` (`tkinter` is included with standard Python installations)

## Installation & Usage

1. **Clone the repository:**
   ```bash
   git clone [https://github.com/yourusername/tracked-robot-trajectory-controller.git](https://github.com/yourusername/tracked-robot-trajectory-controller.git)
   cd tracked-robot-trajectory-controller
   
Create a virtual environment and install dependencies:

   python -m venv .venv
# On Windows:
.venv\Scripts\activate
# On macOS/Linux:
source .venv/bin/activate

pip install pyserial

Configure your Bluetooth port:
Open main.py and update the serial configuration constants to match your paired Bluetooth module:
BLUETOOTH_PORT = 'COM4'  # e.g., 'COM4' on Windows or '/dev/tty.HC-05' on macOS/Linux
BAUD_RATE = 9600

Run the application:
python main.py
