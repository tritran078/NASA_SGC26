# NASA SGC Autonomous Rover

An end-to-end autonomous rover built for the NASA Space Grant Consortium (SGC) Microcontroller & Robotics Internship. The rover scans its surroundings, builds a map, plans a path around obstacles, and drives to a goal on its own.

Built by a 6-person team; presented at a statewide symposium for NASA SGC program participants.

## How It Works

The system follows a **sense → plan → act** pipeline:

1. **Sense:** a ZED stereo camera (30 FPS) on a camera gimbal performs a 360° terrain scan.
2. **Map:** depth data is turned into an occupancy grid map (~31 m² at 0.08 m resolution).
3. **Plan:** an A* path planner with obstacle padding finds the shortest safe path on the grid.
4. **Act:** waypoints are sent to the motor controller, which drives the mecanum wheels with closed-loop P control at 20 Hz.

## System Architecture

| Component | Role |
|---|---|
| Jetson Nano (C++) | Onboard computer: mapping, planning, and coordination |
| ESP32 (×3) | Motor control, LoRa communication, camera gimbal |
| ZED stereo camera | Depth sensing for mapping |
| Base station (Python) | Map display and mission monitoring over LoRa |

The Jetson talks to the ESP32s over serial using a chunked protocol with acknowledgments and XOR checksums.

## Tech Stack

C++, Python, ZED SDK, ESP32, Jetson Nano, LoRa

## Project Structure

```text
rover/
├── mapping.cpp     # stereo depth → occupancy grid
├── control.cpp     # path following and motor commands
├── esp_comm.cpp    # serial protocol with the ESP32s
└── main.cpp        # main sense-plan-act loop
base_station/
├── map_dis.py      # map display
├── path_planning.py
└── main_base.py

```

<img width="500" height="600" alt="IMG_9135" src="https://github.com/user-attachments/assets/96b3e499-1adc-4f64-90f1-4a02b61c6626" />
