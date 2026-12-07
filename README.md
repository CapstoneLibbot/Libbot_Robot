# LiBot - Autonomous Library Robot (Raspberry Pi Client)

## Gazebo map in Dispatch

Start the backend and frontend, then launch the ROS simulation with
`ros2 launch libot_bringup simulation_navigation.launch.py backend_url:=http://<backend-host>:5205 autostart_navigation:=true`.
The backend URL must be reachable from the ROS environment for camera and image
uploads (inside a container, `127.0.0.1` refers to that container). Robot
commands, telemetry, maps and workflow JSON use MQTT over TLS on port 8883.
Dispatch polls the SIM map and shows the latest occupancy grid. If it says it is
waiting for a map, check that the map server is publishing `/map` and the SIM
runtime is connected to the MQTT broker.

## Autonomous SLAM exploration

On a physical robot, the operator map page can start autonomous mapping through
the runtime gateway. The gateway launches
`ros2 launch libot_bringup autonomous_mapping.launch.py`; this starts SLAM,
Nav2 against SLAM's live map, and a frontier explorer that navigates to free
areas beside unknown cells. The gateway already owns the hardware bringup, so
the mapping launch uses `use_hardware:=false`. The explorer stops issuing goals
after three successive map updates contain no usable frontier; the operator
can then save the current map or stop the mapping session.

![Python Version](https://img.shields.io/badge/python-3.8%2B-blue)
![Platform](https://img.shields.io/badge/platform-Raspberry%20Pi%204-cc2244)
![License](https://img.shields.io/badge/license-MIT-green)

## 📖 Table of Contents
- [About the Project](#-about-the-project)
- [System Architecture](#-system-architecture)
- [Supported Step-Types](#-supported-step-types)
- [Project Structure](#-project-structure)
- [Getting Started](#-getting-started)
  - [Prerequisites](#prerequisites)
  - [Installation](#installation)
- [Usage (How to Run)](#-usage-how-to-run)
- [Testing (Simulating Backend)](#-testing-simulating-backend)
- [Contributing](#-contributing)

## 📖 About the Project
**LiBot (Autonomous Library Robot for Book Search and Bookshelf Inventory Management)** is an intelligent robotics system designed to assist readers and librarians in a library environment[cite: 1]. 

This repository contains the **Client Application** running on the robot's **Raspberry Pi**. Instead of having hardcoded behaviors, the robot acts as a **Dynamic Workflow Engine**[cite: 2]. It maintains an authenticated MQTT connection with the centralized **.NET Backend**[cite: 1]. Commands, telemetry, maps, job updates and workflow JSON use MQTT; camera streams and image evidence use HTTP. Set `LIBOT_MQTT_*` in `.env` and copy the broker CA certificate to `mqtt-ca.crt` before starting Compose. The backend uses the `backend` user, while physical and simulated runtimes use `real` and `sim` with their own passwords.

## 🏗️ System Architecture

After a successful physical workflow, the robot returns to the active map's wait point. Configure one active endpoint named `WAIT`/`WAIT POINT`, or one active endpoint of type `PARK`. A named wait endpoint takes precedence. Failed, cancelled, simulated, and charger workflows do not trigger this return.

When an operator sets the physical robot's initial pose, AMCL must first report a stable localization and Nav2 must become ready. The robot then automatically navigates to the active map's `WAIT` endpoint, falling back to its unique `PARK` endpoint. Set the initial pose to the robot's actual current position and heading; it is an estimate for localization, not a request for the robot to find its position globally.

1. **MQTT Communication Layer:** Subscribes to robot commands and sends command replies, telemetry, maps, workflow events and operation RPCs to the .NET server[cite: 1].
2. **Workflow Engine:** Parses the JSON array of steps, manages state (Context), handles branching logic (IF/ELSE), and executes the tasks[cite: 2].
3. **Hardware Abstraction Layer (HAL):** Connects the software logic to physical components like ROS/Nav2 (Navigation), Cameras (Barcode/RFID scanning), Speakers (TTS), and Touch Displays.

## ⚙️ Supported Step-Types
The engine is built around standardized atomic step-types to ensure maximum flexibility[cite: 2]:
*   `MOVE`: Navigates the AMR to a specific 2D map coordinate or endpoint[cite: 2].
*   `SCAN`: Captures barcode or RFID data using hardware sensors[cite: 2].
*   `PROCESS_DATA`: Executes internal logic, data matching, or API calls[cite: 2].
*   `EVALUATE`: Checks runtime conditions for workflow branching[cite: 2].
*   `DISPLAY`: Updates the robot's interactive UI screen[cite: 2].
*   `WAIT`: Pauses execution waiting for hardware triggers or user touch events[cite: 2].
*   `NOTIFY`: Broadcasts voice announcements (TTS) or sends WebSocket alerts to librarians[cite: 2].

## 📁 Project Structure
```text
libot_pi/
├── main.py                     # Application entry point (starts MQTT by default)
├── config/                     
│   └── settings.json           # Configurations (IP, Port, Hardware config)
├── core/                       
│   ├── mqtt_transport.py        # MQTT command, event, telemetry and RPC transport
│   ├── workflow_engine.py      # Parses and executes the JSON workflow
│   └── context.py              # Manages data passing between runtime steps
├── steps/                      # Implementations of atomic step-types
│   ├── move.py                 
│   ├── scan.py
│   ├── evaluate.py             
│   └── ...                 
├── hardware/                   # Hardware Abstraction Layer (HAL)
│   ├── navigation.py           # ROS / Motor controllers integration
│   ├── barcode_scanner.py      # Camera / Sensor controllers
│   └── ...               
└── requirements.txt            # Python dependencies
```

## MQTT setup

On the backend host, generate the broker CA, server certificate and three
passwords with `Libbot_BE/scripts/setup-mqtt-broker.sh`. Use the public DNS name
the robot will connect to, then copy `.mqtt/certs/ca.crt` to this repository as
`mqtt-ca.crt`. Copy `.env.example` to `.env` and set the `real` and `sim`
passwords entered during setup. Start the Mosquitto broker with the backend
deployment and launch this robot's Compose profile. Keep the CA private key,
broker key and password file on the backend host.

From this repository root, start the profile you need:

```sh
docker compose -f docker/compose.yaml --profile simulation up --build
docker compose -f docker/compose.yaml --profile hardware up --build
```

Run only the relevant command. The simulator and physical robot use separate
MQTT usernames and passwords.

