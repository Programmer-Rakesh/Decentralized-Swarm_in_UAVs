## Decentralized UAV Swarm GCS | Multi-Agent Drone Coordination

<img src="Media/image1.png" align="right" width="42%" alt="UAV Swarm">

**Started:** 15 September 2026

**Goal:** Coordinate multiple simulated UAVs through individual swarm agents and a custom Ground Control Station (GCS).

### Built with

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Simulation-FF6F00?style=for-the-badge)
![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-0A5FFF?style=for-the-badge)
![MAVLink](https://img.shields.io/badge/MAVLink-Protocol-2EA043?style=for-the-badge)
![Raspberry Pi](https://img.shields.io/badge/Raspberry_Pi-Companion-A22846?style=for-the-badge&logo=raspberrypi&logoColor=white)

<br clear="right">

## 📑 Table of Contents

- [Overview](#-overview)
- [Simulation Pipeline](#simulation-pipeline)
- [End-to-End Operational Mission Flow](#-end-to-end-operational-mission-flow)
- [Project Demonstration](#project-demonstration)
- [Swarm Coordination Methods](#swarm-coordination-methods)
- [System Architecture](#system-architecture)
- [Technology Stack](#technology-stack)
- [Swarm Communication Pipeline](#-swarm-communication-pipeline)
- [Hardware Implementation Pipeline (3-Drone Reference Build)](#-hardware-implementation-pipeline-3-drone-reference-build)
- [Development Status](#-development-status)
- [Project Video](#project-video)

---

## 📌 Overview

A multi-UAV simulation project exploring **decentralized coordination, formation management, and cooperative movement**. It combines ROS 2 Humble, Gazebo, ArduPilot SITL, MAVLink, and a custom GCS.

Each swarm agent manages its own simulated UAV and exchanges state information with other agents. The GCS is used to configure missions and monitor the swarm.

The architecture is designed to operate seamlessly in simulation (`ArduPilot SITL + Gazebo`) and transition directly onto physical multi-rotor hardware powered by **Pixhawk/Cube flight controllers** and **Raspberry Pi companion computers**.

---

## Simulation Pipeline

The system connects the GCS, swarm agents, ArduPilot SITL, and Gazebo.

<p align="center">
  <img src="Media/simulation_pipeline.svg" alt="UAV Swarm Simulation Pipeline" width="850">
</p>

### How it works

1. **Configure mission:** Select UAVs and set formation (`Polygon`, `Wedge`, `Line`, or `Column`), spacing, altitude, speed, and route in the GCS.
2. **Distribute mission:** The GCS sends mission data to available agents through the custom UDP swarm bus.
3. **Coordinate agents:** Agents exchange peer-state information over UDP and update their movement references.
4. **Control vehicles:** Each agent uses Pymavlink and MAVLink to send commands to its own ArduPilot SITL instance and receive telemetry.
5. **Simulate flight:** ArduPilot SITL interacts with Gazebo, which simulates vehicle movement and the environment.
6. **Monitor swarm:** Agent states and vehicle telemetry are used by the GCS to display swarm status, live formation spacing, and safety alerts.

### Communication summary

| Link | Technology | Purpose |
|---|---|---|
| GCS ↔ swarm agents | Custom UDP swarm bus | Mission distribution, RTL/abort triggers, and status |
| Agent ↔ agent | UDP | Peer-state exchange and coordination |
| Agent ↔ ArduPilot SITL | MAVLink via Pymavlink | Vehicle commands and telemetry |
| ArduPilot SITL ↔ Gazebo | SITL–Gazebo integration | Simulated vehicle and state exchange |
| GCS ↔ ArduPilot SITL | MAVLink | Direct telemetry and supported GCS commands |

> **Implementation note:** The described code uses a custom UDP bus and Pymavlink; it does not use MAVROS. The exact SITL–Gazebo transport depends on the simulation configuration.

---

## 🔁 End-to-End Operational Mission Flow

From operator planning on the GCS to synchronized takeoff, formation transit, mid-mission safety intervention (`ABORT MISSION` / `RTL`), and sequential home landing:

```mermaid
flowchart TD
    A["Pre-Flight & Link Check (GCS + Agents Online)"] --> B["Mark Waypoints & Select Formation (Shape + Spacing d)"]
    B --> C["Press AUTO MODE (Mission Broadcast to Swarm)"]
    C --> D["PREP: Switch to GUIDED, Arm & Takeoff to Target Altitude"]
    D --> E["WAIT: Hover Until All Drones Reach Flight Altitude"]
    E --> F["FORM: Align Into Selected Shape (Polygon / Wedge / Line / Column)"]
    F --> G["TRANSIT: Coordinated Flight Along Waypoints"]
    G --> H{"Operator Action or Arrival?"}
    H -- "Destination Reached" --> I["SETTLE & DONE: Hold Formation Overhead"]
    H -- "ABORT MISSION Pressed" --> J["BRAKE Hold: Freeze All Drones In Place"]
    J -- "RTL Pressed" --> K["Resume GUIDED & Climb +5m Safety Margin"]
    H -- "RTL Pressed Mid-Flight" --> K
    I -- "RTL Pressed" --> K
    K --> L["Return Together in Formation to Launch Area Center"]
    L --> M["Sequential Layered Landing (One-by-One Onto Original Home H1..Hn)"]
```

---

## Project Demonstration

### 1. Ground Control Station

<p align="center">
  <img src="Media/Gcs.png" width="900" alt="Decentralized UAV Swarm Ground Control Station">
</p>

The custom GCS provides mission configuration, swarm monitoring, and simulation management — featuring selectable satellite/terrain map layers (`Google Satellite`, `Esri World Imagery`, `OpenTopoMap`), per-drone attitude & heading HUD dials, `SIM` / `TELE` link controls, waypoint marking (`MARK WAYPOINTS`, `CLEAR MARKS`, `FLY MARKED WPS`), 3D/Gazebo viewport controls, and one-click flight actions (`GUIDED`, `ARM`, `DISARM`, `TAKEOFF`, `AUTO MODE`, `LAND`, `RTL`, `ABORT MISSION`, `SWARM NAV`, `VISUAL ODO`, `FAILSAFE`).

### 2. Swarm Agent Interface (`SWARM NAV`)

<p align="center">
  <img src="Media/7_Drones.png" width="900" alt="Multi-UAV Swarm Agent Interface">
</p>

Individual agents manage their vehicle state and formation references, supporting coordinated movement and formation-error correction. The **`SWARM NAV`** slide-in panel displays active agents online (`7/7`), live inter-agent message throughput (`420 messages/s`), mission stage progression (`PREP -> WAIT -> FORM -> TRANSIT -> SETTLE -> DONE`), real-time top-down formation spacing, and ground home markers (`H1`–`H7`).

<p align="center">
  <img src="Media/3_Drones.png" width="900" alt="Multi-Drone Formation Diagnostics and Failsafe Hold">
</p>

**Formation Diagnostics & Failsafe Hold View:** Real-time edge/diagonal spacing verification (`10.0 m`, `14.2 m`), per-drone flight mode status (`BRAKE` / `GUIDED`), and home-point retention (`H1`–`H4`) during mid-mission halts and recovery tests.

### 3. Multi-UAV Simulation in Gazebo

<p align="center">
  <a href="https://youtu.be/cAJDP-TjUQA">
    <img src="https://img.youtube.com/vi/cAJDP-TjUQA/maxresdefault.jpg" width="900" alt="Multi-UAV Swarm Simulation in Gazebo">
  </a>
</p>

<p align="center">
  **▶️ [Watch the full simulation on YouTube](https://youtu.be/cAJDP-TjUQA)**
</p>

---

## Swarm Coordination Methods

The current project explores the following methods. Their exact behaviour depends on the agent implementation.

| Method | Role |
|---|---|
| **Permutation-based formation-slot assignment** | Evaluates possible UAV-to-slot assignments and selects a low-cost assignment. |
| **Neighbour-based reference coordination** | Uses information from neighbouring agents to update movement references. |
| **Circular-mean heading coordination** | Averages heading angles correctly around the 0°/360° boundary. |
| **Formation-error-based speed scaling** | Adjusts reference speed in response to formation-position error. |
| **Turn-rate and rotation compensation** | Accounts for formation rotation while the swarm changes direction. |
| **PI-like formation-slot control** | Uses position error to generate corrective movement adjustments. |

### 📚 Research References

These open-access papers provide background for the coordination methods explored in this project.

1. **Distributed UAV Swarm Coordination**  
   *Distributed coordinated control scheme of UAV swarm based on heterogeneous roles* (2022).  
   [Read the full paper — Open Access](https://doi.org/10.1016/j.cja.2021.01.014)  
   **Relevance:** Distributed coordination and formation control for UAV swarms.

2. **Consensus-Based Formation Control**  
   *UAV Formation Obstacle Avoidance Control Algorithm Based on Improved Artificial Potential Field and Consensus* (2021).  
   [Read the full paper — Open Access](https://link.springer.com/article/10.1007/s42405-021-00407-6)  
   **Relevance:** Neighbour-based coordination and consensus for formation control.

3. **Decentralized Formation and Collision Avoidance**  
   Kuriki, Y., & Namerikawa, T. (2015). *Formation Control with Collision Avoidance for a Multi-UAV System Using Decentralized MPC and Consensus-Based Control.*  
   [Read the full paper — Open Access](https://doi.org/10.9746/jcmsi.8.285)  
   **Relevance:** Related approaches to decentralized formation control and collision avoidance.

4. **Assignment Problem — Hungarian Method**  
   Kuhn, H. W. (1955). *The Hungarian Method for the Assignment Problem.*  
   [Read the free PDF](https://www.math.utoronto.ca/mccann/1855/KuhnNRL55.pdf)  
   **Relevance:** Foundational work on minimum-cost assignment. The paper describes the Hungarian method, which is a potential alternative to the project's permutation-based assignment.

> **Note:** These papers are related research, not claims that their complete algorithms have been implemented in this project.

### Formation error analysis

<p align="center">
  <img src="Media/left.png" width="49%" alt="Formation Error Before Correction">
  <img src="Media/right.png" width="49%" alt="Formation Error After Correction">
</p>

<p align="center">
  <b>Before correction</b>
  &emsp;&emsp;&emsp;&emsp;
  <b>After correction</b>
</p>

The graphs compare formation error before and after correction.

### Coordination sequence

```text
Formation-slot assignment
          ↓
Neighbour-based reference coordination
          ↓
Circular-mean heading coordination
          ↓
Formation-error-based speed scaling
          ↓
Turn-rate / rotation compensation
          ↓
Formation-slot correction
          ↓
Updated agent references and control outputs
```

> **Note:** This is a conceptual sequence; the runtime call order may differ.

---

## System Architecture

```text
                 ┌──────────────────────────┐
                 │  Ground Control Station  │
                 │          (GCS)           │
                 └────────────┬─────────────┘
                              │
                         MAVLink / UDP
                              │
                ┌─────────────┴─────────────┐
                │                           │
        ┌───────▼────────┐          ┌───────▼────────┐
        │ ArduPilot SITL │          │ ArduPilot SITL │
        │   Vehicle 1    │          │   Vehicle 2    │
        └───────┬────────┘          └───────┬────────┘
                │                           │
        ┌───────▼────────┐          ┌───────▼────────┐
        │  Swarm Agent 1 │◄────────►│  Swarm Agent 2 │
        │  Agent Logic   │          │  Agent Logic   │
        └────────────────┘          └────────────────┘
                │                           │
                └─────────────┬─────────────┘
                              │
                       Additional Agents

                    Gazebo Simulation
```

```mermaid
flowchart TB
    subgraph GCS["Ground Control Station (GCS Laptop)"]
        UI["GCS Dashboard (Map, Gauges, SWARM NAV, Failsafes)"]
    end

    subgraph D1["Drone 1 Stack (SYSID 1)"]
        A1["Swarm Agent 1 (UDP :15001)"]
        FC1["ArduCopter 1 (SITL / Pixhawk)"]
        A1 <-->|"MAVLink (TCP / UART)"| FC1
    end

    subgraph D2["Drone 2 Stack (SYSID 2)"]
        A2["Swarm Agent 2 (UDP :15002)"]
        FC2["ArduCopter 2 (SITL / Pixhawk)"]
        A2 <-->|"MAVLink (TCP / UART)"| FC2
    end

    subgraph D3["Drone 3 Stack (SYSID 3)"]
        A3["Swarm Agent 3 (UDP :15003)"]
        FC3["ArduCopter 3 (SITL / Pixhawk)"]
        A3 <-->|"MAVLink (TCP / UART)"| FC3
    end

    UI <-->|"Mission / RTL / Abort & Status (UDP :15000)"| A1
    UI <-->|"Mission / RTL / Abort & Status (UDP :15000)"| A2
    UI <-->|"Mission / RTL / Abort & Status (UDP :15000)"| A3

    A1 <-->|"Peer-to-Peer Swarm Bus (UDP)"| A2
    A2 <-->|"Peer-to-Peer Swarm Bus (UDP)"| A3
    A1 <-->|"Peer-to-Peer Swarm Bus (UDP)"| A3
```

> **Architecture note:** This is a conceptual overview. Refer to the communication table above for the links described by the current implementation.

---

## Technology Stack

| Technology | Purpose |
|---|---|
| ROS 2 Humble | Robotics middleware |
| Gazebo | UAV simulation environment |
| ArduPilot / ArduPilot SITL | Flight controller firmware & software-in-the-loop simulation |
| MAVLink / Pymavlink / `mavlink-router` | Vehicle commands, telemetry, and multi-endpoint stream routing |
| Python | Agent logic, GCS interface, and supporting software |
| UDP & `802.11s` / `batman-adv` | Communication between software components & multi-Pi wireless IP mesh |
| Raspberry Pi + Pixhawk / Cube | Onboard companion computing & physical flight controller hardware |

---

## 🔄 Swarm Communication Pipeline

<p align="center">
  <img src="Media/swarm_communication_pipeline.svg" alt="Decentralized UAV Swarm Communication Pipeline" width="100%">
</p>

---

## 🚁 Hardware Implementation Pipeline (3-Drone Reference Build)

To deploy this platform from ArduPilot SITL onto **3 real quadrotors**, each aircraft carries an onboard **Raspberry Pi companion computer** connected locally to its **Flight Controller (Pixhawk / Cube)**, executing the same agent logic onboard without depending on continuous ground-PC control during flight.

### 1. Network Topologies (Topology A vs. Topology B)

| Topology | Ground-to-Air Link | Inter-Drone Link | Best Use Case |
|---|---|---|---|
| **Topology A (Unified IP Mesh)** | Ground laptop + all 3 Pis share one wireless IP mesh | Same wireless IP mesh (`10.0.0.x`) | Long-range IP mesh radios (e.g., Doodle Labs, Microhard, high-power Wi-Fi mesh) |
| **Topology B (Ground-to-Drone-1 Relay + Pi-to-Pi Mesh)** | **1 long-range telemetry link** connects Laptop ↔ **Drone 1's Pi** | Dedicated **Pi-to-Pi IP mesh** via external USB Wi-Fi adapters + high-gain antennas | Minimizing ground hardware cost while keeping fast 10 Hz Pi-to-Pi swarm coordination |

> **Why Ground Telemetry Connects to Raspberry Pi 1 (not directly to FC 1) in Topology B:**  
> Flight controllers only speak **MAVLink**, whereas swarm coordination runs over **UDP peer packets (`mission`, `state`, `rtl`, `stop`)**. Connecting the ground telemetry module to **Raspberry Pi 1** lets Pi 1 distribute GCS commands across the Pi-to-Pi mesh to Drones 2 & 3 while routing local MAVLink commands directly to FC 1 over UART.

---

### 2. Complete Hardware Pipeline Diagram (Topology B)

```mermaid
flowchart LR
    GCS["Ground Laptop (GCS)"] <-->|"USB / Eth"| GR["Long-Range Telemetry (Ground)"]
    GR <==>|"Long-Range RF Link"| AR["Long-Range Telemetry (Air - Drone 1 Only)"]
    AR <-->|"USB / UART / Eth"| PI1

    subgraph DRONE1["Drone 1 (SYSID = 1)"]
        PI1["Raspberry Pi 1 (Agent + Relay Bridge + Mesh Dongle)"] <-->|"TELEM2 UART 921600"| FC1["Pixhawk / Cube FC 1"]
        RC1["Safety RC RX 1"] --> FC1
    end

    subgraph DRONE2["Drone 2 (SYSID = 2)"]
        PI2["Raspberry Pi 2 (Agent + Mesh Dongle)"] <-->|"TELEM2 UART 921600"| FC2["Pixhawk / Cube FC 2"]
        RC2["Safety RC RX 2"] --> FC2
    end

    subgraph DRONE3["Drone 3 (SYSID = 3)"]
        PI3["Raspberry Pi 3 (Agent + Mesh Dongle)"] <-->|"TELEM2 UART 921600"| FC3["Pixhawk / Cube FC 3"]
        RC3["Safety RC RX 3"] --> FC3
    end

    PI1 <==>|"Pi-to-Pi IP Mesh (External Wi-Fi Dongle + 5dBi Antenna)"| PI2
    PI2 <==>|"Pi-to-Pi IP Mesh (802.11s / Ad-Hoc)"| PI3
    PI1 <==>|"Pi-to-Pi IP Mesh (802.11s / Ad-Hoc)"| PI3
```

---

### 3. Component Bill of Materials (BOM — 3 Drones + Ground)

| Subsystem | Component | Recommended Specification | Qty | Purpose |
|---|---|---|---|---|
| **Airframe & Propulsion** | Quadrotor Frame, Motors, ESCs, Props | 450–550 mm frame, 4S/6S LiPo power train | 3 sets | Physical lift platform with payload space for Pi & mast antennas |
| **Flight Controller** | Pixhawk 4 / 6C / Cube Orange | ArduCopter firmware (`SYSID_THISMAV = 1, 2, 3`) | 3 | Attitude stabilization, EKF3 state estimation, GPS hold |
| **Companion Computer** | Raspberry Pi 4B / Pi 5 / Zero 2 W | Linux OS, Python 3, `pymavlink`, `mavlink-routerd` | 3 | Runs autonomous swarm agent on boot (`systemd`) |
| **Companion Power** | Dedicated 5V 3A–5A UBEC | Regulated 5V DC from main battery PDB | 3 | Isolated Pi power to prevent voltage sags from Wi-Fi TX bursts |
| **Position & Heading** | GNSS + Magnetometer Module | u-blox M9N / M10 GPS + external compass mast | 3 | Accurate outdoor lat/lon positioning & yaw alignment |
| **Pi-to-Pi Mesh Radio** | External-Antenna USB Wi-Fi Adapter | Linux mesh chipset (e.g., MT7612U / RTL8812AU) + `5 dBi` omni antenna | 3 *(+1 if Topology A)* | Extends inter-drone IP range from ~50 m (PCB Wi-Fi) to **500 m – 1.5 km+** |
| **Ground-to-Air Link** | Long-Range Telemetry Pair | **IP Link** (SIYI HM30 / Herelink / Ubiquiti Bridge) **or** **Serial RF** (RFD900x / 915 MHz w/ Pi 1 relay) | 1 pair | Links Ground Laptop to Drone 1's Pi (Topology B) or full mesh |
| **Manual Safety Link** | RC Transmitter & Receivers | ExpressLRS (ELRS) / TBS Crossfire RX per drone | 1 TX + 3 RX | Instant hardware pilot switch override (`LOITER` / `BRAKE` / `RTL`) |

---

### 4. Flight Controller to Raspberry Pi Wiring & Parameters

#### Physical Wiring (`Pixhawk TELEM2` ↔ `Raspberry Pi 40-Pin GPIO`)

```text
  Pixhawk TELEM2 (6-pin JST-GH)               Raspberry Pi 40-Pin Header
  ─────────────────────────────               ──────────────────────────
  Pin 1 (+5V)  ─────── [ DO NOT CONNECT ]     (Power Pi via dedicated 5V 5A BEC!)
  Pin 2 (TX)   ─────────────────────────────► Pin 10 (GPIO 15 / RXD)
  Pin 3 (RX)   ◄───────────────────────────── Pin 8  (GPIO 14 / TXD)
  Pin 6 (GND)  ────────────────────────────── Pin 6  (GND — Common Ground)
```

> **Critical Power Rule:** Never draw Raspberry Pi power from Pixhawk `TELEM` `+5V`. High-gain USB Wi-Fi adapters pull transient current spikes that can brown out the flight controller. Always use a dedicated 5V UBEC wired to the PDB with common ground.

#### ArduCopter Configuration Parameters

| Parameter | Drone 1 | Drone 2 | Drone 3 | Purpose |
|---|---|---|---|---|
| `SYSID_THISMAV` | `1` | `2` | `3` | Unique MAVLink ID per aircraft |
| `SERIAL2_PROTOCOL` | `2` | `2` | `2` | Enable MAVLink 2 on `TELEM2` |
| `SERIAL2_BAUD` | `921` | `921` | `921` | 921,600 bps high-speed serial link |
| `BRD_SER2_RTSCTS` | `0` | `0` | `0` | 3-wire UART mode (`TX`, `RX`, `GND`) |
| `ARMING_CHECK` | `1` | `1` | `1` | Keep full pre-arm GPS/EKF checks active |

#### Onboard Companion Software Stack (Per Raspberry Pi)

1. **`mavlink-routerd`:** Claims `/dev/serial0` (`921600` baud) and splits MAVLink simultaneously to `127.0.0.1:14550` (for the local swarm agent) and to the GCS laptop (for live map/telemetry display).
2. **Swarm Agent Service (`systemd`):** Launches automatically on boot, binds to the `wlan1` IP mesh using a peer IP table instead of `127.0.0.1`, and exchanges `10 Hz` swarm state packets across Pis.
3. **`chrony` Time Sync:** Synchronizes clocks across all 3 Raspberry Pis so packet-age checks and logs remain aligned.
4. **Pi 1 Relay / Bandwidth Guard (Topology B with Serial RF):** If a lower-bandwidth serial RF link (e.g., RFD900x / SiK) is used between Laptop and Drone 1, Pi 1 keeps **Pi-to-Pi mesh traffic at full 10 Hz** while down-sampling GCS display telemetry to ~2 Hz and forwarding `AUTO`, `ABORT`, and `RTL` commands immediately.

---

### 5. RF Range Extension & Frequency Separation Plan

Standard Raspberry Pi onboard PCB Wi-Fi drops out around **30–80 m** outdoors due to carbon-fiber occlusion and low antenna gain. Mounting external **RP-SMA 5 dBi omnidirectional antennas** vertically (under landing gear or on a top mast) paired with **802.11s + B.A.T.M.A.N.-adv multi-hop mesh** extends reliable Pi-to-Pi IP range to **500 m – 1.5+ km**.

To prevent radio self-interference (especially on Drone 1 carrying three radios), separate the operating frequency bands:

| Link | Frequency Band | Recommended Hardware | Typical Outdoor Range |
|---|---|---|---|
| **Pilot Safety RC Override (x3)** | **2.4 GHz** *(or 915/868 MHz)* | ExpressLRS 2.4 GHz (or Crossfire 915 MHz) | 2–10+ km |
| **Ground ↔ Drone 1 Telemetry** | **915 / 868 MHz** *(or 5.8 GHz)* | RFD900x (Serial + Pi 1 bridge) or SIYI HM30 (IP Link) | 5–20+ km |
| **Pi 1 ↔ Pi 2 ↔ Pi 3 IP Mesh** | **5 GHz** *(or 2.4 GHz)* | MT7612U USB adapter + 5 dBi omni + `802.11s` / `bat0` | 500 m – 1.5 km |

---

### 6. Hardware Bring-Up & Field Testing Sequence

```mermaid
flowchart LR
    S1["1. Bench Test (No Props): Verify UART MAVLink & Mesh Ping"] --> S2["2. Ground Dry Run: Check 3/3 Online in SWARM NAV & GPS Fix"]
    S2 --> S3["3. Wide-Spacing Maiden Flight (d >= 8m, Alt 8-10m)"]
    S3 --> S4["4. Full Waypoint, Mid-Flight Abort & Sequential RTL Test"]
```

1. **Bench Verification (Propellers Removed):** Power all 3 Pis and FCs, verify `ping` across `10.0.0.1`–`10.0.0.3`, and confirm all 3 drones report online inside `SWARM NAV`.
2. **Outdoor Pre-Arm Check:** Place drones **6–10 m apart**, wait for 3D GPS lock (`HDOP < 1.5`) and healthy EKF status, and test manual RC safety override switches (`BRAKE` / `LOITER` / `RTL`) on each aircraft.
3. **First Swarm Flight:** Start with conservative parameters (`alt = 8–10 m`, `spacing = 8–10 m`, `speed = 2–3 m/s`) on a short 2-waypoint route before validating mid-flight `ABORT MISSION` and `RTL` home recovery.

---

## 🚧 Development Status

This is an ongoing individual R&D project focused on multi-UAV simulation, formation management, agent coordination, GCS integration, and hardware companion-computer deployment.

**Potential future work**
- Hungarian-algorithm-based formation assignment
- Improved distributed coordination and formation control
- Inter-UAV collision avoidance and cooperative navigation
- More scalable multi-agent architectures
- Integration with physical UAV hardware

These are planned exploration areas, not claims of currently implemented features.

---

## Project Video

[▶️ Multi-UAV Swarm Simulation](https://youtu.be/cAJDP-TjUQA)

> **Source code:** The repository's source code is not currently public while development continues. Selected implementation details are omitted to protect project intellectual property.
