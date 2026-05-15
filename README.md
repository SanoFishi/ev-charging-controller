# EV Charging Controller Simulator

A fully working **Electric Vehicle Charging Controller (EVCC)** simulator written in **Go** — built as a technical assessment project to demonstrate backend systems thinking, state machine design, and safety logic.

## Overview

Simulates a real EV charger controller with CAN bus communication, multi-phase charging logic, fault detection, and a live web dashboard.

---

## Features

### Charging State Machine
```
Discharge (100% → 20%) → Fast Charge (20% → 80%) → Slow Charge (80% → 100%) → Full
```
- **Hysteresis at 20%** (19.5% ON / 21.0% OFF) prevents oscillation
- Automatic phase transitions based on battery level
- ETA calculation for each phase

### Simulated CAN Communication
- 29-bit CAN ID construction: `PROTNO(0x160)<<20 | POWERTYPE<<16 | DST<<8 | SRC`
- `0x30` Start/Stop commands
- `0x23` Set Voltage/Current commands (24-bit big-endian)

### Safety System
| Condition | Behavior | Recovery |
|-----------|----------|----------|
| Alarm bit set (11,13,17,19) | Immediate stop + safety latch | Manual `/on` |
| Manual OFF | Full pause (no discharge/charge) | `/on` resumes |
| Battery ≤ 19.5% | Auto ON (if armed) | — |
| Battery = 100% | Auto OFF → discharge | Auto |

### HTTP REST API
| Endpoint | Method | Description |
|----------|--------|-------------|
| `/status` | GET | JSON: battery %, phase, ETA, alarms |
| `/on` | POST | Clear latch + start charging |
| `/off` | POST | Full pause |
| `/alarm?mask=0x20000` | POST | Inject fault bitmask for testing |

### Web Dashboard
Real-time progress bar, phase indicator, status badges, and control buttons served from `/static/index.html`.

### CSV Logging
Every second: `time, level, phase, status, eta, alarm_mask, note` → `logs.csv`

---

## Run

```bash
go run . -dstAddr=1 -dischargeSec=30 -fastSec=20 -slowSec=20
```

Open **http://localhost:8080**

### Test the safety system
```bash
# Inject overvoltage fault (bit 17)
curl -X POST localhost:8080/alarm?mask=0x20000

# Clear latch and resume
curl -X POST localhost:8080/on

# Pause everything
curl -X POST localhost:8080/off
```

---

## Architecture

```
┌─────────────────┐
│    Web UI       │  http://localhost:8080
│  (index.html)   │
└────────┬────────┘
         │ HTTP / JSON polling
┌────────┴────────┐
│  Go HTTP Server │  /status /on /off /alarm
└────────┬────────┘
         │
┌────────┴────────┐
│ Simulation Core │  Battery state machine
│  - Phase logic  │  Safety latch / alarms
│  - Hysteresis   │  Concurrent-safe (mutex)
│  - CSV logging  │
└────────┬────────┘
         │
┌────────┴────────┐
│ Simulated CAN   │  0x30 START/STOP
│   Interface     │  0x23 SET V/I
└─────────────────┘
```

---

## Tech Stack

- **Language:** Go (zero external dependencies)
- **Concurrency:** goroutines + `sync.Mutex` for thread-safe state
- **Transport:** HTTP REST API + static file server
- **Logging:** CSV via `encoding/csv`
- **Cross-platform:** runs on Windows, macOS, Linux

---

## Next Steps (real integration)

- Replace simulated CAN with SocketCAN / PCAN driver
- Add real voltage/current readings (`0x03`, `0x08` commands)
- Multi-charger config via YAML
- Prometheus `/metrics` endpoint
- Unit tests for phase transitions and safety latch
