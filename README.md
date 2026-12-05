# AI-Enabled Disaster Response UAV

A quadcopter built for **Smart India Hackathon** to carry supplies into disaster zones. It has on-board vision so it can back away from obstacles by itself.

## System

```
 USB camera ─► Raspberry Pi (companion computer)
                 ├─ YOLO11n object detection
                 ├─ frame-by-frame size comparison ─► avoid / safe
                 └─ MAVLink velocity commands
                          │ USB cable (or TELEM2 UART)
                          ▼
                 Pixhawk flight controller (ArduCopter)
                          ▼
                 ESCs / motors
```

- **Pixhawk** handles stabilisation, GPS and mission flying. Missions were planned in Mission Planner / QGroundControl.
- **Raspberry Pi** runs the AI and talks to the Pixhawk over MAVLink.

## How the obstacle avoidance works

There's one camera and no depth sensor, so distance is inferred from **how big an object looks and how fast it grows**:

1. YOLO detects objects in each frame, and the **largest** one is treated as the obstacle.
2. Its box area is recorded as a fraction of the frame.
3. Each new frame is compared with the frames before it:
   - **Too close:** the object fills more than 50% of the frame.
   - **Approaching fast:** its area grew by more than 1.6× in the last 8 frames, even while it's still small. This is the "looming" cue that animals use too.
4. If either is true, the Pi commands a **backward velocity in the body frame**, so "back" is always away from the camera. After a few clear frames it commands a hover again. The hysteresis stops it from oscillating.

Safety: by default the script acts only when the pilot has already put the drone in GUIDED mode. Otherwise it just warns. `--allow-mode-switch` lets it switch modes, but only use that with a safety pilot.

## Run it

```bash
pip install -r requirements.txt

python main.py --dry-run                                # bench test, no drone
python main.py --connect /dev/ttyACM0                   # Pixhawk over USB
python main.py --connect /dev/serial0 --baud 57600      # Pixhawk TELEM2 over GPIO UART
python main.py --connect /dev/ttyACM0 --headless        # in flight, no video window
```

Test in ArduPilot SITL before flying: `--connect udp:127.0.0.1:14550`.

## Tests

```bash
python -m pytest -q
```

The tests check the avoidance logic with simulated object sizes: static objects, large objects, fast approach and hysteresis.

## Structure

```
uav/detector.py      # YOLO, largest object
uav/avoidance.py     # size + growth comparison, hysteresis
uav/flight.py        # pymavlink control (body-frame velocity), dry-run stub
main.py              # camera loop, latest-frame worker thread
original/            # the script as run at the hackathon
```

`original/sih_hackathon.py` is the code we ran at the hackathon. The rest is the 2026 cleanup. That cleanup moved to pymavlink, switched to body-frame velocity, used one detection thread instead of one per frame, added the growth test and safety checks, and added unit tests.
