# Paddy weeding robot · A four-link arm on a Wi-Fi rover

**In Gazebo, the robot pulled 40 of 42 reachable weeds without hitting a rice plant.** The controller flagged all five empty grasps by checking pull load. In a separate test, the robot stopped 1.1 seconds after losing Wi-Fi.

From November 2020 to April 2021 I led the four-person team that built the original robot. Our 2021 field test recorded 87% weed detection. I designed the four-link arm and lugged-wheel chassis in SolidWorks. For the 2026 rebuild, I reused the team’s CAD and rewrote the ESP32 control software in C++17.

The phone app detects weeds in the camera feed. The controller drives along the row and uses inverse kinematics to position the arm. The new firmware runs in the simulation loop and has only been compile-checked for the ESP32.

[Background](#background) · [Results](#results) · [Running it](#running-it) · [Case study](https://das2905.github.io/projects/paddy-weeding-robot.html) · [All projects](https://github.com/Das2905)

![robot in the simulated paddy](docs/img/robot_in_paddy.jpg)

**Videos** (Sim, 3x speed). Left: a camera following the robot and looking down at the crop; pulled weeds stay in the
green basket on the deck. Right: the robot camera feed with the phone's detections, the weed map counts, empty
grasps and the last pull load. Neither field was used to train the detector.

Full videos: [release v1.0](https://github.com/Das2905/paddy-weeding-robot/releases/tag/v1.0) (download), or
[`docs/video/`](docs/video). The previews below are 12 s cuts.

![small test plot, 12 s preview](docs/media/weeding_small_field_sim.gif)

- [Small test plot](docs/video/weeding_small_field_sim.mp4) (62 s): a 4 m x 1.5 m plot with 6 rice rows, standing in
  for the team's small test field (its real size is not recorded here). Over a 3 m row it pulled all 10 weeds between
  the wheels and hit no rice. Its 2 empty grasps were caught by the pull-load check.
- [Full field](docs/video/weeding_row_sim.mp4) (65 s): an 8 m x 2.5 m field with 10 rows. Over a 3 m row it pulled 10
  of the 11 weeds between the wheels and hit no rice. The one left is a barnyard grass weed the detector never
  confirmed. Its 3 empty grasps were caught by the pull-load check.

![full field, 12 s preview](docs/media/weeding_row_sim.gif)

Each video is the best of 3 recordings of the same row with the same settings. The runs differ slightly because
the phone's detections arrive in real time. All takes:

| Field | Weeds between the wheels | Weeds pulled | Empty grasps | Rice hit |
| --- | --- | --- | --- | --- |
| Small plot (seed 105) | 10 | **10**, 10, 10 | **2**, 4, 3 | 0 in all |
| Full field (seed 104) | 11 | 9, 9, **10** | 3, 5, **3** | 0 in all |

> **Every result in this repository is from simulation (Sim) or calculation (Calc).** Nothing here was measured on
> the physical robot. The ESP32 build is compile-checked only; it has not been flashed or run on hardware.

## Background

The original robot was a 4-person student project: SolidWorks design, all parts 3D printed, Arduino/ESP firmware,
and a phone app over Wi-Fi. The team 3D printed the robot from this CAD and ran it in a small field, where the
app's detections were reported as 87 % accurate. That test and figure belong to the original project; no data
from it is in this repository. It is not reproduced or verified here, and none of the numbers below
should be read as field results.

This repository was built new from the team's CAD. The firmware, app, detector, simulator and tests are all new.

## What is in it

| Part | What it does | Where |
| --- | --- | --- |
| Robot model | The team's STEP assembly split into 12 links at the CAD's pins (yaw, shoulder, elbow, wrist, roll, 2 fingers, 4 wheels); masses from the 3D-print rule plus motors, servos and battery, 16.93 kg in total | `cad/build_model.py`, `models/build_sdf.py` |
| Paddy world | Mud and water, 10 rice rows at 0.25 m spacing (hills every 0.2 m), 4 plant species from procedural meshes, random weeds per seed | `worlds/build_world.py`, `worlds/plants.py` |
| Electronics + soil model | Gazebo Python system: DC gearmotors (stall torque times duty, back-EMF as damping), encoders, AS5600, IMU, battery; mud traction (Wong clay model, lugged vs smooth); root pull-out force; grasp and basket logic | `sim/weeder_system.py`, `sim/hardware.py`, `study/terramechanics.py` |
| Firmware | Portable C++17 core: skid-steer wheel PI with back-EMF feed-forward, gyro heading hold, odometry; arm PID with gravity and velocity feed-forward, synchronised trapezoid moves, IK; weed map in the odometry frame; auto-row state machine; link watchdog, tilt and battery faults | `firmware/core/` |
| ESP32 build | Arduino sketch: Wi-Fi access point, async WebSocket, LEDC PWM, PCNT encoders, PCA9685, TCA9548A + AS5600, MPU6050 | `firmware/esp32/`, `tools/esp32_build.sh` |
| SITL build | The same core against the simulator (lockstep UDP every 10 ms of sim time) and the app over HTTP/WebSocket | `firmware/sitl/` |
| Phone app | Joystick (20 Hz), STOP, manual/auto, arm buttons, jog, tap-to-pull, link RTT, live camera with in-browser ONNX detection | `app/` |
| Weed detector | YOLO11n trained on auto-labelled sim images; detects the stem base of rice and three weed species | `perception/` |
| Evaluation | Virtual phone (same detector and messages as the app), auto rows on unseen fields scored against ground truth, link-loss test, traction study | `task/`, `study/` |

```text
 phone (app/)  --Wi-Fi WebSocket-->  firmware core (ESP32 or SITL)  --HAL-->  motors, encoders, IMU, servos
   camera frames + detector  ---boxes--->  weed map -> auto row -> arm cycle
 Gazebo: robot + paddy <--UDP lockstep 10 ms--> SITL firmware;   camera server :8081 stands in for the ESP32-CAM
```

## Design choices of this build

These are decisions made for this rebuild; they are not claims about the original robot.

- **Arm joints:** each of the four arm joints is a servo's motor and gear train driven by an H-bridge, with an
  AS5600 magnet encoder on the pin and the firmware's PID closing the loop, so the firmware can hold the link
  steady against gravity. Roll and gripper stay as ordinary hobby servos.
- **What the detector finds:** the box is centred on the stem base, not around the whole plant. In tests, boxes
  around the whole plant missed the stem by about 4 cm RMS, more than the gripper's 2.5 cm capture radius.
- **Weed basket:** a basket on the deck (not in the CAD) takes the pulled weeds; in the simulation they stay in it
  and ride along. The arm's carry pose is above the basket and out of the camera's view.
- **Camera tilt:** the CAD's camera housing points 28° up; the simulated camera looks 47° down at the crop (and
  15° towards the work strip) from the CAD's lens position. The model turns the housing about its lens to match, so
  the bracket sits 7 cm higher on a short post on the mast (`cad/build_model.py`; the STEP file is unchanged).
- **Work strip:** the arm works the whole 0.5 m strip between the wheels (0.25 m each side of the centre line).
  Outside 0.19 m it grasps only from 0.48 m ahead of the base, clear of the front wheels' lugs.
- **Rice safety:** weeds within 4.5 cm of a detected rice stem are skipped.
- **Weed confirmation:** a weed is picked only after 3 detections from different views, at least one of them with
  confidence ≥ 0.5. Frames taken while standing still show the same view and count once. With 2 hits and no
  confidence rule, false detections caused 24 empty grasps in 15 m of row (Sim).
- **Feeling the pull:** the gripper is a hobby servo and cannot tell whether it holds anything. The firmware
  instead estimates the vertical force at the tool from the arm PID's effort beyond the feed-forward, mapped through
  the arm's Jacobian. A real pull reads 5-11 N and an empty grasp on bare mud reads 0.55-0.68 N (Sim). The
  simulated root forces are 4.8-9.6 N, so the estimate reads about 0.6 N high. Below 1.5 N the grasp counts as
  empty: the arm skips the basket trip and the weed stays in the map for a retry. An empty grasp also means the
  map position was off, so a weed seen again within 10 cm of it (instead of 5 cm) is taken as the same weed at its
  corrected position.
- **Retry rule:** after each stop the robot looks again from where it stands. A weed whose pull felt a root is
  retried only if it is seen again 3 times with confidence ≥ 0.5, at the spot it was pulled from; weaker hits near
  the empty hole were false detections in testing and cost an empty grasp each. If a retry finds nothing, the
  earlier pull still counts. A weed whose grasp came up empty gets up to 3 attempts.

## Results

### Detector (Sim, validation fields never used in training, 298 images)

Trained on 1,489 images from 10 random fields (seeds 11-20), validated on 2 other fields (seeds 51-52).
The images and labels come from the simulator's segmentation camera.

| class | AP50 | precision | recall |
| --- | --- | --- | --- |
| all | 0.855 | 0.853 | 0.783 |
| rice | 0.980 | 0.960 | 0.952 |
| barnyard grass | 0.769 | 0.725 | 0.656 |
| broadleaf | 0.847 | 0.878 | 0.746 |
| sedge | 0.822 | 0.847 | 0.778 |

mAP50-95 0.616. Barnyard grass, the weed that looks most like rice, is the hardest.
The app's in-browser detector (onnxruntime-web) gives the same boxes as the Python detector: 85/85 boxes matched,
IoU ≥ 0.99999 (`tests/test_app_detect.py`).

![detections](docs/img/detections.jpg)

### Weeding rows (Sim, 3 unseen fields, seeds 101-103, 5 m of row each)

The robot drives the row in auto mode at 0.15 m/s. It stops for each weed, pulls it and drops it in the basket.
Scored weeds are those whose stem lies in the arm's work strip, within 0.25 m of the lane centre line (between the
wheels).

| | YOLO detector (as in the app) | oracle boxes (ground truth, for comparison) |
| --- | --- | --- |
| weeds in the work strip | 42 | 42 |
| removed (pulled, in the basket) | 40 (95.2 %) | 42 (100 %) |
| left in the ground | 2 | 0 |
| empty grasps (all flagged by the pull load) | 5 | 0 |
| grasp offset from the stem: median per run, max | 2.9-3.4 mm, 21.0 mm | 0.7-0.8 mm, 2.1 mm |
| rice plants hit (wheels or gripper) | 0 | 0 |
| time per removed weed (incl. driving) | 16.4 s | 15.3 s |
| energy per removed weed | 0.101 Wh | 0.095 Wh |
| detector time per frame (CPU, Python) | 14 ms | - |

Oracle boxes are the true stem positions projected into the image: they isolate the drive, arm and grasp from the
detector. Of the two weeds the YOLO run left, one is a sedge on the edge of the strip (y = -0.248 m against a 0.25 m
limit) and one is a barnyard grass, the class the detector finds hardest, confirmed too late to reach. Per-run
results are written to `out/eval/`.

Before the strip was widened from 0.20 m to 0.25 m and the re-match after an empty grasp was added, the same three
fields gave 29 of 31 weeds (YOLO and oracle) in the narrower band, while the weeds between 0.20 m and the wheels
were driven over.

### Link loss (Sim)

During an auto row with the YOLO detector, the phone went silent for 3 s while the robot drove at 0.15 m/s.

- The firmware flagged the link as lost 0.8 s into the silence (1 s after the last message) and paused the row.
- The robot stopped 1.1 s after the silence began and travelled 14.3 cm in total.
- When the phone came back, the row resumed 0.1 s later. All 8 weeds in the band were pulled.
- In manual mode, joystick commands also expire after 0.3 s.

### Traction in mud: lugged vs smooth wheels (Sim vs Calc)

Commanded speed 0.25 m/s, straight. The 5 % grade is simulated by tilting gravity.

| wheels | ground | speed (m/s) | wheel slip | power (W) |
| --- | --- | --- | --- | --- |
| lugged | flat | 0.246 | 1.6 % | 70 |
| lugged | 5 % grade | 0.242 | 3.0 % | 82 |
| smooth | flat | 0.144 | 37 % | 69 |
| smooth | 5 % grade | 0.012, stalled | 95 % | 74 |

Calc (`study/terramechanics.py`): moving the robot needs 9.9 N of traction on flat mud and 18.2 N on the 5 % grade.
Lugged wheels can give 176 N and smooth wheels 13.6 N, so the smooth wheels should fail on the grade, and in the
simulation they do. Turning in place (0.35 rad/s commanded) reaches 0.235 rad/s with lugged wheels at 93 % duty and
0.075 rad/s with smooth wheels. With the wheelbase about equal to the track, a pivot turn in mud needs nearly full
motor torque.

### Firmware

- SITL: drive speed tracking at 0.25 m/s; odometry error 0.7 % over a straight run; arm poses within about 1 mm.
- Unit tests: `firmware/tests/test_core.cpp` (29 checks) covers PID, trapezoid profiles, FK and IK, gravity torque,
  camera projection, JSON and a closed-loop robot test.
- ESP32: `tools/esp32_build.sh` compiles the sketch for an ESP32-WROOM-32 (arduino-cli, esp32 core 4.0.0). It uses
  88 % of the default 1.3 MB app partition and 16 % of RAM. It has not been run on hardware.

## Running it

Needs macOS or Linux with [pixi](https://pixi.sh). The environment (Gazebo Harmonic, Python, compilers, Node) comes
from `pixi.toml`.

```bash
pixi install
tools/fetch_vendor.sh                                    # onnxruntime-web + detector model for the app
./run.sh bash -c 'cmake -S firmware -B build/fw -G Ninja && ninja -C build/fw && build/fw/test_core'
./run.sh python -m pytest -q tests

# one auto row with the GUI, then open http://localhost:8080 on the computer or a phone on the same network
./run.sh python task/evaluate.py --seeds 101 --length 3 --gui
```

Other entry points:

| command | what it does |
| --- | --- |
| `./run.sh python worlds/build_world.py --seed 7 --weeds 90 --name paddy_s7` | build a new field |
| `./run.sh python perception/capture.py --seeds 11 12 --split train` | capture labelled images |
| `<python with ultralytics> perception/train.py --epochs 40` | train and export the detector |
| `./run.sh python task/evaluate.py --seeds 101 102 103 --length 5` | score auto rows (add `--detector oracle` for truth boxes, `--blackout 5` for a link-loss test) |
| `./run.sh python study/traction_sim.py` | traction study |
| `./run.sh python tools/make_video.py --seed 104 --length 3` | record the demo video |
| `./run.sh python tools/make_video.py --small --weeds 36 --seed 105 --length 3` | record the small-plot video |
| `./run.sh python tools/demo.py --small --auto 3` | open the small plot in the Gazebo window; the virtual phone weeds 3 m (leave out `--auto` to drive it from the app) |
| `tools/esp32_build.sh` | ESP32 compile check (first run downloads arduino-cli and the ESP32 core, several GB, into `build/arduino`) |
| `python cad/build_model.py` (with cadquery) | rebuild the robot model from the STEP file |

## On real hardware

The ESP32 sketch is written for the parts in `firmware/esp32/weeder_esp32/pins.h`. Before running it on the robot:

- Set the motor and encoder signs.
- Calibrate the AS5600 zero offsets.
- Tune the PID gains on the real arm.
- Change the Wi-Fi password.

The ESP32 serves the app's light UI from LittleFS. The in-browser detector (onnxruntime-web and the model, about
10 MB) does not fit in the ESP32's flash next to the firmware, so it must ship with the phone app, for example as an
installed web app or a cached copy.

## Limits of the simulation

- The soil model is a calibrated contact model (Coulomb friction plus slip compliance plus rolling resistance), not
  a deformable terrain.
- Root pull-out forces for broadleaf weeds and sedge are assumed. Battery and motor stall currents are assumed.
- Plants are procedural meshes and the camera images are rendered. A detector trained on them will not transfer to
  real paddy photos without real training data.
- Weeds are rigid bodies that the grasp logic attaches to the gripper. Leaves and roots do not deform.
