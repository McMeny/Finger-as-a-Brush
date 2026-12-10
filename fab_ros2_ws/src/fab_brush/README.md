# fab_brush

Draw a path with the finger brush, then have the `fab_sim` car drive it.

```
Windows                                   WSL (ROS 2 Humble)
-------                                   ------------------
webcam + ESP32 (FSR)                      brush_node
   |                                        |  /brush/point     while touching
windows/brush_bridge.py  --- UDP 5005 --->  |  /brush/raw_path  stroke as drawn
   |                                        |  /brush/path      car-ready stroke
   +--> strokes/*.csv                       v
                                          drive_drawn_path --ros   (MuJoCo car)
```

A stroke ends when you lift your finger. It is then smoothed, scaled up to car
size, rotated so it starts at the car heading +x, and checked against the
car's 0.29 m minimum turn radius. Drawings that are too tight are enlarged (up to
3 m) and then have their corners rounded off.

## Build

```bash
cd fab_ros2_ws
colcon build --packages-select fab_sim fab_brush
source install/setup.bash
```

## 1. Try it without hardware

```bash
ros2 run fab_brush drive_drawn_path --demo
```

## 2. Record on Windows, drive later

In a Windows terminal, in `src/fab_brush/windows`:

```
python brush_bridge.py
```

Draw, then press `q`. The strokes are saved to `src/fab_brush/strokes/stroke_<time>.csv`.
Then in WSL:

```bash
ros2 run fab_brush path_builder src/fab_brush/strokes/stroke_<time>.csv   # preview only
ros2 run fab_brush drive_drawn_path --csv src/fab_brush/strokes/stroke_<time>.csv
```

CSVs saved by `python/eval.py` (`results/accuracy_*.csv`) work too.

## 3. Live

```bash
# WSL terminal 1: prints the IP address to use on Windows
ros2 run fab_brush brush_node
# WSL terminal 2: waits for your next stroke, then drives it
ros2 run fab_brush drive_drawn_path --ros
```

```
# Windows
python brush_bridge.py --host <IP printed by brush_node>
```

The WSL IP address changes after a reboot, so check the address brush_node prints each time.

## 4. MATLAB / Simulink controller (optional)

Write your controller in MATLAB or Simulink, press Run, and it drives the MuJoCo car.
MATLAB starts the sim in WSL for you, so you don't need a WSL terminal.

**Setup (once):** in MATLAB, go to `src/fab_brush/matlab` (Current Folder, or `cd`).
To use it from any folder, add that folder to your MATLAB path (Home > Set Path).

**MATLAB controller**
1. `fab_settings.m`: choose the path (`demo`, or your finger-brush CSV as
   `stroke`), speed, viewer.
2. `my_controller.m`: your controller. It gets the car state (`s.x, s.y, s.theta, s.v`)
   and returns `steer` (rad) and `speed` (m/s).
3. Open `fab_play.m` and press **Run** (F5).

The sim starts (MuJoCo window if `viewer` is on), your controller steers, and when it
finishes MATLAB shows the cost breakdown, errors and lap times, the sim's analytics
figure, and its own plots. `result.log` has every control step. **Ctrl+C** stops the
run, and the sim with it.

**Simulink controller**
1. Run `fab_open_simulink` to open `fab_bridge_example.slx`.
2. The **Controller** block is an empty placeholder (`steer = 0`). Write your controller
   in it, or replace it with your own blocks: inputs `x, y, theta, v`,
   outputs `steer` (rad) and `speed` (m/s).
3. Press **Run** in the model.

The model's InitFcn starts the sim and connects, and its StopFcn shows the results
(also saved as `fab_result` in the workspace). **Stop** ends the run and the sim.
Ctrl+D (update diagram) does not start the sim.

| File | What it is |
|---|---|
| `fab_settings.m` | **edit:** path, laps, speed, viewer, which controller |
| `my_controller.m` | **edit:** your MATLAB controller |
| `fab_play.m` | **press Run:** MATLAB controller run |
| `fab_open_simulink.m` | opens the Simulink model (builds it if missing) |
| `fab_run.m` | the run itself: start sim, control loop, results |
| `fab_simulink_init.m` / `fab_simulink_stop.m` | the model's Run/Stop callbacks |
| `FabSim.m` | connection to the sim (UDP, lockstep) and starting it in WSL |
| `FabSimBlock.m` | the car as a Simulink block |
| `build_fab_bridge_model.m` | rebuilds `fab_bridge_example.slx` |

To start the sim yourself instead (e.g. with options not in `fab_settings`), set
`s.launch = false` and run `ros2 run fab_brush drive_drawn_path --controller matlab ...`
in WSL first. The sim's terminal output from MATLAB runs is in `matlab/session/sim_log.txt`.

## Options

| | |
|---|---|
| `--stroke N` | which stroke in a CSV to use (default: the longest) |
| `--size 1.5` | starting size of the drawing at car scale, in metres |
| `--smooth 0.25` | smoothing window in metres (larger = rounder) |
| `--no-fit` | don't automatically enlarge or round tight drawings |
| `--speed 0.6` | target speed in m/s |
| `--no-viewer` | skip the MuJoCo window, only show the plots |

`brush_node` takes the same settings as ROS parameters, e.g.
`--ros-args -p size:=2.0 -p smooth:=0.3 -p port:=5005`.

## Note

`drive_drawn_path.py` has its own copy of the pure-pursuit and PID
controllers from `fab_sim/bicycle_model.py` (same gains), because importing
that file would start its simulation. This copy also searches for the target
point starting from the closest waypoint, so the car can't lock onto a point
behind it after overshooting a sharp corner.
