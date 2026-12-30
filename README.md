# AeroNavX

Autonomous drone design, navigation and AI vision system, tested in simulation (ArduPilot SITL).

## What it does
- 450 mm quadcopter frame designed in CAD, with a propulsion and power analysis
- Flight controller configured with safety failsafes and a geo-fence
- DroneKit missions: autonomous square flight, obstacle avoidance, ArUco vision landing
- Full mission result: 76 s, 156 m flown, 6.3 m closest to the obstacle, landing 0.02 m from the marker

## Folder structure
| Folder | Contents |
|---|---|
| `1_CAD` | Frame design, drawings |
| `2_Power_Propulsion` | Motor, battery and power calculations |
| `3_Flight_Controller` | `aeronavx.parm` (26 parameters) |
| `4_DroneKit_Code` | `mission.py`, `plot_path.py`, `test_connect.py` |
| `5_Obstacle_Avoidance` | `mission_avoid.py` |
| `6_Vision_Landing` | `aruco_test.py`, `vision_landing.py` |
| `7_Compliance` | `fence_test.py`, geo-fence and safety document |
| `8_Videos` | `full_mission.py`, simulation flight video |
| `9_Flight_Logs` | CSV flight logs and plots |
| `10_Report` | Final report |
| `11_PPT` | Presentation |

Folder names `2_`, `9_`, `10_` and `11_` may differ slightly in the repo.

## Requirements
- Ubuntu 22.04, Python 3.10
- ArduPilot SITL (ArduCopter) and MAVProxy
- `dronekit`, `pymavlink`, `opencv-contrib-python`, `numpy`, `matplotlib`

## Run
1. Start the simulator from `~/ardupilot/ArduCopter`:
   ```
   sim_vehicle.py --console --map
   ```
2. In the MAVProxy window, load the parameters:
   ```
   param load ~/AeroNavX/3_Flight_Controller/aeronavx.parm
   ```
3. In another terminal, run a script, for example:
   ```
   python3 4_DroneKit_Code/mission.py
   python3 5_Obstacle_Avoidance/mission_avoid.py
   python3 6_Vision_Landing/vision_landing.py
   python3 8_Videos/full_mission.py
   python3 7_Compliance/fence_test.py
   ```

## Limitations
- Simulation only, no hardware flight
- Obstacle and camera are simulated and ideal
- The simulator does not drain the battery, so flight time is not proven by the logs
- Only the circular geo-fence was tested

## Author
Haripriya (GitHub: haripriya-droid)
