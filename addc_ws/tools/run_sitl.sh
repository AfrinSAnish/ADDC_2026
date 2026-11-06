#!/bin/bash
# Terminal 2: ArduPilot SITL wired to the Gazebo iris (JSON FDM on 9002).
# Home = same lat/lon as the world's spherical_coordinates and the boundary in mission_params.yaml.
# MAVProxy outputs:  14540 -> mission_node (MAVSDK)   14550 -> Mission Planner / QGC (optional, monitor only)
HERE="$(cd "$(dirname "$0")" && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
cd "$ARDUPILOT_DIR/ArduCopter" || { echo "Set ARDUPILOT_DIR (ardupilot repo not found)"; exit 1; }
$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -w \
  --custom-location=12.969200,79.155900,215,0 \
  --add-param-file="$HERE/sim_params.parm" \
  --out=udp:127.0.0.1:14540 "$@"
