#!/usr/bin/env bash
# Run from Ubuntu with the installed Gazebo Fortress development packages.
set -eu
cd "$(dirname "$0")"
cmake -S . -B build
cmake --build build -j 4
python3 -s make_world.py
python3 -s make_world.py --bump --name D_bump
for scenario in straight turn bump; do
  world=D_flat.sdf
  mode=$scenario
  if [ "$scenario" = bump ]; then world=D_bump.sdf; mode=straight; fi
  IGN_PARTITION="vehicle_${scenario}_$$" ./build/vehicle_runner "$world" "$scenario.csv" "$mode" .25 .0002 31 > "$scenario.log" 2>&1
done
python3 -s make_world.py --dt .0001 --name D_flat_dt_half
IGN_PARTITION="vehicle_check_flat_$$" ./build/vehicle_runner D_flat_dt_half.sdf straight_dt_half.csv straight .25 .0001 31 > straight_dt_half.log 2>&1
python3 -s make_world.py --dt .0001 --bump --name D_bump_dt_half
IGN_PARTITION="vehicle_check_bump_$$" ./build/vehicle_runner D_bump_dt_half.sdf bump_dt_half.csv straight .25 .0001 31 > bump_dt_half.log 2>&1
python3 -s make_world.py --segments 12 --name D_flat_12seg
IGN_PARTITION="vehicle_check_mesh_$$" ./build/vehicle_runner D_flat_12seg.sdf straight_12seg.csv straight .25 .0002 31 > straight_12seg.log 2>&1
python3 -s plot_results.py
