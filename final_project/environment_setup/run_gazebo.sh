#!/usr/bin/env bash
set -e
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/ros_env.sh"
exec ign gazebo --render-engine ogre -r "$script_dir/smoke_test.sdf"
