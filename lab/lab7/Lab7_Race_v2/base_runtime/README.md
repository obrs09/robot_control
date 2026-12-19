# Mobile base camera dependencies

On the master, run `python3 run_base_only.py --race-v2 --prepare` from the project root.
This checks the base over SSH without starting hardware. The normal run uses the same camera environment.

Keep `mobile.ros_setup` pointed at the Create workspace on the Pi, typically
`/home/pi/create_ws/install/setup.bash`. With no custom setup, the launcher looks for that workspace under the SSH user's home directory.

The helper checks the executables and shared libraries for v4l2_camera, image_proc and apriltag_ros.
If the existing environment passes, it is used as is. On Ubuntu 22.04 ARM64 with ROS 2 Humble,
the helper can also verify and extract the bundled Lab 5 Field Kit packages into the per-build
`.base-vision` cache under `~/.cache/lab7-oneclick/`. This requires dpkg-deb and no sudo.
Environment changes are confined to the worker process. Other platforms need compatible packages
in their ROS environment. A successful check does not establish that the camera can see a tag.
