ROS 2 Humble and Gazebo Fortress setup
Verified on 2026-11-05 in the existing Ubuntu WSL 2 distribution.

Installed environment
  Ubuntu 22.04.5 LTS, x86_64
  ROS 2 Humble desktop, including RViz and demonstration nodes
  Gazebo Fortress / Ignition Gazebo 6.18.0
  ros_gz bridge and simulation integration
  colcon, rosdep, vcstool, CMake and compiler tools

Open a new Ubuntu terminal. ROS 2 is automatically loaded from ~/.bashrc.
For an existing terminal:
  source /opt/ros/humble/setup.bash

Run the tested Gazebo scene from an Ubuntu terminal:
  bash /mnt/e/e/7730/final_project/environment_setup/run_gazebo.sh

Run RViz:
  bash /mnt/e/e/7730/final_project/environment_setup/run_rviz.sh

Run the automated checks again:
  bash /mnt/e/e/7730/final_project/environment_setup/run_tests.sh

Compatibility configuration
  The launch scripts select the NVIDIA adapter and Qt's xcb backend.
  Gazebo uses the Ogre 1 rendering engine (--render-engine ogre).
  The test world's camera Sensors plugin also specifies <render_engine>ogre</render_engine>.
  The default Ogre2 engine crashed in this WSL environment with an
  Ogre::UnimplementedException in GL3PlusTextureGpu::copyTo.
  Use the included launcher rather than a plain `ign gazebo` command.
  This workaround applies to the tested scene. New sensors and robot models
  will need their own compatibility checks.

Verification completed
  C++ ROS talker -> Python ROS subscriber: passed.
  Gazebo simulation clock -> ROS /clock: passed and advancing.
  Gazebo camera -> ROS Image: passed, 320 x 240 RGB8, nonuniform image.
  Gazebo GUI: visually checked; ground and blue box displayed correctly.
  RViz GUI: visually checked; the 3D grid rendered correctly.
  NVIDIA RTX 5090: hardware-accelerated D3D12/OpenGL verified.

The RViz test opens an empty viewer, so no robot/map TF is published yet.
Its missing-map warning is expected until the project publishes coordinates.

Files
  smoke_test.sdf       Local test scene, with no online model dependency
  ros_env.sh          Project environment settings
  run_gazebo.sh       Tested simulation launcher
  run_rviz.sh         RViz launcher
  run_tests.sh        Automated communication and camera test launcher
  test_results.json  Latest automated test results
  camera_test.png    Image received by the ROS subscriber
  logs/              Installation and test logs

User shell setup
  The pre-install shell configuration was backed up as
  ~/.bashrc.before-ros-humble before adding the ROS setup line.
  Rendering options are confined to the project launch scripts.

Interactive shell repair (2026-11-05)
  The existing CUDA 12.8 exports in ~/.bashrc replaced PATH and ended in
  stray backslashes. This removed /usr/bin and /bin and prevented ROS setup
  from locating dirname. Both assignments now preserve the existing values.
  Backup: ~/.bashrc.before-path-fix-20261105-171308
  repair_shell_path.py records the narrowly scoped repair.
  Both interactive login and non-login shells were checked after the fix.
  Reopen Ubuntu after the fix; an already-open shell keeps its old PATH.

  Use the WSL distribution named Ubuntu (Ubuntu 22.04.5 LTS), not either
  Docker Desktop distribution. From PowerShell: wsl -d Ubuntu --cd ~
  Ubuntu also auto-activates Conda base with Python 3.12. For manual ROS
  Python work, run `conda deactivate` in the Ubuntu terminal and then
  `source /opt/ros/humble/setup.bash`. Humble uses system Python 3.10.
  Both stage test launchers explicitly use /usr/bin/python3.

Reference for the supported Ogre fallback:
  https://gazebosim.org/docs/fortress/troubleshooting/

WSLg multiwindow workaround (2026-11-05)
  This machine reproduces an msrdc.exe hang with simultaneous native
  Gazebo and RViz windows, while the simulation backend remains healthy.
  Stage 2 run_sim.sh now opens both viewers in one Xephyr/Openbox desktop.
  The shared helper is run_gui_desktop.py; later stages can reuse it.
  Dependencies: xserver-xephyr openbox xauth x11-utils (installed here).
  The local display uses a temporary Xauthority cookie and no TCP listener.
  Closing the outer window or Ctrl+C cleans up the processes it started.
  Viewer rendering uses software; stage 2 runs its camera/physics server
  separately on the original NVIDIA/WSLg display without a server window.
  Both GUI menus, mouse view manipulation, restart and all 47 stage 2
  integration checks were verified with this display mode.
  Follow-up: the Ogre 1 Gazebo viewer still flickered during user testing.
  Stage 2 now selects Ogre 2 for its software-rendered viewer only; the
  NVIDIA camera server remains on Ogre 1. The new viewer starts correctly,
  its menu responds, and a 15-second sample gives RTF 0.951 / camera 9.53 Hz.
  The user subsequently confirmed no flickering and normal mouse operation.
  The 47-check run above predates this viewer-only change; the Ogre 2 follow-up
  separately verified menus, zoom, displayed joint motion and live ROS data.
  Windows .wslconfig/.wslgconfig are unchanged; earlier diagnostic overrides
  were removed. This is a project workaround, not an upstream WSLg fix.
  Reference: https://manpages.ubuntu.com/manpages/jammy/man1/Xephyr.1.html
