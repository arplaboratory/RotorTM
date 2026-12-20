PolyFly / RViz replay

Extract the whole ZIP to a writable folder. Keep all files together.
Requires Ubuntu 20.04 with ROS Noetic, RViz, rosbag, tf2_ros and visualization_msgs.
Windows with WSLg and the Ubuntu-20.04 distribution: double-click Replay.cmd.
Linux or another WSL distribution: open the folder and run bash replay.sh.

The launcher builds flight.bag from the saved flight.json, starts an isolated
ROS master and loops the flight in RViz. Close RViz to finish. No MATLAB is
needed. The aircraft uses a simplified body and four rotors. The orange rotor
points forward. All geometry is stored in the bag.
The bag contains aircraft attitude, payload, cable, obstacles and flight paths.
The forward depth image is available in the live MATLAB viewer.

Based on arplaboratory/RotorTM. See LICENSE.
