#!/usr/bin/env bash
# Stop every Physica / Gazebo / ROS process left running (e.g. after an interrupted launch).
# Run inside the ROS environment: scripts/ros_shell.sh scripts/stop_sim.sh
pkill -INT -f '[r]os2 launch' 2>/dev/null
sleep 2
for pat in '[g]z sim' '[r]uby.*gz' '[m]otion_controller' '[s]afety_controller' '[d]iff_drive_driver' \
           '[p]arameter_bridge' '[r]obot_state_publisher' '[s]tatic_transform_publisher' \
           '[n]etwork_gateway' '[m]etrics_collector' '[c]ommand_monitor' \
           'physica_[a-z]*/lib/physica_[a-z]*/' '[r]os2 launch' '[u]vicorn' '[c]ontroller_manager'; do
  pkill -9 -f "$pat" 2>/dev/null
done
exit 0
