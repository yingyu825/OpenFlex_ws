#!/usr/bin/env bash
set -e

cd "$HOME/openflex_all/openflex_ws"

if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi

source "$HOME/openflex_all/openflex_ws/install/setup.bash"

exec ros2 run openarmx_gui openarmx_gui
