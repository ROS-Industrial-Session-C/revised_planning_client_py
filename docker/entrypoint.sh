#!/usr/bin/env bash
# Source the ROS environment of the image and run the given command in it.

source /opt/revised_planning_client/install/setup.bash

exec "$@"
