#!/bin/bash
# Buka terminal tambahan di container yang sedang berjalan
#   ./exec.sh                                  -> shell
#   ./exec.sh ros2 topic echo /line_follower/error
NAME=line_follower_humble
if [ $# -eq 0 ]; then
    docker exec -it $NAME bash
else
    docker exec -it $NAME bash -c "source /opt/ros/humble/setup.bash && source /root/ws/install/setup.bash && $*"
fi
