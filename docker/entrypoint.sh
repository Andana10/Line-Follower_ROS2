#!/bin/bash
set -e
source /opt/ros/humble/setup.bash

cd /root/ws
# Build ulang (cepat) supaya perubahan di ws/src yang di-mount ikut terpakai
if [ "${SKIP_BUILD:-0}" != "1" ]; then
    colcon build --symlink-install > /tmp/colcon_build.log 2>&1 \
        || { cat /tmp/colcon_build.log; exit 1; }
fi
source /root/ws/install/setup.bash

exec "$@"
