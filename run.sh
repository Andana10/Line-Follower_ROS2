#!/bin/bash
# Jalankan simulasi line follower di Docker (ROS 2 Humble + Gazebo Fortress)
#
#   ./run.sh                     -> simulasi lengkap (Gazebo + kontroler + image view)
#   ./run.sh bash                -> masuk shell container
#   ./run.sh ros2 launch line_follower_sim sim.launch.py rviz:=true
#
# Variabel opsional:
#   SOFTWARE_GL=1 ./run.sh       -> paksa rendering software (jika GPU bermasalah)
set -e
cd "$(dirname "$(readlink -f "$0")")"

IMAGE=line_follower_humble:latest
NAME=line_follower_humble

if [[ "$(docker images -q $IMAGE 2>/dev/null)" == "" ]]; then
    echo ">> Image belum ada, build dulu..."
    docker build -t $IMAGE .
fi

# izinkan container mengakses X server
xhost +local:docker > /dev/null 2>&1 || true

GPU_ARGS=()
[ -e /dev/dri ] && GPU_ARGS+=(--device /dev/dri --group-add video)
[ -n "$(getent group render)" ] && GPU_ARGS+=(--group-add "$(getent group render | cut -d: -f3)")

EXTRA_ENV=()
[ "${SOFTWARE_GL:-0}" = "1" ] && EXTRA_ENV+=(-e LIBGL_ALWAYS_SOFTWARE=1)

docker run -it --rm \
    --name $NAME \
    --net=host --ipc=host \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}" \
    "${EXTRA_ENV[@]}" \
    "${GPU_ARGS[@]}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$(pwd)/ws/src:/root/ws/src:rw" \
    $IMAGE "$@"
