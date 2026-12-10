#!/bin/bash
# Запуск контейнера fpv-lab2 з вікном Gazebo (WSLg) і доступом до GPU
docker run -it --rm --name fpv \
  --shm-size=1g \
  --device /dev/dxg \
  -v /usr/lib/wsl:/usr/lib/wsl \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /mnt/wslg:/mnt/wslg \
  -v "$HOME/fpv_labs":/home/student/fpv_labs \
  -e DISPLAY="$DISPLAY" \
  -e WAYLAND_DISPLAY="$WAYLAND_DISPLAY" \
  -e XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
  -e PULSE_SERVER="$PULSE_SERVER" \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
  -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  fpv-lab2
