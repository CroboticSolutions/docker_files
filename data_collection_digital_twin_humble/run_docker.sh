#!/bin/bash
# Build (from this folder):  docker build -t jabuka/data_collection_digital_twin:humble -f docker/Dockerfile .
# First run: create the container and open a shell in it.
# Afterwards:  docker start -i digital_twin_humble_cont   /   docker exec -it digital_twin_humble_cont bash

CONTAINER_NAME=digital_twin_humble_cont
IMAGE_NAME=jabuka/data_collection_digital_twin:humble

if [ -n "$(docker ps -a -q -f name=^${CONTAINER_NAME}$)" ]; then
  echo "Container '${CONTAINER_NAME}' already exists. Use:"
  echo "  docker start -i ${CONTAINER_NAME}        (if stopped)"
  echo "  docker exec -it ${CONTAINER_NAME} bash   (another shell)"
  echo "or remove it first: docker rm ${CONTAINER_NAME}"
  exit 1
fi

# Hook to the current SSH_AUTH_SOCK - since it changes
# https://www.talkingquickly.co.uk/2021/01/tmux-ssh-agent-forwarding-vs-code/
mkdir -p ~/.ssh
ln -sf $SSH_AUTH_SOCK ~/.ssh/ssh_auth_sock

# Let the container (root) open windows: Gazebo, RViz
xhost +local:root >/dev/null 2>&1 || echo "warning: xhost failed, GUI apps may not open"

# NVIDIA_DRIVER_CAPABILITIES=all: Gazebo (ogre2) and RViz render on the GPU.
# __NV_PRIME_*/__GLX_*: on a hybrid laptop the display runs on the Intel iGPU, so OpenGL
# would use Mesa/Intel; these offload rendering to the NVIDIA GPU (harmless elsewhere).
docker run \
  -it \
  --network host \
  --ipc host \
  --privileged \
  --gpus all \
  --volume /dev:/dev \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --volume ~/.ssh/ssh_auth_sock:/ssh-agent \
  --env SSH_AUTH_SOCK=/ssh-agent \
  --env DISPLAY=$DISPLAY \
  --env QT_X11_NO_MITSHM=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --env __NV_PRIME_RENDER_OFFLOAD=1 \
  --env __GLX_VENDOR_LIBRARY_NAME=nvidia \
  --env TERM=xterm-256color \
  --name $CONTAINER_NAME \
  $IMAGE_NAME \
  /bin/bash
