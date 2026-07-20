xhost +

#Viene eliminato il container se già presente, in modo da eseguire run.sh senza errori
docker rm -f ros2_mapping_container >/dev/null 2>&1

docker run -it \
  --name ros2_mapping_container \
  --privileged \
  --network=host \
  --ipc=host \
  -e DISPLAY=$DISPLAY \
  -e XAUTHORITY=$XAUTHORITY \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v ./ros_workspace/:/root/ros_workspace \
  -v ~/.Xauthority:/root/.Xauthority \
  ros:turtlebot3_project bash