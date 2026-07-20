Per poter eseguire correttamente il programma eseguire i seguenti step:

1. Eseguire il file **build.sh** per poter costruire il container su cui lavorare;
2. Eseguire il file **run.sh** per poter eseguire il container;
3. Nella directory **/ros_workspace** eseguire il comando **colcon build --symlink-install**, per far  riconoscere correttamente al container le cartelle contenute in src;
4. Eseguire il comando **ros2 launch point_cloud_perception rtab_mapping.launch.py** per poter lanciare il mondo selezionato con all'interno il turtlebot3 e rtab_mapping, ma senza i filtri;
5. Eseguire il comando **ros2 launch point_cloud_perception rtab_mapping_filtred.launch.py** per poter lanciare il mondo selezionato con all'interno il turtlebot3 e rtab_mapping, con filtri voxel e plane segmentation;
6. Per muovere il turtlebot eseguire il comando **ros2 run teleop_twist_keyboard teleop_twist_keyboard** in un'altra shell. 
_____________________________________________
Per eseguire la guida autonoma:
1. ros2 launch point_cloud_perception rtab_mapping_filtred.launch.py
2. ros2 run point_cloud_perception frontier_exploration.py
3. ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true autostart:=true params_file:=src/ros2_learners/navigation_tb3/config/tb3_nav2_params.yaml


7. Una volta salvata la mappa in /ros_workspace/src/ros2_learners/point_cloud_perception/pont_clouds, eseguire il comando **pcl_viewer mappa.pcd** per visualizzare la mappa. Nel caso in cui si vogliano visualizzare le tre mappe contemporaneamente basta inserire i nomi degli altri file .pcd, con il vantaggio che cliccando i tasti 1, 2 e 3 è possibili scegliere quale mappa visualizzare.


