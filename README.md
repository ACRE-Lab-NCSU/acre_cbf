# Introduction
**acre_cbf** is a ROS2 Package for synthesizing control barrier functions in real-time from various data sources. The package currently supports the following methods.

| Data Source | Method                                     | Node    |
| :---------- | :----------------------------------------- | :------ |
| LiDAR       | Gaussian-smoothed Signed Distance Field    | sdf_cbf |

# Dependencies
The **acre_cbf** package depends on the following tools, packages, and libraries. We have provided a Docker file for easy deployment.
- [Ubuntu 22.04](https://releases.ubuntu.com/jammy/)
- [Docker](https://www.docker.com/)
- [ROS2 Humble](https://docs.ros.org/en/humble/index.html)
- [Point Cloud Library](https://pointclouds.org/)
- [ANYbotics grid_map](https://github.com/anybotics/grid_map)

# Build
1. Build the Docker image
    ```shell
    docker build --no-cache -t acre_cbf .
    ```
2. Run the Docker image
    ```shell
    chmod +x run.sh
    ./run.sh
    ```

# Run
Run using ```ros2 run```
```shell
ros2 run acre_cbf sdf_cbf # --ros-args --params-file config/sdf_cbf_config.yaml
```

Run using ```ros2 launch```
```shell
ros2 launch acre_cbf sdf_cbf.launch.py config_file:=config/sdf_cbf_config.yaml
```

# Config
#### sdf_cbf
The config file for the sdf_cbf node can be found at ```config/sdf_cbf_config.yaml```
| Name                | Type   | Description |
| :------------------ | :----: | :---------- |
| point_cloud_topic   | string | ROS2 topic name of the point cloud used in creating the grid map. This point cloud should be preprocessed before being used by this node. |
| odom_topic          | string | ROS2 topic name of the odometry used for localization. |
| nominal_cmd_topic   | string | ROS2 topic name of the nominal control command that is fed into the CBF. |
| safe_cmd_topic      | string | ROS2 topic name of the safe control command produced by the CBF. |
| min_obstacle_height | double | Minimum height to be considered for obstacles when creating the obstacle layer of the grid map. |
| max_obstacle_height | double | Maximum height to be considered for obstacles when creating the obstacle layer of the grid map. |
| resolution          | double | Resolution of the grid map. |
| size_x              | double | size of the grid map in the x-axis. |
| size_y              | double | size of the grid map in the y-axis. |
| min_hits            | int    | Minimum number of point cloud point in a grid map cell to consider that cell as occupied. |
| min_hit_ratio       | double | TODO |
| robot_length        | double | Length of the robot in meters. |
| robot_width         | double | Width of the robot in meters. |
| sigma               | double | The standard deviation used in the gaussian blur. A higher sigma will blur the SDF more while a smaller sigma will be less blured. |
| obstacle_inflation  | double | Factor used to inflate obstacles using dilation. A higher number will inflate obstacles more. Setting this value to 0.0 turns off obstacle inflation. |
| lookahead_dist      | double | Distance from the robot of the virtual points used in the feedback linearization of the robots unicycle dynamics. Large values tend to degrade performance. |
| alpha               | double | CBF tuning parameter that determines how aggressively the safety filter reacts when approaching the boundary of the safe set. |
