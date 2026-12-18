# Introduction
**acre_cbf** is a ROS2 Package for synthesizing control barrier functions in real-time from various data sources. The package currently supports the following methods.

| Data Source | Method                                     | Node          |
| :---------- | :----------------------------------------- | :------------ |
| LiDAR       | Gaussian-Smoothed Signed Distance Field    | gauss_sdf_cbf |

# Dependencies
The **acre_cbf** package depends on the following tools, packages, and libraries. We have provided a Docker file for easy deployment.
- [Ubuntu 22.04](https://releases.ubuntu.com/jammy/)
- [Docker](https://www.docker.com/)
- [ROS2 Humble](https://docs.ros.org/en/humble/index.html)
- [Point Cloud Library](https://pointclouds.org/)
- [Octomap](https://octomap.github.io/)
- [ANYbotics grid_map](https://github.com/anybotics/grid_map)
- [acre_core](https://github.com/ACRE-Lab-NCSU/acre_core)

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
### Full System
A CBF implementation and safety filter can be run using the following command:
```shell
ros2 launch acre_cbf cbf_bringup.launch.py
```

### Individual Components
Individual system components can be run using their corresponding launch files:
```shell
ros2 launch acre_cbf octomap.launch.py
ros2 launch acre_cbf gauss_sdf_cbf.launch.py
ros2 launch acre_cbf safety_filter.launch.py
```

### Using ```ros2 run```
Though not recommended individual nodes can be run using the following commands:
```shell
ros2 run acre_cbf gauss_sdf_cbf --ros-args \
  --params-file $(ros2 pkg prefix acre_cbf)/share/acre_cbf/common.yaml \
  --params-file $(ros2 pkg prefix acre_cbf)/share/acre_cbf/gauss_sdf_cbf.yaml \

ros2 run acre_cbf safety_filter --ros-args \
  --params-file $(ros2 pkg prefix acre_cbf)/share/acre_cbf/common.yaml \
  --params-file $(ros2 pkg prefix acre_cbf)/share/acre_cbf/safety_filter.yaml \
```

# Config
Configuration files can be found in ```config/```. It is recommended to alter configuration varibles using these files rather than when running nodes in the command line.

### ```common.yaml```
The ```common.yaml``` file is used to define shared configurations across system components. All of the launch files use and import these configurations.
| Name                | Type   | Default     | Description   |
| :------------------ | :----: | :---------: | :------------ |
| use_sim_time        | bool   | false       | Used by ROS2 to determine if nodes should use the system clock or the ```/clock``` topic. Set to ```true``` if using a rosbag.   |
| odom_topic          | string | /Odometry   | ROS2 topic of the odometry used for localization.   |
| frame_id            | string | camera_init | Fixed world frame of the octomap, odometry, and Gridmap. |

### ```safety_filter.yaml```
| Name                | Type     | Default                    | Description   |
| :------------------ | :------: | :------------------------: | :------------ |
| nominal_cmd_topic   | string   | /acre/nominal_cmd          | ROS2 topic of the nominal control command that is fed into the CBF.   |
| safe_cmd_topic      | string   | /cmd_vel                   | ROS2 topic of the safe control command produced by the CBF. |
| dynamics_model      | string   | acre_core::Unicycle        | Dynamics Model used to compute the safe command. See [acre_core](https://github.com/ACRE-Lab-NCSU/acre_core) for more information on the parameters for each model. |
| barriers            | [string] | ["obstacles"]              | TODO |
| plugin              | string   | "acre_cbf::GridMapBarrier" | CBF implementation plugin. This plugin defines how the CBF is computed. |
| alpha               | double   | 1.0                        | CBF tuning parameter that determines how aggressively the safety filter reacts when approaching the boundary of the safe set. |
| max_age             | double   | 0.5                        | Maximum age in seconds for the Gridmap used to evaluate the CBF. |

### ```gauss_sdf_cbf.yaml```
| Name                | Type     | Default                    | Description   |
| :------------------ | :------: | :------------------------: | :------------ |
| octomap_topic       | string   | /octomap_full              | ROS2 topic of the Octomap used to build the obstacle layer of the Gridmap. This topic should always use octomap_full. |
| map_topic           | string   | /acre/gauss_sdf_cbf        | ROS2 topic of Gridmap storing Gaussian SDF values. |
| min_obstacle_height | double   | 0.05                       | Minimum height to be considered for obstacles when creating the obstacle layer of the Gridmap. |
| max_obstacle_height | double   | 0.50                       | Maximum height to be considered for obstacles when creating the obstacle layer of the Gridmap. |
| resolution          | double   | 0.10 | Resolution of the grid map. |
| size_x              | double   | 8.0  | size of the grid map in the x-axis. |
| size_y              | double   | 8.0  | size of the grid map in the y-axis. |
| occupancy_thres     | double   | 0.5  | Occupancy probability at or above which a cell counts as occupied. |
| sigma               | double   | 0.05 | The standard deviation used in the gaussian blur. A higher sigma will blur the SDF more while a smaller sigma will be less blured. |
| obstacle_inflation  | double   | 0.02 | Factor used to inflate obstacles using dilation. A higher number will inflate obstacles more. Setting this value to 0.0 turns off obstacle inflation. |

### ```octomap_server.yaml```
| Name                            | Type   | Default      | Description   |
| :------------------             | :----: | :---------:  | :------------ |
| resolution                      | double | 0.10         | Voxel size in meters. This value should match the resolution of the Gridmap |
| sensor_model.max_range          | double | 5.0          | Maximum insertion distance in meters.    |
| sensor_model.hit                | double | 0.7          | Probability that a ray is a hit.         |
| sensor_model.miss               | double | 0.4          | Probability that a ray is a miss.        |
| sensor_model.min                | double | 0.12         | Threshold probability to classify a voxel as a  miss.   |
| sensor_model.max                | double | 0.97         | Threshold probability to classify a voxel as a  hit.   |
