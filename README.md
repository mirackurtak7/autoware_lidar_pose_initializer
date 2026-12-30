# autoware_lidar_pose_initializer

## Purpose

This node finds the initial pose of a standing vehicle without GNSS and without a manual 2D Pose Estimate. It compares a lidar scan with the point cloud map along all lanes of the vector map and passes the result to `autoware_pose_initializer`.

It is meant for places where GNSS is missing or not reliable. The NDT align service needs a rough pose to begin with, this node needs none.

### Relation to the existing methods

| Method                                                 | Needs                    | Searches                    |
| ------------------------------------------------------ | ------------------------ | --------------------------- |
| `autoware_pose_initializer` with GNSS (`method: AUTO`) | GNSS, then NDT alignment | around the GNSS position    |
| `autoware_pose_initializer` with a pose from RViz      | a person                 | around the given pose       |
| `autoware_lidar_pose_initializer` (this package)       | a standing vehicle       | all lanes of the vector map |

This package does not replace `autoware_pose_initializer`. It is a client of its service `/localization/initialize`, and no other package has to be changed.

## Inner-workings / Algorithms

### Architecture

![architecture](./media/architecture.svg)

### Sequence

```mermaid
sequenceDiagram
  participant U as RViz panel / user
  participant L as lidar_pose_initializer
  participant M as map loader
  participant P as pose_initializer
  participant E as EKF and NDT
  U->>L: ~/start
  L-->>U: accepted, or rejected with the reason
  Note over L: waits until the vehicle stands
  L->>M: partial map along the lanes
  M-->>L: point cloud map
  Note over L: searches with scan 1
  L->>M: partial map around the winner
  M-->>L: point cloud map
  Note over L: confirms with scan 2
  L->>P: /localization/initialize (DIRECT)
  P->>E: stop, /initialpose3d, start
  P-->>L: initialization state INITIALIZED
```

### Search

```mermaid
flowchart TD
  start(["~/start, or the start of the node"]) --> wait["Wait for the inputs and a standing vehicle"]
  wait --> prepare["Level the scan, remove vehicles and people"]
  prepare --> coarse["Coarse search along all lanes, in all headings"]
  coarse --> icp["Align the best results with ICP"]
  icp --> check{"Good overlap and clearly better than every other place?"}
  check -- yes --> second{"Second scan confirms the pose?"}
  second -- yes --> initialize["/localization/initialize, DIRECT"]
  check -- no --> retry{"Attempts left?"}
  second -- no --> retry
  retry -- yes --> wait
  retry -- no --> stop(["No pose is sent"])
```

1. **Coarse search.** The positions up to `search_radius` from the lane bounds are rated on a grid, on the ground of the map. The value of a heading is how much better the scan fits than in the average of all headings, because between trees every scan fits a little.
2. **Rays.** At a wrong place the lidar looks through walls and trees of the map. This is counted against a result.
3. **Alignment.** The best results are aligned with a point-to-point ICP, the winner also to the surfaces of the map.
4. **Decision.** `misfit = 1 - overlap + ray_weight * (share of the map in view that rays pass through)`. A pose is accepted if its overlap is at least `min_overlap` and every other pose has at least `min_rival_ratio` times its misfit. If not, no pose is sent.
5. **Confirmation.** The search around the winner is repeated with a new scan.

Between two searches the node does not receive point clouds and does not calculate.

### Source files

| File                              | Content                                                |
| --------------------------------- | ------------------------------------------------------ |
| `lidar_pose_initializer_node.cpp` | Interfaces, order of the steps, attempts               |
| `stop_check.cpp`                  | Whether the vehicle stands                             |
| `lane_points.cpp`                 | Positions to search from the vector map                |
| `scan.cpp`                        | Leveling, removal of vehicles and people, downsampling |
| `coarse_search.cpp`               | Grid search over positions and headings                |
| `map_index.cpp`, `search_map.cpp` | The prepared map, rays, ICP                            |
| `selection.cpp`                   | Whether the best pose can be trusted                   |
| `rviz_plugin/`                    | The RViz panel, a separate library                     |

## Inputs / Outputs

### Input

| Name                           | Type                                                           | Description                             |
| ------------------------------ | -------------------------------------------------------------- | --------------------------------------- |
| `~/input/pointcloud`           | `sensor_msgs::msg::PointCloud2`                                | Full lidar scan, received while needed  |
| `~/input/vector_map`           | `autoware_map_msgs::msg::LaneletMapBin`                        | The lanes to search                     |
| `~/input/initialization_state` | `autoware_adapi_v1_msgs::msg::LocalizationInitializationState` | A search stops when this is INITIALIZED |
| `~/input/twist`                | `geometry_msgs::msg::TwistWithCovarianceStamped`               | No search while the vehicle moves       |
| `/tf`, `/tf_static`            | `tf2_msgs::msg::TFMessage`                                     | From the lidar to `base_frame`          |

### Output

| Name           | Type                                    | Description                                       |
| -------------- | --------------------------------------- | ------------------------------------------------- |
| `/diagnostics` | `diagnostic_msgs::msg::DiagnosticArray` | Result of every attempt: overlap, misfit, message |

### Service

| Name      | Type                     | Description                                                               |
| --------- | ------------------------ | ------------------------------------------------------------------------- |
| `~/start` | `std_srvs::srv::Trigger` | Search now. Rejected if localization is initialized or the vehicle moves. |

### Client

| Name                 | Type                                                      | Description                  |
| -------------------- | --------------------------------------------------------- | ---------------------------- |
| `~/partial_map_load` | `autoware_map_msgs::srv::GetPartialPointCloudMap`         | The point cloud map          |
| `~/initialize`       | `autoware_localization_msgs::srv::InitializeLocalization` | Sends the pose with `DIRECT` |

## Parameters

The values are in [`config/lidar_pose_initializer.param.yaml`](./config/lidar_pose_initializer.param.yaml), their descriptions in [`schema/lidar_pose_initializer.schema.json`](./schema/lidar_pose_initializer.schema.json).

## How to build

Tested with Autoware 2.0.0 built from source, ROS 2 Humble and Ubuntu 22.04. In the workspace of Autoware:

```bash
cd ~/autoware
git clone https://github.com/mirackurtak7/autoware_lidar_pose_initializer.git src/autoware_lidar_pose_initializer
colcon build --symlink-install --packages-select autoware_lidar_pose_initializer --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## How to run

Start Autoware with `gnss_enabled:=false`, then:

```bash
ros2 launch autoware_lidar_pose_initializer lidar_pose_initializer.launch.xml
```

To search again later:

```bash
ros2 service call /lidar_pose_initializer/start std_srvs/srv/Trigger
```

## RViz panel

`LidarPoseInitializerPanel` starts a search with a button and shows the result. Add it in RViz with _Panels_ > _Add New Panel_ > `autoware_lidar_pose_initializer/LidarPoseInitializerPanel`.

The button **Search** makes Autoware forget its pose and calls `/lidar_pose_initializer/start`. This needs `gnss_enabled:=false`, otherwise Autoware initializes itself with GNSS.

| Row              | Meaning                                                             |
| ---------------- | ------------------------------------------------------------------- |
| GNSS (reference) | Position from GNSS, only for comparison. The node does not get it.  |
| Lidar search     | Pose found by the node and its distance to GNSS                     |
| Match            | Overlap with the map and how much better it is than the second best |
| Autoware         | Present pose of the localization and its distance to GNSS           |

These values are saved in the RViz config:

| Name               | Default                                  | Description                                                      |
| ------------------ | ---------------------------------------- | ---------------------------------------------------------------- |
| `Antenna Forward`  | 0.0                                      | Distance from `base_link` forward to the GNSS antenna [m]        |
| `GNSS Topic`       | `/sensing/gnss/pose`                     | `geometry_msgs::msg::PoseStamped` in the map frame               |
| `Live Cloud Topic` | `/sensing/lidar/concatenated/pointcloud` | Displays of this topic are hidden until the vehicle is localized |

## Assumptions / Known limits

- The vehicle has to stand still. While it moves no search starts, and a running attempt is stopped as soon as it moves off. Without a velocity on `~/input/twist` the node waits; `stop_check.enabled: false` turns the check off.
- The vehicle has to be within `search_radius` (5 m) of a lane bound, see the figure below.
- In dense crowds, in very open areas and at places that look alike, such as a straight tunnel, it may find no clear winner. Then it sends no pose.
- Do not lower `min_overlap` or `min_rival_ratio`. They prevent wrong poses.

![search area on the Shinjuku map of AWSIM](./media/search_area_awsim.png)

## License

Apache License 2.0. The figure of the search area is drawn from the Shinjuku map of AWSIM and is under [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/).

The package was developed with the help of an AI coding assistant (Claude).
