# Navigating with a Route Corridor { #navigating-with-a-route-corridor }

The **Route Corridor Layer** is a costmap plugin developed for ROS 2 Navigation2 (Nav2) that aims to restrict local trajectory planning when a robot follows a predefined route graph.

In conventional route-based navigation, the Route Server computes a path along the route graph. However, the local controller may generate trajectories that deviate significantly from the intended route when avoiding obstacles or optimizing motion. This can be undesirable in structured environments such as warehouses, factories, and autonomous transportation systems, where robots are expected to remain within designated lanes or operating areas.
![alt text](assets/route_corridor_warehouse.gif)
The Route Corridor Layer addresses this problem by dynamically generating a virtual navigation corridor around the planned route. The corridor defines the permissible deviation from the reference path through a configurable `max_deviation` parameter.

## Requirements

- ROS 2, Gazebo
- The TurtleBot3 simulation package (`nav2_minimal_tb3_sim`). Follow the [Quickstart][quickstart] to verify that the simulation runs.
- A Nav2 build with the Route Corridor Layer. See [Build and Install][build-and-install] for instructions on building Nav2 from source.
- `nav2_bringup` includes the sandbox map and route graph used in this tutorial.

## Set up the TurtleBot3 simulation

### Select the route behavior tree

In `nav2_bringup/params/nav2_params.yaml`, set `default_nav_to_pose_bt_xml` under the existing `bt_navigator.ros__parameters` section to `navigate_with_route_tracking_w_recovery.xml`. This behavior tree is designed to work with the Route Corridor Layer. It enables the corridor during route following and disables it when the robot is outside the route, also performing clearing of the corridor boundaries when necessary. The route corridor layer should not be used with any other behavior tree.

```yaml
bt_navigator:
  ros__parameters:
    default_nav_to_pose_bt_xml: "$(find-pkg-share nav2_bt_navigator)/behavior_trees/navigate_with_route_tracking_w_recovery.xml"
```

### Adjust the local costmap frame (optional)

The local costmap uses `odom` by default. On each local costmap update, the Route Corridor Layer transforms the route from `map` to `odom` using the latest available transform.
Depending on your localization method and how often it updates the `map` → `odom` transform, the local corridor may appear to jitter relative to the global corridor in RViz.

If you see this jitter, try changing `global_frame` from `odom` to `map` in the existing local costmap section of `nav2_bringup/params/nav2_params.yaml`.
This puts both corridors in the same frame.

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: map
```

### Add an obstacle in Gazebo

The demo adds a small blue box near the route graph, the box leaves enough room for the TurtleBot3 to pass on the south side.

To add the obstacle, insert this block just before `</world>` in `nav2_minimal_tb3_sim/worlds/tb3_sandbox.sdf.xacro`.

```xml
<include>
  <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Small Blue Box/5</uri>
  <pose>0.622099 -0.256511 0.000075 0 0.000001 0</pose>
</include>
```

Rebuild both packages after the changes.

## Avoid the box with the route corridor enabled

Launch the TurtleBot3 simulation with the corridor enabled.

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py use_route_corridor:=True
```

The launch file loads the sandbox map and `turtlebot3_graph.geojson`, then opens RViz.
Append `headless:=False` to the launch command to see Gazebo alongside RViz.

1. Use **2D Pose Estimate** in RViz to set the robot's initial pose.
2. Enable **Local Costmap**. To see the local plan add a **Path** display for `/controller_server/optimal_path` and set **Pose Style** to **Arrows**. You can define the local planner to be different in nav2_params.yaml.
3. Once Nav2 is active, use **Nav2 Goal** to give it a goal near node **12**.

The local plan curves around the box, allowing the TurtleBot3 to pass it while remaining within the corridor. If the obstacle is too close to the route, it should trigger replanning or cause the navigation goal to be aborted. 

![alt text](assets/local_planner_with_route_corridor.gif)

## Compare with the default Nav2 setup

Remove the `default_nav_to_pose_bt_xml` override from `nav2_params.yaml` to restore Nav2's default `navigate_to_pose_w_replanning_and_recovery.xml` tree.
Keep the box and controller settings the same and relaunch. The `use_route_corridor` argument defaults to `False`.

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py
```

Set the same initial pose and goal in RViz. Nav2 now plans to the goal in free space.
Near node 6, the local plan swings farther from the box. The controller still avoids obstacles and can use free space beyond the previous corridor.
![alt text](assets/local_planner_without_route_corridor.gif)

## How the behavior tree switches the corridor on and off

To prevent the corridor from "trapping" the robot during navigation, the `SetRouteCorridor` subtree in `navigate_with_route_tracking_w_recovery.xml` automatically changes `route_corridor_layer.enabled` in both costmaps.


| Navigation stage | Corridor | How the BT plans the path                                                   |
| ---------------- | -------- | --------------------------------------------------------------------------- |
| First mile       | Disabled | `ComputePathToPose` connects the robot to the start of the route if needed. |
| Route following  | Enabled  | `FollowPath` sends the path from `ComputeRoute` to the controller.          |
| Last mile        | Disabled | `ComputePathToPose` connects the end of the route to the goal if needed.    |

The following video shows how the corridor is enabled and disabled during navigation.
![alt text](assets/route_corridor_enable_and_disable.gif)

## Tune the corridor

In `nav2_params.yaml`, both `local_costmap` and `global_costmap` load `route_corridor_layer` after the inflation layer.
The TurtleBot3 demo uses the following settings in both costmaps.

```yaml
route_corridor_layer:
  plugin: "nav2_costmap_2d::RouteCorridorLayer"
  enabled: ROUTE_CORRIDOR_ENABLED
  max_deviation: 0.2
  recovery_cost: 200
```

# Route Corridor Layer tuning guide

Start with these values and adjust one parameter at a time.

```yaml
route_corridor_layer:
  max_deviation: 0.2
  recovery_cost: 200
```

## `max_deviation`

`max_deviation` sets the distance in meters from the route centerline to each side of the corridor. Use a positive, finite value. At `0.2`, the corridor extends 20 cm on each side, giving a nominal width of 40 cm.

Check the tightest turn and narrowest passage with the robot’s full footprint. Leave enough room for the footprint to clear both boundaries.

## `recovery_cost`

While the robot is inside the corridor, the layer marks the boundaries as lethal. If the robot moves outside, the boundary cost falls back to `recovery_cost` so the robot can cross back in. Once the robot returns, the boundaries become lethal again.

Choose an integer from `1` to `252`. When the robot leaves the corridor, the boundary cost drops to recovery_cost to allow re-entry. If set too high relative to obstacle inflation costs, the controller may prefer navigating through unintended gaps between obstacles over returning to the corridor.
