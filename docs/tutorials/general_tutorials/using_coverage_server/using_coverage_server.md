# Using the Coverage Server { #using-coverage-server }

## Overview

This tutorial shows how to plan complete coverage paths with the Coverage Server from [opennav_coverage](https://github.com/open-navigation/opennav_coverage).
Complete coverage planning computes a path that passes over every part of a field or zone, for tasks like mowing, cleaning, spraying or planting.
The server is built on [Fields2Cover](https://github.com/Fields2Cover/Fields2Cover) and plans in these stages:

1. **[Headland](https://fields2cover.github.io/source/tutorials/headland_generator.html)**: a band along the field boundary and around each void that is kept free for turning.
2. **[Decomposition](https://fields2cover.github.io/source/tutorials/decomposition.html)** (optional): the area inside the headland is split into simpler cells.
3. **[Swaths](https://fields2cover.github.io/source/tutorials/swath_generator.html)**: parallel passes, one operation width apart, that cover the area inside the headland.
4. **[Route](https://fields2cover.github.io/source/tutorials/route_planning.html)**: the order in which the swaths are driven.
5. **[Path](https://fields2cover.github.io/source/tutorials/path_planning.html)**: the drivable path through the route, with turns that respect the robot's turning radius.

Each stage links to its [Fields2Cover tutorial](https://fields2cover.github.io/source/tutorials.html), which explains the stage and its options in more detail.

<figure markdown="span">
  ![The planning stages on one field](assets/coverage_stages.png){ width="100%" }
  <figcaption>The stages on an L-shaped field with a pond: the headland, the cells of a decomposition, the swaths of each cell, the route order from dark to light, and the final path.</figcaption>
</figure>

The result contains a `nav_msgs/Path` that a controller can follow directly, and the same plan split into swaths and turns.

<figure markdown="span">
  ![Coverage path of a rectangular field](assets/coverage_basic.png){ width="700px" }
  <figcaption>A 20 m by 12 m field with a 1 m headland: the swaths in blue and the turns that connect them in orange.</figcaption>
</figure>

On top of these stages, the server can:

- decompose fields with voids or concave shapes into cells and plan each cell on its own,
- order the swaths with a traveling salesman (TSP) solver, starting and ending at a given pose.

The `opennav_row_coverage` server in the same project plans along rows annotated in a field file instead of generating swaths.
See the opennav_coverage README for it.

## Requirements

It is assumed ROS 2 and Nav2 are installed or built locally.
opennav_coverage is built from source: clone the branch for your ROS 2 distribution into your workspace.

| ROS 2   | opennav_coverage branch | Fields2Cover |
|---------|-------------------------|--------------|
| Rolling | `main`                  | 2.1.1        |
| Lyrical | `lyrical`               | 2.1.1        |
| Jazzy   | `jazzy-v2`              | 2.1.1        |
| Humble  | `humble-v2`             | 2.1.1        |

Fields2Cover 2.1.1 is released as a binary for Humble, Jazzy and Lyrical, so `rosdep install --from-paths src --ignore-src -y` installs it.
Rolling has no Fields2Cover 2.1.1 binary yet, so on `main` it is built from source: run `vcs import src < src/opennav_coverage/.github/deps.repos` before `rosdep`, which imports Fields2Cover together with the other source dependencies the branch is tested against.

Not every feature in this tutorial is on every branch:

| Feature                                                        | `main` | `lyrical`   | `jazzy-v2`, `humble-v2` |
|----------------------------------------------------------------|--------|-------------|-------------------------|
| Decomposition with `TSP` routes                                | Yes    | Yes         | Yes                     |
| Decomposition with `BOUSTROPHEDON`, `SNAKE` or `SPIRAL` routes | Yes    | Yes         | Coming soon             |
| `TSP` routes and the start pose                                | Yes    | Yes         | Yes                     |
| Robot speeds and the separate `INVALID_COORDS` code            | Yes    | Coming soon | Coming soon             |

The `humble`, `iron`, `jazzy` and `kilted` branches use Fields2Cover 1.2.1 and have none of these features.
The released Fields2Cover binaries are 2.1.1 now, so these branches need Fields2Cover 1.2.1 built from source.

## Configuring the Coverage Server

The server is configured with the robot's geometry and the default settings of each stage.
The examples in this tutorial use the configuration below, for a small robot with a 0.7 m wide tool and a 0.35 m turning radius.
For a full list of parameters and their descriptions, check out the [Coverage Server][coverage-server] configuration guide.

```yaml
coverage_server:
  ros__parameters:
    coordinates_in_cartesian_frame: true
    robot_width: 0.7
    operation_width: 0.7
    min_turning_radius: 0.35
    linear_curv_change: 200.0
    cruise_velocity: 0.5
    turn_velocity: 0.3
    default_headland_type: "CONSTANT"
    default_headland_width: 1.0
    default_swath_type: "NUMBER"
    default_swath_angle_type: "BRUTE_FORCE"
    default_route_type: "BOUSTROPHEDON"
    default_path_type: "DUBIN"
    default_path_continuity_type: "CONTINUOUS"
    default_turn_point_distance: 0.1
```

`operation_width` sets the distance between the swaths, and `min_turning_radius` and `linear_curv_change` shape the turns.
`linear_curv_change` only affects `CONTINUOUS` turns and limits how fast their curvature may change, in 1/m²; the high value here makes the curvature transitions very short, so the turns stay close to plain Dubins turns.
`cruise_velocity` is the robot's speed on the swaths and on the straight connections along the headland, and `turn_velocity` its speed in the curves, in m/s.
The `default_` parameters are the settings used for every stage the request does not configure itself.

!!! note

    Fields2Cover caches the turns it plans and does not take the turn speed or the sampling distance into account.
    Changing `turn_velocity` or `default_turn_point_distance` while the server runs can leave some turns at the old speed or spacing, so set them at startup.
    This affects the requests that use the server's default path mode.
    This is a known Fields2Cover issue and is on the list to fix.

The Coverage Server is a lifecycle node like the other Nav2 servers.
Add it to your launch file and to the `node_names` of a lifecycle manager, or load it into the Nav2 container as the `opennav_coverage_demo` package does:

```python
ComposableNode(
    package='opennav_coverage',
    plugin='opennav_coverage::CoverageServer',
    name='coverage_server',
    parameters=[configured_params],
    remappings=remappings),
```

To try it without a launch file, save the configuration as `coverage_params.yaml`, run the server and activate it by hand:

```bash
ros2 run opennav_coverage opennav_coverage --ros-args --params-file coverage_params.yaml
ros2 lifecycle set /coverage_server configure
ros2 lifecycle set /coverage_server activate
```

## Requesting a Coverage Path

The server offers the `compute_coverage_path` action, of type `opennav_coverage_msgs/action/ComputeCoveragePath`.
The field comes either from polygons in the request or from a GML file:

- `polygons`: the outer boundary first, followed by any voids, the areas to leave out such as a pond or a building. Every ring must be closed by repeating its first point at the end. Points use `axis1` and `axis2` because they can be cartesian or GPS coordinates. Set `frame_id` to the frame of the coordinates, for example `map`.
- `use_gml_file` and `gml_field`: the path to a GML file, which carries its own coordinate reference system.

If `coordinates_in_cartesian_frame` is `false`, the server reads the coordinates as GPS, with the longitude in `axis1` and the latitude in `axis2`.
For GPS polygons, set `frame_id` to their coordinate system, for example `EPSG:4326` for WGS84. A frame name such as `map` fails with `INVALID_COORDS`.
The server plans in UTM and returns the result in GPS coordinates again, with the same `frame_id`.
The coordinates in the request are 32-bit floats, which rounds GPS coordinates to steps of up to about 1.5 m, depending on the location. A GML file keeps the full precision.

The request also selects the stages to run:

| Field               | Default | Effect                                                                   |
|---------------------|---------|--------------------------------------------------------------------------|
| `generate_headland` | `true`  | Remove the headland before generating swaths.                            |
| `generate_decomp`   | `false` | Decompose the field into cells, see [Fields with Voids and Concave Shapes](#fields-with-voids-and-concave-shapes). |
| `generate_route`    | `true`  | Order the swaths.                                                        |
| `generate_path`     | `true`  | Connect the ordered swaths with turns. Requires `generate_route`.        |

Swaths are always generated.
Each stage is configured by a mode message: `headland_mode`, `decomp_mode`, `swath_mode`, `route_mode` and `path_mode`.
A stage whose `mode` is left unset (`"UNKNOWN"`, the message default) uses the server's `default_` parameters.
Once you set a mode, the server reads all the fields of that message from the request, so fill them in as well.
In `swath_mode`, set `mode`, together with `objective` for `BRUTE_FORCE` or `best_angle` for `SET_ANGLE`. The Fields2Cover [objective functions](https://fields2cover.github.io/source/tutorials/objective_functions.html) tutorial describes each objective.
In `path_mode`, set both `mode` and `continuity_mode`: if either is unset, the whole path mode falls back to the defaults without a warning.
`row_swath_mode` belongs to the row coverage server; setting it here rejects the request.

If the headland cuts the field into separate pieces, for example at a narrow neck, only one of the pieces is planned and the others are left out without a warning.

The Python client below requests a plan for the field in the first figure.
It only sets the headland, so the swaths, route and path use the defaults from the configuration above.

```python
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from opennav_coverage_msgs.action import ComputeCoveragePath
from opennav_coverage_msgs.msg import Coordinate, Coordinates


def to_coordinates(ring):
    return Coordinates(coordinates=[Coordinate(axis1=float(x), axis2=float(y)) for x, y in ring])


def main():
    rclpy.init()
    node = Node('coverage_client')
    client = ActionClient(node, ComputeCoveragePath, 'compute_coverage_path')
    client.wait_for_server()

    goal = ComputeCoveragePath.Goal()
    goal.frame_id = 'map'
    # The outer boundary first, then any voids. Every ring repeats its first point at the end.
    field = [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (0.0, 12.0), (0.0, 0.0)]
    goal.polygons = [to_coordinates(field)]
    goal.headland_mode.mode = 'CONSTANT'
    goal.headland_mode.width = 1.0

    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future)
    goal_handle = send_future.result()
    if not goal_handle.accepted:
        node.get_logger().error('Coverage goal was rejected')
        rclpy.shutdown()
        return

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    result = result_future.result().result
    if result.error_code != ComputeCoveragePath.Result.NONE:
        node.get_logger().error(f'Coverage planning failed with error code {result.error_code}')
    else:
        node.get_logger().info(
            f'{len(result.coverage_path.swaths)} swaths, {len(result.coverage_path.turns)} turns, '
            f'{len(result.nav_path.poses)} poses, task time {result.task_time:.0f} s')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

It reports 14 swaths, 13 turns and 2663 poses.
`to_coordinates` converts the points to `float` because a Python `int` in a `Coordinate` is sent as 0 without an error.
You can also send a request from the command line, which prints the whole result, every pose included:

```bash
ros2 action send_goal /compute_coverage_path opennav_coverage_msgs/action/ComputeCoveragePath \
  "{frame_id: map, polygons: [{coordinates: [{axis1: 0.0, axis2: 0.0}, {axis1: 20.0, axis2: 0.0}, {axis1: 20.0, axis2: 12.0}, {axis1: 0.0, axis2: 12.0}, {axis1: 0.0, axis2: 0.0}]}]}"
```

## Using the Result

The result contains:

- `nav_path`: the whole plan as a `nav_msgs/Path` in the request's frame, or in GPS coordinates for GPS requests. The swaths are sampled every `default_turn_point_distance`. A controller can follow it directly, for example with the `FollowPath` behavior tree node.
- `coverage_path`: the same plan as ordered `swaths`, each with its start and end point, and `turns`, one `nav_msgs/Path` for each curve that connects them. Use it when the robot works differently on swaths and in turns. `swaths_ordered` and `contains_turns` tell whether the route and path stages ran.
- `coverage_path.velocities` and `coverage_path.is_backward`: one entry for each pose of `nav_path`. `is_backward` marks reversing, which `REEDS_SHEPP` turns can contain. `velocities` holds `cruise_velocity` on the swaths and straight connections and `turn_velocity` in the curves.
- `task_time`: the time to drive `nav_path` at those velocities, in seconds.
- `planning_time` and `error_code`.

The straight parts of the connections that run along the headland or between cells, and the legs to and from a start pose, are reported as swaths in `coverage_path`, and the corners between them as separate turns.
Such a straight part is merged into the swath next to it when no turn separates them, so `coverage_path` can hold more or fewer swaths than the field has.
Use `nav_path` for the exact line the robot drives.
In C++, `opennav_coverage::util::PathComponentsIterator` from `opennav_coverage/utils.hpp` walks through the swaths and turns in driving order.

When planning fails, `error_code` tells why, and the server log has the details:

| Code  | Name                                | Cause                                                                                         |
|-------|-------------------------------------|-----------------------------------------------------------------------------------------------|
| `801` | `INTERNAL_F2C_ERROR`                | Fields2Cover failed while planning.                                                           |
| `802` | `INVALID_MODE_SET`                  | A mode is invalid or not supported in this combination, or the headland leaves nothing to cover. |
| `803` | `INVALID_REQUEST`                   | `generate_path` without `generate_route`, or `row_swath_mode` set.                            |
| `805` | `INVALID_COORDS`                    | A missing or malformed field, or a GPS request whose `frame_id` is not a coordinate system.  |

## Fields with Voids and Concave Shapes

<figure markdown="span">
  ![The same field planned with three route settings](assets/coverage_route_modes.png){ width="100%" }
  <figcaption>An L-shaped field with a void, planned with an ordering pattern, with TSP, and with decomposition and TSP.</figcaption>
</figure>

The left plan orders the swaths of the whole field with `BOUSTROPHEDON`.
The ordering patterns (`BOUSTROPHEDON`, `SNAKE`, `SPIRAL` and `CUSTOM`) only sort the swaths and connect each swath to the next with one turn that ignores the boundary, so on a field with voids or a concave boundary the turns can cross a void or leave the field.
`TSP` (middle) connects swaths that are far apart along the inner edge of the headland instead, see [Ordering Swaths with TSP](#ordering-swaths-with-tsp).
Decomposition (right) splits the area inside the headland into cells.
With the `BRUTE_FORCE` swath angle type, each cell gets the swath angle that suits it best.
Each cell is ordered on its own, and the cells are linked along the borders between them.

The plan on the right comes from this goal setup in the client above:

```python
    field = [(0.0, 0.0), (32.0, 0.0), (32.0, 14.0), (16.0, 14.0), (16.0, 26.0), (0.0, 26.0), (0.0, 0.0)]
    pond = [(21.0, 4.0), (26.0, 4.0), (26.0, 9.0), (21.0, 9.0), (21.0, 4.0)]
    goal.polygons = [to_coordinates(field), to_coordinates(pond)]
    goal.headland_mode.mode = 'CONSTANT'
    goal.headland_mode.width = 1.0
    goal.generate_decomp = True
    goal.decomp_mode.mode = 'BOUSTROPHEDON'
    goal.decomp_mode.split_angle = 1.5708  # split lines along the y axis
    goal.route_mode.mode = 'TSP'
```

- `decomp_mode.mode`: `TRAPEZOIDAL` draws a split line through every vertex of the field. `BOUSTROPHEDON` only splits at the vertices where the line reaches into the field on both sides, which gives fewer, larger cells.
- `decomp_mode.split_angle`: the direction of the split lines in radians, where 0 is along the x axis. 0 in the request uses `default_decomp_split_angle`; to split along the x axis when that default is not 0, use π, which gives the same lines.
- `route_headland_width`: the width of the corridor kept free along the borders between neighboring cells, to travel from one cell to the next. 0 uses the operation width. The corridor is taken from the smaller of the two cells, and only carved when `generate_headland` is `true`. Fields2Cover carves it with `CorridorHL`, see its [headland](https://fields2cover.github.io/source/tutorials/headland_generator.html) and [decomposition](https://fields2cover.github.io/source/tutorials/decomposition.html) tutorials.

<figure markdown="span">
  ![BOUSTROPHEDON and TRAPEZOIDAL decomposition of the same field](assets/coverage_decomp_methods.png){ width="100%" }
  <figcaption>A field with slanted edges and a pond, split with lines along the y axis. BOUSTROPHEDON only splits beside the pond, TRAPEZOIDAL also at the corners of the field.</figcaption>
</figure>

If `decomp_mode.mode` is unset, the server uses `default_decomp_type`, which is `NONE` by default, so `generate_decomp` alone does not split the field.
Setting `default_generate_decomp` to `true` decomposes every request.

Keep in mind:

- The headland is removed from the whole field before decomposing it, so all cells share one headland.
- `CUSTOM` routes cannot be used with decomposition, because one swath order cannot be split across cells. On `jazzy-v2` and `humble-v2`, decomposition needs a `TSP` route.
- With `TSP`, `tsp_time_limit` applies to each cell, so more cells take longer to plan.
- A `route_headland_width` that is too wide for a narrow cell removes that cell from the plan. If the headland leaves nothing to cover, the request fails with `INVALID_MODE_SET`.

## Ordering Swaths with TSP

Setting `route_mode.mode` to `TSP` orders the swaths by solving a traveling salesman problem with OR-Tools, through Fields2Cover's [route planner](https://fields2cover.github.io/source/tutorials/route_planning.html).
Swaths that are far apart are connected along the inner edge of the headland, which keeps the connections inside the field even when the field is not convex.
The other fields of `route_mode` tune the solver:

| Field                    | Default  | Meaning                                                                                       |
|--------------------------|----------|-----------------------------------------------------------------------------------------------|
| `tsp_redirect_swaths`    | `true`   | Allow driving a swath in either direction to shorten the connections. With `false`, each swath keeps the direction it was generated in. |
| `tsp_time_limit`         | `1`      | Time limit of the solver, in seconds.                                                         |
| `tsp_search_for_optimum` | `false`  | Use guided local search, which can find a shorter route but always runs until the time limit. |
| `tsp_d_tol`              | `0.0001` | Distance in meters under which a point counts as lying on a border when the route graph is built. |

With `default_route_type: "TSP"`, requests that leave `route_mode.mode` unset use the same settings from the `default_tsp_` parameters.

### Starting from a Pose

With `use_start_pose` set to `true`, the route starts at `start_pose` and comes back to it at the end.
`start_pose` uses the same coordinates as the polygons, so it is a longitude and latitude for GPS requests.

```python
    field = [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (0.0, 12.0), (0.0, 0.0)]
    goal.polygons = [to_coordinates(field)]
    goal.headland_mode.mode = 'CONSTANT'
    goal.headland_mode.width = 1.0
    goal.route_mode.mode = 'TSP'
    goal.use_start_pose = True
    goal.start_pose = Coordinate(axis1=0.5, axis2=0.5)
```

<figure markdown="span">
  ![TSP route that starts and ends at a pose](assets/coverage_start_pose.png){ width="700px" }
  <figcaption>The route leaves the start pose in the corner of the headland and returns to it along the headland.</figcaption>
</figure>

- In a decomposed field, the start pose only selects the cell to start in. The route begins at whichever end of that cell's route is closer and does not return to the pose.
- With `BOUSTROPHEDON`, `SNAKE`, `SPIRAL` or `CUSTOM` on a field that is not decomposed, the start pose is ignored with a warning.
- The start pose is joined with a straight segment to the nearest point on the edge of the area inside the headland. For a pose outside the field or beyond a void, this segment can cross the field boundary or the void.

## Using It in a Behavior Tree

`opennav_coverage_bt` provides the `ComputeCoveragePath` node, which calls the server, and `CancelCoverage` to cancel it. Their ports are listed in the [opennav_coverage README](https://github.com/open-navigation/opennav_coverage#behavior-tree-nodes).
The field comes from a GML file (`file_field`) or from polygons (`polygons` and `polygons_frame_id`).
Ports cover the stage flags, the decomposition, the route mode with its TSP settings, and the start pose:

```xml
<ComputeCoveragePath nav_path="{path}" polygons="{field_polygon}" polygons_frame_id="{polygon_frame_id}"
                     generate_decomp="true" decomp_mode_type="BOUSTROPHEDON" decomp_split_angle="1.5708"
                     route_mode_type="TSP" tsp_time_limit="2"
                     use_start_pose="true" start_pose="0.5;0.5;0.0"
                     error_code_id="{compute_coverage_error_code}"/>
```

The headland, swath and path modes and `route_headland_width` have no ports, so requests from a behavior tree use the server's `default_` parameters for them.
The spiral size and the custom swath order have no ports either, so for `SPIRAL` and `CUSTOM` routes leave `route_mode_type` unset and set `default_route_type` on the server.

`opennav_coverage_navigator` adds the `NavigateCompleteCoverage` action to the BT Navigator, the coverage counterpart of `NavigateToPose`.
Its goal holds the field, as `polygons` with a `frame_id` or as a GML file in `field_filepath`, and optionally the `behavior_tree` to run.
The default behavior tree reads the polygons, computes the coverage path and follows it with the controller server.
To use `field_filepath`, pass it to the `file_field` port in your own behavior tree.
To enable it, add the navigator plugin and the coverage behavior tree nodes to the BT Navigator:

```yaml
bt_navigator:
  ros__parameters:
    navigators: ['navigate_complete_coverage']
    navigate_complete_coverage:
      plugin: "opennav_coverage_navigator/CoverageNavigator"
    error_code_name_prefixes: ["compute_path", "follow_path", "compute_coverage"]
    plugin_lib_names:
      - opennav_compute_complete_coverage_action_bt_node
      - opennav_cancel_complete_coverage_action_bt_node
```

The snippet only shows the coverage entries: keep your other navigators in `navigators`, and add `navigate_complete_coverage` to them.
On `jazzy-v2` and `humble-v2`, list the error codes with `error_code_names: ["compute_path_error_code", "follow_path_error_code", "compute_coverage_error_code"]` instead of `error_code_name_prefixes`.
On Humble, `plugin_lib_names` must also list Nav2's own behavior tree nodes, as in the `opennav_coverage_demo` parameters of `humble-v2`.

The `opennav_coverage_demo` package puts all of this together in simulation, with `ros2 launch opennav_coverage_demo coverage_demo_launch.py`.

## Visualizing the Plan

The server publishes the last plan on these topics, in the `map` frame:

| Topic                             | Type                           | Content                                         |
|-----------------------------------|--------------------------------|-------------------------------------------------|
| `coverage_server/coverage_plan`   | `nav_msgs/Path`                | The whole path.                                 |
| `coverage_server/field_boundary`  | `geometry_msgs/PolygonStamped` | The outer boundary of the field.                |
| `coverage_server/planning_field`  | `geometry_msgs/PolygonStamped` | The outer boundary of the area inside the headland. |
| `coverage_server/swaths`          | `visualization_msgs/Marker`    | The swaths, as line segments.                   |

A topic is only published if it has a subscriber when the plan is computed, so open RViz before sending the request.
Because the topics are transient local, a display added later still receives the last plan that was published.
For GPS requests, they show the plan in UTM coordinates.
