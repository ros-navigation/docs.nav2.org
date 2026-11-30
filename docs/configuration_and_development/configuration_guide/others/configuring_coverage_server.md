# Coverage Server { #coverage-server }

Source code on [Github](https://github.com/open-navigation/opennav_coverage).

The Coverage Server in `opennav_coverage` implements the server for handling the complete-coverage planning requests of a given field or zone set in cartesian or GPS coordinates using the Fields2Cover library.
It can also compute coverage route and plans using a precomputed set of rows using the `opennav_row_coverage` server.
It is within the `opennav_coverage` project, not within Nav2 directly, but is planned for a longer-term integration once a few key features are available in Fields2Cover. If you wish to contribute to this effort, please let a maintainer know!
Besides the basic stages, it can decompose fields with voids or concave shapes into cells and order swaths with a TSP solver from a start pose.
See [Using the Coverage Server][using-coverage-server] for a walkthrough of these features.

!!! note

    The `default_` prefixed parameters are used when the action request leaves the matching setting unset, for example when a stage's `mode` is `"UNKNOWN"`. When modes are set in the Action goal, they override the defaults of that stage.
    `default_generate_decomp` instead decomposes every request, and `default_reduce_path` and `default_reduce_min_dist` can only be set as parameters.

## Parameters

### **`coordinates_in_cartesian_frame`**

Type: `bool` Default: `true`

:   Whether or not requests coming into the server will be in cartesian (e.g. meters) or GPS coordinates. If GPS, they are automatically converted into UTM frame (for meters) to compute the coverage paths, then converted back into GPS for the client. For GPS, set the request's `frame_id` to the coordinate system of the polygons, for example `"EPSG:4326"`.

### **`robot_width`**

Type: `double` Default: `2.1`

:   The robot's width in meters.

### **`operation_width`**

Type: `double` Default: `2.5`

:   The robot's operational width (cleaning, planting, etc) for computing coverage swath distances

### **`min_turning_radius`**

Type: `double` Default: `0.4`

:   The robot's minimum turning radius for computing paths connecting route swaths (m)

### **`linear_curv_change`**

Type: `double` Default: `2.0`

:   The robot's maximum linear curvature change for computing paths connecting route swaths (1/m^2)

### **`cruise_velocity`**

Type: `double` Default: `1.0`

:   The robot's speed on the swaths and on straight connections, in m/s. It sets the path's `velocities` and `task_time`.

### **`turn_velocity`**

Type: `double` Default: `0.0`

:   The robot's speed in turns, in m/s. 0 or less uses `cruise_velocity`. Set it at startup: Fields2Cover caches planned turns without their speed, so a change while the server runs can leave some turns at the old speed, in requests that use the default path mode. This is a known Fields2Cover issue and is on the list to fix. The same applies to `cruise_velocity` when `turn_velocity` is 0 or less.

### **`default_allow_overlap`**

Type: `bool` Default: `false`

:   Whether, by default, to allow overlapping of the last row in the coverage plan to obtain coverage at the far edge. Only for `opennav_coverage`.

### **`default_headland_type`**

Type: `string` Default: `"CONSTANT"`

:   The default headland generation method. Constant is the only valid method currently. Only for `opennav_coverage`.

### **`default_headland_width`**

Type: `double` Default: `2.0`

:   The default headland width to remove from the field or zone from coverage planning. Only for `opennav_coverage`.

### **`default_generate_decomp`**

Type: `bool` Default: `false`

:   Whether to decompose the field into cells before generating swaths. When `true`, every request is decomposed, even if the request's `generate_decomp` is `false`. The cells come from `default_decomp_type` or the request's `decomp_mode`, so with `"NONE"` the field stays whole. Only for `opennav_coverage`.

### **`default_decomp_type`**

Type: `string` Default: `"NONE"`

:   The decomposition method used when the request's `decomp_mode` is not set. Options: `"NONE"`, `"TRAPEZOIDAL"`, `"BOUSTROPHEDON"`. `"TRAPEZOIDAL"` splits the field with a line through every vertex, `"BOUSTROPHEDON"` only at the vertices where the line reaches into the field on both sides, which gives fewer, larger cells. Only for `opennav_coverage`.

### **`default_decomp_split_angle`**

Type: `double` Default: `0.0`

:   The direction of the decomposition's split lines, in radians, where 0 is along the x axis. Used when the request's `decomp_mode.split_angle` is 0. Only for `opennav_coverage`.

### **`default_swath_type`**

Type: `string` Default: `"LENGTH"`

:   Objective to use to score swath generation candidates at different angles when using `"BRUTE_FORCE"` swath angle type. Options: `"LENGTH"`, `"COVERAGE"`, `"NUMBER"`, `"NUMBER_MODIFIED"` for `opennav_coverage`. Option: `"OFFSET"`, `"CENTER"`, `"ROWSARESWATHS"` for `opennav_row_coverage`, where the default is `"CENTER"`.
    Note that `"COVERAGE"` takes 10x longer than others. `"NUMBER_MODIFIED"` estimates the number of swaths from the field boundary instead of generating them at every angle, so it is faster than `"NUMBER"`.

### **`default_swath_angle_type`**

Type: `string` Default: `"BRUTE_FORCE"`

:   Mode to use for generating swaths. Need to find optimal angle by the swath generator objectives, if not given. Options: `"BRUTE_FORCE"`, `"SET_ANGLE"`. Only for `opennav_coverage`.

### **`default_step_angle`**

Type: `double` Default: `1.7453e-2`

:   The angular step size to try to find the optimal angle for route objective, when using `"BRUTE_FORCE"` swath angle type. Default is 1 deg in rad units. Only for `opennav_coverage`.

### **`default_swath_angle`**

Type: `double` Default: `0.0`

:   The angle of the swaths in radians, when using `"SET_ANGLE"` swath angle type. Only for `opennav_coverage`.

### **`default_route_type`**

Type: `string` Default: `"BOUSTROPHEDON"`

:   Default order when computing routes to order swaths. Options: `"BOUSTROPHEDON"`, `"SNAKE"`, `"SPIRAL"`, `"CUSTOM"`, `"TSP"`. `"TSP"` orders the swaths by solving a traveling salesman problem with OR-Tools and connects swaths that are far apart along the inner edge of the headland. With a decomposed field, every type except `"CUSTOM"` orders each cell on its own and links the cells along the borders between them.

### **`default_custom_order`**

Type: `vector<int>` Default: `N/A`

:   The default custom swath order for the route planner in the `"CUSTOM"` mode. It must hold every swath index from 0 to the number of swaths minus 1, each exactly once. Only relevant when using the `"CUSTOM"` Route Type.

### **`default_spiral_n`**

Type: `int` Default: `4`

:   Default number of swaths in each spiral group: the swaths are split into groups of this size, and each group is driven as a spiral. Only relevant when using the `"SPIRAL"` Route Type.

### **`default_tsp_redirect_swaths`**

Type: `bool` Default: `true`

:   Whether the TSP solver may drive a swath in either direction to shorten the connections. Only relevant when using the `"TSP"` Route Type.

### **`default_tsp_time_limit`**

Type: `int` Default: `1`

:   Time limit of the TSP solver in seconds. With a decomposed field, the limit applies to each cell. Only relevant when using the `"TSP"` Route Type.

### **`default_tsp_search_for_optimum`**

Type: `bool` Default: `false`

:   Whether the TSP solver uses guided local search, which can find a shorter route but always runs until `default_tsp_time_limit`. Only relevant when using the `"TSP"` Route Type.

### **`default_tsp_d_tol`**

Type: `double` Default: `1e-4`

:   Distance in meters under which a point counts as lying on a border when the route graph is built, for example a swath end on the edge of its cell. Also used to link the cells of a decomposed field. Only relevant when using the `"TSP"` Route Type or a decomposed field.

### **`default_path_continuity_type`**

Type: `string` Default: `"CONTINUOUS"`

:   Default continuity type when computing paths to connect routes together. Options `"DISCONTINUOUS"`, `"CONTINUOUS"`.

### **`default_path_type`**

Type: `string` Default: `"DUBIN"`

:   Default type when computing paths to connect routes together using curves. Options: `"DUBIN"`, `"REEDS_SHEPP"`.

### **`default_turn_point_distance`**

Type: `double` Default: `0.1`

:   Distance between points on the plan and route for sending back in paths (e.g. 0.1m). This impacts the density of the output turn paths and the overall nav paths. With Fields2Cover 2.1.1, the turns between neighboring swaths are always sampled every 0.1 m. Set it at startup: Fields2Cover caches planned turns without their sampling distance, so a change while the server runs can leave some turns at the old spacing. This is a known Fields2Cover issue and is on the list to fix.

### **`default_reduce_path`**

Type: `bool` Default: `false`

:   Whether to thin out the computed path by merging consecutive points of the same type and direction that are closer than `default_reduce_min_dist`. The swaths in the returned `nav_path` are still sampled every `default_turn_point_distance`, so this reduces the points in the turns. Only for `opennav_coverage`.

### **`default_reduce_min_dist`**

Type: `double` Default: `0.1`

:   Distance in meters under which consecutive path points are merged when `default_reduce_path` is `true`. Only for `opennav_coverage`.

### **`default_offset`**

Type: `double` Default: `0.5`

:   Offset to use for computing swaths from annotated rows. Only for `opennav_row_coverage`.

### **`order_ids`**

Type: `bool` Default: `true`

:   For `opennav_row_coverage`, whether to reorder the parsed rows in the order of their `id` s.

## Example

```yaml
coverage_server:
  ros__parameters:
    coordinates_in_cartesian_frame: true
    robot_width: 2.1
    operation_width: 2.5
    min_turning_radius: 0.4
    linear_curv_change: 2.0
    cruise_velocity: 0.8
    default_allow_overlap: true
    default_headland_width: 0.5
    default_path_continuity_type: "CONTINUOUS"
    default_path_type: "DUBIN"
    default_route_type: "BOUSTROPHEDON"
    default_swath_angle_type: "BRUTE_FORCE"
    default_swath_type: "LENGTH"
    default_turn_point_distance: 0.1
    default_generate_decomp: false
    default_decomp_type: "BOUSTROPHEDON"
    default_decomp_split_angle: 1.5708
    default_tsp_time_limit: 1
```
