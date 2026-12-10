# ComputeCoveragePath { #compute-coverage-path }

Invokes the ComputeCoveragePath ROS 2 action server, which is implemented by the [opennav_coverage](https://github.com/open-navigation/opennav_coverage) server module.
The server address can be remapped using the `server_name` input port.
This server can take in both cartesian and GPS coordinates and is implemented using the `Fields2Cover` library.
See [Using the Coverage Server][using-coverage-server] for how the request fields behave.

## Input Ports

### **`generate_headland`**

Type: `bool` Default: `true`

:   Whether to remove the headland from the field before generating swaths.

### **`generate_decomp`**

Type: `bool` Default: `false`

:   Whether to decompose the field into cells before generating swaths.

### **`decomp_mode_type`**

Type: `string` Default: `"UNKNOWN"`

:   Decomposition method: `"NONE"`, `"TRAPEZOIDAL"` or `"BOUSTROPHEDON"`. If not set, the server's `default_decomp_type` is used.

### **`decomp_split_angle`**

Type: `double` Default: `0.0`

:   Direction of the decomposition's split lines in radians, where 0 is along the x axis. 0 uses the server's `default_decomp_split_angle`.

### **`generate_route`**

Type: `bool` Default: `true`

:   Whether to order the swaths into a route.

### **`generate_path`**

Type: `bool` Default: `true`

:   Whether to connect the ordered swaths with turns into a path. Requires `generate_route`.

### **`route_mode_type`**

Type: `string` Default: `"UNKNOWN"`

:   Route type: `"BOUSTROPHEDON"`, `"SNAKE"`, `"SPIRAL"`, `"CUSTOM"` or `"TSP"`. If not set, the server's `default_route_type` and its route parameters are used, and the `tsp_` ports are ignored. The spiral size and the custom order have no ports, so configure `"SPIRAL"` and `"CUSTOM"` through the server's defaults.

### **`tsp_redirect_swaths`**

Type: `bool` Default: `true`

:   Whether the TSP solver may drive a swath in either direction to shorten the connections. Only used when `route_mode_type` is `"TSP"`.

### **`tsp_time_limit`**

Type: `int` Default: `1`

:   Time limit of the TSP solver in seconds, for each cell of a decomposed field. Only used when `route_mode_type` is `"TSP"`.

### **`tsp_search_for_optimum`**

Type: `bool` Default: `false`

:   Whether the TSP solver uses guided local search, which can find a shorter route but always runs until the time limit. Only used when `route_mode_type` is `"TSP"`.

### **`tsp_d_tol`**

Type: `double` Default: `0.0001`

:   Distance in meters under which a point counts as lying on a border when the route graph is built, used by `"TSP"` and to link the cells of a decomposed field. Ignored when `route_mode_type` is not set.

### **`use_start_pose`**

Type: `bool` Default: `false`

:   Whether to start the route at `start_pose`. With `"TSP"` on a field that is not decomposed, the route also ends there.

### **`start_pose`**

Type: `geometry_msgs::msg::Point` Default: `N/A`

:   Start pose in the coordinates of the field, for example `"0.5;0.5;0.0"`. Only `x` and `y` are used.

### **`file_field`**

Type: `string` Default: `N/A`

:   Path to a GML file with the field. Used instead of `polygons` when set.

### **`file_field_id`**

Type: `int` Default: `0`

:   Ordered ID of the field to use in the GML file. Currently not used: the server reads the first field of the file.

### **`polygons`**

Type: `vector<geometry_msgs::msg::Polygon>` Default: `N/A`

:   The field as polygons when `file_field` is not set: the outer boundary first, then any voids. Every polygon repeats its first point at the end.

### **`polygons_frame_id`**

Type: `string` Default: `"map"`

:   Frame of `polygons`. For GPS fields, the coordinate system, for example `"EPSG:4326"`.

### **`server_name`**

Type: `string` Default: `N/A`

:   Action server name. If not specified, `compute_coverage_path` is used.

### **`server_timeout`**

Type: `chrono::milliseconds` Default: `N/A`

:   Action server timeout (ms). If not provided, uses the BT Navigator's `default_server_timeout` parameter value.

## Output Ports

### **`nav_path`**

Type: `nav_msgs::msg::Path` Default: `N/A`

:   The coverage plan as a path to follow directly. Takes in a blackboard variable, e.g. "{path}".

### **`coverage_path`**

Type: `opennav_coverage_msgs::msg::PathComponents` Default: `N/A`

:   The coverage plan as ordered swaths and the turns between them, for tasks that work differently on swaths and in turns.

### **`planning_time`**

Type: `builtin_interfaces::msg::Duration` Default: `N/A`

:   The time spent computing the coverage plan.

### **`error_code_id`**

Type: `uint16` Default: `N/A`

:   Compute coverage path error code. See the `ComputeCoveragePath` action message for the enumerated set of error codes.

### **`error_msg`**

Type: `string` Default: `N/A`

:   Error message when the action client times out or the goal is rejected or cannot be sent. Planning failures only set `error_code_id`, and the server log has the details.

## Example

```xml
<ComputeCoveragePath nav_path="{path}" polygons="{field_polygon}" polygons_frame_id="{polygon_frame_id}"
                     generate_decomp="true" decomp_mode_type="BOUSTROPHEDON" decomp_split_angle="1.5708"
                     route_mode_type="TSP" error_code_id="{compute_coverage_error_code}"/>
```

!!! note

    The blackboard IDs for the path, error code, and more may be adjusted, but need to match the corresponding parameters in the `CoverageNavigator` plugin to set on the blackboard for use from the action server.
