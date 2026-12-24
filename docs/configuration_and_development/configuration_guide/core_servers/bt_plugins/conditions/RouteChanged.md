
# RouteChanged { #route-changed }

Checks if the route has changed since `followed_route` was taken from it, for example after a reroute by `ComputeAndTrackRoute`.

The node returns `SUCCESS` when `route` is not `followed_route` with some of its first edges removed.
It returns `FAILURE` when the route is unchanged or the robot has only progressed along it, and when `route` is empty, since `ComputeAndTrackRoute` outputs an empty route when route tracking has ended.

{{ render_bt_node_ports(page.title) }}

## Example

{% set bt_hpp_file_path = nav2_bt_hpp_dir_path + "/condition/route_changed_condition.hpp" %}

{{ render_bt_node_example(bt_hpp_file_path) }}
