
# RouteChanged { #route-changed }

Checks if the route being followed has been replaced by a different one.
It compares the node and edge IDs of the new route (`route`) with those of the old route (`followed_route`).

Returns `SUCCESS` when the new route is not a suffix of the old route, and `FAILURE` otherwise.
An empty route means route tracking has ended, and also returns `FAILURE`.

{{ render_bt_node_ports(page.title) }}

## Example

{% set bt_hpp_file_path = nav2_bt_hpp_dir_path + "/condition/route_changed_condition.hpp" %}

{{ render_bt_node_example(bt_hpp_file_path) }}
