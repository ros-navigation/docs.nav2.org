
# PopNextAlignedRouteEdges { #pop-next-aligned-route-edges }

Outputs the edges of a route one group at a time, for following a route edge by edge.
Consecutive edges whose heading changes by at most `edge_alignment_threshold` are output together, so the robot can drive through their nodes without stopping. Set `edge_alignment_threshold` to `0` to output one edge at a time.
The `heading` output is the heading of the first edge of the group, which can be used to turn the robot to face it before driving.

If the robot is farther than `node_tolerance` from the route's first node, the first group starts with a straight segment from the robot to that node.

The node keeps track of which edges it has already output, and resets when halted.
It returns `FAILURE` with `route_complete` set to `true` once all edges have been output.

{{ render_bt_node_ports(page.title) }}

## Example

{% set bt_hpp_file_path = nav2_bt_hpp_dir_path + "/action/pop_next_aligned_route_edges_action.hpp" %}

{{ render_bt_node_example(bt_hpp_file_path) }}
