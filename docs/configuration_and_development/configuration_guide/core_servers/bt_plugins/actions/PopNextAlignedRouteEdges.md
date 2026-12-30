
# PopNextAlignedRouteEdges { #pop-next-aligned-route-edges }

Outputs the next edge, or sequence of aligned edges of the current route.
Consecutive edges are aligned when the heading change between them is at most `edge_alignment_threshold`. Set it to `0` to output one edge at a time.
The `heading` output is the heading of the first edge in `next_route_segment`.

If `current_pose` is farther than `node_tolerance` from the route's first node, the first `next_route_segment` starts with a straight edge from `current_pose` to that node.

The BT node keeps track of which edges it has already output, and resets when halted.
If it receives a route that has changed, it starts again from the first edge of the new route. If the new route is only a suffix of the old route, it continues from the same edge.
It returns `FAILURE` with `route_complete` set to `true` once all edges have been output.

{{ render_bt_node_ports(page.title) }}

## Example

{% set bt_hpp_file_path = nav2_bt_hpp_dir_path + "/action/pop_next_aligned_route_edges_action.hpp" %}

{{ render_bt_node_example(bt_hpp_file_path) }}
