
# RouteToPath { #route-to-path }

Creates a dense path along straight lines between the nodes of a route, with poses spaced by `path_density`.
Each pose faces along its line, and consecutive nodes at the same position are skipped.

{{ render_bt_node_ports(page.title) }}

## Example

{% set bt_hpp_file_path = nav2_bt_hpp_dir_path + "/action/route_to_path_action.hpp" %}

{{ render_bt_node_example(bt_hpp_file_path) }}
