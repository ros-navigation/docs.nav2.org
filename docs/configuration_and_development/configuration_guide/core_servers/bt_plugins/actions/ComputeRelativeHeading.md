
# ComputeRelativeHeading { #compute-relative-heading }

Computes the shortest signed angle from the robot's current heading to a target heading.

{{ render_bt_node_ports(page.title) }}

## Example

{% set bt_hpp_file_path = nav2_bt_hpp_dir_path + "/action/compute_relative_heading_action.hpp" %}

{{ render_bt_node_example(bt_hpp_file_path) }}
