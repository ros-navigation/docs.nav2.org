# CompositeProgressChecker { #composite-progress-checker }

Runs several progress checker plugins at once: the robot is making progress only if every nested progress checker reports progress.

Each nested progress checker is loaded by name and has its own parameters. This allows, for instance, a short-term check, which catches a robot that stopped moving, to be paired with a long-term check (a larger distance over a longer time), which catches a robot that keeps moving without going anywhere, such as small back-and-forth moves that satisfy a short-term check forever.

Every nested progress checker is checked at each iteration. When one of them reports no progress, a warning names it.

## Parameters

`<nav2_controller plugin>`: nav2_controller plugin name defined in the **`progress_checker_plugins`** parameter in [Controller Server][controller-server].

### **`<nav2_controller plugin>.progress_checker_plugins`**

Type: `vector<string>` Default: `[]`

:   Mapped names of the nested progress checker plugins. At least one is required: the plugin fails to initialize if the list is empty.

    Note
    :   Each nested namespace needs to have a `plugin` parameter defining the type of progress checker to be loaded in the namespace. The plugin fails to initialize if a type is missing or unknown.

### **`<nav2_controller plugin>.<nested progress checker>.plugin`**

Type: `string` Default: N/A

:   Type of the nested progress checker, such as `nav2_controller::SimpleProgressChecker` or `nav2_controller::PoseProgressChecker`. The parameters of the nested progress checker are set in the same namespace, `<nav2_controller plugin>.<nested progress checker>`.

    Note
    :   A nested progress checker keeps its own default values. Set its parameters explicitly, in particular for a long-term check.

## Example

```yaml
controller_server:
  ros__parameters:
    progress_checker_plugins: ["progress_checker"]
    progress_checker:
      plugin: "nav2_controller::CompositeProgressChecker"
      progress_checker_plugins: ["short_term", "long_term"]
      short_term:
        plugin: "nav2_controller::PoseProgressChecker"
        required_movement_radius: 0.1
        required_movement_angle: 0.5
        movement_time_allowance: 15.0
      long_term:
        plugin: "nav2_controller::SimpleProgressChecker"
        required_movement_radius: 2.0
        movement_time_allowance: 120.0
```
