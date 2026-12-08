# GoalDistCritic { #goal-dist-critic }

Scores a trajectory based on how close the trajectory gets the robot to the goal pose.

## Parameters

`<dwb plugin>`: DWB plugin name defined in the **`controller_plugin_ids`** parameter in [Controller Server][controller-server].

`<name>`: `GoalDistCritic` critic name defined in the **`<dwb plugin>.critics`** parameter defined in [DWB Controller][dwb-controller].

### **`<dwb plugin>.<name>.aggregation_type`**

Type: `string` Default: `"last"`

:   last, sum, or product combination methods.

### **`<dwb plugin>.<name>.obstacle_aware_propagation`**

Type: `bool` Default: `false`

:   Whether to measure the distance to the goal around the lethal obstacles instead of through them. When enabled, a breadth-first search (BFS) expands using 4 neighbors from the goal cell and it does not expand through lethal cells. So each cell scores the shortest distance to goal. Inscribed and unknown cells are not blocked. If the search cannot reach the robot's cell, the critic falls back to Manhattan distance which ignores the obstacles in scoring.

### **`<dwb plugin>.<name>.scale`**

Type: `double` Default: `1.0`

:   Weighed scale for critic.
