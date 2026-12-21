# Enclosure Layer Parameters { #enclosure-layer-parameters }

This implements a costmap layer that sizes the master costmap to an operational area, instead of writing costs of its own. Given a polygon, it takes the axis-aligned bounding box of that polygon, pads it by `extent_padding`, and resizes the master costmap to the result. Filling the cells is left to the other layers in the `plugins` list, such as a [Static Layer][static-layer-parameters] carrying a map from SLAM or `map_server`.

The geofence may be given up front with the `geofence` parameter, or set and replaced at runtime over a service. The resize is applied with the master costmap's size locked, so once a geofence is in effect other layers can no longer resize the master.

!!! warning

    This layer can only size a non-rolling costmap. On a rolling costmap it logs a warning when it is loaded and rejects every geofence, so the layer has no effect.

`<enclosure layer>` is the corresponding plugin name selected for this type.

### **`<enclosure layer>.enabled`**

Type: `bool` Default: `true`

:   Whether it is enabled. When disabled, the layer leaves the master costmap's extent alone.

    Disabling the layer at runtime does not undo a resize that has already been applied; the master costmap keeps the extent of the last accepted geofence.

### **`<enclosure layer>.geofence`**

Type: `string` Default: `""`

:   The operational area, as a polygon: `"[[x0, y0], [x1, y1], [x2, y2], [x3, y3]]"`. At least three points are required.

    This string carries no frame, so the points are read in the costmap's `global_frame`. Leave it empty to start without a geofence and supply one later over the service, which does accept other frames.

### **`<enclosure layer>.extent_padding`**

Type: `double` Default: `0.0`

:   Padding in meters added to all four sides of the geofence's axis-aligned bounding box before the master costmap is resized.

    Must be zero or greater. A negative value is fatal when the layer is loaded, and is rejected if it arrives as a dynamic parameter update. Changing this value re-applies the geofence currently in effect.

### **`<enclosure layer>.max_extent_cells`**

Type: `int` Default: `16000000`

:   Upper bound on the number of cells, `cells_x * cells_y`, of the resulting master costmap. A geofence that would exceed it is rejected rather than applied.

    This guards against a large geofence combined with a fine resolution: resizing allocates the cell count twice, once for the master costmap and once for the combined one. Must be greater than zero, otherwise it is fatal when the layer is loaded and rejected as a dynamic parameter update.

### **`<enclosure layer>.transform_staleness_threshold`**

Type: `double` Default: `0.0`

:   Maximum allowed age, in seconds, of transforms retrieved using the latest available timestamp. Set to 0.0 to disable the age check.

    This applies when a geofence arriving over the service has to be transformed into the costmap's `global_frame`.

## Setting the Enclosure at Runtime

The layer advertises `nav2_msgs/srv/SetEnclosure` under its own name, so with a layer named `enclosure_layer` the service is `enclosure_layer/set_enclosure`:

```
geometry_msgs/PolygonStamped geofence
---
bool success
string message
```

Unlike the `geofence` parameter, the polygon sent here carries a frame in its header and may be given in any frame that can be transformed into the costmap's `global_frame`. An accepted geofence takes effect on the next costmap update cycle.

!!! note

    The service is created when the costmap node is activated and destroyed when it is deactivated, so it does not exist until the node reaches the ACTIVE state.

A request is rejected, with the reason returned in `message`, when the polygon has fewer than three points, the costmap is rolling, the resulting extent is smaller than a single cell, the resulting cell count exceeds `max_extent_cells`, or the polygon cannot be transformed into the costmap's `global_frame`.

The resize claims the master grid, so other layers cannot resize it while a geofence is in effect. If the size had already been claimed by another layer, this layer warns that the geofence may still be discarded later. If another layer does resize the master afterwards, the layer emits a warning that the geofence is no longer in effect.

## Use with the Static Layer

By default the [Static Layer][static-layer-parameters] resizes the master costmap to match each incoming map, which overrides the geofence. To combine the two, turn that behavior off:

```yaml
static_layer:
  plugin: "nav2_costmap_2d::StaticLayer"
  resize_master: false
```

The static layer then keeps its own grid and paints it into the master costmap by world coordinates, leaving the extent to this layer.

Setting `always_send_full_costmap` to `true` is also recommended: a geofence changes the *size* of the master costmap, and an incremental costmap update cannot express that.

## Example

```yaml
global_costmap:
  ros__parameters:
    update_frequency: 2.0
    publish_frequency: 2.0
    global_frame: map
    robot_base_frame: base_link
    rolling_window: false
    track_unknown_space: true
    always_send_full_costmap: true
    resolution: 0.05
    width: 20
    height: 20
    origin_x: -10.0
    origin_y: -10.0
    plugins: ["enclosure_layer", "static_layer"]
    enclosure_layer:
      plugin: "nav2_costmap_2d::EnclosureLayer"
      enabled: true
      extent_padding: 0.0
      max_extent_cells: 16000000
      geofence: "[[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]"
    static_layer:
      plugin: "nav2_costmap_2d::StaticLayer"
      map_subscribe_transient_local: true
      resize_master: false
```

Starting from a 20 m by 20 m costmap at 0.05 m per cell with its origin at (-10.0, -10.0), the geofence above sizes the master costmap to 200 by 200 cells with its origin at (-5.0, -5.0).
