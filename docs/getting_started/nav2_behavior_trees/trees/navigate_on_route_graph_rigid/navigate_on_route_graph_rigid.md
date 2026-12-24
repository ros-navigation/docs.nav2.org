# Navigate on Route Graph Rigidly { #navigate-on-route-graph-rigid }

This behavior tree follows a route through a navigation graph one edge at a time.
At each node the robot stops and turns in place to face the next edge, then drives that edge as a straight line to the next node.

<figure markdown="span">
  ![](assets/navigate_on_route_graph_rigid.png)
</figure>

`ComputeAndTrackRoute` runs in parallel with the driving.
It computes the route to the goal, tracks the robot's progress along it, and computes a new route when an edge of the current route is closed.

For each step, `PopNextAlignedRouteEdges` takes the next edges of the route and the heading of the first one.
Consecutive edges whose heading changes by at most `edge_alignment_threshold` are driven together without stopping at the nodes between them.
`RouteToPath` turns these edges into a dense straight-line path.
`ComputeRelativeHeading` and `Spin` turn the robot in place to face the edge, and `FollowPath` then drives the path.
If the robot does not start on the route's first node, the first step drives a straight line to it, without planning around obstacles.

If turning or driving fails, for example because an obstacle is blocking the edge, the robot waits 2 seconds and tries again, up to 10 times before navigation fails.
`RouteChanged` stops the current path as soon as `ComputeAndTrackRoute` reroutes, and the robot continues from the start of the new route.
Navigation succeeds once all the edges of the route have been driven.

```xml
<root BTCPP_format="4" main_tree_to_execute="NavigateOnRouteGraphRigid">
  <BehaviorTree ID="NavigateOnRouteGraphRigid">
    <Parallel success_count="2" failure_count="1" name="TrackRouteWhileDrivingEdges">
      <ComputeAndTrackRoute goal="{goal}" use_poses="true"
                            route="{route}" path="{route_path}" rerouted="{rerouted}"
                            last_node_id="{last_node_id}" next_node_id="{next_node_id}"
                            current_edge_id="{current_edge_id}"
                            error_code_id="{route_error_code}" error_msg="{route_error_msg}"/>
      <Fallback name="DriveEdgesUntilRouteComplete">
        <KeepRunningUntilFailure>
          <Sequence name="DriveOneEdge">
            <GetCurrentPose current_pose="{current_pose}"/>
            <PopNextAlignedRouteEdges route="{route}" current_pose="{current_pose}"
                                      edge_alignment_threshold="0.1"
                                      next_route_segment="{next_route_segment}"
                                      heading="{edge_heading}" route_complete="{route_complete}"
                                      followed_route="{followed_route}"/>
            <RouteToPath route="{next_route_segment}" path_density="0.05" path="{edge_path}"/>
            <!-- On a reroute, stop driving the old route's path and pop from the new one -->
            <ReactiveFallback name="StopOnReroute">
              <RouteChanged route="{route}" followed_route="{followed_route}"/>
              <Sequence name="DriveRigidEdge">
                <RecoveryNode number_of_retries="10" name="TurnToEdgeOrWait">
                  <Sequence name="TurnToEdge">
                    <GetCurrentPose current_pose="{current_pose}"/>
                    <ComputeRelativeHeading current_pose="{current_pose}"
                                            target_heading="{edge_heading}"
                                            spin_dist="{spin_dist}"/>
                    <Spin spin_dist="{spin_dist}" is_recovery="false" time_allowance="15.0"
                          error_code_id="{spin_error_code}" error_msg="{spin_error_msg}"/>
                  </Sequence>
                  <Wait wait_duration="2.0" error_code_id="{wait_error_code}"
                        error_msg="{wait_error_msg}"/>
                </RecoveryNode>
                <RecoveryNode number_of_retries="10" name="FollowEdgeOrWait">
                  <Sequence name="FollowRemainingEdge">
                    <TruncatePathLocal input_path="{edge_path}"
                                       output_path="{edge_path_remaining}"
                                       distance_forward="-1.0" distance_backward="0.0"/>
                    <FollowPath path="{edge_path_remaining}" controller_id="FollowPath"
                                goal_checker_id="general_goal_checker"
                                progress_checker_id="progress_checker"
                                error_code_id="{follow_path_error_code}"
                                error_msg="{follow_path_error_msg}"/>
                  </Sequence>
                  <Wait wait_duration="2.0" error_code_id="{wait_error_code}"
                        error_msg="{wait_error_msg}"/>
                </RecoveryNode>
              </Sequence>
            </ReactiveFallback>
          </Sequence>
        </KeepRunningUntilFailure>
        <ScriptCondition code="route_complete"/>
      </Fallback>

    </Parallel>
  </BehaviorTree>
</root>
```

The GIF below shows this behavior tree in simulation.
While the robot drives, an edge of the route ahead of it is closed.
`ComputeAndTrackRoute` computes a new route around the closed edge, and the robot follows it along the next lane.

<figure markdown="span">
  ![](assets/navigate_on_route_graph_rigid_reroute.gif)
</figure>
