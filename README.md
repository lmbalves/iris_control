IRIS AUV NETTAG Acousitc and Vision control stack for use in Stonefish

To use this control pipeline first follow all instructions on https://github.com/lmbalves/iris_stonefish/blob/master/README.md

After you have everything running, clone this repo into the same ROS 2 (Lyrical) workspace and build with `colcon build`.

Run nodes with e.g. `ros2 run iris_control thrust_setpoints_pub` and `ros2 run iris_control acoustic_pilot`, or `ros2 launch iris_control iris_control.launch.py`.

Files/Nodes

 - tag_range_estimator - estimates the vehicle->tag vector in level NED from USBL ranges only (bearing is ignored), using IMU + DVL dead reckoning. Linear Least Squares init, then Huber-weighted damped Gauss Newton over a sliding window, with a converged latch (hysteresis at 2x threshold). While not converged it publishes a virtual tag at the start point so the pilot loiters in a circle while pings accumulate. The "tag below sensor" prior only applies until the ping window has first had enough vertical spread to resolve the tag depth; after that a depth-flat window holds the resolved depth with a weak prior (depth_hold_sigma), otherwise the vehicle dived below the tag while circling it. Optional tag_depth parameter removes the ambiguity when the tag depth is known. 
 - estimated_acoustic_pilot - same guidance and control law as acoustic_pilot, but consumes /iris/tag_rel  instead of the USBL, no internal dead reckoning, and holds still if tag_rel goes stale (tag_timeout).
 - acoustic_pilot.cpp - given the tag localization (heading estimation node TODO) will publish commands for speed and yaw through std_msgs::Twist following both a circular and a descendig path towards the tag and circle round the tag to a defined radius
 - thrust_setpoints_pub.cpp - subscribes std_msgs::Twist messages and publishes setpoints to the thrusters
 - plot_path.py - live plot of the path followed by the IRIS (XY track and depth) and, once tag_range_estimator has converged, of the estimated tag (vehicle position + /iris/tag_rel); `tag_true` adds the true tag as a reference. Keeps one sample per `sample_period` (0.1 s sim time) up to `max_points`, and writes `save_file` (robot_path_data.npz) every `save_period` s and on exit. Run with `ros2 run iris_control plot_path.py`.

The ROS 1 nodes (keyboard teleop `setpoints_mkII` / `setpoints_pub_iris2`, and `setpoints_visual_navigation`, which approaches lost fishing gear with a trained detector) are not ported. They live on the `ros1` branch, together with the catkin setup; unsupported.

TODO

 - A captain node that will cycle trough running modes, first it will circle util it finds the x,y realtive location the it will descend to understand z realtive location, heading estimation will then be able to publish a location, then it kicks the coarse approach and finaly it will use the visual navigation to detect and make the final approach to the net.
