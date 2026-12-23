# Nav2 / SLAM team
Use the TurtleBot4 team's verified Jazzy SLAM, localization, Nav2 launch/config; copy them here.
No invented stock nav2.yaml is delivered. Nav2 final output must be remapped to system.yaml topics.nav_cmd,
not the Create3 hardware topic. Verify actual Twist/TwistStamped with ros2 topic info -v.
The wrapper is intentionally not called by live bringup. Validate TF and map before enabling motion.
