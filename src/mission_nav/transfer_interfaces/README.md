# transfer_interfaces (copy)

The `msg/` files are byte-for-byte copies of DEEP Robotics' `Lite3_ROS`
`src/transfer_interfaces/msg/` (branch `ros2-foxy`, commit
`5c8a1f8ec5e5fdb19c7d1cfbebb274ef259a5bcb`), MIT licence (`LICENSE`).
`CMakeLists.txt` and `package.xml` are minimal rewrites with the same package
name.

The robot's `transfer` bridge subscribes to `/simple_cmd`
(`MotionSimpleCMD`) and `/complex_cmd` (`MotionComplexCMD`). The package name
and fields must stay identical to the robot's so the message types match.
Before relying on it on the robot, compare with
`ros2 interface show transfer_interfaces/msg/MotionSimpleCMD` there.

Why it is here: `docs/mission_nav/plans/PLAN_P2_MISSION_NAV.md`, P2-D11.
