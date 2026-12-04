# Custom interfaces

Every package in this directory is compiled into `/opt/ros/jazzy` while the image is built
(the `ros-build` stage). Jazzy's `rosidl_core_generators` includes `rosidl_generator_rs`, so a
Rust crate is generated for each package under `/opt/ros/jazzy/share/<pkg>/rust`, and Rust
nodes use it with no extra setup:

```rust
use ros_env::robocar_interfaces::msg::VescState;
```

This is the only place Python runs: the ROS interface generators are Python, and they run once,
at image build time. The `dev` and `runtime` images contain no Python interpreter.

To add a package: create `interfaces/<name>/` (standard `ament_cmake` +
`rosidl_generate_interfaces`), then rebuild the image.
