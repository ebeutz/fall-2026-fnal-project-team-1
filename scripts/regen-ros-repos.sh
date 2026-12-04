#!/usr/bin/env bash
# Maintainers only: regenerate ros/jazzy-rust-core.repos (pinned ROS 2 sources) after a new
# Jazzy sync, or to add ROS packages. rosinstall_generator is a Python tool, so it runs in
# a throwaway container: nothing is installed on the host and the images stay Python-free.
#
#   scripts/regen-ros-repos.sh [extra ROS packages...]
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
PKGS="rcl rcl_action rcl_yaml_param_parser rcutils rmw rmw_implementation rmw_fastrtps_cpp
ros_environment rosidl_default_generators rosidl_default_runtime builtin_interfaces
rcl_interfaces action_msgs lifecycle_msgs unique_identifier_msgs statistics_msgs
rosgraph_msgs type_description_interfaces service_msgs std_msgs std_srvs sensor_msgs
geometry_msgs nav_msgs tf2_msgs diagnostic_msgs visualization_msgs ackermann_msgs
example_interfaces $*"
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"

$SUDO podman run --rm -v "$REPO/ros":/out:Z docker.io/rockylinux/rockylinux:10 bash -euc "
  dnf -q -y install python3-pip >/dev/null
  python3 -m venv /tmp/v && /tmp/v/bin/pip -q install rosinstall_generator pyyaml
  /tmp/v/bin/rosinstall_generator --rosdistro jazzy --deps --format repos $(echo $PKGS) > /tmp/all.repos
  /tmp/v/bin/python3 - <<'PY'
import yaml
src = yaml.safe_load(open('/tmp/all.repos'))['repositories']
drop_prefixes = ('rmw_connextdds/', 'iceoryx/', 'launch/', 'ament_lint/')
drop = {'cyclonedds', 'rmw_cyclonedds_cpp', 'uncrustify_vendor', 'google_benchmark_vendor',
        'performance_test_fixture', 'mimick_vendor', 'test_interface_files', 'rcl_interfaces/test_msgs',
        'osrf_testing_tools_cpp', 'osrf_pycommon', 'ament_cmake/ament_cmake_google_benchmark',
        'rmw_fastrtps/rmw_fastrtps_dynamic_cpp', 'rosidl_generator_py'}
keep = {k: v for k, v in src.items() if k not in drop and not k.startswith(drop_prefixes)}
old = open('/out/jazzy-rust-core.repos').read()
header = old[:old.index('repositories:')]
with open('/out/jazzy-rust-core.repos', 'w') as f:
    f.write(header)
    yaml.safe_dump({'repositories': keep}, f, sort_keys=True, default_flow_style=False)
print(len(src), '->', len(keep), 'repositories')
PY
"
