#!/bin/bash
# Container entrypoint. The ROS 2 environment is set statically through ENV in the
# Containerfile (colcon's setup.bash needs python3, which this image does not contain),
# so there is nothing to source here.
set -e

if [ "${1:-}" = "robocar-bringup" ]; then
    echo "ROS_DISTRO=${ROS_DISTRO} ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
    echo "Config: ${ROBOCAR_CONFIG:-/etc/robocar/robocar.toml}"
    robocar-ports list || true
    echo
fi

exec "$@"
