#!/usr/bin/env bash
# NervROS chat inside the grove-g1 dev container. sg docker supplies the docker
# group this login session lacks; manage.sh exec then opens the container shell
# with ROS sourced (it allocates a TTY because this runs in a terminal).
exec sg docker -c '/home/pc/grove-g1/scripts/manage.sh exec bash -c '\''
export PATH=$HOME/.cargo/bin:$PATH
cd /root/workspace/src/nervros
export NERVROS_UDP_ONLY=1 NERVROS_EXTRA_IDL_PACKAGES="g1_msgs;canopy_msgs" ROS_DOMAIN_ID=1 CARGO_TARGET_DIR=$HOME/.cache/nervros/target
# cargo run may rebuild: r2r generates message types from the ament path, so the workspace
# install (g1_msgs, canopy_msgs, nervros_interfaces) must be on it before ros-env.sh runs.
source /root/workspace/install/setup.bash
source scripts/ros-env.sh
cargo run -p nervros-cli -- --profile /root/workspace/src/g1_bringup/config/nervros/nervros.toml chat
echo; echo "== nervros-cli exited; shell below =="
exec bash
'\'''
