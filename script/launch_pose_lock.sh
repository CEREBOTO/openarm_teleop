#!/bin/bash
# Launch the end-effector pose lock: MIT pose stiffness, gravity, filtered nullspace damping.
# Recover-to-pose stays on launch_pose_recover.sh.
# Usage: launch_pose_lock.sh [left_arm|right_arm] [can_if] [v10|v20]
set -eo pipefail

ARM_SIDE=${1:-right_arm}
CAN_IF=${2:-can0}
ARM_TYPE=${3:-v20}
TMPDIR="/tmp/openarm_pose_lock_urdf"
WS_DIR=~/worktest/ros2_ws
DESC_PREFIX="$WS_DIR/install/openarm_description/share/openarm_description"
BIN_PATH=~/worktest/openarm_teleop/build/pose_hold

if [[ "$ARM_SIDE" != "right_arm" && "$ARM_SIDE" != "left_arm" ]]; then
    echo "Usage: $0 [left_arm|right_arm] [can_if] [v10|v20]" >&2
    exit 1
fi

case "$ARM_TYPE" in
v10 | v1 | v1.0 | openarm_v1.0 | v1_1 | v1.1)
    XACRO_PATH="$DESC_PREFIX/assets/robot/openarm_v1.0/urdf/openarm_v10.urdf.xacro"
    if [[ "$ARM_SIDE" == "left_arm" ]]; then
        TIP_LINK="openarm_left_hand_tcp"
        HOLD_Q=(0.1057 -0.2371 -0.1387 1.8163 -0.2643 -0.0734 0.1661)
    else
        TIP_LINK="openarm_right_hand_tcp"
        HOLD_Q=(-0.1057 0.2371 0.1387 1.8163 0.2643 0.0734 -0.1661)
    fi
    URDF_NAME="v10_bimanual.urdf"
    ;;
v20 | v2 | v2.0 | openarm_v2.0 | openarm)
    XACRO_PATH="$DESC_PREFIX/assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro"
    if [[ "$ARM_SIDE" == "left_arm" ]]; then
        TIP_LINK="openarm_left_ee_base_link"
        HOLD_Q=(-0.523599 -0.523599 0.000000 1.151917 -0.453466 -0.152308 -0.207230)
    else
        TIP_LINK="openarm_right_ee_base_link"
        HOLD_Q=(0.523599 0.523599 0.000000 1.151917 0.453466 0.152308 0.207230)
    fi
    URDF_NAME="v20_bimanual.urdf"
    ;;
*)
    echo "Unknown arm type: $ARM_TYPE" >&2
    exit 1
    ;;
esac

if [ ! -f "$XACRO_PATH" ]; then
    echo "[ERROR] Could not find xacro at: $XACRO_PATH" >&2
    exit 1
fi
if [ ! -f "$BIN_PATH" ]; then
    echo "[ERROR] Compiled binary not found at: $BIN_PATH" >&2
    exit 1
fi

# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
# shellcheck source=/dev/null
source "$WS_DIR/install/setup.bash"
mkdir -p "$TMPDIR"
URDF_OUT="$TMPDIR/$URDF_NAME"
xacro "$XACRO_PATH" robot_preset:=default_bimanual -o "$URDF_OUT"
"$BIN_PATH" "$ARM_SIDE" "$CAN_IF" "$URDF_OUT" "$TIP_LINK" "${HOLD_Q[@]}" doc
status=$?
rm -rf "$TMPDIR"
exit "$status"
