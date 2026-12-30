# OpenArm Teleop

OpenArm supports 1:1 teleoperation from a leader arm to a follower arm in two control modes. See the [documentation](https://docs.openarm.dev/teleop/) for details.

This `teleop2.0` branch also adds two real-robot pose scripts. Both move the selected arm to a fixed hold pose, settle, then lock. Ctrl-C returns the arm to zero, then disables the motors. Press Ctrl-C again during the return to disable immediately.

| Script | What it does after lock |
| --- | --- |
| `script/launch_pose_lock.sh` | Locks the 6D end-effector pose. You can drag the redundant elbow axis; the gripper stays in place. |
| `script/launch_pose_recover.sh` | Holds the fixed pose with impedance. After you push the arm away, it returns to that pose. |

## Pose scripts

### What you need

- ROS 2 Humble
- `openarm_description` built and installed in `~/worktest/ros2_ws`
- This repository at `~/worktest/openarm_teleop`
- CAN interface already up. Right arm usually uses `can0`, left arm usually uses `can1`
- No other program occupying the same CAN bus, including gravity compensation, MoveIt, or teleop

The launch scripts currently assume those two local paths. If your checkout or ROS workspace is elsewhere, edit `WS_DIR` and `BIN_PATH` in the script first.

### Build

```bash
cd ~/worktest/openarm_teleop
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

Confirm `build/pose_hold` exists before launching.

### Usage

```bash
bash script/launch_pose_lock.sh [left_arm|right_arm] [can_if] [v10|v20]
bash script/launch_pose_recover.sh [left_arm|right_arm] [can_if] [v10|v20]
```

Defaults are `right_arm`, `can0`, and `v20`.

Right arm, OpenArm 2.0:

```bash
bash ~/worktest/openarm_teleop/script/launch_pose_lock.sh right_arm can0 v20
bash ~/worktest/openarm_teleop/script/launch_pose_recover.sh right_arm can0 v20
```

Left arm, OpenArm 2.0:

```bash
bash ~/worktest/openarm_teleop/script/launch_pose_lock.sh left_arm can1 v20
bash ~/worktest/openarm_teleop/script/launch_pose_recover.sh left_arm can1 v20
```

OpenArm 1.0 uses `v10` as the third argument.

### Run sequence

1. Clear the workspace around the arm.
2. Start one script only.
3. Wait until the arm reaches the hold pose and the terminal prints the locked position.
4. For `launch_pose_lock.sh`, check that the gripper stays still, then you may drag the redundant axis.
5. For `launch_pose_recover.sh`, you may push the arm; it should return toward the fixed pose.
6. Press Ctrl-C to return to zero and disable.

If the motors keep shaking, press Ctrl-C immediately.

Each run writes 1000 Hz logs under `~/worktest/openarm_pose_hold/logs/`. The newest file paths are in `latest.txt`.

## Related links

- 📚 Read the [documentation](https://docs.openarm.dev/teleop/)
- 💬 Join the community on [Discord](https://discord.gg/FsZaZ4z3We)
- 📬 Contact us through <openarm@enactic.ai>

## License

Licensed under the Apache License 2.0. See [LICENSE.txt](LICENSE.txt) for details.

Copyright 2025 Enactic, Inc.

## Code of Conduct

All participation in the OpenArm project is governed by our [Code of Conduct](CODE_OF_CONDUCT.md).
