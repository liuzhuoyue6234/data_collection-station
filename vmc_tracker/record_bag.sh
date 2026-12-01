ros2 bag record \
    --storage mcap \
    --storage-preset-profile zstd_small \
    -b 3000000000 \
    -o /home/guoen/WindowsShare/vmc_$(date +%Y%m%d_%H%M%S) \
    --topics \
    /slimevr/bone/Chest \
    /slimevr/bone/LeftHand \
    /slimevr/bone/LeftLowerArm \
    /slimevr/bone/LeftUpperArm \
    /slimevr/bone/RightHand \
    /slimevr/bone/RightLowerArm \
    /slimevr/bone/RightUpperArm \
    /slimevr/ik_target/Left \
    /slimevr/ik_target/Right \
    /slimevr/joint_states_raw \
    /slimevr/mocap_alarm \
    /slimevr/speed_alarm \
    /slimevr/teleop_cmd \
    /slimevr/teleop_enable \
    /slimevr/teleop_state

