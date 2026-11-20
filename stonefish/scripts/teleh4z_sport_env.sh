# Teleh4z sport profile candidate from /tmp/teleh4z_sport_round1/case_005.csv
# Goal: faster XY/yaw response for later gamepad control while keeping tilt below protection limit.

export SF_POS_X_KP=0.24
export SF_POS_X_KI=0.0
export SF_POS_X_KD=0.0
export SF_POS_Y_KP=0.24
export SF_POS_Y_KI=0.0
export SF_POS_Y_KD=0.0

export SF_XY_VEL_DAMPING_X=0.30
export SF_XY_VEL_DAMPING_Y=0.30
export SF_XY_TARGET_RATE=1.20
export SF_MAX_TILT_DEG=16.0
export SF_MAX_ATTITUDE_CMD=0.12
export SF_MIX_ROLL_GAIN=6.0
export SF_MIX_PITCH_GAIN=6.0
export SF_MIX_YAW_GAIN=14.0

export SF_ATTITUDE_DEADBAND_DEG=0.10
export SF_ATTITUDE_OUTPUT_FILTER=0.0
export SF_DES_ATTITUDE_FILTER=0.25
export SF_ROLL_D_LIMIT=-1.0
export SF_PITCH_D_LIMIT=-1.0
export SF_ATTITUDE_D_SOURCE=GYRO

export SF_YAW_KP=0.75
export SF_YAW_RATE_KP=1.45
export SF_YAW_RATE_KD=0.14
export SF_YAW_TARGET_RATE=0.75
export SF_MAX_YAW_RATE=0.75
export SF_MAX_YAW_CMD=0.06
export SF_YAW_TILT_GUARD_START_DEG=0.0
export SF_YAW_TILT_GUARD_END_DEG=0.0

# Keep altitude defaults unless a later sport-altitude round says otherwise.
export SF_ALT_KP=45.0
export SF_ALT_KI=0.0
export SF_ALT_KD=15.0
export SF_HOVER_SETPOINT=9.0
export SF_VERTICAL_DAMPING=14.0
export SF_VERTICAL_DAMPING_BAND=0.30
export SF_ALTITUDE_TARGET_RATE=1.2

# Example:
# source user/teleh4z_sport_env.sh
# build/Tests/Teleh4zGroundTest --headless --duration 12 --target-height 0.5 --control-mode FULL_POSITION
