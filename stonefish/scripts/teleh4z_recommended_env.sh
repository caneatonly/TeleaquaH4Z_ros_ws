# 推荐 Teleh4z 参数片段（case 2）
export SF_POS_X_KP=0.20
export SF_POS_Y_KP=0.20
export SF_XY_VEL_DAMPING_X=0.22
export SF_XY_VEL_DAMPING_Y=0.22
export SF_XY_TARGET_RATE=0.65
export SF_MAX_TILT_DEG=10.0
# 备用：高度环保持默认，若需覆盖也可加入下列行
# export SF_ALT_KP=45.0
# export SF_ALT_KD=15.0
# 使用示例： source user/teleh4z_recommended_env.sh && build/Tests/Teleh4zGroundTest --headless --duration 18.0 --target-height 0.5 --target-x 1.24 --target-y -0.36 --control-mode FULL_POSITION
