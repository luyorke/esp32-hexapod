#pragma once

namespace hexapod { 

    namespace config {
        // all below definition use unit: mm
        const float kLegMountLeftRightX = 34.7;
        const float kLegMountOtherX = 25;
        const float kLegMountOtherY = 58;
        const float kLegRootToJoint1 = 19.4;
        const float kLegJoint1ToJoint2 = 32;
        const float kLegJoint2ToJoint3 = 43.8;
        const float kLegJoint3ToTip = 90.05;


        // timing setting. unit: ms
        const int movementInterval = 20;
        const int movementSwitchDuration = 150;

        // speed control. range: 0.25 - 1.0 (1.0 is fastest)
        const float defaultSpeed = 0.5;
        const float minSpeed = 0.25;
        const float maxSpeed = 1.0;

        // IMU closed-loop compensation gains (mm per degree of tilt)
        // Tune incrementally: start low, increase while observing stability
        const float kImuPitchGain  = 0.2f;  // pitch → foot Y offset (fore/aft leveling)
        const float kImuRollGain   = 0.2f;  // roll  → foot X offset (left/right leveling)
        const float kImuHeightGain = 0.5f;  // tilt  → differential Z offset (leg height)
        const float kImuMaxCompMm  = 30.0f; // clamp per-axis compensation

        // Yaw damping: gyro z rate feedback into CPG frequency
        const float kImuYawDamping  = 0.1f;   // (rad/s)/(deg/s) → oscillator freq modulation

        // Safety: disable IMU compensation when tilt exceeds this angle
        const float kImuTiltSafetyDeg = 45.0f;
    }

    // Speed level enumeration
    enum SpeedLevel {
        SPEED_SLOWEST = 0,   // 0.25x (极慢)
        SPEED_SLOW = 1,      // 0.33x (慢速)
        SPEED_MEDIUM = 2,    // 0.5x (中速, default)
        SPEED_FAST = 3       // 1.0x (快速)
    };

    // Speed level to multiplier mapping
    const float speedLevelMultipliers[] = {0.25, 0.33, 0.5, 1.0};

}