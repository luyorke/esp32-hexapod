#pragma once

#include "base.h"
#include "movement.h"
#include "imu_types.h"

namespace hexapod {

class CpgMovement {
public:
    explicit CpgMovement(MovementMode mode);

    void setMode(MovementMode newMode);

    // Standard tick (no IMU compensation)
    const Locations& next(int elapsedMs);

    // Tick with IMU closed-loop compensation
    const Locations& next(int elapsedMs, const ImuData& imu);

    void setSpeed(float speed);
    float getSpeed() const;
    float getCycleDurationMs(MovementMode mode) const;

    // Runtime IMU gain tuning
    void setImuGains(float pitchGain, float rollGain, float heightGain, float yawDamping);

    void setSelfLeveling(bool enable) { selfLeveling_ = enable; }

    static bool handlesMode(MovementMode mode);

private:
    struct GaitConfig {
        float strideMm;
        float liftMm;
        float freqHz;
    };

    void resetOscillatorState();
    void stepOscillators(float dtSec);
    void synthesizeFeet();
    void stepOscillators(float dtSec, float yawRateDps);
    void synthesizeFeet(const ImuData& imu);
    void applyImuCompensation(Point3D feet[6], const ImuData& imu);

    static GaitConfig gaitConfigForMode(MovementMode mode);
    static float clampf(float v, float lo, float hi);
    static float phase01(float x, float y);
    static void tripodStroke(float phase, float& stroke, float& lift, bool& isSwing);

private:
    MovementMode mode_;
    Locations position_;
    float speed_;
    float oscX_[6];
    float oscY_[6];

    // IMU compensation gains (configurable at runtime)
    float imuPitchGain_  = 0.2f;
    float imuRollGain_   = 0.2f;
    float imuHeightGain_ = 0.5f;
    float imuYawDamping_ = 0.1f;

    // Integral terms for PI attitude control (eliminate steady-state error)
    float i_pitch_ = 0.0f;
    float i_roll_  = 0.0f;

    // Self-leveling demo mode: enables IMU compensation in STANDBY
    bool selfLeveling_ = false;
};

}
