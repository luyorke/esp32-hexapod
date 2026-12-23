#include "cpg_movement.h"

#include <cmath>

#include "config.h"

namespace hexapod {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kCpgAlpha = 10.0f;
constexpr float kCpgK = 1.5f;
constexpr float kCpgStepMaxSec = 0.005f;
constexpr float kTurnRadiusNormMm = 140.0f;

// PI attitude controller constants
constexpr float kImuKi       = 0.15f;  // integral gain (1/s) — gentle, ~3-5s to cancel slope
constexpr float kImuIMaxDeg  = 12.0f;  // anti-windup clamp (degrees equivalent)

constexpr float kStanceCoxaRad = 0.0f;
constexpr float kStanceFemurRad = 30.0f * kPi / 180.0f;
constexpr float kStanceTibiaRad = -15.0f * kPi / 180.0f;

struct LegMount {
    float x;
    float y;
    float yaw;
};

const LegMount kLegMounts[6] = {
    {25.0f,  58.0f,   45.0f * kPi / 180.0f},
    {34.7f,   0.0f,    0.0f * kPi / 180.0f},
    {25.0f, -58.0f,  -45.0f * kPi / 180.0f},
    {-25.0f,-58.0f, -135.0f * kPi / 180.0f},
    {-34.7f,  0.0f,  180.0f * kPi / 180.0f},
    {-25.0f, 58.0f,  135.0f * kPi / 180.0f},
};

Point3D footPosBody(int legIndex, float a0, float a1, float a2) {
    const auto& m = kLegMounts[legIndex];

    const float xFlat =
        config::kLegJoint1ToJoint2 +
        config::kLegJoint2ToJoint3 * std::cos(a1) +
        config::kLegJoint3ToTip * std::sin(a1 + a2);

    const float lx = config::kLegRootToJoint1 + std::cos(a0) * xFlat;
    const float ly = std::sin(a0) * xFlat;
    const float lz =
        config::kLegJoint2ToJoint3 * std::sin(a1) -
        config::kLegJoint3ToTip * std::cos(a1 + a2);

    return Point3D(
        m.x + std::cos(m.yaw) * lx - std::sin(m.yaw) * ly,
        m.y + std::sin(m.yaw) * lx + std::cos(m.yaw) * ly,
        lz
    );
}

void baseFeet(Point3D feet[6]) {
    for (int leg = 0; leg < 6; ++leg) {
        feet[leg] = footPosBody(leg, kStanceCoxaRad, kStanceFemurRad, kStanceTibiaRad);
    }
}

void stepVectorsForMode(MovementMode mode, float strideMm, float stepX[6], float stepY[6]) {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;

    switch (mode) {
    case MOVEMENT_FORWARD:
    case MOVEMENT_FORWARDFAST:
        vy = 1.0f;
        break;
    case MOVEMENT_BACKWARD:
        vy = -1.0f;
        break;
    case MOVEMENT_SHIFTLEFT:
        vx = -1.0f;
        break;
    case MOVEMENT_SHIFTRIGHT:
        vx = 1.0f;
        break;
    case MOVEMENT_TURNLEFT:
        wz = 1.0f;
        break;
    case MOVEMENT_TURNRIGHT:
        wz = -1.0f;
        break;
    default:
        break;
    }

    Point3D stance[6];
    baseFeet(stance);

    float maxNorm = 1.0f;
    for (int leg = 0; leg < 6; ++leg) {
        const float dx = vx - wz * (stance[leg].y_ / kTurnRadiusNormMm);
        const float dy = vy + wz * (stance[leg].x_ / kTurnRadiusNormMm);
        stepX[leg] = dx;
        stepY[leg] = dy;

        const float norm = std::sqrt(dx * dx + dy * dy);
        if (norm > maxNorm) {
            maxNorm = norm;
        }
    }

    for (int leg = 0; leg < 6; ++leg) {
        stepX[leg] = (stepX[leg] / maxNorm) * strideMm;
        stepY[leg] = (stepY[leg] / maxNorm) * strideMm;
    }
}

} // namespace

CpgMovement::CpgMovement(MovementMode mode)
    : mode_{mode}, speed_{config::defaultSpeed} {
    resetOscillatorState();
    setMode(mode);
    synthesizeFeet();
}

bool CpgMovement::handlesMode(MovementMode mode) {
    switch (mode) {
    case MOVEMENT_STANDBY:
    case MOVEMENT_FORWARD:
    case MOVEMENT_FORWARDFAST:
    case MOVEMENT_BACKWARD:
    case MOVEMENT_TURNLEFT:
    case MOVEMENT_TURNRIGHT:
    case MOVEMENT_SHIFTLEFT:
    case MOVEMENT_SHIFTRIGHT:
        return true;
    default:
        return false;
    }
}

void CpgMovement::setMode(MovementMode newMode) {
    if (mode_ != newMode) {
        resetOscillatorState();
        i_pitch_ = 0.0f;
        i_roll_  = 0.0f;
    }
    mode_ = newMode;
    synthesizeFeet();
}

const Locations& CpgMovement::next(int elapsedMs) {
    if (elapsedMs <= 0) {
        elapsedMs = config::movementInterval;
    }

    float remain = elapsedMs * 0.001f;
    while (remain > 1e-6f) {
        const float dt = (remain > kCpgStepMaxSec) ? kCpgStepMaxSec : remain;
        stepOscillators(dt);
        remain -= dt;
    }

    synthesizeFeet();
    return position_;
}

const Locations& CpgMovement::next(int elapsedMs, const ImuData& imu) {
    if (elapsedMs <= 0) {
        elapsedMs = config::movementInterval;
    }

    float remain = elapsedMs * 0.001f;
    while (remain > 1e-6f) {
        const float dt = (remain > kCpgStepMaxSec) ? kCpgStepMaxSec : remain;
        stepOscillators(dt, imu.yaw_rate_dps);
        remain -= dt;
    }

    synthesizeFeet(imu);
    return position_;
}

void CpgMovement::setSpeed(float speed) {
    speed_ = clampf(speed, config::minSpeed, config::maxSpeed);
}

float CpgMovement::getSpeed() const {
    return speed_;
}

float CpgMovement::getCycleDurationMs(MovementMode mode) const {
    const auto gait = gaitConfigForMode(mode);
    const float scaledFreq = gait.freqHz * (speed_ / config::defaultSpeed);
    if (scaledFreq <= 1e-6f) {
        return static_cast<float>(config::movementInterval);
    }
    return 1000.0f / scaledFreq;
}

void CpgMovement::resetOscillatorState() {
    constexpr float r0 = 0.01f;
    for (int i = 0; i < 6; ++i) {
        const float ph = (i % 2 == 0) ? 0.0f : kPi;
        oscX_[i] = r0 * std::cos(ph);
        oscY_[i] = r0 * std::sin(ph);
    }
}

void CpgMovement::stepOscillators(float dtSec) {
    const auto gait = gaitConfigForMode(mode_);
    const float mu = 0.04f;
    const float omega = 2.0f * kPi * gait.freqHz * (speed_ / config::defaultSpeed);

    float dx[6] = {0};
    float dy[6] = {0};

    for (int i = 0; i < 6; ++i) {
        const float xi = oscX_[i];
        const float yi = oscY_[i];
        const float r2 = xi * xi + yi * yi;

        float dxi = kCpgAlpha * (mu - r2) * xi - omega * yi;
        float dyi = kCpgAlpha * (mu - r2) * yi + omega * xi;

        for (int j = 0; j < 6; ++j) {
            if (i == j) {
                continue;
            }
            const float xj = oscX_[j];
            const float yj = oscY_[j];
            const float sign = ((i % 2) == (j % 2)) ? 1.0f : -1.0f;
            const float err = sign * (xj * yi - yj * xi);
            dxi += kCpgK * err * (-yi);
            dyi += kCpgK * err * xi;
        }

        dx[i] = dxi;
        dy[i] = dyi;
    }

    for (int i = 0; i < 6; ++i) {
        oscX_[i] += dtSec * dx[i];
        oscY_[i] += dtSec * dy[i];
    }
}

void CpgMovement::synthesizeFeet() {
    Point3D stance[6];
    baseFeet(stance);

    const auto gait = gaitConfigForMode(mode_);
    float stepX[6] = {0};
    float stepY[6] = {0};
    stepVectorsForMode(mode_, gait.strideMm * (speed_ / config::defaultSpeed), stepX, stepY);

    Point3D feet[6];
    for (int leg = 0; leg < 6; ++leg) {
        const float ph = phase01(oscX_[leg], oscY_[leg]);
        float progress = 0.0f;
        float liftUnit = 0.0f;
        bool isSwing = false;
        tripodStroke(ph, progress, liftUnit, isSwing);

        float x = stance[leg].x_;
        float y = stance[leg].y_;
        float z = stance[leg].z_;

        if (mode_ != MOVEMENT_STANDBY) {
            if (isSwing) {
                x += (-0.5f + progress) * stepX[leg];
                y += (-0.5f + progress) * stepY[leg];
                z += gait.liftMm * liftUnit;
            } else {
                x += (0.5f - progress) * stepX[leg];
                y += (0.5f - progress) * stepY[leg];
            }
        }

        feet[leg] = Point3D(x, y, z);
    }

    position_ = Locations(feet[0], feet[1], feet[2], feet[3], feet[4], feet[5]);
}

CpgMovement::GaitConfig CpgMovement::gaitConfigForMode(MovementMode mode) {
    switch (mode) {
    case MOVEMENT_FORWARDFAST:
        return {36.0f, 18.0f, 1.80f};
    case MOVEMENT_FORWARD:
    case MOVEMENT_BACKWARD:
        return {26.0f, 16.0f, 1.45f};
    case MOVEMENT_TURNLEFT:
    case MOVEMENT_TURNRIGHT:
        return {22.0f, 16.0f, 1.10f};
    case MOVEMENT_SHIFTLEFT:
    case MOVEMENT_SHIFTRIGHT:
        return {24.0f, 18.0f, 1.10f};
    case MOVEMENT_STANDBY:
    default:
        return {0.0f, 0.0f, 1.0f};
    }
}

float CpgMovement::clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

float CpgMovement::phase01(float x, float y) {
    float ph = std::atan2(y, x);
    if (ph < 0.0f) {
        ph += 2.0f * kPi;
    }
    return ph / (2.0f * kPi);
}

void CpgMovement::tripodStroke(float phase, float& stroke, float& lift, bool& isSwing) {
    if (phase < 0.5f) {
        stroke = phase / 0.5f;
        lift = std::sin(kPi * stroke);
        isSwing = true;
    } else {
        stroke = (phase - 0.5f) / 0.5f;
        lift = 0.0f;
        isSwing = false;
    }
}

// ---- IMU-aware CPG methods ----

void CpgMovement::stepOscillators(float dtSec, float yawRateDps) {
    // Base oscillator step
    const auto gait = gaitConfigForMode(mode_);
    const float mu = 0.04f;
    // Yaw damping: subtract a fraction of measured yaw rate from the CPG frequency
    const float omegaRaw = 2.0f * kPi * gait.freqHz * (speed_ / config::defaultSpeed);
    const float omega = omegaRaw - yawRateDps * imuYawDamping_ * kPi / 180.0f;

    float dx[6] = {0};
    float dy[6] = {0};

    for (int i = 0; i < 6; ++i) {
        const float xi = oscX_[i];
        const float yi = oscY_[i];
        const float r2 = xi * xi + yi * yi;

        float dxi = kCpgAlpha * (mu - r2) * xi - omega * yi;
        float dyi = kCpgAlpha * (mu - r2) * yi + omega * xi;

        for (int j = 0; j < 6; ++j) {
            if (i == j) continue;
            const float xj = oscX_[j];
            const float yj = oscY_[j];
            const float sign = ((i % 2) == (j % 2)) ? 1.0f : -1.0f;
            const float err = sign * (xj * yi - yj * xi);
            dxi += kCpgK * err * (-yi);
            dyi += kCpgK * err * xi;
        }

        dx[i] = dxi;
        dy[i] = dyi;
    }

    for (int i = 0; i < 6; ++i) {
        oscX_[i] += dtSec * dx[i];
        oscY_[i] += dtSec * dy[i];
    }
}

void CpgMovement::synthesizeFeet(const ImuData& imu) {
    Point3D stance[6];
    baseFeet(stance);

    const auto gait = gaitConfigForMode(mode_);
    float stepX[6] = {0};
    float stepY[6] = {0};
    stepVectorsForMode(mode_, gait.strideMm * (speed_ / config::defaultSpeed), stepX, stepY);

    Point3D feet[6];
    for (int leg = 0; leg < 6; ++leg) {
        const float ph = phase01(oscX_[leg], oscY_[leg]);
        float progress = 0.0f;
        float liftUnit = 0.0f;
        bool isSwing = false;
        tripodStroke(ph, progress, liftUnit, isSwing);

        float x = stance[leg].x_;
        float y = stance[leg].y_;
        float z = stance[leg].z_;

        if (mode_ != MOVEMENT_STANDBY) {
            if (isSwing) {
                x += (-0.5f + progress) * stepX[leg];
                y += (-0.5f + progress) * stepY[leg];
                z += gait.liftMm * liftUnit;
            } else {
                x += (0.5f - progress) * stepX[leg];
                y += (0.5f - progress) * stepY[leg];
            }
        }

        feet[leg] = Point3D(x, y, z);
    }

    // Apply IMU body attitude compensation (only during locomotion; in
    // standby the robot should hold a fixed stance without IMU feedback).
    if (mode_ != MOVEMENT_STANDBY || selfLeveling_) {
        applyImuCompensation(feet, imu);
    } else {
        // Prevent I-term windup while stationary
        i_pitch_ = 0.0f;
        i_roll_  = 0.0f;
    }

    position_ = Locations(feet[0], feet[1], feet[2], feet[3], feet[4], feet[5]);
}

void CpgMovement::applyImuCompensation(Point3D feet[6], const ImuData& imu) {
    // Safety: disable compensation if tilt exceeds safety threshold
    if (std::abs(imu.roll_deg) > config::kImuTiltSafetyDeg ||
        std::abs(imu.pitch_deg) > config::kImuTiltSafetyDeg) {
        i_pitch_ = 0.0f;
        i_roll_  = 0.0f;
        return;
    }

    // Deadband: ignore tilts below 1.5° to avoid 50Hz micro-adjustments on
    // flat ground. Without this, even IMU noise (±0.1°) causes all 18 servos
    // to twitch continuously, raising current draw and risking driver burnout.
    constexpr float kDeadbandDeg = 1.5f;
    if (std::abs(imu.roll_deg) < kDeadbandDeg &&
        std::abs(imu.pitch_deg) < kDeadbandDeg) {
        // Decay integral term — no need to compensate on level ground
        constexpr float kDecay = 0.95f;
        i_pitch_ *= kDecay;
        i_roll_  *= kDecay;
        return;
    }

    // === PI attitude controller ===
    // Control loop runs at ~50 Hz (movementInterval = 20 ms).
    // P provides instant response; I cancels steady-state error on slopes.
    constexpr float dt = 0.02f;

    const float p_pitch = imu.pitch_deg;
    const float p_roll  = imu.roll_deg;

    // Integrate error — anti-windup clamping
    i_pitch_ += p_pitch * dt * kImuKi;
    i_roll_  += p_roll  * dt * kImuKi;
    if      (i_pitch_ >  kImuIMaxDeg) i_pitch_ =  kImuIMaxDeg;
    else if (i_pitch_ < -kImuIMaxDeg) i_pitch_ = -kImuIMaxDeg;
    if      (i_roll_  >  kImuIMaxDeg) i_roll_  =  kImuIMaxDeg;
    else if (i_roll_  < -kImuIMaxDeg) i_roll_  = -kImuIMaxDeg;

    // PI output — effective tilt to compensate
    const float pitch_cmd = p_pitch + i_pitch_;
    const float roll_cmd  = p_roll  + i_roll_;

    // XY shift: global foot shift moves centre of pressure against tilt → shift feet in Y (fore/aft)
    // Roll  (left/right tilt) → shift feet in X (left/right)
    float footDY = clampf(pitch_cmd * imuPitchGain_, -config::kImuMaxCompMm, config::kImuMaxCompMm);
    float footDX = clampf(roll_cmd  * imuRollGain_,  -config::kImuMaxCompMm, config::kImuMaxCompMm);

    // Differential height: legs on the lower side extend, legs on the higher side retract
    float heightRoll  = clampf(roll_cmd  * imuHeightGain_, -config::kImuMaxCompMm, config::kImuMaxCompMm);
    float heightPitch = clampf(pitch_cmd * imuHeightGain_, -config::kImuMaxCompMm, config::kImuMaxCompMm);

    // Per-leg sign for differential height compensation.
    // Pitch: nose-up → front legs extend (more -Z), rear legs retract.  Sign by X.
    // Roll:  right-up → right legs extend (more -Z), left legs retract. Sign by Y.
    // Leg index:  0      1      2       3       4      5
    // Position:  fr-rt  fr-ct  fr-lt   rr-lt   rr-ct  rr-rt
    const float legPitchSign[6] = { 1.0f,  1.0f,  1.0f, -1.0f, -1.0f, -1.0f};
    const float legRollSign[6]  = { 1.0f,  1.0f, -1.0f, -1.0f, -1.0f,  1.0f};

    for (int leg = 0; leg < 6; ++leg) {
        feet[leg].x_ += footDX;
        feet[leg].y_ += footDY;
        // Lower the downhill legs (extend downward = more negative Z)
        feet[leg].z_ -= heightRoll  * legRollSign[leg];
        feet[leg].z_ -= heightPitch * legPitchSign[leg];
    }
}

void CpgMovement::setImuGains(float pitchGain, float rollGain, float heightGain, float yawDamping) {
    imuPitchGain_  = clampf(pitchGain,  0.0f, 2.0f);
    imuRollGain_   = clampf(rollGain,   0.0f, 2.0f);
    imuHeightGain_ = clampf(heightGain, 0.0f, 3.0f);
    imuYawDamping_ = clampf(yawDamping, 0.0f, 0.5f);
}

}
