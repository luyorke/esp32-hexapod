#include <ArduinoJson.h>
#include <LittleFS.h>

#include "hexapod.h"
#include "servo.h"
#include "debug.h"
#include "robot.h"

namespace hexapod {

    namespace {
        constexpr int kLocomotionTransitionDurationMs = 150;

        Locations blendLocations(const Locations& a, const Locations& b, float t) {
            Point3D pts[6];
            for (int i = 0; i < 6; ++i) {
                const auto& pa = a.get(i);
                const auto& pb = b.get(i);
                pts[i] = Point3D(
                    pa.x_ * (1.0f - t) + pb.x_ * t,
                    pa.y_ * (1.0f - t) + pb.y_ * t,
                    pa.z_ * (1.0f - t) + pb.z_ * t
                );
            }
            return Locations(pts[0], pts[1], pts[2], pts[3], pts[4], pts[5]);
        }
    }

    HexapodClass Hexapod;

    RobotBase* Robot = &Hexapod;

    HexapodClass::HexapodClass(): 
        legs_{{0}, {1}, {2}, {3}, {4}, {5}}, 
        useCpgLocomotion_{true},
        transitionActive_{false},
        transitionElapsedMs_{0},
        transitionDurationMs_{kLocomotionTransitionDurationMs},
        cpgMovement_{MOVEMENT_STANDBY},
        movement_{MOVEMENT_STANDBY},
        mode_{MOVEMENT_STANDBY}
    {

    }

    void HexapodClass::init(bool setting, bool isReset) {
        Servo::init();

        calibrationLoad();

        if (isReset)
            forceResetAllLegTippos();

        // default to standby mode
        if (!setting)
            processMovement(MOVEMENT_STANDBY);

        LOG_INFO("Hexapod init done.");
    }

    void HexapodClass::processMovement(MovementMode mode, int elapsed) {
        if (mode_ != mode) {
            mode_ = mode;
            if (useCpgLocomotion_ && CpgMovement::handlesMode(mode_)) {
                cpgMovement_.setMode(mode_);
            } else {
                movement_.setMode(mode_);
            }
            beginLocomotionTransition();
        }

        // When IMU data appears or disappears (e.g. C6 reboot), the
        // compensation offset changes instantly.  Trigger a short blend
        // so all 18 servos don't jump at once — a sudden simultaneous
        // position step can cause a current spike large enough to brown
        // out or damage the servo driver board.
        const bool imuActive = (currentImu_ != nullptr);
        static bool prevImuActive = false;
        if (imuActive != prevImuActive) {
            prevImuActive = imuActive;
            if (!transitionActive_) {
                beginLocomotionTransition();
            }
        }

        const auto& rawLocation = (useCpgLocomotion_ && CpgMovement::handlesMode(mode_))
            ? (currentImu_ ? cpgMovement_.next(elapsed, *currentImu_) : cpgMovement_.next(elapsed))
            : movement_.next(elapsed);
        Locations blendedLocation = rawLocation;
        if (transitionActive_) {
            if (elapsed < 0) {
                elapsed = 0;
            }
            transitionElapsedMs_ += elapsed;
            float t = static_cast<float>(transitionElapsedMs_) / static_cast<float>(transitionDurationMs_);
            if (t >= 1.0f) {
                t = 1.0f;
                transitionActive_ = false;
            }
            blendedLocation = blendLocations(transitionFrom_, rawLocation, t);
        }
        for(int i=0;i<6;i++) {
            legs_[i].moveTip(blendedLocation.get(i));
        }
    }

    void HexapodClass::setImuData(const ImuData* imu) {
        currentImu_ = imu;
    }

    void HexapodClass::setImuGains(float pitchGain, float rollGain, float heightGain, float yawDamping) {
        cpgMovement_.setImuGains(pitchGain, rollGain, heightGain, yawDamping);
    }

    void HexapodClass::setSelfLeveling(bool enable) {
        cpgMovement_.setSelfLeveling(enable);
    }

    void HexapodClass::setMovementSpeed(float speed) {
        // 受限于舵机频率(50hz->20ms)，速度控制只能是离散的(1/n)
        cpgMovement_.setSpeed(speed);
        movement_.setSpeed(speed);
        char buffer[100]; 
        snprintf(buffer, sizeof(buffer), "运动速度已设置为: %.2f (范围: %.1f - %.1f)", 
                 speed, config::minSpeed, config::maxSpeed);
        LOG_INFO(buffer);
    }

    void HexapodClass::setMovementSpeedLevel(SpeedLevel level) {
        if (level < SPEED_SLOWEST || level > SPEED_FAST) {
            LOG_INFO("错误: 无效的速度档位");
            return;
        }
        
        float speed = speedLevelMultipliers[level];
        setMovementSpeed(speed);
        
        const char* levelNames[] = {"慢速", "中速", "快速", "最快"};
        char buffer[100];
        snprintf(buffer, sizeof(buffer), "速度档位已设置为: %s (%.2f)", levelNames[level], speed);
        LOG_INFO(buffer);
    }

    float HexapodClass::getMovementSpeed() const {
        return cpgMovement_.getSpeed();
    }

    float HexapodClass::getMovementCycleDurationMs(MovementMode mode) const {
        if (useCpgLocomotion_ && CpgMovement::handlesMode(mode)) {
            return cpgMovement_.getCycleDurationMs(mode);
        }

        float speed = movement_.getSpeed();
        if (speed < config::minSpeed) {
            speed = config::minSpeed;
        }
        const auto& table = getMovementTable(mode);
        return static_cast<float>(table.length) * (static_cast<float>(table.stepDuration) / speed);
    }

    void HexapodClass::setLocomotionEngine(int engine) {
        const bool useCpg = (engine != 0);
        if (useCpgLocomotion_ == useCpg) {
            return;
        }

        useCpgLocomotion_ = useCpg;

        // Discrete tables have no IMU compensation — disable self-leveling
        if (!useCpg) {
            cpgMovement_.setSelfLeveling(false);
        }

        if (CpgMovement::handlesMode(mode_)) {
            if (useCpgLocomotion_) {
                cpgMovement_.setMode(mode_);
            } else {
                movement_.setMode(mode_);
            }
            beginLocomotionTransition();
        }

        LOG_INFO(useCpgLocomotion_ ? "Locomotion engine: CPG" : "Locomotion engine: discrete table");
    }

    int HexapodClass::getLocomotionEngine() const {
        return useCpgLocomotion_ ? 1 : 0;
    }

    void HexapodClass::beginLocomotionTransition() {
        Point3D pts[6];
        for (int i = 0; i < 6; ++i) {
            pts[i] = legs_[i].getTipPosition();
        }
        transitionFrom_ = Locations(pts[0], pts[1], pts[2], pts[3], pts[4], pts[5]);
        transitionElapsedMs_ = 0;
        transitionActive_ = true;
    }

    void HexapodClass::calibrationSave() {
        // {"leg1": [0, 0, 0], ..., "leg6: [0, 0, 0]"}

        StaticJsonDocument<512> doc;

        for(int i=0;i<6;i++) {
            char leg[5];
            sprintf(leg, "leg%d", i);
            JsonArray legData = doc.createNestedArray(leg);
            for(int j=0; j<3; j++) {
                int offset;
                legs_[i].get(j)->getParameter(offset);
                
                Serial.println(offset);
                legData.add((short)offset);
            }
        }

        String output;
        serializeJson(doc, output);
        Serial.println(output);

        File file = LittleFS.open(calibrationFilePath, FILE_WRITE);
        if (!file) {
            Serial.println("Failed to open file for writing");
            return;
        }

        if (serializeJson(doc, file) == 0) {
            Serial.println("Failed to write to file");
        }

        file.close();
    }

    void HexapodClass::calibrationGet(int legIndex, int partIndex, int& offset) {
        legs_[legIndex].get(partIndex)->getParameter(offset);
    }

    void HexapodClass::calibrationSet(int legIndex, int partIndex, int offset) {
        char buffer[100]; 
        snprintf(buffer, sizeof(buffer), "腿部关节舵机校准: 腿部索引[%d] 关节索引[%d] 偏移量[%d]", legIndex, partIndex, offset);
        LOG_INFO(buffer);

        legs_[legIndex].get(partIndex)->setParameter(offset, false);
    }

    void HexapodClass::calibrationSet(CalibrationData&  calibrationData) {
        calibrationSet(calibrationData.legIndex, calibrationData.partIndex, calibrationData.offset);
    }

    void HexapodClass::calibrationTest(int legIndex, int partIndex, float angle) {
        legs_[legIndex].get(partIndex)->setAngle(angle);
    }

    void HexapodClass::calibrationTestAllLeg(float angle) {
        for(int i=0; i<6; i++) {
            for(int j=0; j<3; j++) {
                calibrationTest(i, j, angle);
            }
        }
    }

    void HexapodClass::calibrationLoad() {
        File file = LittleFS.open(calibrationFilePath, FILE_READ);
        if (!file) {
            Serial.println("[Warn] Failed to open file for reading. Skipping calibration parameters loading!!!");
            return;
        }

        StaticJsonDocument<512> doc;
        DeserializationError error = deserializeJson(doc, file);
        if (error) {
            Serial.print("Failed to read file, using default configuration: ");
            Serial.println(error.c_str());
            return;
        }
        LOG_INFO("Read Servo Motors Calibration Data:");
        serializeJson(doc, Serial);
        Serial.println();

        for (int i = 0; i < 6; i++) {
            char leg[5];
            sprintf(leg, "leg%d", i);
            JsonArray legData = doc[leg];
            for (int j = 0; j < 3; j++) {
                int param = legData[j];
                // 上电加载校准参数时不要立刻输出 PWM（否则会先打一帧 angle_=0 的位置，造成关节"抽搐一下"）。
                // 等后续 standby/动作下发时再统一 setAngle。
                legs_[i].get(j)->setParameter(param, false);
            }
        }

        file.close();
    }

    void HexapodClass::clearOffset() {
        for(int i=0; i<6; i++) {
            for(int j=0; j<3; j++) {
                legs_[i].get(j)->setParameter(0, true);
            }
        }
    }

    void HexapodClass::forceResetAllLegTippos() {
        for(int i=0; i<6; i++) {
            for(int j=0; j<3; j++) {
                legs_[i].forceResetTipPosition();
            }
        }
    }

}
