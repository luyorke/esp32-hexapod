#pragma once

#include "cpg_movement.h"
#include "movement.h"
#include "leg.h"
#include "calibration.h"
#include "config.h"
#include "robot.h"

namespace hexapod {

    class HexapodClass : public RobotBase {
    public:
        HexapodClass();

        // init

        void init(bool setting, bool isReset=false);

        // Movement API

        void processMovement(MovementMode mode, int elapsed = 0);

        // IMU data injection for closed-loop compensation
        void setImuData(const ImuData* imu) override;
        void setImuGains(float pitchGain, float rollGain, float heightGain, float yawDamping) override;
        void setSelfLeveling(bool enable) override;

        // Speed control API
        void setMovementSpeed(float speed);
        void setMovementSpeedLevel(SpeedLevel level);
        float getMovementSpeed() const;
        float getMovementCycleDurationMs(MovementMode mode) const override;
        void setLocomotionEngine(int engine) override;
        int getLocomotionEngine() const override;

        // Calibration API

        void calibrationSave(); // write to flash
        void calibrationGet(int legIndex, int partIndex, int& offset);  // read servo setting
        void calibrationSet(int legIndex, int partIndex, int offset);    // update servo setting
        void calibrationSet(CalibrationData&  calibrationData);
        void calibrationTest(int legIndex, int partIndex, float angle);             // test servo setting
        void calibrationTestAllLeg(float angle);
        void clearOffset();
        void forceResetAllLegTippos();

    private:
        void calibrationLoad(); // read from flash
        void beginLocomotionTransition();

    private:
        const char* calibrationFilePath = "/calibration.json";
        MovementMode mode_;
        bool useCpgLocomotion_;
        bool transitionActive_;
        int transitionElapsedMs_;
        int transitionDurationMs_;
        Locations transitionFrom_;
        CpgMovement cpgMovement_;
        Movement movement_;
        Leg legs_[6];
        const ImuData* currentImu_ = nullptr;
    };

    extern HexapodClass Hexapod;
}
