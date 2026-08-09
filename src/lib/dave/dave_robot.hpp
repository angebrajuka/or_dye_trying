
/*
 * DO NOT split this into header + source file, this is some compiler trickery happening here
 * idk why they couldnt just give me weak defines of functions. so sad.
 * also, #pragma once isn't necessary, if this is included more than once there'll be problems regardless
 */


#include <frc/TimedRobot.h>
#include "dave/units_common.hpp"

void robot_init();
void robot_periodic();

void tele_init();
void tele_exit();

void auton_init();
void auton_exit();

void disabled_init();
void disabled_exit();

void test_init();
void test_exit();


template<double control_dts>
class dave_robot : public frc::TimedRobot {

public:
    dave_robot() : frc::TimedRobot{ units::second_t{control_dts} } {
        robot_init();
    }

    void RobotPeriodic() final override {
        robot_periodic();
    }

    void AutonomousInit() final override {
        auton_init();
    }
    void AutonomousExit() final override  {
        auton_exit();
    }

    void TeleopInit() final override {
        tele_init();
    }
    void TeleopExit() final override {
        tele_exit();
    }

    void DisabledInit() final override {
        disabled_init();
    }
    void DisabledExit() final override {
        disabled_exit();
    }

    void TestInit() final override {
        test_init();
    }
    void TestExit() final override {
        test_exit();
    }

    void SimulationInit() final override {}
    void SimulationPeriodic() final override {}
};
