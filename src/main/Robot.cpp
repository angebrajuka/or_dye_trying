// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/DriverStation.h>
#include <frc/smartdashboard/SmartDashboard.h>

#include "dave/dave_robot.hpp"
#include "dave/auto_selector.hpp"
#include "dave/juice.hpp"

#include "config.hpp"
#include "constants.hpp"
#include "autos.hpp"
#include "stats_tracking.hpp"

#include "subsystems/swerve.hpp"
#include "subsystems/intake.hpp"
#include "subsystems/dye.hpp"
#include "subsystems/shooter.hpp"
#include "subsystems/vision.hpp"
#include "subsystems/leds.hpp"

#include "hub_timer.hpp"
#include "trench_assist.hpp"

#include "sim.hpp"

#include <iostream>

#define PRAC_BOT_SRL_NUMBER ""

static auto_selector selector{ trench_home_depot };
static schedulable *auto_routine = nullptr;

frc::PowerDistribution PDH{ 1, frc::PowerDistribution::ModuleType::kRev };

void robot_init() {
    bool is_comp_bot = frc::RobotController::GetSerialNumber() != PRAC_BOT_SRL_NUMBER || frc::RobotBase::IsSimulation();
    frc::SmartDashboard::PutBoolean( "health/is_comp", is_comp_bot );
    if( !is_comp_bot ) {
        cfg::prac_bot_configs();
    }

    swerve::init();
    intake::init();
    dye::init();
    shooter::init();
    leds::init();

    stats_tracking::stats_init();

    if( frc::RobotBase::IsSimulation() ) {
        sim_init();
    }
}


void tele_init() {
    hub_timer::tele_init();
}

void teleop_periodic() {

    if( auto_routine ) {
        if( oi::driver_any_input() ) {
            auto_routine->cancel();
        }
        auto_routine->process();
    }

    bool intake_button = oi::xbox_driver.GetRightTriggerAxis() > 0.5;
    bool vomit_button = oi::xbox_driver.GetRightBumperButton();
    bool enable_shooter_button = oi::xbox_driver.GetLeftTriggerAxis() > 0.5;
    bool disable_shooter_button = oi::xbox_driver.GetLeftBumperButton();
    bool intake_1114 = oi::xbox_driver.GetAButton();
    bool was_intake_1114 = oi::xbox_driver.GetAButtonReleased();


    if( enable_shooter_button ) {
        shooter::set_intention( shooter::intention::AUTO );
    } else if( disable_shooter_button ) {
        shooter::set_intention( shooter::intention::FORCE_STOW );
    }


    if( intake_button ) {
        intake::set_intention( intake::intention::SUCC );
    } else if( vomit_button ) {
        intake::set_intention( intake::intention::VOMIT );
    } else {
        intake::set_intention( intake::intention::IDLE );
    }

    do_trench_assist( intake_button || intake_1114 );

    swerve::intake_throttle = intake_1114;

    if( !is_trench_assisting() ) {

        if( intake_1114 ) {

            swerve::intake_1114();

        } else {

            if( was_intake_1114 ) {
                swerve::strafe_idle();
                swerve::turn_idle();
            }

            if( swerve::is_joystick_strafe() ) {
                swerve::strafe_tele();
            }

            if( std::abs( swerve::get_teleop_turn_input() ) > 0.001 ) {
                swerve::turn_tele();
            }

        }
    }
}

void tele_exit() {

}


void auton_init() {
    hub_timer::auton_init();

    auto auton = selector.get_selected();
    if( frc::RobotBase::IsSimulation() && auton.preferred_starting_pose.has_value() ) {
        swerve::reset_odometry( auton.preferred_starting_pose.value() );
        intake::hardstop_zero();
    }
    auto_routine = auton.to_schedule;
    if( auto_routine ) {
        auto_routine->schedule();
    }
}

void autonomous_periodic() {
    if( auto_routine ) {
        auto_routine->process();
    }
}

void auton_exit() {

}


void disabled_init() {
    swerve::strafe_idle();
    swerve::turn_idle();
}

void disabled_periodic() {
    selector.disabled_periodic();
    bool close_enough = true;
    if( selector.get_selected().preferred_starting_pose.has_value() ) {
        pose2d preferred = selector.get_selected().preferred_starting_pose.value();
        vec2 xy_diff = preferred.xy - swerve::get_vec2();
        units::degree_t heading_diff = wrap_angle( preferred.heading - swerve::get_heading() );
        close_enough = xy_diff.length() < 0.1 && units::math::abs( heading_diff ) < 5_deg;
    }
    frc::SmartDashboard::PutBoolean( "health/auto_lineup", close_enough );
}

void disabled_exit() {

}

void test_init() {
    swerve::disable();
}

void test_periodic() {}

void test_exit() {
    swerve::enable();
}

void robot_periodic() {
    hub_timer::periodic();
    juice::update( PDH );
    vision::read_inputs();
    swerve::read_inputs();
    shooter::read_inputs();
    intake::read_inputs();
    dye::read_inputs();

    if( frc::DriverStation::IsTeleopEnabled() ) {
        teleop_periodic();
    } else if( frc::DriverStation::IsAutonomousEnabled() ) {
        autonomous_periodic();
    } else if( frc::DriverStation::IsTestEnabled() ) {
        test_periodic();
    } else if( frc::DriverStation::IsDisabled() ) {
        disabled_periodic();
    }

    if( oi::xbox_driver.GetPOV() == 180 ) {
        swerve::swerve_hardware().ResetRotation( frc::Rotation2d{ (units::radian_t) blue_heading{ 0_rad } } );
    }

    swerve::handle_states();
    shooter::handle_states();
    intake::handle_states();
    dye::handle_states();

    swerve::set_outputs();
    shooter::set_outputs();
    intake::set_outputs();
    dye::set_outputs();
    leds::set_outputs();

    if( frc::RobotBase::IsSimulation() ) {
        sim_periodic();
    }

    swerve::update_dashboard();
    stats_tracking::stats_update();
}


#ifndef RUNNING_FRC_TESTS
int main() {
    return frc::StartRobot< dave_robot<k_control_dts> >();
}
#endif
