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

    // TRENCH ASSIST
    static bool assisting = false;
    vec2 alliance_adjusted_stick = oi::get_left_stick_driver();
    if( field::is_bot_red() ) {
        alliance_adjusted_stick *= -1;
    }
    if( alliance_adjusted_stick.length() > 0.001 && !intake_button ) {
        vec2 swerve_pos = swerve::get_vec2();
        vec2 swerve_pos_future = swerve::get_vec2() + swerve::get_field_speeds().xy_output * 0.3;
        bool flag = false;
        for( auto &base_assist : k_trench_assists ) {
            for( auto &assist : { base_assist, base_assist.mirrored_x(), base_assist.mirrored_y(), base_assist.mirrored_x().mirrored_y() } ) {
                if( assist.active_area.contains_line( swerve_pos, swerve_pos_future ) && alliance_adjusted_stick.hat().dot( assist.active_joystick_direction ) > 0.85 ) {
                    flag = true;
                    assisting = true;
                    vec2 assist_direction = vec2{ assist.active_joystick_direction.x, 0 }.hat();
                    swerve::snap_closest_90();
                    vec2 target = ( assist.active_area.start + assist.active_area.end ) / 2 + ( assist_direction * 100 ) - vec2{ 0.1100, swerve::heading_snap_target };
                    swerve::pid_line( target, assist_direction, swerve::pid_to_point_params{}, swerve::strafe_constraints{ .max_speed=alliance_adjusted_stick.length() * swerve::swerve_hardware().strafe_freespeed } );
                    break;
                }
            }
        }
        if( assisting && !flag ) {
            assisting = false;
            swerve::strafe_tele();
        }
    } else if( assisting ) {
        assisting = false;
        swerve::strafe_tele();
    }

    swerve::intake_throttle = intake_1114;

    if( !assisting ) {
        if( oi::get_left_stick_driver().length_squared() > 0.001 ) {
            swerve::strafe_tele();
        }

        if( intake_1114 && oi::get_left_stick_driver().length_squared() > 0.001 ) {
            auto target = alliance_adjusted_stick.theta();
            auto current = swerve::get_heading();
            double  abs_err = units::math::abs( wrap_angle( target - current ) ).value();
            swerve::snap_heading( target, swerve::heading_snap_params{ .desaturation_bias=0.15, .center_of_turning=vec2{ abs_err < PI/2.0 ? 1.67 : 0, 0 } }, swerve::turn_constraints{ .max_speed=180_deg_per_s, .max_accel=600_deg_per_s_sq } );
        } else if( std::abs( swerve::get_teleop_turn_input() ) > 0.001 ) {
            swerve::turn_tele();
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
