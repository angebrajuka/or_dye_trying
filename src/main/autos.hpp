#pragma once

#include "dave/schedulable.hpp"
#include "dave/timed_fsm_auton.hpp"
#include "subsystems/swerve.hpp"
#include "subsystems/shooter.hpp"
#include "subsystems/intake.hpp"
#include "dave/auto_selector.hpp"
#include "dave/field.hpp"

struct : public timed_fsm_auton {
    std::optional<red_pose2d> preferred_starting_pose() override {
        return red_pose2d{ vec2{ 12.237, 0.536 }, 90_deg };
    }

    std::string dashboard_name() override {
        return "trench_home_depot";
    }

    const units::meters_per_second_t cross_bump_speed = 2_mps;
    const units::meters_per_second_t intake_sweep_speed = 2.5_mps;
    const swerve::strafe_constraints shooting_constraints{ .max_speed=0.67_mps, .max_accel=5.0_mps_sq };

    void handle_state( int state ) override {
        switch( state ) {

// FIRST SWEEP
// FIRST SWEEP
// FIRST SWEEP

            // EXIT TRENCH
            case 0: {
                swerve::pid_to_point( blue_vec2{6.167, 7.5}, swerve::pid_to_point_params{}, swerve::strafe_constraints{} );
                swerve::snap_heading( blue_heading{ -90_deg } );
                shooter::set_intention( shooter::intention::FORCE_STOW );
                if( has_state_passed( 250_ms ) ) {
                    intake::set_intention( intake::intention::SUCC );
                } else {
                    intake::set_intention( intake::intention::FORCE_STOW );
                }
                if( swerve::is_at_point( 12_in ) ) {
                    shooter::set_intention( shooter::intention::AUTO );
                    increment_state();
                }
            } break;

            // TOWARDS CENTER
            case 1: {
                swerve::pid_to_point( blue_vec2{8.11, 6.84}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{} );
                swerve::snap_heading( blue_heading{ -90_deg } );
                if( swerve::is_at_point( 24_in ) ) {
                    increment_state();
                }
            } break;

            // BEAUTIFUL ARC
            case 2: {
                auto arc_center = blue_vec2{4.2, 6.84};
                swerve::pid_arc( blue_vec2{7.37, 4.79}, arc_center, swerve::pid_to_point_params{}, swerve::strafe_constraints{ .max_speed=intake_sweep_speed } );
                swerve::snap_towards( arc_center, 90_deg );
                if( swerve::is_at_point( 6.7_in ) ) {
                    increment_state();
                }
            } break;

            // TOWARDS BUMP
            case 3: {
                swerve::pid_to_point( blue_vec2{5.83, 5.54}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{ .max_speed=intake_sweep_speed } );
                swerve::snap_heading( blue_heading{ 180_deg } );
                if( swerve::is_at_point( 12_in ) ) {
                    intake::set_intention( intake::intention::IDLE );
                    increment_state();
                }
            } break;

            // CROSS BUMP
            case 4: {
                swerve::pid_to_point( blue_vec2{3.1, 5.54}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{ .max_speed=cross_bump_speed } );
                swerve::snap_heading( blue_heading{ 180_deg } );
                if( swerve::is_at_point( 12_in ) ) {
                    increment_state();
                }
            } break;

            // SILLY STRING BEGINS
            case 5: {
                swerve::pid_to_point( blue_vec2{3.2, 7.4}, swerve::pid_to_point_params{ .feedforward=0.25 }, shooting_constraints );
                swerve::snap_heading( blue_heading{ !has_state_passed( 1_s ) ? 90_deg : 0_deg }, swerve::heading_snap_params{}, swerve::turn_constraints{ .max_speed=67_deg_per_s } );
                shooter::wants_balls = true;
                if( swerve::is_at_point( 6_in ) ) {
                    intake::set_intention( intake::intention::SUCC );
                    increment_state();
                }
            } break;

            // MORE SILLY STRING
            case 6: {
                swerve::pid_to_point( blue_vec2{4.26, 7.4}, swerve::pid_to_point_params{ .feedforward=0.25 }, shooting_constraints );
                swerve::snap_heading( blue_heading{ 0_deg }, swerve::heading_snap_params{}, swerve::turn_constraints{ .max_speed=67_deg_per_s } );
                if( swerve::is_at_point( 6_in ) ) {
                    shooter::wants_balls = false;
                    shooter::set_intention( shooter::intention::FORCE_STOW );
                    increment_state();
                }
            } break;

// SECOND SWEEP
// SECOND SWEEP
// SECOND SWEEP

            // EXIT TRENCH
            case 7: {
                swerve::pid_to_point( blue_vec2{6.167, 7.5}, swerve::pid_to_point_params{}, swerve::strafe_constraints{} );
                swerve::snap_heading( blue_heading{ 0_deg } );
                if( swerve::is_at_point( 12_in ) ) {
                    shooter::set_intention( shooter::intention::AUTO );
                    increment_state();
                }
            } break;

            // TOWARDS CENTER
            case 8: {
                swerve::pid_to_point( blue_vec2{8.11, 6.84}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{} );
                swerve::snap_heading( blue_heading{ -90_deg } );
                if( swerve::is_at_point( 24_in ) ) {
                    increment_state();
                }
            } break;

            // BEAUTIFUL ARC
            case 9: {
                auto arc_center = blue_vec2{4.2, 6.84};
                swerve::pid_arc( blue_vec2{7.37, 4.79}, arc_center, swerve::pid_to_point_params{}, swerve::strafe_constraints{ .max_speed=intake_sweep_speed } );
                swerve::snap_towards( arc_center, 90_deg );
                if( swerve::is_at_point( 6.7_in ) ) {
                    increment_state();
                }
            } break;

            // TOWARDS BUMP
            case 10: {
                swerve::pid_to_point( blue_vec2{5.83, 5.54}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{ .max_speed=intake_sweep_speed } );
                swerve::snap_heading( blue_heading{ 180_deg } );
                if( swerve::is_at_point( 12_in ) ) {
                    intake::set_intention( intake::intention::IDLE );
                    increment_state();
                }
            } break;

            // CROSS BUMP
            case 11: {
                swerve::pid_to_point( blue_vec2{3.1, 5.54}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{ .max_speed=cross_bump_speed } );
                swerve::snap_heading( blue_heading{ 180_deg } );
                if( swerve::is_at_point( 12_in ) ) {
                    increment_state();
                }
            } break;

            // SILLY STRING BEGINS
            case 12: {
                swerve::pid_to_point( blue_vec2{3.2, 7.4}, swerve::pid_to_point_params{ .feedforward=0.25 }, shooting_constraints);
                swerve::snap_heading( blue_heading{ !has_state_passed( 1_s ) ? 90_deg : 0_deg }, swerve::heading_snap_params{}, swerve::turn_constraints{ .max_speed=67_deg_per_s } );
                shooter::wants_balls = true;
                shooter::set_intention( shooter::intention::AUTO );
                if( swerve::is_at_point( 6_in ) ) {
                    intake::set_intention( intake::intention::SUCC );
                    increment_state();
                }
            } break;

            // MORE SILLY STRING
            case 13: {
                swerve::pid_to_point( blue_vec2{4.26, 7.4}, swerve::pid_to_point_params{ .feedforward=0.25 }, shooting_constraints );
                swerve::snap_heading( blue_heading{ 0_deg }, swerve::heading_snap_params{}, swerve::turn_constraints{ .max_speed=67_deg_per_s } );
                if( swerve::is_at_point( 6_in ) ) {
                    shooter::wants_balls = false;
                    shooter::set_intention( shooter::intention::FORCE_STOW );
                    increment_state();
                }
            } break;


// THIRD SWEEP
// THIRD SWEEP
// THIRD SWEEP

            // EXIT TRENCH
            case 14: {
                swerve::pid_to_point( blue_vec2{6.167, 7.5}, swerve::pid_to_point_params{}, swerve::strafe_constraints{} );
                swerve::snap_heading( blue_heading{ 0_deg } );
                if( swerve::is_at_point( 12_in ) ) {
                    increment_state();
                }
            } break;

            // TOWARDS CENTER
            case 15: {
                swerve::pid_to_point( blue_vec2{8.11, 6.84}, swerve::pid_to_point_params{ .feedforward=0.25 }, swerve::strafe_constraints{} );
                swerve::snap_heading( blue_heading{ -90_deg } );
                if( swerve::is_at_point( 24_in ) ) {
                    increment_state();
                }
            } break;

            case 16: {
                swerve::strafe_idle();
            } break;

        }
    }
} trench_home_depot;
