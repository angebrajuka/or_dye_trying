#pragma once

#include "subsystems/swerve.hpp"


static bool is_assisting = false;
static bool was_assisting = false;

void do_trench_assist( bool force_no_assist ) {

    was_assisting = is_assisting;

    is_assisting = false;
    if( swerve::is_joystick_strafe() && !force_no_assist ) {
        vec2 swerve_pos = swerve::get_vec2();
        vec2 swerve_pos_future = swerve::get_vec2() + swerve::get_field_speeds().xy_output * 0.3;
        for( auto &base_assist : k_trench_assists ) {
            for( auto &assist : { base_assist, base_assist.mirrored_x(), base_assist.mirrored_y(), base_assist.mirrored_x().mirrored_y() } ) {
                if( assist.active_area.contains_line( swerve_pos, swerve_pos_future ) && swerve::get_joystick_strafe().hat().dot( assist.active_joystick_direction ) > 0.85 ) {
                    is_assisting = true;
                    vec2 assist_direction = vec2{ assist.active_joystick_direction.x, 0 }.hat();
                    swerve::snap_closest_90();
                    vec2 target = ( assist.active_area.start + assist.active_area.end ) / 2 + ( assist_direction * 100 ) - vec2{ 0.1100, swerve::heading_snap_target };
                    swerve::pid_line( target, assist_direction, swerve::pid_to_point_params{}, swerve::strafe_constraints{ .max_speed=swerve::get_joystick_strafe().length() * swerve::swerve_hardware().strafe_freespeed } );
                    break;
                }
            }
        }
    }
    if( was_assisting && !is_assisting ) {
        swerve::strafe_idle();
    }
}

bool is_trench_assisting() {
    return is_assisting;
}
