#pragma once

#include <vector>

#include <frc/geometry/Pose3d.h>

#include "dave/vector.hpp"

std::vector<frc::Pose3d> simulated_balls_positions;
std::vector<vec3> ball_vels;

void sim_shoot_ball( vec3 origin, vec3 velocity ) {
    simulated_balls_positions.push_back( frc::Pose3d{ origin.t(), frc::Rotation3d{} } );
    ball_vels.push_back( velocity );
}

void simulate_balls() {
    for( int i=0; i < simulated_balls_positions.size(); ++i ) {
        vec3 pos = simulated_balls_positions[i].Translation();
        ball_vels[i] += vec3{ 0, 0, -9.8 * 0.01 };
        pos += ball_vels[i] * 0.01;
        simulated_balls_positions[i] = frc::Pose3d{ pos.t(), frc::Rotation3d{} };
        if( pos.z < 0 ) {
            simulated_balls_positions[i] = simulated_balls_positions[simulated_balls_positions.size()-1];
            ball_vels[i] = ball_vels[ball_vels.size()-1];
            simulated_balls_positions.pop_back();
            ball_vels.pop_back();
        }
    }
}