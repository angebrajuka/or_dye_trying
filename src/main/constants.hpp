#pragma once

#include <units/angle.h>
#include <units/time.h>


constexpr units::second_t k_control_dt = 0.01_s;
constexpr double k_control_dts = 0.01;


// pivot angle convention - 0 degrees is horizontal line to center of mass,
// deployed is close to 0 degrees
constexpr units::degree_t k_intake_deployed = -14_deg;
constexpr units::degree_t k_intake_hardstop = k_intake_deployed + 129.5_deg;
constexpr units::degree_t k_intake_stowed = k_intake_hardstop - 2_deg;
constexpr units::degree_t k_intake_depot = k_intake_deployed + 5_deg;
constexpr units::degree_t k_intake_spring_center = k_intake_deployed + 45_deg;

constexpr double k_intake_succ_speed = 0.8;
constexpr double k_intake_vomit_speed = -0.8;
constexpr double k_intake_roller_push_hopper_speed = 0.1;

constexpr units::degree_t k_owl_min = -110_deg;
constexpr units::degree_t k_owl_max = 470_deg;
