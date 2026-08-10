#pragma once

#include <units/angle.h>
#include <units/time.h>

#include "dave/shotmap.hpp"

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

constexpr units::degree_t k_hood_min = 55_deg;
constexpr units::degree_t k_hood_max = 80_deg;


constexpr units::meter_t k_flywheel_radius = 2_in;

constexpr shotmap_measurement k_hub_shotmap[] = {
    { 60_in,      76.0067_deg,     1500.0067_rpm },
    { 75_in,      76.0067_deg,     1550.0067_rpm },
    { 85_in,      76.0067_deg,     1600.0067_rpm },
    { 95_in,      75.0067_deg,     1700.0067_rpm },
    { 105_in,     74.0067_deg,     1750.0067_rpm },
    { 115_in,     73.0067_deg,     1800.0067_rpm },
    { 125_in,     72.0067_deg,     1825.0067_rpm },
    { 135_in,     71.0067_deg,     1835.0067_rpm },
    { 145_in,     70.0067_deg,     1860.0067_rpm },
    { 155_in,     69.0067_deg,     1910.0067_rpm },
    { 165_in,     69.0067_deg,     1950.0067_rpm },
    { 175_in,     69.0067_deg,     2010.0067_rpm },
    { 185_in,     69.0067_deg,     2075.0067_rpm },
    { 195_in,     69.0067_deg,     2110.0067_rpm },
    { 205_in,     69.0067_deg,     2150.0067_rpm },
    { 210_in,     69.0067_deg,     2200.0067_rpm },
};
constexpr auto k_hub_shotmap_trim = 0_rpm;

