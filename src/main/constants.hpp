#pragma once

#include <vector>

#include <units/angle.h>
#include <units/time.h>

#include "dave/field.hpp"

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
constexpr units::kilogram_square_meter_t k_flywheel_moi = 2.05 * 0.00117056_kg_sq_m;
constexpr units::kilogram_t k_ball_heft = 0.48_lb;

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

constexpr shotmap_measurement k_pass_shotmap[] = {
    { 60_in,      76.0067_deg,     1500.0067_rpm },
    { 210_in,     69.0067_deg,     2200.0067_rpm }, // TODO fill
};
constexpr auto k_pass_shotmap_trim = 0_rpm;



const blue_vec2 k_hub{ 4.641, 4.023 };
const blue_vec2 k_pass_point_1{ 2.54, 6.9 }, k_pass_point_2{ 2.54, 1.136 };

const rectangle_zone k_red_depot_trench{ vec2{11.6, 0.0}, vec2{12.27, 1.25} }, k_red_outpost_trench{ vec2{11.6, 6.786}, vec2{12.27, 8.036} };
const rectangle_zone k_blue_depot_trench{ vec2{4.271, 6.786}, vec2{4.941, 8.036} }, k_blue_outpost_trench{ vec2{4.271, 0.0}, vec2{4.941, 1.25} };
const rectangle_zone k_red_tower{ vec2{15.5, 3.87}, vec2{16.541, 4.74} }, k_blue_tower{ vec2{0.0, 3.27}, vec2{1.0, 4.20} };

const zone k_trenches{ std::vector{ k_red_depot_trench, k_red_outpost_trench, k_blue_depot_trench, k_blue_outpost_trench } };

const zone k_towers{ std::vector{ k_red_tower, k_blue_tower } };

const rectangle_zone k_neutral_zone{ vec2{4.74, 0.0}, vec2{11.801, 8.036} };


