#pragma once

#include <vector>
#include <array>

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
constexpr units::meter_t k_ball_radius = 3_in;
constexpr units::kilogram_square_meter_t k_ball_moi = (2.0/5.0) * k_ball_heft * k_ball_radius * k_ball_radius;


constexpr shotmap_measurement k_hub_shotmap[] = {
    {  48_in,   76.0_deg,   1350_rpm },
    {  60_in,   75.0_deg,   1420_rpm },
    {  72_in,   73.0_deg,   1470_rpm },
    {  84_in,   70.0_deg,   1480_rpm },
    {  96_in,   67.5_deg,   1500_rpm },
    { 108_in,   67.5_deg,   1610_rpm },
    { 120_in,   67.5_deg,   1690_rpm },
    { 132_in,   67.5_deg,   1730_rpm },
    { 144_in,   67.5_deg,   1770_rpm },
    { 156_in,   67.5_deg,   1810_rpm },
    { 168_in,   67.5_deg,   1860_rpm },
    { 180_in,   67.5_deg,   1920_rpm },
    { 192_in,   67.5_deg,   1980_rpm },
    { 204_in,   67.0_deg,   2000_rpm },
    { 216_in,   66.5_deg,   2040_rpm },
    { 228_in,   66.0_deg,   2100_rpm },
    { 240_in,   65.5_deg,   2160_rpm },
};
constexpr auto k_hub_shotmap_trim = 1.3;

constexpr shotmap_measurement k_pass_shotmap[] = {
    {  72_in,   60.7_deg,   1067_rpm },
    {  96_in,   60.7_deg,   1120_rpm },
    { 120_in,   60.7_deg,   1267_rpm },
    { 144_in,   60.7_deg,   1400_rpm },
    { 168_in,   60.7_deg,   1540_rpm },
    { 192_in,   60.7_deg,   1650_rpm },
    { 216_in,   60.7_deg,   1760_rpm },
    { 240_in,   60.7_deg,   1860_rpm },
    { 264_in,   60.7_deg,   1970_rpm },
    { 288_in,   60.7_deg,   2030_rpm },
    { 312_in,   60.7_deg,   2130_rpm },
    { 336_in,   60.7_deg,   2230_rpm },
    // BLUE BUMP HERE ISH
    { 360_in,   56.7_deg,   2230_rpm },
    { 384_in,   56.7_deg,   2300_rpm },
    { 408_in,   56.7_deg,   2370_rpm },
    { 564_in,   56.7_deg,   2702_rpm },
};
constexpr auto k_pass_shotmap_trim = 1.3;



const blue_vec2 k_hub{ 4.641, 4.023 };
const blue_vec2 k_pass_point_1{ 2.54, 6.20 }, k_pass_point_2{ 2.54, 1.836 };

const rectangle_zone k_red_depot_trench{ vec2{11.6, 0.0}, vec2{12.27, 1.25} }, k_red_outpost_trench{ vec2{11.6, 6.786}, vec2{12.27, 8.036} };
const rectangle_zone k_blue_depot_trench{ vec2{4.271, 6.786}, vec2{4.941, 8.036} }, k_blue_outpost_trench{ vec2{4.271, 0.0}, vec2{4.941, 1.25} };
const rectangle_zone k_red_tower{ vec2{15.5, 3.87}, vec2{16.541, 4.74} }, k_blue_tower{ vec2{0.0, 3.27}, vec2{1.0, 4.20} };

const zone k_trenches{ std::vector{ k_red_depot_trench, k_red_outpost_trench, k_blue_depot_trench, k_blue_outpost_trench } };

const zone k_towers{ std::vector{ k_red_tower, k_blue_tower } };

const rectangle_zone k_neutral_zone{ vec2{4.74, 0.0}, vec2{11.801, 8.036} };

struct trench_assist {
    const rectangle_zone active_area;
    const vec2 active_joystick_direction;

    trench_assist mirrored_x() const {
        return trench_assist{ active_area.mirrored_x(), vec2{ -active_joystick_direction.x, active_joystick_direction.y } };
    }

    trench_assist mirrored_y() const {
        return trench_assist{ active_area.mirrored_y(), vec2{ active_joystick_direction.x, -active_joystick_direction.y } };
    }
};

// red depot
trench_assist k_assist_1{ rectangle_zone{ vec2{10.4, 0}, vec2{12.8, 1.3} }, vec2{2, -1}.hat() };
trench_assist k_assist_2{ rectangle_zone{ vec2{11.0, 0}, vec2{13.4, 1.3} }, vec2{-2, -1}.hat() };

std::array<trench_assist, 2> k_trench_assists = { k_assist_1, k_assist_2 };
