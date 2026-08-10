#pragma once

#include <span>

#include <wpi/interpolating_map.h>

#include "dave/vector.hpp"
#include "dave/units_common.hpp"

struct shotmap_measurement {
    units::meter_t distance;
    units::radian_t hood_angle;
    units::revolutions_per_minute_t rpm;
};

class shotmap {
public:
    shotmap( units::meter_t flywheel_radius, std::span<const shotmap_measurement> measurements, const units::revolutions_per_minute_t trim );
    bool get_shot( units::meter_t distance, vec2 &output );

private:
    wpi::interpolating_map<double, double> vx_map, vz_map;
    units::meter_t min_distance = 1000_m, max_distance = -1000_m;
};
