#include "dave/shotmap.hpp"

#include "dave/vector.hpp"

shotmap::shotmap( std::span<const shotmap_measurement> measurements, units::revolutions_per_minute_t trim ) {
    const auto flywheel_radius = 2_in;
    for( auto &measurement : measurements ) {
        auto rpm = measurement.rpm + trim;
        double rad_per_sec = units::radians_per_second_t{ rpm }.value();
        units::meters_per_second_t flywheel_surface_speed = rad_per_sec * flywheel_radius / 1_s;

        vec2 exit_vector{ flywheel_surface_speed.value(), measurement.hood_angle };

        vx_map.insert( measurement.distance.value(), exit_vector.x );
        vz_map.insert( measurement.distance.value(), exit_vector.y );

        if( measurement.distance < min_distance ) {
            min_distance = measurement.distance;
        }
        if( measurement.distance > max_distance ) {
            max_distance = measurement.distance;
        }
    }
}

bool shotmap::get_shot( units::meter_t distance, vec2 &output ) {

    output.x = vx_map[distance.value()];
    output.y = vz_map[distance.value()];

    return distance >= min_distance && distance <= max_distance;
}
