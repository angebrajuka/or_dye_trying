#include "dave/field.hpp"

#include <frc/DriverStation.h>


namespace field {

    symmetry_type field_symmetry = symmetry_type::ROTATIONAL;
    vec2 field_size = vec2{ 16.541, 8.036 };

    vec2 mirror_x( vec2 coords ) {
        return vec2{ field_size.x - coords.x, coords.y };
    }
    vec2 mirror_y( vec2 coords ) {
        return vec2{ coords.x, field_size.y - coords.y };
    }
    vec2 rotate( vec2 coords ) {
        return field_size - coords;
    }

    units::radian_t mirror_x( units::radian_t heading ) {
        return 180_deg - heading;
    }
    units::radian_t rotate( units::radian_t heading ) {
        return 180_deg + heading;
    }

    pose2d mirror_x( pose2d coords ) {
        return pose2d{ mirror_x( coords.xy ), mirror_x( coords.heading ) };
    }
    pose2d rotate( pose2d coords ) {
        return pose2d{ rotate( coords.xy ), rotate( coords.heading ) };
    }

    vec2 flip( vec2 coords ) {
        switch( field_symmetry ) {
        case MIRROR_X:
            return mirror_x( coords );
        case ROTATIONAL:
            return rotate( coords );
        default:
            return coords;
        }
    }

    units::radian_t flip( units::radian_t heading ) {
        switch( field_symmetry ) {
            case MIRROR_X:
                return mirror_x( heading );
            case ROTATIONAL:
                return rotate( heading );
            default:
                return heading;
        }
    }

    pose2d flip( pose2d coords ) {
        switch( field_symmetry ) {
            case MIRROR_X:
                return mirror_x( coords );
            case ROTATIONAL:
                return rotate( coords );
            default:
                return coords;
        }
    }

    bool is_bot_red() {
        return frc::DriverStation::GetAlliance().value_or( frc::DriverStation::Alliance::kRed ) == frc::DriverStation::Alliance::kRed;
    }

    vec2 auto_flip( vec2 red_coords ) {
        return is_bot_red() ? red_coords : flip( red_coords );
    }

    units::radian_t auto_flip( units::radian_t red_heading ) {
        return is_bot_red() ? red_heading : flip( red_heading );
    }

    pose2d auto_flip( pose2d red_coords ) {
        return is_bot_red() ? red_coords : flip( red_coords );
    }

}

red_vec2::red_vec2( double x, double y ) : red_coords{ x, y } {}
red_vec2::red_vec2( vec2 vec ) : red_coords{ vec } {}
red_vec2::operator vec2() const {
    return field::auto_flip( red_coords );
}

blue_vec2::blue_vec2( double x, double y ) : blue_coords{ x, y } {}
blue_vec2::blue_vec2( vec2 vec ) : blue_coords{ vec } {}
blue_vec2::operator vec2() const {
    return field::auto_flip( field::flip( blue_coords ) );
}

red_heading::operator units::radian_t() const {
    return field::auto_flip( red_angle );
}

blue_heading::operator units::radian_t() const {
    return field::auto_flip( field::flip( blue_angle ) );
}


red_pose2d::red_pose2d( vec2 red_vec, units::radian_t red_angle )
: red_coords{ red_vec, red_angle } {}

red_pose2d::red_pose2d( pose2d red_coords )
: red_coords{ red_coords } {}

red_pose2d::operator pose2d() const {
    return field::auto_flip( red_coords );
}

red_pose2d::operator blue_pose2d() const {
    return blue_pose2d{ field::flip( red_coords ) };
}



blue_pose2d::blue_pose2d( vec2 blue_vec, units::radian_t blue_angle )
: blue_coords{ blue_vec, blue_angle } {}

blue_pose2d::blue_pose2d( pose2d blue_coords )
: blue_coords{ blue_coords } {}

blue_pose2d::operator pose2d() const {
    return field::auto_flip( field::flip( blue_coords ) );
}

blue_pose2d::operator red_pose2d() const {
    return red_pose2d{ field::flip( blue_coords ) };
}

bool rectangle_zone::contains( vec2 position ) const {
    return position.x >= start.x && position.x <= end.x && position.y >= start.y && position.y <= end.y;
}

bool rectangle_zone::almost_contains( vec2 position, vec2 extra_tolerance ) const {
    return position.x >= start.x - extra_tolerance.x
        && position.x <= end.x + extra_tolerance.x
        && position.y >= start.y - extra_tolerance.y
        && position.y <= end.y + extra_tolerance.y;
}


bool liangBarsky(double p, double q, double& t0, double& t1) {
    if (p == 0) {
        if (q < 0) return false; // Parallel and completely outside
    } else {
        double t = q / p;
        if (p < 0) {
            if (t > t1) return false;
            if (t > t0) t0 = t; // Update entry scale
        } else {
            if (t < t0) return false;
            if (t < t1) t1 = t; // Update exit scale
        }
    }
    return true;
}

bool rectangle_zone::contains_line( vec2 line_start, vec2 line_end ) const {
    double t0 = 0.0;
    double t1 = 1.0;
    double dx = line_end.x - line_start.x;
    double dy = line_end.y - line_start.y;

    // 3. Clip the line segment against all 4 bounding edges
    if (!liangBarsky(-dx, line_start.x - start.x, t0, t1)) return false;
    if (!liangBarsky( dx, end.x - line_start.x, t0, t1)) return false;
    if (!liangBarsky(-dy, line_start.y - start.y, t0, t1)) return false;
    if (!liangBarsky( dy, end.y - line_start.y, t0, t1)) return false;

    // If a valid structural overlap window remains, they intersect
    return t0 <= t1;
}

bool rectangle_zone::almost_contains_line( vec2 line_start, vec2 line_end, vec2 extra_tolerance ) const {
    return rectangle_zone{ start - extra_tolerance, end + extra_tolerance }.contains_line( line_start, line_end );
}

rectangle_zone rectangle_zone::mirrored_x() const {
    return rectangle_zone{ vec2{ field::field_size.x - end.x, start.y }, vec2{ field::field_size.x - start.x, end.y } };
}

rectangle_zone rectangle_zone::mirrored_y() const {
    return rectangle_zone{ vec2{ start.x, field::field_size.y - end.y }, vec2{ end.x, field::field_size.y - start.y } };
}

vec2 rectangle_zone::size() const {
    return end - start;
}



bool zone::contains( vec2 position ) const {
    for( auto &rect : zones ) {
        if( rect.contains(position) ) {
            return true;
        }
    }
    return false;
}

bool zone::almost_contains( vec2 position, vec2 extra_tolerance ) const {
    for( auto &rect : zones ) {
        if( rect.almost_contains(position, extra_tolerance) ) {
            return true;
        }
    }
    return false;
}


bool zone::contains_line( vec2 start, vec2 end ) const {
    for( auto &rect : zones ) {
        if( rect.contains_line( start, end ) ) {
            return true;
        }
    }
    return false;
}

bool zone::almost_contains_line( vec2 line_start, vec2 line_end, vec2 extra_tolerance ) const {
    for( auto &rect : zones ) {
        if( rect.almost_contains_line( line_start, line_end, extra_tolerance ) ) {
            return true;
        }
    }
    return false;
}

