#include <span>

#include <networktables/StructArrayTopic.h>
#include <frc/geometry/Pose3d.h>

#include "subsystems/dye.hpp"
#include "subsystems/intake.hpp"

#include "ballz_sim.hpp"

static nt::StructArrayPublisher<frc::Pose3d> finals = nt::NetworkTableInstance::GetDefault()
    .GetStructArrayTopic<frc::Pose3d>( "FinalComponentPoses" ).Publish();


static nt::StructArrayPublisher<frc::Pose3d> ballz = nt::NetworkTableInstance::GetDefault()
    .GetStructArrayTopic<frc::Pose3d>( "ballz" ).Publish();


void sim_update_components() {

    simulate_balls();

    auto turret_deg = shooter::get_owl_angle();

    vec2 hood_pivot_offset{ 3.25, units::radian_t{turret_deg} };

    frc::Pose3d poses[] = {
        frc::Pose3d{ frc::Translation3d{}, frc::Rotation3d{ 0_deg, 0_deg, -dye::get_position() } },
        frc::Pose3d{ frc::Translation3d{ 9.74_in, 0_in, 8.385_in }, frc::Rotation3d{ 0_deg, -intake::get_position(), 0_deg } },
        frc::Pose3d{ frc::Translation3d{}, frc::Rotation3d{ 0_deg, 0_deg, turret_deg } },
        frc::Pose3d{ frc::Translation3d{ units::inch_t{hood_pivot_offset.x}, units::inch_t{hood_pivot_offset.y}, 19.250000_in }, frc::Rotation3d{ 0_deg, -shooter::get_hood_angle(), turret_deg } },
    };
    finals.Set( poses );

    ballz.Set( simulated_balls_positions );
}

