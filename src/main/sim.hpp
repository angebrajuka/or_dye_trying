#include <span>

#include <networktables/StructArrayTopic.h>
#include <frc/geometry/Pose3d.h>

#include "subsystems/dye.hpp"
#include "subsystems/intake.hpp"

static nt::StructArrayPublisher<frc::Pose3d> finals = nt::NetworkTableInstance::GetDefault()
    .GetStructArrayTopic<frc::Pose3d>( "FinalComponentPoses" ).Publish();





void sim_update_components() {
    frc::Pose3d poses[] = {
        frc::Pose3d{ frc::Translation3d{}, frc::Rotation3d( 0_deg, 0_deg, -dye::get_position() ) },
        frc::Pose3d{ frc::Translation3d{ 9.74_in, 0_in, 8.385_in }, frc::Rotation3d( 0_deg, -intake::get_position(), 0_deg ) },
        frc::Pose3d{ frc::Translation3d{}, frc::Rotation3d( 0_deg, 0_deg, shooter::get_owl_angle() ) },
        frc::Pose3d{ frc::Translation3d{}, frc::Rotation3d{} },
    };
    finals.Set( poses );
}

