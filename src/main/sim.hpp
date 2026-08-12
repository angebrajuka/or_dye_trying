#include <span>

#include <networktables/StructArrayTopic.h>
#include <frc/geometry/Pose3d.h>

#include <frc/simulation/DCMotorSim.h>
#include <frc/system/plant/LinearSystemId.h>
#include <frc/system/plant/DCMotor.h>

#include "subsystems/dye.hpp"
#include "subsystems/intake.hpp"
#include "subsystems/shooter.hpp"

#include "ballz_sim.hpp"

static nt::StructArrayPublisher<frc::Pose3d> finals = nt::NetworkTableInstance::GetDefault()
    .GetStructArrayTopic<frc::Pose3d>( "FinalComponentPoses" ).Publish();

static nt::StructArrayPublisher<frc::Pose3d> ballz = nt::NetworkTableInstance::GetDefault()
    .GetStructArrayTopic<frc::Pose3d>( "ballz" ).Publish();

static double owl_gear = cfg::shooter::owl_config.Feedback.SensorToMechanismRatio;
static double hood_gear = cfg::shooter::hood_config.Feedback.SensorToMechanismRatio;
static double flywheel_gear = cfg::shooter::lower_flywheel_config.Feedback.SensorToMechanismRatio;
static frc::sim::DCMotorSim owl_sim_model{
    frc::LinearSystemId::DCMotorSystem(
        frc::DCMotor::KrakenX44FOC(1),
        0.0403_kg_sq_m,
        owl_gear
    ),
    frc::DCMotor::KrakenX44FOC(1)
};
static frc::sim::DCMotorSim hood_sim_model{
    frc::LinearSystemId::DCMotorSystem(
        frc::DCMotor::KrakenX44FOC(1),
        0.005_kg_sq_m,
        hood_gear
    ),
    frc::DCMotor::KrakenX44FOC(1)
};
static frc::sim::DCMotorSim flywheel_sim_model{
    frc::LinearSystemId::DCMotorSystem(
        frc::DCMotor::KrakenX44FOC(2),
        k_flywheel_moi,
        flywheel_gear
    ),
    frc::DCMotor::KrakenX44FOC(2)
};

static double intake_pivot_gear = cfg::intake::pivot_config.Feedback.SensorToMechanismRatio;
static frc::sim::DCMotorSim intake_pivot_sim_model{
    frc::LinearSystemId::DCMotorSystem(
        frc::DCMotor::KrakenX44FOC(1),
        0.067_kg_sq_m,
        intake_pivot_gear
    ),
    frc::DCMotor::KrakenX44FOC(1)
};

static double dye_gear = cfg::dye::motor_config.Feedback.SensorToMechanismRatio;
frc::sim::DCMotorSim dye_sim_model{
    frc::LinearSystemId::DCMotorSystem(
        frc::DCMotor::KrakenX60FOC(2),
        0.06_kg_sq_m,
        dye_gear
    ),
    frc::DCMotor::KrakenX60FOC(2)
};

static void handle_sim_talon( ctre::phoenix6::sim::TalonFXSimState &talonFXSim, frc::sim::DCMotorSim &sim_model, double gearing ) {
    talonFXSim.SetSupplyVoltage( frc::RobotController::GetBatteryVoltage() );

    auto motorVoltage = talonFXSim.GetMotorVoltage();

    sim_model.SetInputVoltage(motorVoltage);
    sim_model.Update( 10_ms );

    talonFXSim.SetRawRotorPosition( gearing * sim_model.GetAngularPosition());
    talonFXSim.SetRotorVelocity( gearing * sim_model.GetAngularVelocity());
}

void sim_init() {
    shooter::get_owl_sim().SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
    shooter::get_hood_sim().SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
    shooter::get_flywheel_sim().SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
    intake::get_pivot_sim().SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
    dye::get_motor_sim().SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
}

void sim_periodic() {

    handle_sim_talon( shooter::get_owl_sim(), owl_sim_model, owl_gear );
    handle_sim_talon( shooter::get_hood_sim(), hood_sim_model, hood_gear );
    handle_sim_talon( shooter::get_flywheel_sim(), flywheel_sim_model, flywheel_gear );
    handle_sim_talon( intake::get_pivot_sim(), intake_pivot_sim_model, intake_pivot_gear );
    handle_sim_talon( dye::get_motor_sim(), dye_sim_model, dye_gear );

    frc::SmartDashboard::PutNumber( "flywheel_sim_rpm", units::revolutions_per_minute_t{flywheel_sim_model.GetAngularVelocity()}.value() );

    simulate_balls( flywheel_sim_model );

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

