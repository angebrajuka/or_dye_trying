#pragma once

#include <dave/ctre_common.hpp>
#include <dave/units_common.hpp>

#include <dave/preferences.hpp>

#include "config.hpp"
#include "constants.hpp"

#include "dave/oi.hpp"

namespace shooter {


    enum class state {

    };

    // HARDWARE
    static CANcoder crt_little{ cfg::can_crt_little, cfg::canivore };
    static CANcoder crt_big{ cfg::can_crt_big, cfg::canivore };
    static TalonFX owl{ cfg::can_turret, cfg::canivore };
    static TalonFX hood{ cfg::can_hood, cfg::canivore };
    static TalonFX flywheel_master{ cfg::can_flywheel_master, cfg::canivore };
    static TalonFX flywheel_slave{ cfg::can_flywheel_slave, cfg::canivore };

    // STATUS SIGNALS
    static auto &owl_pos = owl.GetPosition( false );

    // CONTROL REQUESTS
    static auto owl_request = PositionVoltage{ 0_deg }
        .WithSlot( 0 )
        .WithEnableFOC( true );

    // STATE

    // SIM
    frc::sim::DCMotorSim m_motorSimModel{
        frc::LinearSystemId::DCMotorSystem(
            frc::DCMotor::KrakenX44FOC(1),
            0.055_kg_sq_m,
            cfg::shooter::owl_config.Feedback.SensorToMechanismRatio
        ),
        frc::DCMotor::KrakenX44FOC(1)
    };

    void init() {
        configure( owl, cfg::shooter::owl_config );

        if( frc::RobotBase::IsSimulation() ) {
            auto& talonFXSim = owl.GetSimState();
            talonFXSim.Orientation = ctre::phoenix6::sim::ChassisReference::CounterClockwise_Positive;
            talonFXSim.SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
        }
    }

    void read_inputs() {
        ctre::phoenix6::BaseStatusSignal::RefreshAll( owl_pos );
    }

    units::degree_t get_owl_angle() {
        return owl_pos.GetValue();
    }

    void handle_states() {
    }

    void set_outputs() {
        auto swerve_pos = swerve::get_vec2();
        auto target = vec2{ 4.641, 4.023 };
        auto diff = target - swerve_pos;
        auto target_theta = diff.theta() - swerve::get_heading();

        while( target_theta < k_owl_min ) {
            target_theta += 360_deg;
        }
        while( target_theta > k_owl_min + 360_deg ) {
            target_theta -= 360_deg;
        }

        auto me = get_owl_angle();

        auto option1 = target_theta;
        auto option2 = target_theta + 360_deg;
        auto dist1 = units::math::abs( option1 - me );
        auto dist2 = units::math::abs( option2 - me );

        if( option2 < k_owl_max && dist2 < dist1 ) {
            target_theta = option2;
        }

        owl.SetControl( owl_request.WithPosition( target_theta ).WithVelocity( -swerve::get_heading_rate() ) );
    }

    bool wants_ballz() {
        return oi::xbox_driver.GetYButton();
    }

    void sim_periodic() {
        auto& talonFXSim = owl.GetSimState();

        talonFXSim.SetSupplyVoltage( frc::RobotController::GetBatteryVoltage() );

        auto motorVoltage = talonFXSim.GetMotorVoltage();

        m_motorSimModel.SetInputVoltage(motorVoltage);
        m_motorSimModel.Update( 10_ms );

        talonFXSim.SetRawRotorPosition( cfg::shooter::owl_config.Feedback.SensorToMechanismRatio * m_motorSimModel.GetAngularPosition());
        talonFXSim.SetRotorVelocity( cfg::shooter::owl_config.Feedback.SensorToMechanismRatio * m_motorSimModel.GetAngularVelocity());
    }

}