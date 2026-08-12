#pragma once

#include <magic_enum/magic_enum.hpp>

#include <frc/simulation/DCMotorSim.h>
#include <frc/system/plant/LinearSystemId.h>
#include <frc/system/plant/DCMotor.h>
#include <frc/RobotBase.h>
#include <frc/RobotController.h>

#include <dave/ctre_common.hpp>
#include <dave/units_common.hpp>

#include <units/moment_of_inertia.h>

#include <dave/preferences.hpp>

#include "config.hpp"
#include "constants.hpp"
#include "subsystems/shooter.hpp"

namespace dye {

    enum class state {
        IDLE,
        AGITATE,
        FEED,
    };

    // HARDWARE
    static TalonFX master{ cfg::can_dye_master, cfg::canivore };
    static TalonFX slave{ cfg::can_dye_slave, cfg::canivore };

    // STATUS SIGNALS
    static auto &position = master.GetPosition( false );
    static auto &velocity = master.GetVelocity( false );

    // CONTROL REQUESTS
    static auto agitate_request = MotionMagicVelocityTorqueCurrentFOC{ -120_deg_per_s };
    static auto feed_request = MotionMagicVelocityTorqueCurrentFOC{ 670_deg_per_s };
    static auto follow_request = StrictFollower{ master.GetDeviceID() };

    // STATE
    state current_state;

    // SIM
    frc::sim::DCMotorSim m_motorSimModel{
        frc::LinearSystemId::DCMotorSystem(
            frc::DCMotor::KrakenX60FOC(2),
            0.06_kg_sq_m,
            cfg::dye::motor_config.Feedback.SensorToMechanismRatio
        ),
        frc::DCMotor::KrakenX60FOC(2)
    };

    void init() {
        configure( master, cfg::dye::motor_config );
        configure( slave, cfg::dye::motor_config );

        if( frc::RobotBase::IsSimulation() ) {
            auto& talonFXSim = master.GetSimState();
            talonFXSim.SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
        }
    }

    void read_inputs() {
        ctre::phoenix6::BaseStatusSignal::RefreshAll( position, velocity );
    }

    units::degree_t get_position() {
        return position.GetValue();
    }

    units::degrees_per_second_t get_velocity() {
        return velocity.GetValue();
    }

    void handle_states() {
        if( shooter::wants_ballz() ) {
            current_state = state::FEED;
        } else {
            current_state = state::AGITATE;
        }

        frc::SmartDashboard::PutString( "dye/state", magic_enum::enum_name(current_state) );
    }

    void set_outputs() {
        switch( current_state ) {

            case state::AGITATE: {
                master.SetControl( agitate_request );
            } break;

            case state::FEED: {
                master.SetControl( feed_request );
            } break;

            case state::IDLE: {
                master.StopMotor();
            } break;
        }

        slave.SetControl( follow_request );
    }

    void sim_periodic() {
        auto& talonFXSim = master.GetSimState();

        talonFXSim.SetSupplyVoltage( frc::RobotController::GetBatteryVoltage() );

        auto motorVoltage = talonFXSim.GetMotorVoltage();

        m_motorSimModel.SetInputVoltage(motorVoltage);
        m_motorSimModel.Update( 10_ms );

        talonFXSim.SetRawRotorPosition( cfg::dye::motor_config.Feedback.SensorToMechanismRatio * m_motorSimModel.GetAngularPosition());
        talonFXSim.SetRotorVelocity( cfg::dye::motor_config.Feedback.SensorToMechanismRatio * m_motorSimModel.GetAngularVelocity());
    }
}

