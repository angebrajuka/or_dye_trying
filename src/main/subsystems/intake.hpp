#pragma once

#include <magic_enum/magic_enum.hpp>

#include <frc/smartdashboard/SmartDashboard.h>

#include <dave/ctre_common.hpp>
#include <dave/units_common.hpp>

#include <dave/preferences.hpp>
#include <dave/filters/debouncer.hpp>
#include "config.hpp"
#include "constants.hpp"
#include "subsystems/shooter.hpp"

namespace intake {

    enum class intention {
        FORCE_STOW,
        IDLE,
        SUCC,
        VOMIT,
    };

    enum class state {
        ZEROING,
        STOW,
        DEPLOY_IDLE,
        SUCC,
        VOMIT,
        SPRING,
        PERIODIC_SPRING_DOWN,
    };

    // HARDWARE
    static TalonFX pivot{ cfg::can_intake_pivot, cfg::canivore };
    static TalonFX roller_left{ cfg::can_intake_roller_left, cfg::canivore };
    static TalonFX roller_right{ cfg::can_intake_roller_right, cfg::canivore };

    // STATUS SIGNALS
    static auto &roller_vel = roller_left.GetVelocity( false );
    static auto &roller_current = roller_left.GetStatorCurrent( false );
    static auto &roller_voltage = roller_left.GetMotorVoltage( false );
    static auto &pivot_pos = pivot.GetPosition( false );
    static auto &pivot_vel = pivot.GetVelocity( false );
    static auto &pivot_current = pivot.GetStatorCurrent( false );

    // CONTROL REQUESTS
    static auto zero_request = DutyCycleOut{ -0.3 }
        .WithEnableFOC( true )
        .WithIgnoreSoftwareLimits( true );
    static auto arm_position_request = DynamicMotionMagicVoltage{ 0_deg, 0_deg_per_s, 8_tr_per_s_sq }
        .WithSlot( 0 )
        .WithEnableFOC( true );
    static auto arm_spring_req = PositionTorqueCurrentFOC{ k_intake_spring_center }
        .WithSlot( 1 );
    static auto roller_openloop = VoltageOut{ 0_V }
        .WithEnableFOC( true );
    static auto roller_jostle_req = TorqueCurrentFOC{ 30_A }.WithMaxAbsDutyCycle( 0.3 );

    static auto roller_follow = StrictFollower{ roller_left.GetDeviceID() };

    // FILTERS
    static debouncer is_stalling = debouncer::rising_edge( 300_ms );

    // STATE
    static bool enabled = true;
    static intention current_intent = intention::IDLE;
    static state current_state = state::ZEROING;
    static state prev_state = state::DEPLOY_IDLE;
    static frc::Timer state_timer{};
    static dash_toggle dash_toggle_enable{ "intake_enable" };

    // SIM
    frc::sim::DCMotorSim m_motorSimModel{
        frc::LinearSystemId::DCMotorSystem(
            frc::DCMotor::KrakenX44FOC(1),
            0.067_kg_sq_m,
            cfg::intake::pivot_config.Feedback.SensorToMechanismRatio
        ),
        frc::DCMotor::KrakenX44FOC(1)
    };

    void init() {
        configure( pivot, cfg::intake::pivot_config );
        configure( roller_left, cfg::intake::left_roller_config );
        configure( roller_right, cfg::intake::right_roller_config );

        ctre::phoenix6::BaseStatusSignal::SetUpdateFrequencyForAll( 250_Hz, roller_current, roller_voltage );
        ctre::phoenix6::BaseStatusSignal::SetUpdateFrequencyForAll( 100_Hz, roller_vel, pivot_pos, pivot_vel, pivot_current );

        if( frc::RobotBase::IsSimulation() ) {
            auto& talonFXSim = pivot.GetSimState();
            talonFXSim.SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
        }
    }

    void read_inputs() {
        ctre::phoenix6::BaseStatusSignal::RefreshAll( roller_vel, roller_current, roller_voltage, pivot_pos, pivot_vel, pivot_current );
    }

    units::degree_t get_position() {
        return pivot_pos.GetValue();
    }

    void handle_states() {
        using enum state;

        if( current_state != prev_state ) {
            state_timer.Restart();
        }
        prev_state = current_state;

        frc::SmartDashboard::PutNumber( "intake_intent", (int)current_intent );

        if( current_state != ZEROING ) {
            if( current_intent == intention::FORCE_STOW ) {
                current_state = STOW;
            } else if( current_intent == intention::SUCC ) {
                current_state = SUCC;
            } else if( current_intent == intention::VOMIT ) {
                current_state = VOMIT;
            } else if( shooter::wants_ballz() ) {
                if( current_state != PERIODIC_SPRING_DOWN ) {
                    current_state = SPRING;
                }
            } else if( current_intent == intention::IDLE ) {
                current_state = DEPLOY_IDLE;
            }
        }

        switch( current_state ) {
            case ZEROING: {
                is_stalling.calculate( units::math::abs( pivot_vel.GetValue() ) < 1_deg_per_s && units::math::abs( pivot_current.GetValue() ) > 40_A );
                if( is_stalling || frc::RobotBase::IsSimulation() ) {
                    pivot.SetPosition( k_intake_deployed - 5_deg );
                    current_state = DEPLOY_IDLE;
                }
            } break;

            case SPRING: {
                if( state_timer.Get() > 1.1_s && frc::DriverStation::IsAutonomous() ) {
                    current_state = PERIODIC_SPRING_DOWN;
                }
            } break;

            case PERIODIC_SPRING_DOWN: {
                if( pivot_pos.GetValue() < k_intake_deployed + 10_deg ) {
                    current_state = SPRING;
                }
            } break;

            default: {
            } break;
        }

        frc::SmartDashboard::PutString( "intake/intention", magic_enum::enum_name(current_intent) );
        frc::SmartDashboard::PutString( "intake/state", magic_enum::enum_name(current_state) );
    }

    static void set_pivot_angle( units::degree_t angle ) {
        pivot.SetControl( arm_position_request.WithPosition( angle ).WithVelocity( 300_deg_per_s ) );
    }

    static void set_roller_speed( double speed ) {
        roller_left.SetControl( roller_openloop.WithOutput( 12_V * speed ) );
    }

    void set_outputs() {
        using enum state;

        if( !enabled || !dash_toggle_enable ) {
            pivot.StopMotor();
            roller_left.StopMotor();
            roller_right.StopMotor();
            return;
        }

        switch( current_state ) {

            case ZEROING: {
                pivot.SetControl( zero_request );
                set_roller_speed( k_intake_roller_push_hopper_speed );
            } break;

            case STOW: {
                set_pivot_angle( k_intake_hardstop );
                roller_left.StopMotor();
            } break;

            case DEPLOY_IDLE: {
                set_pivot_angle( k_intake_deployed );
                roller_left.StopMotor();
            } break;

            case SUCC: {
                set_pivot_angle( k_intake_deployed );
                set_roller_speed( k_intake_succ_speed );
            } break;

            case VOMIT: {
                set_pivot_angle( k_intake_deployed );
                set_roller_speed( k_intake_vomit_speed );
            } break;

            case SPRING: {
                pivot.SetControl( arm_spring_req );
                roller_left.SetControl( roller_jostle_req );
            } break;

            case PERIODIC_SPRING_DOWN: {
                set_pivot_angle( k_intake_deployed );
                set_roller_speed( k_intake_roller_push_hopper_speed );
            } break;
        }
        roller_right.SetControl( roller_follow );
    }


    void disable() {
        enabled = false;
    }
    void enable() {
        enabled = true;
    }

    void set_intention( intention intent ) {
        using enum intention;

        current_intent = intent;
        switch( intent ) {
            default:
                break;
        }
    }

    void hardstop_zero() {
        pivot.SetPosition( k_intake_hardstop );
    }

    void auto_zero() {
        current_state = state::ZEROING;
        is_stalling.calculate( false ); // reset
    }

    state intake_get_state() {
        return current_state;
    }

    void sim_periodic() {
        auto& talonFXSim = pivot.GetSimState();

        talonFXSim.SetSupplyVoltage( frc::RobotController::GetBatteryVoltage() );

        auto motorVoltage = talonFXSim.GetMotorVoltage();

        m_motorSimModel.SetInputVoltage(motorVoltage);
        m_motorSimModel.Update( 10_ms );

        talonFXSim.SetRawRotorPosition( cfg::intake::pivot_config.Feedback.SensorToMechanismRatio * m_motorSimModel.GetAngularPosition());
        talonFXSim.SetRotorVelocity( cfg::intake::pivot_config.Feedback.SensorToMechanismRatio * m_motorSimModel.GetAngularVelocity());
    }

}
