#pragma once

#include <random> // for ball sim

#include "dave/ctre_common.hpp"
#include "dave/units_common.hpp"

#include "ballz_sim.hpp"

#include "dave/preferences.hpp"

#include "dave/shotmap.hpp"

#include "config.hpp"
#include "constants.hpp"

#include "dave/oi.hpp"

#include "hub_timer.hpp"

namespace shooter {

    enum class intention {
        FORCE_STOW, // for passing under trench
        FORCE_IDLE,
        AUTO,
        MANUAL,
    };

    enum class state {
        IDLE, // hood down + flywheel slow
        STOW, // hood down + flywheel reving for shot
        PASS, // passing
        SCORE, // scoring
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
    static auto &hood_pos = hood.GetPosition( false );
    static auto &flywheel_speed = flywheel_master.GetVelocity( false );

    // CONTROL REQUESTS
    static auto owl_request = PositionVoltage{ 0_deg }
        .WithSlot( 0 )
        .WithEnableFOC( true );
    static auto hood_request = PositionVoltage{ 0_deg }
        .WithSlot( 0 )
        .WithEnableFOC( true );
    static auto flywheel_idle_request = TorqueCurrentFOC{ 5_A }
        .WithMaxAbsDutyCycle( 0.4 );
    static auto flywheel_bangbang_request = VelocityTorqueCurrentFOC{ 0_rpm };
    static auto flywheel_follow = StrictFollower{ flywheel_master.GetDeviceID() };

    shotmap hub_shotmap{ k_flywheel_radius, k_hub_shotmap, k_hub_shotmap_trim };

    // STATE
    static intention current_intention = intention::AUTO;
    static state current_state = state::IDLE;
    bool wants_balls = false;

    // SIM
    double owl_gear = cfg::shooter::owl_config.Feedback.SensorToMechanismRatio;
    double hood_gear = cfg::shooter::hood_config.Feedback.SensorToMechanismRatio;
    double flywheel_gear = cfg::shooter::lower_flywheel_config.Feedback.SensorToMechanismRatio;
    frc::sim::DCMotorSim owl_sim_model{
        frc::LinearSystemId::DCMotorSystem(
            frc::DCMotor::KrakenX44FOC(1),
            0.0403_kg_sq_m,
            owl_gear
        ),
        frc::DCMotor::KrakenX44FOC(1)
    };
    frc::sim::DCMotorSim hood_sim_model{
        frc::LinearSystemId::DCMotorSystem(
            frc::DCMotor::KrakenX44FOC(1),
            0.005_kg_sq_m,
            hood_gear
        ),
        frc::DCMotor::KrakenX44FOC(1)
    };
    frc::sim::DCMotorSim flywheel_sim_model{
        frc::LinearSystemId::DCMotorSystem(
            frc::DCMotor::KrakenX44FOC(2),
            0.0024_kg_sq_m,
            flywheel_gear
        ),
        frc::DCMotor::KrakenX44FOC(2)
    };

    void init() {
        configure( owl, cfg::shooter::owl_config );
        configure( hood, cfg::shooter::hood_config );
        configure( flywheel_master, cfg::shooter::lower_flywheel_config );
        configure( flywheel_slave, cfg::shooter::upper_flywheel_config );

        if( frc::RobotBase::IsSimulation() ) {
            auto& owl_talonFXSim = owl.GetSimState();
            owl_talonFXSim.SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );

            auto& hood_talonFXSim = hood.GetSimState();
            hood_talonFXSim.SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );

            auto& wheel_talonFXSim = flywheel_master.GetSimState();
            wheel_talonFXSim.SetMotorType( ctre::phoenix6::sim::TalonFXSimState::MotorType::KrakenX44 );
        }
    }

    void set_intention( intention intent ) {
        current_intention = intent;
    }

    void read_inputs() {
        ctre::phoenix6::BaseStatusSignal::RefreshAll( owl_pos, hood_pos, flywheel_speed );


    }

    units::degree_t get_owl_angle() {
        return owl_pos.GetValue();
    }

    units::degree_t get_hood_angle() {
        return hood_pos.GetValue();
    }

    units::meters_per_second_t get_flywheel_speed() {
        return units::radians_per_second_t{ flywheel_speed.GetValue() } * k_flywheel_radius / 1_rad;
    }

    void handle_states() {
        switch( current_intention ) {
            case intention::FORCE_STOW: {
                current_state = state::STOW;
            } break;

            case intention::FORCE_IDLE: {
                current_state = state::IDLE;
            } break;

            case intention::AUTO: {
                // hopefully we can score... if none of the other ICKY conditions hit...
                current_state = state::SCORE;

                vec2 me = swerve::get_vec2();
                if( k_trenches.contains_line( me, me + swerve::get_field_speeds().xy_output * 0.3 ) ) {
                    current_state = state::STOW;
                    frc::SmartDashboard::PutBoolean( "DUCK", true );
                } else {
                    frc::SmartDashboard::PutBoolean( "DUCK", false );
                }
                // if( frc::RobotBase::IsAutonomous() && )
                // big logic needs to happen here, could end up with IDLE or PASS or STOW based on swerve position, hub timer, etc.
                
            } break;

            case intention::MANUAL: {
                // TODO
                current_state = state::STOW;
            } break;
        }
    }

    // robot-relative 3d ball exit velocity
    vec3 calculate_shot( vec2 target ) {
        vec2 swerve_pos = swerve::get_vec2();
        vec2 diff = target - swerve_pos;

        vec3 shotmap_shot;
        switch( current_state ) {
            case state::STOW:
            case state::SCORE: {
                shotmap_shot = hub_shotmap.get_shot( units::meter_t{ diff.length() } );
            } break;
            case state::PASS: {
                shotmap_shot = hub_shotmap.get_shot( units::meter_t{ diff.length() } ); // TODO make passing shotmap
            } break;
            default: {
            }break;
        }

        vec2 xy_shot = ( diff.hat() * shotmap_shot.x ).rotated_by( -swerve::get_heading() );
        // todo tilt compensation

        vec3 the_shot = vec3{ xy_shot.x, xy_shot.y, shotmap_shot.z };

        // SOTM - TODO make it different for passing?
        vec3 swerve_speeds = swerve::get_chassis_speeds().xy_output + swerve::get_estimated_acceleration().xy_output * 0.2;
        double rpm_drop_scalar = 0.9;
        the_shot *= rpm_drop_scalar;
        double sotm_fudge = 1.25;
        the_shot -= swerve_speeds * sotm_fudge;
        the_shot /= rpm_drop_scalar;

        return the_shot;
    }

    bool wants_ballz() {
        if( current_state == state::STOW || current_state == state::IDLE ) {
            // unecessary but easy on the eyes
            return false;
        }
        bool swerve_in_scoring_zone = !k_neutral_zone.contains( swerve::get_vec2() ) && ( k_hub - swerve::get_vec2() ).length_squared() < 6 * 6;
        bool should_score = current_state == state::SCORE && hub_timer::should_score() && swerve_in_scoring_zone;
        bool should_pass = ( current_state == state::PASS && hub_timer::should_pass() ) && !swerve_in_scoring_zone;
        return ( should_score || should_pass ) && swerve::is_flat( 10_deg );
    }

    units::revolutions_per_minute_t random_rpm_drop() {
        int min = 50;
        int max = 150;

        // Formula for inclusive bounds [min, max]
        int random_num = min + std::rand() % (max - min + 1);

        return units::revolutions_per_minute_t{ (double)random_num };
    }

    void sim_launch_ball() {
        vec2 shot2d{ get_flywheel_speed().value(), get_hood_angle() };
        vec2 shot_from_top = vec2{ shot2d.x, get_owl_angle() + swerve::get_heading() };

        vec3 shot_field_space = vec3{ shot_from_top.x, shot_from_top.y, shot2d.y };

        sim_shoot_ball( vec3{ swerve::get_vec2(), 0.45 }, shot_field_space * 0.8 + swerve::get_field_speeds().xy_output );

        flywheel_sim_model.SetAngularVelocity( flywheel_sim_model.GetAngularVelocity() +  random_rpm_drop() ); // rpm drop is backwards because velocity is negative for some reason
    }

    void handle_shot_output( vec2 target, bool stow_hood_override, bool idle_flywheel_override ) {
        vec3 the_shot = calculate_shot( target );

        auto target_theta = the_shot.xy().theta();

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

        vec2 perp = ( swerve::get_vec2() - target ).rotated_by( 90_deg );
        auto ff = 0.0;//swerve::get_field_speeds().xy_output.projected_onto( perp ).length() / perp.length();
        owl.SetControl( owl_request.WithPosition( target_theta ).WithVelocity( -swerve::get_heading_rate() + units::radians_per_second_t{ ff } ) );

        vec2 shot_2d{ the_shot.xy().length(), the_shot.z };
        hood.SetControl( hood_request.WithPosition( stow_hood_override ? units::radian_t{k_hood_max} : shot_2d.theta() ) );

        if( idle_flywheel_override ) {
            flywheel_master.SetControl( flywheel_idle_request );
        } else {
            flywheel_master.SetControl( flywheel_bangbang_request.WithVelocity( units::meters_per_second_t{ the_shot.length() } * 1_rad / k_flywheel_radius ) );
        }
    }

    void set_outputs() {

        switch( current_state ) {
            case state::IDLE: {
                handle_shot_output( k_hub, true, true );
            } break;

            case state::STOW: {
                handle_shot_output( k_hub, true, false );
            } break;

            case state::PASS: {
                handle_shot_output( k_hub, true, false );
            } break;

            case state::SCORE: {
                handle_shot_output( k_hub, false, false );
            } break;
        }

        flywheel_slave.SetControl( flywheel_follow );

        static int delay = 10;
        --delay;
        if( delay <= 0 && wants_ballz() ) {
            delay = std::rand() % 5 + 5;
            sim_launch_ball();
        }
    }

    static void handle_sim( TalonFX &talon, frc::sim::DCMotorSim &sim_model, double gearing ) {
        auto& talonFXSim = talon.GetSimState();

        talonFXSim.SetSupplyVoltage( frc::RobotController::GetBatteryVoltage() );

        auto motorVoltage = talonFXSim.GetMotorVoltage();

        sim_model.SetInputVoltage(motorVoltage);
        sim_model.Update( 10_ms );

        talonFXSim.SetRawRotorPosition( gearing * sim_model.GetAngularPosition());
        talonFXSim.SetRotorVelocity( gearing * sim_model.GetAngularVelocity());
    }

    void sim_periodic() {

        handle_sim( owl, owl_sim_model, owl_gear );
        handle_sim( hood, hood_sim_model, hood_gear );
        handle_sim( flywheel_master, flywheel_sim_model, flywheel_gear );

    }

}