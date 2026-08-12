#pragma once

#include <frc/smartdashboard/SmartDashboard.h>
#include <networktables/StructTopic.h>
#include <frc/geometry/Pose3d.h>

#include <magic_enum/magic_enum.hpp>

#include "dave/ctre_common.hpp"
#include "dave/units_common.hpp"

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
        PRE_SCORE,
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
    shotmap pass_shotmap{ k_flywheel_radius, k_pass_shotmap, k_pass_shotmap_trim };

    // STATE
    static intention current_intention = intention::AUTO;
    static state current_state = state::IDLE;
    bool swerve_is_flat = true;
    units::radian_t cached_owl_target = 0_deg;

    // DASHBOARD
    preference tuning_rpm{ "shooter/tuning rpm", 1500 };
    preference tuning_hood_angle{ "shooter/tuning hood angle", 70 };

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
            k_flywheel_moi,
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

        if( swerve::is_flat( 10_deg ) ) {
            swerve_is_flat = true;
        }
        if( !swerve::is_flat( 15_deg ) ) {
            swerve_is_flat = false;
        }
    }

    units::degree_t get_owl_angle() {
        return owl_pos.GetValue();
    }

    units::degree_t get_hood_angle() {
        return hood_pos.GetValue();
    }

    units::revolutions_per_minute_t get_flywheel_rpm() {
        return flywheel_speed.GetValue();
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
                vec2 me = swerve::get_vec2();
                vec2 me_in_300_ms = me + swerve::get_field_speeds().xy_output * 0.3;

                bool swerve_in_scoring_zone = !k_neutral_zone.contains( me ) && ( k_hub - me ).length_squared() < 6.1 * 6.1;
                bool should_score = hub_timer::should_score() && swerve_in_scoring_zone;
                bool should_pass = hub_timer::should_pass() && !swerve_in_scoring_zone && !frc::DriverStation::IsAutonomous();
                // hopefully we can score... if none of the other ICKY conditions hit...

                if( k_trenches.contains_line( me, me_in_300_ms ) ) {
                    current_state = should_score ? state::STOW : state::IDLE;
                } else if( swerve_in_scoring_zone && should_score ) {
                    current_state = state::SCORE;
                } else if( !swerve_in_scoring_zone && should_pass ) {
                    current_state = state::PASS;
                } else if( swerve_in_scoring_zone && hub_timer::should_prerev_to_score() ) {
                    current_state = state::PRE_SCORE;
                } else {
                    current_state = frc::DriverStation::IsAutonomous() ? state::PRE_SCORE : state::IDLE;
                }
            } break;

            case intention::MANUAL: {
                // TODO
                current_state = state::STOW;
            } break;
        }

        frc::SmartDashboard::PutString( "shooter/intention", magic_enum::enum_name(current_intention) );
        frc::SmartDashboard::PutString( "shooter/state", magic_enum::enum_name(current_state) );

        swerve::sotm_throttle = ( current_state == state::PRE_SCORE || current_state == state::SCORE );
    }

    static shotmap& select_shotmap() {
        switch( current_state ) {
            case state::PASS:
                return pass_shotmap;
            case state::STOW:
            case state::SCORE:
            case state::PRE_SCORE:
            default:
                return hub_shotmap;
        }
    }

    static vec3 get_dashboard_shot() {
        units::radians_per_second_t speed = units::revolutions_per_minute_t{ tuning_rpm };
        vec2 shot{ speed.value() * k_flywheel_radius.value(), units::degree_t{ tuning_hood_angle } };
        return vec3{ shot.x, 0, shot.y };
    }

    // robot-relative 3d ball exit velocity
    vec3 calculate_shot( vec2 target ) {
        vec2 swerve_pos = swerve::get_vec2();
        vec2 diff = target - swerve_pos;

        vec3 the_shot = 
            // get_dashboard_shot()
            select_shotmap().get_shot( units::meter_t{ diff.length() } )
            .rotated_around_z( diff.theta() - swerve::get_heading() );

        // TODO tilt compensation (very hard to do in sim)

        // SOTM - TODO make it different for passing?
        vec3 swerve_speeds = swerve::get_chassis_speeds().xy_output + swerve::get_estimated_acceleration().xy_output * 0.1;
        double rpm_drop_scalar = 0.9;
        the_shot *= rpm_drop_scalar;
        the_shot -= swerve_speeds * 1.15;
        the_shot /= rpm_drop_scalar;
        // TODO prevent the turret from trying to shoot backwards? idk maybe not, it does kinda work tho...

        return the_shot;
    }

    bool wants_ballz() {
        return ( current_state == state::SCORE || current_state == state::PASS )
            && swerve_is_flat
            && get_flywheel_rpm() > 1000_rpm
            && units::math::abs( cached_owl_target - get_owl_angle() ) < 90_deg;
    }

    void sim_set_flywheel_rpm( units::revolutions_per_minute_t flywheel_rpm ) {
        flywheel_sim_model.SetAngularVelocity( -flywheel_rpm );
    }

    static nt::StructPublisher<frc::Pose3d> tttarget = nt::NetworkTableInstance::GetDefault()
        .GetStructTopic<frc::Pose3d>( "tttarget" ).Publish();

    void handle_shot_output( vec2 target, bool stow_hood_override, bool idle_flywheel_override ) {
        frc::SmartDashboard::PutNumber( "shooter/target_dist", ( swerve::get_vec2() - target ).length() / 0.0254 );
        tttarget.Set( frc::Pose3d{ vec3{ target, current_state == state::SCORE ? 2 : 0.05 }.t(), frc::Rotation3d{ 0_deg, -90_deg, 0_deg } } );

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
        cached_owl_target = target_theta;

        vec2 shot_2d{ the_shot.xy().length(), the_shot.z };
        auto target_hood_theta = shot_2d.theta();
        hood.SetControl( hood_request.WithPosition( stow_hood_override ? units::radian_t{k_hood_max} : target_hood_theta ) );

        frc::SmartDashboard::PutBoolean( "out of hood range", ( target_hood_theta > k_hood_max || target_hood_theta < k_hood_min ) );
        auto v = 0_deg;
        if( target_hood_theta > k_hood_max ) {
            v = target_hood_theta - k_hood_max;
        } else if( target_hood_theta < k_hood_min ) {
            v = k_hood_min - target_hood_theta;
        }
        frc::SmartDashboard::PutNumber( "hood overrequest", v.value() );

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
                // TODO passing destination
                vec2 pass_point = k_pass_point_1;
                vec2 option2 = k_pass_point_2;
                vec2 me = swerve::get_vec2();
                if( std::abs( option2.y - me.y ) < std::abs( pass_point.y - me.y ) ) {
                    pass_point = option2;
                }
                handle_shot_output( pass_point, false, false );
            } break;

            case state::SCORE:
            case state::PRE_SCORE: {
                handle_shot_output( k_hub, false, false );
            } break;
        }

        flywheel_slave.SetControl( flywheel_follow );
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

        frc::SmartDashboard::PutNumber( "flywheel_sim_rpm", units::revolutions_per_minute_t{flywheel_sim_model.GetAngularVelocity()}.value() );

    }

}