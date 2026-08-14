#pragma once

#include <dave/ctre_common.hpp>
#include <dave/units_common.hpp>
#include <dave/math.hpp>
#include <dave/swerve/swerve_config.hpp>
#include <dave/pid.hpp>

#include "constants.hpp"


namespace cfg {

    ctre::phoenix6::CANBus canivore{ "canivore" };
    ctre::phoenix6::CANBus rio{ "rio" };

    constexpr int can_front_left_drive  = 2;
    constexpr int can_front_left_steer  = 1;
    constexpr int can_front_left_cancoder  = 11;

    constexpr int can_back_left_drive  = 4;
    constexpr int can_back_left_steer  = 3;
    constexpr int can_back_left_cancoder  = 12;

    constexpr int can_back_right_drive  = 6;
    constexpr int can_back_right_steer  = 5;
    constexpr int can_back_right_cancoder  = 13;

    constexpr int can_front_right_drive  = 8;
    constexpr int can_front_right_steer  = 7;
    constexpr int can_front_right_cancoder  = 14;

    constexpr int can_pigeon = 10;

    constexpr int can_candle = 50;

    constexpr int can_intake_pivot = 17;
    constexpr int can_intake_roller_left = 18;
    constexpr int can_intake_roller_right = 19;

    constexpr int can_dye_master = 20;
    constexpr int can_dye_slave = 21;

    constexpr int can_crt_little = 22;
    constexpr int can_crt_big = 23;
    constexpr int can_turret = 24;
    constexpr int can_hood = 25;
    constexpr int can_flywheel_master = 26;
    constexpr int can_flywheel_slave = 27;


    using namespace ctre::phoenix6::configs;

    bool is_comp = true;

    namespace intake {

        TalonFXConfiguration pivot_config = TalonFXConfiguration{}
            .WithSlot0( Slot0Configs{}
                .WithKP( 200 )
            )
            .WithSlot1( Slot1Configs{}
                .WithKP( 110 )
                .WithKD( 30 )
            )
            .WithMotionMagic( MotionMagicConfigs{}
                .WithMotionMagicAcceleration( 8_tr_per_s_sq )
                .WithMotionMagicCruiseVelocity( 1.5_tps )
            )
            .WithCurrentLimits( CurrentLimitsConfigs{}
                .WithStatorCurrentLimit( 120_A )
            )
            .WithFeedback( FeedbackConfigs{}
                .WithSensorToMechanismRatio( (36.0 / 12.0) * (30.0 / 15.0) * (60.0 / 18.0) * (36.0 / 9.0) )
            )
            .WithSoftwareLimitSwitch( SoftwareLimitSwitchConfigs{}
                .WithForwardSoftLimitEnable( true )
                .WithReverseSoftLimitEnable( true )
                .WithForwardSoftLimitThreshold( k_intake_hardstop )
                .WithReverseSoftLimitThreshold( k_intake_deployed )
            )
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::Clockwise_Positive )
            )
        ;

        TalonFXConfiguration left_roller_config = TalonFXConfiguration{}
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::CounterClockwise_Positive )
            )
            .WithOpenLoopRamps( OpenLoopRampsConfigs{}
                .WithVoltageOpenLoopRampPeriod( 200_ms )
            )
            .WithCurrentLimits( CurrentLimitsConfigs{}
                .WithSupplyCurrentLimit( 30_A )
                .WithStatorCurrentLimit( 65_A )
            )
        ;

        TalonFXConfiguration right_roller_config = left_roller_config
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::Clockwise_Positive )
            )
        ;
    }

    namespace dye {

        TalonFXConfiguration motor_config = TalonFXConfiguration{}
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::CounterClockwise_Positive )
            )
            .WithSlot0( Slot0Configs{}
                .WithKP( 200 )
            )
            .WithTorqueCurrent( TorqueCurrentConfigs{}
                .WithPeakForwardTorqueCurrent( 80_A )
                .WithPeakReverseTorqueCurrent( -80_A )
            )
            .WithMotionMagic( MotionMagicConfigs{}
                .WithMotionMagicJerk( 670_tr_per_s_cu )
                .WithMotionMagicAcceleration( 67_tr_per_s_sq )
            )
            .WithCurrentLimits( CurrentLimitsConfigs{}
                .WithSupplyCurrentLimit( 30_A )
                .WithStatorCurrentLimit( 80_A )
            )
            .WithFeedback( FeedbackConfigs{}
                .WithSensorToMechanismRatio( (60.0 / 16.0) * (60.0 / 18.0) * (84.0 / 24.0) )
            )
        ;

    }


    namespace shooter {

        TalonFXConfiguration owl_config = TalonFXConfiguration{}
            .WithSlot0( Slot0Configs{}
                .WithKP( 167.0 )
                .WithKD( 0.167 )
                .WithKV( 5.867 + 1.67 )
                .WithKS( 0.39 )
            )
            .WithCurrentLimits( CurrentLimitsConfigs{}
                .WithSupplyCurrentLimit( 40_A )
                .WithStatorCurrentLimit( 80_A )
            )
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::Clockwise_Positive )
            )
            .WithFeedback( FeedbackConfigs{}
                .WithSensorToMechanismRatio( (220.0 / 24.0) * (60.0 / 9.0) )
            )
            .WithSoftwareLimitSwitch( SoftwareLimitSwitchConfigs{}
                .WithForwardSoftLimitEnable( true )
                .WithReverseSoftLimitEnable( true )
                .WithForwardSoftLimitThreshold( k_owl_max )
                .WithReverseSoftLimitThreshold( k_owl_min )
            )
        ;

        TalonFXConfiguration lower_flywheel_config = TalonFXConfiguration{}
            .WithSlot0( Slot0Configs{}
                .WithKP( 67 )
                .WithKG( 10 )
                .WithKV( 1 )
            )
            .WithTorqueCurrent( TorqueCurrentConfigs{}
                .WithPeakForwardTorqueCurrent( 100_A )
                .WithPeakReverseTorqueCurrent( -15_A )
            )
            .WithCurrentLimits( CurrentLimitsConfigs{}
                .WithSupplyCurrentLimit( 50_A )
            )
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::CounterClockwise_Positive )
            )
            .WithFeedback( FeedbackConfigs{}
                .WithSensorToMechanismRatio( 20.0 / 16.0 )
            )
        ;

        TalonFXConfiguration upper_flywheel_config = lower_flywheel_config
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::Clockwise_Positive )
            )
        ;

        TalonFXConfiguration hood_config = TalonFXConfiguration{}
            .WithSlot0( Slot0Configs{}
                .WithKP( 80.0 )
                .WithKD( 0.067 )
            )
            .WithCurrentLimits( CurrentLimitsConfigs{}
                .WithSupplyCurrentLimit( 40_A )
                .WithStatorCurrentLimit( 80_A )
            )
            .WithMotorOutput( MotorOutputConfigs{}
                .WithInverted( InvertedValue::Clockwise_Positive )
            )
            .WithFeedback( FeedbackConfigs{}
                .WithSensorToMechanismRatio( (160.0 / 10.0) * (24.0 / 12.0) )
            )
            .WithSoftwareLimitSwitch( SoftwareLimitSwitchConfigs{}
                .WithForwardSoftLimitEnable( true )
                .WithReverseSoftLimitEnable( true )
                .WithForwardSoftLimitThreshold( k_hood_max )
                .WithReverseSoftLimitThreshold( k_hood_min )
            )
        ;
    }


    namespace swerve {
        pid_config heading_snap_cfg = {
            .slot0{ .kGain = 1.967, .kI = 0.0, .kD = 0.0467, .kV = 0.12 },
            .continuous = true, .min_input = -PI, .max_input = PI
        };

        pid_config pid_to_point_cfg = {
            .slot0{ .kGain = 2.5, .kI = 0.0, .kD = 0.02 },
            .slot1{ .kGain = 1.4, .kI = 0.0, .kD = 0.105 }
        };

        swerve_cfg<4> lowlevel_cfg = {
            .hardware_cfg = rectangle_frame_x60( MK5_R1, 25.25_in, 18.25_in, 
                ctre::phoenix6::configs::MountPoseConfigs{}
                    .WithMountPoseYaw( -90_deg ),
                17.5_mps_sq, // peak accel
                1000_deg_per_s_sq // peak accel
            ),
            .tuning_cfg = swerve_tuning_cfg{
                .drive_current_limits = ctre::phoenix6::configs::CurrentLimitsConfigs{}
                    .WithStatorCurrentLimit( 120_A ),
                .steer_current_limits = ctre::phoenix6::configs::CurrentLimitsConfigs{}
                    .WithStatorCurrentLimit( 120_A )
                    .WithSupplyCurrentLimit( 60_A )
                    .WithSupplyCurrentLowerLimit( 40_A ),
                .steerKP = 100.67,
                .steerKD = 0.0,
                .steerKV = 3.267,
                .wheel_k = 1.0,
                .antiskew = 0.067,
                .coupling_kF = 0.0_V,
                .max_coupling_output = 0.0_V,
                .gyro_trim = ctre::phoenix6::configs::GyroTrimConfigs{}
                    .WithGyroScalarZ( -2 ),
            },
            .software_cfg = rectangle_frame(
                canivore,
                // FRONT LEFT
                swerve_module_cfg{
                    .steer_id = can_front_left_steer,
                    .drive_id = can_front_left_drive,
                    .cancoder_id = can_front_left_cancoder,
                    .steer_invert = false,
                    .drive_invert = true,
                    .cancoder_invert = false,
                    .cancoder_magnet_offset = -0.169677734375_tr
                },
                // BACK LEFT
                swerve_module_cfg{
                    .steer_id = can_back_left_steer,
                    .drive_id = can_back_left_drive,
                    .cancoder_id = can_back_left_cancoder,
                    .steer_invert = false,
                    .drive_invert = true,
                    .cancoder_invert = false,
                    .cancoder_magnet_offset = -0.07080078125_tr
                },
                // BACK RIGHT
                swerve_module_cfg{
                    .steer_id = can_back_right_steer,
                    .drive_id = can_back_right_drive,
                    .cancoder_id = can_back_right_cancoder,
                    .steer_invert = false,
                    .drive_invert = true,
                    .cancoder_invert = false,
                    .cancoder_magnet_offset = 0.272216796875_tr
                },
                // FRONT RIGHT
                swerve_module_cfg{
                    .steer_id = can_front_right_steer,
                    .drive_id = can_front_right_drive,
                    .cancoder_id = can_front_right_cancoder,
                    .steer_invert = false,
                    .drive_invert = true,
                    .cancoder_invert = false,
                    .cancoder_magnet_offset = 0.3193359375_tr
                },
                can_pigeon,
                true // pro licensed
            )
        };
    }


    void prac_bot_configs() {
        is_comp = false;

        // practice bot has different swerve cancoder magnet offsets:
        swerve::lowlevel_cfg.software_cfg.module_cfgs[0].cancoder_magnet_offset = -0.169677734375_tr; // front left
        swerve::lowlevel_cfg.software_cfg.module_cfgs[1].cancoder_magnet_offset = -0.07080078125_tr; // back left
        swerve::lowlevel_cfg.software_cfg.module_cfgs[2].cancoder_magnet_offset = 0.272216796875_tr; // back right
        swerve::lowlevel_cfg.software_cfg.module_cfgs[3].cancoder_magnet_offset = 0.3193359375_tr; // front right

        // // example: reconfiguring pid for smth:
        // swerve::heading_snap_cfg.slot0.kGain = 1;
        // // example: practice bot has different swerves? pls no
        // swerve::lowlevel_cfg.hardware_cfg.type = MK4_L1;
    }
};
