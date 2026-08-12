#pragma once

#include <frc/Timer.h>
#include <frc/DriverStation.h>
#include <frc/smartdashboard/SmartDashboard.h>

#include "dave/units_common.hpp"

namespace hub_timer {

    constexpr units::second_t auton_start = 0_s, auton_end = 20_s,
                            teleop_start = auton_end + 4_s,
                            transition_end = teleop_start + 10_s,
                            shift_1_end = transition_end + 25_s,
                            shift_2_end = shift_1_end + 25_s,
                            shift_3_end = shift_2_end + 25_s,
                            shift_4_end = shift_3_end + 25_s,
                            match_end = shift_4_end + 30_s;

    constexpr units::second_t prefire = 1.5_s;

    static units::second_t fpga_match_start = 0_s;
    static bool has_game_specific_message = false;
    static frc::DriverStation::Alliance auton_winner, DAVE = frc::DriverStation::Alliance::kRed;
    static bool we_won_auton = true;

    void auton_init() {
        fpga_match_start = frc::Timer::GetFPGATimestamp();
    }

    void tele_init() {
        fpga_match_start = frc::Timer::GetFPGATimestamp() - teleop_start;
    }

    bool is_hub_active( units::second_t lookahead=0_s ) {
        if( !has_game_specific_message ) {
            return true;
        }

        units::second_t match_time = frc::Timer::GetFPGATimestamp() - fpga_match_start + lookahead;

        if( match_time < transition_end ) {
            return true;
        } else if( match_time < shift_1_end ) {
            return !we_won_auton;
        }  else if( match_time < shift_2_end ) {
            return we_won_auton;
        }  else if( match_time < shift_3_end ) {
            return !we_won_auton;
        }  else if( match_time < shift_4_end ) {
            return we_won_auton;
        } else {
            return true;
        }
    }

    bool should_score() {
        return !has_game_specific_message || is_hub_active() || is_hub_active( prefire );
    }

    bool should_prerev_to_score() {
        return !has_game_specific_message || is_hub_active( prefire + 1_s );
    }

    bool should_pass() {
        return !has_game_specific_message || ( !is_hub_active() && !is_hub_active( 6_s + prefire ) );
    }

    units::second_t time_left_in_shift() {
        units::second_t match_time = frc::Timer::GetFPGATimestamp() - fpga_match_start;

        if( match_time < transition_end ) {
            return transition_end - match_time;
        } else if( match_time < shift_1_end ) {
            return shift_1_end - match_time;
        }  else if( match_time < shift_2_end ) {
            return shift_2_end - match_time;
        }  else if( match_time < shift_3_end ) {
            return shift_3_end - match_time;
        }  else if( match_time < shift_4_end ) {
            return shift_4_end - match_time;
        } else {
            return match_end - match_time;
        }
        return 0_s;
    }

    void periodic() {
        std::string msg = frc::DriverStation::GetGameSpecificMessage();

        if( msg == "R" ) {
            auton_winner = frc::DriverStation::Alliance::kRed;
            has_game_specific_message = true;
        } else if( msg == "B" ) {
            auton_winner = frc::DriverStation::Alliance::kBlue;
            has_game_specific_message = true;
        }

        frc::SmartDashboard::PutBoolean( "has_game_specific_message", has_game_specific_message );

        auto alliance = frc::DriverStation::GetAlliance();
        if( alliance.has_value() ) {
            DAVE = alliance.value();
        }

        we_won_auton = ( DAVE == auton_winner );

        frc::SmartDashboard::PutNumber( "shift timer", time_left_in_shift().value() );
    }

}