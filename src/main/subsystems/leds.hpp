#pragma once

#include "config.hpp"

#include <ctre/phoenix6/CANdle.hpp>


namespace leds {

    using ctre::phoenix6::signals::RGBWColor;
    using namespace ctre::phoenix6::controls;

    enum state {
        FIRE,
        RAINBOW,
        OFF
    };

    state s = state::FIRE;

    ctre::phoenix6::hardware::CANdle candle{ cfg::can_candle, cfg::canivore };

    RainbowAnimation rainbow{ 0, 20 };
    FireAnimation fire{ 0, 20 };
    SolidColor off = SolidColor{ 0, 20 }
        .WithColor( RGBWColor{ 0, 100, 0 } );

    void init() {
        candle.GetConfigurator().Apply( ctre::phoenix6::configs::CANdleConfiguration{}
            .WithLED( ctre::phoenix6::configs::LEDConfigs{}
                .WithStripType( ctre::phoenix6::signals::StripTypeValue::GRB )
                .WithLossOfSignalBehavior( ctre::phoenix6::signals::LossOfSignalBehaviorValue::DisableLEDs )
            )
            .WithCANdleFeatures( ctre::phoenix6::configs::CANdleFeaturesConfigs{}
            )
        );
    }

    void set_outputs() {
        switch( s ) {
            case FIRE: {
                candle.SetControl( fire );
            } break;
            case RAINBOW: {
                candle.SetControl( rainbow );
            } break;
            case OFF: {
                candle.SetControl( off );
            } break;
        }
    }

}
