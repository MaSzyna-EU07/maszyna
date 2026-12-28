/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the lights of a vehicle and the signals they make

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "world/Traction.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"
#include "vehicle/dynamic/internal.h"


void TDynamicObject::SetLights() {
    using enum VehicleEnd;
    auto const isfrontcaboccupied { physics->CabOccupied() * DirectionGet() >= 0 };
	int const automaticmarkers { physics->CabActive == 0 && physics->InactiveCabFlag & activation::redmarkers
								? light::redmarker_left + light::redmarker_right : 0 };
    auto const lightpos { physics->LightsPos() - 1 };
    ByEnd<int> const cablights {
        automaticmarkers > 0 ? automaticmarkers : physics->Lights[ front ][ lightpos ],
        automaticmarkers > 0 ? automaticmarkers : physics->Lights[ rear ][ lightpos ] };
    // the custom position keeps the lights lit at coupled ends as well
    auto const ignorecouplings { physics->LightsPos() == 18 };
    auto *vehicle { GetFirstDynamic( physics->CabOccupied() >= 0 ? front : rear, Coupling::control ) };
    while( vehicle != nullptr ) {
        // set lights on given side if there's no coupling with another vehicle, turn them off otherwise
        auto const iscoupled { [ vehicle, ignorecouplings ]( VehicleEnd const Side ) {
            return false == ignorecouplings
                && vehicle->physics->Couplers[ Side ].CouplingFlag.HasAny(Coupling::coupler)
                && vehicle->physics->Neighbours[ Side ].vehicle != nullptr; } };
        auto const lights { lights_programmer::vehicle_lights(
            cablights, isfrontcaboccupied, vehicle->iDirection, { iscoupled( front ), iscoupled( rear ) } ) };
        vehicle->RaLightsSet( lights.head, lights.rear );
        vehicle = isfrontcaboccupied ? vehicle->Next(Coupling::control) : vehicle->Prev(Coupling::control);
    }
};

void TDynamicObject::RaLightsSet(int head, int rear)
{ // turns on the lights at the front and at the rear,
    // depending on the direction
    // of the vehicle
    if (!physics)
        return; // may be missing at the beginning
    if (rear == ( light::redmarker_left | light::redmarker_right | light::rearendsignals ) )
    { // at the end of a train it has to be settled whether
        // there is an active locomotive there
        // EN57 may have no end signs on the inner side of a car
        if (physics->Power > 1.0 // if it has driving power
         && !physics->DirActive) // if no direction is set
        { // with both the lights and the end signs, settle whether it is active
            // e.g. a cold locomotive will have the end signs and not the lights
            rear = light::rearendsignals; // metal plates
            // this should depend on the battery of the vehicle being on
        }
        if( rear == ( light::redmarker_left | light::redmarker_right | light::rearendsignals ) ) { // if both are still possible
            if( iInventory[
                iDirection ?
                    VehicleEnd::rear :
                    VehicleEnd::front ] & ( light::redmarker_left | light::redmarker_right ) ) {
                // does it have any red lights on the given side
                rear = light::redmarker_left | light::redmarker_right; // two red lights
            }
            else {
                rear = light::rearendsignals; // metal plates
            }
        }
    }
    // depending on the direction of the vehicle in the consist
    if( head >= 0 ) {
        auto const vehicleend { iDirection > 0 ? VehicleEnd::front : VehicleEnd::rear };
        physics->SetLitLights( vehicleend, head & iInventory[vehicleend] );
        // the dimming and the high beam switches of the driver, as SetLightDimmings() has them
        SetLightDimmings();

    }
    if( rear >= 0 ) {
        auto const vehicleend{ iDirection > 0 ? VehicleEnd::rear : VehicleEnd::front };
        physics->SetLitLights( vehicleend, rear & iInventory[vehicleend] );
    }
};

void TDynamicObject::SetLightDimmings()
{
	if (Controller == Humandriver)
	{

		auto const dps{physics->currentDimPosition()};

		// by default
		HighBeamLights = false;
		DimHeadlights = false;

		// obsługa OFF: the headlights at the end of the active cab, as RaLightsSet() picks them: A at the front, B at the rear
		auto const off{lights_programmer::ends_off({HeadlightsAoff, HeadlightsBoff}, dps.isOff, CabEnd(physics->CabActive))};
		HeadlightsAoff = off[VehicleEnd::front];
		HeadlightsBoff = off[VehicleEnd::rear];

		// dimmed lights
		DimHeadlights = dps.isDimmed;

		// high beam
		if (dps.isHighBeam)
		{
			HighBeamLights = true;
		}
	}
}

bool TDynamicObject::has_signal_pc1_on() const {

    auto const vehicleend { iDirection > 0 ? VehicleEnd::front : VehicleEnd::rear };
    auto const equippedlights { iInventory[ vehicleend ] };
    auto const pattern { equippedlights & ( light::headlight_left | light::headlight_right | light::headlight_upper ) };
    auto const patternfallback { equippedlights & ( light::auxiliary_left | light::auxiliary_right | light::headlight_upper ) };
    auto const hasauxiliarylights { ( equippedlights & ( light::auxiliary_left | light::auxiliary_right ) ) != 0 };
    auto const activelights { physics->LitLights()[ vehicleend ] };

    return (pattern != 0 && activelights == pattern) || (hasauxiliarylights && activelights == patternfallback) ||
	       (pattern == 0 && patternfallback == 0 && activelights == light::rearendsignals); // pc4
}

bool TDynamicObject::has_signal_pc2_on() const {

    auto const vehicleend { iDirection > 0 ? VehicleEnd::front : VehicleEnd::rear };
    auto const equippedlights { iInventory[ vehicleend ] };
    auto const pattern { equippedlights & ( light::redmarker_left | light::headlight_right | light::headlight_upper ) };
    auto const patternfallback { equippedlights & ( light::redmarker_left | light::auxiliary_right | light::headlight_upper ) };
    auto const hasauxiliarylights { ( equippedlights & ( light::auxiliary_left | light::auxiliary_right ) ) != 0 };
    auto const activelights { physics->LitLights()[ vehicleend ] };

    return activelights == pattern || (hasauxiliarylights && activelights == patternfallback);
}

bool TDynamicObject::has_signal_pc5_on() const {

    auto const vehicleend { iDirection > 0 ? VehicleEnd::rear : VehicleEnd::front };
    auto const equippedlights { iInventory[ vehicleend ] };
    auto const pattern { equippedlights & ( light::redmarker_left | light::redmarker_right ) };
    auto const patternfallback { equippedlights & light::rearendsignals };
    auto const activelights { physics->LitLights()[ vehicleend ] };

    return (pattern != 0 && activelights == pattern) || (patternfallback != 0 && activelights == patternfallback);
}

bool TDynamicObject::has_signal_on( VehicleEnd const Side, int const Pattern ) const {
    return physics->LitLights()[Side] == (Pattern & iInventory[Side]);
}

TDimension const &TDynamicObject::Dimensions() const {
    return physics->Dim;
}

double TDynamicObject::Speed() const {
    return physics->V();
}

int TDynamicObject::ActiveCab() const {
    return physics->CabActive;
}

int TDynamicObject::OccupiedCab() const {
    return physics->CabOccupied();
}

bool TDynamicObject::wiperMaskByCab() const {
    return physics::Wipers::MaskByCab( static_cast<int>( dWiperPos.size() ), physics->wipers.config.cabWipers );
}

int TDynamicObject::WiperMaskCab() const {
    if( false == wiperMaskByCab() ) {
        return ActiveCab();
    }
    // the masks are those of the cab drawn, the one the crew is in: with CabWipers its wipers, whether it is driven from or not
    auto const occupied { OccupiedCab() };
    return ( occupied != 0 ) ? occupied : ActiveCab();
}

double TDynamicObject::WiperAngle( int const Wiper ) const {
    return physics->wipers.Angle( Wiper );
}

std::array<int, 4> TDynamicObject::WiperMaskChannels( int const Cab ) const {
    auto const count { static_cast<int>( dWiperPos.size() ) };
    std::array<int, 4> channels {};
    for( auto channel { 0 }; channel < 4; ++channel ) {
        channels[ channel ] = physics::Wipers::MaskChannelWiper( channel, count, Cab, physics->wipers.config.cabWipers );
    }
    return channels;
}

float TDynamicObject::CompartmentLightIntensity() const {
    return physics->CompartmentLights.intensity;
}

double TDynamicObject::CouplerAdapterHeight( VehicleEnd const End ) const {
    return physics->Couplers[ End ].adapter_height;
}

double TDynamicObject::CouplerAdapterLength( VehicleEnd const End ) const {
    return physics->Couplers[ End ].adapter_length;
}

void TDynamicObject::ExhaustScales( float &Velocity, float &Opacity ) const {
    Opacity = static_cast<float>(physics->diesel.fill);
    if (physics->EngineType == TEngineType::DieselElectric)
    {
        if (physics->diesel.spinningUp == true)
        {
            Velocity = static_cast<float>(0.38*(((physics->enrot)/2)*0.5));
        }
        else
        {
            Velocity = static_cast<float>((((physics->enrot)/60)*0.6) * (physics->EnginePower *0.03));
        }
    }
}

bool TDynamicObject::LowVoltagePowered() const {
    return ( true == physics->lowVoltage.Is24vAvailable() ) || ( true == physics->lowVoltage.Is110vAvailable() );
}

bool TDynamicObject::CarriesHeadlights() const {
    auto constexpr headlights { light::headlight_left | light::headlight_right | light::headlight_upper };
    return physics->CategoryFlag == 1 // trains only
        && ( ( LightList( VehicleEnd::front ) | LightList( VehicleEnd::rear ) ) & headlights ) != 0;
}

int TDynamicObject::LightsSwitchedOn( VehicleEnd const End ) const {
    return physics->LitLights()[ End ];
}

double TDynamicObject::HeadlightsMultiplier() const {
    if( DimHeadlights && !HighBeamLights ) { return physics->dimMultiplier; } // dimmed only
    if( !DimHeadlights && !HighBeamLights ) { return physics->normMultiplier; } // normal
    if( DimHeadlights && HighBeamLights ) { return physics->highDimMultiplier; } // dimmed high beam
    return physics->highMultiplier; // ordinary high beam
}

glm::vec3 TDynamicObject::HeadlightsColor() const {
    return {
        static_cast<float>(physics->refR) / 255.0f,
        static_cast<float>(physics->refG) / 255.0f,
        static_cast<float>(physics->refB) / 255.0f };
}
