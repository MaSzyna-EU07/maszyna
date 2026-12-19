/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/station.h"

#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "physics/vehicle.h"

namespace simulation {

basic_station Station;

}

namespace {

// what kind of a stop the current station is, shared by all vehicles of the consist
struct StopKind {
    bool firststop;
    bool laststop;
    bool maintenancestop;
    double stationsizemodifier;
    int platform;
};

// exchanges load of a single vehicle; returns: time needed for the exchange, or 0 if the vehicle takes no part in it
float
exchangeVehicleLoad( TDynamicObject &Vehicle, StopKind const &Stop ) {

    auto &parameters { *Vehicle.physics };
    auto const laststop { Stop.laststop };
    auto const firststop { Stop.firststop };
    auto const maintenancestop { Stop.maintenancestop };
    auto const stationsizemodifier { Stop.stationsizemodifier };

    if( parameters.Doors.range == 0.f ) { return 0.f; }

    if( parameters.LoadType.name.empty() ) {
        // (try to) set the cargo type for empty cars
        parameters.SetLoadAmount(0.f); // safety measure against edge cases
        parameters.AssignLoad( "passengers" );
        parameters.ComputeMass();
    }

    if( parameters.LoadType.name != "passengers" ) { return 0.f; }

    // NOTE: for the time being we're doing simple, random load change calculation
    // TODO: exchange driven by station parameters and time of the day
    auto unloadcount = static_cast<int>( [&parameters, laststop, firststop, maintenancestop, stationsizemodifier]() -> float {
        if( parameters.DamageFlag.HasAll(VehicleDamage::derailed) || laststop ) {
            return parameters.LoadAmount(); }
        if( firststop || maintenancestop ) {
            return 0; }
        return std::min<float>(
            parameters.LoadAmount(),
            static_cast<float>(Random( parameters.MaxLoad() * 0.15f * stationsizemodifier )) ); }() );
    auto loadcount = static_cast<int>( [&parameters, laststop, maintenancestop, stationsizemodifier]() -> double {
        if( parameters.DamageFlag.HasAll(VehicleDamage::derailed) || laststop || maintenancestop ) {
            return 0; }
        return Random( parameters.MaxLoad() * 0.15f * stationsizemodifier ); }() );
    if( true == firststop ) {
        // larger group at the initial station
        loadcount *= 2;
    }

    if( unloadcount > 0 || loadcount > 0 ) {

        Vehicle.LoadExchange( unloadcount, loadcount, Stop.platform );
        return Vehicle.LoadExchangeTime();
    }
    return 0.f;
}

} // namespace

// exchanges load with consist attached to specified vehicle, operating on specified schedule
double
basic_station::update_load( TDynamicObject *First, Mtable::TTrainParameters const &Schedule, int const Platform ) const {

    // TODO: filter out maintenance stops when determining first and last stop
    auto const firststop { Schedule.StationIndex == 1 };
    auto const laststop { Schedule.StationIndex == Schedule.StationCount };
    // HACK: determine whether current station is a (small) stop from the presence of "po" at the name end
    auto const stationname { Schedule.TimeTable[ Schedule.StationIndex ].StationName };
    auto const stationequipment { Schedule.TimeTable[ Schedule.StationIndex ].StationWare };
    auto const trainstop {stationname.ends_with("po") || contains( stationequipment, "po" ) };
    auto const maintenancestop { ( contains( stationequipment, "pt" ) ) };
    // train stops exchange smaller groups than regular stations
    // NOTE: this is crude and unaccurate, but for now will do
    auto const stationsizemodifier { ( trainstop ? 1.0 : 2.0 ) };
    StopKind const stop { firststop, laststop, maintenancestop, stationsizemodifier, Platform };
    // go through all vehicles and update their load
    // NOTE: for the time being we limit ourselves to passenger-carrying cars only
    auto exchangetime { 0.f };

    auto *vehicle { First };
    while( vehicle != nullptr ) {

        exchangetime = std::max( exchangetime, exchangeVehicleLoad( *vehicle, stop ) );
        vehicle = vehicle->Next();
    }

    return exchangetime;
}
