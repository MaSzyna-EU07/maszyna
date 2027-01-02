/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "utilities/globalsimulation.h"
#include "utilities/utilities.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>

void
TController::hint( driver_hint const Value, hintpredicate const &Predicate, float const Predicateparameter ) {

    if( Predicate( Predicateparameter ) ) { return; }
    // check already recorded hints, if there's a match update it instead of adding a new one
    for( auto &hint : m_hints ) {
        if( std::get<driver_hint>( hint ) == Value ) {
            std::get<float>( hint ) = Predicateparameter;
            return; // done, can bail out early
        }
    }
    m_hints.emplace_back( Value, Predicate, Predicateparameter );
}

void
TController::update_hints() {

    m_hints.remove_if(
        []( auto const &Hint ) {
            return std::get<hintpredicate>(Hint)(std::get<float>(Hint)); } );
}

void
TController::remove_hint( driver_hint const Value ) {

    m_hints.remove_if(
        [Value]( auto const &Hint ) {
            return std::get<driver_hint>(Hint) == Value; } );
}

void
TController::remove_train_brake_hints() {
    using enum driver_hint;

    remove_hint( trainbrakesetpipeunlock );
    remove_hint( trainbrakerelease );
    remove_hint( trainbrakeapply );
    remove_hint( brakingforcedecrease );
    remove_hint( brakingforceincrease );
    remove_hint( brakingforcesetzero );
    remove_hint( brakingforcelap );
}

void
TController::remove_master_controller_hints() {
    using enum driver_hint;

    remove_hint( mastercontrollersetidle );
    remove_hint( mastercontrollersetseriesmode );
    remove_hint( mastercontrollersetzerospeed );
    remove_hint( mastercontrollersetreverserunlock );
    remove_hint( tractiveforcedecrease );
    remove_hint( tractiveforceincrease );
    remove_hint( bufferscompress );
}

void
TController::remove_reverser_hints() {
    using enum driver_hint;

    remove_hint( directionforward );
    remove_hint( directionbackward );
    remove_hint( directionother );
    remove_hint( directionnone );
}

namespace {

// the operations of the driver the cues call which are private to it; cue_action() names them, as only a member of the
// driver can
struct DriverOperations {
    void ( TController::*zeroSpeed )( bool );
    bool ( TController::*decSpeed )( bool );
    bool ( TController::*incSpeed )();
    void ( TController::*brakeLevelSet )( double );
    bool ( TController::*brakeLevelAdd )( double );
    bool ( TController::*decBrake )();
    bool ( TController::*incBrake )();
    void ( TController::*lapBrake )();
    void ( TController::*zeroLocalBrake )();
    int ( TController::*orderDirectionChange )( int, physics::Vehicle * );
    void ( TController::*zeroDirection )();
    void ( TController::*lights )( int, int );
};

// what the driver knows of the whole consist
struct ConsistState {
    bool isBraked;
    bool isCharged;
    bool isAnyLineBreakerOpen;
    bool isAnyLineBreakerClosed;
    bool isAnyConverterEnabled;
    bool isAnyConverterExplicitlyEnabled;
    bool isHeatingTemperatureTooLow;
    double shade;
};

// the driver as a cue sees it: the vehicles it works on, and its state at this moment. a hint waiting for its condition
// gets a new one each time the condition is checked
struct CueContext {
    TController &driver;
    DriverOperations const &operations;
    TDynamicObject *vehicle; // the driver sits in
    physics::Vehicle *occupied;
    physics::Vehicle *controlling;
    physics::Vehicle *pantographUnit;
    double &brakeHandlePosition;
    double &brakeTime;
    TBrakeSystem brakeSystem;
    bool isPneumaticBrakeForced;
    bool isReady;
    ConsistState consist;
    int directionOrder;
    float exchangeTime;
    double accelerationDesired;
    double acceleration;
    double warningDuration;

    void zeroSpeed() const { ( driver.*operations.zeroSpeed )( false ); }
    void decSpeed() const { ( driver.*operations.decSpeed )( false ); }
    void incSpeed() const { ( driver.*operations.incSpeed )(); }
    void brakeLevelSet( double const level ) const { ( driver.*operations.brakeLevelSet )( level ); }
    bool brakeLevelAdd( double const change ) const { return ( driver.*operations.brakeLevelAdd )( change ); }
    bool decBrake() const { return ( driver.*operations.decBrake )(); }
    bool incBrake() const { return ( driver.*operations.incBrake )(); }
    void lapBrake() const { ( driver.*operations.lapBrake )(); }
    void zeroLocalBrake() const { ( driver.*operations.zeroLocalBrake )(); }
    void orderDirectionChange( int const direction ) const { ( driver.*operations.orderDirectionChange )( direction, occupied ); }
    void zeroDirection() const { ( driver.*operations.zeroDirection )(); }
    void lights( int const head, int const rear ) const { ( driver.*operations.lights )( head, rear ); }
};

// hints which exclude one another, taken back together
enum class HintGroup {
    none,
    trainBrake,
    masterController,
    reverser
};

// the hints a cue takes back, a few at most
struct HintList {
    std::array<driver_hint, 5> hints{};
    std::size_t count{ 0 };

    constexpr std::span<driver_hint const> get() const { return std::span{ hints }.first( count ); }
};

template <typename... Hints_>
constexpr HintList
listOf( Hints_ const... hints ) {
    return { { hints... }, sizeof...( hints ) };
}

struct HintCue {
    driver_hint hint;
    void ( *act )( CueContext const &, float ) { nullptr }; // what the ai does; none where it has nothing to do
    bool ( *isTakenOverFromHuman )( CueContext const & ) { nullptr }; // whether it's done for a human driver as well; none if never
    HintGroup takesBackGroup{ HintGroup::none };
    HintList takesBack{};
    bool ( *isMet )( CueContext const &, float ) { nullptr }; // the condition the hint waits for; none for a cue without a hint
    float ( *parameter )( CueContext const &, float ) { nullptr }; // the parameter of the hint, from that of the cue; none for 0
    bool ( *isHintGiven )( CueContext const & ) { nullptr }; // whether the vehicle has what the hint is about; none for always
};

float
sameParameter( CueContext const &, float const parameter ) {

    return parameter;
}

// converter, motor blowers, pumps and pantographs

void
converterOn( CueContext const &cue, float ) {

    cue.occupied->ConverterSwitch( true );
    // the local switch of the converter too, where the line contactors wait for the vehicle's own converter
    // (LineContactorsInterlock): left off by the human driver, that vehicle would never take power
    cue.vehicle->for_each(
        Coupling::control,
        []( TDynamicObject * Vehicle ) {
            auto *vehicle { Vehicle->physics };
            if( vehicle->LineContactorsHeldByLocalConverterSwitch() ) {
                vehicle->converter.SetLocalSwitch(true); } } );
}

template <VehicleEnd End_>
void
motorBlowersOn( CueContext const &cue, float ) {

    cue.occupied->MotorBlowersSwitchOff( false, End_ );
    cue.occupied->MotorBlowersSwitch( true, End_ );
}

template <VehicleEnd End_>
bool
areMotorBlowersOn( CueContext const &cue, float ) {

    auto const &device { cue.occupied->MotorBlowers[ End_ ] };
    return device.start_type != start_t::manual || (device.is_enabled == true && device.is_disabled == false);
}

template <VehicleEnd End_>
bool
isPantographValveOn( CueContext const &cue, float const parameter ) {

    return cue.pantographUnit->pantographs[ End_ ].valve.is_active == true || (parameter > 0 && cue.occupied->Vel > parameter);
}

bool
isOilPumpOn( CueContext const &cue, float ) {

    auto const &device { cue.occupied->OilPump };
    return device.start_type != start_t::manual || device.is_enabled == true || device.is_active == true || cue.occupied->lineBreaker.IsClosed();
}

bool
isWaterPumpOn( CueContext const &cue, float ) {

    auto const &device { cue.controlling->WaterPump };
    return device.start_type != start_t::manual || (device.is_enabled == true && device.is_disabled == false) || device.is_active == true;
}

// whether a device switched by hand is off
bool
isDeviceOff( physics::basic_device const &device ) {

    return device.start_type != start_t::manual || (device.is_enabled == false && device.is_active == false);
}

bool
isPantographPressureSufficient( CueContext const &cue, float ) {

    auto required{4.2};
    if (cue.driver.is_emu()) {
        required = (cue.pantographUnit->pantographAir.IsPressureLockActive() ? 4.6 : 2.6);
    }
    return cue.pantographUnit->pantographAir.Pressure() >= required;
}

// hand brake

bool
isHandBrakeAt( CueContext const &cue, int const position ) {

    auto const &brakes { cue.occupied->brakes };
    return brakes.config.localKind != TLocalBrake::ManualBrake || brakes.config.hasHandBrake == false || brakes.HandBrakePosition() == position;
}

// master controller

void
setIdle( CueContext const &cue, float ) {

    auto *controlling { cue.controlling };
    while( controlling->RList[controlling->MainCtrlPos()].Mn == 0
        && controlling->IncMainCtrl(1) ) {
        // all work is done in the loop header
    }
}

void
setSeriesMode( CueContext const &cue, float ) {

    auto *controlling { cue.controlling };
    if( controlling->RList[ controlling->MainCtrlPos() ].Bn <= 1 ) { return; }
    // limit yourself to series mode
    if( controlling->ScndCtrlPos() ) {
        controlling->DecScndCtrl( 2 );
    }
    while( controlling->RList[controlling->MainCtrlPos()].Bn > 1
        && controlling->DecMainCtrl(1) ) {
        // all work is performed in the header
    }
}

void
unlockReverser( CueContext const &cue, float ) {

    while( false == cue.controlling->EIMDirectionChangeAllow()
        && cue.controlling->DecMainCtrl(1) ) {
        // all work is done in the loop header
    }
}

float
decreasedTractiveForce( CueContext const &cue, float ) {

    // the counterpart of increasedBrakingForce(): lower by 5%, and by 5 N at least
    auto const force { std::abs( cue.controlling->Ft() ) };
    return static_cast<float>(std::max(
        0.0,
        std::min(
            force * 0.95,
            force - 5.0 ) ));
}

bool
isTractiveForceSufficient( CueContext const &cue, float ) {

    if( cue.accelerationDesired <= EU07_AI_NOACCELERATION
     || (false == cue.isReady && false == cue.occupied->ShuntMode)
     || cue.accelerationDesired - cue.acceleration <= 0.05 ) {
        return true;
    }
    return cue.occupied->EIMCtrlType > 0 ?
        cue.controlling->EimicReal() >= 1.0 :
        cue.controlling->IsScndCtrlMaxPowerPos() && cue.controlling->IsMainCtrlMaxPowerPos();
}

// train brake

bool
isHandleAt( CueContext const &cue, int const function ) {

    return is_equal(cue.occupied->brakes.HandlePositionSmooth(), cue.occupied->brakes.driverValve->GetPos(function), 0.2);
}

// the force of the ep brake kept as it is, with the handle in the position which holds it. asked for in ordinary driving as well,
// where there's nothing to hold
bool
isEpBrakeHeld( CueContext const &cue, float ) {

    auto const &valve { cue.occupied->brakes.driverValve };
    if( false == valve->TimeEP
     || is_equal( valve->GetPos( bh_EPR ), valve->GetPos( bh_EPN ), 0.1 ) ) {
        // the force is set by the angle of the handle, or held with a button
        return true;
    }
    if( cue.occupied->brakes.HandlePositionSmooth() >= valve->GetPos( bh_MB ) - 0.5 ) {
        // the train is braked with the pipe: the position which holds the ep brake would fill it and let the brake go
        return true;
    }
    auto const isBraking { cue.consist.isBraked || cue.occupied->EpForce > 0.0 };
    return false == isBraking || isHandleAt( cue, bh_EPN );
}

void
unlockPipe( CueContext const &cue, float ) {

    auto const unlockPosition { cue.occupied->brakes.pipeLock.unlockHandlePosition };
    if( unlockPosition == -3 ) { return; }
    while( cue.brakeHandlePosition >= unlockPosition
        && cue.brakeLevelAdd(-1) ) {
        // all work is done in the header
    }
}

bool
isPipeUnlocked( CueContext const &cue, float ) {

    auto const unlockPosition { cue.occupied->brakes.pipeLock.unlockHandlePosition };
    return unlockPosition == -3 || cue.brakeHandlePosition == unlockPosition;
}

bool
isTrainBrakeReleased( CueContext const &cue, float ) {

    auto const &brakes { cue.occupied->brakes };
    return isHandleAt( cue, bh_RP ) || (brakes.driverValve->Time && brakes.driverValve->GetCP() > brakes.config.pipeHighPressure - 0.05);
}

void
applyTrainBrake( CueContext const &cue, float ) {

    // za radą yB ustawiamy pozycję 3 kranu (ruszanie kranem w innych miejscach powino zostać wyłączone)
    if( cue.brakeSystem == TBrakeSystem::ElectroPneumatic && false == cue.isPneumaticBrakeForced ) {
        cue.occupied->BrakeLevelSet( cue.occupied->brakes.driverValve->GetPos( bh_EPB ) );
    }
    else {
        cue.brakeHandlePosition = 3;
    }
}

// sets the optional delay between brake adjustments
void
delayBrake( CueContext const &cue, bool const hasBrakeChanged, float const delay ) {

    if( hasBrakeChanged && delay > 0 ) {
        cue.brakeTime = delay;
    }
}

void
decreaseBrakingForce( CueContext const &cue, float const parameter ) {

    delayBrake( cue, cue.decBrake(), parameter );
}

void
increaseBrakingForce( CueContext const &cue, float const parameter ) {

    delayBrake( cue, cue.incBrake(), parameter );
}

void
releaseBrakes( CueContext const &cue, float ) {

    while( true == cue.decBrake() ) {
        // all work is done in the loop condition
    }
}

float
decreasedBrakingForce( CueContext const &cue, float ) {

    return static_cast<float>( 0.95 * std::abs( cue.controlling->Fb() ) ); // keep hint until 5% decrease
}

float
increasedBrakingForce( CueContext const &cue, float ) {

    auto const force { std::abs( cue.controlling->Fb() ) };
    return static_cast<float>(std::max(
        0.0,
        std::max(
            force * 1.05,
            force + 5.0 ) ));
}

// independent brake

void
applyIndependentBrake( CueContext const &cue, float ) {

    if( cue.occupied->brakes.IndependentPosition() >= 1.0 ) { return; }
    cue.occupied->IncLocalBrakeLevel( LocalBrakePosNo );
    if (cue.occupied->EIMCtrlEmergency()) {
        cue.occupied->DecLocalBrakeLevel(1);
    }
}

float
appliedIndependentBrakePosition( CueContext const &cue, float ) {

    return static_cast<float>( LocalBrakePosNo - ( cue.occupied->EIMCtrlEmergency() ? 1 : 0 ) ) / LocalBrakePosNo;
}

// the driver of an Elf isn't told to use a brake which does nothing there and has no lever in the cab (eu07/maszyna#555)
bool
hasActingIndependentBrake( CueContext const &cue ) {

    return cue.occupied->IndependentBrakeActs();
}

// doors

bool
isConductorOpeningDoors( CueContext const &cue ) {

    return cue.vehicle->physics->Doors.open_control == control_t::conductor;
}

template <VehicleSide Side_, bool State_>
void
operateDoors( CueContext const &cue, float ) {

    cue.vehicle->physics->OperateDoors( Side_, State_ );
}

template <VehicleSide Side_, bool State_>
bool
isAnyDoorOpen( CueContext const &cue, float ) {

    return cue.driver.ConsistDoorsOpen()[ Side_ ] == State_;
}

template <VehicleSide Side_, bool State_>
void
permitDoors( CueContext const &cue, float ) {

    cue.vehicle->physics->PermitDoors( Side_, State_ );
}

template <VehicleSide Side_, bool State_>
bool
isAnyDoorPermitActive( CueContext const &cue, float ) {

    return cue.driver.ConsistDoorPermits()[ Side_ ] == State_;
}

// whether the vehicle has no departure signal the driver has to work by hand
bool
isDepartureSignalNotManual( CueContext const &cue ) {

    return cue.occupied->Doors.has_warning == false || cue.occupied->Doors.has_autowarning == true;
}

// lights of the coaches

template <bool State_>
void
switchConsistLights( CueContext const &cue, float ) {

    cue.occupied->CompartmentLightsSwitch( State_ );
    cue.occupied->CompartmentLightsSwitchOff( false == State_ );
}

bool
areConsistLightsOn( CueContext const &cue, float ) {

    auto const &device { cue.occupied->CompartmentLights };
    return Global.fLuminance * cue.consist.shade > 0.40 || device.start_type != start_t::manual || (device.is_enabled == true && device.is_disabled == false) || device.is_active == true;
}

bool
areConsistLightsOff( CueContext const &cue, float ) {

    return Global.fLuminance * cue.consist.shade < 0.35 || isDeviceOff( cue.occupied->CompartmentLights );
}

// coupling adapters, on the first vehicle of the consist

TCoupling const &
frontVehicleCoupler( CueContext const &cue, float const parameter ) {

    return cue.driver.Vehicle( VehicleEnd::front )->physics->Couplers[ static_cast<int>( parameter ) ];
}

// lamps

// whether the ends of the consist show the given lamps, the head pattern at its front and the rear one at its end
bool
hasSignalsOn( CueContext const &cue, int const head, int const rear ) {

    auto const activeend { cue.occupied->CabActive >= 0 ? VehicleEnd::front : VehicleEnd::rear };
    auto const consistfront { cue.occupied->DirActive >= 0 ? VehicleEnd::front : VehicleEnd::rear };
    return cue.driver.Vehicle( consistfront )->has_signal_on( activeend, head )
        && cue.driver.Vehicle( Opposite( consistfront ) )->has_signal_on( Opposite( activeend ), rear );
}

void
showTb1( CueContext const &cue, float ) {

    // HACK: the 'front' and 'rear' of the consist is determined by current consist direction
    // since direction shouldn't affect Tb1 light configuration, we 'counter' this behaviour by virtually swapping end vehicles
    if( cue.occupied->DirActive >= 0 ) { cue.lights( light::headlight_right, light::headlight_left ); }
    else                               { cue.lights( light::headlight_left, light::headlight_right ); }
}

bool
isTrainmanForPc5( CueContext const &cue ) {

    return Global.AITrainman && false == cue.driver.Vehicle( VehicleEnd::rear )->is_connected( cue.vehicle, Coupling::control );
}

using enum driver_hint;

constexpr auto cues { std::to_array<HintCue>( {
    // battery
    { .hint = batteryon,
      .act = []( CueContext const &cue, float ) { cue.occupied->BatterySwitch( true ); },
      .takesBack = listOf( batteryoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->lowVoltage.config.batteryStart != start_t::manual || cue.occupied->lowVoltage.Is24vAvailable() == true; } },
    { .hint = batteryoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->BatterySwitch( false ); },
      .takesBack = listOf( batteryon ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->lowVoltage.config.batteryStart != start_t::manual || cue.occupied->lowVoltage.Is24vAvailable() == false; } },
    // cab
    { .hint = cabactivation,
      .act = []( CueContext const &cue, float ) {
          if( cue.occupied->lowVoltage.Is24vAvailable() ) {
              cue.occupied->CabActivisation();
              cue.driver.CheckVehicles();
          } },
      .takesBack = listOf( cabdeactivation ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->AutomaticCabActivation || cue.occupied->IsCabMaster(); } },
    { .hint = cabdeactivation,
      .act = []( CueContext const &cue, float ) { cue.occupied->CabDeactivisation(); },
      .takesBack = listOf( cabactivation ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->AutomaticCabActivation || (cue.occupied->CabMaster() == false && cue.occupied->CabActive == 0); } },
    // radio
    { .hint = radioon,
      .act = []( CueContext const &cue, float ) { cue.occupied->SetRadio(true); },
      .takesBack = listOf( radiooff ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->Radio() == true; } },
    { .hint = radiofuseon,
      .act = []( CueContext const &cue, float ) { cue.occupied->SetRadioFuse(true); },
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->RadioFuse() == true; } },
    { .hint = radiochannel,
      .act = []( CueContext const &cue, float const channel ) { cue.driver.SetRadioChannel( static_cast<int>( channel ) ); },
      .isMet = []( CueContext const &cue, float const channel ) { return cue.driver.RadioChannel() == static_cast<int>( channel ); },
      .parameter = sameParameter },
    { .hint = radiooff,
      .act = []( CueContext const &cue, float ) { cue.occupied->SetRadio(false); },
      .takesBack = listOf( radioon ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->Radio() == false; } },
    // oil pump
    { .hint = oilpumpon,
      .act = []( CueContext const &cue, float ) { cue.occupied->OilPumpSwitch( true ); },
      .takesBack = listOf( oilpumpoff ),
      .isMet = isOilPumpOn },
    { .hint = oilpumpoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->OilPumpSwitch( false ); },
      .takesBack = listOf( oilpumpon ),
      .isMet = []( CueContext const &cue, float ) { return isDeviceOff( cue.occupied->OilPump ); } },
    // fuel pump
    { .hint = fuelpumpon,
      .act = []( CueContext const &cue, float ) { cue.occupied->FuelPumpSwitch( true ); },
      .takesBack = listOf( fuelpumpoff ),
      .isMet = []( CueContext const &cue, float ) {
          auto const &device { cue.occupied->FuelPump };
          return device.start_type != start_t::manual || device.is_enabled == true || device.is_active == true; } },
    { .hint = fuelpumpoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->FuelPumpSwitch( false ); },
      .takesBack = listOf( fuelpumpon ),
      .isMet = []( CueContext const &cue, float ) { return isDeviceOff( cue.occupied->FuelPump ); } },
    // pantographs
    { .hint = pantographairsourcesetmain,
      .act = []( CueContext const &cue, float ) { cue.pantographUnit->pantographAir.ConnectToMainReservoir(true); },
      .takesBack = listOf( pantographairsourcesetauxiliary ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographAir.IsConnectedToMainReservoir() == true; } },
    { .hint = pantographairsourcesetauxiliary,
      .act = []( CueContext const &cue, float ) { cue.pantographUnit->pantographAir.ConnectToMainReservoir(false); },
      .takesBack = listOf( pantographairsourcesetmain ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographAir.IsConnectedToMainReservoir() == false; } },
    { .hint = pantographcompressoron,
      .act = []( CueContext const &cue, float ) { cue.pantographUnit->pantographAir.SwitchCompressor(true); },
      .takesBack = listOf( pantographcompressoroff ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographAir.IsCompressorRunning() == true; } },
    { .hint = pantographcompressoroff,
      .act = []( CueContext const &cue, float ) { cue.pantographUnit->pantographAir.SwitchCompressor(false); },
      .takesBack = listOf( pantographcompressoron ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographAir.IsCompressorRunning() == false; } },
    { .hint = pantographsvalveon,
      .act = []( CueContext const &cue, float ) { cue.occupied->OperatePantographsValve( operation_t::enable ); },
      .takesBack = listOf( pantographsvalveoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographAir.valve.is_active == true; } },
    { .hint = frontpantographvalveon,
      .act = []( CueContext const &cue, float ) { cue.occupied->OperatePantographValve( VehicleEnd::front, operation_t::enable ); },
      .takesBack = listOf( frontpantographvalveoff ),
      .isMet = isPantographValveOn<VehicleEnd::front>,
      .parameter = sameParameter },
    { .hint = frontpantographvalveoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->OperatePantographValve( VehicleEnd::front, operation_t::disable ); },
      .takesBack = listOf( frontpantographvalveon ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographs[VehicleEnd::front].valve.is_active == false; } },
    { .hint = rearpantographvalveon,
      .act = []( CueContext const &cue, float ) { cue.occupied->OperatePantographValve( VehicleEnd::rear, operation_t::enable ); },
      .takesBack = listOf( rearpantographvalveoff ),
      .isMet = isPantographValveOn<VehicleEnd::rear>,
      .parameter = sameParameter },
    { .hint = rearpantographvalveoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->OperatePantographValve( VehicleEnd::rear, operation_t::disable ); },
      .takesBack = listOf( rearpantographvalveon ),
      .isMet = []( CueContext const &cue, float ) { return cue.pantographUnit->pantographs[VehicleEnd::rear].valve.is_active == false; } },
    // converter
    { .hint = converteron,
      .act = converterOn,
      .takesBack = listOf( converteroff ),
      .isMet = []( CueContext const &cue, float ) { return cue.consist.isAnyConverterEnabled == true; } },
    { .hint = converteroff,
      .act = []( CueContext const &cue, float ) { cue.occupied->ConverterSwitch( false ); },
      .takesBack = listOf( converteron ),
      .isMet = []( CueContext const &cue, float ) { return cue.consist.isAnyConverterExplicitlyEnabled == false; } },
    // relays
    { .hint = primaryconverteroverloadreset,
      .act = []( CueContext const &cue, float ) { cue.occupied->RelayReset( relay_t::primaryconverteroverload ); },
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->converter.config.overloadRelayStart != start_t::manual || cue.occupied->converter.IsOverloaded() == false; } },
    { .hint = maincircuitgroundreset,
      .act = []( CueContext const &cue, float ) { cue.occupied->RelayReset( relay_t::maincircuitground ); },
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->protection.config.groundStart != start_t::manual || cue.occupied->protection.GroundHolds() == true; } },
    { .hint = tractionnmotoroverloadreset,
      .act = []( CueContext const &cue, float ) { cue.occupied->RelayReset( relay_t::tractionnmotoroverload ); },
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->FuseFlag == false; } },
    // line breaker
    { .hint = linebreakerclose,
      .act = []( CueContext const &cue, float ) { cue.occupied->MainSwitch( true ); },
      .takesBack = listOf( linebreakeropen ),
      .isMet = []( CueContext const &cue, float ) { return cue.consist.isAnyLineBreakerOpen == false; } },
    { .hint = linebreakeropen,
      .act = []( CueContext const &cue, float ) { cue.occupied->MainSwitch( false ); },
      .takesBack = listOf( linebreakerclose ),
      .isMet = []( CueContext const &cue, float ) { return cue.consist.isAnyLineBreakerClosed == false; } },
    // compressor
    { .hint = compressoron,
      .act = []( CueContext const &cue, float ) { cue.occupied->CompressorSwitch( true ); },
      .takesBack = listOf( compressoroff ),
      .isMet = []( CueContext const &cue, float ) { return cue.driver.ConsistCompressorEnabled() == true; } },
    { .hint = compressoroff,
      .act = []( CueContext const &cue, float ) { cue.occupied->CompressorSwitch( false ); },
      .takesBack = listOf( compressoron ),
      .isMet = []( CueContext const &cue, float ) { return cue.driver.ConsistCompressorExplicitlyEnabled() == false; } },
    // motor blowers
    { .hint = frontmotorblowerson,
      .act = motorBlowersOn<VehicleEnd::front>,
      .takesBack = listOf( frontmotorblowersoff ),
      .isMet = areMotorBlowersOn<VehicleEnd::front> },
    { .hint = rearmotorblowerson,
      .act = motorBlowersOn<VehicleEnd::rear>,
      .takesBack = listOf( rearmotorblowersoff ),
      .isMet = areMotorBlowersOn<VehicleEnd::rear> },
    // spring brake
    { .hint = springbrakeon,
      .act = []( CueContext const &cue, float ) { cue.occupied->SpringBrakeActivate( true ); },
      .takesBack = listOf( springbrakeoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->brakes.spring.activate == true; } },
    { .hint = springbrakeoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->SpringBrakeActivate( false ); },
      .takesBack = listOf( springbrakeon ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->brakes.spring.activate == false; } },
    // manual brake
    { .hint = manualbrakon,
      .act = []( CueContext const &cue, float ) { cue.occupied->IncManualBrakeLevel( ManualBrakePosNo ); },
      .takesBack = listOf( manualbrakoff ),
      .isMet = []( CueContext const &cue, float ) { return isHandBrakeAt( cue, ManualBrakePosNo ); } },
    { .hint = manualbrakoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->DecManualBrakeLevel( ManualBrakePosNo ); },
      .takesBack = listOf( manualbrakon ),
      .isMet = []( CueContext const &cue, float ) { return isHandBrakeAt( cue, 0 ); } },
    // master controller
    { .hint = mastercontrollersetidle,
      .act = setIdle,
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->RList[cue.controlling->MainCtrlPos()].Mn > 0; } },
    { .hint = mastercontrollersetseriesmode,
      .act = setSeriesMode,
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->RList[cue.controlling->MainCtrlPos()].Bn < 2; } },
    { .hint = mastercontrollersetzerospeed,
      .act = []( CueContext const &cue, float ) { cue.zeroSpeed(); },
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->IsMainCtrlNoPowerPos() && cue.controlling->IsScndCtrlNoPowerPos(); } },
    { .hint = mastercontrollersetreverserunlock,
      .act = unlockReverser,
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->EIMDirectionChangeAllow(); },
      .parameter = []( CueContext const &cue, float ) { return static_cast<float>(cue.controlling->MainCtrlMaxDirChangePos()); } },
    { .hint = tractiveforcedecrease,
      .act = []( CueContext const &cue, float ) { cue.decSpeed(); },
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float const force ) { return std::abs(cue.controlling->Ft()) <= force; },
      .parameter = decreasedTractiveForce },
    { .hint = tractiveforceincrease,
      .act = []( CueContext const &cue, float ) { cue.incSpeed(); },
      .takesBackGroup = HintGroup::masterController,
      // clear potentially remaining braking hints
      .takesBack = listOf( brakingforceincrease, trainbrakeapply, independentbrakeapply, manualbrakon, springbrakeon ),
      .isMet = isTractiveForceSufficient },
    { .hint = bufferscompress,
      .act = []( CueContext const &cue, float ) {
          if( std::abs( cue.controlling->Ft() ) < 50000.0 ) {
              cue.incSpeed();
          } },
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float ) { return std::abs(cue.controlling->Ft()) > 30.0 || false == cue.driver.order_current().HasAny(DriverOrder::disconnect); } },
    { .hint = secondcontrollersetzero,
      .act = []( CueContext const &cue, float ) { cue.controlling->DecScndCtrl( 2 ); },
      .takesBackGroup = HintGroup::masterController,
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->IsScndCtrlNoPowerPos(); } },
    // water pump, heater and circuits
    { .hint = waterpumpon,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterPumpSwitch( true ); },
      .takesBack = listOf( waterpumpoff ),
      .isMet = isWaterPumpOn },
    { .hint = waterpumpoff,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterPumpSwitch( false ); },
      .takesBack = listOf( waterpumpon ),
      .isMet = []( CueContext const &cue, float ) { return isDeviceOff( cue.controlling->WaterPump ); } },
    { .hint = waterpumpbreakeron,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterPumpBreakerSwitch( true ); },
      .takesBack = listOf( waterpumpbreakeroff ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->WaterPump.breaker == true; } },
    { .hint = waterpumpbreakeroff,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterPumpBreakerSwitch( false ); },
      .takesBack = listOf( waterpumpbreakeron ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->WaterPump.breaker == false; } },
    { .hint = waterheateron,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterHeaterSwitch( true ); },
      .takesBack = listOf( waterheateroff ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->WaterHeater.is_enabled == true; } },
    { .hint = waterheateroff,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterHeaterSwitch( false ); },
      .takesBack = listOf( waterheateron ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->WaterHeater.is_enabled == false; } },
    { .hint = waterheaterbreakeron,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterHeaterBreakerSwitch( true ); },
      .takesBack = listOf( waterheaterbreakeroff ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->WaterHeater.breaker == true; } },
    { .hint = waterheaterbreakeroff,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterHeaterBreakerSwitch( false ); },
      .takesBack = listOf( waterheaterbreakeron ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->WaterHeater.breaker == false; } },
    { .hint = watercircuitslinkon,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterCircuitsLinkSwitch( true ); },
      .takesBack = listOf( watercircuitslinkoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->diesel.heat.auxiliary_water_circuit == false || cue.controlling->WaterCircuitsLink() == true; } },
    { .hint = watercircuitslinkoff,
      .act = []( CueContext const &cue, float ) { cue.controlling->WaterCircuitsLinkSwitch( false ); },
      .takesBack = listOf( watercircuitslinkon ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->diesel.heat.auxiliary_water_circuit == false || cue.controlling->WaterCircuitsLink() == false; } },
    // waiting. NOTE: these actions don't have AI component
    { .hint = waittemperaturetoolow,
      .isMet = []( CueContext const &cue, float ) { return false == cue.consist.isHeatingTemperatureTooLow; } },
    { .hint = waitpressuretoolow,
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->mainPipe.Pressure() > 4.5 || cue.controlling->air.config.mainReservoirVolume == 0.0; } },
    { .hint = waitpantographpressuretoolow,
      .isMet = isPantographPressureSufficient },
    { .hint = waitbrakecharge, // the ai waits through Ready and DecBrake()
      .isMet = []( CueContext const &cue, float ) { return cue.consist.isCharged; } },
    { .hint = waitloadexchange,
      .isMet = []( CueContext const &cue, float ) { return cue.exchangeTime <= 0; } },
    { .hint = waitdeparturetime,
      .isMet = []( CueContext const &cue, float ) { return cue.driver.AtPassengerStop() == false; } },
    // train brake and braking force. mutually exclusive:
    // driver_hint_trainbrakesetpipeunlock
    // driver_hint_trainbrakerelease
    // driver_hint_brakingforcedecrease
    // driver_hint_brakingforceincrease
    // driver_hint_brakingforcesetzero
    // driver_hint_brakingforcelap
    { .hint = trainbrakesetpipeunlock,
      .act = unlockPipe,
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = isPipeUnlocked },
    { .hint = trainbrakerelease,
      .act = []( CueContext const &cue, float ) { cue.brakeLevelSet( gbh_RP ); },
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = isTrainBrakeReleased },
    { .hint = trainbrakeapply,
      .act = applyTrainBrake,
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = []( CueContext const &cue, float ) { return cue.consist.isBraked /*|| ( false == OrderCurrentGet().HasAny(DriverOrder::disconnect) ) */; } },
    { .hint = brakingforcedecrease,
      .act = decreaseBrakingForce,
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = []( CueContext const &cue, float const force ) { return std::abs(cue.controlling->Fb()) <= force; },
      .parameter = decreasedBrakingForce },
    { .hint = brakingforceincrease,
      .act = increaseBrakingForce,
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = []( CueContext const &cue, float const force ) { return std::abs(cue.controlling->Fb()) > force || isHandleAt( cue, bh_EB ); },
      .parameter = increasedBrakingForce },
    { .hint = brakingforcesetzero, // releases both train and independent brake
      .act = releaseBrakes,
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = []( CueContext const &cue, float ) { return cue.isReady && cue.driver.BrakesReleaseLevel() < 0.4 && isHandleAt( cue, bh_RP ); } },
    { .hint = brakingforcelap,
      .act = []( CueContext const &cue, float ) { cue.lapBrake(); },
      .takesBackGroup = HintGroup::trainBrake,
      .isMet = isEpBrakeHeld },
    // independent brake
    { .hint = independentbrakeapply,
      .act = applyIndependentBrake,
      .takesBack = listOf( independentbrakerelease ),
      .isMet = []( CueContext const &cue, float const position ) { return cue.occupied->brakes.IndependentPosition() >= position; },
      .parameter = appliedIndependentBrakePosition,
      .isHintGiven = hasActingIndependentBrake },
    { .hint = independentbrakerelease,
      .act = []( CueContext const &cue, float ) { cue.zeroLocalBrake(); },
      .takesBack = listOf( independentbrakeapply ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->brakes.IndependentPosition() < 0.05; },
      .isHintGiven = hasActingIndependentBrake },
    // reverser
    { .hint = directionforward,
      .act = []( CueContext const &cue, float ) { cue.orderDirectionChange( 1 ); },
      .takesBackGroup = HintGroup::reverser,
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->DirActive * cue.occupied->CabActive > 0; } },
    { .hint = directionbackward,
      .act = []( CueContext const &cue, float ) { cue.orderDirectionChange( -1 ); },
      .takesBackGroup = HintGroup::reverser,
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->DirActive * cue.occupied->CabActive < 0; } },
    { .hint = directionother,
      .act = []( CueContext const &cue, float ) {
          cue.orderDirectionChange( cue.directionOrder );
          cue.driver.DirectionChange(); },
      .takesBackGroup = HintGroup::reverser,
      .isMet = []( CueContext const &cue, float ) { return cue.driver.Direction() == cue.directionOrder; } },
    { .hint = directionnone,
      .act = []( CueContext const &cue, float ) { cue.zeroDirection(); },
      .takesBackGroup = HintGroup::reverser,
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->DirActive == 0; } },
    // anti-slip systems
    { .hint = sandingon,
      .act = []( CueContext const &cue, float ) { cue.controlling->Sandbox( true ); },
      .takesBack = listOf( sandingoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->Sand == 0 || cue.controlling->SandDose() == true || cue.controlling->SlippingWheels() == false; } },
    { .hint = sandingoff,
      .act = []( CueContext const &cue, float ) { cue.controlling->Sandbox( false ); },
      .takesBack = listOf( sandingon ),
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->Sand == 0 || cue.controlling->SandDose() == false; } },
    { .hint = antislip,
      .act = []( CueContext const &cue, float ) { cue.controlling->AntiSlippingButton(); },
      .isMet = []( CueContext const &cue, float ) { return cue.controlling->brakes.config.antiSlipType != 1 || (cue.controlling->brakes.distributor->GetBrakeStatus() & b_asb) != 0 || cue.controlling->SlippingWheels() == false; } },
    // horns
    { .hint = hornon,
      .act = []( CueContext const &cue, float const signal ) { cue.occupied->SetWarningSignal( static_cast<int>( signal ) ); },
      .takesBack = listOf( hornoff ),
      // NOTE: we provide slightly larger horn activation window for human driver
      .isMet = []( CueContext const &cue, float ) { return cue.warningDuration + 5.0 < 0.05 || cue.occupied->WarningSignal() != 0; } },
    // NOTE: nothing to do for human driver, the hint to switch horn on will disappear automatically
    { .hint = hornoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->SetWarningSignal(0); } },
    // door locks
    { .hint = consistdoorlockson,
      .act = []( CueContext const &cue, float ) { cue.occupied->LockDoors( true ); },
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->Doors.has_lock == false || cue.occupied->Doors.lock_enabled == true; } },
    // departure signal
    { .hint = departuresignalon,
      .act = []( CueContext const &cue, float ) { cue.occupied->signal_departure( true ); },
      .takesBack = listOf( departuresignaloff ),
      .isMet = []( CueContext const &cue, float ) { return isDepartureSignalNotManual( cue ) || cue.occupied->DepartureSignal() == true || cue.occupied->Vel > 5.0; } },
    { .hint = departuresignaloff,
      .act = []( CueContext const &cue, float ) { cue.occupied->signal_departure( false ); },
      .takesBack = listOf( departuresignalon ),
      .isMet = []( CueContext const &cue, float ) { return isDepartureSignalNotManual( cue ) || cue.occupied->DepartureSignal() == false; } },
    // consist doors
    { .hint = doorrightopen,
      .act = operateDoors<VehicleSide::right, true>,
      .isTakenOverFromHuman = isConductorOpeningDoors,
      .takesBack = listOf( doorrightclose ),
      .isMet = isAnyDoorOpen<VehicleSide::right, true> },
    { .hint = doorrightclose,
      .act = operateDoors<VehicleSide::right, false>,
      .isTakenOverFromHuman = isConductorOpeningDoors,
      .takesBack = listOf( doorrightopen ),
      .isMet = isAnyDoorOpen<VehicleSide::right, false> },
    { .hint = doorleftopen,
      .act = operateDoors<VehicleSide::left, true>,
      .isTakenOverFromHuman = isConductorOpeningDoors,
      .takesBack = listOf( doorleftclose ),
      .isMet = isAnyDoorOpen<VehicleSide::left, true> },
    { .hint = doorleftclose,
      .act = operateDoors<VehicleSide::left, false>,
      .isTakenOverFromHuman = isConductorOpeningDoors,
      .takesBack = listOf( doorleftopen ),
      .isMet = isAnyDoorOpen<VehicleSide::left, false> },
    { .hint = doorrightpermiton,
      .act = permitDoors<VehicleSide::right, true>,
      .takesBack = listOf( doorrightpermitoff ),
      .isMet = isAnyDoorPermitActive<VehicleSide::right, true> },
    { .hint = doorrightpermitoff,
      .act = permitDoors<VehicleSide::right, false>,
      .takesBack = listOf( doorrightpermiton ),
      .isMet = isAnyDoorPermitActive<VehicleSide::right, false> },
    { .hint = doorleftpermiton,
      .act = permitDoors<VehicleSide::left, true>,
      .takesBack = listOf( doorleftpermitoff ),
      .isMet = isAnyDoorPermitActive<VehicleSide::left, true> },
    { .hint = doorleftpermitoff,
      .act = permitDoors<VehicleSide::left, false>,
      .takesBack = listOf( doorleftpermiton ),
      .isMet = isAnyDoorPermitActive<VehicleSide::left, false> },
    // doorsteps, as the timetable asks (eu07/maszyna#95)
    { .hint = doorstepon,
      .act = []( CueContext const &cue, float ) { cue.occupied->PermitDoorStep( true ); },
      .takesBack = listOf( doorstepoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->Doors.step_enabled == true; } },
    { .hint = doorstepoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->PermitDoorStep( false ); },
      .takesBack = listOf( doorstepon ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->Doors.step_enabled == false; } },
    // consist lights
    { .hint = consistlightson,
      .act = switchConsistLights<true>,
      .takesBack = listOf( consistlightsoff ),
      .isMet = areConsistLightsOn },
    { .hint = consistlightsoff,
      .act = switchConsistLights<false>,
      .takesBack = listOf( consistlightson ),
      .isMet = areConsistLightsOff },
    // consist heating
    { .hint = consistheatingon,
      .act = []( CueContext const &cue, float ) { cue.occupied->HeatingSwitch( true ); },
      .takesBack = listOf( consistheatingoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->trainHeating.IsAllowed() == true; } },
    { .hint = consistheatingoff,
      .act = []( CueContext const &cue, float ) { cue.occupied->HeatingSwitch( false ); },
      .takesBack = listOf( consistheatingon ),
      .isMet = []( CueContext const &cue, float ) { return cue.occupied->trainHeating.IsAllowed() == false; } },
    // vigilance and cab signalling
    { .hint = securitysystemreset,
      .act = []( CueContext const &cue, float ) {
          if( cue.occupied->SecuritySystem.is_blinking() ) {
              cue.occupied->SecuritySystemReset();
          } },
      .isMet = []( CueContext const &cue, float ) { return !cue.occupied->SecuritySystem.is_vigilance_blinking(); } },
    { .hint = shpsystemreset,
      .act = []( CueContext const &cue, float ) {
          if( cue.occupied->SecuritySystem.is_cabsignal_blinking() ) {
              cue.occupied->SecuritySystem.cabsignal_reset();
          } },
      .isMet = []( CueContext const &cue, float ) { return !cue.occupied->SecuritySystem.is_cabsignal_blinking(); } },
    // coupling adapters
    // GE#629: run also for potential settings-based virtual assistant
    { .hint = couplingadapterattach,
      .act = []( CueContext const &cue, float const end ) { cue.driver.Vehicle( VehicleEnd::front )->attach_coupler_adapter( EndOf( static_cast<int>( end ) ) ); },
      .isMet = []( CueContext const &cue, float const end ) { return frontVehicleCoupler( cue, end ).type() == TCouplerType::Automatic; },
      .parameter = sameParameter },
    { .hint = couplingadapterremove,
      .act = []( CueContext const &cue, float const end ) { cue.driver.Vehicle( VehicleEnd::front )->remove_coupler_adapter( EndOf( static_cast<int>( end ) ) ); },
      .isTakenOverFromHuman = []( CueContext const & ) { return Global.AITrainman; },
      .isMet = []( CueContext const &cue, float const end ) { return false == frontVehicleCoupler( cue, end ).has_adapter(); },
      .parameter = sameParameter },
    // lights
    { .hint = headcodepc1,
      .act = []( CueContext const &cue, float ) {
          cue.driver.Vehicle( VehicleEnd::front )->RaLightsSet( light::headlight_left | light::headlight_right | light::headlight_upper, -1 ); },
      .takesBack = listOf( headcodepc2, headcodetb1, lightsoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.driver.Vehicle( VehicleEnd::front )->has_signal_pc1_on(); } },
    { .hint = headcodepc2,
      .act = []( CueContext const &cue, float ) {
          cue.driver.Vehicle( VehicleEnd::front )->RaLightsSet( light::redmarker_left | light::headlight_right | light::headlight_upper, -1 ); },
      .takesBack = listOf( headcodepc1, headcodetb1, lightsoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.driver.Vehicle( VehicleEnd::front )->has_signal_pc2_on(); } },
    { .hint = headcodetb1,
      .act = showTb1,
      .takesBack = listOf( headcodepc1, headcodepc2, headcodepc5, lightsoff ),
      .isMet = []( CueContext const &cue, float ) { return hasSignalsOn( cue, light::headlight_right, light::headlight_left ); } },
    { .hint = headcodepc5,
      .act = []( CueContext const &cue, float ) {
          cue.driver.Vehicle( VehicleEnd::rear )->RaLightsSet( -1, light::redmarker_left | light::redmarker_right | light::rearendsignals ); },
      .isTakenOverFromHuman = isTrainmanForPc5,
      .takesBack = listOf( headcodetb1, lightsoff ),
      .isMet = []( CueContext const &cue, float ) { return cue.driver.Vehicle( VehicleEnd::rear )->has_signal_pc5_on(); } },
    { .hint = lightsoff,
      .act = []( CueContext const &cue, float ) { cue.lights( 0, 0 ); },
      .takesBack = listOf( headcodepc1, headcodepc2, headcodepc5, headcodetb1 ),
      .isMet = []( CueContext const &cue, float ) { return hasSignalsOn( cue, 0, 0 ); } },
    // releaser
    { .hint = releaseron,
      .act = []( CueContext const &cue, float ) { cue.occupied->BrakeReleaser( 1 ); },
      .takesBack = listOf( releaseroff ),
      .isMet = []( CueContext const &cue, float ) { return true == cue.occupied->brakes.distributor->Releaser(); } },
    { .hint = releaseroff,
      .act = []( CueContext const &cue, float ) { cue.occupied->BrakeReleaser( 0 ); },
      .takesBack = listOf( releaseron ),
      .isMet = []( CueContext const &cue, float ) { return false == cue.occupied->brakes.distributor->Releaser(); } },
    { .hint = pushedconsistrelease, // the ai releases them itself in UpdateLooseShunt()
      .isMet = []( CueContext const &cue, float ) { return false == cue.driver.IsHeldByPushedConsist(); } }
} ) };

} // namespace

auto
TController::hint_context() {

    static constexpr DriverOperations operations {
        &TController::ZeroSpeed, &TController::DecSpeed, &TController::IncSpeed,
        &TController::BrakeLevelSet, &TController::BrakeLevelAdd, &TController::DecBrake, &TController::IncBrake, &TController::LapBrake, &TController::ZeroLocalBrake,
        &TController::OrderDirectionChange, &TController::ZeroDirection, &TController::Lights };
    return CueContext {
        *this, operations, pVehicle, occupied, mvControlling, pantographUnit,
        BrakeCtrlPosition, fBrakeTime, BrakeSystem, ForcePNBrake,
        Ready, { IsConsistBraked, IsConsistCharged, IsAnyLineBreakerOpen, IsAnyLineBreakerClosed, IsAnyConverterEnabled, IsAnyConverterExplicitlyEnabled, IsHeatingTemperatureTooLow, ConsistShade },
        iDirectionOrder, ExchangeTime, AccDesired, AbsAccS, fWarningDuration };
}

bool
TController::IsHintMet( driver_hint const Hint, float const Parameter ) {

    auto const cue { std::ranges::find( cues, Hint, &HintCue::hint ) };
    if( cue == cues.end() || cue->isMet == nullptr ) { return true; }
    auto const context { hint_context() };
    return cue->isMet( context, cue->parameter != nullptr ? cue->parameter( context, Parameter ) : 0.f );
}

void
TController::cue_action( driver_hint const Action, float const Actionparameter ) {

    auto const cue { std::ranges::find( cues, Action, &HintCue::hint ) };
    if( cue == cues.end() ) { return; }

    auto const context { [this]() { return hint_context(); } };

    if( cue->act != nullptr
     && ( aiControlled || ( cue->isTakenOverFromHuman != nullptr && cue->isTakenOverFromHuman( context() ) ) ) ) {
        cue->act( context(), Actionparameter );
    }

    switch( cue->takesBackGroup ) {
        using enum HintGroup;
        case trainBrake: { remove_train_brake_hints(); break; }
        case masterController: { remove_master_controller_hints(); break; }
        case reverser: { remove_reverser_hints(); break; }
        case none: { break; }
    }
    for( auto const takenBack : cue->takesBack.get() ) {
        remove_hint( takenBack );
    }

    if( cue->isMet == nullptr
     || ( cue->isHintGiven != nullptr && false == cue->isHintGiven( context() ) ) ) { return; }
    hint(
        Action,
        [context, isMet = cue->isMet]( float const Parameter ) {
            return isMet( context(), Parameter ); },
        cue->parameter != nullptr ? cue->parameter( context(), Actionparameter ) : 0.f );
}
