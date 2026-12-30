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

// the update of a vehicle in a step of the simulation

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "world/worldgeometry.h"
#include "physics/vehicle.h"
#include "physics/jointjolt.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "scene/scene.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include "vehicle/aiwire.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <limits>
#include <numbers>
#include <optional>
#include <ranges>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/utilities.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "world/Traction.h"
#include "world/catenary_arcing.h"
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
#include "world/RailClatter.h"
#include "world/Event.h"
#include "world/Track.h"
#include <cassert>
#include <cstring>


// physics.derailment new: a stage of the update of a vehicle off the track, timed: its time is added to offTrackTook, which
// reportOffTrackTime() tells once all the stages are done
// (no vehicle when it is on the track: nothing is timed then)
class TDynamicObject::off_track_watch {
public:
    explicit off_track_watch( TDynamicObject *Vehicle ) :
        vehicle { Vehicle } {
        if( vehicle != nullptr ) {
            started = off_track_clock::now();
        }
    }
    off_track_watch( off_track_watch const & ) = delete;
    off_track_watch &operator=( off_track_watch const & ) = delete;
    ~off_track_watch() {
        if( vehicle != nullptr ) {
            vehicle->offTrackTook += vehicle_dynamic::seconds_since( started );
        }
    }
private:
    TDynamicObject *vehicle;
    off_track_clock::time_point started {};
};

bool TDynamicObject::Update(double dt, double dt1)
{
    auto const stage { UpdateBeforeMovement( dt1 ) };
    if( stage == UpdateStage::moving ) {
        UpdateMovement( dt, dt1 );
    }
    return UpdateAfterMovement( dt, dt1, stage );
}

// physics.derailment new: all of the update of a vehicle off the track, timed in its stages; a warning once a second at most when
// it takes long, to find what makes a derailment slow
void TDynamicObject::reportOffTrackTime( double const frame )
{
    if( false == offTrackTimed ) {
        return;
    }
    offTrackTimed = false;
    m_offtrackupdatedue -= frame;
    if( offTrackTook > off_track_slow && m_offtrackupdatedue <= 0.0 ) {
        m_offtrackupdatedue = 1.0;
        WriteLog( std::format( "derailment: warning: the update of {} off the track took {:.0f} ms in a frame of {:.3f} s", physics->Name, offTrackTook * 1000.0, frame ) );
    }
}

// what Update() does before the movement of the physics: the track under the vehicle, its couplers, its supply, its driver
TDynamicObject::UpdateStage TDynamicObject::UpdateBeforeMovement( double const dt1 )
{
    // the shape of the track taken ahead counts in this update only, whether the stage comes to it or not
    auto const ahead { std::exchange( m_trackahead.taken, false ) };
    // off the track the stages are timed from here, see reportOffTrackTime()
    offTrackTimed = ( dt1 != 0.0 ) && physics->OffTrack.active();
    offTrackTook = 0.0;
    if( dt1 == 0.0 ) {
        return UpdateStage::finished; // Ra: pauza
    }
    off_track_watch const watch { offTrackTimed ? this : nullptr };
    if( m_offtrackterrain != nullptr && false == physics->OffTrack.active() ) {
        // physics.derailment new: back on the rails (rerail()), the terrain it slid over is let go
        m_offtrackterrain.reset();
        m_offtracksite.terrain( nullptr );
    }
    if (!physics->PhysicActivation() &&
        !MechInside) { // to drugie, bo będąc w maszynowym blokuje się fizyka
        // physics.derailment new: a vehicle off the track stopped along its heading still settles: it slides down a
        // slope, falls over, or comes to rest after the step its physics stopped in
        if( physics->OffTrack.active() && false == physics->OffTrack.at_rest() && bEnabled ) {
            return UpdateStage::settling;
        }
        return UpdateStage::finished; // McZapkie: wylaczanie fizyki gdy nie potrzeba
    }
    if (!MyTrack)
        return UpdateStage::failed; // pojazdy postawione na torach portalowych mają MyTrack==NULL
    if (!bEnabled)
        return UpdateStage::failed; // a normalnie powinny mieć bEnabled==false

    updateTrackParameters( ahead );
    updateCouplingState();
    updateTractionVoltage( dt1 );
    // McZapkie: predkosc w torze przekazac do TrackParam
    // McZapkie: Vel ma wymiar [km/h] (absolutny), V ma wymiar [m/s], taka przyjalem notacje
    tp.Velmax = MyTrack->VelocityGet();

    // set each step on every vehicle: the cab a person left, or a vehicle with no driver, doesn't keep it
    physics->AtpPersonDriving( Mechanik != nullptr && false == Mechanik->AIControllFlag() );
    if (Mechanik)
    { // Ra 2F3F: do Driver.cpp to przenieść?
        updateDriver( dt1 );
    }
    physics->SetRoadSimple( roadSimpleEligible() );

    switchOffMainsWithoutBattery();
    return UpdateStage::moving;
}

// the movement of the physics of the vehicle in Update(), for what follows it
void TDynamicObject::UpdateMovement( double const dt, double const dt1 )
{
    off_track_watch const watch { offTrackTimed ? this : nullptr };
    // przekazanie pozycji do fizyki
    // NOTE: coordinate system swap
    // GE#694: replace with regular glm vectors
    TLocation const l {
        -vPosition.x,
         vPosition.z,
         vPosition.y };
    TRotation const r {
        0.0,
        0.0,
        modelRot.z };
    // McZapkie-260202 - dMoveLen przyda sie przy stukocie kol
    stagedMove = GetdMoveLen() + physics->ComputeMovement(dt, dt1, ts, tp, tmpTraction, l, r);
}

// what Update() does after the movement of the physics; off the track the time of all the stages is told then
bool TDynamicObject::UpdateAfterMovement( double const dt, double const dt1, UpdateStage const Stage )
{
    auto const result { finishUpdate( dt, dt1, Stage ) };
    reportOffTrackTime( dt1 );
    return result;
}

bool TDynamicObject::finishUpdate( double const dt, double const dt1, UpdateStage const Stage )
{
    off_track_watch const watch { offTrackTimed ? this : nullptr };
    using enum UpdateStage;
    switch( Stage ) {
        case finished: { return true; }
        case failed: { return false; }
        case settling: {
            m_offtracktime = dt1;
            Move( 0.0 );
            update_off_track( dt1 );
            return true;
        }
        default: { break; }
    }
    double const dDOMoveLen { stagedMove };
    moveByPhysics( dDOMoveLen, dt1 );

    if (!bEnabled) // usuwane pojazdy nie mają toru
    { // pojazd do usunięcia
        bDynamicRemove = true; // sprawdzić
        return false;
    }
    ResetdMoveLen();

    clear_drawn_snow( dDOMoveLen );
    updateAxleClatter( dDOMoveLen );

    // fragment z EXE Kursa

    // the angles of the wheels turn the wheels and the levers of the model only: the test mode draws neither
    if( false == Global.test.enabled ) {
        updateWheelAngles( dt1 );
    }
    if( kinematic.resumed ) {
        kinematic.resumed = false;
        resumePantographs();
    }
    updateCurrentCollectors( dt1 );
    // the wipers and the mirrors only move in the cab and make their sounds: the test mode shows and plays neither
    if( false == Global.test.enabled ) {
        updateWipers( dt1 );
        updateMirrors( dt1 );
    }

    // compartment lights
    // if the vehicle has a controller, we base the light state on state of the controller otherwise we check the vehicle itself
    if( ctOwner != nullptr || Mechanik != nullptr ?
            SectionLightsActive != physics->CompartmentLights.is_active :
            SectionLightsActive ) { // without controller switch the lights off
        toggle_lights();
    }

	if (physics->InactiveCabPantsCheck())
	{
		pants_up();
		physics->SetInactiveCabPantsCheck(false);
	}

    if( physics->LoadStatus() ) {
        LoadUpdate(); // zmiana modelu ładunku
    }
    update_exchange( dt );

	return true; // Ra: chyba tak?
}

void TDynamicObject::UpdateKinematic(double const Deltatime)
{
    if( Deltatime == 0.0 || MyTrack == nullptr || false == bEnabled ) {
        return;
    }
    tp.Velmax = MyTrack->VelocityGet();
    if( Mechanik != nullptr ) {
        Timer::subsystem.vehicles_ai.start();
        Mechanik->Update( Deltatime );
        Timer::subsystem.vehicles_ai.stop();
    }
    auto const distance { GetdMoveLen() + physics->KinematicMovement( Deltatime, tp.Velmax ) };
    if( Mechanik != nullptr ) {
        Mechanik->MoveDistanceAdd( distance );
    }
    // the axles moved along the tracks, as Move() does; the vehicle is placed by them in PlaceKinematic()
    m_placefrom = vPosition;
    m_placetime = Deltatime;
    m_future_movement = {};
    if( physics->OffTrack.active() ) {
        // not going kinematically off the track, but should it: on the ground, as Move() has it
        Move( distance );
        m_future_movement = ( vPosition - m_placefrom ) / Deltatime * Timer::GetDeltaRenderTime();
    }
    else {
        move_axles( distance );
        watch_fork_entries( distance );
        m_placedue = ( distance != 0.0 ) || m_offtrackplaced;
    }
    if( false == bEnabled ) {
        // left the tracks
        bDynamicRemove = true;
        m_placedue = false;
        return;
    }
    ResetdMoveLen();
    if( physics->LoadStatus() ) {
        LoadUpdate();
    }
    update_exchange( Deltatime );
}

void TDynamicObject::EndKinematic()
{
    kinematic.active = false;
    kinematic.resumed = true;
    kinematic.deadtime.reset();
    kinematic.unwatched = 0.0;
    // the tracks the axles were on when the consist went kinematically are far behind, and may have been let go of (world.regions)
    forgetAxlePlaces();
    // the wires the pantographs touched when the consist went kinematically are far behind: they're looked for anew where the
    // vehicle is (vehicle_table::update_traction())
    for( int i = 0; ( pants != nullptr ) && ( i < iAnimType[ ANIM_PANTS ] ); ++i ) {
        pants[ i ].fParamPants->hvPowerWire = nullptr;
    }
}

// physics.lod: the kinematic steps don't move the arms of the pantographs, but the arms kept touching the wire the whole time, its
// height changing along the line. so the raised pantographs whose arms the air moves touch the wire found over them, and the
// vehicle has the voltage of that wire from the first step: none only where the wire has none
void TDynamicObject::resumePantographs()
{
    if( ( pants == nullptr ) || ( false == pantographArmsDriven() ) ) {
        return;
    }
    for( int i = 0; i < iAnimType[ ANIM_PANTS ]; ++i ) {
        auto *pantograph { pants[ i ].fParamPants };
        if( ( false == physics->pantographs[ PantographEnd( i ) ].is_active )
         || ( pantograph->PantWys < 0.0 )
         || ( ( pantograph->hvPowerWire == nullptr ) && Global.bLiveTraction ) ) {
            // down, broken, or without a wire over it
            continue;
        }
        pantograph->ReachWire();
    }
}

bool TDynamicObject::pantographUp( int const Index ) const
{
    return physics->pantographs[ PantographEnd( Index ) ].is_active && ( pants[ Index ].fParamPants->PantWys >= 0.0 );
}

bool TDynamicObject::wirePowered() const
{
    if( auto const &source { physics->EnginePowerSource };
        ( pants == nullptr )
     || ( source.SourceType != TPowerSource::CurrentCollector )
     || source.CollectorParameters.FakePower
     || physics->GensetSelected() ) {
        return false;
    }
    return std::ranges::any_of( std::views::iota( 0, iAnimType[ ANIM_PANTS ] ), [ this ]( int const Index ) { return pantographUp( Index ); } );
}

double TDynamicObject::wireVoltage() const
{
    auto voltage { 0.0 };
    for( int i = 0; i < iAnimType[ ANIM_PANTS ]; ++i ) {
        if( false == pantographUp( i ) ) { continue; }
        // not the search of vehicle_table::update_traction(): the arms stay where they were, and it would break them on a wire lower
        // than that
        auto const &pantograph { *pants[ i ].fParamPants };
        auto *wire { simulation::Region->wire_above(
            ai_wire::place_on_vehicle( vPosition, VectorFront(), VectorUp(), VectorLeft(), pantograph.vPos ), pantograph.fWidth + pantograph.fWidthExtra ) };
        if( wire != nullptr ) {
            voltage = std::max( voltage, wire->VoltageGet( physics->pantographCircuit.SupplyVoltage(), 0.0 ) );
        }
        else if( false == Global.bLiveTraction ) {
            // as updatePantographVoltage() has it
            voltage = std::max( voltage, 0.95 * physics->EnginePowerSource.MaxVoltage );
        }
    }
    return voltage;
}

std::optional<double> TDynamicObject::KinematicDeadTime() const
{
    if( kinematic.active ) {
        return kinematic.deadtime;
    }
    if( false == wirePowered() ) {
        return std::nullopt;
    }
    return physics->pantographCircuit.SupplyVoltage() >= physics->EnginePowerSource.CollectorParameters.MinV ? 0.0 : std::numeric_limits<double>::infinity();
}

void TDynamicObject::WatchKinematicSupply()
{
    double constexpr interval { 1.0 }; // [s]
    if( false == kinematic.active ) {
        // its last tick
        return;
    }
    kinematic.unwatched += kinematic.time;
    if( kinematic.deadtime.has_value() && ( kinematic.unwatched < interval ) ) {
        return;
    }
    if( false == wirePowered() ) {
        kinematic.deadtime.reset();
    }
    else if( wireVoltage() >= physics->EnginePowerSource.CollectorParameters.MinV ) {
        kinematic.deadtime = 0.0;
    }
    else {
        kinematic.deadtime = kinematic.deadtime.value_or( 0.0 ) + kinematic.unwatched;
    }
    kinematic.unwatched = 0.0;
}

bool TDynamicObject::PlaceKinematic()
{
    if( false == m_placedue ) {
        return false;
    }
    m_placedue = false;
    m_offtrackplaced = false;
    place_by_axles();
    // and where its physics has it, as a step by the forces passes it (moveByPhysics()): what frame 7 to an external program reports
    physics->SetLoc( { -vPosition.x, vPosition.z, vPosition.y } );
    m_future_movement = ( vPosition - m_placefrom ) / m_placetime * Timer::GetDeltaRenderTime();
    return ( m_forkbogies.Switch != nullptr )
        || ( m_forkends[ VehicleEnd::front ].Switch != nullptr )
        || ( m_forkends[ VehicleEnd::rear ].Switch != nullptr );
}
namespace {

// the radius of the curve under a vehicle on a curved body, from the turn of the track between its outer axles about the vertical at
// the vehicle, as the plane takes it from the angles of the axles in the plan (x, z) of the world, which a track along the y of the
// world doesn't have: 0 for a straight track
double radius_on_body( TTrackFollower const &Front, TTrackFollower const &Rear, glm::dvec3 const &Position, double const Base ) {

    auto const frame { world_geometry::local_frame( world_geometry::current_body(), Position ) };
    auto const yaw = [ &frame ]( glm::dvec3 const &Direction ) {
        auto const local { frame * Direction };
        return -std::atan2( local.x, local.z ); };
    auto turn { yaw( Front.PathDirection() ) - yaw( Rear.PathDirection() ) };
    if( turn > std::numbers::pi ) {
        turn -= 2.0 * std::numbers::pi;
    }
    else if( turn < -std::numbers::pi ) {
        turn += 2.0 * std::numbers::pi;
    }
    return turn != 0.0 ? -0.5 * Base / std::sin( turn * 0.5 ) : 0.0;
}

} // namespace

TTrack const *TDynamicObject::track_without_rails() const {

    if( ( MyTrack != nullptr ) && ( ( MyTrack->iDamageFlag & dtrack_norail ) != 0 ) ) {
        return MyTrack;
    }
    for( auto const *track : { Axle0.GetTrack(), Axle1.GetTrack() } ) {
        if( ( track != nullptr ) && derailment::rails_missing( track->iDamageFlag, track->iCategoryFlag ) ) {
            return track;
        }
    }
    return nullptr;
}

// the shape of the track under the vehicle, for its physics: all of TTrackShape
void TDynamicObject::computeTrackShape( TTrackShape &Shape )
{
    // McZapkie: parametry powinny byc pobierane z toru
    if( world_geometry::current_body().curved() ) {
        Shape.R = radius_on_body( Axle0, Axle1, vPosition, physics->BDist() );
    }
    else if (Axle0.vAngles.z != Axle1.vAngles.z)
    { // wyliczenie promienia z obrotów osi - modyfikację zgłosił youBy
        Shape.R = Axle0.vAngles.z - Axle1.vAngles.z; // różnica może dawać stałą ±two_pi
        if( Shape.R > 15000.0 || Shape.R < -15000.0 ) {
            // szkoda czasu na zbyt duże promienie, 4km to promień nie wymagający przechyłki
            Shape.R = 0.0;
        }
        else {
            // normalizacja
                 if( Shape.R >  std::numbers::pi ) { Shape.R -= two_pi; }
            else if( Shape.R < -std::numbers::pi ) { Shape.R += two_pi; }

            if( Shape.R != 0.0 ) {
                // sin(0) results in division by zero
                Shape.R = -0.5 * physics->BDist() / sin( Shape.R * 0.5 );
            }
        }
    }
    else
        Shape.R = 0.0;
    // ts.R=ComputeRadius(Axle1.pPosition,Axle2.pPosition,Axle3.pPosition,Axle0.pPosition);
    // Ra: składową pochylenia wzdłużnego mamy policzoną w jednostkowym wektorze
    // vFront
    Shape.Len = 1.0; // std::max(physics->BDist(),physics->ADist());
    // the gradient against the vertical at the vehicle: on the plane body -vFront.y, as always (world/worldgeometry.h). vPosition is in
    // the body's own system, centred on it: on a curved body the simulation keeps its positions in metres of the body (ECEF for the
    // Earth), and only what is drawn goes into the views of the image and of the tiles. a position kept against a local origin would
    // need that origin added here, or the vertical of its tile passed in
    Shape.dHtrack = world_geometry::track_gradient( world_geometry::current_body(), vFront, vPosition ); // Axle1.pPosition.y-Axle0.pPosition.y; //wektor
    // między skrajnymi osiami
    // (!!!odwrotny)
    Shape.dHrail = (Axle1.GetRoll() + Axle0.GetRoll()) * 0.5; //średnia przechyłka pudła
    // the uneven track under the outer axles, for the criteria of derailment: its lateral curvature, and its cross level
    Shape.uneven_curvature = glm::dot( 0.5 * ( Axle0.UnevenBend() + Axle1.UnevenBend() ), vLeft );
    Shape.uneven_cross = MyTrack->uneven_underway().cross;
    // a buckle of the track under the body: the mean of the curvatures at the outer axles, each over the wheelbase of its bogie
    Shape.buckle_curvature = 0.5 * ( Axle0.BuckleCurvature( physics->ADist() ) + Axle1.BuckleCurvature( physics->ADist() ) );
}

TDynamicObject::tracks_stamp TDynamicObject::tracksStamp()
{
    return { static_cast<std::uint64_t>( TTrack::layout_stamp() ), TTrack::change_stamp(), basic_event::runs() };
}

// physics.parallelupdate: see the declaration. only for a vehicle whose stage before the movement comes to updateTrackParameters()
// as things are; one whose shape reads a lazy value of the tracks not settled yet leaves it to the stage, which settles it in the
// serial order
void TDynamicObject::TakeTrackShapeAhead()
{
    m_trackahead.taken = false;
    if( ( false == physics->PhysicActivation() && false == MechInside ) || MyTrack == nullptr || false == bEnabled ) {
        return;
    }
    TTrack::read_only_scope const readonly;
    computeTrackShape( m_trackahead.shape );
    if( readonly.unsettled() ) {
        return;
    }
    m_trackahead.stamp = tracksStamp();
    m_trackahead.taken = true;
}

// the shape and the parameters of the track under the vehicle, for its physics. the shape taken ahead in this update by
// TakeTrackShapeAhead() is what computeTrackShape() gives now, bit for bit, as long as the tracks didn't change since: the shape reads
// the vehicle's axles, its place and its track, which nothing of the stage before the movement moves (the axles move in the stage
// after it; the drivers move no vehicle), and the tracks, which change in that stage only by the events the drivers set off (instant
// ones) and the switches the axles run through
void TDynamicObject::updateTrackParameters( bool const Ahead )
{
    if( Ahead && m_trackahead.stamp == tracksStamp() ) {
        ts = m_trackahead.shape;
#ifndef NDEBUG
        TTrackShape now;
        computeTrackShape( now );
        assert( 0 == std::memcmp( &now, &ts, sizeof( TTrackShape ) ) );
#endif
    }
    else {
        computeTrackShape( ts );
    }
    tp.Width = MyTrack->fTrackWidth;
    // McZapkie-250202
    // the rails are read before the snow is pushed off them, as the axles meet them (rails_on_track())
    meet_snow();
    rails_on_track( tp );
    tp.CategoryFlag = MyTrack->iCategoryFlag & 15;
    tp.DamageFlag = MyTrack->iDamageFlag;
    // a derailer closed runs the vehicle off the rails as its leading axle gets onto it, not only once the axle it's tied to,
    // the trailing one, does, a bogie spacing (some 20 m on a coach) later
    if( track_without_rails() != nullptr ) {
        tp.DamageFlag |= dtrack_norail;
    }
    tp.QualityFlag = MyTrack->iQualityFlag;
    tp.Name = &MyTrack->name();
    snow_on_track( tp );
    weather_on_vehicle( tp );
}

// the vehicle inside the consist or at its end, and the consist checked once a coupler was attached
void TDynamicObject::updateCouplingState()
{
    // couplers
    if( physics->Couplers[0].CouplingFlag != Coupling::none
     && physics->Couplers[1].CouplingFlag != Coupling::none ) {
        physics->SetInsideConsist(true);
    }
    else {
        physics->SetInsideConsist(false);
    }
    if( TestFlag( physics->AIFlag(), sound::attachcoupler ) ) {
        if( auto *driver{ ctOwner ? ctOwner : Mechanik }; driver != nullptr ) {
            driver->CheckVehicles( DriverOrder::connect );
        }
        physics->ClearAIFlag( sound::attachcoupler );
    }
}

// the voltage of the supply of the vehicle, kept over a short loss of contact, passed to its physics
void TDynamicObject::updateTractionVoltage( double const dt1 )
{
    // napiecie sieci trakcyjnej
    if (physics->EnginePowerSource.SourceType == TPowerSource::CurrentCollector) { // dla EZT tylko silnikowy

        tmpTraction.TractionVoltage = std::max( std::abs( physics->pantographCircuit.RearVoltage() ), std::abs( physics->pantographCircuit.FrontVoltage() ) );
        // jeśli brak zasilania dłużej niż 0.2 sekundy (25km/h pod izolatorem daje 0.15s)
        // Ra 2F1H: prowizorka, trzeba przechować napięcie, żeby nie wywalało WS pod izolatorem
        if( tmpTraction.TractionVoltage > 0.0) {
            NoVoltTime = 0;
        }
        else {
            NoVoltTime += dt1;
            if( NoVoltTime <= 0.2 ) {
                tmpTraction.TractionVoltage = physics->pantographCircuit.SupplyVoltage();
            }
            // jeśli jedzie
            // Ra 2014-07: doraźna blokada logowania zimnych lokomotyw - zrobić to trzeba inaczej
            else if( physics->Vel > 0.5
                  && ( physics->pantographs[VehicleEnd::front].is_active
                    || physics->pantographs[VehicleEnd::rear].is_active )
                  && physics->lineBreaker.IsClosed() // Ra 15-01: logować tylko, jeśli WS załączony
                  && physics->GetTrainsetHighVoltage() < 0.1f // yB 16-03: i nie jest to asynchron zasilany z daleka
                  && false == physics->GensetSelected() ) { // nor a dual-mode vehicle running on its genset
                // Ra 15-01: bezwzględne współrzędne pantografu nie są dostępne więc lepiej się tego nie zaloguje
                ErrorLog(
                    "Bad traction: " + physics->Name
                    + " lost power for " + to_string( NoVoltTime, 2 ) + " sec. at "
                    + to_string(vPosition) );
            }
        }
    }
    else {
        tmpTraction.TractionVoltage = 0.95 * physics->EnginePowerSource.MaxVoltage;
    }
    tmpTraction.TractionFreq = 0;
    tmpTraction.TractionMaxCurrent = 7500; // Ra: chyba za dużo? powinno wywalać przy 1500
    tmpTraction.TractionResistivity = 0.3;

    physics->pantographCircuit.SetSupplyVoltage(tmpTraction.TractionVoltage);
}

// the driver of the vehicle: the integrated controller, the brakes blended over a consist with induction motors, the AI
void TDynamicObject::updateDriver( double const dt1 )
{
    // a wreck of a road collision isn't driven any more
    if( physics->RoadWreck() ) {
        return;
    }
    if( Mechanik->primary() ) {
        physics->SetEquivalentPipePressure( GetEPP() ); // srednie cisnienie w PG
    }
    if (Mechanik->primary() &&
        (physics->EngineType == TEngineType::DieselEngine ||
         physics->EngineType == TEngineType::DieselElectric)
        && physics->EIMCtrlType > 0) {
        physics->CheckEIMIC(dt1);
        if (physics->SpeedCtrl())
            physics->CheckSpeedCtrl(dt1);
        physics->SetEimicReal(std::min(physics->eimic,physics->eimicSpeedCtrl()));
        physics->SendCtrlToNext(VehicleCommand::integratedController, physics->EimicReal(), physics->CabActive);
    }
    if( Mechanik->primary()
     && physics->EngineType == TEngineType::ElectricInductionMotor ) {
        // jesli glowny i z asynchronami, to niech steruje hamulcem i napedem lacznie dla calego pociagu/ezt
        distributeInductionBraking( dt1 );
    }

    // the time of the ai is for the debug panel only, which the test mode doesn't show: there it isn't measured, which took
    // two readings of the clock for each vehicle with a driver
    auto const timed { false == Global.test.enabled };
    if( timed ) {
        Timer::subsystem.vehicles_ai.start();
    }
    Mechanik->Update(dt1); // przebłyski świadomości AI
    if( timed ) {
        Timer::subsystem.vehicles_ai.stop();
    }
}

// the consist with induction motors driven and braked as a whole: its braking blended between the ED and the EP brakes
// (physics::ConsistBrakeBlending), over the vehicles in their order from the occupied cab
void TDynamicObject::distributeInductionBraking( double const dt1 )
{
    using enum Coupling;
    auto const forward { DirectionGet() * physics->CabOccupied() > 0 };
    std::vector<physics::Vehicle *> consist;
    for( TDynamicObject *vehicle = GetFirstDynamic( physics->CabOccupied() < 0 ? VehicleEnd::rear : VehicleEnd::front, control ); vehicle != nullptr;
         vehicle = forward ? vehicle->Next( control ) : vehicle->Prev( control ) ) {
        consist.emplace_back( vehicle->physics );
    }
    physics::ConsistBrakeBlending::Inputs inputs;
    inputs.owner = ctOwner != nullptr ? ctOwner->Controlling() : nullptr;
    inputs.aiDriving = Mechanik->AIControllFlag();
    Mechanik->SetMedAmax(brakeBlending.Update( *physics, consist, inputs, dt1 ));
}

// the main switch off, with the supply of the vehicle's circuits off, but for diesel engines and hand cars
void TDynamicObject::switchOffMainsWithoutBattery()
{
    // fragment "z EXE Kursa"
    if( physics->lineBreaker.IsClosed() // nie wchodzić w funkcję bez potrzeby
     && false == (physics->lowVoltage.Is24vAvailable() || physics->lowVoltage.Is110vAvailable())
     // NOTE: whoever drives, on account of multi-unit setups, where the unmanned unit wouldn't be affected
     && physics->EngineType != TEngineType::DieselEngine
     && physics->EngineType != TEngineType::WheelsDriven // jeśli bateria wyłączona, a nie diesel ani drezyna reczna
     && physics->MainSwitch( false, physics->TrainType() == train_type::emu ? range_t::unit : range_t::local ) ) {
        // wyłączyć zasilanie
        // NOTE: we turn off entire EMU, but only the affected unit for other multi-unit consists
        physics->RaiseEventFlag();
        // drop pantographs
        // NOTE: this isn't universal behaviour
        // TODO: have this dependent on .fiz-driven flag
        // NOTE: moved to pantspeed calculation part a little later in the function. all remarks and todo still apply
    }
}

// the vehicle moved by the distance its physics went in the step (UpdateMovement())
void TDynamicObject::moveByPhysics( double const moveLength, double const dt1 )
{
    if( Mechanik ) {
        // dodanie aktualnego przemieszczenia
        Mechanik->MoveDistanceAdd( moveLength );
    }
    if( simulation::Train != nullptr
     && simulation::Train->Dynamic() == this ) {
        // update distance meter in user-controlled cab
        // TBD: place the meter on physics logic level?
        simulation::Train->add_distance( moveLength );
    }
    // physics.derailment new: derailed, the vehicle leaves the track and goes on the ground
    if( physics->leaves_track() ) {
        begin_off_track();
    }
    m_offtracktime = dt1;
    glm::dvec3 const old_pos { movedAhead ? aheadFrom : vPosition };
    if( std::exchange( movedAhead, false ) ) {
        // the axles moved along their paths and the vehicle placed on them already (moveAhead()): what follows that in Move()
        watch_fork_entries( moveLength );
        if( moveLength != 0.0 ) {
            update_forks();
        }
    }
    else {
        Move( moveLength );
    }
    update_off_track( dt1 );

    // the movement ahead is for drawing the vehicle between the steps only: the test mode doesn't draw it
    if( false == Global.test.enabled ) {
        m_future_movement = (vPosition - old_pos) / dt1 * Timer::GetDeltaRenderTime();
    }
}

// how loud the clatter is by the quality of the track and its surroundings
double TDynamicObject::clatterVolume() const
{
    // GE#685: track quality and/or environment factors as separate subroutine
    auto const volume =
        std::lerp(
            0.8, 1.2,
            std::clamp(
                MyTrack->iQualityFlag / 10.0,
                0.0, 1.5 ) );
    switch( MyTrack->eEnvironment ) {
        case e_tunnel: {
            return volume * 1.3;
        }
        case  e_bridge: {
            return volume * 1.5;
        }
        default: {
            return volume;
        }
    }
}

void TDynamicObject::trimClatterInside()
{
    if( false == Global.clatterInside || m_axlesounds.empty() || Global.pCamera.m_owner != this || FreeFlyModeFlag ) {
        return;
    }
    // the loudness the vehicle's data were made for is that of all its axles together, faded as outside sounds are; it's kept, laid out
    // more evenly over the axles
    auto const reference { static_cast<double>( m_axlesounds.front().clatter.ReferenceDistance() ) };
    std::vector<double> distances;
    distances.reserve( m_axlesounds.size() );
    for( auto const &axle : m_axlesounds ) {
        distances.push_back( glm::distance( axle.clatter.location(), Global.pCamera.Pos ) );
    }
    auto const trim { static_cast<float>( rail_clatter::PowerTrim( distances, reference, EU07_SOUND_ROLLOFF, clatterRolloffInside ) ) };
    // passed on only when it changes enough to be heard, as each change sets the gain of the sounds playing anew
    if( std::abs( trim - clatterTrim ) <= rail_clatter::trimStep * clatterTrim ) {
        return;
    }
    clatterTrim = trim;
    for( auto &axle : m_axlesounds ) {
        axle.clatter.RolloffInside( clatterRolloffInside, trim );
    }
}

void TDynamicObject::forgetAxlePlaces()
{
    for( auto &axle : m_axlesounds ) {
        axle.under = nullptr;
        axle.sinceSwitch = -1.0;
    }
}

// the clatter of the wheels over the rail joints, and the jolts they give
void TDynamicObject::updateAxleClatter( double const dDOMoveLen )
{
    // McZapkie-260202
    // tupot mew, tfu, stukot kol:
    trimClatterInside();
    // with sound.switchclatter the axles follow the tracks under them; when they aren't followed on a step, the next one starts afresh
    if( false == followAxleClatter( dDOMoveLen ) ) {
        forgetAxlePlaces();
    }
    // McZapkie-260202 end
}

bool TDynamicObject::followAxleClatter( double const dDOMoveLen )
{
    auto const counted { MyTrack->fSoundDistance != -1 };
    if( counted && MyTrack->fSoundDistance != dRailLength ) {
        if( dRailLength > 0.0 ) {
            resetAxleCounts();
        }
        dRailLength = MyTrack->fSoundDistance;
    }
    if( physics->Vel <= 0 ) {
        return false;
    }
    // with sound.switchclatter each axle goes by the rails under itself, which needn't be those under the centre of the vehicle, and the frog
    // of a switch is there whatever its entry has for the sound
    auto const followed { Global.switchClatter ? ( counted || MyTrack->eType == tt_Switch ) : ( counted && dRailLength > 0.0 ) };
    auto const volume { clatterVolume() };
    auto axleindex { 0 };
    auto const directioninconsist { (
        ctOwner == nullptr || ctOwner->Vehicle()->DirectionGet() == DirectionGet() ?
            1 :
            -1 ) };
    for( auto &axle : m_axlesounds ) {
        // the joint at an end of a switch is there whatever the track beside it has for the sound. Where the axles are followed over a double
        // slip as one, its joints are at its own ends, not at those of its parts
        auto const atswitchend { axle_passed_switch_end( axle, followed && Global.switchClatter ) };
        auto const atjoint { followed && axle_passed_joint( axle, dDOMoveLen, directioninconsist ) };
        // where the axle goes by the joints of the track, the gaps of the switches are run over besides them
        auto const atgap { followed && Global.switchClatter && axle.atjoints && axlePassedGap( axle, dDOMoveLen ) };
        if( ( atswitchend || atjoint || atgap )
         && physics->Vel > 0.1 ) {
            // NOTE: for combined clatter sound we supply 1/100th of actual value, as the sound module converts does the opposite, converting received (typically) 0-1 values to 0-100 range
            auto const frequency = true == axle.clatter.is_combined() ? physics->Vel * 0.01 : 1.0;
            // louder over a wider gap between the rails under the axle. The gap of a frog doesn't go by the heat
            auto const &follower { axle.offset >= 0.0 ? Axle0 : Axle1 };
            auto const gapvolume { axle.atjoints && ( atswitchend || atjoint ) ? follower.GetTrack()->joint_clatter() : 1.0 };
            axle.clatter
                .pitch( static_cast<float>( frequency ) )
                .gain( static_cast<float>( volume * gapvolume ) )
                .play();
            applyJointJolt( axleindex );
        }
        ++axleindex;
    }
    return followed;
}

void TDynamicObject::resetAxleCounts()
{
    for( auto &axle : m_axlesounds ) {
        // with sound.switchclatter each axle counts the rails under itself, and their length changes where it gets to them
        if( false == Global.switchClatter ) {
            axle.distance = axle.offset;
        }
        axle.atjoints = false;
    }
}

void TDynamicObject::placeAxleRails( TTrack const &track )
{
    for( auto &axle : m_axlesounds ) {
        // the rails the axles count from the start, so that each vehicle keeps the joints where its place on the track puts them
        axle.railLength = ( track.eType != tt_Switch && track.fSoundDistance > 0.f ? track.fSoundDistance : 0.0 );
        axle.under = nullptr;
    }
}

// the jolt of an axle over a rail joint: vertical on a plain track, vertical and sideways on a switch
void TDynamicObject::applyJointJolt( int const axleindex )
{
    // crude bump simulation, drop down on even axles, move back up on
    // the odd ones (physics/jointjolt.h)
    double const jolt = joint_jolt::strength( physics->Vmax(), physics->Vel, MyTrack->iDamageFlag );
    if (MyTrack->eType == tt_Normal)
    {
        physics->ShakeVertically( joint_jolt::on_plain_track( jolt ).vertical );
    }
    else if (MyTrack->eType == tt_Switch)
    {
        auto const shake = joint_jolt::on_switch( jolt, axleindex );
        physics->ShakeHorizontally( shake.horizontal );
        physics->ShakeVertically( shake.vertical );
    }
}

// the wheels turned by the distance the vehicle went
void TDynamicObject::updateWheelAngles( double const dt1 )
{
    if (physics->Vel != 0)
    { // McZapkie-050402: krecenie kolami:
        auto old_wheels = glm::dvec3(dWheelAngle[0], dWheelAngle[1], dWheelAngle[2]);

        dWheelAngle[0] += 360.0 / std::numbers::pi * physics->V() * dt1 /
                          physics->WheelDiameterL; // przednie toczne
        dWheelAngle[1] += physics->nrot() * dt1 * 360.0; // napędne
        dWheelAngle[2] += 360.0 / std::numbers::pi * physics->V() * dt1 /
                          physics->WheelDiameterT; // tylne toczne


		m_future_wheels_angle = (glm::dvec3(dWheelAngle[0], dWheelAngle[1], dWheelAngle[2]) - old_wheels) / dt1 * Timer::GetDeltaRenderTime();

        dWheelAngle[0] = clamp_circular( dWheelAngle[0] );
        dWheelAngle[1] = clamp_circular( dWheelAngle[1] );
        dWheelAngle[2] = clamp_circular( dWheelAngle[2] );
    }
}

namespace {

// whether the pantograph of the given index has its strip at the wire
bool touches_wire( TAnimPant const &pantograph, physics::Vehicle const &vehicle, int const index ) {

    if( Global.bLiveTraction == false ) {
        return pantograph.PantWys >= 1.2;
    }
    return pantograph.hvPowerWire != nullptr
        && true == vehicle.pantographs[PantographEnd( index )].is_active
        && pantograph.PantTraction - pantograph.PantWys < 0.01; // tolerancja niedolegania
}

} // namespace

// the pantographs, or the valve gear of a steam engine, and the supply of a vehicle that fakes it
void TDynamicObject::updateCurrentCollectors( double const dt1 )
{
    if (pants) // pantograf może być w wagonie kuchennym albo pojeździe rewizyjnym (np. SR61)
    { // przeliczanie kątów dla pantografów
        // prąd pobierany przez pojazd z sieci: trakcyjny (on the genset of a dual-mode vehicle none) i TotalCurrent
        // TotalCurrent to bedzie prad nietrakcyjny (niezwiazany z napedem)
        double fCurrent = physics->CatenaryCurrent();
        // fCurrent+=fabs(physics->Voltage)*1e-6; //prąd płynący przez woltomierz, rozładowuje kondensator orgromowy 4µF
        // test whether more than one pantograph touches the wire
        // NOTE: we're duplicating lot of code from below
        // TODO: clean this up
        auto activepantographs { 0 };
        for( int idx = 0; idx < iAnimType[ ANIM_PANTS ]; ++idx ) {
            auto const *pantograph { pants[ idx ].fParamPants };
            if( touches_wire( *pantograph, *physics, idx ) ) {
                ++activepantographs;
            }
        }
        auto const fPantCurrent { fCurrent / std::max( 1, activepantographs ) };

        for (int i = 0; i < iAnimType[ANIM_PANTS]; ++i)
        { // pętla po wszystkich pantografach
            updatePantograph( i, activepantographs, fPantCurrent, fCurrent, dt1 );
        } // koniec pętli po pantografach
        playPantographDropSounds();
    }
    else if (physics->EnginePowerSource.SourceType == TPowerSource::InternalSource
          && physics->EnginePowerSource.PowerType == TPowerType::SteamPower)
    { // Ra: animacja rozrządu parowozu, na razie nieoptymalizowane
    }

	if (physics->EnginePowerSource.SourceType == TPowerSource::CurrentCollector
	        && physics->EnginePowerSource.CollectorParameters.FakePower) {
		physics->pantographCircuit.SetRearVoltage(0.95 * physics->EnginePowerSource.MaxVoltage);
		physics->pantographCircuit.SetFrontVoltage(0.95 * physics->EnginePowerSource.MaxVoltage);
	}
}

// one pantograph: broken, it only folds down; otherwise the voltage at it, and its arms moved
void TDynamicObject::updatePantograph( int const i, int const activepantographs, double const fPantCurrent, double &fCurrent, double const dt1 )
{
    double PantDiff;
    TAnimPant *p; // wskaźnik do obiektu danych pantografu
    p = pants[i].fParamPants;
    if (p->PantWys < 0)
    { // patograf został połamany, liczony nie będzie
        if (p->fAngleL > p->fAngleL0)
            p->fAngleL -= 0.2 * dt1; // nieco szybciej niż jak dla opuszczania
        if (p->fAngleL < p->fAngleL0)
            p->fAngleL = p->fAngleL0; // kąt graniczny
        if (p->fAngleU < std::numbers::pi)
            p->fAngleU += 0.5 * dt1; // górne się musi ruszać szybciej.
        if (p->fAngleU > std::numbers::pi)
            p->fAngleU = std::numbers::pi;
        if (i & 1) // zgłoszono, że po połamaniu potrafi zostać zasilanie
            physics->pantographCircuit.SetRearVoltage(0.0);
        else
            physics->pantographCircuit.SetFrontVoltage(0.0);
        return; // reszta wtedy nie jest wykonywana
    }
    PantDiff = p->PantTraction - p->PantWys; // docelowy-aktualny
    // the ice on the wire breaks the contact of a pantograph touching it now and then
    auto const icebreak { ( PantDiff < 0.01 ) && wire_ice_break( *p, i, activepantographs, fPantCurrent, dt1 ) };
    updatePantographVoltage( i, p, PantDiff, icebreak, fPantCurrent, fCurrent, dt1 );
    pantograph_arcing( *p, i, PantDiff, icebreak, fPantCurrent, dt1 );
    updatePantographMotion( i, p, PantDiff, dt1 );
}

namespace {

// miejsce ślizgu na przęśle (0 - pPoint1, 1 - pPoint2), -1 - nieznane: nowa sieć ma izolator sekcyjny w środku przęsła
// i obwód, w którym liczy się, gdzie na przęśle jest pobór (world/catenary_power_scene.h)
double wire_along( TDynamicObject const &Vehicle, TAnimPant const &Pantograph ) {
    auto const *wire { Pantograph.hvPowerWire };
    if( wire == nullptr ) { return -1.0; }
    auto const front { Vehicle.VectorFront() };
    auto const base { Vehicle.GetPosition() + Vehicle.VectorLeft() * Pantograph.vPos.z + Vehicle.VectorUp() * Pantograph.vPos.y + front * Pantograph.vPos.x };
    auto const across { glm::dot( wire->vParametric, front ) };
    if( std::abs( across ) < 1e-9 ) { return -1.0; }
    return std::clamp( -( glm::dot( wire->pPoint1, front ) - glm::dot( base, front ) ) / across, 0.0, 1.0 );
}

} // namespace

// a pantograph touching a wire: its voltage, the current drawn through it, taken off fCurrent, and the sound of its contact
void TDynamicObject::drawFromWire( TAnimPant &Pantograph, bool const front, double const fPantCurrent, double &fCurrent )
{
    auto &circuit { physics->pantographCircuit };
    auto const lastvoltage { front ? circuit.FrontVoltage() : circuit.RearVoltage() };
    // HACK: with no voltage yet retrieve the wire voltage for calculations down the road without blowing up the supply
    auto const voltage { Pantograph.hvPowerWire->VoltageGet( circuit.SupplyVoltage(), lastvoltage == 0.0 ? 0.0 : fPantCurrent, wire_along( *this, Pantograph ) ) };
    if( front ) { circuit.SetFrontVoltage( voltage ); }
    else { circuit.SetRearVoltage( voltage ); }
    auto const powered { ( front ? circuit.FrontVoltage() : circuit.RearVoltage() ) > 0.0 };
    if( lastvoltage != 0.0 && powered ) {
        fCurrent -= fPantCurrent; // taki prąd płynie przez powyższy pantograf (unless it doesn't)
    }
    // the contact back after a break of the ice isn't the pantograph coming up to the wire
    auto const broken { Pantograph.contact_broken };
    if( powered ) {
        Pantograph.contact_broken = false;
    }
    // TODO: refactor reaction to voltage change to physics as sound event for specific pantograph
    if( lastvoltage == 0.0 && false == broken && powered ) {
        playPantographContactSounds( front ? VehicleEnd::front : VehicleEnd::rear );
    }
}

// the voltage at one pantograph, from the wire it touches, and the energy drawn through it metered
void TDynamicObject::updatePantographVoltage( int const i, TAnimPant *p, double const PantDiff, bool const icebreak, double const fPantCurrent, double &fCurrent, double const dt1 )
{
    if( i != 0 && i != 1 ) {
        return; // pozostałe na razie nie obsługiwane
    }
    // numer pantografu; trzeba usunąć to rozróżnienie
    auto const front { i == 0 };
    auto &circuit { physics->pantographCircuit };
    auto const setvoltage = [ &circuit, front ]( double const Voltage ) {
        if( front ) { circuit.SetFrontVoltage( Voltage ); }
        else { circuit.SetRearVoltage( Voltage ); } };
    if( false == Global.bLiveTraction
     && nullptr == p->hvPowerWire ) {
        // jeśli nie ma drutu, może pooszukiwać
        setvoltage(p->PantWys >= 1.2 ?
                0.95 * physics->EnginePowerSource.MaxVoltage :
                0.0);
    }
    else if( true == physics->pantographs[ front ? VehicleEnd::front : VehicleEnd::rear ].is_active
          && PantDiff < 0.01 // tolerancja niedolegania
          && false == icebreak // no contact while the break lasts
          && nullptr != p->hvPowerWire ) {
        drawFromWire( *p, front, fPantCurrent, fCurrent );
    }
    else {
        setvoltage(0.0);
    }
    ( fPantCurrent > 0.0 ? physics->EnergyMeter.first : physics->EnergyMeter.second ) += ( front ? circuit.FrontVoltage() : circuit.RearVoltage() ) * fPantCurrent * dt1 / 3600000.0;
}

// the sounds of the pantographs of the given end coming up to the wire
void TDynamicObject::playPantographContactSounds( VehicleEnd const End )
{
    for( auto &pantograph : m_pantographsounds ) {
        if( pantograph.heard_at == End ) {
            pantograph.sPantUp.play( sound_flags::exclusive );
        }
    }
}

// iskrzenie pantografu (catenary_arcing): punkt styku ślizgu z przewodem, łuk przy oblodzeniu, przejściu sekcji i oderwaniu pod prądem
void
TDynamicObject::pantograph_arcing( TAnimPant &Pantograph, int const Index, double const Difference, bool const Icebreak, double const Current, double const Timedelta ) {
    if( false == Global.CatenaryArcing || Timedelta <= 0.0 ) { return; }
    auto const front { VectorFront() };
    auto const up { VectorUp() };
    auto const left { VectorLeft() };
    auto const base { GetPosition() + left * Pantograph.vPos.z + up * Pantograph.vPos.y + front * Pantograph.vPos.x };
    auto point { base + up * Pantograph.PantWys };
    // nad ślizgiem: punkt przewodu w płaszczyźnie pantografu (jak w vehicle_table::update_traction)
    if( auto const *wire { Pantograph.hvPowerWire }; wire != nullptr ) {
        auto const across { glm::dot( wire->vParametric, front ) };
        if( std::abs( across ) > 1e-9 ) {
            auto const t { std::clamp( -( glm::dot( wire->pPoint1, front ) - glm::dot( base, front ) ) / across, 0.0, 1.0 ) };
            point = wire->pPoint1 + t * wire->vParametric;
        }
    }
    auto const side { Index == 0 ? VehicleEnd::front : VehicleEnd::rear };
    auto const touching {
        Index < 2
     && Pantograph.hvPowerWire != nullptr
     && physics->pantographs[ side ].is_active
     && Difference < 0.01
     && false == Icebreak
     && ( Index == 0 ? physics->pantographCircuit.FrontVoltage() : physics->pantographCircuit.RearVoltage() ) > 0.0 };
    // the pantographs are joined on the roof: with the other one on the wire there is nothing to charge at a touch, and it takes the
    // current over as this one leaves the wire
    auto const *other { Index < 2 && iAnimType[ ANIM_PANTS ] > 1 ? pants[ 1 - Index ].fParamPants : nullptr };
    auto const joined { other != nullptr && other->ArcContact };
    float started { 0.f };
    if( touching && false == joined && false == Pantograph.ArcContact && Pantograph.ArcKnown ) {
        // pierwsze dotknięcie: przewód naładowuje to, co za pantografem (przy otwartym wyłączniku tylko odgromnik i woltomierz -
        // ledwo widoczny błysk; pojazd z falownikami ładuje filtr wejściowy - wyraźny); lód na przewodzie albo szron na ślizgu
        // (zimny start) - mocniej
        auto const strength { catenary_arcing::touch_strength( physics->EngineType == TEngineType::ElectricInductionMotor, Current ) };
        started = catenary_arcing::touch( &Pantograph, point, strength );
    }
    if( touching ) {
        started = std::max( started, catenary_arcing::contact( &Pantograph, point, glm::dvec3 { 0.0 }, Current, Pantograph.hvPowerWire, Timedelta ) );
        Pantograph.ArcCurrent = Current;
    }
    else if( Pantograph.ArcContact ) {
        // ślizg zszedł z przewodu: łuk, gdy coś pobierało prąd
        if( false == joined ) {
            started = catenary_arcing::release( &Pantograph, point, glm::dvec3 { 0.0 }, Pantograph.ArcCurrent );
        }
        Pantograph.ArcCurrent = 0.0;
    }
    Pantograph.ArcContact = touching;
    // the strip back on the wire after a break of the ice isn't the pantograph coming up to it: no flash of the touch
    Pantograph.ArcKnown = ( false == Icebreak );
    // trzask łuku, gdy pojazd ma dźwięk "pantographarc:"
    if( started > 0.f && static_cast<std::size_t>( Index ) < m_pantographsounds.size() ) {
        auto &sound { m_pantographsounds[ Index ].arc };
        if( false == sound.empty() ) {
            sound.gain( 0.4f + 0.6f * started ).pitch( 0.85f + 0.3f * static_cast<float>( LocalRandom() ) ).play();
        }
    }
}

// the arms of one pantograph raised by the pressure towards the wire, or lowered
void TDynamicObject::updatePantographMotion( int const i, TAnimPant *p, double const PantDiff, double const dt1 )
{
    // held by the editor, the pantograph goes where it was put, whatever the air and the switches
    if( ( i < static_cast<int>( m_heldpantographs.size() ) )
     && ( m_heldpantographs[ i ] != pantograph_hold::none ) ) {
        move_pantograph( *p, m_heldpantographs[ i ] == pantograph_hold::up, dt1 );
        return;
    }
    double k; // tymczasowy kąt
    // z EXE Kursa
    // Ra: wysokość zależy od ciśnienia !!!
    pantspeedfactor = ( pantographArmsDriven() ? 0.015 * physics->pantographAir.Pressure() * dt1 : 0.0 );
    pantspeedfactor = std::max( 0.0, pantspeedfactor );
    k = p->fAngleL;
    if( pantspeedfactor > 0.0
     && physics->pantographs[PantographEnd( i )].is_active )// jeśli ma być podniesiony
    {
        if (PantDiff > 0.001) // jeśli nie dolega do drutu
        { // jeśli poprzednia wysokość jest mniejsza niż pożądana, zwiększyć kąt dolnego
            // ramienia zgodnie z ciśnieniem
            if (pantspeedfactor >
                0.55 * PantDiff) // 0.55 to około pochodna kąta po wysokości
                k += 0.55 * PantDiff; // ograniczenie "skoku" w danej klatce
            else
                k += pantspeedfactor; // dolne ramię
            // jeśli przekroczono kąt graniczny, zablokować pantograf
            // (wymaga interwencji pociągu sieciowego)
        }
        else if (PantDiff < -0.001) {
            // drut się obniżył albo pantograf podniesiony za wysoko
            // jeśli wysokość jest zbyt duża, wyznaczyć zmniejszenie kąta
            // jeśli zmniejszenie kąta jest zbyt duże, przejść do trybu łamania pantografu
            // if (PantFrontDiff<-0.05) //skok w dół o 5cm daje złąmanie pantografu
            k += 0.4 * PantDiff; // mniej niż pochodna kąta po wysokości
        } // jeśli wysokość jest dobra, nic więcej nie liczyć
    }
    else
    { // jeśli ma być na dole
        if (k > p->fAngleL0) // jeśli wyżej niż położenie wyjściowe
            k -= 0.15 * dt1; // ruch w dół
        if (k < p->fAngleL0)
            k = p->fAngleL0; // położenie minimalne
    }
    if (k != p->fAngleL)
    { //żeby nie liczyć w kilku miejscach ani gdy nie potrzeba
        p->SetLowerArm(k);
    }
}

// whether the air raises the arms of the pantographs and the low voltage lets it
bool TDynamicObject::pantographArmsDriven() const
{
    return ( physics->pantographAir.Pressure() > (
                physics->TrainType() == train_type::emu ?
                    2.45 : // Ra 2013-12: Niebugocław mówi, że w EZT podnoszą się przy 2.5
                    3.45 ) )
        && ( physics->lowVoltage.Is24vAvailable() || physics->lowVoltage.Is110vAvailable() );
}

// the sounds of the pantographs of the given end dropping
void TDynamicObject::playPantographDropSounds( VehicleEnd const End )
{
    for( auto &pantograph : m_pantographsounds ) {
        if( pantograph.heard_at == End ) {
            pantograph.sPantDown.play( sound_flags::exclusive );
        }
    }
}

// the sound of the pantographs dropping, at the end whose pantograph went down
void TDynamicObject::playPantographDropSounds()
{
    using enum VehicleEnd;
    // TBD, TODO: generate sound event during physics update instead?
    if( m_pantographsoundstate[ VehicleEnd::front ] != physics->pantographs[ VehicleEnd::front ].is_active ) {
        if( physics->pantographs[ VehicleEnd::front ].is_active ) {
            // pantograph moving up
            // TBD: add a sound?
        }
        else {
            // pantograph dropping
            playPantographDropSounds( front );
        }
        m_pantographsoundstate[ front ] = physics->pantographs[ front ].is_active;
    }
    if( m_pantographsoundstate[ VehicleEnd::rear ] != physics->pantographs[ VehicleEnd::rear ].is_active ) {
        if( physics->pantographs[ VehicleEnd::rear ].is_active ) {
            // pantograph moving up
            // TBD: add a sound?
        }
        else {
            // pantograph dropping
            playPantographDropSounds( rear );
        }
        m_pantographsoundstate[ rear ] = physics->pantographs[ rear ].is_active;
    }
}

// the wipers moved, each on its own timing (physics/components/wipers.h), and the sounds of their strokes and their air
void TDynamicObject::updateWipers( double const dt1 )
{
	if (physics->wipers.Count() == 0) // tylko dla wozow ze zdefiniowanymi wycierakami
	{
		return;
	}
	auto air{false};
	for (auto const &motion : physics->wipers.Update(physics->WiperSupplyNow(), dt1))
	{
		if (motion.strokeOut && !sWiperFromParkPlayed)
		{
			sWiperFromPark.play(sound_flags::exclusive);
			sWiperFromParkPlayed = true;
		}
		if (motion.strokeBack && !sWiperToParkPlayed)
		{
			sWiperToPark.play(sound_flags::exclusive);
			sWiperToParkPlayed = true;
		}
		if (motion.atEnd)
		{
			sWiperFromPark.stop();
			sWiperFromParkPlayed = false;
		}
		if (motion.atPark)
		{
			sWiperToPark.stop();
			sWiperToParkPlayed = false;
		}
		air = air || motion.movedByAir;
	}
	for (auto wiper{0}; wiper < physics->wipers.Count(); ++wiper)
	{
		dWiperPos[wiper] = physics->wipers.Position(wiper);
		wiperDirection[wiper] = physics->wipers.IsReturning(wiper);
	}
	if (air)
	{
		if (false == wiperAirSound.is_playing())
		{
			wiperAirSound.play(sound_flags::exclusive | sound_flags::looping);
		}
	}
	else if (wiperAirSound.is_playing())
	{
		wiperAirSound.stop();
	}
}

// the mirrors folded above their speed, in an inactive cab where InactiveCabFlag says so or when they may not be out, otherwise unfolded on the side of open doors
void TDynamicObject::updateMirrors( double const dt1 )
{
    using enum VehicleSide;
    // mirrors
    auto const mirrorleft { dMirrorMoveL };
    auto const mirrorright { dMirrorMoveR };
    if( physics->MirrorsFold() ) {
        // automatically fold mirrors when above velocity threshold, in an inactive cab if the vehicle wants it, or when switched off
        if( dMirrorMoveL > 0.0 ) {
            dMirrorMoveL = std::max(
                0.0,
                dMirrorMoveL - 1.0 * dt1 );
        }
        if( dMirrorMoveR > 0.0 ) {
            dMirrorMoveR = std::max(
                0.0,
                dMirrorMoveR - 1.0 * dt1 );
        }
    }
    else {
        // unfold mirror on the side with open doors, if not moving too fast
        if( dMirrorMoveL < 1.0
         && true == physics->Doors.instances[left].open_permit ) {
            dMirrorMoveL = std::min(
                1.0,
                dMirrorMoveL + 1.0 * dt1 );
        }
        if( dMirrorMoveR < 1.0
         && true == physics->Doors.instances[right].open_permit ) {
            dMirrorMoveR = std::min(
                1.0,
                dMirrorMoveR + 1.0 * dt1 );
        }
    }
    play_mirror_sounds( left, m_mirrormotion[ left ].update( dMirrorMoveL - mirrorleft ) );
    play_mirror_sounds( right, m_mirrormotion[ right ].update( dMirrorMoveR - mirrorright ) );
}

void TDynamicObject::pants_up()
{
	using enum Coupling;
	using enum VehicleEnd;
	using enum range_t;
	TDynamicObject *d = this;
	bool isAnyPantUp = false;
	while (d) {
		for (auto const &item : d->physics->pantographs)
		{
			isAnyPantUp |= item.is_active;
		}
		d = d->Next(control); // pozostałe też
	}
	d = Prev(control);
	while (d) {
		for (auto const &item : d->physics->pantographs)
		{
			isAnyPantUp |= item.is_active;
		}
		d = d->Prev(control); // w drugą stronę też
	}
	if (isAnyPantUp)
	{
		d = this;
		while (d) {
			d->physics->OperatePantographValve(front, operation_t::enable, local);
			d->physics->OperatePantographValve(rear, operation_t::enable, local);
			d = d->Next(control); // pozostałe też
		}
		d = Prev(control);
		while (d) {
			d->physics->OperatePantographValve(front, operation_t::enable, local);
			d->physics->OperatePantographValve(rear, operation_t::enable, local);
			d = d->Prev(control); // w drugą stronę też
		}
	}
}

// McZapkie-040402: liczenie pozycji uwzgledniajac wysokosc szyn itp.
// vector3 TDynamicObject::GetPosition()
//{//Ra: pozycja pojazdu jest liczona zaraz po przesunięciu
// return vPosition;
//};

void TDynamicObject::TurnOff()
{ // wyłączenie rysowania submodeli zmiennych dla
    // egemplarza pojazdu
    btnOn = false;
    btCoupler1.TurnOff();
    btCoupler2.TurnOff();
    btCPneumatic1.TurnOff();
    btCPneumatic1r.TurnOff();
    btCPneumatic2.TurnOff();
    btCPneumatic2r.TurnOff();
    btPneumatic1.TurnOff();
    btPneumatic1r.TurnOff();
    btPneumatic2.TurnOff();
    btPneumatic2r.TurnOff();
    btCCtrl1.Turn( false );
    btCCtrl2.Turn( false );
    btCPass1.Turn( false );
    btCPass2.Turn( false );
    m_endsignal12.Turn( false );
    m_endsignal13.Turn( false );
    m_endsignal22.Turn( false );
    m_endsignal23.Turn( false );
    m_endsignals1.Turn( false );
    m_endsignals2.Turn( false );
    m_endtab1.Turn( false );
    m_endtab2.Turn( false );
    m_headlamp11.TurnOff();
    m_headlamp12.TurnOff();
    m_headlamp13.TurnOff();
    m_headlamp21.TurnOff();
    m_headlamp22.TurnOff();
    m_headlamp23.TurnOff();
    m_highbeam11.TurnOff();
    m_highbeam12.TurnOff();
    m_highbeam13.TurnOff();
    m_highbeam21.TurnOff();
	m_highbeam22.TurnOff();
    m_highbeam23.TurnOff();
    m_headsignal12.TurnOff();
    m_headsignal13.TurnOff();
    m_headsignal22.TurnOff();
    m_headsignal23.TurnOff();
	btMechanik1.Turn( false );
	btMechanik2.Turn( false );
    btShutters1.Turn( false );
    btShutters2.Turn( false );
};

//---------------------------------------------------------------------------
void TDynamicObject::RadioStop()
{ // zatrzymanie pojazdu
    if( Mechanik // o ile ktoś go prowadzi
     && physics->SecuritySystem.radiostop_available()
     && physics->Radio()
     && physics->RadioFuse() ) {
        // jeśli pojazd ma RadioStop i jest on aktywny
		auto pos = static_cast<glm::dvec3>(vPosition);
        Mechanik->PutCommand( "Emergency_brake", 1.0, 1.0, &pos, TStopReason::stopRadio );
        // add onscreen notification for the driver of this game; those of the other games get it there
        if( false == Mechanik->AIControllFlag()
         && simulation::Train != nullptr
         && simulation::Train->Dynamic() == this ) {
            ui::Transcripts().AddLine( "!! RADIO-STOP !!", 0.0, 10.0, false );
        }
    }
};

//---------------------------------------------------------------------------
void TDynamicObject::Damage(char flag)
{
	// the number of the message, as a char (sign extended as the number was)
	physics->SetEquipmentFaults(EquipmentFaultSet::FromBits(flag));
}

void TDynamicObject::OverheadTrack(float o)
{ // ewentualne wymuszanie jazdy
    // bezprądowej z powodu informacji
    // w torze
    if (ctOwner) // jeśli ma obiekt nadzorujący
    { // trzeba zaktualizować mapę flag bitowych jazdy bezprądowej
        ctOwner->MarkOverhead( iOverheadMask, o );
    }
};

// physics.roadsimple: the light model of physics/roadmotion.h takes a road vehicle going alone, which the AI drives with nobody in it,
// once its driver got its engine going and asked for something. not in a network session, as physics.roadlod. the forces take it
// back when that changes: a person getting into it or taking it over, a vehicle coupled to it or coming close enough to touch
// it (the buffers of the train model act between them, the light model has none), a derailment, a wreck of a road collision, a
// track not for road vehicles (the forces derail it there, WRONG_TRACK_TYPE), or rolling back against the way its driver goes
bool TDynamicObject::roadSimpleEligible() const
{
    // [m] the gap to a vehicle ahead or behind which the two may close within this many seconds [s], each at its own speed,
    // whichever way it goes: the light model hands it back to the forces before then. having handed it back, it takes it again
    // only once the gap is twice that, so that a vehicle in a slow queue doesn't go from one model to the other all the time
    auto constexpr nearGap { 1.0 };
    auto constexpr nearTime { 0.5 };
    auto constexpr takeBack { 2.0 };
    if( false == Global.physics_roadsimple
     || ( false == Global.network_servers.empty() )
     || Global.network_client.has_value() ) {
        return false;
    }
    if( ( physics->CategoryFlag & 2 ) == 0
     || MechInside
     || ( ( simulation::Train != nullptr ) && ( simulation::Train->Dynamic() == this ) )
     || ( Mechanik == nullptr )
     || ( false == Mechanik->DrivesRoadVehicle() )
     || ( false == bEnabled )
     || ( false == physics->PhysicActivation() )
     || physics->RoadWreck()
     || physics->DamageFlag.HasAny( VehicleDamage::derailed )
     || physics->OffTrack.active()
     || ( false == TestFlag( physics->RunningTrack.CategoryFlag, physics->CategoryFlag ) ) ) {
        return false;
    }
    // going back against the way its driver goes: the light model goes along it only
    if( physics->V() * physics->RoadWay() < -0.01 ) {
        return false;
    }
    auto const speed { std::abs( physics->V() ) };
    auto const margin { physics->RoadSimple() ? 1.0 : takeBack };
    return std::ranges::all_of( VehicleEnds, [ this, speed, margin ]( VehicleEnd const End ) {
        if( physics->Couplers[ End ].Connected != nullptr ) {
            return false;
        }
        auto const &neighbour { physics->Neighbours[ End ] };
        if( neighbour.vehicle == nullptr ) {
            return true;
        }
        auto const closing { speed + std::abs( neighbour.vehicle->physics->V() ) };
        // not less, rather than at least: a distance that isn't a number keeps the light model as before
        return !( neighbour.distance < margin * ( nearGap + closing * nearTime ) );
    } );
}
