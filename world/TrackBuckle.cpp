/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/Track.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "scene/scene.h"
#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"

#include <format>

namespace {

// how often the temperature is checked, s of the simulation
double constexpr check_interval { 60.0 };
// the tracks a step of the simulation looks at in a check: all of those of a large scenery in one held a frame up by a tenth of a second
std::size_t constexpr check_slice { 64 };
// what the buckling by the heat keeps between the updates
struct HeatState {
    // the tracks the temperature can buckle, found at the first check and again once the tracks of the scenery change
    std::vector<TTrack *> sites;
    bool sitesFound { false };
    // how many tracks the scenery had then: a region loaded during the game (world.regions) brings more, and so do the parts of the
    // scenery streamed around the camera. the ones released take the whole of this with them (reset_buckling())
    std::size_t trackCount { 0 };
    double clock { 0.0 };
    // the check under way: the first of the sites it hasn't come to yet, and the temperature of the rails it goes by
    std::size_t next { 0 };
    double rail { 0.0 };
    // the tracks to buckle under a train, done with the next update rather than amid the moves of the vehicles
    std::vector<TTrack *> due;
};

HeatState &heating() {

    static HeatState kept;
    return kept;
}

} // namespace

double track_buckle::rail_temperature_now() {

    return rail_temperature( Global.AirTemperature, simulation::Environment.sun().getAngle(), Global.Overcast );
}

double TTrack::plan_radius( double const Distance, int &Outward ) const {

    Outward = 0;
    if( Segment == nullptr || eType != tt_Normal ) {
        return 0.0;
    }
    auto const length { Segment->GetLength() };
    auto const reach { std::min( 5.0, 0.25 * length ) };
    auto const at { std::clamp( Distance, reach, length - reach ) };
    glm::dvec3 behind;
    glm::dvec3 middle;
    glm::dvec3 ahead;
    glm::dvec3 across;
    Segment->plan_frame( at - reach, behind, across );
    Segment->plan_frame( at + reach, ahead, across );
    Segment->plan_frame( at, middle, across );
    auto bend { ( behind + ahead - 2.0 * middle ) / ( reach * reach ) };
    bend.y = 0.0;
    auto const curvature { glm::length( bend ) };
    // straighter than the curves the tracks are laid with
    if( curvature < 1.0 / 20000.0 ) {
        return 0.0;
    }
    // away from the centre, which the bend points to
    Outward = ( glm::dot( bend, across ) > 0.0 ? -1 : 1 );
    return 1.0 / curvature;
}

double TTrack::buckle_curvature( double const Distance, double const Base ) const {

    if( false == is_buckled() || false == track_buckle::within( m_buckle, Distance ) ) {
        return 0.0;
    }
    auto const bend { track_buckle::mean_bend( m_buckle, Distance, Base ) };
    auto outward { 0 };
    plan_radius( Distance, outward );
    // the centre of the curve is away from the outer side
    return outward != 0 ? -outward * bend : bend;
}

std::uint64_t TTrack::buckle_key() const {

    if( false == m_name.empty() && m_name != "none" ) {
        return track_buckle::name_hash( m_name );
    }
    auto const point { location() };
    return track_buckle::name_hash( std::format( "{:.1f};{:.1f};{:.1f}", point.x, point.y, point.z ) );
}

track_buckle::shape TTrack::resolve_buckle( track_buckle::declared const &Values, std::uint32_t const Seed ) const {

    if( Segment == nullptr || eType != tt_Normal || iCategoryFlag != 1 ) {
        return {};
    }
    auto const length { Segment->GetLength() };
    auto const key { buckle_key() };
    auto const place { track_buckle::draw( key, Seed, track_buckle::place ) };
    // the side out of the curve where the buckle is
    auto const centre { Values.centre >= 0.f ? static_cast<double>( Values.centre ) : 0.5 * length };
    auto outward { 0 };
    auto const radius { plan_radius( centre, outward ) };
    return track_buckle::resolve( Values, length, outward, radius, place, track_buckle::draw( key, Seed, track_buckle::way ) );
}

bool TTrack::buckle_now( track_buckle::declared const &Values, std::string const &Cause ) {

    if( Global.track_buckling == GlobalSimulation::track_buckling_mode::off ) {
        return false;
    }
    if( eType != tt_Normal || iCategoryFlag != 1 || Segment == nullptr ) {
        ErrorLog( "Bad track: \"" + m_name + "\" can't buckle, it isn't a plain rail track" );
        return false;
    }
    auto const shape { resolve_buckle( Values, 0 ) };
    if( track_buckle::given( Values ) && false == track_buckle::active( shape ) ) {
        ErrorLog( std::format( "Bad track: \"{}\" too short for a buckle {:.0f} m long", m_name, 2.0 * track_buckle::reach_share * ( Values.length > 0.f ? Values.length : track_buckle::straight_length ) ) );
        return false;
    }
    lay_buckle( shape, Cause );
    return true;
}

bool TTrack::buckle_changed() const {

    if( Global.track_buckling == GlobalSimulation::track_buckling_mode::off || ( false == is_buckled() && false == track_buckle::given( m_buckledeclared ) ) ) {
        return false;
    }
    return m_buckle != resolve_buckle( m_buckledeclared, 0 );
}

bool TTrack::restore_buckle( track_buckle::shape const &Shape ) {

    if( eType != tt_Normal || iCategoryFlag != 1 || Segment == nullptr || ( track_buckle::active( Shape ) && false == track_buckle::fits( Shape, Segment->GetLength() ) ) ) {
        return false;
    }
    if( Global.track_buckling != GlobalSimulation::track_buckling_mode::off && m_buckle != Shape ) {
        lay_buckle( Shape, "saved game" );
    }
    return true;
}

void TTrack::lay_buckle( track_buckle::shape const &Shape, std::string const &Cause ) {

    m_buckle = Shape;
    m_buckle_armed = false;
    // made again with the buckle, which the rails, the sleepers and the axles on the track follow
    init_segments( false );
    auto const rebuild = []( TTrack &Track ) {
        auto &section { simulation::Region->section( Track.location() ) };
        Track.rebuild_geometry( section.GeometryMadeFor( Track ) ? section.m_geometrybank : gfx::geometrybank_handle {} ); };
    rebuild( *this );
    for( auto *crossing : m_crossings ) {
        if( crossing != nullptr && crossing != this ) {
            rebuild( *crossing );
        }
    }
    if( is_buckled() ) {
        WriteLog( std::format(
            "Track \"{}\" buckled ({}): {:.0f} mm to the {} at {:.1f} m, main lobe {:.1f} m, curvature up to 1/{:.0f} m",
            m_name, Cause, std::abs( 1000.0 * m_buckle.amplitude ), m_buckle.amplitude > 0.0 ? "right" : "left", m_buckle.centre, m_buckle.length,
            1.0 / track_buckle::peak_bend( m_buckle.amplitude, m_buckle.length ) ) );
    }
    else {
        WriteLog( "Track \"" + m_name + "\" straightened (" + Cause + ")" );
    }
}

bool TTrack::buckles_by_heat() const {

    if( eType != tt_Normal || iCategoryFlag != 1 || Segment == nullptr || is_buckled() || false == m_crossings.empty() ) {
        return false;
    }
    auto outward { 0 };
    auto const radius { plan_radius( 0.5 * Segment->GetLength(), outward ) };
    // continuous welded rail is laid down to a radius of 190 m (PLK ST-T1-A8)
    if( radius > 0.0 && radius < 190.0 ) {
        return false;
    }
    if( auto const natural { track_buckle::natural( outward != 0 && radius < track_buckle::curve_radius ) }; Segment->GetLength() < 2.0 * ( track_buckle::reach_share * natural.length + track_buckle::end_margin ) ) {
        return false;
    }
    return track_buckle::weak_spot( buckle_key(), Global.random_seed, Segment->GetLength(), m_cwr.worked );
}

track_buckle::limits TTrack::buckle_limits() const {

    auto outward { 0 };
    auto const radius { plan_radius( 0.5 * Segment->GetLength(), outward ) };
    return track_buckle::limits_of( m_cwr, radius, uneven_declared().side );
}

void TTrack::update_buckling( double const Deltatime ) {

    if( Global.track_buckling != GlobalSimulation::track_buckling_mode::automatic ) {
        return;
    }
    auto &heat { heating() };
    if( auto const &tracks { simulation::Paths.sequence() }; false == heat.sitesFound || tracks.size() != heat.trackCount ) {
        // the tracks come in after those the scenery has, so only the new ones are looked at: all of them, each time a road came in
        // with the scenery streamed, held a frame up by some 10 ms. the editor changes the others as well
        auto const known { heat.sitesFound && false == EditorModeFlag && tracks.size() > heat.trackCount };
        auto const first { known ? heat.trackCount : std::size_t { 0 } };
        if( false == known ) {
            heat.sites.clear();
            heat.next = 0;
        }
        heat.sitesFound = true;
        heat.trackCount = tracks.size();
        auto const before { heat.sites.size() };
        for( auto index { first }; index < tracks.size(); ++index ) {
            if( auto *track { tracks[ index ] }; track != nullptr && track->buckles_by_heat() ) {
                heat.sites.push_back( track );
            }
        }
        if( false == known || heat.sites.size() != before ) {
            WriteLog( std::format( "Track buckling: {} places the heat can buckle", heat.sites.size() ) );
            // the first check right away, a scenario can start in the heat
            heat.clock = check_interval;
        }
    }
    for( auto *track : heat.due ) {
        track->buckle_under_train();
    }
    heat.due.clear();
    heat.clock += Deltatime;
    if( heat.clock >= check_interval ) {
        heat.clock = 0.0;
        heat.next = 0;
        heat.rail = track_buckle::rail_temperature_now();
    }
    auto const rail { heat.rail };
    for( auto const last { std::min( heat.sites.size(), heat.next + check_slice ) }; heat.next < last; ++heat.next ) {
        auto *track { heat.sites[ heat.next ] };
        if( track->is_buckled() ) {
            continue;
        }
        auto const rise { rail - track->m_cwr.neutral };
        if( track_buckle::decide( rise, track->buckle_limits(), false, 1.0 ) == track_buckle::verdict::by_itself ) {
            auto outward { 0 };
            auto const radius { track->plan_radius( 0.5 * track->Segment->GetLength(), outward ) };
            auto values { track_buckle::natural( outward != 0 && radius < track_buckle::curve_radius ) };
            values.centre = static_cast<float>( track_buckle::resolve( values, track->Segment->GetLength(), outward, radius,
                track_buckle::draw( track->buckle_key(), Global.random_seed, track_buckle::place ), 0.0 ).centre );
            track->buckle_now( values, std::format( "rails at {:.0f} C, {:.0f} K above neutral, {:.0f} kN in each", rail, rise,
                0.001 * track_buckle::thermal_force( track_buckle::rail_area( track->m_profile1.first ), rise ) ) );
        }
    }
}

void TTrack::reset_buckling() {

    heating() = HeatState {};
}

void TTrack::buckle_pass_enter( TDynamicObject const &Dynamic ) {

    if( Global.track_buckling != GlobalSimulation::track_buckling_mode::automatic || is_buckled() || false == heating().sitesFound ) {
        return;
    }
    if( auto const &sites { heating().sites }; std::ranges::find( sites, this ) == sites.end() ) {
        return;
    }
    ++m_buckle_passes;
    auto const *physics { Dynamic.physics };
    auto const train { physics != nullptr && track_buckle::stirs( std::abs( physics->Vel ), physics->brakes.cylinderPressure > 0.5 ) };
    auto const rise { track_buckle::rail_temperature_now() - m_cwr.neutral };
    auto const draw { track_buckle::draw( buckle_key(), Global.random_seed, track_buckle::pass, m_buckle_passes ) };
    m_buckle_armed = ( track_buckle::decide( rise, buckle_limits(), train, draw ) != track_buckle::verdict::none );
}

void TTrack::buckle_pass_leave() {

    if( false == m_buckle_armed ) {
        return;
    }
    m_buckle_armed = false;
    heating().due.push_back( this );
}

void TTrack::buckle_under_train() {

    if( is_buckled() ) {
        return;
    }
    // under the rest of the train, which lifts the track between its bogies
    auto const rail { track_buckle::rail_temperature_now() };
    auto outward { 0 };
    auto const radius { plan_radius( 0.5 * Segment->GetLength(), outward ) };
    auto values { track_buckle::natural( outward != 0 && radius < track_buckle::curve_radius ) };
    values.centre = static_cast<float>( track_buckle::resolve( values, Segment->GetLength(), outward, radius,
        track_buckle::draw( buckle_key(), Global.random_seed, track_buckle::place ), 0.0 ).centre );
    buckle_now( values, std::format( "under a train, rails at {:.0f} C, {:.0f} K above neutral", rail, rail - m_cwr.neutral ) );
}
