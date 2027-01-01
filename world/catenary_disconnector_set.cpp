/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#include "stdafx.h"
#include "world/catenary_disconnector_set.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <utility>

namespace {

// clear distance of a screw from what it goes past
double constexpr kScrewGap { 0.012 };
// a rod sticks out of its nut at least this much (the angle 6 mm, the nut 13 mm)
double constexpr kRodEnd { 0.022 };
double constexpr kAngleThickness { 0.006 };

// flange of a channel section by its height: C120 55 mm ... C200 75 mm
double
flange( double const Channel ) {
    return 0.025 + 0.25 * Channel;
}

// the drive Name; without it (or with an unknown one) the first of the kind; nullptr - none
catenary::disconnector_drive const *
drive_named( std::vector<catenary::disconnector_drive> const &Drives, std::string_view const Name, bool const Motor ) {
    auto found { std::ranges::find( Drives, Name, &catenary::disconnector_drive::name ) };
    if( found == Drives.end() ) { found = std::ranges::find( Drives, Motor, &catenary::disconnector_drive::motor ); }
    return found != Drives.end() ? std::to_address( found ) : nullptr;
}

struct set_builder {
    catenary::disconnector_site const &site;
    catenary::disconnector_mounting const &screws;
    catenary::disconnector_set set {};

    // half of the mast from its axis to the face the set stands on, and along that face
    double out( double const Height ) const { return 0.5 * ( site.parallel ? site.pole.depth( Height ) : width( Height ) ); }
    double along( double const Height ) const { return 0.5 * ( site.parallel ? width( Height ) : site.pole.depth( Height ) ); }
    // an I-beam has no width of its own in the catalogue: a square
    double width( double const Height ) const { return site.pole.width > 0.0 ? site.pole.width : site.pole.depth( Height ); }

    void put( std::string const &Part, double const X, double const Y, double const Z ) {
        if( false == Part.empty() ) { set.pieces.push_back( { Part, screws.skin, { X, Y, Z } } ); }
    }
    void put_rods( double const Face, double const Side, double const Height ) {
        auto const thick { 2.0 * Face };
        auto const found { std::ranges::find_if( screws.rods, [ thick ]( std::pair<double, std::string> const &Rod ) { return Rod.first >= thick + kRodEnd; } ) };
        if( found == screws.rods.end() ) { return; }
        for( auto const side : { -Side - kScrewGap, Side + kScrewGap } ) {
            put( found->second, Face, side, Height );
            put( screws.nut, -Face - kAngleThickness, side, Height );
        }
    }
    void put_hooks( double const Face, double const Height ) {
        auto const channel { site.pole.width };
        auto const found { std::ranges::min_element( screws.hooks, {}, [ channel ]( std::pair<double, std::string> const &Hooks ) { return std::abs( Hooks.first - channel ); } ) };
        if( found != screws.hooks.end() ) { put( found->second, Face, 0.0, Height ); }
    }
    void put_clamps( double const Face, double const Side, double const Height ) {
        auto const place { Side - flange( site.pole.width ) - kScrewGap };
        put( screws.clamp, Face, -place, Height );
        put( screws.clamp, Face, place, Height );
    }
    void put_support( catenary::disconnector_mounting const &Support, double const Height ) {
        auto const face { out( Height ) };
        auto const side { along( Height ) };
        auto const rods { site.pole.disconnector == "rods" };
        set.pieces.push_back( { Support.front, Support.skin, { face, Support.shift, Height } } );
        if( rods && false == Support.back.empty() ) { set.pieces.push_back( { Support.back, Support.skin, { -face, 0.0, Height } } ); }
        for( auto const row : Support.rows ) {
            if( rods ) { put_rods( face, side, Height + row ); }
            else if( site.parallel ) { put_hooks( face, Height + row ); }
            else { put_clamps( face, side, Height + row ); }
        }
    }
    void put_drive( catenary::disconnector_drive const &Drive, catenary::disconnector_mounting const &Support ) {
        auto const bottom { site.drive_height - Drive.rod[ 2 ] };
        // the box hangs plumb on the support which reaches out the most
        auto back { 0.0 };
        for( auto const foot : Drive.feet ) {
            put_support( Support, bottom + foot );
            back = std::max( back, out( bottom + foot ) + Support.seat[ 0 ] );
        }
        if( Drive.feet.empty() ) { back = out( bottom ) + Support.seat[ 0 ]; }
        set.pieces.push_back( { Drive.body, Drive.skin, { back, 0.0, bottom } } );
        if( false == Drive.lever.empty() ) {
            set.pieces.push_back( { Drive.lever, Drive.skin, { back + Drive.pivot[ 0 ], Drive.pivot[ 1 ], bottom + Drive.pivot[ 2 ] }, true,
                std::lerp( Drive.angles[ 0 ], Drive.angles[ 1 ], std::clamp( site.shown, 0.0, 1.0 ) ) } );
        }
        set.rod = { back + Drive.rod[ 0 ], Drive.rod[ 1 ], site.drive_height };
    }
};

} // namespace

namespace catenary {

std::optional<disconnector_set>
assemble_disconnector( cantilever_catalog const &Catalog, disconnector_site const &Site ) {
    auto const *bracket { Catalog.disconnector_mounting( "bracket" ) };
    auto const *guide { Catalog.disconnector_mounting( "guide" ) };
    auto const *screws { Catalog.disconnector_mounting( "screws" ) };
    auto const *drive { drive_named( Catalog.disconnector_drives(), Site.drive, Site.motor ) };
    if( Site.pole.disconnector.empty() || bracket == nullptr || screws == nullptr || drive == nullptr ) { return std::nullopt; }
    auto const *support { Catalog.disconnector_mounting( drive->motor ? "motor" : "hand" ) };
    if( support == nullptr ) { return std::nullopt; }
    set_builder builder { Site, *screws };
    auto const height { Site.height - bracket->seat[ 1 ] };
    builder.put_support( *bracket, height );
    builder.set.seat = builder.out( height ) + bracket->seat[ 0 ];
    if( guide != nullptr ) { builder.put_support( *guide, std::midpoint( height, Site.drive_height ) ); }
    builder.put_drive( *drive, *support );
    return std::move( builder.set );
}

} // namespace catenary
