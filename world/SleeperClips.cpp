/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "world/SleeperFastenings.h"
#include "world/SleeperGeometry.h"
#include "world/SleeperRules.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace track_sleepers {

glm::dvec2 fastening_reach( fastening const &Fastening, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model ) {

    auto const at { glm::dot( plan( Fastening.point ) - start, axis ) };
    auto const turn { glm::dot( Fastening.across, axis ) };
    auto const &span { Model.spans[ Fastening.part ] };
    auto const a { at + turn * Fastening.placed( span.x, Fastening.scale ) };
    auto const b { at + turn * Fastening.placed( span.y, Fastening.scale ) };
    return glm::dvec2 { std::min( a, b ), std::max( a, b ) };
}

fastening plain_plate( fastening const &Over, glm::dvec2 const &Reach, float const Bottom, float const Top, beam_model const &Model ) {

    auto const part { Model.parts[ part_slide ] != nullptr ? part_slide : part_plate };
    auto const &span { Model.spans[ part ] };
    auto const &heights { Model.heights[ part ] };
    fastening result { part, Over.point, Over.across };
    result.scale = static_cast<float>( ( Reach.y - Reach.x ) / ( span.y - span.x ) );
    result.shift = static_cast<float>( Reach.x - result.scale * span.x );
    result.lift = Bottom - heights.x;
    result.height = ( Top - Bottom ) / std::max( 0.001f, heights.y - heights.x );
    return result;
}

namespace {

// how far the scale of a part can be from its own size with the clips on it still right: of the Single support of a check rail, or of a plate
double scale_let( bool const Single, beam_model const &Model ) {

    if( Single ) {
        return 1.0 - check_least;
    }
    return Model.parts[ part_clip ] != nullptr ? fastening_gap : clip_scaled;
}

} // namespace

bool clips_sunk( fastening const &Fastening, std::vector<fastened_rails::hit> const &Rails, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model ) {

    if( Fastening.pad || ( Fastening.part != part_plate && Fastening.part != part_check ) ) {
        return false;
    }
    auto const single { Fastening.part == part_check && false == Fastening.both };
    if( auto const scaled { std::abs( Fastening.scale - 1.f ) }; scaled > scale_let( single, Model ) + 1e-4 ) {
        return true;
    }
    auto const at { glm::dot( plan( Fastening.point ) - start, axis ) };
    auto const turn { glm::dot( Fastening.across, axis ) };
    auto const seat { at + turn * Fastening.placed( 0.0, Fastening.scale ) };
    auto const other { Fastening.part == part_check ? at + turn * Fastening.placed( check_seats, Fastening.scale ) : seat };
    auto const reach { fastening_reach( Fastening, start, axis, Model ) };
    auto const slack { single ? seat_slack + ( 1.0 - Fastening.scale ) * check_seats : seat_slack };
    return std::ranges::any_of( Rails, [&]( fastened_rails::hit const &Rail ) {
        return Rail.at + Rail.foot > reach.x && Rail.at - Rail.foot < reach.y && std::min( std::abs( Rail.at - seat ), std::abs( Rail.at - other ) ) > slack; } );
}

namespace {

double constexpr unlimited { 1e9 };

// a rail to be held on a plain plate, or the check rail beside one
struct held_rail {
    double at { 0.0 }; // along the timber
    double foot { 0.0 };
    double rise { 0.0 };
    bool chaired { false }; // the stock rail of a blade, held by the brace of its chair
};

// the rails on the timber and their check rails, a check rail where a rail lies being that rail
std::vector<held_rail> held_rails( std::vector<fastened_rails::hit> const &Rails, glm::dvec2 const &Axis, beam_model const &Model ) {

    std::vector<held_rail> result;
    for( auto const &rail : Rails ) {
        result.emplace_back( rail.at, rail.foot, rail.rise, rail.kind == fastened_rails::role::stock && Model.parts[ part_chair ] != nullptr );
        if( rail.kind != fastened_rails::role::checked ) {
            continue;
        }
        auto const check { rail.at + check_seats / glm::dot( rail.inward, Axis ) };
        if( std::ranges::none_of( Rails, [ check ]( fastened_rails::hit const &Other ) { return std::abs( Other.at - check ) < fastening_nose; } ) ) {
            result.emplace_back( check, rail.foot, rail.rise, false );
        }
    }
    return result;
}

// the clips of the rails on a plain plate: one on each side of a rail with the room for it, on the plate and clear of the feet of the rails
// and of the clips put before it
class clip_seats {

public:
    clip_seats( std::vector<held_rail> const &Rails, double const Clip ) :
        m_clip { Clip } {
        for( auto const &rail : Rails ) {
            m_taken.emplace_back( rail.at - rail.foot, rail.at + rail.foot );
        }
    }
    // the ways along the timber, 1 or -1, the rail is held on, on a plate over the Reach
    std::vector<double> sides_of( held_rail const &Rail, glm::dvec2 const &Reach ) {

        std::vector<double> sides;
        for( auto const side : { -1.0, 1.0 } ) {
            // from the edge of the foot on, the clip itself reaches over it
            auto const a { Rail.at + side * ( Rail.foot + 1e-4 ) };
            auto const b { Rail.at + side * m_clip };
            glm::dvec2 const room { std::min( a, b ), std::max( a, b ) };
            if( room.x < Reach.x - fastening_gap || room.y > Reach.y + fastening_gap || std::ranges::any_of( m_taken, [ &room ]( glm::dvec2 const &Taken ) { return Taken.y > room.x && Taken.x < room.y; } ) ) {
                continue;
            }
            m_taken.push_back( room );
            sides.push_back( side );
        }
        return sides;
    }

private:
    double m_clip;
    std::vector<glm::dvec2> m_taken;
};

// the reach of a plate made long enough for all the rails whose feet lie over it, the clips past the outer ones too, short of the Others, the
// plates beside
glm::dvec2 room_for_clips( glm::dvec2 const &Reach, std::vector<held_rail> const &Rails, double const Clip, std::vector<glm::dvec2> const &Others ) {

    glm::dvec2 limits { -unlimited, unlimited };
    for( auto const &other : Others ) {
        if( other.x < Reach.x ) {
            limits.x = std::max( limits.x, std::min( Reach.x, other.y + fastening_gap ) );
        }
        if( other.y > Reach.y ) {
            limits.y = std::min( limits.y, std::max( Reach.y, other.x - fastening_gap ) );
        }
    }
    auto result { Reach };
    for( auto grown { true }; grown; ) {
        grown = false;
        for( auto const &rail : Rails ) {
            if( rail.at + rail.foot <= result.x || rail.at - rail.foot >= result.y ) {
                continue;
            }
            glm::dvec2 const wider { std::min( result.x, std::max( limits.x, rail.at - Clip - fastening_gap ) ), std::max( result.y, std::min( limits.y, rail.at + Clip + fastening_gap ) ) };
            grown = grown || wider != result;
            result = wider;
        }
    }
    return result;
}

// a plain plate along the timber, how far up it lies
struct plain_reach {
    glm::dvec2 reach { 0.0 };
    float lift { 0.f };
};

// the plates lying end to end made one, as a clip stands over the joint of two
std::vector<plain_reach> joined( std::vector<plain_reach> Plates ) {

    std::ranges::sort( Plates, []( plain_reach const &Left, plain_reach const &Right ) { return Left.reach.x < Right.reach.x; } );
    std::vector<plain_reach> result;
    for( auto const &plate : Plates ) {
        if( false == result.empty() && plate.reach.x - result.back().reach.y < 2.0 * fastening_gap && std::abs( plate.lift - result.back().lift ) < level_least ) {
            result.back().reach.y = std::max( result.back().reach.y, plate.reach.y );
            continue;
        }
        result.push_back( plate );
    }
    return result;
}

// the reaches of the other fastenings under the rails, whose plates lie beside that of the One
std::vector<glm::dvec2> plates_beside( fastening const &One, std::vector<fastening> const &Fastenings, glm::dvec2 const &Start, glm::dvec2 const &Axis, beam_model const &Model ) {

    std::vector<glm::dvec2> result;
    for( auto const &other : Fastenings ) {
        if( &other != &One && false == other.pad ) {
            result.push_back( fastening_reach( other, Start, Axis, Model ) );
        }
    }
    return result;
}

} // namespace

void part_clips( std::vector<fastening> &Fastenings, std::vector<fastened_rails::hit> const &Rails, beam const &Beam, beam_model const &Model ) {

    // only the slide plate of a model is plain
    if( Model.parts[ part_slide ] == nullptr ) {
        return;
    }
    auto const start { plan( Beam.from ) };
    auto const span { Beam.to - Beam.from };
    auto const length { glm::length( plan( span ) ) };
    auto const axis { plan( span ) / length };
    auto const held { held_rails( Rails, axis, Model ) };
    std::vector<plain_reach> plates;
    for( auto &fastening : Fastenings ) {
        if( false == clips_sunk( fastening, Rails, start, axis, Model ) ) {
            continue;
        }
        auto reach { fastening_reach( fastening, start, axis, Model ) };
        if( auto const chair { std::ranges::any_of( held, [ &reach ]( held_rail const &Rail ) { return Rail.chaired && Rail.at >= reach.x && Rail.at <= reach.y; } ) };
            Model.parts[ part_clip ] != nullptr && false == chair ) {
            reach = room_for_clips( reach, held, Model.spans[ part_clip ].y, plates_beside( fastening, Fastenings, start, axis, Model ) );
        }
        // along the across of the fastening, which goes one way along the timber or the other
        auto const at { glm::dot( plan( fastening.point ) - start, axis ) };
        auto const turn { glm::dot( fastening.across, axis ) };
        auto const a { ( reach.x - at ) / turn };
        auto const b { ( reach.y - at ) / turn };
        auto const lift { fastening.lift };
        fastening = plain_plate( fastening, { std::min( a, b ), std::max( a, b ) }, Model.heights[ fastening.part ].x + lift, Model.seat + lift, Model );
        fastening.whole = true; // of all the rails over it, the check rails too
        plates.emplace_back( reach, lift );
    }
    if( Model.parts[ part_clip ] == nullptr ) {
        return;
    }
    clip_seats seats { held, Model.spans[ part_clip ].y };
    std::vector<fastening> clips;
    for( auto const &plate : joined( std::move( plates ) ) ) {
        for( auto const &rail : held ) {
            if( rail.chaired || rail.at < plate.reach.x || rail.at > plate.reach.y ) {
                continue;
            }
            for( auto const side : seats.sides_of( rail, plate.reach ) ) {
                auto &clip { clips.emplace_back( part_clip, Beam.from + span * ( rail.at / length ), axis * side ) };
                clip.lift = std::max( plate.lift, static_cast<float>( rail.rise ) );
                clip.pad = true;
            }
        }
    }
    Fastenings.insert( Fastenings.end(), clips.begin(), clips.end() );
}

namespace {

// where along the timber the clips of a fastening hold a foot: past its edges on both sides of a seat, or on one of a clip by itself
void add_grips( std::vector<double> &Grips, fastening const &Fastening, double const At, double const Turn, double const Foot ) {

    switch( Fastening.part ) {
        case part_plate: {
            Grips.push_back( At - Foot );
            Grips.push_back( At + Foot );
            break;
        }
        case part_check: {
            // the outer sides of the two rails, the support of the check rail on its one
            Grips.push_back( At - Turn * Foot );
            Grips.push_back( At + Turn * ( Fastening.placed( check_seats, Fastening.scale ) + Foot ) );
            break;
        }
        case part_clip: {
            Grips.push_back( At + Turn * Foot );
            break;
        }
        default: {
            break;
        }
    }
}

} // namespace

std::vector<glm::dvec2> missing_clips( std::vector<fastening> const &Fastenings, std::vector<fastened_rails::hit> const &Rails, beam const &Beam, beam_model const &Model, double const Clip ) {

    auto const start { plan( Beam.from ) };
    auto const length { glm::length( plan( Beam.to - Beam.from ) ) };
    auto const axis { plan( Beam.to - Beam.from ) / length };
    auto const held { held_rails( Rails, axis, Model ) };
    std::vector<double> grips;
    for( auto const &fastening : Fastenings ) {
        if( false == fastening.pad || fastening.part == part_clip ) {
            add_grips( grips, fastening, glm::dot( plan( fastening.point ) - start, axis ), glm::dot( fastening.across, axis ), held.empty() ? 0.0 : held.front().foot );
        }
    }
    std::vector<glm::dvec2> result;
    for( auto const &rail : held ) {
        for( auto const side : { -1.0, 1.0 } ) {
            auto const edge { rail.at + side * rail.foot };
            auto const reach { rail.at + side * ( Clip + fastening_gap ) };
            // no room for one: a rail or a check rail beside, or the end of the timber
            auto const taken { std::ranges::any_of( held, [ & ]( held_rail const &Other ) {
                return &Other != &rail && Other.at + Other.foot > std::min( edge, reach ) && Other.at - Other.foot < std::max( edge, reach ); } ) };
            // or the clip of a rail beside with no room for two between them
            if( auto const shared { std::ranges::any_of( grips, [ edge, side, Clip, &rail ]( double const Grip ) {
                    return ( Grip - edge ) * side > 2.0 * seat_slack && ( Grip - edge ) * side < 2.0 * ( Clip - rail.foot ); } ) };
                rail.chaired || taken || shared || reach < 0.0 || reach > length ) {
                continue;
            }
            if( std::ranges::none_of( grips, [ edge ]( double const Grip ) { return std::abs( Grip - edge ) < 2.0 * seat_slack; } ) ) {
                result.push_back( start + axis * edge );
            }
        }
    }
    return result;
}

} // namespace track_sleepers
