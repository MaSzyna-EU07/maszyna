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
#include "world/SleeperPaths.h"
#include "world/SleeperRules.h"
#include "world/TrackRails.h"
#include "world/Track.h"
#include "simulation/simulation.h"

#include <algorithm>
#include <numeric>
#include <optional>

namespace track_sleepers {

fastened_rails::role fastened_rails::rail::at( double const Distance ) const {

    auto const within = [&]( glm::dvec2 const &Stretch ) {
        return Stretch.y > Stretch.x && Distance >= Stretch.x && Distance <= Stretch.y; };
    if( within( blade ) ) {
        return role::blade;
    }
    if( within( stock ) ) {
        return role::stock;
    }
    if( std::ranges::any_of( checks, within ) ) {
        return role::checked;
    }
    return role::plain;
}

bool fastened_rails::rail::guarded( double const Distance ) const {

    return std::ranges::any_of( guards, [&]( glm::dvec2 const &Stretch ) { return Distance >= Stretch.x && Distance <= Stretch.y; } );
}

namespace {

// the tracks whose rails can lie on the beams of the track
std::vector<TTrack *> bedded_around( TTrack const &Track ) {

    std::vector<TTrack *> tracks;
    tracks_near( Track, [ &tracks ]( TTrack *Other ) {
        if( bedded( *Other ) && std::ranges::find( tracks, Other ) == tracks.end() ) {
            tracks.push_back( Other );
        } } );
    return tracks;
}

} // namespace

fastened_rails::fastened_rails( TTrack const &Track ) {

    auto const tracks { bedded_around( Track ) };
    auto &kept { fastened_rails::kept() };
    for( auto *track : tracks ) {
        auto &rails { kept[ track ] };
        if( rails == nullptr ) {
            rails = std::make_shared<std::vector<rail> const>( rails_of( *track ) );
        }
        m_kept.push_back( rails );
        m_rails.insert( m_rails.end(), rails->begin(), rails->end() );
    }
}

bool fastened_rails::find_one( TTrack const &Track ) {

    auto &kept { fastened_rails::kept() };
    for( auto *track : bedded_around( Track ) ) {
        if( auto &rails { kept[ track ] }; rails == nullptr ) {
            // the crossings and the blades they're laid by first, piece by piece
            if( track_rails::FindCrossingsStep( *track ) ) {
                return true;
            }
            rails = std::make_shared<std::vector<rail> const>( rails_of( *track ) );
            return true;
        }
    }
    return false;
}

fastened_rails::kept_rails &fastened_rails::kept() {

    static kept_rails tracks;
    if( static unsigned int stamp { 0 }; stamp != track_rails::memo_stamp() ) {
        tracks.clear();
        stamp = track_rails::memo_stamp();
    }
    return tracks;
}

bool find_rails( TTrack const &Track ) {

    return false == fastened_rails::find_one( Track );
}

void forget_rails( TTrack const &Track ) {

    fastened_rails::kept().erase( &Track );
}

// what rails_of() lays the rails of a track by
struct fastened_rails::track_layout {
    TTrack &track;
    track_rails::rail_size size;
    double middle; // of the path to the middle of its rails
    bool cut; // the rails cut at the crossings
    bool switched;
    double rise; // of the wing rails, raised as the blades
};

std::vector<fastened_rails::rail> fastened_rails::rails_of( TTrack &Track ) {

    std::vector<rail> result;
    auto const size { Track.rail_dimensions() };
    auto const middle { 0.5 * std::abs( Track.fTrackWidth ) + size.web };
    auto const cut { track_rails::cut_rails( Track ) };
    auto const switched { Track.eType == tt_Switch && Track.SwitchExtension != nullptr };
    auto const rise { wing_rise( Track ) };
    track_layout const layout { Track, size, middle, cut, switched, rise };
    for( int path = 0; path < path_count( Track ); ++path ) {
        auto const *segment { path_segment( Track, path ) };
        if( segment == nullptr ) {
            continue;
        }
        auto const length { segment->GetLength() };
        for( auto const side : { -1, 1 } ) {
            side_rails( layout, result, path, side, length );
        }
    }
    return result;
}

void fastened_rails::side_rails( track_layout const &Layout, std::vector<rail> &Result, int const path, int const side, double const length ) {

    auto &Track { Layout.track };
    // the rail in its parts between the cuts at the crossings, as they're laid: a wing rail bent out from the path; on over the
    // gap at an obtuse crossing, where its check rail lies
    auto cuts { Layout.cut ? Track.m_railplans[ path ][ side > 0 ].cuts : std::vector<track_rails::rail_cut> {} };
    std::ranges::stable_sort( cuts, []( track_rails::rail_cut const &A, track_rails::rail_cut const &B ) { return A.at < B.at; } );
    for( std::size_t part = 0; part <= cuts.size(); ++part ) {
        auto const *before { part > 0 ? &cuts[ part - 1 ] : nullptr };
        auto const *after { part < cuts.size() ? &cuts[ part ] : nullptr };
        auto const from { std::max( 0.0, before != nullptr ? before->start : 0.0 ) };
        auto const to { std::min( length, after != nullptr ? std::max( after->end, after->start ) : length ) };
        if( to - from < fastening_merge ) {
            continue;
        }
        auto line { sampled( Layout, path, side, from, to, Layout.middle, track_rails::part_offsets( before, after ) ) };
        line.rises = track_rails::part_rises( Layout.rise > 0.0 ? track_rails::wing_shares( before, after, stock_stretch( Track, path, side ) ) : knots::line {}, Layout.rise, blade_heel( Track, path, side ) );
        mark_roles( Layout, line, path, side );
        Result.emplace_back( std::move( line ) );
    }
    // the guard rails of the crossings at wide angles inside the rail, the flangeway from it
    for( auto const &guard : Layout.cut ? Track.m_railguards[ path ][ side > 0 ] : std::vector<glm::dvec2> {} ) {
        auto const from { std::max( 0.0, guard.x ) };
        auto const to { std::min( length, guard.y ) };
        if( to - from < fastening_merge ) {
            continue;
        }
        auto line { sampled( Layout, path, side, from, to, Layout.middle - ( track_rails::flangeway + Layout.size.head ), {} ) };
        line.guard = true;
        Result.emplace_back( std::move( line ) );
    }
}

fastened_rails::rail fastened_rails::sampled( track_layout const &Layout, int const Path, int const Side, double const From, double const To, double const Middle, knots::line const &Offsets ) {

    auto const *segment { path_segment( Layout.track, Path ) };
    auto const count { std::max( 1, static_cast<int>( std::ceil( ( To - From ) / fastening_step ) ) ) };
    rail line;
    line.track = &Layout.track;
    line.path = Path;
    line.side = Side;
    line.foot = Layout.size.web - Layout.size.low;
    line.low = glm::dvec2 { std::numeric_limits<double>::max() };
    line.high = glm::dvec2 { std::numeric_limits<double>::lowest() };
    for( int step = 0; step <= count; ++step ) {
        auto const distance { From + ( To - From ) * step / count };
        glm::dvec3 point;
        glm::dvec3 across;
        segment->plan_frame( distance, point, across );
        auto const flat { plan( across ) };
        auto const inward { glm::length( flat ) > 1e-9 ? glm::normalize( flat ) * static_cast<double>( -Side ) : glm::dvec2 { 1.0, 0.0 } };
        auto const position { plan( point ) - inward * ( Middle + knots::sample( Offsets, distance, 0.0 ) ) };
        line.points.push_back( position );
        line.heights.push_back( point.y );
        line.inward.push_back( inward );
        line.distances.push_back( distance );
        line.low = glm::min( line.low, position );
        line.high = glm::max( line.high, position );
    }
    return line;
}

void fastened_rails::mark_roles( track_layout const &Layout, rail &Line, int const Path, int const Side ) {

    if( Layout.switched ) {
        if( auto const heel { blade_heel( Layout.track, Path, Side ) }; heel > 0.0 ) {
            Line.blade = { 0.0, heel };
        }
        Line.stock = stock_stretch( Layout.track, Path, Side );
    }
    if( Layout.cut ) {
        for( auto const &check : track_rails::rail_checks( Layout.track )[ Path ][ Side > 0 ? 1 : 0 ] ) {
            Line.checks.emplace_back( check.from, check.to );
        }
        Line.guards = Layout.track.m_railguards[ Path ][ Side > 0 ? 1 : 0 ];
    }
}

namespace {

// one rail where several lie on one another, the stock rail before the rail checked, before a plain one; a blade with no other rail
// there slides on the chair of its stock rail
int rail_rank( fastened_rails::role const Kind ) {
    using enum fastened_rails::role;
    switch( Kind ) {
        case stock: { return 3; }
        case checked: { return 2; }
        case plain: { return 1; }
        default: { return 0; }
    }
}

// the rails along the timber, one of those lying within fastening_merge of one another as rail_rank() picks it, raised as the
// most raised of them; the blades left out
std::vector<fastened_rails::hit> merged_rails( std::vector<fastened_rails::hit> const &hits ) {

    std::vector<fastened_rails::hit> rails;
    for( std::size_t index = 0; index < hits.size(); ) {
        auto best { hits[ index ] };
        auto next { index + 1 };
        auto rise { best.rise };
        for( ; next < hits.size() && hits[ next ].at - hits[ next - 1 ].at < fastening_merge; ++next ) {
            if( rail_rank( hits[ next ].kind ) > rail_rank( best.kind ) ) {
                best = hits[ next ];
            }
            rise = std::max( rise, hits[ next ].rise );
        }
        best.rise = rise;
        if( best.kind != fastened_rails::role::blade ) {
            rails.push_back( best );
        }
        index = next;
    }
    return rails;
}

} // namespace

std::vector<fastened_rails::hit> fastened_rails::rails_on( beam const &Beam ) const {

    auto const span { Beam.to - Beam.from };
    auto const length { glm::length( plan( span ) ) };
    if( length < 0.1 ) {
        return {};
    }
    auto const start { plan( Beam.from ) };
    auto const axis { plan( span ) / length };
    auto const low { glm::min( start, plan( Beam.to ) ) };
    auto const high { glm::max( start, plan( Beam.to ) ) };
    std::vector<hit> hits;
    for( rail const &line : m_rails ) {
        if( line.high.x < low.x || line.low.x > high.x || line.high.y < low.y || line.low.y > high.y ) {
            continue;
        }
        auto const last { line.points.size() - 1 };
        for( std::size_t index = 1; index <= last; ++index ) {
            auto const from { line.points[ index - 1 ] };
            auto const chord { line.points[ index ] - from };
            double u;
            double v;
            if( false == track_rails::meet( start, plan( span ), from, chord, 1e-12, u, v ) ) {
                continue;
            }
            if( u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0 || ( v == 1.0 && index < last ) ) {
                continue;
            }
            if( auto const direction { glm::normalize( chord ) }; std::abs( cross( axis, direction ) ) < crossing_sine_min ) {
                continue;
            }
            if( auto const height { glm::mix( line.heights[ index - 1 ], line.heights[ index ], v ) }; std::abs( height - glm::mix( Beam.from.y, Beam.to.y, u ) ) > level_tolerance ) {
                continue;
            }
            auto const distance { glm::mix( line.distances[ index - 1 ], line.distances[ index ], v ) };
            hits.emplace_back(
                u * length,
                line.at( distance ),
                glm::normalize( glm::mix( line.inward[ index - 1 ], line.inward[ index ], v ) ),
                line.foot,
                knots::sample( line.rises, distance, 0.0 ) );
        }
    }
    std::ranges::sort( hits, []( hit const &Left, hit const &Right ) { return Left.at < Right.at; } );
    return merged_rails( hits );
}

namespace {

// the fastenings of the rails lying across a timber laid on it (fastened_rails::on()), before they're fitted to the room between them
class timber_fastenings {

public:
    timber_fastenings( beam const &Beam, beam_model const &Model, std::vector<fastened_rails::hit> const &Rails, std::vector<fastening> &Result ) :
        m_beam { Beam },
        m_model { Model },
        m_rails { Rails },
        m_result { Result },
        m_span { Beam.to - Beam.from },
        m_length { glm::length( plan( m_span ) ) },
        m_axis { plan( m_span ) / m_length } {}
    void lay();

private:
    using hit = fastened_rails::hit;
    using role = fastened_rails::role;
    // a fastening of two rails holding the most of the rails under it
    struct seating {
        std::size_t covered { 0 }; // the rails it holds, from the first of them
        std::size_t from { 0 };
        double origin { 0.0 }; // of the fastening along the timber
        double turn { 1.0 }; // the way its seats lie along the timber
    };

    glm::dvec3 point( double const At ) const {
        return m_beam.from + m_span * ( At / m_length ); }
    bool has( int const Part ) const {
        return m_model.parts[ Part ] != nullptr; }
    // a fastening of two rails with its seats at the origin the way given, holding more rails than its seats, as the rails of a frog
    // or two rails with a check rail between: stretched under the rails from the first to the last and their check rails, its ends with
    // the clips past the feet of the outer ones, short of the feet of the rails beside
    fastening whole( std::size_t First, std::size_t Last, double Origin, double Turn ) const;
    // the seats of a fastening of two rails holding the most of the rails from the first to the last, with two of them side by side
    // in its seats
    seating best_seat( std::size_t First, std::size_t Last ) const;
    // the rails from the first to the last under fastenings of two rails, each with its seats under two rails side by side and over as
    // many of the rails around as it reaches: the one holding the most first, the rails before and after it in turn
    void crowd( std::size_t First, std::size_t Last );
    // the rails and the check rails along the timber, each with its foot over the foot of the one beside, with a check rail between two
    // of them, as at the obtuse crossings of the slips, none a stock rail: from the first rail to the last, held by one fastening. a
    // check rail where a rail lies is that rail
    void find_runs();
    // the last of three rails or more close beside one another from the index, as at the crossings of the slips, none a stock rail or
    // with a check rail
    std::size_t last_crowded( std::size_t Index ) const;
    // two rails close beside each other, neither a stock rail
    void pair( hit const &Rail, hit const &Other );
    // a rail by itself
    void single( hit const &Rail );

    beam const &m_beam;
    beam_model const &m_model;
    std::vector<hit> const &m_rails;
    std::vector<fastening> &m_result;
    glm::dvec3 m_span;
    double m_length;
    glm::dvec2 m_axis;
    std::vector<std::size_t> m_runs; // of the first rail of each run (find_runs()), the last; of any other one, no rail
    std::vector<bool> m_run; // the rail is in a run
};

void timber_fastenings::lay() {

    m_runs.assign( m_rails.size(), m_rails.size() );
    m_run.assign( m_rails.size(), false );
    if( has( part_check ) ) {
        find_runs();
    }
    for( std::size_t index = 0; index < m_rails.size(); ++index ) {
        auto const &rail { m_rails[ index ] };
        if( m_runs[ index ] < m_rails.size() ) {
            auto const &reach { m_model.spans[ part_check ] };
            auto const last { m_runs[ index ] };
            m_result.push_back( whole( index, last, 0.5 * ( rail.at + m_rails[ last ].at - reach.x - reach.y ), 1.0 ) );
            index = last;
            continue;
        }
        if( auto const last { last_crowded( index ) }; last >= index + 2 && has( part_check ) ) {
            crowd( index, last );
            index = last;
            continue;
        }
        if( index + 1 < m_rails.size() && m_rails[ index + 1 ].at - rail.at < fastening_pair && rail.kind != role::stock && m_rails[ index + 1 ].kind != role::stock && false == m_run[ index + 1 ] ) {
            pair( rail, m_rails[ index + 1 ] );
            ++index;
            continue;
        }
        single( rail );
    }
}

fastening timber_fastenings::whole( std::size_t const First, std::size_t const Last, double const Origin, double const Turn ) const {

    auto const &reach { m_model.spans[ part_check ] };
    auto low { std::numeric_limits<double>::max() };
    auto high { std::numeric_limits<double>::lowest() };
    for( auto index { First }; index <= Last; ++index ) {
        auto const &rail { m_rails[ index ] };
        for( auto const at : { rail.at, rail.kind == role::checked ? rail.at + check_seats / glm::dot( rail.inward, m_axis ) : rail.at } ) {
            low = std::min( low, at - rail.foot - fastening_clip );
            high = std::max( high, at + rail.foot + fastening_clip );
        }
    }
    if( First > 0 ) {
        low = std::max( low, m_rails[ First - 1 ].at + m_rails[ First - 1 ].foot + fastening_gap );
    }
    if( Last + 1 < m_rails.size() ) {
        high = std::min( high, m_rails[ Last + 1 ].at - m_rails[ Last + 1 ].foot - fastening_gap );
    }
    low = std::min( low, Origin + std::min( Turn * reach.x, Turn * reach.y ) );
    high = std::max( high, Origin + std::max( Turn * reach.x, Turn * reach.y ) );
    auto const scale { ( high - low ) / ( reach.y - reach.x ) };
    return fastening { part_check, point( Origin ), m_axis * Turn, static_cast<float>( scale ), 0.f,
        static_cast<float>( Turn * ( 0.5 * ( low + high ) - Origin ) - scale * 0.5 * ( reach.x + reach.y ) ), true, true };
}

timber_fastenings::seating timber_fastenings::best_seat( std::size_t const First, std::size_t const Last ) const {

    auto const &reach { m_model.spans[ part_check ] };
    seating best { 0, First };
    for( auto seat { First }; seat < Last; ++seat ) {
        for( auto const direction : { 1.0, -1.0 } ) {
            auto const at { 0.5 * ( m_rails[ seat ].at + m_rails[ seat + 1 ].at - direction * check_seats ) };
            auto const low { at + std::min( direction * reach.x, direction * reach.y ) };
            auto const high { at + std::max( direction * reach.x, direction * reach.y ) };
            if( m_rails[ seat ].at < low || m_rails[ seat + 1 ].at > high ) {
                continue;
            }
            auto start { seat };
            while( start > First && m_rails[ start - 1 ].at >= low ) {
                --start;
            }
            auto end { seat + 1 };
            while( end < Last && m_rails[ end + 1 ].at <= high ) {
                ++end;
            }
            if( end - start + 1 > best.covered ) {
                best = { end - start + 1, start, at, direction };
            }
        }
    }
    return best;
}

void timber_fastenings::crowd( std::size_t const First, std::size_t const Last ) {

    auto const [ covered, from, origin, turn ] { best_seat( First, Last ) };
    if( covered < 2 ) {
        for( auto rail { First }; rail <= Last; ++rail ) {
            m_result.emplace_back( part_plate, point( m_rails[ rail ].at ), m_rails[ rail ].inward );
        }
        return;
    }
    m_result.push_back( covered > 2 ?
        whole( from, from + covered - 1, origin, turn ) :
        fastening { part_check, point( origin ), m_axis * turn, 1.f, static_cast<float>( 0.5 * check_seats ), 0.f, true } );
    if( from > First ) {
        crowd( First, from - 1 );
    }
    if( from + covered <= Last ) {
        crowd( from + covered, Last );
    }
}

void timber_fastenings::find_runs() {

    struct line {
        double at;
        double foot;
        std::size_t rail;
        bool check;
    };
    std::vector<line> lines;
    for( std::size_t index = 0; index < m_rails.size(); ++index ) {
        auto const &rail { m_rails[ index ] };
        lines.emplace_back( rail.at, rail.foot, index, false );
        if( rail.kind != role::checked ) {
            continue;
        }
        auto const at { rail.at + check_seats / glm::dot( rail.inward, m_axis ) };
        if( std::ranges::none_of( m_rails, [&]( hit const &Other ) { return std::abs( Other.at - at ) < fastening_nose; } ) ) {
            lines.emplace_back( at, rail.foot, index, true );
        }
    }
    std::ranges::stable_sort( lines, []( line const &Left, line const &Right ) { return Left.at < Right.at; } );
    for( std::size_t first = 0; first < lines.size(); ) {
        auto last { first };
        while( last + 1 < lines.size() && lines[ last + 1 ].at - lines[ last ].at < lines[ last ].foot + lines[ last + 1 ].foot ) {
            ++last;
        }
        auto const between { last > first + 1 && std::any_of( lines.begin() + first + 1, lines.begin() + last, []( line const &Line ) { return Line.check; } ) };
        auto low { m_rails.size() };
        auto high { std::size_t { 0 } };
        auto stock { false };
        for( auto index { first }; index <= last; ++index ) {
            low = std::min( low, lines[ index ].rail );
            high = std::max( high, lines[ index ].rail );
            stock = stock || m_rails[ lines[ index ].rail ].kind == role::stock;
        }
        if( between && false == stock && false == m_run[ low ] ) {
            m_runs[ low ] = high;
            std::fill( m_run.begin() + low, m_run.begin() + high + 1, true );
        }
        first = last + 1;
    }
}

std::size_t timber_fastenings::last_crowded( std::size_t const Index ) const {

    auto last { Index };
    while( last + 1 < m_rails.size() && m_rails[ last + 1 ].at - m_rails[ last ].at < fastening_crowd && m_rails[ last ].kind == role::plain && m_rails[ last + 1 ].kind == role::plain && false == m_run[ last + 1 ] ) {
        ++last;
    }
    return last;
}

void timber_fastenings::pair( hit const &rail, hit const &other ) {

    // a rail of the two with its check rail on the side away from the other one in the fastening with the check rail,
    // the other one in a plate of its own
    auto const away = [this]( hit const &Rail, double const Toward ) {
        return Rail.kind == role::checked && glm::dot( Rail.inward, m_axis ) * Toward < 0.0; };
    auto const awayfirst { away( rail, 1.0 ) };
    if( auto const awaysecond { away( other, -1.0 ) }; has( part_check ) && ( awayfirst || awaysecond ) ) {
        auto const joined { other.at - rail.at < fastening_nose };
        for( auto const &[ one, checked ] : { std::make_pair( &rail, awayfirst ), std::make_pair( &other, awaysecond ) } ) {
            if( checked ) {
                m_result.emplace_back( part_check, point( one->at ), one->inward, 1.f, static_cast<float>( 0.5 * check_seats ) );
            }
            else if( false == joined ) {
                m_result.emplace_back( part_plate, point( one->at ), one->inward );
            }
        }
    }
    else if( other.at - rail.at < fastening_nose ) {
        m_result.emplace_back( part_plate, point( 0.5 * ( rail.at + other.at ) ), rail.inward );
    }
    else if( has( part_check ) ) {
        m_result.emplace_back( part_check, point( 0.5 * ( rail.at + other.at - check_seats ) ), m_axis, 1.f, static_cast<float>( 0.5 * check_seats ), 0.f, true );
    }
    else {
        m_result.emplace_back( part_plate, point( rail.at ), rail.inward );
        m_result.emplace_back( part_plate, point( other.at ), other.inward );
    }
}

void timber_fastenings::single( hit const &rail ) {

    switch( rail.kind ) {
        case role::stock: {
            m_result.emplace_back( has( part_chair ) ? part_chair : part_plate, point( rail.at ), -rail.inward );
            if( has( part_chair ) ) {
                // the rail on a plate as wide as its foot, between the brace and the slide plate
                auto const &plate { m_model.spans[ part_plate ] };
                auto const low { -rail.foot };
                auto const high { std::min<double>( rail.foot, m_model.spans[ part_chair ].x ) };
                auto const scale { ( high - low ) / ( plate.y - plate.x ) };
                m_result.emplace_back( part_plate, point( rail.at ), -rail.inward, static_cast<float>( scale ), 0.f, static_cast<float>( low - scale * plate.x ) );
            }
            if( has( part_slide ) ) {
                // the slide plate from the edge of the foot of the stock rail on, not under it
                auto const &slide { m_model.spans[ part_slide ] };
                auto const edge { std::min<double>( slide.y, -rail.foot ) };
                m_result.emplace_back( part_slide, point( rail.at ), -rail.inward, static_cast<float>( ( edge - slide.x ) / ( slide.y - slide.x ) ), slide.y, static_cast<float>( edge - slide.y ) );
            }
            break;
        }
        case role::checked: {
            m_result.emplace_back( has( part_check ) ? part_check : part_plate, point( rail.at ), rail.inward, 1.f, has( part_check ) ? static_cast<float>( 0.5 * check_seats ) : 0.f );
            break;
        }
        default: {
            m_result.emplace_back( part_plate, point( rail.at ), rail.inward );
            break;
        }
    }
}

} // namespace

std::vector<fastening> fastened_rails::on( beam const &Beam, beam_model const &Model ) const {

    std::vector<fastening> result;
    if( glm::length( plan( Beam.to - Beam.from ) ) < 0.1 ) {
        return result;
    }
    auto const rails { rails_on( Beam ) };
    timber_fastenings { Beam, Model, rails, result }.lay();
    fit( result, Beam, Model );
    lift( result, rails, Beam, Model );
    along( result, Beam, Model );
    return result;
}

// where a rail lies over the timber, along it: a stretch of a chord of the rail
struct fastened_rails::stretch {
    rail const *line;
    std::size_t index; // of the end of the chord
    double from; // along the timber
    double to;
};

namespace {

// the share from and to along a chord from A to B narrowed to where it's within Low and High; to below from where none of it is
void clip_share( double const A, double const B, double const Low, double const High, double &from, double &to ) {

    if( std::abs( B - A ) < 1e-9 ) {
        if( A <= Low || A > High ) {
            to = -1.0;
        }
        return;
    }
    auto const a { ( Low - A ) / ( B - A ) };
    auto const b { ( High - A ) / ( B - A ) };
    from = std::max( from, std::min( a, b ) );
    to = std::min( to, std::max( a, b ) );
}

// what is left of the room along the timber clear of the taken stretches
std::vector<glm::dvec2> free_rooms( glm::dvec2 const &Room, std::vector<glm::dvec2> const &Taken ) {

    std::vector<glm::dvec2> rooms { Room };
    for( auto const &blocked : Taken ) {
        std::vector<glm::dvec2> left;
        for( auto const &room : rooms ) {
            if( blocked.y <= room.x || blocked.x >= room.y ) {
                left.push_back( room );
                continue;
            }
            if( blocked.x > room.x ) {
                left.emplace_back( room.x, blocked.x );
            }
            if( blocked.y < room.y ) {
                left.emplace_back( blocked.y, room.y );
            }
        }
        rooms = std::move( left );
    }
    return rooms;
}

} // namespace

std::vector<fastened_rails::stretch> fastened_rails::stretches_along( beam const &Beam ) const {

    auto const span { Beam.to - Beam.from };
    auto const length { glm::length( plan( span ) ) };
    auto const start { plan( Beam.from ) };
    auto const axis { plan( span ) / length };
    auto const side { glm::normalize( plan( Beam.along ) ) };
    auto const low { glm::min( start, plan( Beam.to ) ) - 2.0 * half_width };
    auto const high { glm::max( start, plan( Beam.to ) ) + 2.0 * half_width };
    std::vector<stretch> stretches;
    for( rail const &line : m_rails ) {
        // a guard rail along the timber lies in the fastening of its running rail
        if( line.guard || line.high.x < low.x || line.low.x > high.x || line.high.y < low.y || line.low.y > high.y ) {
            continue;
        }
        for( std::size_t index = 1; index < line.points.size(); ++index ) {
            if( auto const chord { line.points[ index ] - line.points[ index - 1 ] }; glm::length( chord ) < 1e-6 || std::abs( cross( axis, glm::normalize( chord ) ) ) >= crossing_sine_min ) {
                continue;
            }
            if( std::abs( line.heights[ index ] - glm::mix( Beam.from.y, Beam.to.y, std::clamp( glm::dot( line.points[ index ] - start, axis ) / length, 0.0, 1.0 ) ) ) > level_tolerance ) {
                continue;
            }
            // the share of the chord over the middle of the timber or its side toward the next one, and over its length
            auto const u0 { glm::dot( line.points[ index - 1 ] - start, axis ) };
            auto const u1 { glm::dot( line.points[ index ] - start, axis ) };
            auto const w0 { glm::dot( line.points[ index - 1 ] - start, side ) };
            auto const w1 { glm::dot( line.points[ index ] - start, side ) };
            auto from { 0.0 };
            auto to { 1.0 };
            clip_share( w0, w1, -half_width + 2.0 * fastening_gap, half_width + 2.0 * fastening_gap, from, to );
            clip_share( u0, u1, 0.0, length, from, to );
            if( to <= from ) {
                continue;
            }
            auto const a { glm::mix( u0, u1, from ) };
            auto const b { glm::mix( u0, u1, to ) };
            stretches.emplace_back( &line, index, std::min( a, b ), std::max( a, b ) );
        }
    }
    return stretches;
}

void fastened_rails::plate_along( std::vector<fastening> &Fastenings, std::vector<stretch> const &Stretches, std::size_t const First, std::size_t const Last, double const At, beam const &Beam, beam_model const &Model ) {

    auto const span { Beam.to - Beam.from };
    auto const length { glm::length( plan( span ) ) };
    auto const start { plan( Beam.from ) };
    auto const axis { plan( span ) / length };
    auto const side { glm::normalize( plan( Beam.along ) ) };
    for( auto index { First }; index <= Last; ++index ) {
        auto const &piece { Stretches[ index ] };
        if( At < piece.from - 1e-6 || At > piece.to + 1e-6 ) {
            continue;
        }
        auto const &line { *piece.line };
        auto const u0 { glm::dot( line.points[ piece.index - 1 ] - start, axis ) };
        auto const u1 { glm::dot( line.points[ piece.index ] - start, axis ) };
        auto const share { std::abs( u1 - u0 ) > 1e-9 ? std::clamp( ( At - u0 ) / ( u1 - u0 ), 0.0, 1.0 ) : 0.0 };
        auto const offset { glm::dot( glm::mix( line.points[ piece.index - 1 ], line.points[ piece.index ], share ) - start, side ) };
        auto const inward { glm::normalize( glm::mix( line.inward[ piece.index - 1 ], line.inward[ piece.index ], share ) ) };
        auto const point { Beam.from + span * ( At / length ) + glm::dvec3 { side.x, 0.0, side.y } * offset };
        // with its check rail, or the guard rail of the crossing, in the fastening of both
        if( auto const distance { glm::mix( line.distances[ piece.index - 1 ], line.distances[ piece.index ], share ) }; Model.parts[ part_check ] != nullptr && ( line.at( distance ) == role::checked || line.guarded( distance ) ) ) {
            Fastenings.emplace_back( part_check, point, inward, 1.f, static_cast<float>( 0.5 * check_seats ) );
        }
        else {
            Fastenings.emplace_back( part_plate, point, inward );
        }
        return;
    }
}

void fastened_rails::along( std::vector<fastening> &Fastenings, beam const &Beam, beam_model const &Model ) const {

    auto const span { Beam.to - Beam.from };
    auto const length { glm::length( plan( span ) ) };
    auto const start { plan( Beam.from ) };
    auto const axis { plan( span ) / length };
    auto stretches { stretches_along( Beam ) };
    if( stretches.empty() ) {
        return;
    }
    // kept clear of the fastenings of the rails across the timber, and of its ends
    std::vector<glm::dvec2> taken;
    for( auto const &fastening : Fastenings ) {
        auto const at { glm::dot( plan( fastening.point ) - start, axis ) };
        auto const turn { glm::dot( fastening.across, axis ) };
        auto const &reach { Model.spans[ fastening.part ] };
        auto const a { at + turn * fastening.placed( reach.x, fastening.scale ) };
        auto const b { at + turn * fastening.placed( reach.y, fastening.scale ) };
        taken.emplace_back( std::min( a, b ) - 0.5 * fastening_length - fastening_gap, std::max( a, b ) + 0.5 * fastening_length + fastening_gap );
    }
    auto const end { 0.5 * fastening_length + fastening_gap };
    std::ranges::sort( stretches, []( stretch const &Left, stretch const &Right ) { return Left.line != Right.line ? Left.line < Right.line : Left.from < Right.from; } );
    for( std::size_t first = 0; first < stretches.size(); ) {
        // the stretches of one rail going on one from another
        auto last { first };
        auto to { stretches[ first ].to };
        while( last + 1 < stretches.size() && stretches[ last + 1 ].line == stretches[ first ].line && stretches[ last + 1 ].from <= to + 0.01 ) {
            to = std::max( to, stretches[ ++last ].to );
        }
        for( auto const &room : free_rooms( glm::dvec2 { std::max( stretches[ first ].from, end ), std::min( to, length - end ) }, taken ) ) {
            if( room.y < room.x ) {
                continue;
            }
            if( room.y - room.x < 0.5 * pitch ) {
                plate_along( Fastenings, stretches, first, last, 0.5 * ( room.x + room.y ), Beam, Model );
                continue;
            }
            auto const count { static_cast<int>( std::ceil( ( room.y - room.x ) / pitch ) ) + 1 };
            for( int index = 0; index < count; ++index ) {
                plate_along( Fastenings, stretches, first, last, glm::mix( room.x, room.y, static_cast<double>( index ) / ( count - 1 ) ), Beam, Model );
            }
        }
        first = last + 1;
    }
}

std::vector<fastened_rails::hit> fastened_rails::lying( beam const &Beam ) const {

    return rails_on( Beam );
}

std::vector<glm::dvec2> fastened_rails::bare( beam const &Beam, beam_model const &Model, std::vector<fastening> const &Fastenings ) const {

    auto const span { plan( Beam.to - Beam.from ) };
    auto const length { glm::length( span ) };
    std::vector<glm::dvec2> result;
    for( auto const &rail : rails_on( Beam ) ) {
        auto const at { plan( Beam.from ) + span * ( rail.at / length ) };
        auto const under { std::ranges::any_of( Fastenings, [&]( fastening const &Fastening ) {
            auto const along { glm::dot( at - plan( Fastening.point ), Fastening.across ) };
            auto const a { Fastening.placed( Model.spans[ Fastening.part ].x, Fastening.scale ) };
            auto const b { Fastening.placed( Model.spans[ Fastening.part ].y, Fastening.scale ) };
            return along >= std::min( a, b ) - 0.01 && along <= std::max( a, b ) + 0.01; } ) };
        if( false == under ) {
            result.push_back( at );
        }
    }
    return result;
}

namespace {

// the fastenings of the rails across a timber fitted to the room between them (fastened_rails::fit())
class rail_fitting {

public:
    rail_fitting( std::vector<fastening> &Fastenings, beam const &Beam, beam_model const &Model );
    void run();

private:
    // those of one rail, from and to in the order along the timber
    using rail = std::pair<std::size_t, std::size_t>;

    double at( fastening const &Fastening ) const {
        return glm::dot( plan( Fastening.point ) - m_start, m_axis ); }
    // how far it reaches along the timber before and after where it is, at the scale
    glm::dvec2 reach( fastening const &Fastening, double Scale ) const;
    static double least( fastening const &Fastening );
    // the fastening of the rail of the index along the timber
    fastening &of( std::size_t const Member ) {
        return m_fastenings[ m_order[ Member ] ]; }
    fastening const &of( std::size_t const Member ) const {
        return m_fastenings[ m_order[ Member ] ]; }
    // the fastenings of two rails beside each other narrowed as little as they need to lie beside one another
    void narrow( rail const &First, rail const &Second );
    // how far the fastenings of the two rails lie over each other with those narrowed by the share
    double over( rail const &First, rail const &Second, std::vector<std::size_t> const &Narrowed, double Room, double Share ) const;
    bool chair( rail const &Rail ) const;
    bool checks( rail const &Rail ) const;
    bool faces( rail const &Rail, double Toward ) const;
    bool plates( rail const &Rail ) const;
    glm::dvec2 extent( rail const &Rail ) const;
    bool overlaps( rail const &First, rail const &Second, double const Apart ) const {
        return extent( First ).y + extent( Second ).x - Apart > fastening_gap; }
    void drop( rail const &Rail );
    // the plates of the rail with their end toward the rail beside Room from it, the other end kept where it is
    bool clip( rail const &Rail, double Toward, double Room );
    // the fastenings of the rail made plates of their own
    rail const &replate( rail const &Rail );
    // the brace of a chair where the rail beside comes too close for it, its slide plate kept
    bool brace( rail const &Rail, int Side, double Reaching = fastening_gap );
    // the first plate of the rail left, none: the count of the fastenings
    std::size_t plate( rail const &Rail ) const;
    // the fastenings of two rails beside each other, Apart along the timber, fitted to the room between them. returns: true if
    // the second rail is the one the next rail is fitted against
    bool settle( rail const &First, rail const &Second, double Apart );
    // of two rails with check rails, the one with its check rail toward the other one, lying on the fastening of the other
    // one then, goes in a plate cut short at that fastening, or without its own, the other one keeping its check rail seated.
    // returns: what settle() does then, or none where it isn't so
    std::optional<bool> settle_checks( rail const &First, rail const &Second, double Apart, glm::dvec2 const &Firstreach, glm::dvec2 const &Secondreach );
    // a rail in a plate still lying over the fastening of a rail beside held with more than a plate gets its plate cut short
    // at the edge of that fastening, as on one plate with it, or goes without its own if the plate would no longer be under it.
    // returns: false if the second rail goes without its own
    bool clip_plates( rail const &First, rail const &Second, double Apart );
    // the plates of two rails still lying over each other, as of the stock rails back to back, one plate under both
    void join_plates( rail const &First, rail const &Second, double Apart );

    std::vector<fastening> &m_fastenings;
    beam_model const &m_model;
    glm::dvec2 m_start;
    glm::dvec2 m_axis;
    std::vector<std::size_t> m_order; // the fastenings, those of one rail together, the rails in the order along the timber
    std::vector<rail> m_rails;
    std::vector<bool> m_dropped; // a rail still lying on the fastening of the rail beside it goes without one of its own, unless it's a chair
};

rail_fitting::rail_fitting( std::vector<fastening> &Fastenings, beam const &Beam, beam_model const &Model ) :
    m_fastenings { Fastenings },
    m_model { Model },
    m_start { plan( Beam.from ) },
    m_axis { glm::normalize( plan( Beam.to - Beam.from ) ) },
    m_order( Fastenings.size() ),
    m_dropped( Fastenings.size(), false ) {

    std::iota( m_order.begin(), m_order.end(), std::size_t { 0 } );
    std::ranges::stable_sort( m_order, [&]( std::size_t const Left, std::size_t const Right ) {
        return at( m_fastenings[ Left ] ) < at( m_fastenings[ Right ] ) - 1e-6; } );
    for( std::size_t index = 0; index < m_order.size(); ) {
        auto next { index + 1 };
        while( next < m_order.size() && at( of( next ) ) - at( of( index ) ) < 1e-6 ) {
            ++next;
        }
        m_rails.emplace_back( index, next );
        index = next;
    }
}

void rail_fitting::run() {

    for( std::size_t index = 1; index < m_rails.size(); ++index ) {
        narrow( m_rails[ index - 1 ], m_rails[ index ] );
    }
    auto kept { std::size_t { 0 } };
    for( std::size_t index = 1; index < m_rails.size(); ++index ) {
        auto const &first { m_rails[ kept ] };
        auto const &second { m_rails[ index ] };
        auto const apart { at( of( second.first ) ) - at( of( first.first ) ) };
        if( settle( first, second, apart ) ) {
            kept = index;
        }
    }
    std::vector<fastening> fitted;
    for( std::size_t index = 0; index < m_fastenings.size(); ++index ) {
        if( false == m_dropped[ index ] ) {
            fitted.push_back( m_fastenings[ index ] );
        }
    }
    m_fastenings = std::move( fitted );
}

glm::dvec2 rail_fitting::reach( fastening const &Fastening, double const Scale ) const {

    auto const &span { m_model.spans[ Fastening.part ] };
    auto const turn { glm::dot( Fastening.across, m_axis ) };
    auto const a { turn * Fastening.placed( span.x, Scale ) };
    auto const b { turn * Fastening.placed( span.y, Scale ) };
    return glm::dvec2 { -std::min( a, b ), std::max( a, b ) };
}

double rail_fitting::least( fastening const &Fastening ) {

    switch( Fastening.part ) {
        case part_plate: { return plate_least; }
        case part_slide: { return slide_least; }
        case part_check: { return Fastening.whole ? static_cast<double>( Fastening.scale ) : check_least; }
        default: { return 1.0; }
    }
}

void rail_fitting::narrow( rail const &First, rail const &Second ) {

    auto const [ firstfrom, firstto ] { First };
    auto const [ secondfrom, secondto ] { Second };
    auto const room { at( of( secondfrom ) ) - at( of( firstfrom ) ) - fastening_gap };
    // the ones of both reaching less toward the other as they're narrowed; with them narrowed by the share, how far the two
    // lie over each other
    std::vector<std::size_t> narrowed;
    for( auto member { firstfrom }; member < secondto; ++member ) {
        auto const &fastening { of( member ) };
        auto const side { member < firstto ? 1 : 0 };
        if( reach( fastening, std::min<double>( fastening.scale, least( fastening ) ) )[ side ] < reach( fastening, fastening.scale )[ side ] - 1e-6 ) {
            narrowed.push_back( m_order[ member ] );
        }
    }
    if( narrowed.empty() || over( First, Second, narrowed, room, 0.0 ) <= 0.0 ) {
        return;
    }
    auto share { 1.0 };
    if( over( First, Second, narrowed, room, 1.0 ) < 0.0 ) {
        auto low { 0.0 };
        for( int step = 0; step < 20; ++step ) {
            auto const middle { 0.5 * ( low + share ) };
            ( over( First, Second, narrowed, room, middle ) > 0.0 ? low : share ) = middle;
        }
    }
    for( auto const index : narrowed ) {
        auto &fastening { m_fastenings[ index ] };
        fastening.scale = static_cast<float>( glm::mix<double>( fastening.scale, least( fastening ), share ) );
    }
}

double rail_fitting::over( rail const &First, rail const &Second, std::vector<std::size_t> const &Narrowed, double const Room, double const Share ) const {

    auto after { 0.0 };
    auto before { 0.0 };
    for( auto member { First.first }; member < Second.second; ++member ) {
        auto const &fastening { of( member ) };
        auto const shrinks { std::ranges::find( Narrowed, m_order[ member ] ) != Narrowed.end() };
        auto const scale { shrinks ? glm::mix<double>( fastening.scale, least( fastening ), Share ) : fastening.scale };
        if( member < First.second ) {
            after = std::max( after, reach( fastening, scale ).y );
        }
        else {
            before = std::max( before, reach( fastening, scale ).x );
        }
    }
    return after + before - Room;
}

bool rail_fitting::chair( rail const &Rail ) const {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        if( of( member ).part == part_chair || of( member ).part == part_slide ) {
            return true;
        }
    }
    return false;
}

bool rail_fitting::checks( rail const &Rail ) const {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        auto const &fastening { of( member ) };
        if( fastening.part == part_check && false == fastening.both ) {
            return true;
        }
    }
    return false;
}

bool rail_fitting::faces( rail const &Rail, double const Toward ) const {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        auto const &fastening { of( member ) };
        if( fastening.part == part_check && false == fastening.both && glm::dot( fastening.across, m_axis ) * Toward > 0.0 ) {
            return true;
        }
    }
    return false;
}

bool rail_fitting::plates( rail const &Rail ) const {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        if( of( member ).part != part_plate ) {
            return false;
        }
    }
    return true;
}

glm::dvec2 rail_fitting::extent( rail const &Rail ) const {

    glm::dvec2 result { 0.0 };
    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        if( false == m_dropped[ m_order[ member ] ] ) {
            result = glm::max( result, reach( of( member ), of( member ).scale ) );
        }
    }
    return result;
}

void rail_fitting::drop( rail const &Rail ) {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        m_dropped[ m_order[ member ] ] = true;
    }
}

bool rail_fitting::clip( rail const &Rail, double const Toward, double const Room ) {

    if( Room < 0.0 ) {
        return false;
    }
    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        auto &fastening { of( member ) };
        auto const &span { m_model.spans[ fastening.part ] };
        auto const turn { glm::dot( fastening.across, m_axis ) };
        auto const toward { turn * Toward > 0.0 ? span.y : span.x };
        auto const away { turn * Toward > 0.0 ? span.x : span.y };
        // the other end where the narrowing left it, or as the plate was if that leaves too little of it
        auto stays { fastening.placed( away, fastening.scale ) };
        auto scale { ( Toward * turn * Room - stays ) / ( toward - away ) };
        if( scale < clip_least ) {
            stays = fastening.placed( away, 1.0 );
            scale = ( Toward * turn * Room - stays ) / ( toward - away );
        }
        if( scale < clip_least ) {
            return false;
        }
        fastening.pivot = static_cast<float>( away );
        fastening.shift = static_cast<float>( stays - away );
        fastening.scale = static_cast<float>( scale );
    }
    return true;
}

rail_fitting::rail const &rail_fitting::replate( rail const &Rail ) {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        auto &fastening { of( member ) };
        fastening.part = part_plate;
        fastening.scale = 1.f;
        fastening.pivot = 0.f;
        fastening.shift = 0.f;
    }
    return Rail;
}

bool rail_fitting::brace( rail const &Rail, int const Side, double const Reaching ) {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        auto const &fastening { of( member ) };
        if( fastening.part == part_chair && false == m_dropped[ m_order[ member ] ] && reach( fastening, fastening.scale )[ Side ] > Reaching ) {
            m_dropped[ m_order[ member ] ] = true;
            return true;
        }
    }
    return false;
}

std::size_t rail_fitting::plate( rail const &Rail ) const {

    for( auto member { Rail.first }; member < Rail.second; ++member ) {
        if( of( member ).part == part_plate && false == m_dropped[ m_order[ member ] ] ) {
            return m_order[ member ];
        }
    }
    return m_fastenings.size();
}

bool rail_fitting::settle( rail const &First, rail const &Second, double const Apart ) {

    if( false == overlaps( First, Second, Apart ) ) {
        return true;
    }
    auto firstreach { extent( First ) };
    auto secondreach { extent( Second ) };
    // a rail lying on the brace of a chair beside takes the brace away
    if( brace( First, 1, Apart ) || brace( Second, 0, Apart ) ) {
        if( false == overlaps( First, Second, Apart ) ) {
            return true;
        }
        firstreach = extent( First );
        secondreach = extent( Second );
    }
    if( auto const settled { settle_checks( First, Second, Apart, firstreach, secondreach ) }; settled.has_value() ) {
        return *settled;
    }
    if( false == chair( Second ) && Apart <= firstreach.y && ( false == checks( Second ) || checks( First ) ) ) {
        drop( Second );
        return false;
    }
    if( false == chair( First ) && Apart <= secondreach.x && ( false == checks( First ) || checks( Second ) ) ) {
        drop( First );
    }
    else {
        brace( First, 1 );
        if( overlaps( First, Second, Apart ) ) {
            brace( Second, 0 );
        }
    }
    if( false == clip_plates( First, Second, Apart ) ) {
        return false;
    }
    join_plates( First, Second, Apart );
    return true;
}

std::optional<bool> rail_fitting::settle_checks( rail const &First, rail const &Second, double const Apart, glm::dvec2 const &Firstreach, glm::dvec2 const &Secondreach ) {

    if( false == checks( First ) || false == checks( Second ) || faces( First, 1.0 ) == faces( Second, -1.0 ) ) {
        return std::nullopt;
    }
    if( faces( First, 1.0 ) && Apart - check_seats <= Secondreach.x ) {
        if( false == clip( replate( First ), 1.0, Apart - Secondreach.x - fastening_gap ) ) {
            drop( First );
        }
        return true;
    }
    if( faces( Second, -1.0 ) && Apart - check_seats <= Firstreach.y ) {
        if( false == clip( replate( Second ), -1.0, Apart - Firstreach.y - fastening_gap ) ) {
            drop( Second );
        }
        return false;
    }
    return std::nullopt;
}

bool rail_fitting::clip_plates( rail const &First, rail const &Second, double const Apart ) {

    if( false == overlaps( First, Second, Apart ) ) {
        return true;
    }
    if( plates( Second ) && false == plates( First ) ) {
        if( false == clip( Second, -1.0, Apart - extent( First ).y - fastening_gap ) ) {
            drop( Second );
            return false;
        }
    }
    else if( plates( First ) && false == plates( Second ) && false == clip( First, 1.0, Apart - extent( Second ).x - fastening_gap ) ) {
        drop( First );
    }
    return true;
}

void rail_fitting::join_plates( rail const &First, rail const &Second, double const Apart ) {

    auto const firstplate { plate( First ) };
    auto const secondplate { plate( Second ) };
    if( firstplate >= m_fastenings.size() || secondplate >= m_fastenings.size() ) {
        return;
    }
    auto &one { m_fastenings[ firstplate ] };
    auto const &other { m_fastenings[ secondplate ] };
    auto const from { -reach( one, one.scale ).x };
    auto const to { Apart + reach( other, other.scale ).y };
    if( reach( one, one.scale ).y + reach( other, other.scale ).x > Apart ) {
        auto const &span { m_model.spans[ part_plate ] };
        auto const turn { glm::dot( one.across, m_axis ) };
        auto const scale { ( to - from ) / ( span.y - span.x ) };
        one.pivot = 0.f;
        one.scale = static_cast<float>( scale );
        one.shift = static_cast<float>( ( turn > 0.0 ? from : -to ) - scale * span.x );
        m_dropped[ secondplate ] = true;
    }
}

} // namespace

void fastened_rails::fit( std::vector<fastening> &Fastenings, beam const &Beam, beam_model const &Model ) {

    rail_fitting { Fastenings, Beam, Model }.run();
}

namespace {

// where along the timber, from start along axis, the fastening reaches, from and to
glm::dvec2 fastening_reach( fastening const &Fastening, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model ) {

    auto const at { glm::dot( plan( Fastening.point ) - start, axis ) };
    auto const turn { glm::dot( Fastening.across, axis ) };
    auto const &span { Model.spans[ Fastening.part ] };
    auto const a { at + turn * Fastening.placed( span.x, Fastening.scale ) };
    auto const b { at + turn * Fastening.placed( span.y, Fastening.scale ) };
    return glm::dvec2 { std::min( a, b ), std::max( a, b ) };
}

// the fastening holds the rail: the rail lies within its reach, and it isn't a chair
bool holds( fastening const &Fastening, fastened_rails::hit const &Rail, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model ) {

    auto const reach { fastening_reach( Fastening, start, axis, Model ) };
    return Fastening.part != part_chair && Rail.at >= reach.x && Rail.at <= reach.y;
}

// how far the fastening is moved up: as far as the least raised of the raised rails it holds; 0 for none
double raised( fastening const &Fastening, std::vector<fastened_rails::hit> const &Rails, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model ) {

    auto lift { 0.0 };
    for( auto const &rail : Rails ) {
        if( rail.rise >= pad_least && holds( Fastening, rail, start, axis, Model ) ) {
            lift = ( lift > 0.0 ? std::min( lift, rail.rise ) : rail.rise );
        }
    }
    return lift;
}

} // namespace

void fastened_rails::lift( std::vector<fastening> &Fastenings, std::vector<hit> const &Rails, beam const &Beam, beam_model const &Model ) {

    if( std::ranges::none_of( Rails, []( hit const &Rail ) { return Rail.rise > 0.0; } ) ) {
        return;
    }
    auto const start { plan( Beam.from ) };
    auto const axis { glm::normalize( plan( Beam.to - Beam.from ) ) };
    auto const padpart { Model.parts[ part_slide ] != nullptr ? part_slide : part_plate };
    auto const &padspan { Model.spans[ padpart ] };
    auto const &padheights { Model.heights[ padpart ] };
    // a pad on the timber under the fastening, along its across from Low to High, up from Bottom to Top in the model
    auto const pad = [&]( fastening const &Over, double const Low, double const High, float const Bottom, float const Top ) {
        fastening result { padpart, Over.point, Over.across };
        result.scale = static_cast<float>( ( High - Low ) / ( padspan.y - padspan.x ) );
        result.shift = static_cast<float>( Low - result.scale * padspan.x );
        result.lift = Bottom - padheights.x;
        result.height = ( Top - Bottom ) / std::max( 0.001f, padheights.y - padheights.x );
        result.pad = true;
        return result; };
    std::vector<fastening> pads;
    for( auto &fastening : Fastenings ) {
        if( fastening.pad || fastening.part == part_chair ) {
            continue;
        }
        // moved up on a pad as wide as it as far as the least raised of the raised rails it holds, a rail not raised sunk in it
        auto const lift { raised( fastening, Rails, start, axis, Model ) };
        if( lift <= 0.0 ) {
            continue;
        }
        auto const &span { Model.spans[ fastening.part ] };
        auto const a { fastening.placed( span.x, fastening.scale ) };
        auto const b { fastening.placed( span.y, fastening.scale ) };
        pads.push_back( pad( fastening, std::min( a, b ), std::max( a, b ), Model.bed, Model.heights[ fastening.part ].x + static_cast<float>( lift ) ) );
        fastening.lift = static_cast<float>( lift );
    }
    // a rail raised more than its fastening on a pad of its own on it, as wide as its foot, short of the rails beside
    for( std::size_t index = 0; index < Rails.size(); ++index ) {
        auto const &rail { Rails[ index ] };
        auto const under { std::ranges::find_if( Fastenings, [&]( fastening const &Fastening ) {
            return false == Fastening.pad && holds( Fastening, rail, start, axis, Model ); } ) };
        if( under == Fastenings.end() || rail.rise - under->lift < pad_least ) {
            continue;
        }
        auto low { rail.foot };
        auto high { rail.foot };
        if( index > 0 ) {
            low = std::min( low, 0.5 * ( rail.at - Rails[ index - 1 ].at ) - fastening_gap );
        }
        if( index + 1 < Rails.size() ) {
            high = std::min( high, 0.5 * ( Rails[ index + 1 ].at - rail.at ) - fastening_gap );
        }
        if( low + high < pad_narrowest ) {
            continue;
        }
        fastening const at { padpart, Beam.from + ( Beam.to - Beam.from ) * ( rail.at / glm::length( plan( Beam.to - Beam.from ) ) ), axis };
        pads.push_back( pad( at, -low, high, Model.seat + under->lift, Model.seat + static_cast<float>( rail.rise ) ) );
    }
    Fastenings.insert( Fastenings.end(), pads.begin(), pads.end() );
}

namespace {

// the fastenings of the timber counted into the row of its track, with those lying over one another along it and the rails lying over
// none of them
void check_beam( fastening_row &Row, fastened_rails const &Rails, beam const &Beam, beam_model const &Model ) {

    auto const start { plan( Beam.from ) };
    auto const axis { glm::normalize( plan( Beam.to - Beam.from ) ) };
    struct footprint {
        double from;
        double to;
        int part;
        glm::dvec3 point;
    };
    std::vector<footprint> footprints;
    auto const fastenings { Rails.on( Beam, Model ) };
    for( auto const &at : Rails.bare( Beam, Model, fastenings ) ) {
        Row.bares.push_back( at );
    }
    for( auto const &fastening : fastenings ) {
        if( fastening.pad ) {
            continue;
        }
        ++Row.parts[ fastening.part ];
        auto const at { glm::dot( plan( fastening.point ) - start, axis ) };
        auto const turn { glm::dot( fastening.across, axis ) };
        auto const a { at + turn * fastening.placed( Model.spans[ fastening.part ].x, fastening.scale ) };
        auto const b { at + turn * fastening.placed( Model.spans[ fastening.part ].y, fastening.scale ) };
        footprints.emplace_back( std::min( a, b ), std::max( a, b ), fastening.part, fastening.point );
    }
    std::ranges::sort( footprints, []( footprint const &Left, footprint const &Right ) { return Left.from < Right.from; } );
    for( std::size_t index = 1; index < footprints.size(); ++index ) {
        auto const over { footprints[ index - 1 ].to - footprints[ index ].from };
        if( over <= fastening_overlap ) {
            continue;
        }
        ++Row.overlaps;
        Row.cases.push_back( { { footprints[ index - 1 ].part, footprints[ index ].part }, glm::length( plan( footprints[ index ].point - footprints[ index - 1 ].point ) ), over, footprints[ index ].point } );
        if( over > Row.worst ) {
            Row.worst = over;
            Row.worstat = footprints[ index ].point;
            Row.worstparts = std::string { part_names[ footprints[ index - 1 ].part ] } + "/" + part_names[ footprints[ index ].part ];
        }
    }
}

} // namespace

std::vector<fastening_row> check_fastenings() {

    std::vector<fastening_row> result;
    for( auto *track : simulation::Paths.sequence() ) {
        if( track == nullptr || track->m_editorremoved || false == track->m_sleepers3d.active ) {
            continue;
        }
        auto const beams { place( *track ) };
        auto const *model { timber_model( *track, beams ) };
        if( model == nullptr || false == model->fastened() ) {
            continue;
        }
        fastening_row row;
        row.track = track->name();
        std::optional<fastened_rails> rails;
        for( auto const &beam : beams ) {
            if( beam.plain ) {
                continue;
            }
            if( false == rails.has_value() ) {
                rails.emplace( *track );
            }
            ++row.beams;
            check_beam( row, *rails, beam, *model );
        }
        if( row.beams > 0 ) {
            result.push_back( std::move( row ) );
        }
    }
    return result;
}

namespace {

// a check rail by points along its middle
struct check_line {
    check_rail_gap gap;
    std::vector<glm::dvec2> points;
    glm::dvec2 low { std::numeric_limits<double>::max() };
    glm::dvec2 high { std::numeric_limits<double>::lowest() };
};

// the check rail of the line, within check along the path of the segment, by points along its middle; the line added to the lines
// with two points at least
void add_check_line( std::vector<check_line> &lines, check_line &&line, TSegment const &Segment, glm::dvec2 const &check, double const length, double const middle ) {

    auto const side { line.gap.side };
    auto const from { std::max( 0.0, check.x ) };
    auto const to { std::min( length, check.y ) };
    auto const count { static_cast<int>( std::ceil( ( to - from ) / fastening_step ) ) };
    for( int step = 0; step <= count && to > from; ++step ) {
        glm::dvec3 point;
        glm::dvec3 across;
        Segment.plan_frame( from + ( to - from ) * step / std::max( 1, count ), point, across );
        auto const flat { plan( across ) };
        if( glm::length( flat ) < 1e-9 ) {
            continue;
        }
        auto const inward { glm::normalize( flat ) * static_cast<double>( -side ) };
        auto const position { plan( point ) - inward * ( middle - check_seats ) };
        line.points.push_back( position );
        line.low = glm::min( line.low, position );
        line.high = glm::max( line.high, position );
    }
    if( line.points.size() > 1 ) {
        lines.push_back( std::move( line ) );
    }
}

// the check rails of the track, and the guard rails of its crossings at wide angles
void add_check_lines( std::vector<check_line> &lines, TTrack &Track ) {

    auto const size { Track.rail_dimensions() };
    auto const middle { 0.5 * std::abs( Track.fTrackWidth ) + size.web };
    auto const &checks { track_rails::rail_checks( Track ) };
    for( int path = 0; path < path_count( Track ); ++path ) {
        auto const *segment { path_segment( Track, path ) };
        if( segment == nullptr ) {
            continue;
        }
        auto const length { segment->GetLength() };
        for( auto const side : { -1, 1 } ) {
            // the check rails and the guard rails of the crossings at wide angles
            auto spans { Track.m_railguards[ path ][ side > 0 ? 1 : 0 ] };
            for( auto const &check : checks[ path ][ side > 0 ? 1 : 0 ] ) {
                spans.emplace_back( check.from, check.to );
            }
            for( auto const &check : spans ) {
                add_check_line( lines, check_line { { Track.name(), path, side, check.x, check.y } }, *segment, check, length, middle );
            }
        }
    }
}

// the point lies over one of the fastenings of a timber, within its reach across; Whole: over one holding more rails than its seats
// only
bool under_fastening( std::vector<fastening> const &fastenings, beam_model const &Model, glm::dvec2 const &Point, bool const Whole ) {

    return std::ranges::any_of( fastenings, [&]( fastening const &Fastening ) {
        if( Whole && false == Fastening.whole ) {
            return false;
        }
        auto const along { glm::dot( Point - plan( Fastening.point ), Fastening.across ) };
        auto const a { Fastening.placed( Model.spans[ Fastening.part ].x, Fastening.scale ) };
        auto const b { Fastening.placed( Model.spans[ Fastening.part ].y, Fastening.scale ) };
        return along >= std::min( a, b ) && along <= std::max( a, b ); } );
}

// where the timber from start along span first crosses the check rail of the line; none where it doesn't
std::optional<glm::dvec2> crossing( check_line const &line, glm::dvec2 const &start, glm::dvec2 const &span ) {

    for( std::size_t point = 1; point < line.points.size(); ++point ) {
        auto const chord { line.points[ point ] - line.points[ point - 1 ] };
        double u;
        if( double v; false == track_rails::meet( start, span, line.points[ point - 1 ], chord, 1e-12, u, v ) || u < 0.0 || u > 1.0 || v < 0.0 || v >= 1.0 ) {
            continue;
        }
        return start + span * u;
    }
    return std::nullopt;
}

// the check rails the timber crosses counted, and those of them with no seat of its fastenings under them
void seat_beam( std::vector<check_line> &lines, std::vector<std::size_t> &timbers, beam const &Beam, std::vector<fastening> const &fastenings, beam_model const &Model ) {

    auto const start { plan( Beam.from ) };
    auto const span { plan( Beam.to - Beam.from ) };
    auto const low { glm::min( start, start + span ) };
    auto const high { glm::max( start, start + span ) };
    std::vector<glm::dvec2> seats;
    for( auto const &fastening : fastenings ) {
        if( fastening.pad ) {
            continue;
        }
        seats.push_back( plan( fastening.point ) + fastening.across * fastening.placed( 0.0, fastening.scale ) );
        if( fastening.part == part_check ) {
            seats.push_back( plan( fastening.point ) + fastening.across * fastening.placed( check_seats, fastening.scale ) );
        }
    }
    for( std::size_t index = 0; index < lines.size(); ++index ) {
        auto &line { lines[ index ] };
        if( line.high.x < low.x || line.low.x > high.x || line.high.y < low.y || line.low.y > high.y ) {
            continue;
        }
        auto const at { crossing( line, start, span ) };
        if( false == at.has_value() ) {
            continue;
        }
        ++timbers[ index ];
        // in a seat, or on a fastening holding all the rails over it
        if( under_fastening( fastenings, Model, *at, true ) || std::ranges::any_of( seats, [&]( glm::dvec2 const &Seat ) {
                return glm::length( Seat - *at ) < 0.03; } ) ) {
            continue;
        }
        if( line.gap.bare == 0.0 ) {
            line.gap.at = *at;
        }
        line.gap.bare += 1.0;
        if( false == under_fastening( fastenings, Model, *at, false ) ) {
            ++line.gap.unsupported;
        }
    }
}

} // namespace

std::vector<check_rail_gap> check_rail_seats() {

    // the check rails, by points along their middle
    std::vector<check_line> lines;
    for( auto *track : simulation::Paths.sequence() ) {
        if( track == nullptr || track->m_editorremoved || false == bedded( *track ) || false == track_rails::cut_rails( *track ) ) {
            continue;
        }
        add_check_lines( lines, *track );
    }
    // where each timber with the fastenings crosses a check rail, a seat of a fastening of the timber there
    std::vector<std::size_t> timbers( lines.size(), 0 );
    for( auto *track : simulation::Paths.sequence() ) {
        if( track == nullptr || track->m_editorremoved || false == track->m_sleepers3d.active ) {
            continue;
        }
        auto const beams { place( *track ) };
        auto const *model { timber_model( *track, beams ) };
        if( model == nullptr || false == model->fastened() ) {
            continue;
        }
        std::optional<fastened_rails> rails;
        for( auto const &beam : beams ) {
            if( beam.plain ) {
                continue;
            }
            if( false == rails.has_value() ) {
                rails.emplace( *track );
            }
            seat_beam( lines, timbers, beam, rails->on( beam, *model ), *model );
        }
    }
    std::vector<check_rail_gap> result;
    for( std::size_t index = 0; index < lines.size(); ++index ) {
        if( lines[ index ].gap.bare > 0.0 ) {
            lines[ index ].gap.timbers = timbers[ index ];
            result.push_back( lines[ index ].gap );
        }
    }
    return result;
}

} // namespace track_sleepers
