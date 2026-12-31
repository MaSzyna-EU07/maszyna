/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/catenary_follow.h"

#include "world/catenary_suspension.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace catenary {

namespace {

double constexpr kUneven { 0.01 };  // m: tracks under one structure apart by more are told
double constexpr kMoved { 0.001 };  // m: a wire elsewhere than it was left was moved by hand
double constexpr kStill { 1e-9 };

glm::dvec3
point_of( std::array<double, 3> const &Point ) {
    return { Point[ 0 ], Point[ 1 ], Point[ 2 ] };
}

} // namespace

// one change followed
class follower::run {
public:
    run( follower &Owner, rails_changed const &Change ) : owner { Owner }, change { Change }, structures { catenary_scene_structures_standing() }, moves( structures.size() ) {
        for( std::size_t structure = 0; structure < structures.size(); ++structure ) {
            for( auto const index : structures[ structure ].suspensions ) {
                suspension_structure[ index ] = structure;
                names.try_emplace( { catenary_scene_file_of( index ), catenary_scene_get( index )->name }, index );
            }
            for( auto const index : structures[ structure ].anchors ) { anchors.try_emplace( { catenary_anchor_file( index ), catenary_anchor_get( index )->name }, index ); }
        }
        for( std::size_t index = 0; index < catenary_chain_size(); ++index ) { read_chain( index ); }
    }

    outcome go() {
        for( std::size_t structure = 0; structure < structures.size(); ++structure ) { over_tracks( structure ); }
        // over no track: with the poles next to it which are over one
        std::vector<std::pair<std::size_t, double>> between;
        for( auto const structure : between_led() ) {
            if( auto const by { with_neighbours( structure ) }; by.has_value() ) { between.emplace_back( structure, *by ); }
        }
        for( auto const &[ structure, by ] : between ) { moves[ structure ] = by; }
        for( std::size_t structure = 0; structure < structures.size(); ++structure ) { anchors_alone( structure ); }
        for( std::size_t structure = 0; structure < structures.size(); ++structure ) { raise( structure ); }
        return std::move( result );
    }

private:
    using name = std::pair<std::string, std::string>;

    void read_chain( std::size_t const Index ) {
        auto const *chain { catenary_chain_get( Index ) };
        if( chain == nullptr ) { return; }
        auto const file { catenary_chain_file( Index ) };
        std::vector<std::size_t> members;
        for( auto const &member : chain->suspensions ) {
            if( auto const found { names.find( name { file, member } ) }; found != names.end() ) { members.push_back( found->second ); }
        }
        if( members.empty() ) { return; }
        for( auto const &[ anchored, end ] : { std::pair { &chain->anchor_start, members.front() }, std::pair { &chain->anchor_start_contact, members.front() },
                                               std::pair { &chain->anchor_end, members.back() }, std::pair { &chain->anchor_end_contact, members.back() } } ) {
            if( auto const found { anchors.find( name { file, *anchored } ) }; found != anchors.end() ) { anchor_ends.try_emplace( found->second, end ); }
        }
        for( std::size_t position = 0; position < members.size(); ++position ) { places[ members[ position ] ].emplace_back( chains.size(), position ); }
        chains.push_back( std::move( members ) );
    }

    // the rail under a wire before the change and now
    struct rail_pair {
        key element;
        glm::dvec3 wire;
        double before;
        double now;
    };

    std::optional<rail_pair> rail_of( key const &Element, glm::dvec3 const &Wire, std::optional<double> Before, std::optional<double> const &Now ) const {
        auto const kept { owner.fitted.find( Element ) };
        // the rail it was left over last, also where that track was taken away since, or where two of them meet with a step
        if( kept != owner.fitted.end() && glm::length( kept->second.wire - Wire ) < kMoved ) { Before = kept->second.last; }
        if( false == Before.has_value() ) { return std::nullopt; }
        return rail_pair { Element, Wire, *Before, Now.value_or( *Before ) };
    }

    // by how much a structure led by these rails goes
    double lead( std::vector<rail_pair> const &Rails, std::string const &Name ) {
        // a wire moved by hand since: the structure fits the rails as they were before this change
        auto const fits { std::ranges::all_of( Rails, [ this ]( rail_pair const &Rail ) {
            auto const kept { owner.fitted.find( Rail.element ) };
            return kept != owner.fitted.end() && glm::length( kept->second.wire - Rail.wire ) < kMoved; } ) };
        auto before { std::numeric_limits<double>::lowest() };
        auto now { std::numeric_limits<double>::lowest() };
        auto lowest { std::numeric_limits<double>::max() };
        for( auto const &rail : Rails ) {
            auto &kept { owner.fitted[ rail.element ] };
            if( false == fits ) { kept.fit = rail.before; }
            before = std::max( before, rail.before - kept.fit );
            now = std::max( now, rail.now - kept.fit );
            lowest = std::min( lowest, rail.now - kept.fit );
        }
        auto const by { now - before };
        for( auto const &rail : Rails ) {
            auto &kept { owner.fitted[ rail.element ] };
            kept.last = rail.now;
            kept.wire = rail.wire + glm::dvec3 { 0.0, by, 0.0 };
        }
        if( now - lowest > kUneven ) { result.uneven.emplace_back( Name, now - lowest, Rails.front().wire ); }
        return by;
    }

    std::string name_of( catenary_structure const &Structure ) const {
        if( false == Structure.gantries.empty() ) { return catenary_gantry_get( Structure.gantries.front() )->name; }
        if( false == Structure.suspensions.empty() ) { return catenary_scene_get( Structure.suspensions.front() )->name; }
        return Structure.anchors.empty() ? std::string {} : catenary_anchor_get( Structure.anchors.front() )->name;
    }

    void over_tracks( std::size_t const Structure ) {
        auto const &structure { structures[ Structure ] };
        auto const wired = []( std::size_t const Index ) { return catenary_scene_get( Index )->has_at; };
        auto const touched = [ this, &wired ]( std::size_t const Index ) { return wired( Index ) && change.touches( point_of( catenary_scene_get( Index )->at ) ); };
        if( std::ranges::none_of( structure.suspensions, touched ) ) { return; }
        std::vector<rail_pair> found;
        for( auto const index : structure.suspensions ) {
            if( false == wired( index ) ) { continue; }
            auto const wire { point_of( catenary_scene_get( index )->at ) };
            if( auto const rail { rail_of( { catenary_raise::element::suspension, index }, wire, change.before.under( wire ), change.now.under( wire ) ) }; rail.has_value() ) { found.push_back( *rail ); }
        }
        if( false == found.empty() ) { moves[ Structure ] = lead( found, name_of( structure ) ); }
    }

    // whether the suspension is over a track the change didn't touch (such a structure stays)
    bool over_track( std::size_t const Index ) const {
        auto const *data { catenary_scene_get( Index ) };
        return data->has_at && change.now.under( point_of( data->at ) ).has_value();
    }

    // the nearest pole over a track from the place in the chain, in steps of Step: by how much it goes
    std::optional<double> next_led( std::vector<std::size_t> const &Chain, std::size_t const Position, int const Step ) const {
        for( auto position { static_cast<std::ptrdiff_t>( Position ) + Step }; position >= 0 && position < std::ssize( Chain ); position += Step ) {
            auto const index { Chain[ static_cast<std::size_t>( position ) ] };
            if( auto const &led { moves[ suspension_structure.at( index ) ] }; led.has_value() ) { return led; }
            if( over_track( index ) ) { return 0.0; }
        }
        return std::nullopt;
    }

    // the structures over no track in the chains of the ones which go, up to the next one over a track
    std::set<std::size_t> between_led() const {
        std::set<std::size_t> found;
        for( std::size_t structure = 0; structure < structures.size(); ++structure ) {
            if( false == moves[ structure ].has_value() || std::abs( *moves[ structure ] ) < kStill ) { continue; }
            for( auto const index : structures[ structure ].suspensions ) {
                auto const listed { places.find( index ) };
                if( listed == places.end() ) { continue; }
                for( auto const &[ chain, position ] : listed->second ) {
                    gather_loose( chains[ chain ], position, -1, found );
                    gather_loose( chains[ chain ], position, 1, found );
                }
            }
        }
        return found;
    }

    void gather_loose( std::vector<std::size_t> const &Chain, std::size_t const Position, int const Step, std::set<std::size_t> &Found ) const {
        for( auto position { static_cast<std::ptrdiff_t>( Position ) + Step }; position >= 0 && position < std::ssize( Chain ); position += Step ) {
            auto const index { Chain[ static_cast<std::size_t>( position ) ] };
            auto const structure { suspension_structure.at( index ) };
            if( moves[ structure ].has_value() || over_track( index ) ) { return; }
            Found.insert( structure );
        }
    }

    // half and half of the ones before and after: tracks taken back bring it back
    std::optional<double> with_neighbours( std::size_t const Structure ) const {
        // another wire of it over a track: it stays with that one
        if( std::ranges::any_of( structures[ Structure ].suspensions, [ this ]( std::size_t const Index ) { return over_track( Index ); } ) ) { return std::nullopt; }
        auto sum { 0.0 };
        auto count { 0 };
        auto const add = [ &sum, &count ]( std::optional<double> const &Led ) {
            if( false == Led.has_value() ) { return; }
            sum += *Led;
            ++count;
        };
        for( auto const index : structures[ Structure ].suspensions ) {
            auto const listed { places.find( index ) };
            if( listed == places.end() ) { continue; }
            for( auto const &[ chain, position ] : listed->second ) {
                add( next_led( chains[ chain ], position, -1 ) );
                add( next_led( chains[ chain ], position, 1 ) );
            }
        }
        return count > 0 ? std::optional { sum / count } : std::nullopt;
    }

    // poles of anchorings alone: with the track their wires end over, as far as it goes, then with the last pole
    void anchors_alone( std::size_t const Structure ) {
        auto const &structure { structures[ Structure ] };
        if( false == structure.suspensions.empty() || structure.anchors.empty() || false == structure.gantries.empty() ) { return; }
        std::vector<rail_pair> found;
        std::optional<double> last;
        for( auto const index : structure.anchors ) {
            auto const end { anchor_ends.find( index ) };
            if( end == anchor_ends.end() ) { continue; }
            auto const pole { point_of( catenary_anchor_get( index )->pole ) };
            auto const wire { point_of( catenary_scene_get( end->second )->at ) };
            if( auto const &led { moves[ suspension_structure.at( end->second ) ] }; led.has_value() ) { last = std::max( last.value_or( *led ), *led ); }
            if( false == change.touches( pole ) && false == change.touches( wire ) ) { continue; }
            if( auto const rail { rail_of( { catenary_raise::element::anchor, index }, pole, change.before.beside( pole, wire ), change.now.beside( pole, wire ) ) }; rail.has_value() ) { found.push_back( *rail ); }
        }
        moves[ Structure ] = found.empty() ? last : lead( found, name_of( structure ) );
    }

    void raise( std::size_t const Structure ) {
        auto const by { moves[ Structure ].value_or( 0.0 ) };
        if( std::abs( by ) < kStill ) { return; }
        using enum catenary_raise::element;
        for( auto const index : structures[ Structure ].suspensions ) { result.raises.emplace_back( suspension, index, by ); }
        for( auto const index : structures[ Structure ].gantries ) { result.raises.emplace_back( gantry, index, by ); }
        for( auto const index : structures[ Structure ].anchors ) { result.raises.emplace_back( anchor, index, by ); }
    }

    follower &owner;
    rails_changed const &change;
    std::vector<catenary_structure> structures;
    std::vector<std::optional<double>> moves;
    std::map<std::size_t, std::size_t> suspension_structure;
    std::map<name, std::size_t, std::less<>> names;
    std::map<name, std::size_t, std::less<>> anchors;
    std::vector<std::vector<std::size_t>> chains;                                               // the suspensions of each, in order
    std::map<std::size_t, std::vector<std::pair<std::size_t, std::size_t>>> places;             // of a suspension: chain, place in it
    std::map<std::size_t, std::size_t> anchor_ends;                                             // of an anchoring: the last suspension before it
    outcome result;
};

follower::outcome
follower::follow( rails_changed const &Change ) {
    return run { *this, Change }.go();
}

} // namespace catenary
