/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace catenary {

// entries at points in plan (x, z), in square cells as wide as the farthest distance asked for. around() gives every entry up to
// that distance from a point (and some farther), sorted: a search over them meets the near ones in the order a scan of all the
// entries in their order would, so it finds the same one. For the look-ups the catenary does for every part while loading
template <typename Entry_>
class plan_grid {
public:
    explicit plan_grid( double const Reach ) : reach { Reach } {}

    void add( Entry_ const &Entry, double const X, double const Z ) {
        // a point that isn't finite is near nothing
        if( false == std::isfinite( X ) || false == std::isfinite( Z ) ) { return; }
        cells[ key( cell_of( X ), cell_of( Z ) ) ].push_back( Entry );
    }

    std::vector<Entry_> around( double const X, double const Z ) const {
        std::vector<Entry_> result;
        if( false == std::isfinite( X ) || false == std::isfinite( Z ) ) { return result; }
        auto const x { cell_of( X ) };
        auto const z { cell_of( Z ) };
        for( auto i { x - 1 }; i <= x + 1; ++i ) {
            for( auto k { z - 1 }; k <= z + 1; ++k ) {
                if( auto const found { cells.find( key( i, k ) ) }; found != cells.end() ) { result.insert( result.end(), found->second.begin(), found->second.end() ); }
            }
        }
        std::ranges::sort( result );
        return result;
    }

private:
    std::int64_t cell_of( double const Value ) const {
        // far beyond any scenery: clamped, so the cell fits its type (points there only share a cell)
        return static_cast<std::int64_t>( std::clamp( std::floor( Value / reach ), -1e15, 1e15 ) );
    }
    // cells that share a key only add entries farther away
    static std::uint64_t key( std::int64_t const X, std::int64_t const Z ) {
        return ( static_cast<std::uint64_t>( X ) << 32 ) ^ static_cast<std::uint32_t>( Z );
    }

    double reach;
    std::unordered_map<std::uint64_t, std::vector<Entry_>> cells;
};

} // namespace catenary
