#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_plan_grid.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

// the grid of the poles in plan, which the catenary asks for the nearest pole of every part while loading: it has to give every
// point within the distance it was made for, in the order of the points, as the scan of all of them did

namespace {

struct place {
    double x;
    double z;
};

} // namespace

TEST_CASE("the grid in plan gives every point within its reach, in their order") {
    double constexpr reach { 3.0 };
    // points spread evenly over 80 x 80 m by the fractional parts of multiples of irrational numbers (no random numbers needed)
    auto const spread = []( std::size_t const Index, double const Step ) {
        auto const turn { static_cast<double>( Index ) * Step };
        return -40.0 + 80.0 * ( turn - std::floor( turn ) );
    };
    std::vector<place> places;
    catenary::plan_grid<std::size_t> grid { reach };
    for( std::size_t index = 0; index < 2000; ++index ) {
        place const point { spread( index, 0.6180339887 ), spread( index, 0.7548776662 ) };
        places.push_back( point );
        grid.add( index, point.x, point.z );
    }
    for( std::size_t query = 0; query < 500; ++query ) {
        place const at { spread( query, 0.4142135624 ), spread( query, 0.7320508076 ) };
        auto const found { grid.around( at.x, at.z ) };
        CHECK( std::ranges::is_sorted( found ) );
        CHECK( std::ranges::adjacent_find( found ) == found.end() );
        for( std::size_t index = 0; index < places.size(); ++index ) {
            auto const dx { places[ index ].x - at.x };
            auto const dz { places[ index ].z - at.z };
            if( dx * dx + dz * dz < reach * reach ) { CHECK( std::ranges::binary_search( found, index ) ); }
        }
    }
}

TEST_CASE("the grid in plan finds points on the edges of its cells and on the negative side") {
    catenary::plan_grid<int> grid { 3.0 };
    grid.add( 1, -3.0, 0.0 );
    grid.add( 2, 2.999, -0.001 );
    grid.add( 3, -100.0, -100.0 );
    CHECK( grid.around( -0.001, 0.0 ) == std::vector { 1, 2 } );
    CHECK( grid.around( -102.5, -97.5 ) == std::vector { 3 } );
    CHECK( grid.around( 10.0, 10.0 ).empty() );
}

TEST_CASE("the grid in plan leaves out points that aren't finite and isn't near anything at one") {
    auto constexpr nan { std::numeric_limits<double>::quiet_NaN() };
    auto constexpr infinity { std::numeric_limits<double>::infinity() };
    catenary::plan_grid<int> grid { 3.0 };
    grid.add( 1, nan, 0.0 );
    grid.add( 2, 0.0, infinity );
    grid.add( 3, 1e300, -1e300 );
    grid.add( 4, 0.0, 0.0 );
    CHECK( grid.around( 0.0, 0.0 ) == std::vector { 4 } );
    CHECK( grid.around( nan, 0.0 ).empty() );
    CHECK( grid.around( 1e300, -1e300 ) == std::vector { 3 } );
}
