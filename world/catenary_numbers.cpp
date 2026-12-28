#include "stdafx.h"
#include "world/catenary_numbers.h"
#include "world/catenary_digits.h"

#include <algorithm>
#include <string>

namespace catenary {

namespace {

// width of the row of digits Text in heights of a digit
double row_width( std::string const &Text ) {
    double width { 0.0 };
    for( auto const character : Text ) {
        width += static_cast<double>( kDigitWidths[ static_cast<std::size_t>( character - '0' ) ] );
    }
    return width + kNumberDigitGap * static_cast<double>( Text.size() > 0 ? Text.size() - 1 : 0 );
}

void add_triangle( std::vector<solid_vertex> &Output, vec3 const &A, vec3 const &B, vec3 const &C, vec3 const &Normal ) {
    for( auto const &point : { A, B, C } ) { Output.emplace_back( point, Normal ); }
}

struct row_layout {
    number_plate_frame const &frame;
    double height;
    std::vector<solid_vertex> &output;

    // row of digits Text centred horizontally, the middle of the height of the digits Middle metres over the middle of the plate
    void place( std::string const &Text, double const Middle ) const {
        auto x { -0.5 * row_width( Text ) * height };
        auto const bottom { Middle - 0.5 * height };
        auto const lift { frame.normal * kNumberDigitLift };
        for( auto const character : Text ) {
            auto const digit { character - '0' };
            auto const triangles { digit_triangles( digit ) };
            auto const at = [ this, x, bottom, &lift ]( float const U, float const V ) {
                return frame.center + frame.right * ( x + static_cast<double>( U ) * height ) + frame.up * ( bottom + static_cast<double>( V ) * height ) + lift;
            };
            for( std::size_t k = 0; k + 5 < triangles.size(); k += 6 ) {
                add_triangle( output, at( triangles[ k ], triangles[ k + 1 ] ), at( triangles[ k + 2 ], triangles[ k + 3 ] ), at( triangles[ k + 4 ], triangles[ k + 5 ] ), frame.normal );
            }
            x += ( static_cast<double>( kDigitWidths[ static_cast<std::size_t>( digit ) ] ) + kNumberDigitGap ) * height;
        }
    }
};

} // namespace

double number_digit_height( pole_number const &Number ) {
    auto const widest { std::max( row_width( std::to_string( Number.km ) ), row_width( std::to_string( Number.sequence ) ) ) };
    auto const room { kNumberPlateWidth - 2.0 * kNumberPlateMargin };
    return std::min( kNumberDigitHeight, room / std::max( widest, 1e-6 ) );
}

void build_number_plate( pole_number const &Number, number_plate_frame const &Frame, std::vector<solid_vertex> &Plate, std::vector<solid_vertex> &Digits ) {
    if( false == Number.set() ) { return; }
    auto const halfwidth { Frame.right * ( 0.5 * kNumberPlateWidth ) };
    auto const halfheight { Frame.up * ( 0.5 * kNumberPlateHeight ) };
    auto const bottomleft { Frame.center - halfwidth - halfheight };
    auto const bottomright { Frame.center + halfwidth - halfheight };
    auto const topright { Frame.center + halfwidth + halfheight };
    auto const topleft { Frame.center - halfwidth + halfheight };
    add_triangle( Plate, bottomleft, bottomright, topright, Frame.normal );
    add_triangle( Plate, bottomleft, topright, topleft, Frame.normal );
    // rows at the middles of the halves of the plate (fig. 1 of the standard)
    row_layout const rows { Frame, number_digit_height( Number ), Digits };
    rows.place( std::to_string( Number.km ), 0.25 * kNumberPlateHeight );
    rows.place( std::to_string( Number.sequence ), -0.25 * kNumberPlateHeight );
}

} // namespace catenary
