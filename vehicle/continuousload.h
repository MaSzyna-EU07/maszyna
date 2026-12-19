/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// a load longer than one wagon, such as long welded rails, lying on a row of coupled wagons and bending with
// them: the rails are tied to the middle wagon of their bundle, rest on the supports of the others and slide on
// them. The load model of such a load holds pieces of the bundle (submodels ciagly_00, ciagly_01, ...), each
// straight and piece_length long along +z from its origin, the bottom at the height of the wagon floor; every wagon
// draws the pieces lying over it, set one after another along a smooth line through the supports of the row. A piece
// may have a simpler version for the distance (ciagly_00_daleko, ...): placed as the piece is, the two kept apart by
// their visibility ranges (MinDistance, MaxDistance) in the model. A piece needs the ends of its rails modelled at its
// start only: the next piece covers its end, and the last piece of a bundle is laid the other way round.

#include <glm/glm.hpp>

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace continuous_load {

// the name of the n-th piece in the load model
std::string piece_name(std::size_t Index);
// the name of its version seen from afar
std::string far_piece_name(std::size_t Index);

// the bundle length a load name asks for, with a trailing _<metres> (szyny_dlugie_120): 0 when there is none, the
// whole row is then one bundle
double bundle_length_of(std::string_view Loadname);

// a wagon of the row as it stands in the world
struct wagon {
	glm::dvec3 centre{0.0};
	glm::dvec3 front{0.0, 0.0, 1.0}; // unit, along the wagon (either way)
	glm::dvec3 up{0.0, 1.0, 0.0}; // unit
	double length{20.0}; // over the buffers
	double support{7.0}; // the distance of its two supports (bogie pivots) from its centre

	bool operator==(wagon const &) const = default;
};

struct settings {
	double piece_length{5.0}; // short enough for the chords to follow a curve of 150 m within 2 cm
	double bundle_length{0.0}; // 0: one bundle on the whole row
	double margin{0.3}; // how far the ends of a bundle stay short of the outer buffers of its wagons
	// how far the load reaches from the line (aside and up): a piece followed by another of its bundle is lengthened
	// so that where the line bends their ends meet on the outside of the bend too, as far out as that; 0 lengthens none
	double reach{0.0};

	bool operator==(settings const &) const = default;
};

// one straight piece of the load, drawn by a wagon of the row
struct piece {
	std::size_t wagon{0}; // index in the row
	glm::dvec3 start{0.0};
	glm::dvec3 end{0.0};
	glm::dvec3 up{0.0, 1.0, 0.0}; // unit, square to end - start
	double fraction{1.0}; // of piece_length, below 1 for the last piece of a bundle
	bool first{false}; // of its bundle
	bool last{false};
};

// the pieces of the load lying on the row, the wagons given in the order they are coupled in
std::vector<piece> lay_out(std::vector<wagon> const &Row, settings const &Settings);

} // namespace continuous_load
