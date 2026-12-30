/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: the lattice towers of the high and the highest voltage (110, 220, 400 kV), from their entry in the catalogue
// (pole_lattice, world/powerline_catalog.h). The silhouette is the catalogue's: where the conductors hang, how wide the
// tower is. The bars between are laid out here, as such towers have them, not read off a workshop drawing; the strings of
// insulators are porcelain long rods with their sheds, one to three to a string by its length, drawn plain from afar.
// A suspension tower has its strings hanging, the conductors under them. A tension tower has them along the line, one
// each way, and the conductors are tied off at its arms. A conductor is drawn on to the arm itself, through its strings: there are
// no jumpers round the tower, so where the line turns the wire leaves the strings aside, and the top phase of the B2 towers
// of type M goes through the body.
// The axes are those of the pole (world/powerline_model.h): y up from the ground, the line along x, the arms along z.

#include "model/t3dwriter.h"
#include "world/powerline_catalog.h"

#include <cstddef>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace powerline
{

// where a conductor is fixed on a lattice tower
struct LatticeFixing
{
	glm::dvec3 position{0.0};
	int group{0}; // the phase (of the phases of the entry) or the earth wire (of its earth wires) it's of
	bool earth{false};
};

// the fixings of the tower in its own axes: the conductors of each phase, then the earth wires
std::vector<LatticeFixing> LatticeFixings(LatticePole const &Pole);

// the height of the tower: of its highest earth wire
double LatticeHeight(LatticePole const &Pole);

// the bars, the strings and the feet of the tower; Material: the texture of the bars, empty for their colour alone
void BuildLattice(t3d::Model &Model, LatticePole const &Pole, std::string_view Material = {});

// for each fixing of a tower, the index of the one its conductor goes on to at the next tower, both placed in the scenery:
// phase to phase and earth wire to earth wire as they lie seen along the span, each taken once, whatever the heights of
// the two towers. The nearest fixing isn't it: at a tower ten metres higher that is the one of the phase below. nullopt
// when the towers don't carry the same conductors, or stand at the same place
std::optional<std::vector<std::size_t>> MatchFixings(std::span<LatticeFixing const> From, std::span<LatticeFixing const> To);

} // namespace powerline
