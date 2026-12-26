/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <vector>

#include <glm/glm.hpp>

#include "rendering/geometrybank.h"

// The joints of jointed track as they're drawn (gfx.railjoints): the gap between the ends of the rails, open or closed by the
// temperature of the rails, and the fishplates with their bolts. The rails are as long as the wheels clatter: a joint lies every
// sound distance of the track (TTrack::fSoundDistance).
// The strip of a rail is cut out at each joint once, as wide as the gap gets at most; what fills the cut up to the gap of the moment is
// a small mesh of its own, made for the joints near the camera, so a change of the temperature changes only that.
namespace rail_joints {

// the sound distances which are lengths of rails. shorter ones give the clatter of special places, and the scenery authors enter 999
// and the like for welded track
inline constexpr double shortest_rail { 6.0 }; // m
inline constexpr double longest_rail { 60.0 }; // m
// the gap at most, which the bolts in their holes let the rails open to, and the temperature of the rails the gaps close at. figures
// assumed, not of an instruction: they give 25 m rails about 7 mm at 20 C, shut in the heat, open to the bolts in a hard frost
inline constexpr double most_gap { 0.020 }; // m
inline constexpr double closing_temperature { 45.0 }; // C
// the clatter of a wheel over a closed joint, and the gap at which it's as loud as the sound of the vehicle was made for, about that of
// 25 m rails at 20 C. assumed too
inline constexpr double closed_clatter { 0.5 };
inline constexpr double usual_gap { 0.007 }; // m
// half of what is cut out of the strip of the rail at a joint
inline constexpr double half_cut { 0.5 * most_gap + 0.001 }; // m
// the fishplates, as models/tory/elementy/lubek_niepodparty.t3d has them for the 60E1 rail
inline constexpr double half_plate { 0.40 }; // m

// whether the sound distance is a length of rails with joints between them
bool jointed( double const Rail );
// how wide the joints between rails of the length are open with the rails at the temperature in C, m
double gap( double const Rail, double const Temperature );
// how loud a wheel goes over a gap of the width in m, as a factor of the volume: the wheel drops into it the faster the wider it is
double clatter( double const Gap );

// where the joints are along a track of the length: its start lies at Origin along the run of the rails, which it follows forwards
// (Way 1) or backwards (-1), and the joints are at the multiples of the length of the rails. a joint where two tracks of the run
// meet belongs to one of them
std::vector<double> places( double const Origin, double const Way, double const Length, double const Rail );

// a joint of one rail: the points of the rail in its middle, and the direction along the rail
struct site {
    std::vector<gfx::basic_vertex> ring;
    glm::vec3 along { 0.f, 0.f, 1.f };
    float texturestep { 0.f }; // of the second coordinate of the texture, in a metre along
};

// cuts the strip of a rail, as TSegment::RenderLoft() makes it of Ring points around the rail starting at the distance From, at the
// distances given in their order. returns: the sites of the joints cut, in the same order; one the strip has no room for is left out
std::vector<site> cut( gfx::vertex_array &Strip, std::size_t const Ring, double const Texturelength, double const From, std::vector<double> const &Distances );

// the ends of the two rails between the cut and the gap, as strips of the same kind: before the gap and after it
gfx::vertex_array rail_end( site const &Site, double const Gap, bool const After );
// adds the triangles of a strip
void add_strip( gfx::vertex_array const &Strip, std::size_t const Ring, gfx::vertex_array &Triangles );
// whether there's room for the fishplates on both sides of the web of the rail: a joint is never drawn without them
bool plate_fits( std::vector<glm::vec2> const &Profile );
// adds the fishplates with their bolts, sized to fit between the head and the foot of the rail. Profile is the rail as its profile
// gives it, x outwards from the running edge and y up, its points in the order of the ring, or against it with Mirrored (the left
// rail). returns: false when there's no room for them beside the web, as in a grooved rail
bool add_fishplates( site const &Site, std::vector<glm::vec2> const &Profile, bool const Mirrored, gfx::vertex_array &Triangles );
// the same with the plate of a model, the triangles of Plate: x out from the web of the rail, y up and z along the rail from the middle
// of the joint. its height is fitted to the room by the rail, with its thickness where the rail is smaller, and it goes on both sides of
// the rail, turned about. it's textured as the web of the rail, whatever the texture of the plate
bool add_fishplates( site const &Site, std::vector<glm::vec2> const &Profile, bool const Mirrored, gfx::vertex_array const &Plate, gfx::vertex_array &Triangles );

} // namespace rail_joints
