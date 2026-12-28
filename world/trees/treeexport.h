/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// a tree written as a text model (.t3d) of the game, which the game loads as any other model: made for one time of the year (the
// leaves it keeps, the colours of its textures), the levels of detail as submodels drawn at their distances, and how each vertex
// goes in the wind in its userdata (sway_of(), tree_sway.glsl). engine-free

#include <ostream>
#include <string_view>
#include <vector>

#include "world/trees/treemesh.h"

namespace trees
{

enum class season
{
	spring, // flowering, young leaves
	summer,
	autumn, // coloured, falling, fruit
	winter, // bare, but for the evergreens and the dry leaves of the oak
};

// how a time of the year looks on a species: what share of the leaves is on, the colours of the leaves by their rank
struct season_look
{
	float leaves{1.f}; // the share of the leaves on, 0..1
	glm::ivec3 first{0}; // the colour of the leaves of the lowest rank
	glm::ivec3 last{0}; // and of the highest
	bool flowers{false};
	bool fruits{false};
};

// detailed (treegenx.detail): the spring and the autumn as far on as the species is in the middle of them, by its days of the year
season_look look_of(species const &Species, season Season, bool detailed = false);

// metres up to which the leaves near by are drawn in the outline of their species (part::shapedLeaves), the leaves of the nearest
// level beyond: further off a leaf is too few pixels for its outline to tell, and the triangles of the outline would be drawn for
// every tree of the nearest level, hundreds of metres out
inline constexpr float shaped_leaves_end{50.f};

struct export_settings
{
	season time{season::summer};
	std::vector<float> distances{150.f, 600.f}; // metres, how far each level of detail is drawn
	// the bark, the twigs and the leaves drawn with the textures of the species beside the model (texture_name(), treetexture.h)
	// rather than in plain colours; write_textures() makes them
	bool textured{false};
	bool detailed{false}; // treegenx.detail: the time of the year as look_of() gives it in more detail
};

// the textures a model written with textured settings draws with, as TGA files in Folder (ending with a slash), each made where it
// isn't there yet; on a fault Error says which and why. detailed (treegenx.detail): the bark with its relief too, a map of its
// normals and the material which lays it on the bark (<id>_bark.mat)
bool write_textures(species const &Species, season Season, std::string const &Folder, std::string &Error, bool detailed = false);

// the wind (shaders/common/tree_sway.glsl sways the vertices by the userdata of the model; the functions below are its sums on the
// cpu, kept with it).
// how a vertex goes in the wind, the userdata it's written with: x m it goes along a wind of 10 m/s, the crown bending the more
// the higher it is; y m its leaves and twigs flutter; z the phase of the flutter, 0..1; w 2, a vertex of a tree. Up: the height of
// the vertex, m; Flex: how much it flutters, 0..1; Height: of the tree, m; Stiffness: of its species
glm::vec4 sway_of(float Up, float Flex, float Phase, float Height, float Stiffness);
// the most a wind bends a tree beyond the bend at 10 m/s, and flutters it beyond the flutter at 8 m/s: however hard it blows
inline constexpr float sway_bend_most{1.6f};
inline constexpr float sway_flutter_most{1.5f};
// the time the sway is given wraps every so many seconds, where each of its motions begins anew: their paces are whole hundredths
// of a radian a second
inline constexpr float sway_period{628.318530718f};
// the swing of a branch kept in the w of the userdata, on top of its 2 (treegenx.detail): whole centimetres the branch swings the
// vertex in a wind of 10 m/s (vertex::swing), 50 at most, and the phase of the branch, 0..1, after the point; 0 for a vertex on
// the trunk, so w stays 2 as it was. centimetres, so the phase keeps a 32nd of a turn in the half floats of a binary model
float BranchSway(float swing, int bone);
// the swing of a branch out of the w of the userdata: x metres, y its phase; none from a w of 2
glm::vec2 BranchOf(float w);
// the farthest the wind takes a vertex from where it stands, m, whatever the wind and the time: what the bounds a tree is culled
// with are widened by
float sway_reach(glm::vec4 const &Userdata);
// where the wind takes a vertex, m, in the world (y up). Wind: m/s; Time: s; Place: of the tree in the world, x and z; Gust: how
// much of a gust of the field the grass sways in too blows at the tree (gfx.wind.gusts, wind::Gust()), 0..1, or below 0 for the
// gusts of each tree of its own, as before
glm::vec3 sway_shift(glm::vec4 const &Userdata, glm::vec3 const &Wind, float Time, glm::vec2 const &Place, float Gust = -1.f);

// a submodel of a tree of the generator written once and drawn from both sides, its faces not culled: the leaves and the twigs of a
// bare crown, lit as one body (mesh_part::lit_as_crown). Submodel: its name as write_t3d() gives it
bool seen_from_both_sides(std::string_view Submodel);

// the levels of detail of one tree in the text model format
void write_t3d(std::ostream &Out, std::vector<tree_mesh> const &Levels, species const &Species, export_settings const &Settings);

} // namespace trees
