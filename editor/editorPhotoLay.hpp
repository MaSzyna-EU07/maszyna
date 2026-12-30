/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorPhotoAuto.hpp"
#include "editor/layout/layoutCommands.hpp"

#include <glm/glm.hpp>

#include <functional>
#include <string>
#include <vector>

// The tracks found on the aerial photo (editorPhotoAuto) laid on the model of the track geometry (editor/layout): each a line of straights
// and curves by its plan (editorPhotoPlan, editorPhotoLine), the turnouts of the catalogue and the slips where they were found, by the norms
// at the highest speed they let. Works on a network of its own, so it can run beside the editor; the editor takes the network over as one
// step to undo. Positions in the plan of the scenery, in metres.
namespace photo_lay
{

struct found
{
	std::vector<photo_auto::track> tracks;
	std::vector<photo_auto::turnout> turnouts;
	std::vector<photo_auto::slip> slips;
};

// the shapes of the turnouts the finder looks for; the ones in common use are laid, each as its type of the catalogue
std::vector<trace_station::turnout_shape> shapes();

// a turnout or a slip found which couldn't be laid, and why
struct left_out
{
	int main{-1};
	int branch{-1}; // -1 of a slip
	bool branch_start{true};
	glm::dvec2 place{0.0};
	std::string why;
};

struct report
{
	bool stopped{false};
	std::size_t tracks{0}; // found, and how many of them were laid; the rest lay on others or were too short to tell anything
	std::size_t laid{0};
	std::size_t turnouts{0};
	std::size_t turnouts_laid{0};
	std::size_t slips{0};
	std::size_t slips_laid{0};
	std::vector<left_out> left;
};

struct result
{
	layout::network network; // the one given with the tracks laid in it
	report told;
};

// how high the rails lie at a point of the plan, the same for all the tracks: a plane, as the lines run at an even grade from end to end
using height = std::function<double(glm::dvec2 const &)>;
// how much of it is done, from 0 to 1; false stops it
using progress = std::function<bool(double)>;

result lay(layout::network const &Network, found const &Found, height const &Height = {}, progress const &Progress = {});

} // namespace photo_lay
