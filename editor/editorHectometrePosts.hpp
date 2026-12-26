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
#include <span>
#include <string>
#include <string_view>
#include <vector>
#include <glm/glm.hpp>

// which of the hectometre posts standing in a scenery are those of one line, with no track and no window of its own
namespace hectometre_posts
{

// where the tool puts the post of a hectometre of the line
struct Place
{
	int number{0}; // of the hectometres from km 0, 1043 for km 104,3
	glm::dvec2 at{0.0}; // in the plan
};

struct StandingPost
{
	std::string file; // of its include, lower case with '/'
	int number{0};
	glm::dvec2 at{0.0}; // in the plan
	bool besideLine{false}; // within the reach of the line to its side, between its ends
	bool nearerOtherTrack{false}; // a track which isn't of the line lies nearer to it than the line
};

// true for the includes the tool puts up: przytorowe/slupek_hekto_*.inc
bool IsPostFile(std::string_view File);
// the posts of the line, by their index: those at the place of their number, also where another track lies nearer, as between the
// tracks of a station, and those beside the line with no other track nearer, whatever their number
std::vector<std::size_t> PostsOfLine(std::span<StandingPost const> Posts, std::span<Place const> Places);

} // namespace hectometre_posts
