#pragma once

// The words a scenery loader acts on wherever it meets them between nodes: the directives of its main loop (functionmap,
// "catenary", "skin" of simulationstateserializer.cpp, 26.05.2 and now) and "include", which the parser expands anywhere.
// A release that doesn't know a kind of node reads the tokens of such a node one by one, as if between nodes: a word of
// the node that is one of these starts a directive there (an "area" reads on to "endarea", past the rest of the scenery).
// The list is the releases' and doesn't follow the loader: it's what a scenery written now meets in them.

#include <algorithm>
#include <array>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace test
{

inline constexpr std::array<std::string_view, 32> sceneryDirectives{
    "area",  "isolated", "assignment", "atmo",    "camera",  "config",  "description",       "event",         "lua",         "firstinit",     "group",
    "endgroup", "light", "node",       "origin",  "endorigin", "scale", "endscale",          "rotate",        "sky",         "test",          "time",
    "trainset", "weather", "terrain",  "heightmap_terrain", "editorterrain", "endtrainset", "reversed", "catenary", "skin", "include"};

// the tokens of the Text that a release would take for a directive
inline std::vector<std::string> DirectivesIn(std::string const &Text)
{
	std::vector<std::string> found;
	std::istringstream words{Text};
	for (std::string word; words >> word;)
	{
		if (std::ranges::find(sceneryDirectives, word) != sceneryDirectives.end())
		{
			found.push_back(word);
		}
	}
	return found;
}

} // namespace test
