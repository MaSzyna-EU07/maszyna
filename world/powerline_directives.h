#pragma once

// The words a scenery loader acts on wherever it meets them between nodes: the directives of its main loop (functionmap,
// "catenary", "skin" of simulationstateserializer.cpp, 26.05.2 and now) and "include", which the parser expands anywhere.
// A release that doesn't know a kind of node reads the tokens of such a node one by one, as if between nodes: a word of
// the node that is one of these starts a directive there (an "area" reads on to "endarea", past the rest of the scenery).
// It lower-cases what it reads there, so the words are compared whatever their case.
// The list is the releases' and doesn't follow the loader: it's what a scenery written now meets in them.

#include <algorithm>
#include <array>
#include <cctype>
#include <string>
#include <string_view>

namespace powerline
{

inline constexpr std::array<std::string_view, 32> sceneryDirectives{
    "area",  "isolated", "assignment", "atmo",    "camera",  "config",  "description",       "event",         "lua",         "firstinit",     "group",
    "endgroup", "light", "node",       "origin",  "endorigin", "scale", "endscale",          "rotate",        "sky",         "test",          "time",
    "trainset", "weather", "terrain",  "heightmap_terrain", "editorterrain", "endtrainset", "reversed", "catenary", "skin", "include"};

// whether a release would take the word for a directive
inline bool IsSceneryDirective(std::string_view const Word)
{
	std::string lowered{Word};
	std::ranges::transform(lowered, lowered.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return std::ranges::find(sceneryDirectives, std::string_view{lowered}) != sceneryDirectives.end();
}

} // namespace powerline
