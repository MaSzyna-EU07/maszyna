/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/loadingtrain.h"
#include "world/scenarioindex.h"

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// a vehicle of the player's train for the loading screen: its miniatures in textures/mini, without the extension, and how it's driven
struct LoadingMiniature
{
	std::string own; // of the very vehicle
	std::string kind; // of those like it
	LoadingDrive drive{LoadingDrive::none};
};

// what the textures.txt of the folder of a vehicle says of its skin (in lower case, without the extension)
std::optional<LoadingMiniature> MiniatureOf(std::string_view textures, std::string_view skin);

// gives the text of the textures.txt of a folder of dynamic/, empty when there's none
using TexturesReader = std::function<std::string(std::string const &folder)>;
// the train of the scenario the vehicle is in, from its first vehicle, or the first train with a driver when the vehicle is in none. a
// vehicle textures.txt says nothing of has a miniature without a name
std::vector<LoadingMiniature> MiniaturesOf(scenario_index::FileContents const &scenario, std::string_view vehicle, TexturesReader const &textures);

// the miniatures have a background of one colour, that of their corner: it's made transparent.
// rgba: rows from the top
void CutOutMiniature(std::vector<std::uint8_t> &rgba, int width);

// the picture (rgba) twice as large, sharper and more vivid: the miniatures are small and pale, and blurred when they're only stretched
std::vector<std::uint8_t> EnlargedMiniature(std::vector<std::uint8_t> const &rgba, int width);

// where the highest place of the picture (rgba, rows from the top) is
ImVec2 TopOfPicture(std::vector<std::uint8_t> const &rgba, int width);

// the aspect for the progress of the loading, 0 to 1: from S1 through the ones which let the train go faster and faster to S2, which
// it sees well ahead of the signal
SignalAspect const &AspectOf(float progress);
// what the distant signal of a signal showing the aspect tells of it: Os1 of a stop, Os4 of 40 km/h, Os2 of the way free
SignalAspect const &DistantAspectOf(SignalAspect const &aspect);
// Sz, the substitute signal: the train may pass, slowly. for the graphics being prepared, which may take a while
SignalAspect const &SubstituteAspect();
