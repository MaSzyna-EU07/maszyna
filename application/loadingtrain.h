/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "imgui/imgui.h"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string_view>
#include <vector>

enum class LoadingDrive
{
	none,
	electric,
	combustion
};

// a vehicle as a picture, its miniature with the background cut out
struct LoadingCar
{
	std::uint64_t image{0}; // of the imgui renderer
	ImVec2 size;
	LoadingDrive drive{LoadingDrive::none};
	ImVec2 top; // its highest place, where the pantograph takes the current
};

// how much of the full light a reading of the disk gives, 0 to 1. age: 0 the newest one
float ReadingShare(std::deque<float> const &disk, std::size_t age);

// the train running along the bar of the loading screen. without pictures of its vehicles it's drawn out of lines and rectangles
struct LoadingTrain
{
	float front{0.f}; // where its front is, from the left edge of the window
	float rail{0.f}; // the height of the head of the rail, from the top of the window
	float scale{1.f};
	float load{0.f}; // of the processor, 0 to 1: the arc at the pantograph or the smoke
	std::vector<LoadingCar> const &cars; // from the first one

	float Length() const;
};

void DrawLoadingTrain(ImDrawList &list, LoadingTrain const &train);

// an ammeter of the high voltage circuit from the desk of the EU07, 0 to 800 A
class LoadingAmmeter
{
  public:
	static constexpr ImVec2 size{52.f, 108.f}; // at the scale of 1

	// load: 0 to 1, the whole of the scale; the needle takes its time to get there. name: the small red one on the face
	void Draw(ImDrawList &list, ImVec2 corner, float scale, float load, char const *name);

  private:
	float needle{0.f};
};

// a level crossing on the way: its lights blink for a few seconds as the train sets out, then its barrier goes down, and up again
// behind the last coach
class LoadingCrossing
{
  public:
	// drawn over the train. foot: where the post of the barrier stands, on the level of the rail
	void Draw(ImDrawList &list, ImVec2 foot, LoadingTrain const &train);
	// whether the barrier is down, the train waits for it
	bool IsClosed() const { return lowered >= 1.f; }

  private:
	float warned{0.f}; // how long the lights have blinked, in seconds
	float lowered{0.f}; // the barrier: 0 upright, 1 across the road
	float blink{0.f}; // in turns of the two lights, faster the harder the processor works
};

enum class SignalLight
{
	off,
	steady,
	blinking
};

// what a colour light signal of PKP shows
struct SignalAspect
{
	std::string_view name;
	SignalLight green{SignalLight::off};
	SignalLight upperOrange{SignalLight::off};
	SignalLight red{SignalLight::off};
	SignalLight lowerOrange{SignalLight::off};
	SignalLight white{SignalLight::off};

	bool operator==(SignalAspect const &) const = default;
};

// a distant signal, on its grey mast, with the lights green and upperOrange of the aspect
void DrawDistantSignal(ImDrawList &list, ImVec2 foot, float scale, SignalAspect const &aspect);
// a board of the W 11a ahead of the distant signal, with as many stripes (3, 2, 1) as there are boards to go
void DrawWarningBoard(ImDrawList &list, ImVec2 foot, float scale, int stripes);

// the signal at the end of the track. foot: where its mast stands, on the level of the rail
void DrawLoadingSignal(ImDrawList &list, ImVec2 foot, float scale, SignalAspect const &aspect);
