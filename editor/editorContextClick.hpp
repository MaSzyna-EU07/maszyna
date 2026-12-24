/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>

// the right mouse button of the scenery editor: held, it turns the camera and flies; let go at once, it's a click, which opens the
// menu of the track or the card of the selected element. without imgui and glfw, so the tests check the limits themselves
namespace editor_context
{

inline constexpr std::chrono::milliseconds clickTime{350}; // a press held as long as this, or longer, is no click
inline constexpr float clickTurn{0.02f}; // rad the camera may turn during a click
inline constexpr double clickShift{0.01}; // m the camera may move during a click

// what went on between the press of the button and its release
struct press
{
	std::chrono::steady_clock::duration held{};
	float turned{0.0f}; // rad, the length of the change of the angles of the camera
	double moved{0.0}; // m, between the places of the camera
};

// whether the button let go was a click, not a turn of the camera nor a flight with it
constexpr bool IsClick(press const &Press)
{
	return Press.held < clickTime && Press.turned < clickTurn && Press.moved < clickShift;
}

} // namespace editor_context
