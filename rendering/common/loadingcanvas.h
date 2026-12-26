/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <cstdint>

struct ImDrawData;

namespace gfx
{

// the main window lent by the renderer to a thread which draws the loading screen in it (gfx_renderer::Lend_Window()): the main
// thread is busy with the loading, and the frames the renderer makes meanwhile aren't shown. made and destroyed by the main thread,
// the renderer has the window back then; the functions are for the thread
class loading_canvas
{
  public:
	virtual ~loading_canvas() = default;

	// the thread, with the context of imgui it draws with, begins; false: it can't draw. End() goes with it either way
	virtual bool Begin() = 0;
	virtual void End() = 0;
	// Rgba: rows from the top. returns: the image for the draw lists of imgui, 0 when there's none
	virtual std::uint64_t MakeImage(std::uint8_t const *Rgba, int Width, int Height, bool Srgb) = 0;
	// before the frame of imgui. returns: the size of the window, 0 when there's nothing to draw to now and the frame is left out
	virtual glm::ivec2 BeginFrame() = 0;
	// the frame of imgui drawn and shown
	virtual void EndFrame(ImDrawData *Data) = 0;
};

} // namespace gfx
