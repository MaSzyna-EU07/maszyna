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
#include <glm/glm.hpp>

// when the renderers make the images of a view anew for another size of its window. making them takes a while and starts the
// histories of the frames anew, so not at every step of a window being dragged: once the size has stayed the same for a moment
namespace gfx
{

class SettledSize
{
  public:
	static constexpr std::chrono::milliseconds wait{250};

	// asked once a frame. Size: the one the images should have now, with a side of 0 for a window without one (minimised);
	// Current: the one they have. true when they are to be made anew with Size
	bool Settled(glm::ivec2 const &Size, glm::ivec2 const &Current, std::chrono::steady_clock::time_point const Now)
	{
		if (Size != last)
		{
			last = Size;
			since = Now;
		}
		return (Size.x > 0) && (Size.y > 0) && (Size != Current) && (Now - since >= wait);
	}

  private:
	glm::ivec2 last{0};
	std::chrono::steady_clock::time_point since;
};

} // namespace gfx
