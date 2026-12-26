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

// a pantograph shown by an animation clip of its model (animpantclipprefix: of the .mmd) in place of its turned arms. the clip runs
// linearly from folded, at MinH of the .fiz (the start of the clip), to raised, at MaxH (its end); the heights are those of the strip
// above the base of the pantograph, as TAnimPant has them. the arms of TAnimPant still move the strip, the clip only shows it
class PantographClip
{
  public:
	PantographClip(std::size_t Clip, double MinHeight, double MaxHeight);
	// the clip of the model
	std::size_t Clip() const {
		return clip; }
	// the height the pantograph goes to without a wire over it (MaxH)
	double MaxHeight() const {
		return maxHeight; }
	// the share of the duration of the clip (0 to 1) to show the pantograph at: its strip at Height, going to the wire at Wire, folded
	// at Rest. on its way up to the wire the pantograph eases in and out, as the clip itself is linear; once it touched the wire it
	// follows its height over the whole clip, till it's folded again. folded when a height isn't finite
	float Share(double Height, double Wire, double Rest);

  private:
	// the share of the clip for the strip at Height, linear from MinH to MaxH
	double share(double height) const;

	std::size_t clip;
	double minHeight;
	double maxHeight;
	bool touched{false}; // the strip touched the wire since the pantograph was last folded
};
