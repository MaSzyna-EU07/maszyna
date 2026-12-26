/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace gfx
{

// the draw ranges (Global.fDistanceFactor) made longer or shorter by how the frame rate the work alone would allow compares with the
// wanted one (targetfps, or fpsaverage with fpsdeviation)
void AdjustDistanceFactor(float Workframerate);

} // namespace gfx
