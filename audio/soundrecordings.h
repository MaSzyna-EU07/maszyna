/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstddef>

// the recordings of a sound given as a set (soundmain: [ a.wav b.wav c.wav ]): which one a playing of the sound gets
// kept apart from the audio side, so the unit tests can check them without an audio device
namespace sound_recordings {

// whether a new playing of the sound draws its recording from the set anew. a loop keeps the one drawn when the sound was
// loaded, as an engine or a compressor would change its voice at work, and so does a sound with an opening bookend, which
// goes over into the main one
inline bool drawn_anew(std::size_t const Count, bool const Looping, bool const Hasbeginning)
{
	return Count > 1 && false == Looping && false == Hasbeginning;
}

// the place in the set of Count recordings, at least one, for a number drawn from the range 0-1. the upper end can come up as well
inline std::size_t index(std::size_t const Count, double const Drawn)
{
	return std::min(static_cast<std::size_t>(Drawn * static_cast<double>(Count)), Count - 1);
}

} // namespace sound_recordings
