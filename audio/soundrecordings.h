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
#include <vector>

// the recordings of a sound given as a set (soundmain: [ a.wav b.wav c.wav ], or sound30: [ a.wav b.wav ] in a table of samples):
// which one a playing of the sound gets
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

// the recordings of a chunk of a sample table to draw from: those which were found, none when there's no choice between them.
// their order doesn't depend on the one they were drawn in at the load, so two chunks given the same set get the same recording
// for the same number
template<typename Handle_>
std::vector<Handle_> to_draw_from(std::vector<Handle_> Recordings, Handle_ const Missing)
{
	std::erase(Recordings, Missing);
	if (Recordings.size() < 2)
	{
		return {};
	}
	std::ranges::sort(Recordings);
	return Recordings;
}

} // namespace sound_recordings
