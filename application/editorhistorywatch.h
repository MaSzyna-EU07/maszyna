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
#include <cstdint>

// what the editor watches of its history to tell whether the scenery has changes that aren't saved: the serial of the last step,
// the number of the steps, and the count of the steps taken back, done again or dropped off the full history. the editor looks at
// it every frame and counts a change whenever it moves, except when the history was only cleared
namespace editor_unsaved
{

struct HistoryWatch
{
	std::uint64_t serial{0};
	std::size_t size{0};
	std::size_t changes{0};
	bool operator==(HistoryWatch const &) const = default;
};

// whether the history going from Before to Now is a change of the scenery. a step made, taken back or done again is one, so is the
// history trimmed when it's full. the history cleared (Clear History, the editor left for the driving) leaves the scenery as it
// was: no steps left and no step taken back
inline bool IsChange(HistoryWatch const &before, HistoryWatch const &now)
{
	if (now == before)
		return false;
	return now.size != 0 || now.changes != before.changes;
}

} // namespace editor_unsaved
