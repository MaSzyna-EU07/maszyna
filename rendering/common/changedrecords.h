/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// which records of a buffer have to be sent to the gpu again: those which aren't what was sent before

#pragma once

#include <cstddef>
#include <cstring>
#include <span>
#include <type_traits>
#include <vector>

namespace gfx
{

// neighbouring records
struct RecordRun
{
	std::size_t first{0};
	std::size_t count{0};
};

// the runs of the records of Now which differ from those of Sent in the same places, or have none there. compared as bytes, so the
// records have to be without padding
template <typename Record_>
	requires std::is_trivially_copyable_v<Record_>
std::vector<RecordRun> ChangedRecords(std::span<Record_ const> const Now, std::span<Record_ const> const Sent)
{
	std::vector<RecordRun> runs;
	for (std::size_t i = 0; i < Now.size(); ++i)
	{
		if ((i < Sent.size()) && (std::memcmp(&Now[i], &Sent[i], sizeof(Record_)) == 0))
		{
			continue;
		}
		if (runs.empty() || (runs.back().first + runs.back().count != i))
		{
			runs.emplace_back(i, std::size_t{0});
		}
		++runs.back().count;
	}
	return runs;
}

} // namespace gfx
