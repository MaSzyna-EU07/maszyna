/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "scene/scenelayers.h"

// the records of one kind the track editor keeps with the layers of the scenery (the alignments, the switches), and how they were before
// the changes not yet in the undo history
template <typename Record_> struct editor_record_book
{
	std::vector<Record_> records;
	std::vector<Record_> base; // as they were before the changes not yet in the undo history
	bool changed{false};
	bool loaded{false};

	// the records as they were before the changes, for the undo history, which has them from now on; none if nothing changed
	std::optional<std::vector<Record_>> take_changes()
	{
		if (false == changed)
			return std::nullopt;
		auto before{std::move(base)};
		settle();
		return before;
	}
	// the records as they are now: nothing left to go into the undo history
	void settle()
	{
		base = records;
		changed = false;
	}
	// the records put in place of the ones there are; the layers of the ones and of the others
	std::set<scene::layer_handle> replace(std::vector<Record_> Records)
	{
		std::set<scene::layer_handle> layers;
		for (auto const *list : {&records, &Records})
			for (auto const &entry : *list)
				layers.insert(entry.layer);
		records = std::move(Records);
		return layers;
	}
};
