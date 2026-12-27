/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <vector>

namespace scene
{
class basic_node;
}

namespace history_steps
{

// a node is about to be deleted: no step of the history leads to it any more, nor does a copy an array of the step made or an object
// which followed a track in it. for the steps to be taken back and for those to be done again alike: a step which took copies out
// waits to be done again with the copies put back, and one taken back after it may delete them
template <typename Step_> void forget_node(std::vector<Step_> &Steps, scene::basic_node const *Node)
{
	for (auto &step : Steps)
	{
		if (step.node_ptr == Node)
			step.node_ptr = nullptr;
		for (auto &copy : step.copies)
			if (copy.model == Node)
				copy.model = nullptr;
		std::erase_if(step.infra, [Node](auto const &State) { return State.saved.node == Node; });
	}
}

// whether one step was made since the one of this serial was the last (0: there was none). Told by the steps, not by their number, which
// stays the same once the history is full. The serials grow with each step made; a history of a single step has dropped the one before
template <typename Step_> bool one_since(std::vector<Step_> const &Steps, std::uint64_t const Serial)
{
	if (Steps.empty())
		return false;
	return Steps.size() == 1 ? Steps.back().serial > Serial : Steps[Steps.size() - 2].serial == Serial;
}

} // namespace history_steps
