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
#include <functional>
#include <set>
#include <string>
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

// the names of the nodes the steps are of and of the copies they took out of the scene: taken back or done again, a step may put a model
// back by any of them
template <typename Step_> void add_names(std::vector<Step_> const &Steps, std::set<std::string, std::less<>> &Names)
{
	for (auto const &step : Steps)
	{
		if (false == step.node_name.empty())
			Names.insert(step.node_name);
		for (auto const &copy : step.copies)
			if (false == copy.name.empty())
				Names.insert(copy.name);
	}
}

// how many of the oldest steps go so that no more than Most stay. The steps joined together go together: with only a part of them left
// Ctrl+Z would take back a part of the change. The last of such groups stays however long it is, even alone over Most: it may be still
// being made, its next steps joined to it once they're there. It goes, whole too, once there's another after it
template <typename Step_> std::size_t oldest_over(std::vector<Step_> const &Steps, std::size_t const Most)
{
	std::size_t gone{0};
	while (Steps.size() - gone > Most)
	{
		auto next{gone + 1};
		while (next < Steps.size() && Steps[next].joined)
			++next;
		if (next == Steps.size())
			break;
		gone = next;
	}
	return gone;
}

} // namespace history_steps
