/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <functional>
#include <string>
#include <string_view>
#include <unordered_map>

#include "utilities/transparenthash.h"

// the models put in by a command (the obstacles of the map), by their names: only these are taken out by one. the model of an entry may
// be gone, or the scenery it was in: it counts only as long as its name leads to it
template <typename Model_> class command_models
{
  public:
	void put_in(std::string const &Name, Model_ const *Model) { m_models.insert_or_assign(Name, Model); }
	// the model to take out for a command naming it: the one which is There under the name, when a command put it in, or none
	Model_ *take_out(std::string_view const Name, Model_ *There)
	{
		auto const entry{m_models.find(Name)};
		if (entry == m_models.end())
			return nullptr;
		auto const same{There != nullptr && There == entry->second};
		m_models.erase(entry);
		return same ? There : nullptr;
	}

  private:
	std::unordered_map<std::string, Model_ const *, transparent_string_hash, std::equal_to<>> m_models;
};
