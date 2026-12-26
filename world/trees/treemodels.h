/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the models of the trees of TreeGenX a scenery asked for, as the model manager is answered (model/TreeGenXModels.cpp): each
// variant of the pool is looked at once, whether its model is there, made or can't be made, and answered from memory after. the
// time of the year and the share of the leaves the models are made for are set when a scenery is loaded and stay till the next
// one is. engine-free, so it's tested on its own

#include <cstddef>
#include <functional>
#include <string>
#include <string_view>
#include <unordered_map>

#include "world/trees/treepool.h"

namespace trees
{

// the name of the variant of the pool a model is of (treegenx/dab_szypulkowy_h14_o_v2), the model made for a time of the year
// (models/treegenx/winter_40_g14/dab_szypulkowy_h14_o_v2) as well; empty for a model which isn't one of the pool. Name: in lower
// case, without the extension. Models: the folder of the models of the game, which a name may begin with
std::string variant_of(std::string_view Name, std::string_view Models = "models/");

// whether a model is a tree of the pool, by its name (as a scenery names it or as it was made); in any case of the letters, with
// either slash
bool is_tree(std::string_view Name);

class session_models
{
  public:
	// sees to it the model of a variant is there. Made: its name among the models of the game
	// (treegenx/summer_40_g14/dab_szypulkowy_h14_o_v2). returns: false with Error set where it can't be
	using maker = std::function<bool(variant const &Variant, std::string const &Made, std::string &Error)>;
	// told of a variant whose model can't be made, once
	using reporter = std::function<void(variant const &Variant, std::string const &Error)>;

	// the time of the year and the share of the leaves of the session, till reset(); detail: the trees near by in more detail
	// (treegenx.detail), made in a folder of their own
	void begin(season Time, float Share, bool detail = false);
	bool begun() const
	{
		return m_begun;
	}
	season time() const
	{
		return m_time;
	}
	float share() const
	{
		return m_share;
	}
	// what the models of the session are made as (write_variant())
	MadeAs Made() const
	{
		return MadeAs{m_time, m_share, detailed};
	}

	// Name: as the model manager has it, in lower case and without the extension. returns: for a variant of the pool the name of its
	// model for the time of the year, Make called the first time it's asked for; the name as it is for any other, and for a variant
	// whose model couldn't be made (Failed told once), which the manager then finds nowhere and draws nothing for
	std::string resolve(std::string const &Name, maker const &Make, reporter const &Failed = {});

	// forgets the variants and the time of the year: a scenery is loaded anew
	void reset();

	std::size_t made() const
	{
		return m_made;
	}
	std::size_t failed() const
	{
		return m_known.size() - m_made;
	}

  private:
	struct known_model
	{
		bool made{false};
		std::string name; // among the models of the game; of a failed one the name of the variant
	};

	bool m_begun{false};
	season m_time{season::summer};
	float m_share{1.f};
	bool detailed{false};
	std::size_t m_made{0};
	// transparent hasher, so the strings can be looked up with any string type without a temporary std::string
	struct StringHash {
		using is_transparent = void;
		std::size_t operator()(std::string_view const Text) const noexcept { return std::hash<std::string_view>{}(Text); }
	};
	std::unordered_map<std::string, known_model, StringHash, std::equal_to<>> m_known; // by the name of the variant (treegenx/dab_szypulkowy_h14_o_v2)
};

} // namespace trees
