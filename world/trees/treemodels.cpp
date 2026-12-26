/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treemodels.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace trees
{

std::string variant_of(std::string_view Name, std::string_view const Models)
{
	using enum season;
	// a variant is named straight in the folder of the pool; the models made sit a folder deeper, in the folder of a time of the
	// year (a scenery saved before the variants were written out names them so)
	if ((false == Models.empty()) && Name.starts_with(Models))
		Name.remove_prefix(Models.size());
	if (false == Name.starts_with(pool_folder))
		return {};
	auto rest{Name.substr(pool_folder.size())};
	if (auto const slash{rest.find('/')}; slash != std::string_view::npos)
	{
		auto const folder{rest.substr(0, slash)};
		if (auto const made{std::ranges::any_of(std::array{spring, summer, autumn, winter}, [&folder](season const Season) {
			auto const name{season_name(Season)};
			return folder.size() > name.size() && folder.starts_with(name) && folder[name.size()] == '_';
		})}; false == made)
			return {};
		rest.remove_prefix(slash + 1);
	}
	if ((rest.find('/') != std::string_view::npos) || (false == parse_variant(rest).has_value()))
		return {};
	return std::string{pool_folder} + std::string{rest};
}

bool is_tree(std::string_view const Name)
{
	std::string name{Name};
	std::ranges::transform(name, name.begin(), [](char const Letter) {
		if (Letter == '\\')
			return '/';
		return (Letter >= 'A' && Letter <= 'Z') ? static_cast<char>(Letter - 'A' + 'a') : Letter;
	});
	if (auto const dot{name.rfind('.')}; dot != std::string::npos && name.find('/', dot) == std::string::npos)
		name.erase(dot);
	return false == variant_of(name).empty();
}

void session_models::begin(season const Time, float const Share, bool const detail)
{
	m_begun = true;
	m_time = Time;
	detailed = detail;
	// a share which isn't a number (treegenx.share nan) is the full tree
	m_share = std::isfinite(Share) ? std::clamp(Share, 0.05f, 1.f) : 1.f;
}

std::string session_models::resolve(std::string const &Name, maker const &Make, reporter const &Failed)
{
	auto named{variant_of(Name)};
	if (named.empty())
		return Name;
	if (auto const known{m_known.find(named)}; known != m_known.end())
		return known->second.made ? known->second.name : Name;
	auto const variant{parse_variant(std::string_view{named}.substr(pool_folder.size()))};
	if (false == variant.has_value())
		return Name;
	auto made{made_folder(m_time, m_share, detailed) + variant->name()};
	std::string error;
	if (Make && Make(*variant, made, error))
	{
		++m_made;
		return m_known.try_emplace(std::move(named), true, std::move(made)).first->second.name;
	}
	if (Failed)
		Failed(*variant, error);
	m_known.try_emplace(std::move(named), known_model{false, {}});
	return Name;
}

void session_models::reset()
{
	m_begun = false;
	m_made = 0;
	m_known.clear();
}

} // namespace trees
