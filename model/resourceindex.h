#pragma once

#include <algorithm>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>

#include "utilities/transparenthash.h"

// the textures or the materials made so far, by the name of their file and the traits they were asked for with: the letters after the
// colon in a name (rails:st, edges clamped both ways), in any order. one file used with other traits is another texture, as the traits
// are set on the texture itself
class resource_index
{
  public:
	std::optional<std::size_t> find(std::string_view const Name, std::string_view const Traits) const
	{
		auto const lookup{m_handles.find(key(Name, Traits))};
		return lookup != m_handles.end() ? std::make_optional(lookup->second) : std::nullopt;
	}
	// the first one of a name and traits stays
	void add(std::string_view const Name, std::string_view const Traits, std::size_t const Handle) { m_handles.try_emplace(key(Name, Traits), Handle); }

	// the traits in the name of a texture, empty for none
	static std::string_view traits(std::string_view const Name)
	{
		auto const colon{Name.rfind(':')};
		return colon != std::string_view::npos ? Name.substr(colon + 1) : std::string_view{};
	}

  private:
	static std::string key(std::string_view const Name, std::string_view const Traits)
	{
		std::string text{Name};
		if (Traits.empty())
			return text;
		std::string letters{Traits};
		std::ranges::sort(letters);
		auto const [repeated, end]{std::ranges::unique(letters)};
		letters.erase(repeated, end);
		return text + ':' + letters;
	}
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> m_handles;
};
