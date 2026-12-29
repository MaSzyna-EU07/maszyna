/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcepaths.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

namespace world_source_paths {

namespace {

constexpr std::string_view separators{"/\\"};

// whether Windows opens a device under the name of a file, whatever its extension (nul.txt)
bool deviceName(std::string_view part) {
	part = part.substr(0, part.find('.'));
	part = part.substr(0, part.find_last_not_of(' ') + 1);
	std::string name{part};
	std::ranges::transform(name, name.begin(), [](char const letter) { return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a') : letter; });
	if (constexpr std::array<std::string_view, 6> devices{"con", "prn", "aux", "nul", "conin$", "conout$"}; std::ranges::find(devices, name) != devices.end())
		return true;
	return name.size() == 4 && (name.starts_with("com") || name.starts_with("lpt")) && name.back() >= '0' && name.back() <= '9';
}

bool plainName(std::string_view const part) {
	auto const refused{[](char const letter) {
		auto const byte{static_cast<unsigned char>(letter)};
		return byte < 0x20 || byte == 0x7f || std::string_view{"<>:\"|?*"}.find(letter) != std::string_view::npos;
	}};
	return false == part.ends_with('.') && false == part.ends_with(' ') && std::ranges::none_of(part, refused) && false == deviceName(part);
}

// the names between the separators, an empty one between two in a row
std::vector<std::string_view> partsOf(std::string_view const name) {
	std::vector<std::string_view> parts;
	std::size_t start{0};
	while (start <= name.size()) {
		auto const end{std::min(name.find_first_of(separators, start), name.size())};
		parts.push_back(name.substr(start, end - start));
		start = end + 1;
	}
	return parts;
}

} // namespace

bool Inside(std::string_view const name) {
	if (name.empty() || separators.find(name.front()) != std::string_view::npos)
		return false;
	std::size_t depth{0};
	for (auto const part : partsOf(name)) {
		// two separators in a row, or the folder itself
		if (part.empty() || part == ".")
			continue;
		if (part == "..") {
			if (depth == 0)
				return false;
			--depth;
			continue;
		}
		if (false == plainName(part))
			return false;
		++depth;
	}
	return depth > 0;
}

bool Local(std::string_view name) {
	if (name.empty() || OnNetwork(name))
		return false;
	// the drive; what goes on after it from its root, or from the folder the program has on it, holds no other
	if (auto const letter{name.front()}; name.size() > 2 && ((letter >= 'a' && letter <= 'z') || (letter >= 'A' && letter <= 'Z')) && name[1] == ':')
		name.remove_prefix(2);
	if (OnNetwork(name))
		return false;
	return std::ranges::all_of(partsOf(name), [](std::string_view const part) { return part.empty() || part == "." || part == ".." || plainName(part); });
}

std::optional<std::filesystem::path> In(std::filesystem::path const &folder, std::string_view const name) {
	if (false == Inside(name))
		return std::nullopt;
	return folder / std::filesystem::path{name};
}

bool OnNetwork(std::string_view const name) {
	return name.size() >= 2 && separators.find(name[0]) != std::string_view::npos && separators.find(name[1]) != std::string_view::npos;
}

} // namespace world_source_paths
