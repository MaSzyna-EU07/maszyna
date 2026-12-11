/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "model/defaultskin.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <optional>

namespace
{

std::string lowered(std::string_view const Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return result;
}

// the words of a name, between the separators the names of the files of the game use
std::vector<std::string> words_of(std::string_view const Name)
{
	std::vector<std::string> result;
	std::string word;
	for (auto const letter : Name)
	{
		if ((letter == '_') || (letter == '-') || (letter == '.') || (letter == ' '))
		{
			if (false == word.empty())
			{
				result.push_back(std::move(word));
			}
			word.clear();
			continue;
		}
		word.push_back(letter);
	}
	if (false == word.empty())
	{
		result.push_back(std::move(word));
	}
	return result;
}

bool is_texture(std::string const &Extension)
{
	constexpr std::array<std::string_view, 6> textures{".tga", ".dds", ".png", ".bmp", ".jpg", ".mat"};
	return std::ranges::find(textures, Extension) != textures.end();
}

// a map of the material of a skin rather than the skin: the last word of its name says what it holds
bool is_map(std::vector<std::string> const &Words)
{
	constexpr std::array<std::string_view, 11> maps{"refl", "specgloss", "spec", "normal", "normalmap", "nm", "n", "ao", "height", "rough", "metal"};
	return (false == Words.empty()) && (std::ranges::find(maps, Words.back()) != maps.end());
}

struct candidate
{
	std::string name;
	std::size_t shared{0};
	std::size_t words{0};
};

// whether A is a better guess than B
bool better(candidate const &A, candidate const &B)
{
	if (A.shared != B.shared)
	{
		return A.shared > B.shared;
	}
	if (A.words != B.words)
	{
		return A.words < B.words;
	}
	if (A.name.size() != B.name.size())
	{
		return A.name.size() < B.name.size();
	}
	return A.name < B.name;
}

} // namespace

namespace default_skin
{

std::string Guess(std::string_view const ModelFile, std::vector<std::string> const &Textures)
{
	std::string file{ModelFile};
	std::ranges::replace(file, '\\', '/');
	auto const path{std::filesystem::path{file}};
	auto const modelwords{words_of(lowered(path.stem().string()))};
	std::optional<candidate> best;
	for (auto const &texture : Textures)
	{
		auto const texturepath{std::filesystem::path{texture}};
		if (false == is_texture(lowered(texturepath.extension().string())))
		{
			continue;
		}
		auto const name{texturepath.stem().string()};
		auto const texturewords{words_of(lowered(name))};
		if (is_map(texturewords))
		{
			continue;
		}
		auto const shared{static_cast<std::size_t>(std::ranges::count_if(texturewords, [&modelwords](std::string const &Word) { return std::ranges::find(modelwords, Word) != modelwords.end(); }))};
		if (shared == 0)
		{
			continue;
		}
		candidate const found{name, shared, texturewords.size()};
		if ((false == best.has_value()) || better(found, *best))
		{
			best = found;
		}
	}
	if (false == best.has_value())
	{
		return {};
	}
	auto const folder{path.parent_path().generic_string()};
	return folder.empty() ? best->name : folder + '/' + best->name;
}

} // namespace default_skin
