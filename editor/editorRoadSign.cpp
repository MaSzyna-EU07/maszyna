/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorRoadSign.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>

namespace road_sign
{

namespace
{

// signs of a plate which isn't the usual one of their kind. a code stands for the ones with a letter or a variant after it as well
struct plate
{
	std::string_view code;
	char const *model;
};
constexpr std::array plates{
    plate{"a-7", "a-7"},          plate{"b-20", "b-20"},        plate{"b-40", "b_kwadrat"},   plate{"b-43", "b_kwadrat"},   plate{"b-44", "b_kwadrat"},   plate{"c-17", "c-17"},
    plate{"d-1", "d-1"},          plate{"d-2", "d-1"},          plate{"d-3", "d-600x600"},    plate{"d-4", "d-600x600"},    plate{"d-5", "d-600x600"},    plate{"d-6", "d-600x600"},
    plate{"d-18a", "d-600x750"},  plate{"d-18b", "d-600x750"},  plate{"d-18", "d-600x600"},   plate{"d-19", "d-600x300"},   plate{"d-20", "d-600x300"},   plate{"d-21", "d-600x600"},
    plate{"d-35", "d-600x600"},   plate{"d-36", "d-600x600"},   plate{"d-40", "d-900x600"},   plate{"d-41", "d-900x600"},   plate{"d-42", "d-1200x530"},  plate{"d-43", "d-1200x530"},
    plate{"d-44", "d-900x1200"},  plate{"d-45", "d-900x1200"},  plate{"d-46", "d-900x420"},   plate{"d-47", "d-900x420"},   plate{"d-48", "d-900x1200"},  plate{"d-49", "d-1200x1800"},
    plate{"d-50", "d-900x1200"},  plate{"d-51", "d-900x1200"},  plate{"d-52", "d-900x420"},   plate{"d-53", "d-900x420"}};

struct meaning
{
	std::string_view code;
	char const *text;
};
constexpr std::array meanings{meaning{"a-1", "bend to the right##sign"},
                              meaning{"a-2", "bend to the left##sign"},
                              meaning{"a-3", "bends, the first to the right##sign"},
                              meaning{"a-4", "bends, the first to the left##sign"},
                              meaning{"a-5", "crossroads##sign"},
                              meaning{"a-6a", "crossroads with a minor road##sign"},
                              meaning{"a-7", "give way##sign"},
                              meaning{"a-9", "level crossing with barriers##sign"},
                              meaning{"a-10", "level crossing without barriers##sign"},
                              meaning{"a-11", "uneven road##sign"},
                              meaning{"a-12a", "road narrows##sign"},
                              meaning{"a-14", "roadworks##sign"},
                              meaning{"a-15", "slippery road##sign"},
                              meaning{"a-16", "pedestrian crossing ahead##sign"},
                              meaning{"a-17", "children##sign"},
                              meaning{"a-18b", "wild animals##sign"},
                              meaning{"a-21", "tram##sign"},
                              meaning{"a-29", "traffic lights##sign"},
                              meaning{"a-30", "other danger##sign"},
                              meaning{"b-1", "closed to all vehicles##sign"},
                              meaning{"b-2", "no entry##sign"},
                              meaning{"b-5", "no lorries##sign"},
                              meaning{"b-20", "stop##sign"},
                              meaning{"b-21", "no left turn##sign"},
                              meaning{"b-22", "no right turn##sign"},
                              meaning{"b-23", "no U-turn##sign"},
                              meaning{"b-25", "no overtaking##sign"},
                              meaning{"b-33", "speed limit##sign"},
                              meaning{"b-34", "end of a speed limit##sign"},
                              meaning{"b-35", "no parking##sign"},
                              meaning{"b-36", "no stopping##sign"},
                              meaning{"b-41", "no pedestrians##sign"},
                              meaning{"b-42", "end of the prohibitions##sign"},
                              meaning{"b-43", "speed limit zone##sign"},
                              meaning{"b-44", "end of a speed limit zone##sign"},
                              meaning{"c-2", "right turn ahead##sign"},
                              meaning{"c-4", "left turn ahead##sign"},
                              meaning{"c-5", "straight on##sign"},
                              meaning{"c-9", "pass on the right##sign"},
                              meaning{"c-12", "roundabout##sign"},
                              meaning{"c-13", "cycle way##sign"},
                              meaning{"c-16", "footway##sign"},
                              meaning{"d-1", "road with the right of way##sign"},
                              meaning{"d-2", "end of the right of way##sign"},
                              meaning{"d-3", "one-way road##sign"},
                              meaning{"d-4a", "dead end##sign"},
                              meaning{"d-6", "pedestrian crossing##sign"},
                              meaning{"d-15", "bus stop##sign"},
                              meaning{"d-17", "tram stop##sign"},
                              meaning{"d-18", "car park##sign"},
                              meaning{"d-40", "residential zone##sign"},
                              meaning{"d-41", "end of a residential zone##sign"},
                              meaning{"d-42", "built-up area##sign"},
                              meaning{"d-43", "end of a built-up area##sign"},
                              meaning{"g-1a", "marker post, 3 stripes, on the right##sign"},
                              meaning{"g-1b", "marker post, 2 stripes, on the right##sign"},
                              meaning{"g-1c", "marker post, 1 stripe, on the right##sign"},
                              meaning{"g-1d", "marker post, 3 stripes, on the left##sign"},
                              meaning{"g-1e", "marker post, 2 stripes, on the left##sign"},
                              meaning{"g-1f", "marker post, 1 stripe, on the left##sign"}};

bool digit(char const Letter)
{
	return std::isdigit(static_cast<unsigned char>(Letter)) != 0;
}

// true if the code is that sign or a variant of it: b-33 stands for b-33_50 and d-4 for d-4a, but a-1 not for a-10
bool stands_for(std::string_view const Sign, std::string_view const Code)
{
	return Code.starts_with(Sign) && (Code.size() == Sign.size() || false == digit(Code[Sign.size()]));
}

} // namespace

family family_of(std::string_view const Code)
{
	if (Code.size() < 3 || Code[1] != '-' || false == digit(Code[2]))
		return family::count;
	switch (Code[0])
	{
	case 'a':
		return family::warning;
	case 'b':
		return family::prohibition;
	case 'c':
		return family::mandatory;
	case 'd':
		return family::information;
	case 'g':
		return family::crossing;
	default:
		return family::count;
	}
}

std::string model_of(std::string_view const Code)
{
	std::string const folder{"znaki/znak_"};
	auto const kind{family_of(Code)};
	if (kind == family::count)
		return {};
	// the longest code which fits is the one meant: d-18a rather than d-18
	plate const *best{nullptr};
	for (auto const &candidate : plates)
	{
		if (stands_for(candidate.code, Code) && (best == nullptr || candidate.code.size() > best->code.size()))
			best = &candidate;
	}
	if (best != nullptr)
		return folder + best->model;
	switch (kind)
	{
	case family::warning:
		return folder + "a";
	case family::prohibition:
		return folder + "b-800";
	case family::mandatory:
		return folder + "c-600";
	case family::information:
		return folder + "d-600x750";
	default:
		// the other signs of the crossings have models of their own, with no place for an image
		return stands_for("g-1", Code) ? folder + "g" : std::string{};
	}
}

char const *meaning_of(std::string_view const Code)
{
	// what's after _ is a variant of the same sign; a letter makes it another one
	auto const sign{Code.substr(0, Code.find('_'))};
	auto const found{std::ranges::find(meanings, sign, &meaning::code)};
	return found != meanings.end() ? found->text : "";
}

bool ahead(std::string_view const Left, std::string_view const Right)
{
	std::size_t left{0};
	std::size_t right{0};
	while (left < Left.size() && right < Right.size())
	{
		if (digit(Left[left]) && digit(Right[right]))
		{
			// what's compared is a number: the longer one is the greater, of two alike the first digit which differs tells
			auto const number = [](std::string_view const Text, std::size_t const From) {
				auto to{From};
				while (to < Text.size() && digit(Text[to]))
					++to;
				return Text.substr(From, to - From);
			};
			auto const first{number(Left, left)};
			auto const second{number(Right, right)};
			if (first.size() != second.size())
				return first.size() < second.size();
			if (first != second)
				return first < second;
			left += first.size();
			right += second.size();
			continue;
		}
		if (Left[left] != Right[right])
			return Left[left] < Right[right];
		++left;
		++right;
	}
	return Left.size() - left < Right.size() - right;
}

} // namespace road_sign
