/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the names of the levels, modes and categories of the ETCS on board

#include "stdafx.h"
#include "physics/etcs/etcstypes.h"

#include <algorithm>
#include <array>
#include <cctype>

namespace physics
{

namespace
{

struct LevelName
{
	EtcsLevel level;
	std::string_view name;
};

constexpr std::array<LevelName, 4> kLevelNames{{{EtcsLevel::level0, "0"}, {EtcsLevel::ntc, "ntc"}, {EtcsLevel::level1, "1"}, {EtcsLevel::level2, "2"}}};

struct ModeName
{
	EtcsMode mode;
	std::string_view name;
};

constexpr std::array<ModeName, 14> kModeNames{{{EtcsMode::noPower, "NP"},
                                               {EtcsMode::standBy, "SB"},
                                               {EtcsMode::staffResponsible, "SR"},
                                               {EtcsMode::fullSupervision, "FS"},
                                               {EtcsMode::onSight, "OS"},
                                               {EtcsMode::shunting, "SH"},
                                               {EtcsMode::trip, "TR"},
                                               {EtcsMode::postTrip, "PT"},
                                               {EtcsMode::nationalSystem, "SN"},
                                               {EtcsMode::unfitted, "UN"},
                                               {EtcsMode::isolation, "IS"},
                                               {EtcsMode::systemFailure, "SF"},
                                               {EtcsMode::nonLeading, "NL"},
                                               {EtcsMode::limitedSupervision, "LS"}}};

struct CategoryName
{
	EtcsTrainCategory category;
	std::string_view name;
};

constexpr std::array<CategoryName, 5> kCategoryNames{
    {{EtcsTrainCategory::passenger1, "PASS1"}, {EtcsTrainCategory::passenger2, "PASS2"}, {EtcsTrainCategory::passenger3, "PASS3"}, {EtcsTrainCategory::freightP, "FP"}, {EtcsTrainCategory::freightG, "FG"}}};

bool sameName(std::string_view const Left, std::string_view const Right)
{
	return std::ranges::equal(Left, Right, [](char const A, char const B) { return std::tolower(static_cast<unsigned char>(A)) == std::tolower(static_cast<unsigned char>(B)); });
}

} // namespace

std::string_view EtcsLevelName(EtcsLevel const Level)
{
	auto const found{std::ranges::find(kLevelNames, Level, &LevelName::level)};
	return found != kLevelNames.end() ? found->name : std::string_view{"?"};
}

std::optional<EtcsLevel> EtcsLevelNamed(std::string_view const Name)
{
	auto const found{std::ranges::find_if(kLevelNames, [Name](LevelName const &Entry) { return sameName(Entry.name, Name); })};
	if (found == kLevelNames.end())
		return std::nullopt;
	return found->level;
}

std::string_view EtcsModeName(EtcsMode const Mode)
{
	auto const found{std::ranges::find(kModeNames, Mode, &ModeName::mode)};
	return found != kModeNames.end() ? found->name : std::string_view{"?"};
}

std::uint8_t EtcsModeNumber(EtcsMode const Mode)
{
	switch (Mode)
	{
		using enum EtcsMode;
	case fullSupervision:
		return 0;
	case limitedSupervision:
		return 1;
	case onSight:
		return 2;
	case staffResponsible:
		return 3;
	case shunting:
		return 4;
	case unfitted:
		return 5;
	case standBy:
		return 8;
	case trip:
		return 9;
	case postTrip:
		return 10;
	case systemFailure:
		return 11;
	case isolation:
		return 12;
	case nonLeading:
		return 14;
	case nationalSystem:
		return 15;
	case noPower:
		break;
	}
	return 13;
}

std::uint8_t EtcsLevelNumber(EtcsLevel const Level)
{
	switch (Level)
	{
		using enum EtcsLevel;
	case level0:
		return 0;
	case level1:
		return 1;
	case level2:
		return 2;
	case ntc:
		return 4;
	case unknown:
		break;
	}
	return 5;
}

std::string_view EtcsTrainCategoryName(EtcsTrainCategory const Category)
{
	auto const found{std::ranges::find(kCategoryNames, Category, &CategoryName::category)};
	return found != kCategoryNames.end() ? found->name : std::string_view{"?"};
}

} // namespace physics
