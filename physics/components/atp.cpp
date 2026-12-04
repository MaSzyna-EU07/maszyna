/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the automatic train protection (ATP): the names of its systems, the units on board

#include "stdafx.h"
#include "physics/components/atp.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <optional>
#include <string_view>
#include <utility>

namespace physics
{

namespace
{

struct SystemName
{
	AtpSystem system;
	std::string_view name;
};

constexpr std::array<SystemName, 1> kSystemNames{{{AtpSystem::shp, "shp"}}};

bool sameName(std::string_view const Left, std::string_view const Right)
{
	return std::ranges::equal(Left, Right, [](char const A, char const B) { return std::tolower(static_cast<unsigned char>(A)) == std::tolower(static_cast<unsigned char>(B)); });
}

} // namespace

std::string_view AtpSystemName(AtpSystem const System)
{
	auto const found{std::ranges::find(kSystemNames, System, &SystemName::system)};
	return found != kSystemNames.end() ? found->name : std::string_view{};
}

std::optional<AtpSystem> AtpSystemNamed(std::string_view const Name)
{
	auto const found{std::ranges::find_if(kSystemNames, [Name](SystemName const &Entry) { return sameName(Entry.name, Name); })};
	if (found == kSystemNames.end())
		return std::nullopt;
	return found->system;
}

bool ShpUnit::Read(AtpTelegram const &Telegram)
{
	if (Telegram.system != AtpSystem::shp)
		return false;
	cabSignal = true;
	return true;
}

AtpDemand ShpUnit::Update(AtpInputs const &Inputs, double const dt)
{
	// the cab signal it sets off brakes through the security system
	static_cast<void>(Inputs);
	static_cast<void>(dt);
	return {};
}

bool ShpUnit::TakeCabSignal()
{
	return std::exchange(cabSignal, false);
}

bool Atp::Has(AtpSystem const System) const
{
	return System == AtpSystem::shp && config.shp;
}

bool Atp::Read(AtpTelegram const &Telegram)
{
	auto taken{false};
	for (auto *unit : Units())
		if (unit != nullptr && unit->System() == Telegram.system)
			taken = unit->Read(Telegram) || taken;
	return taken;
}

void Atp::Update(AtpInputs const &Inputs, double const dt)
{
	demand = {};
	for (auto *unit : Units())
	{
		if (unit == nullptr)
			continue;
		auto const asked{unit->Update(Inputs, dt)};
		demand.emergencyBrake = demand.emergencyBrake || asked.emergencyBrake;
	}
}

} // namespace physics
