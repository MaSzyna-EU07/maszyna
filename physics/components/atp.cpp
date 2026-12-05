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

constexpr std::array<SystemName, 2> kSystemNames{{{AtpSystem::shp, "shp"}, {AtpSystem::etcs, "etcs"}}};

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

void Atp::Configure()
{
	etcs.config.level1 = config.etcsLevel1;
	etcs.config.level2 = config.etcsLevel2;
	etcs.config.nationalSystem = config.shp;
	etcs.config.tractionCutOff = config.tractionCutOff;
	etcs.config.trainInterface = config.etcsTrainInterface;
	if (config.maxSpeed > 0.0)
		etcs.config.maxSpeed = config.maxSpeed;
}

bool Atp::SwitchedOff(std::string_view const CellText)
{
	return std::ranges::equal(CellText, std::string_view{"off"}, [](char const A, char const B) { return std::tolower(static_cast<unsigned char>(A)) == B; });
}

bool Atp::Has(AtpSystem const System) const
{
	switch (System)
	{
	case AtpSystem::shp: return config.shp;
	case AtpSystem::etcs: return EtcsEquipped();
	default: return false;
	}
}

bool Atp::ShpActive() const
{
	return config.shp && (false == EtcsEquipped() || etcs.NationalSystemActive());
}

bool Atp::TakeCabSignal()
{
	// a resonator read while SHP is left out is forgotten
	return shp.TakeCabSignal() && ShpActive();
}

void Atp::EtcsRequest(physics::EtcsRequest const Request, int const Value)
{
	if (EtcsEquipped())
		etcs.Request(Request, Value);
}

bool Atp::EtcsRadio(EtcsMessage const &Message)
{
	return EtcsEquipped() && etcs.Radio(Message);
}

bool Atp::Read(AtpTelegram const &Telegram)
{
	// a point switched off by its cell, as a balise group of a temporary restriction no longer in force
	if (Telegram.switched && SwitchedOff(Telegram.cellText))
		return false;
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
		demand.serviceBrake = demand.serviceBrake || asked.serviceBrake;
		demand.tractionCutOff = demand.tractionCutOff || asked.tractionCutOff;
		demand.mainSwitchOff = demand.mainSwitchOff || asked.mainSwitchOff;
		demand.lowerPantographs = demand.lowerPantographs || asked.lowerPantographs;
	}
}

} // namespace physics
