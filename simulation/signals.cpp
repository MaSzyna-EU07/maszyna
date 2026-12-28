/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/signals.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <format>
#include <iterator>
#include <ostream>
#include <ranges>
#include <span>
#include <utility>

#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "world/MemCell.h"

namespace simulation {

namespace {

// the cells and the models of the scenery
class SceneryOutput : public SignalOutput
{
  public:
	void WriteCell(std::string const &Cell, signalling::SignalCell const &Values) override
	{
		if (auto *cell{Memory.find(Cell)}; cell != nullptr)
			cell->UpdateValues(Values.command, Values.value1, Values.value2, basic_event::flags::text | basic_event::flags::value1 | basic_event::flags::value2);
	}
	bool Light(std::string const &Model, std::span<int const> const Values) override
	{
		auto *instance{Instances.find(Model)};
		if (instance == nullptr)
			return false;
		for (std::size_t index{0}; index < std::min<std::size_t>(Values.size(), iMaxNumLights); ++index)
		{
			if (Values[index] != -1)
				instance->LightSet(static_cast<int>(index), static_cast<float>(Values[index]));
		}
		return true;
	}
	bool Knows(std::string const &Event) const override { return Events.FindEvent(Event) != nullptr || Events.is_deferred(Event); }
	void Launch(std::string const &Event) override
	{
		if (auto *event{Events.FindEvent(Event)}; event != nullptr)
			Events.AddToQuery(event, nullptr);
		else
			Events.launch_deferred(Event, nullptr);
	}
};

SceneryOutput sceneryOutput; // NOSONAR(cpp:S5421) it holds nothing; the table below writes through it

} // namespace

SignalTable &Signals()
{
	static SignalTable instance{sceneryOutput};
	return instance;
}

bool SignalTable::Add(world_source_signal::PlacedSignal Placed)
{
	auto const *system{signalling::Find(Placed.system)};
	auto const name{Placed.definition.name};
	if (system == nullptr || m_signals.contains(name))
		return false;
	auto &network{m_networks[Placed.system]};
	if (network == nullptr)
		network = std::make_unique<signalling::SignalNetwork>(*system);
	network->Add(Placed.definition);
	if (Placed.definition.head.kind == signalling::SignalKind::block)
	{
		// as the templates of the automatic block start: the green, whose event works only from the orange later on
		if (auto const green{signalling::ReadAlias("s2", *system, Placed.definition.head)}; green.has_value())
			network->Ask(name, green->request, Timer::GetTime());
	}
	m_signals.try_emplace(name, std::move(Placed), system, network.get());
	return true;
}

SignalTable::Entry const *SignalTable::find(std::string_view const Name) const
{
	auto const found{m_signals.find(Name)};
	return found != m_signals.end() ? &found->second : nullptr;
}

std::vector<std::string_view> SignalTable::EventsOf(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	return signal != nullptr ? signalling::AliasesOf(*signal->system, signal->placed.definition.head) : std::vector<std::string_view>{};
}

std::string_view SignalTable::CellSuffix(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	if (signal == nullptr || signal->placed.definition.head.kind == signalling::SignalKind::repeater)
		return {};
	return signal->placed.definition.head.kind == signalling::SignalKind::distant ? "_sem_distmem" : "_sem_mem";
}

std::string_view SignalTable::ReadingSuffix(std::string_view const Name) const
{
	auto const cell{CellSuffix(Name)};
	if (cell.empty())
		return {};
	return cell == "_sem_mem" ? "_sem_info" : "_sem_distinfo";
}

std::optional<SignalTable::Told> SignalTable::ToldBy(std::string_view const Cell, signalling::SignalCell const &Held) const
{
	auto const suffix{Cell.rfind("_sem_")};
	if (m_signals.empty() || suffix == std::string_view::npos)
		return std::nullopt;
	auto const name{Cell.substr(0, suffix)};
	auto const *signal{find(name)};
	if (signal == nullptr || CellSuffix(name) != Cell.substr(suffix) || signal->network->Cell(name) != Held)
		return std::nullopt;
	return Told{*signal->network->IndicationOf(name), signal->placed.definition.head};
}

bool SignalTable::AskByAlias(std::string_view const Name, std::string_view const Event)
{
	auto const *signal{find(Name)};
	if (signal == nullptr)
		return false;
	auto const taken{signal->network->AskByAlias(Name, Event, Timer::GetTime())};
	showChanged(Event.starts_with("w24") || Event.starts_with("sp") ? Telling::no : Telling::yes);
	return taken;
}

void SignalTable::Update()
{
	if (m_signals.empty())
		return;
	for (auto const &network : m_networks | std::views::values)
		network->Update(Timer::GetTime());
	showChanged(Telling::yes);
}

void SignalTable::showChanged(Telling const Discs)
{
	for (auto const &network : m_networks | std::views::values)
	{
		for (auto const &name : network->TakeChanged())
		{
			auto const found{m_signals.find(name)};
			if (found == m_signals.end())
				continue;
			show(name, found->second);
			if (Discs == Telling::yes)
				tell(name, found->second);
		}
	}
}

std::string SignalTable::announcingEvent(std::string const &Told, int const Number) const
{
	for (auto const *const kind : {"os", "sp"})
	{
		if (auto event{std::format("{}_{}{}", Told, kind, Number)}; m_output.Knows(event))
			return event;
	}
	return {};
}

void SignalTable::tell(std::string_view const Name, Entry const &Signal)
{
	if (Signal.placed.tells.empty())
		return;
	auto const number{signalling::AnnouncingEvent(*Signal.network->IndicationOf(Name), Signal.placed.definition.head.kind)};
	for (auto const &told : Signal.placed.tells)
	{
		if (auto const event{announcingEvent(told, number)}; false == event.empty())
			m_output.Launch(event);
	}
}

void SignalTable::ShowAll()
{
	for (auto const &network : m_networks | std::views::values)
		network->TakeChanged();
	for (auto &[name, signal] : m_signals)
		show(name, signal);
}

void SignalTable::LightMissing()
{
	for (auto &[name, signal] : m_signals)
	{
		if (signal.missing.empty())
			continue;
		std::vector<world_source_signal::SignalModel> models;
		std::ranges::copy_if(signal.placed.models, std::back_inserter(models), [&signal](auto const &Model) { return signal.missing.contains(Model.instance); });
		light(name, signal, models);
	}
}

std::vector<std::string> SignalTable::Models() const
{
	std::vector<std::string> models;
	for (auto const &[name, signal] : m_signals)
	{
		for (auto const &model : signal.placed.models)
			models.push_back(model.instance);
	}
	return models;
}

std::vector<std::pair<std::string, std::string>> SignalTable::Missing() const
{
	std::vector<std::pair<std::string, std::string>> missing;
	for (auto const &[name, signal] : m_signals)
	{
		for (auto const &model : signal.missing)
			missing.emplace_back(name, model);
	}
	return missing;
}

std::vector<std::pair<std::string, std::string>> SignalTable::Untold() const
{
	std::vector<std::pair<std::string, std::string>> untold;
	for (auto const &[name, signal] : m_signals)
	{
		for (auto const &told : signal.placed.tells)
		{
			// a parameter left out where a template is placed reads as none
			if (told != "none" && announcingEvent(told, 1).empty())
				untold.emplace_back(name, told);
		}
	}
	return untold;
}

std::vector<std::string> SignalTable::UnusedAspects(std::string_view const Name) const
{
	std::vector<std::string> unused;
	auto const *signal{find(Name)};
	if (signal == nullptr)
		return unused;
	auto const &definition{signal->placed.definition};
	// the empty name is the signal with its lamps out
	for (auto const &aspect : definition.overrides | std::views::keys)
	{
		if (false == aspect.empty() && false == signal->system->CanShow(aspect, definition.head))
			unused.push_back(aspect);
	}
	return unused;
}

void SignalTable::show(std::string_view const Name, Entry &Signal)
{
	if (auto const written{Signal.network->Cell(Name)}; written.has_value())
		m_output.WriteCell(std::format("{}{}", Name, CellSuffix(Name)), *written);
	light(Name, Signal, Signal.placed.models);
}

void SignalTable::light(std::string_view const Name, Entry &Signal, std::span<world_source_signal::SignalModel const> const Models)
{
	// the lamps from the top, a chamber without a lamp left out as in the models, then the stripes
	auto const lights{Signal.network->Lights(Name)};
	auto const lamps{std::min(lights.size(), static_cast<std::size_t>(std::ranges::count_if(Signal.placed.definition.head.lamps, [](char const Lamp) { return Lamp != 'x'; })))};
	std::array const leftTrack{Signal.network->Find(Name)->shown.leftTrack ? 1 : 0};
	Signal.missing.clear();
	for (auto const &[part, instance] : Models)
	{
		using world_source_signal::SignalPart;
		std::span<int const> values{leftTrack};
		if (part == SignalPart::lamps)
			values = std::span{lights}.first(lamps);
		else if (part == SignalPart::stripes)
			values = std::span{lights}.subspan(lamps);
		if (false == m_output.Light(instance, values))
			Signal.missing.insert(instance);
	}
}

void SignalTable::ExportAsText(std::ostream &Output) const
{
	for (auto const &signal : m_signals | std::views::values)
		Output << world_source_signal::SignalStatement(signal.placed) << '\n';
}

std::vector<std::string_view> SignalTable::Names() const
{
	std::vector<std::string_view> names;
	std::ranges::copy(m_signals | std::views::keys, std::back_inserter(names));
	return names;
}

signalling::SignalState const *SignalTable::Find(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	return signal != nullptr ? signal->network->Find(Name) : nullptr;
}

bool SignalTable::Restore(std::string_view const Name, signalling::SignalRequest const &Request, std::optional<double> const SubstituteUntil)
{
	auto const *signal{find(Name)};
	if (signal == nullptr)
		return false;
	signal->network->Restore(Name, Request, SubstituteUntil);
	showChanged(Telling::no);
	return true;
}

SignalEvent::SignalEvent(std::string Signal, std::string Alias) : m_signal{std::move(Signal)}, m_alias{std::move(Alias)}
{
	m_name = std::format("{}_{}", m_signal, m_alias);
	// its signal is exported, and makes it anew
	m_exportable = false;
}

void SignalEvent::run_()
{
	if (false == Signals().AskByAlias(m_signal, m_alias))
		ErrorLog(std::format(R"(Bad event: "{}", the signal "{}" can't show that aspect now)", m_name, m_signal));
}

} // namespace simulation
