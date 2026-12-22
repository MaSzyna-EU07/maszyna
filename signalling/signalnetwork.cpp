/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "signalling/signalnetwork.h"

#include <algorithm>
#include <iterator>
#include <utility>

namespace signalling {

namespace {

// [s] how long the substitute signal lights, as the events _wyg_sz of the templates put it out
double constexpr substituteTime{90.0};

int valueOf(LampState const State)
{
	switch (State)
	{
	case LampState::on:
		return 1;
	case LampState::blink:
		return 2;
	default:
		return 0;
	}
}

} // namespace

SignalNetwork::SignalNetwork(SignallingSystem const &System, bool const Compose) : m_system{System}, m_compose{Compose} {}

SignalNetwork::Signal *SignalNetwork::find(std::string_view const Name)
{
	auto const found{m_signals.find(Name)};
	return found != m_signals.end() ? &found->second : nullptr;
}

SignalNetwork::Signal const *SignalNetwork::find(std::string_view const Name) const
{
	auto const found{m_signals.find(Name)};
	return found != m_signals.end() ? &found->second : nullptr;
}

// what the signal shows for the request; none where its head can't show it
std::optional<Aspect> SignalNetwork::aspectFor(Signal const &Of, SignalRequest const &Request) const
{
	if (Request.dark)
		return Aspect{};
	auto const &head{Of.definition.head};
	auto const next{IndicationOf(Of.state.next)};
	if (Of.state.occupied)
		return m_system.Compose(Intent{}, next, head);
	if (Request.aspect.has_value() && (false == m_compose || false == next.has_value()))
		return m_system.CanShow(Request.aspect->name, head) ? Request.aspect : std::nullopt;
	return m_system.Compose(Request.intent, next, head);
}

bool SignalNetwork::Add(SignalDefinition Definition)
{
	auto const name{Definition.name};
	auto const [added, isNew]{m_signals.try_emplace(name)};
	if (false == isNew)
		return false;
	added->second.definition = std::move(Definition);
	m_changed.push_back(name);
	link(name, added->second.definition.belongsTo);
	refresh(name);
	// those in its rear may have been added before it
	auto const [first, last]{m_rear.equal_range(name)};
	std::vector<std::string> rear;
	std::transform(first, last, std::back_inserter(rear), [](auto const &Entry) { return Entry.second; });
	for (auto const &signal : rear)
		refresh(signal);
	return true;
}

bool SignalNetwork::Ask(std::string_view const Name, SignalRequest const &Request, double const Now)
{
	auto *signal{find(Name)};
	if (signal == nullptr || false == aspectFor(*signal, Request).has_value())
		return false;
	signal->state.asked = Request;
	signal->state.substituteUntil.reset();
	if (Request.intent.kind == IntentKind::substitute && false == Request.dark)
		signal->state.substituteUntil = Now + substituteTime;
	// the cell may change with the aspect the same (the speed of the shunting)
	if (false == std::exchange(signal->changed, true))
		m_changed.emplace_back(Name);
	refresh(Name);
	return true;
}

bool SignalNetwork::AskByAlias(std::string_view const Name, std::string_view const Event, double const Now)
{
	auto *signal{find(Name)};
	if (signal == nullptr)
		return false;
	auto const alias{ReadAlias(Event, m_system, signal->definition.head)};
	if (false == alias.has_value())
		return false;
	if (false == alias->condition.Holds(Cell(Name)))
		return true;
	// the indicator of the track of the other direction stays lit until its own event or the stop puts it out
	auto const &asked{signal->state.asked};
	auto request{alias->leftTrack.has_value() ? asked : alias->request};
	auto const isStop{request.dark || request.intent.kind == IntentKind::stop};
	request.intent.leftTrack = alias->leftTrack.value_or(asked.intent.leftTrack && false == isStop);
	if (request.aspect.has_value())
		request.aspect->leftTrack = request.intent.leftTrack && false == isStop;
	auto const until{signal->state.substituteUntil};
	if (false == Ask(Name, request, Now))
		return false;
	// the indicator doesn't light the substitute signal anew
	if (alias->leftTrack.has_value())
		signal->state.substituteUntil = until;
	return true;
}

void SignalNetwork::link(std::string const &Name, std::string_view const Next)
{
	auto &state{m_signals.find(Name)->second.state};
	auto const [first, last]{m_rear.equal_range(state.next)};
	if (auto const old{std::find_if(first, last, [&Name](auto const &Entry) { return Entry.second == Name; })}; old != last)
		m_rear.erase(old);
	state.next = Next;
	if (false == Next.empty())
		m_rear.emplace(Next, Name);
}

void SignalNetwork::SetNext(std::string_view const Name, std::string_view const Next)
{
	if (auto const *signal{find(Name)}; signal == nullptr || signal->state.next == Next)
		return;
	link(std::string{Name}, Next);
	refresh(Name);
}

void SignalNetwork::SetOccupied(std::string_view const Name, bool const Occupied)
{
	auto *signal{find(Name)};
	if (signal == nullptr || signal->state.occupied == Occupied)
		return;
	signal->state.occupied = Occupied;
	refresh(Name);
}

void SignalNetwork::Update(double const Now)
{
	for (auto const &[name, signal] : m_signals)
	{
		if (signal.state.substituteUntil.has_value() && Now >= *signal.state.substituteUntil)
			Ask(name, SignalRequest{}, Now);
	}
}

// works out the aspect of the signal and, where it changed, of those in its rear. it ends on a line closed into a loop too:
// an aspect tells of the next signal, or at most of the one after it, so a change doesn't go further back than that
void SignalNetwork::refresh(std::string_view const Name)
{
	std::vector<std::string> waiting{std::string{Name}};
	while (false == waiting.empty())
	{
		auto const name{std::move(waiting.back())};
		waiting.pop_back();
		auto *signal{find(name)};
		if (signal == nullptr)
			continue;
		auto aspect{aspectFor(*signal, signal->state.asked)};
		if (false == aspect.has_value() || *aspect == signal->state.shown)
			continue;
		signal->state.shown = std::move(*aspect);
		if (false == std::exchange(signal->changed, true))
			m_changed.push_back(name);
		auto const [first, last]{m_rear.equal_range(name)};
		std::transform(first, last, std::back_inserter(waiting), [](auto const &Entry) { return Entry.second; });
	}
}

SignalState const *SignalNetwork::Find(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	return signal != nullptr ? &signal->state : nullptr;
}

std::optional<Indication> SignalNetwork::IndicationOf(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	if (signal == nullptr)
		return std::nullopt;
	return m_system.Interpret(signal->state.shown, signal->definition.head);
}

AspectOverride const *SignalNetwork::overrideOf(Signal const &Of) const
{
	auto const found{Of.definition.overrides.find(Of.state.shown.name)};
	return found != Of.definition.overrides.end() ? &found->second : nullptr;
}

std::optional<SignalCell> SignalNetwork::Cell(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	if (signal == nullptr)
		return std::nullopt;
	if (auto const *own{overrideOf(*signal)}; own != nullptr && own->cell.has_value())
		return own->cell;
	CellContext context;
	context.shuntingSpeed = signal->state.asked.shuntingSpeed.value_or(context.shuntingSpeed);
	context.distance = signal->definition.distance;
	return CellOf(*IndicationOf(Name), signal->definition.head.kind, context);
}

std::vector<int> SignalNetwork::Lights(std::string_view const Name) const
{
	auto const *signal{find(Name)};
	if (signal == nullptr)
		return {};
	auto const &asked{signal->state.asked};
	if (false == asked.lights.empty() && asked.aspect.has_value() && asked.aspect->name == signal->state.shown.name)
		return asked.lights;
	if (auto const *own{overrideOf(*signal)}; own != nullptr && false == own->lights.empty())
		return own->lights;
	auto const lit{m_system.LampsOf(signal->state.shown, signal->definition.head)};
	std::vector<int> result;
	std::ranges::transform(lit.lamps, std::back_inserter(result), valueOf);
	std::ranges::transform(lit.stripes, std::back_inserter(result), valueOf);
	return result;
}

std::vector<std::string> SignalNetwork::TakeChanged()
{
	for (auto const &name : m_changed)
		find(name)->changed = false;
	return std::exchange(m_changed, {});
}

} // namespace signalling
