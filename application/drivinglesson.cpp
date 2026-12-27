/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/drivinglesson.h"

#include <algorithm>
#include <cmath>
#include <format>

#include <nlohmann/json.hpp>

namespace driving_lesson
{

namespace
{

// a mistake in the file, told to its author
std::optional<step> parse_step(nlohmann::json const &Entry, std::string &Error)
{
	if (false == Entry.is_object() || false == Entry.contains("text") || false == Entry["text"].is_object() || Entry["text"].empty())
	{
		Error = "no text";
		return std::nullopt;
	}
	step result;
	for (auto const &[language, text] : Entry["text"].items())
		result.texts.try_emplace(language, text.get<std::string>());
	result.command = Entry.value("command", std::string{});
	result.control = Entry.value("control", std::string{});
	result.parts = Entry.value("parts", std::vector<std::string>{});
	result.cover = Entry.value("cover", std::string{});
	if (Entry.contains("view"))
	{
		auto const way = Entry["view"].get<std::vector<float>>();
		if (way.size() != 3)
		{
			Error = R"("view" needs three numbers)";
			return std::nullopt;
		}
		result.view = {way[0], way[1], way[2]};
	}
	result.once = Entry.value("once", false);

	auto const done = Entry.value("done", nlohmann::json::object()); // not braces: they would make a list of it with gcc
	result.done.hint = done.value("hint", std::string{});
	result.done.parameter = done.value("parameter", 0.f);
	result.done.measure = done.value("measure", std::string{});
	if (done.contains("min"))
		result.done.least = done["min"].get<float>();
	if (done.contains("max"))
		result.done.most = done["max"].get<float>();
	if (result.done.hint.empty() == result.done.measure.empty())
	{
		Error = R"("done" needs either "hint" or "measure")";
		return std::nullopt;
	}
	if (false == result.done.measure.empty() && false == result.done.least.has_value() && false == result.done.most.has_value())
	{
		Error = R"("measure" needs "min" or "max")";
		return std::nullopt;
	}
	return result;
}

} // namespace

std::optional<lesson> parse(std::string_view const Text, std::string &Error)
{
	try
	{
		// a mark of the encoding, which some editors leave at the start, isn't a part of the file
		auto const start{Text.starts_with("\xEF\xBB\xBF") ? Text.begin() + 3 : Text.begin()};
		auto const file = nlohmann::json::parse(start, Text.end(), nullptr, true, true); // not braces: they would make a list of it with gcc
		if (false == file.is_object() || false == file.contains("steps") || false == file["steps"].is_array() || file["steps"].empty())
		{
			Error = "no steps";
			return std::nullopt;
		}
		lesson result;
		for (auto const &entry : file["steps"])
		{
			std::string error;
			auto parsed{parse_step(entry, error)};
			if (false == parsed.has_value())
			{
				Error = std::format("step {}: {}", result.steps.size() + 1, error);
				return std::nullopt;
			}
			result.steps.emplace_back(std::move(*parsed));
		}
		if (file.contains("end"))
		{
			for (auto const &[language, text] : file["end"].items())
				result.ending.try_emplace(language, text.get<std::string>());
		}
		return result;
	}
	catch (nlohmann::json::exception const &e)
	{
		Error = e.what();
		return std::nullopt;
	}
}

std::string file_name(std::string_view const Scenario)
{
	auto const dot{Scenario.rfind('.')};
	auto const folder{Scenario.find_last_of("/\\")};
	auto const cut{dot != std::string_view::npos && (folder == std::string_view::npos || dot > folder)};
	return std::string{cut ? Scenario.substr(0, dot) : Scenario} + ".lesson.json";
}

std::string text(texts const &Texts, std::string_view const Language)
{
	for (auto const language : {Language, std::string_view{"en"}})
	{
		if (auto const found{Texts.find(language)}; found != Texts.end())
			return found->second;
	}
	return Texts.empty() ? std::string{} : Texts.begin()->second;
}

std::string with_keys(std::string_view Text, std::function<std::string(std::string_view)> const &Key)
{
	std::string result;
	while (true)
	{
		auto const open{Text.find('{')};
		auto const close{Text.find('}', open == std::string_view::npos ? 0 : open)};
		if (open == std::string_view::npos || close == std::string_view::npos)
			return result.append(Text);
		result.append(Text.substr(0, open)).append(Key(Text.substr(open + 1, close - open - 1)));
		Text.remove_prefix(close + 1);
	}
}

bool in_range(condition const &Condition, float const Value)
{
	return (false == Condition.least.has_value() || Value >= *Condition.least) && (false == Condition.most.has_value() || Value <= *Condition.most);
}

progress::progress(std::vector<bool> Once) : m_once{std::move(Once)}, m_kept(m_once.size(), false) {}

std::size_t progress::first_open(std::vector<bool> const &Met) const
{
	for (std::size_t index{0}; index < m_once.size(); ++index)
	{
		if (false == m_kept[index] && (index >= Met.size() || false == Met[index]))
			return index;
	}
	return m_once.size();
}

void progress::update(std::vector<bool> const &Met, double const Deltatime)
{
	if (finished())
		return;
	auto const moved_to = [&](std::size_t const Index) {
		m_current = Index;
		m_settle = 0.0;
		for (std::size_t index{0}; index < Index; ++index)
			m_kept[index] = m_kept[index] || m_once[index];
	};
	if (false == m_started)
	{
		m_started = true;
		moved_to(first_open(Met));
		return;
	}
	if (ticked())
	{
		m_tick -= Deltatime;
		// the step may have come undone meanwhile: the lesson stays at it then
		if (false == ticked())
			moved_to(first_open(Met));
		return;
	}
	auto const target{first_open(Met)};
	if (target == m_current)
	{
		m_settle = 0.0;
		return;
	}
	m_settle += Deltatime;
	if (target < m_current && m_settle >= undoneTime)
	{
		moved_to(target);
	}
	else if (target > m_current && m_settle >= settleTime)
	{
		m_settle = 0.0;
		m_tick = tickTime;
	}
}

pointer place(glm::vec3 const &Point, float const Fov, glm::vec2 const &Screen, float const Margin)
{
	auto constexpr nearest{0.05f};
	auto const half{Screen * 0.5f};
	auto const focal{half.y / std::tan(Fov * 0.5f)}; // pixels to a unit of the tangent
	auto const inner{glm::max(half - glm::vec2{Margin}, glm::vec2{1.f})};
	auto const depth{-Point.z};

	pointer result;
	glm::vec2 offset;
	if (depth > nearest)
	{
		offset = glm::vec2{Point.x, -Point.y} * (focal / depth);
		if (std::abs(offset.x) <= inner.x && std::abs(offset.y) <= inner.y)
		{
			result.visible = true;
			result.position = half + offset;
			return result;
		}
	}
	else
	{
		// behind the back: the head is turned to the side the element is nearer from
		auto const length{std::max(glm::length(Point), nearest)};
		offset = glm::vec2{Point.x < 0.f ? -inner.x : inner.x, -Point.y / length * inner.y};
	}
	auto const length{glm::length(offset)};
	result.direction = length > 0.f ? offset / length : glm::vec2{1.f, 0.f};
	auto const reach{std::min(inner.x / std::max(std::abs(result.direction.x), 1e-4f), inner.y / std::max(std::abs(result.direction.y), 1e-4f))};
	result.position = half + result.direction * reach;
	return result;
}

glm::vec3 vehicle_way(glm::vec3 const &Way, int const Cab)
{
	// the x axis of a vehicle goes to its left, the z axis to its front
	auto const forward{Cab < 0 ? -1.f : 1.f};
	return {-forward * Way.x, Way.y, forward * Way.z};
}

glm::vec2 view_angles(glm::vec3 const &Direction, int const Cab)
{
	auto const length{glm::length(Direction)};
	if (length <= 0.f)
		return glm::vec2{0.f};
	auto const forward{Cab < 0 ? -1.f : 1.f};
	return {std::asin(std::clamp(Direction.y / length, -1.f, 1.f)), std::atan2(forward * Direction.x, forward * Direction.z)};
}

glide::change glide::update(double const Deltatime)
{
	auto const share = [](double const Time) { return static_cast<float>(glm::smoothstep(0.0, duration, Time)); };
	auto const before{share(m_time)};
	m_time = std::min(m_time + std::max(Deltatime, 0.0), duration);
	auto const part{share(m_time) - before};
	return {m_way * part, m_turn * part};
}

} // namespace driving_lesson
