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
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <stdexcept>

#include <nlohmann/json.hpp>

namespace driving_lesson
{

namespace
{

// a mistake in the file, told to its author
class file_error : public std::invalid_argument
{
public:
	using std::invalid_argument::invalid_argument;
};

texts parse_texts(nlohmann::json const &Entry)
{
	if (false == Entry.is_object() || false == Entry.contains("text") || false == Entry["text"].is_object() || Entry["text"].empty())
		throw file_error("no text");
	texts result;
	for (auto const &[language, text] : Entry["text"].items())
		result.try_emplace(language, text.get<std::string>());
	return result;
}

std::optional<glm::vec3> parse_vector(nlohmann::json const &Entry, char const *Name)
{
	if (false == Entry.contains(Name))
		return std::nullopt;
	auto const values = Entry[Name].get<std::vector<float>>();
	if (values.size() != 3)
		throw file_error(std::format(R"("{}" needs three numbers)", Name));
	return glm::vec3{values[0], values[1], values[2]};
}

condition parse_condition(nlohmann::json const &Entry, char const *Name)
{
	condition result;
	result.hint = Entry.value("hint", std::string{});
	result.parameter = Entry.value("parameter", 0.f);
	result.measure = Entry.value("measure", std::string{});
	result.memcell = Entry.value("memcell", std::string{});
	result.place = parse_vector(Entry, "to");
	if (Entry.contains("min"))
		result.least = Entry["min"].get<float>();
	if (Entry.contains("max"))
		result.most = Entry["max"].get<float>();
	if (std::ranges::count(std::array{result.hint.empty(), result.measure.empty(), result.memcell.empty()}, false) != 1)
		throw file_error(std::format(R"("{}" needs either "hint", "measure" or "memcell")", Name));
	if (result.hint.empty() && false == result.least.has_value() && false == result.most.has_value())
		throw file_error(R"("measure" and "memcell" need "min" or "max")");
	if ((result.measure == distanceMeasure) != result.place.has_value())
		throw file_error(R"("distance" needs "to", and nothing else has it)");
	return result;
}

// one condition, or a list of them
conditions parse_conditions(nlohmann::json const &Entry, char const *Name)
{
	auto const found = Entry.value(Name, nlohmann::json::object()); // not braces: they would make a list of it with gcc
	if (false == found.is_array())
		return {parse_condition(found, Name)};
	if (found.empty())
		throw file_error(std::format(R"("{}" is empty)", Name));
	conditions result;
	for (auto const &entry : found)
		result.emplace_back(parse_condition(entry, Name));
	return result;
}

void parse_instruction(nlohmann::json const &Entry, instruction &Result)
{
	Result.texts = parse_texts(Entry);
	Result.command = Entry.value("command", std::string{});
	Result.control = Entry.value("control", std::string{});
	Result.parts = Entry.value("parts", std::vector<std::string>{});
	Result.cover = Entry.value("cover", std::string{});
}

step parse_step(nlohmann::json const &Entry)
{
	step result;
	parse_instruction(Entry, result);
	result.view = parse_vector(Entry, "view");
	result.once = Entry.value("once", false);
	result.guard = Entry.value("guard", false);
	result.done = parse_conditions(Entry, "done");
	for (auto const &entry : Entry.value("corrections", nlohmann::json::array()))
	{
		auto &correction{result.corrections.emplace_back()};
		parse_instruction(entry, correction);
		correction.when = parse_conditions(entry, "when");
	}
	return result;
}

mistake parse_mistake(nlohmann::json const &Entry)
{
	return {.texts = parse_texts(Entry), .when = parse_conditions(Entry, "when")};
}

// the entries of a list, Name and the number of the entry told with what is wrong in it
template <typename Parse_> auto parse_list(nlohmann::json const &List, std::string_view const Name, Parse_ const Parse)
{
	std::vector<decltype(Parse(List))> result;
	for (auto const &entry : List)
	{
		try
		{
			result.emplace_back(Parse(entry));
		}
		catch (file_error const &e)
		{
			throw file_error(std::format("{} {}: {}", Name, result.size() + 1, e.what()));
		}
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
		result.prepared = file.value("prepared", false);
		result.steps = parse_list(file["steps"], "step", parse_step);
		result.mistakes = parse_list(file.value("mistakes", nlohmann::json::array()), "mistake", parse_mistake);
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
	}
	catch (file_error const &e)
	{
		Error = e.what();
	}
	return std::nullopt;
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

std::string with_keys(std::string_view Text, function_ref<std::string(std::string_view)> const Key)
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

float distance_ahead(glm::dvec3 const &Head, glm::dvec3 const &Forward, glm::dvec3 const &Place)
{
	auto const way{glm::dvec2{Place.x, Place.z} - glm::dvec2{Head.x, Head.z}};
	auto const length{static_cast<float>(glm::length(way))};
	return glm::dot(way, glm::dvec2{Forward.x, Forward.z}) < 0.0 ? -length : length;
}

bool can_go_on(lesson const &Lesson)
{
	return false == Lesson.prepared && Lesson.mistakes.empty();
}

void train_head::update(int const Cab)
{
	if (m_cab == 0)
		m_cab = Cab;
}

bool train_head::is_rear(int const Cab, int const Active) const
{
	if (m_cab != 0)
		return m_cab < 0;
	return Cab < 0 || (Cab == 0 && Active < 0);
}

std::string_view train_head::way_back(int const Cab) const
{
	if (m_cab == 0 || Cab == m_cab)
		return {};
	return m_cab > 0 ? "cabchangeforward" : "cabchangebackward";
}

std::string number_of(std::vector<step> const &Steps, std::size_t const Index)
{
	if (Index >= Steps.size() || Steps[Index].guard)
		return {};
	auto const counted = [](step const &Step) { return false == Step.guard; };
	auto const own{Steps.begin() + static_cast<std::ptrdiff_t>(Index)};
	return std::format("{}/{}", std::count_if(Steps.begin(), own, counted) + 1, std::ranges::count_if(Steps, counted));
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
	if (finished() || failed())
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

void progress::check(bool const Mistaken, double const Deltatime)
{
	// the last step ticked is the end of the lesson, the tick is only seen for a while longer
	if (finished() || (ticked() && m_current + 1 >= m_once.size()))
		return;
	m_mistake = Mistaken ? m_mistake + Deltatime : 0.0;
	m_failed = m_failed || m_mistake >= settleTime;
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
