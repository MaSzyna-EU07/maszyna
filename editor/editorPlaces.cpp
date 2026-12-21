/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPlaces.hpp"

#include "editor/editorHttp.hpp"
#include "utilities/Logs.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <future>
#include <cmath>
#include <cstdint>
#include <format>
#include <functional>
#include <map>
#include <mutex>
#include <string_view>
#include <thread>
#include <utility>

namespace editor_places
{

namespace
{

// the box of Poland in PUWG 1992 a place must lie in, with a margin: the same as editor_geo::in_poland
double constexpr kEastLow{140000.0};
double constexpr kEastHigh{890000.0};
double constexpr kNorthLow{120000.0};
double constexpr kNorthHigh{800000.0};

// the requests of the whole program at least this far apart, so a service shared by everyone isn't flooded
std::chrono::milliseconds constexpr kSpacing{1100};

// what the searches of all the windows share: the answers kept for the session, and when the last request went
struct session
{
	std::mutex mutex;
	std::map<std::string, std::vector<place>, std::less<>> kept;
	std::chrono::steady_clock::time_point last{};
};

session &shared()
{
	static session value;
	return value;
}

bool is_space(char const Letter)
{
	return Letter == ' ' || Letter == '\t' || Letter == '\n' || Letter == '\r';
}

// a byte a query keeps as it is in an address; the others are written as %XX
bool unreserved(unsigned char const Byte)
{
	if ((Byte >= 'a' && Byte <= 'z') || (Byte >= 'A' && Byte <= 'Z') || (Byte >= '0' && Byte <= '9'))
		return true;
	return Byte == '-' || Byte == '.' || Byte == '_' || Byte == '~';
}

// a number of the answer, which the service gives as text
std::optional<double> number_of(nlohmann::json const &Value)
{
	if (Value.is_number())
		return Value.get<double>();
	if (false == Value.is_string())
		return std::nullopt;
	auto const &text{Value.get_ref<std::string const &>()};
	double result{0.0};
	auto const [end, error]{std::from_chars(text.data(), text.data() + text.size(), result)};
	if (error != std::errc{} || end != text.data() + text.size())
		return std::nullopt;
	return result;
}

std::string text_of(nlohmann::json const &Object, char const *Key)
{
	auto const found{Object.find(Key)};
	if (found == Object.end() || false == found->is_string())
		return {};
	return found->get<std::string>();
}

std::optional<double> number_at(nlohmann::json const &Object, char const *Key)
{
	auto const found{Object.find(Key)};
	if (found == Object.end())
		return std::nullopt;
	return number_of(*found);
}

// the name of a result: the town or village, and the street and the number when the query was an address
std::string name_of(nlohmann::json const &Result)
{
	auto result{text_of(Result, "city")};
	if (result.empty())
		return result;
	if (auto const street{text_of(Result, "street")}; false == street.empty())
	{
		result += ", " + street;
		if (auto const number{text_of(Result, "number")}; false == number.empty())
			result += " " + number;
	}
	return result;
}

// the commune, the county and the province of a result, a name given twice in a row (Krakow, Krakow) once
std::string where_of(nlohmann::json const &Result)
{
	std::string result;
	std::string last;
	for (auto const *key : {"commune", "county", "voivodeship"})
	{
		auto const part{text_of(Result, key)};
		if (part.empty() || part == last)
			continue;
		if (false == result.empty())
			result += ", ";
		result += part;
		last = part;
	}
	return result;
}

// the place of a result of the answer, none if it isn't one
std::optional<place> place_of(nlohmann::json const &Result)
{
	if (false == Result.is_object())
		return std::nullopt;
	place result;
	result.name = name_of(Result);
	// x is the east and y the north, as the service's own geometry_wkt POINT(x y) gives them
	auto const east{number_at(Result, "x")};
	auto const north{number_at(Result, "y")};
	if (result.name.empty() || false == east.has_value() || false == north.has_value())
		return std::nullopt;
	result.east = *east;
	result.north = *north;
	result.where = where_of(Result);
	if (false == position(result).has_value())
		return std::nullopt;
	return result;
}

// the number of a key of the results, which the service numbers "1", "2", ...; none for another key
std::optional<unsigned> number_of_key(std::string_view const Key)
{
	unsigned result{0};
	auto const [end, error]{std::from_chars(Key.data(), Key.data() + Key.size(), result)};
	if (Key.empty() || error != std::errc{} || end != Key.data() + Key.size())
		return std::nullopt;
	return result;
}

// waits until the request may go, at least kSpacing after the one before it, whichever window asked that; false when told to stop
bool wait_turn(std::atomic<bool> const &Stop)
{
	std::chrono::steady_clock::time_point turn;
	{
		auto &state{shared()};
		std::scoped_lock const lock{state.mutex};
		turn = std::max(std::chrono::steady_clock::now(), state.last + kSpacing);
		state.last = turn;
	}
	while (std::chrono::steady_clock::now() < turn)
	{
		if (Stop.load())
			return false;
		std::this_thread::sleep_for(std::chrono::milliseconds{50});
	}
	return false == Stop.load();
}

// the places of the query, asked of the server on the thread of the search; none when it wasn't answered
std::optional<std::vector<place>> fetch(std::string const &Query, std::shared_ptr<std::atomic<bool>> const &Stop)
{
	if (false == wait_turn(*Stop))
		return std::nullopt;
	editor_http::client client;
	std::vector<std::uint8_t> body;
	if (std::string error; false == client.get(search_url(server, Query), body, error, [&Stop]() { return Stop->load(); }))
	{
		WriteLog(std::format("Editor: the towns and villages couldn't be searched for: {}", error));
		return std::nullopt;
	}
	auto found{read_answer(std::string{body.begin(), body.end()})};
	if (false == found.has_value())
	{
		WriteLog("Editor: the towns and villages couldn't be searched for: the geocoding service of GUGiK gave no answer of its form");
		return std::nullopt;
	}
	auto &state{shared()};
	std::scoped_lock const lock{state.mutex};
	state.kept.insert_or_assign(Query, *found);
	return found;
}

} // namespace

std::string trimmed(std::string_view const Query)
{
	std::string result;
	for (auto const letter : Query)
	{
		if (false == is_space(letter))
		{
			result += letter;
			continue;
		}
		// one space for a run, none at the start
		if (false == result.empty() && result.back() != ' ')
			result += ' ';
	}
	if (false == result.empty() && result.back() == ' ')
		result.pop_back();
	return result;
}

std::string search_url(std::string_view const Server, std::string_view const Query)
{
	std::string result{Server};
	result += "?request=GetAddress&srid=2180&address=";
	for (auto const letter : trimmed(Query))
	{
		auto const byte{static_cast<unsigned char>(letter)};
		if (unreserved(byte))
			result += letter;
		else
			result += std::format("%{:02X}", static_cast<unsigned>(byte));
	}
	return result;
}

std::optional<std::vector<place>> read_answer(std::string_view const Answer)
{
	// = and not braces: a json in braces is an array holding it on GCC (the initializer list constructor), not a copy
	auto const answer = nlohmann::json::parse(Answer.begin(), Answer.end(), nullptr, false);
	if (false == answer.is_object())
		return std::nullopt;
	auto const results{answer.find("results")};
	if (results == answer.end())
		return std::nullopt;
	std::vector<place> result;
	// nothing found: the results are null
	if (results->is_null())
		return result;
	if (false == results->is_object())
		return std::nullopt;
	// the keys are numbers as text, which the json keeps in the order of text ("1", "10", "2"): put back in the server's order
	std::vector<std::pair<unsigned, place>> numbered;
	for (auto const &[key, entry] : results->items())
	{
		auto const number{number_of_key(key)};
		if (false == number.has_value())
			continue;
		if (auto found{place_of(entry)})
			numbered.emplace_back(*number, std::move(*found));
	}
	std::ranges::sort(numbered, {}, &std::pair<unsigned, place>::first);
	result.reserve(numbered.size());
	for (auto &[number, found] : numbered)
		result.push_back(std::move(found));
	return result;
}

std::optional<glm::dvec2> position(place const &Place)
{
	if (false == std::isfinite(Place.east) || false == std::isfinite(Place.north))
		return std::nullopt;
	if (Place.east < kEastLow || Place.east > kEastHigh || Place.north < kNorthLow || Place.north > kNorthHigh)
		return std::nullopt;
	return glm::dvec2{Place.east, Place.north};
}

search::~search()
{
	// the thread gives the request up; the future waits for it to end
	m_stop->store(true);
}

bool search::available()
{
	return editor_http::available();
}

void search::ask(std::string_view const Query)
{
	auto query{trimmed(Query)};
	if (query.empty() || busy())
		return;
	// asked and answered already: nothing new to show. one that wasn't answered may be asked again
	if (query == m_query && false == m_failed)
		return;
	m_query = std::move(query);
	m_found.clear();
	m_failed = false;
	{
		auto &state{shared()};
		std::scoped_lock const lock{state.mutex};
		if (auto const kept{state.kept.find(m_query)}; kept != state.kept.end())
		{
			m_found = kept->second;
			return;
		}
	}
	std::packaged_task<std::optional<std::vector<place>>()> request{[query = m_query, stop = m_stop]() { return fetch(query, stop); }};
	m_answer = request.get_future();
	m_worker = std::jthread{std::move(request)};
}

void search::update()
{
	if (false == busy() || m_answer.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
		return;
	auto answer{m_answer.get()};
	m_failed = false == answer.has_value();
	if (answer.has_value())
		m_found = std::move(*answer);
}

} // namespace editor_places
