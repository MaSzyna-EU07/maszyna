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
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <map>
#include <mutex>
#include <string_view>
#include <thread>
#include <utility>

namespace editor_places
{

namespace
{

// the box of Poland the degrees of a place must lie in, with a margin
double constexpr kLatitudeLow{48.9};
double constexpr kLatitudeHigh{55.0};
double constexpr kLongitudeLow{14.0};
double constexpr kLongitudeHigh{24.2};

// the kinds of result which are areas of the administration, not settlements
std::array<std::string_view, 5> const kAreas{"state", "region", "province", "county", "municipality"};

// the requests of the whole program at least this far apart: a little over the second the usage policy of Nominatim allows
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

// the address of the search: the one the game data names, else Nominatim of OpenStreetMap
std::string const &server()
{
	static std::string const address{[] {
		std::ifstream input{std::string{server_file}};
		std::string line;
		while (std::getline(input, line))
		{
			auto const text{trimmed(line)};
			if (text.empty() || text.front() == '#')
				continue;
			if (text.starts_with("https://"))
				return text;
			WriteLog(std::format("Editor: {} doesn't name an https address, {} is asked", server_file, default_server));
			break;
		}
		return std::string{default_server};
	}()};
	return address;
}

// a number of the answer, which Nominatim gives as text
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

// the county and the province of the address of a result
std::string where_of(nlohmann::json const &Result)
{
	auto const address{Result.find("address")};
	if (address == Result.end() || false == address->is_object())
		return {};
	std::string result;
	for (auto const *key : {"county", "state"})
	{
		auto const part{text_of(*address, key)};
		if (part.empty())
			continue;
		if (false == result.empty())
			result += ", ";
		result += part;
	}
	return result;
}

// the place of a result of the answer, none if it isn't one
std::optional<place> place_of(nlohmann::json const &Result)
{
	if (false == Result.is_object())
		return std::nullopt;
	place result;
	result.name = text_of(Result, "name");
	if (result.name.empty())
	{
		auto const shown{text_of(Result, "display_name")};
		result.name = shown.substr(0, shown.find(','));
	}
	auto const latitude{number_at(Result, "lat")};
	auto const longitude{number_at(Result, "lon")};
	if (result.name.empty() || false == latitude.has_value() || false == longitude.has_value())
		return std::nullopt;
	result.latitude = *latitude;
	result.longitude = *longitude;
	result.where = where_of(Result);
	auto const kind{text_of(Result, "addresstype")};
	// a settlement is asked for, but a county or a province comes with it: not a place to put a scenery on
	if (std::ranges::find(kAreas, kind) != kAreas.end())
		return std::nullopt;
	result.town = kind == "city" || kind == "town";
	if (false == degrees(result).has_value())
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
std::optional<std::vector<place>> fetch(std::string const Query, std::shared_ptr<std::atomic<bool>> const Stop)
{
	if (false == wait_turn(*Stop))
		return std::nullopt;
	editor_http::client client;
	std::vector<std::uint8_t> body;
	std::string error;
	if (false == client.get(search_url(server(), Query), body, error, [&Stop]() { return Stop->load(); }))
	{
		WriteLog(std::format("Editor: the towns and villages couldn't be searched for: {}", error));
		return std::nullopt;
	}
	auto found{read_answer(std::string{body.begin(), body.end()})};
	auto &state{shared()};
	std::scoped_lock const lock{state.mutex};
	state.kept.insert_or_assign(Query, found);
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
	result += "?format=jsonv2&addressdetails=1&countrycodes=pl&accept-language=pl&featureType=settlement&limit=20&q=";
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

std::vector<place> read_answer(std::string_view const Answer)
{
	std::vector<place> result;
	// = and not braces: a json in braces is an array holding it on GCC (the initializer list constructor), not a copy
	auto const answer = nlohmann::json::parse(Answer.begin(), Answer.end(), nullptr, false);
	if (false == answer.is_array())
		return result;
	for (auto const &entry : answer)
	{
		if (auto found{place_of(entry)})
			result.push_back(std::move(*found));
	}
	return result;
}

std::optional<glm::dvec2> degrees(place const &Place)
{
	if (false == std::isfinite(Place.latitude) || false == std::isfinite(Place.longitude))
		return std::nullopt;
	if (Place.latitude < kLatitudeLow || Place.latitude > kLatitudeHigh || Place.longitude < kLongitudeLow || Place.longitude > kLongitudeHigh)
		return std::nullopt;
	return glm::dvec2{Place.latitude, Place.longitude};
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
	m_answer = std::async(std::launch::async, fetch, m_query, m_stop);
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
