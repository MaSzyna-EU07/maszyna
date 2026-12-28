/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_json.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "network/mp_limits.h"

namespace network::wire
{

namespace
{

// three numbers from -Largest to Largest: far larger ones overflow the sums made with them
bool readVec3(nlohmann::json const &obj, char const *key, glm::dvec3 &out, double const largest)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_array() || it->size() != 3) return false;
	glm::dvec3 v;
	for (size_t i = 0; i < 3; ++i)
	{
		if (!(*it)[i].is_number()) return false;
		double const c = (*it)[i].get<double>();
		if (!std::isfinite(c) || std::abs(c) > largest) return false;
		v[static_cast<glm::length_t>(i)] = c;
	}
	out = v;
	return true;
}

} // namespace

bool ReadString(nlohmann::json const &obj, char const *key, std::string &out, size_t const max_len)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_string()) return false;
	auto const &s = it->get_ref<std::string const &>();
	if (s.size() > max_len) return false;
	out = s;
	return true;
}

// a text for the player and the log
void ReadText(nlohmann::json const &obj, char const *key, std::string &out)
{
	if (ReadString(obj, key, out)) out = clean_text(out, limits::textBytes);
}

void ReadLogin(nlohmann::json const &obj, std::string &out)
{
	if (ReadString(obj, "login", out)) out = clean_login(out);
}

// a name of the scenery: taken as it is, or not at all when it holds what no name does
bool ReadName(nlohmann::json const &obj, char const *key, std::string &out)
{
	std::string name;
	if (!ReadString(obj, key, name, 256) || std::ranges::any_of(name, [](unsigned char const c) { return c < 0x20 || c == 0x7F; })) return false;
	out = std::move(name);
	return true;
}

// the id the server gives a player: letters, digits, '-' and '_'
bool ReadPlayerId(nlohmann::json const &obj, std::string &out)
{
	std::string id;
	if (!ReadString(obj, "playerId", id, 64) || id.empty()) return false;
	if (!std::ranges::all_of(id, [](unsigned char const c) { return IsAsciiAlnum(c) || c == '-' || c == '_'; })) return false;
	out = std::move(id);
	return true;
}

// a whole number that fits the signed 64 bits: get<int64_t>() makes a larger one negative
bool ReadWhole(nlohmann::json const &obj, char const *key, std::int64_t &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_number_integer()) return false;
	if (it->is_number_unsigned() && it->get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) return false;
	out = it->get<std::int64_t>();
	return true;
}

bool ReadBool(nlohmann::json const &obj, char const *key, bool &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_boolean()) return false;
	out = it->get<bool>();
	return true;
}

bool ReadInt(nlohmann::json const &obj, char const *key, int &out)
{
	std::int64_t val = 0;
	if (!ReadWhole(obj, key, val)) return false;
	if (val < -2000000000LL || val > 2000000000LL) return false;
	out = static_cast<int>(val);
	return true;
}

bool ReadDouble(nlohmann::json const &obj, char const *key, double &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_number()) return false;
	double const val = it->get<double>();
	if (!std::isfinite(val)) return false;
	out = val;
	return true;
}

// a number of the field clamped to Min..Max, as the server clamps it: no value out of range,
// nor a double too large for a float, reaches the vehicle
bool ReadClampedDouble(nlohmann::json const &obj, char const *key, double &out, double const min, double const max)
{
	double val = 0.0;
	if (!ReadDouble(obj, key, val)) return false;
	out = std::clamp(val, min, max);
	return true;
}

bool ReadClampedFloat(nlohmann::json const &obj, char const *key, float &out, double const min, double const max)
{
	double val = 0.0;
	if (!ReadClampedDouble(obj, key, val, min, max)) return false;
	out = static_cast<float>(val);
	return true;
}

bool ReadClampedInt(nlohmann::json const &obj, char const *key, int &out, int const min, int const max)
{
	double val = 0.0;
	if (!ReadClampedDouble(obj, key, val, min, max)) return false;
	out = static_cast<int>(std::trunc(val));
	return true;
}

// the number the server gave a dispatcher's message: a positive integer
void ReadSeq(nlohmann::json const &obj, std::int64_t &out)
{
	// a double, which is what many programs keep a number of JSON in, holds no larger one
	constexpr std::int64_t largest{std::int64_t{1} << 53};
	if (std::int64_t value{0}; ReadWhole(obj, "seq", value) && value > 0 && value <= largest)
	{
		out = value;
	}
}

bool ReadPosition(nlohmann::json const &obj, glm::dvec3 &out)
{
	return readVec3(obj, "pos", out, limits::coordinate);
}

namespace
{

// the direction of an axis, about one long
bool readAxis(nlohmann::json const &obj, char const *key, glm::dvec3 &out)
{
	return readVec3(obj, key, out, 2.0);
}

bool readAxle(nlohmann::json const &item, RemoteAxle &out)
{
	if (!item.is_object()) return false;
	if (!ReadName(item, "track", out.track)) return false;
	if (!ReadInt(item, "path", out.path) || std::abs(out.path) > 7) return false;
	if (!ReadDouble(item, "dist", out.distance) || out.distance < 0.0 || out.distance > 100000.0) return false;
	int direction = 0;
	if (!ReadInt(item, "dir", direction) || (direction != -1 && direction != 1)) return false;
	out.direction = direction;
	return true;
}

// both axles, or none when the field is missing or malformed
std::vector<RemoteAxle> readAxles(nlohmann::json const &obj)
{
	auto const it = obj.find("axles");
	if (it == obj.end() || !it->is_array() || it->size() != 2) return {};
	std::vector<RemoteAxle> axles(2);
	if (!readAxle((*it)[0], axles[0]) || !readAxle((*it)[1], axles[1])) return {};
	return axles;
}

// the switches of a vehicle, each a field of the message which is left out while it's off: most of a state is
constexpr std::array<std::pair<char const *, bool remote_vehicle_state::*>, 17> switches{{
    {"pant_front", &remote_vehicle_state::pant_front},
    {"pant_rear", &remote_vehicle_state::pant_rear},
    {"high_beam", &remote_vehicle_state::high_beam},
    {"dim_headlights", &remote_vehicle_state::dim_headlights},
    {"headlights_a_off", &remote_vehicle_state::headlights_a_off},
    {"headlights_b_off", &remote_vehicle_state::headlights_b_off},
    {"compartment_lights", &remote_vehicle_state::compartment_lights},
    {"door_left_opening", &remote_vehicle_state::door_left_opening},
    {"door_left_closing", &remote_vehicle_state::door_left_closing},
    {"door_right_opening", &remote_vehicle_state::door_right_opening},
    {"door_right_closing", &remote_vehicle_state::door_right_closing},
    {"door_locked", &remote_vehicle_state::door_locked},
    {"converter", &remote_vehicle_state::converter},
    {"compressor", &remote_vehicle_state::compressor},
    {"pant_comp", &remote_vehicle_state::pant_comp},
    {"br_vent", &remote_vehicle_state::br_vent},
    {"driver", &remote_vehicle_state::driver},
}};

template <typename Number> struct NumberField
{
	char const *key;
	Number remote_vehicle_state::*field;
	double smallest;
	double largest;
};
constexpr std::array<NumberField<int>, 4> wholeNumbers{{
    {"lights_front", &remote_vehicle_state::lights_front, 0.0, 65535.0},
    {"lights_rear", &remote_vehicle_state::lights_rear, 0.0, 65535.0},
    {"cab_active", &remote_vehicle_state::cab_active, -2.0, 2.0},
    {"horn", &remote_vehicle_state::horn, 0.0, 10.0},
}};
constexpr std::array<NumberField<float>, 3> numbers{{
    {"interior_light", &remote_vehicle_state::interior_light, 0.0, 10.0},
    {"door_left", &remote_vehicle_state::door_left, 0.0, 1000.0},
    {"door_right", &remote_vehicle_state::door_right, 0.0, 1000.0},
}};

// the digits nobody can see are left off: every state goes to all the others in the room, twenty times a second
double rounded(double const value, double const scale)
{
	return std::round(value * scale) / scale;
}

nlohmann::json vec3Json(glm::dvec3 const &v, double const scale)
{
	return {rounded(v.x, scale), rounded(v.y, scale), rounded(v.z, scale)};
}

constexpr double millimetres{1e3};
constexpr double axisScale{1e6};

std::optional<remote_vehicle_state> readState(nlohmann::json const &item)
{
	remote_vehicle_state state;
	if (false == item.is_object() || false == ReadPosition(item, state.pos) || false == readAxis(item, "front", state.front) || false == readAxis(item, "up", state.up) ||
	    false == readAxis(item, "left", state.left) || false == orthonormalize_basis(state.front, state.up, state.left))
	{
		return std::nullopt;
	}
	ReadName(item, "name", state.name);
	ReadName(item, "track", state.track);
	state.axles = readAxles(item);
	ReadClampedDouble(item, "vel", state.vel, -limits::speed, limits::speed);
	for (auto const &[key, field] : switches)
	{
		ReadBool(item, key, state.*field);
	}
	for (auto const &number : wholeNumbers)
	{
		ReadClampedInt(item, number.key, state.*number.field, static_cast<int>(number.smallest), static_cast<int>(number.largest));
	}
	for (auto const &number : numbers)
	{
		ReadClampedFloat(item, number.key, state.*number.field, number.smallest, number.largest);
	}
	return state;
}

nlohmann::json stateJson(remote_vehicle_state const &state)
{
	nlohmann::json entry{
	    {"name", state.name},
	    {"pos", vec3Json(state.pos, millimetres)},
	    {"front", vec3Json(state.front, axisScale)},
	    {"up", vec3Json(state.up, axisScale)},
	    {"left", vec3Json(state.left, axisScale)},
	    {"vel", rounded(state.vel, millimetres)}};
	if (false == state.track.empty())
	{
		entry["track"] = state.track;
	}
	for (auto const &[key, field] : switches)
	{
		if (state.*field)
		{
			entry[key] = true;
		}
	}
	for (auto const &number : wholeNumbers)
	{
		if (state.*number.field != 0)
		{
			entry[number.key] = state.*number.field;
		}
	}
	for (auto const &number : numbers)
	{
		if (double const value{rounded(state.*number.field, millimetres)}; value != 0.0)
		{
			entry[number.key] = value;
		}
	}
	if (state.axles.empty())
	{
		return entry;
	}
	auto axles = nlohmann::json::array();
	for (auto const &axle : state.axles)
	{
		axles.push_back({{"track", axle.track}, {"path", axle.path}, {"dist", rounded(axle.distance, millimetres)}, {"dir", axle.direction < 0.0 ? -1 : 1}});
	}
	entry["axles"] = std::move(axles);
	return entry;
}

std::optional<remote_vehicle_desc> readVehicle(nlohmann::json const &item)
{
	if (false == item.is_object())
	{
		return std::nullopt;
	}
	remote_vehicle_desc vehicle;
	ReadName(item, "name", vehicle.name);
	ReadString(item, "basedir", vehicle.basedir, 256);
	ReadString(item, "skin", vehicle.skin, 256);
	ReadString(item, "typename", vehicle.type_name, 256);
	ReadBool(item, "reversed", vehicle.reversed);
	ReadClampedDouble(item, "length", vehicle.length, 0.0, 200.0);
	if (false == vehicle.skin.empty() && false == is_safe_relative_path(vehicle.skin))
	{
		vehicle.skin.clear();
	}
	return vehicle;
}

} // namespace

std::vector<remote_vehicle_desc> ReadConsist(nlohmann::json const &vehicles, ConsistRest *const rest)
{
	std::vector<remote_vehicle_desc> consist;
	if (false == vehicles.is_array())
	{
		return consist;
	}
	for (std::size_t i = 0; i < std::min(vehicles.size(), limits::vehiclesPerConsist); ++i)
	{
		auto vehicle{readVehicle(vehicles[i])};
		if (false == vehicle.has_value())
		{
			continue;
		}
		// its files are named by the paths, and the state of one is found by its name
		auto const sameName{[&vehicle](remote_vehicle_desc const &other) { return other.name == vehicle->name; }};
		bool const refused{vehicle->name.empty() || std::ranges::any_of(consist, sameName) || false == is_safe_relative_path(vehicle->basedir) || false == is_safe_relative_path(vehicle->type_name)};
		if (rest != nullptr && (false == refused || rest->refused.size() < limits::refusedInTrain))
		{
			rest->train.push_back(*vehicle);
		}
		if (refused)
		{
			if (rest != nullptr)
			{
				rest->refused.push_back(clean_text(vehicle->name.empty() ? vehicle->type_name : vehicle->name, limits::nameBytes));
			}
			continue;
		}
		consist.push_back(std::move(*vehicle));
	}
	return consist;
}

std::vector<remote_vehicle_state> ReadStates(nlohmann::json const &vehicles)
{
	std::vector<remote_vehicle_state> states;
	if (false == vehicles.is_array())
	{
		return states;
	}
	for (std::size_t i = 0; i < std::min(vehicles.size(), limits::vehiclesPerConsist); ++i)
	{
		if (auto state{readState(vehicles[i])}; state.has_value() && std::ranges::find(states, state->name, &remote_vehicle_state::name) == states.end())
		{
			states.push_back(std::move(*state));
		}
	}
	return states;
}

nlohmann::json ConsistJson(std::span<remote_vehicle_desc const> const consist)
{
	auto vehicles = nlohmann::json::array();
	for (auto const &vehicle : consist)
	{
		vehicles.push_back({{"name", vehicle.name},
		                    {"basedir", vehicle.basedir},
		                    {"skin", vehicle.skin},
		                    {"typename", vehicle.type_name},
		                    {"reversed", vehicle.reversed},
		                    {"length", vehicle.length}});
	}
	return vehicles;
}

nlohmann::json StatesJson(std::span<remote_vehicle_state const> const states)
{
	auto vehicles = nlohmann::json::array();
	for (auto const &state : states)
	{
		vehicles.push_back(stateJson(state));
	}
	return vehicles;
}

std::string Dump(nlohmann::json const &message)
{
	return message.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

std::optional<nlohmann::json> Parse(std::string_view const text)
{
	try
	{
		std::size_t values{0};
		return nlohmann::json::parse(text, [&values](int const depth, nlohmann::json::parse_event_t const, nlohmann::json const &) {
			++values;
			if (depth > limits::jsonDepth || values > limits::jsonValues)
			{
				throw std::length_error("a message too deep or too long"); // NOSONAR: caught below, the only way to stop the parser
			}
			return true;
		});
	}
	catch (std::exception const &)
	{
		return std::nullopt;
	}
}

} // namespace network::wire
