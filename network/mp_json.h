/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the parts of the messages of a session, read with their limits and written: the client and the server use the same ones, so that
// neither sends what the other one refuses

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include "network/mp_protocol.h"

namespace network::wire
{

// the message, of a limited depth and number of values: 4 MiB of brackets would take hundreds of MiB. nothing when it isn't JSON
std::optional<nlohmann::json> Parse(std::string_view text);
std::string Dump(nlohmann::json const &message);

// each reads a field into out and returns true, or leaves out as it is when the field is missing or isn't of its kind
bool ReadString(nlohmann::json const &obj, char const *key, std::string &out, std::size_t maxBytes = 4096);
void ReadText(nlohmann::json const &obj, char const *key, std::string &out);
void ReadLogin(nlohmann::json const &obj, std::string &out);
bool ReadName(nlohmann::json const &obj, char const *key, std::string &out);
bool ReadPlayerId(nlohmann::json const &obj, std::string &out);
bool ReadWhole(nlohmann::json const &obj, char const *key, std::int64_t &out);
bool ReadBool(nlohmann::json const &obj, char const *key, bool &out);
bool ReadInt(nlohmann::json const &obj, char const *key, int &out);
bool ReadDouble(nlohmann::json const &obj, char const *key, double &out);
bool ReadClampedDouble(nlohmann::json const &obj, char const *key, double &out, double min, double max);
bool ReadClampedFloat(nlohmann::json const &obj, char const *key, float &out, double min, double max);
bool ReadClampedInt(nlohmann::json const &obj, char const *key, int &out, int min, int max);
void ReadSeq(nlohmann::json const &obj, std::int64_t &out);
bool ReadPosition(nlohmann::json const &obj, glm::dvec3 &out);

// what came beside the vehicles of a consist which can be shown
struct ConsistRest
{
	std::vector<std::string> refused; // the names of those left out: without a name of their own in the consist, or with a path the games don't take
	// all of them in their order, those left out too. of these only the first few: nothing here tells whether they are there
	std::vector<RemoteVehicleDescription> train;
};
// the vehicles which can be shown
std::vector<RemoteVehicleDescription> ReadConsist(nlohmann::json const &vehicles, ConsistRest *rest = nullptr);
// at most one of each vehicle
std::vector<RemoteVehicleState> ReadStates(nlohmann::json const &vehicles);
nlohmann::json ConsistJson(std::span<RemoteVehicleDescription const> consist);
nlohmann::json StatesJson(std::span<RemoteVehicleState const> states);

} // namespace network::wire
