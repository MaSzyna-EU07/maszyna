/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the messages of the games, with only the fields each type has

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include "network/mp_json.h"
#include "network/mp_protocol.h"

namespace network::mp_server
{

using TrackSegment = std::array<float, 4>; // x and z of both ends

struct ClientMessage
{
	std::string type;
	// auth, admin_auth, admin_setup
	int protocol{0};
	std::string login;
	std::string password;
	std::string token;
	std::string setupCode;
	std::string scenery;
	std::string epoch;
	std::int64_t lastSeq{0};
	// consist, state
	double time{0.0};
	std::vector<RemoteVehicleDescription> consist;
	wire::ConsistRest consistRest;
	std::vector<RemoteVehicleState> states;
	// chat, dispatcher_event, dispatcher_light
	std::string text;
	std::string name;
	int index{0};
	float level{0.f};
	// track_map_chunk
	int chunk{0};
	int chunks{1};
	std::vector<TrackSegment> segments;
	// radio_call, radio_stop, radio_msg
	int call{3};
	int channel{1};
	std::string sound;
	glm::dvec3 position{0.0};
	// admin
	nlohmann::json request;
};

// nothing for a message which isn't one of these or has a wrong field
std::optional<ClientMessage> ParseClientMessage(std::string_view text);
// the name of the file of a scenery, by which the players meet; empty when it isn't one
std::string RoomName(std::string_view scenery);

} // namespace network::mp_server
