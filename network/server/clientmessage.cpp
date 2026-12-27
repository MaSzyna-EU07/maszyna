/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/clientmessage.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "network/mp_json.h"
#include "network/server/credentials.h"
#include "network/server/serverlimits.h"

namespace network::mp_server
{

namespace
{

using Json = nlohmann::json;

bool readLogin(Json const &json, ClientMessage &message)
{
	wire::ReadInt(json, "protocol", message.protocol);
	wire::ReadString(json, "token", message.token, 128);
	return wire::ReadString(json, "login", message.login, 128) && (wire::ReadString(json, "password", message.password, longestPassword) || false == message.token.empty());
}

bool readAuth(Json const &json, ClientMessage &message)
{
	// a client of before the versions gave none: it's told so rather than that its message is wrong
	wire::ReadInt(json, "protocol", message.protocol);
	wire::ReadString(json, "epoch", message.epoch, 64);
	wire::ReadWhole(json, "last_seq", message.lastSeq);
	return wire::ReadString(json, "scenery", message.scenery, 1024) && readLogin(json, message);
}

bool readSetup(Json const &json, ClientMessage &message)
{
	return wire::ReadString(json, "code", message.setupCode, 64) && readLogin(json, message);
}

bool readConsist(Json const &json, ClientMessage &message)
{
	auto const vehicles{json.find("vehicles")};
	if (vehicles == json.end() || false == vehicles->is_array())
	{
		return false;
	}
	message.consist = wire::ReadConsist(*vehicles, &message.refusedVehicles);
	return true;
}

bool readState(Json const &json, ClientMessage &message)
{
	auto const vehicles{json.find("vehicles")};
	if (vehicles == json.end() || false == vehicles->is_array())
	{
		return false;
	}
	wire::ReadClampedDouble(json, "t", message.time, 0.0, 1e15);
	message.states = wire::ReadStates(*vehicles);
	return true;
}

bool readChat(Json const &json, ClientMessage &message)
{
	wire::ReadText(json, "text", message.text);
	return false == message.text.empty();
}

std::optional<TrackSegment> readSegment(Json const &json)
{
	TrackSegment segment{};
	if (false == json.is_array() || json.size() != segment.size())
	{
		return std::nullopt;
	}
	for (std::size_t i = 0; i < segment.size(); ++i)
	{
		double const value{json[i].is_number() ? json[i].get<double>() : HUGE_VAL};
		if (false == (std::abs(value) <= limits::coordinate))
		{
			return std::nullopt;
		}
		segment[i] = static_cast<float>(value);
	}
	return segment;
}

bool readTrackMap(Json const &json, ClientMessage &message)
{
	auto const segments{json.find("segments")};
	if (segments == json.end() || false == segments->is_array())
	{
		return false;
	}
	wire::ReadClampedInt(json, "total", message.chunks, 1, static_cast<int>(trackChunks));
	wire::ReadClampedInt(json, "chunk", message.chunk, 0, message.chunks - 1);
	for (std::size_t i = 0; i < std::min(segments->size(), segmentsPerChunk); ++i)
	{
		if (auto const segment{readSegment((*segments)[i])}; segment.has_value())
		{
			message.segments.push_back(*segment);
		}
	}
	return true;
}

bool readDispatcherEvent(Json const &json, ClientMessage &message)
{
	return wire::ReadName(json, "event", message.name) && IsDispatcherEventName(message.name);
}

bool readDispatcherLight(Json const &json, ClientMessage &message)
{
	return wire::ReadName(json, "model", message.name) && false == message.name.empty() && wire::ReadInt(json, "index", message.index) && message.index >= 0 &&
	       message.index < dispatcherLightCount && wire::ReadClampedFloat(json, "level", message.level, 0.0, 10.0);
}

bool readRadioStop(Json const &json, ClientMessage &message)
{
	wire::ReadClampedInt(json, "channel", message.channel, 0, 99);
	return wire::ReadPosition(json, message.position);
}

bool readRadioCall(Json const &json, ClientMessage &message)
{
	return wire::ReadInt(json, "call", message.call) && (message.call == 1 || message.call == 3) && readRadioStop(json, message);
}

bool readRadioMessage(Json const &json, ClientMessage &message)
{
	return wire::ReadString(json, "sound", message.sound, 256) && is_safe_relative_path(message.sound) && readRadioStop(json, message);
}

bool readPing(Json const &json, ClientMessage &message)
{
	wire::ReadClampedDouble(json, "t", message.time, 0.0, 1e15);
	return true;
}

bool readAdmin(Json const &json, ClientMessage &message)
{
	message.request = json;
	return true;
}

using Reader = bool (*)(Json const &, ClientMessage &);
constexpr std::array<std::pair<std::string_view, Reader>, 14> readers{{
    {"state", readState},
    {"consist", readConsist},
    {"ping", readPing},
    {"chat", readChat},
    {"dispatcher_event", readDispatcherEvent},
    {"dispatcher_light", readDispatcherLight},
    {"radio_call", readRadioCall},
    {"radio_stop", readRadioStop},
    {"radio_msg", readRadioMessage},
    {"track_map_chunk", readTrackMap},
    {"auth", readAuth},
    {"admin_auth", readLogin},
    {"admin_setup", readSetup},
    {"admin", readAdmin},
}};

} // namespace

std::optional<ClientMessage> ParseClientMessage(std::string_view const text)
{
	auto const json{wire::Parse(text)};
	ClientMessage message;
	if (false == json.has_value() || false == json->is_object() || false == wire::ReadString(*json, "type", message.type, 64))
	{
		return std::nullopt;
	}
	auto const reader{std::ranges::find(readers, std::string_view{message.type}, &std::pair<std::string_view, Reader>::first)};
	if (reader == readers.end() || false == reader->second(*json, message))
	{
		return std::nullopt;
	}
	return message;
}

std::string RoomName(std::string_view const scenery)
{
	auto const slash{scenery.find_last_of("/\\")};
	auto const name{LoginKey(slash == std::string_view::npos ? scenery : scenery.substr(slash + 1))};
	return is_safe_relative_path(name) ? name : std::string{};
}

} // namespace network::mp_server
