/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_protocol.h"
#include "network/mp_json.h"
#include "network/mp_limits.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <string_view>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#endif

namespace network
{

bool IsAsciiAlnum(unsigned char const c) noexcept
{
	return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

namespace
{

bool is_valid_utf8(std::string_view s) noexcept
{
	size_t i = 0;
	while (i < s.size())
	{
		auto const c = static_cast<unsigned char>(s[i]);
		size_t extra = 0;
		uint32_t cp = 0;
		if (c <= 0x7F)
		{
			++i;
			continue;
		}
		if ((c & 0xE0) == 0xC0)
		{
			extra = 1;
			cp = c & 0x1F;
			if (cp < 2) return false;
		}
		else if ((c & 0xF0) == 0xE0)
		{
			extra = 2;
			cp = c & 0x0F;
		}
		else if ((c & 0xF8) == 0xF0)
		{
			extra = 3;
			cp = c & 0x07;
		}
		else
		{
			return false;
		}
		if (i + extra >= s.size()) return false;
		for (size_t k = 1; k <= extra; ++k)
		{
			auto const cont = static_cast<unsigned char>(s[i + k]);
			if ((cont & 0xC0) != 0x80) return false;
			cp = (cp << 6) | (cont & 0x3F);
		}
		if ((extra == 2 && cp < 0x800) || (extra == 3 && (cp < 0x10000 || cp > 0x10FFFF)))
		{
			return false;
		}
		if (cp >= 0xD800 && cp <= 0xDFFF) return false;
		i += extra + 1;
	}
	return true;
}

std::string sanitize_invalid_utf8(std::string_view s)
{
	std::string out;
	out.reserve(s.size());
	size_t i = 0;
	while (i < s.size())
	{
		auto const c = static_cast<unsigned char>(s[i]);
		if (c <= 0x7F)
		{
			out.push_back(static_cast<char>(c));
			++i;
			continue;
		}
		size_t extra = 0;
		if ((c & 0xE0) == 0xC0 && (c & 0x1F) >= 2) extra = 1;
		else if ((c & 0xF0) == 0xE0) extra = 2;
		else if ((c & 0xF8) == 0xF0) extra = 3;

		bool const ok{extra > 0 && i + extra < s.size() && std::ranges::all_of(s.substr(i + 1, extra), [](char const next) { return (static_cast<unsigned char>(next) & 0xC0) == 0x80; })};
		if (ok)
		{
			out.append(s.substr(i, extra + 1));
			i += extra + 1;
		}
		else
		{
			out.append("\xEF\xBF\xBD");
			++i;
		}
	}
	return out;
}

// the character starting at the place in valid UTF-8, the place then after it
uint32_t next_character(std::string_view const s, size_t &at) noexcept
{
	auto const byte = [s](size_t const i) { return i < s.size() ? static_cast<uint32_t>(static_cast<unsigned char>(s[i])) : 0u; };
	uint32_t const c = byte(at);
	size_t extra = 0;
	uint32_t cp = c;
	if (c >= 0xF0)
	{
		extra = 3;
		cp = c & 0x07;
	}
	else if (c >= 0xE0)
	{
		extra = 2;
		cp = c & 0x0F;
	}
	else if (c >= 0xC0)
	{
		extra = 1;
		cp = c & 0x1F;
	}
	for (size_t k = 1; k <= extra; ++k)
	{
		cp = (cp << 6) | (byte(at + k) & 0x3F);
	}
	at = std::min(at + extra + 1, s.size());
	return cp;
}

bool in_range(uint32_t const cp, uint32_t const first, uint32_t const last) noexcept
{
	return cp >= first && cp <= last;
}

// drawn as an empty place, the ends of a line among them
bool is_blank(uint32_t const cp) noexcept
{
	return cp == ' ' || in_range(cp, 0x09, 0x0D) || cp == 0x85 || cp == 0xA0 || cp == 0x1680 || in_range(cp, 0x2000, 0x200A) || in_range(cp, 0x2028, 0x2029) || cp == 0x202F ||
	       cp == 0x205F || cp == 0x2800 || cp == 0x3000 || cp == 0x3164;
}

// a control character, one that turns the direction of the text, or one not drawn at all
bool is_unseen(uint32_t const cp) noexcept
{
	return cp < 0x20 || in_range(cp, 0x7F, 0x9F) || cp == 0xAD || cp == 0x034F || cp == 0x061C || in_range(cp, 0x115F, 0x1160) || in_range(cp, 0x180B, 0x180F) ||
	       in_range(cp, 0x200B, 0x200F) || in_range(cp, 0x202A, 0x202E) || in_range(cp, 0x2060, 0x206F) || in_range(cp, 0xFE00, 0xFE0F) || cp == 0xFEFF || cp == 0xFFA0 ||
	       in_range(cp, 0xFFF9, 0xFFFB) || cp >= 0xE0000;
}

// a character of a path. the names of the game data have no others, and those left out mean something to a file system or to the
// parser of the data files, which is given the names in a line of text: a space or a comma there starts another word, an include
// of any file among them
bool is_path_character(unsigned char const c) noexcept
{
	return IsAsciiAlnum(c) || std::string_view{"_-+.!'&#[]=@~/\\"}.find(static_cast<char>(c)) != std::string_view::npos;
}

// a name Windows opens as a device whatever folder it is in: CON, PRN, AUX, NUL, COM0-9, LPT0-9, with an extension or without
bool is_device_name(std::string_view segment)
{
	std::string_view const stem = segment.substr(0, segment.find('.'));
	std::string upper;
	for (char const c : stem)
	{
		upper.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
	}
	// CONIN$ and CONOUT$ have a character no path has here
	if (upper == "CON" || upper == "PRN" || upper == "AUX" || upper == "NUL")
	{
		return true;
	}
	return upper.size() == 4 && (upper.starts_with("COM") || upper.starts_with("LPT")) && upper[3] >= '0' && upper[3] <= '9';
}

} // namespace

bool IsPassingRefusal(std::string_view const code)
{
	static constexpr std::array<std::string_view, 8> passing{"room_full",       "server_full",     "too_many_rooms",   "too_many_attempts",
	                                                          "account_locked",  "account_blocked", "auth_in_progress", "server_busy"};
	return std::ranges::find(passing, code) != passing.end();
}

std::string ensure_utf8(std::string_view input)
{
	if (input.empty() || is_valid_utf8(input))
	{
		return std::string(input);
	}
#ifdef _WIN32
	int const wlen = MultiByteToWideChar(CP_ACP, 0, input.data(), static_cast<int>(input.size()), nullptr, 0);
	if (wlen > 0)
	{
		std::wstring wide(static_cast<size_t>(wlen), L'\0');
		MultiByteToWideChar(CP_ACP, 0, input.data(), static_cast<int>(input.size()), wide.data(), wlen);
		int const u8len = WideCharToMultiByte(CP_UTF8, 0, wide.data(), wlen, nullptr, 0, nullptr, nullptr);
		if (u8len > 0)
		{
			std::string utf8(static_cast<size_t>(u8len), '\0');
			WideCharToMultiByte(CP_UTF8, 0, wide.data(), wlen, utf8.data(), u8len, nullptr, nullptr);
			return utf8;
		}
	}
#endif
	return sanitize_invalid_utf8(input);
}

std::string clean_text(std::string_view const text, size_t const max_bytes)
{
	std::string const valid = ensure_utf8(text);
	std::string out;
	out.reserve(std::min(valid.size(), max_bytes));
	bool blank = false;
	for (size_t at = 0; at < valid.size();)
	{
		size_t const start = at;
		uint32_t const cp = next_character(valid, at);
		if (is_blank(cp))
		{
			blank = !out.empty();
			continue;
		}
		if (is_unseen(cp))
		{
			continue;
		}
		if (out.size() + (blank ? 1 : 0) + (at - start) > max_bytes)
		{
			break;
		}
		if (blank)
		{
			out.push_back(' ');
			blank = false;
		}
		out.append(valid, start, at - start);
	}
	return out;
}

std::string clean_login(std::string_view const login)
{
	std::string out = clean_text(login, limits::loginBytes);
	std::ranges::replace(out, '[', '(');
	std::ranges::replace(out, ']', ')');
	return out;
}

bool is_loopback_host(std::string_view const host)
{
	return host == "127.0.0.1" || host == "localhost" || host == "::1";
}

std::optional<ServerAddress> parse_server_address(std::string_view text)
{
	ServerAddress address;
	if (text.starts_with("wss://"))
	{
		address.scheme = ServerScheme::wss;
		text.remove_prefix(6);
	}
	else if (text.starts_with("ws://")) // NOSONAR(cpp:S5332) only read here, the player has to agree to it for another machine
	{
		address.scheme = ServerScheme::ws;
		text.remove_prefix(5);
	}
	text = text.substr(0, text.find('/'));
	std::string_view port;
	if (text.starts_with('['))
	{
		// an IPv6 address: [::1]:42400
		auto const end = text.find(']');
		if (end == std::string_view::npos) return std::nullopt;
		port = text.substr(end + 1);
		text = text.substr(1, end - 1);
		if (!port.empty() && !port.starts_with(':')) return std::nullopt;
	}
	else if (auto const colon = text.find(':'); colon != std::string_view::npos && colon == text.rfind(':'))
	{
		port = text.substr(colon);
		text = text.substr(0, colon);
	}
	if (!port.empty())
	{
		port.remove_prefix(1);
		int value = 0;
		auto const [end, error] = std::from_chars(port.data(), port.data() + port.size(), value);
		if (error != std::errc{} || end != port.data() + port.size() || value < 1 || value > 65535) return std::nullopt;
		address.port = static_cast<uint16_t>(value);
	}
	// the name goes into the header of the request as it is
	if (text.empty() || !std::ranges::all_of(text, [](unsigned char const c) { return c > 0x20 && c != 0x7F && c != '@'; })) return std::nullopt;
	address.host = text;
	return address;
}

bool IsEncrypted(ServerAddress const &address)
{
	using enum ServerScheme;
	return address.scheme == wss || (address.scheme == none && false == is_loopback_host(address.host));
}

bool is_safe_relative_path(std::string_view path)
{
	if (path.empty() || path.size() > 256)
	{
		return false;
	}
	if (path.front() == '/' || path.front() == '\\')
	{
		return false;
	}
	if (!std::ranges::all_of(path, [](unsigned char const c) { return is_path_character(c); }))
	{
		return false;
	}
	size_t start = 0;
	while (start <= path.size())
	{
		size_t const slash = path.find_first_of("/\\", start);
		std::string_view const seg = (slash == std::string_view::npos) ? path.substr(start) : path.substr(start, slash - start);
		// "." and ".." end with a dot too, and Windows drops the dots at the end of a name
		if (seg.empty() || seg.ends_with('.') || is_device_name(seg))
		{
			return false;
		}
		if (slash == std::string_view::npos)
		{
			break;
		}
		start = slash + 1;
	}
	return true;
}

bool is_finite_vec3(glm::dvec3 const &v) noexcept
{
	return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool orthonormalize_basis(glm::dvec3 &front, glm::dvec3 &up, glm::dvec3 &left) noexcept
{
	if (!is_finite_vec3(front) || !is_finite_vec3(up) || !is_finite_vec3(left))
	{
		return false;
	}
	double const f_len = glm::length(front);
	if (f_len <= 1e-6)
	{
		return false;
	}
	front /= f_len;

	glm::dvec3 up_orth = up - front * glm::dot(up, front);
	double u_len = glm::length(up_orth);
	if (u_len <= 1e-6)
	{
		glm::dvec3 const world_up = (std::abs(front.y) < 0.9) ? glm::dvec3(0.0, 1.0, 0.0) : glm::dvec3(1.0, 0.0, 0.0);
		up_orth = world_up - front * glm::dot(world_up, front);
		u_len = glm::length(up_orth);
		if (u_len <= 1e-6)
		{
			return false;
		}
	}
	up = up_orth / u_len;
	left = glm::cross(up, front);
	double const l_len = glm::length(left);
	if (l_len <= 1e-6)
	{
		return false;
	}
	left /= l_len;
	return true;
}

remote_vehicle_state DrawnState(remote_vehicle_state const &from, remote_vehicle_state const &to, StateClock const &clock)
{
	double const share = clock.Share();
	remote_vehicle_state drawn = to;
	drawn.front = glm::mix(from.front, to.front, share);
	drawn.up = glm::mix(from.up, to.up, share);
	drawn.left = glm::mix(from.left, to.left, share);
	drawn.pos = extrapolate_position(glm::mix(from.pos, to.pos, share), drawn.front, to.vel, clock.Beyond());
	if (false == orthonormalize_basis(drawn.front, drawn.up, drawn.left))
	{
		// halfway between two opposite directions there is none
		drawn.front = to.front;
		drawn.up = to.up;
		drawn.left = to.left;
	}
	return drawn;
}

glm::dvec3 extrapolate_position(glm::dvec3 const &pos, glm::dvec3 const &front, double signed_vel_kmh, double extrap_dt) noexcept
{
	if (!is_finite_vec3(pos) || !is_finite_vec3(front) || !std::isfinite(signed_vel_kmh) || !std::isfinite(extrap_dt))
	{
		return pos;
	}
	if (extrap_dt <= 0.0 || std::abs(signed_vel_kmh) <= 0.1)
	{
		return pos;
	}
	double const f_len = glm::length(front);
	if (f_len <= 1e-6)
	{
		return pos;
	}
	double const v_ms = signed_vel_kmh / 3.6;
	return pos + (front / f_len) * (v_ms * extrap_dt);
}

namespace
{

using Reader = bool (*)(nlohmann::json const &, mp_server_message &);

mp_player_snapshot readPlayer(nlohmann::json const &player)
{
	mp_player_snapshot snapshot;
	if (false == player.is_object() || false == wire::ReadPlayerId(player, snapshot.player_id))
	{
		return {};
	}
	wire::ReadLogin(player, snapshot.login);
	wire::ReadString(player, "role", snapshot.role, 32);
	if (auto const consist = player.find("consist"); consist != player.end())
	{
		snapshot.consist = wire::ReadConsist(*consist);
	}
	if (auto const state = player.find("state"); state != player.end())
	{
		snapshot.state = wire::ReadStates(*state);
	}
	return snapshot;
}

bool readAuthOk(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadInt(msg, "protocol", out.protocol);
	wire::ReadString(msg, "epoch", out.epoch, 64);
	wire::ReadString(msg, "token", out.token, 128);
	wire::ReadBool(msg, "muted", out.muted);
	wire::ReadString(msg, "role", out.role, 32);
	wire::ReadClampedInt(msg, "dispatcherCount", out.dispatcher_count, 0, static_cast<int>(limits::players));
	wire::ReadBool(msg, "needTrackMap", out.need_track_map);
	wire::ReadBool(msg, "playerCollisions", out.playerCollisions);
	wire::ReadPlayerId(msg, out.player_id);
	wire::ReadLogin(msg, out.login);
	wire::ReadText(msg, "scenery", out.scenery);
	auto const players = msg.find("players");
	if (players == msg.end() || false == players->is_array())
	{
		return true;
	}
	for (auto const &player : *players)
	{
		if (out.players.size() >= limits::players)
		{
			break;
		}
		if (auto snapshot{readPlayer(player)}; false == snapshot.player_id.empty())
		{
			out.players.push_back(std::move(snapshot));
		}
	}
	return true;
}

// a refusal of a login or of a message, or the end of the session
bool readReason(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadText(msg, "reason", out.reason);
	wire::ReadString(msg, "code", out.code, 64);
	wire::ReadClampedInt(msg, "retryAfter", out.retryAfter, 0, 3600);
	return true;
}

bool readRejected(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadText(msg, "what", out.what);
	wire::ReadText(msg, "name", out.event_name);
	wire::ReadText(msg, "reason", out.reason);
	return true;
}

bool readConsistRejected(nlohmann::json const &msg, mp_server_message &out)
{
	readReason(msg, out);
	auto const vehicles = msg.find("vehicles");
	if (vehicles == msg.end() || false == vehicles->is_array())
	{
		return true;
	}
	for (auto const &vehicle : *vehicles)
	{
		if (vehicle.is_string() && out.rejected_vehicles.size() < limits::vehiclesPerConsist)
		{
			out.rejected_vehicles.push_back(clean_text(vehicle.get_ref<std::string const &>(), limits::nameBytes));
		}
	}
	return true;
}

bool readPlayerJoined(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadLogin(msg, out.login);
	wire::ReadString(msg, "role", out.role, 32);
	return wire::ReadPlayerId(msg, out.player_id);
}

bool readPlayerLeft(nlohmann::json const &msg, mp_server_message &out)
{
	return wire::ReadPlayerId(msg, out.player_id);
}

bool readPlayerConsist(nlohmann::json const &msg, mp_server_message &out)
{
	auto const vehicles = msg.find("vehicles");
	if (false == wire::ReadPlayerId(msg, out.player_id) || vehicles == msg.end() || false == vehicles->is_array())
	{
		return false;
	}
	wire::ReadLogin(msg, out.login);
	out.consist = wire::ReadConsist(*vehicles);
	return true;
}

bool readPlayerState(nlohmann::json const &msg, mp_server_message &out)
{
	auto const vehicles = msg.find("vehicles");
	if (false == wire::ReadPlayerId(msg, out.player_id) || vehicles == msg.end() || false == vehicles->is_array())
	{
		return false;
	}
	out.states = wire::ReadStates(*vehicles);
	return true;
}

bool readChat(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadLogin(msg, out.login);
	wire::ReadString(msg, "role", out.role, 32);
	wire::ReadText(msg, "time", out.time);
	wire::ReadText(msg, "text", out.text);
	return false == out.text.empty();
}

bool readMuteStatus(nlohmann::json const &msg, mp_server_message &out)
{
	return wire::ReadBool(msg, "muted", out.muted);
}

bool readRoleStatus(nlohmann::json const &msg, mp_server_message &out)
{
	return wire::ReadString(msg, "role", out.role, 32);
}

bool readDispatcherPresence(nlohmann::json const &msg, mp_server_message &out)
{
	return wire::ReadClampedInt(msg, "count", out.dispatcher_count, 0, static_cast<int>(limits::players));
}

bool readAdminStop(nlohmann::json const &msg, mp_server_message &out)
{
	return wire::ReadBool(msg, "active", out.active);
}

bool readDispatcherEvent(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadSeq(msg, out.seq);
	return wire::ReadName(msg, "event", out.event_name) && IsDispatcherEventName(out.event_name);
}

bool readDispatcherLight(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadSeq(msg, out.seq);
	return wire::ReadName(msg, "model", out.model) && false == out.model.empty() && wire::ReadInt(msg, "index", out.index) && out.index >= 0 && out.index < dispatcherLightCount &&
	       wire::ReadClampedFloat(msg, "level", out.level, 0.0, 10.0);
}

bool readDispatcherAck(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadSeq(msg, out.seq);
	return out.seq > 0;
}

// where a radio message was sent from, by whom and on which channel
bool readRadio(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadInt(msg, "channel", out.channel);
	wire::ReadLogin(msg, out.login);
	return wire::ReadPosition(msg, out.pos);
}

bool readRadioCall(nlohmann::json const &msg, mp_server_message &out)
{
	wire::ReadInt(msg, "call", out.call);
	return (out.call == 1 || out.call == 3) && readRadio(msg, out);
}

bool readRadioMessage(nlohmann::json const &msg, mp_server_message &out)
{
	return wire::ReadString(msg, "sound", out.sound, 256) && is_safe_relative_path(out.sound) && readRadio(msg, out);
}

bool readNothing(nlohmann::json const &, mp_server_message &)
{
	return true;
}

constexpr std::array<std::pair<std::string_view, Reader>, 23> readers{{
    {"auth_ok", readAuthOk},
    {"auth_error", readReason},
    {"kicked", readReason},
    {"chat_error", readReason},
    {"rejected", readRejected},
    {"consist_rejected", readConsistRejected},
    {"player_joined", readPlayerJoined},
    {"player_left", readPlayerLeft},
    {"player_consist", readPlayerConsist},
    {"player_state", readPlayerState},
    {"chat", readChat},
    {"mute_status", readMuteStatus},
    {"role_status", readRoleStatus},
    {"dispatcher_presence", readDispatcherPresence},
    {"admin_stop", readAdminStop},
    {"dispatcher_event", readDispatcherEvent},
    {"dispatcher_light", readDispatcherLight},
    {"dispatcher_ack", readDispatcherAck},
    {"radio_call", readRadioCall},
    {"radio_stop", readRadio},
    {"radio_msg", readRadioMessage},
    {"pong", readNothing},
    {"server_stopping", readNothing},
}};

} // namespace

bool IsDispatcherEventName(std::string_view const name)
{
	// queueevent reads "event%vehicle": a name with % would run the event with any vehicle as its activator
	return false == name.empty() && name.find('%') == std::string_view::npos;
}

std::optional<mp_server_message> parse_server_message(std::string_view const text)
{
	auto const msg{wire::Parse(text)};
	mp_server_message out;
	if (false == msg.has_value() || false == msg->is_object() || false == wire::ReadString(*msg, "type", out.type, 64))
	{
		return std::nullopt;
	}
	auto const reader = std::ranges::find(readers, std::string_view{out.type}, &std::pair<std::string_view, Reader>::first);
	if (reader == readers.end() || false == reader->second(*msg, out))
	{
		return std::nullopt;
	}
	return out;
}

} // namespace network
