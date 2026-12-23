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
#include "network/mp_limits.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <nlohmann/json.hpp>

#ifdef _WIN32
#include <windows.h>
#endif

namespace network
{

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

bool is_ascii_alnum(unsigned char const c) noexcept
{
	return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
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

		bool ok = (extra > 0 && i + extra < s.size());
		if (ok)
		{
			for (size_t k = 1; k <= extra; ++k)
			{
				if ((static_cast<unsigned char>(s[i + k]) & 0xC0) != 0x80)
				{
					ok = false;
					break;
				}
			}
		}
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

bool read_string(nlohmann::json const &obj, char const *key, std::string &out, size_t max_len = 4096)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_string()) return false;
	auto const &s = it->get_ref<std::string const &>();
	if (s.size() > max_len) return false;
	out = s;
	return true;
}

// a text for the player and the log
void read_text(nlohmann::json const &obj, char const *key, std::string &out)
{
	if (read_string(obj, key, out)) out = clean_text(out, limits::textBytes);
}

void read_login(nlohmann::json const &obj, std::string &out)
{
	if (read_string(obj, "login", out)) out = clean_login(out);
}

// a name of the scenery: taken as it is, or not at all when it holds what no name does
bool read_name(nlohmann::json const &obj, char const *key, std::string &out)
{
	std::string name;
	if (!read_string(obj, key, name, 256) || std::ranges::any_of(name, [](unsigned char const c) { return c < 0x20 || c == 0x7F; })) return false;
	out = std::move(name);
	return true;
}

// the id the server gives a player: letters, digits, '-' and '_'
bool read_player_id(nlohmann::json const &obj, std::string &out)
{
	std::string id;
	if (!read_string(obj, "playerId", id, 64) || id.empty()) return false;
	if (!std::ranges::all_of(id, [](unsigned char const c) { return is_ascii_alnum(c) || c == '-' || c == '_'; })) return false;
	out = std::move(id);
	return true;
}

// a whole number that fits the signed 64 bits: get<int64_t>() makes a larger one negative
bool read_whole(nlohmann::json const &obj, char const *key, std::int64_t &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_number_integer()) return false;
	if (it->is_number_unsigned() && it->get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) return false;
	out = it->get<std::int64_t>();
	return true;
}

bool read_bool(nlohmann::json const &obj, char const *key, bool &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_boolean()) return false;
	out = it->get<bool>();
	return true;
}

bool read_int(nlohmann::json const &obj, char const *key, int &out)
{
	std::int64_t val = 0;
	if (!read_whole(obj, key, val)) return false;
	if (val < -2000000000LL || val > 2000000000LL) return false;
	out = static_cast<int>(val);
	return true;
}

bool read_double(nlohmann::json const &obj, char const *key, double &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_number()) return false;
	double const val = it->get<double>();
	if (!std::isfinite(val)) return false;
	out = val;
	return true;
}

// a number of the field clamped to Min..Max, as the server's validator (server/src/protocol.js) clamps it: no value out of range,
// nor a double too large for a float, reaches the vehicle
bool read_clamped_double(nlohmann::json const &obj, char const *key, double &out, double const min, double const max)
{
	double val = 0.0;
	if (!read_double(obj, key, val)) return false;
	out = std::clamp(val, min, max);
	return true;
}

bool read_clamped_float(nlohmann::json const &obj, char const *key, float &out, double const min, double const max)
{
	double val = 0.0;
	if (!read_clamped_double(obj, key, val, min, max)) return false;
	out = static_cast<float>(val);
	return true;
}

bool read_clamped_int(nlohmann::json const &obj, char const *key, int &out, int const min, int const max)
{
	double val = 0.0;
	if (!read_clamped_double(obj, key, val, min, max)) return false;
	out = static_cast<int>(std::trunc(val));
	return true;
}

// the number the server gave a dispatcher's message: a positive integer, one its JavaScript can hold
void read_seq(nlohmann::json const &obj, std::int64_t &out)
{
	constexpr std::int64_t largest = (std::int64_t{1} << 53) - 1;
	if (std::int64_t val = 0; read_whole(obj, "seq", val) && val > 0 && val <= largest) out = val;
}

bool read_axle(nlohmann::json const &item, RemoteAxle &out)
{
	if (!item.is_object()) return false;
	if (!read_name(item, "track", out.track)) return false;
	if (!read_int(item, "path", out.path) || std::abs(out.path) > 7) return false;
	if (!read_double(item, "dist", out.distance) || out.distance < 0.0 || out.distance > 100000.0) return false;
	int direction = 0;
	if (!read_int(item, "dir", direction) || (direction != -1 && direction != 1)) return false;
	out.direction = direction;
	return true;
}

// both axles, or none when the field is missing or malformed
std::vector<RemoteAxle> read_axles(nlohmann::json const &obj)
{
	auto const it = obj.find("axles");
	if (it == obj.end() || !it->is_array() || it->size() != 2) return {};
	std::vector<RemoteAxle> axles(2);
	if (!read_axle((*it)[0], axles[0]) || !read_axle((*it)[1], axles[1])) return {};
	return axles;
}

// three numbers from -Largest to Largest: far larger ones overflow the sums made with them
bool read_vec3(nlohmann::json const &obj, char const *key, glm::dvec3 &out, double const largest)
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

bool read_position(nlohmann::json const &obj, glm::dvec3 &out)
{
	return read_vec3(obj, "pos", out, limits::coordinate);
}

// the direction of an axis, about one long
bool read_axis(nlohmann::json const &obj, char const *key, glm::dvec3 &out)
{
	return read_vec3(obj, key, out, 2.0);
}

std::vector<remote_vehicle_desc> parse_consist_array(nlohmann::json const &arr)
{
	std::vector<remote_vehicle_desc> out;
	if (!arr.is_array()) return out;
	size_t const limit = std::min(arr.size(), limits::vehiclesPerConsist);
	for (size_t i = 0; i < limit; ++i)
	{
		auto const &item = arr[i];
		if (!item.is_object()) continue;
		remote_vehicle_desc desc;
		read_name(item, "name", desc.name);
		read_string(item, "basedir", desc.basedir, 256);
		read_string(item, "skin", desc.skin, 256);
		read_string(item, "typename", desc.type_name, 256);
		read_bool(item, "reversed", desc.reversed);
		read_clamped_double(item, "length", desc.length, 0.0, 200.0);
		if (!is_safe_relative_path(desc.basedir) || !is_safe_relative_path(desc.type_name))
		{
			continue;
		}
		if (!desc.skin.empty() && !is_safe_relative_path(desc.skin))
		{
			desc.skin.clear();
		}
		out.push_back(std::move(desc));
	}
	return out;
}

std::vector<remote_vehicle_state> parse_state_array(nlohmann::json const &arr)
{
	std::vector<remote_vehicle_state> out;
	if (!arr.is_array()) return out;
	size_t const limit = std::min(arr.size(), limits::vehiclesPerConsist);
	for (size_t i = 0; i < limit; ++i)
	{
		auto const &item = arr[i];
		if (!item.is_object()) continue;
		remote_vehicle_state st;
		if (!read_position(item, st.pos)) continue;
		if (!read_axis(item, "front", st.front)) continue;
		if (!read_axis(item, "up", st.up)) continue;
		if (!read_axis(item, "left", st.left)) continue;
		if (!orthonormalize_basis(st.front, st.up, st.left))
		{
			continue;
		}
		read_name(item, "name", st.name);
		read_name(item, "track", st.track);
		st.axles = read_axles(item);
		read_clamped_double(item, "vel", st.vel, -500.0, 500.0);
		read_bool(item, "pant_front", st.pant_front);
		read_bool(item, "pant_rear", st.pant_rear);
		read_clamped_int(item, "lights_front", st.lights_front, 0, 65535);
		read_clamped_int(item, "lights_rear", st.lights_rear, 0, 65535);
		read_bool(item, "high_beam", st.high_beam);
		read_bool(item, "dim_headlights", st.dim_headlights);
		read_bool(item, "headlights_a_off", st.headlights_a_off);
		read_bool(item, "headlights_b_off", st.headlights_b_off);
		read_clamped_int(item, "cab_active", st.cab_active, -2, 2);
		read_clamped_float(item, "interior_light", st.interior_light, 0.0, 10.0);
		read_bool(item, "compartment_lights", st.compartment_lights);
		read_clamped_float(item, "door_left", st.door_left, 0.0, 1000.0);
		read_clamped_float(item, "door_right", st.door_right, 0.0, 1000.0);
		read_bool(item, "door_left_opening", st.door_left_opening);
		read_bool(item, "door_left_closing", st.door_left_closing);
		read_bool(item, "door_right_opening", st.door_right_opening);
		read_bool(item, "door_right_closing", st.door_right_closing);
		read_bool(item, "door_locked", st.door_locked);
		read_clamped_int(item, "horn", st.horn, 0, 10);
		read_bool(item, "converter", st.converter);
		read_bool(item, "compressor", st.compressor);
		read_bool(item, "pant_comp", st.pant_comp);
		read_bool(item, "br_vent", st.br_vent);
		out.push_back(std::move(st));
	}
	return out;
}

// a character of a path. the names of the game data have no others, and those left out mean something to a file system or to the
// parser of the data files, which is given the names in a line of text: a space or a comma there starts another word, an include
// of any file among them
bool is_path_character(unsigned char const c) noexcept
{
	return is_ascii_alnum(c) || std::string_view{"_-+.!'&#[]=@~/\\"}.find(static_cast<char>(c)) != std::string_view::npos;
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
	return code == "room_full" || code == "server_full" || code == "too_many_attempts";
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
	else if (text.starts_with("ws://")) // NOSONAR(cpp:S5332) only read here, uses_tls() refuses it for another machine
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

std::optional<bool> uses_tls(ServerAddress const &address, bool const insecure_allowed)
{
	using enum ServerScheme;
	if (address.scheme == wss) return true;
	if (is_loopback_host(address.host) || insecure_allowed) return false;
	if (address.scheme == ws) return std::nullopt;
	return true;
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
		front = glm::dvec3(0.0, 0.0, 1.0);
		up = glm::dvec3(0.0, 1.0, 0.0);
		left = glm::dvec3(1.0, 0.0, 0.0);
		return true;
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
			front = glm::dvec3(0.0, 0.0, 1.0);
			up = glm::dvec3(0.0, 1.0, 0.0);
			left = glm::dvec3(1.0, 0.0, 0.0);
			return true;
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

// the message, of a limited depth and number of values: 4 MiB of brackets would take hundreds of MiB
nlohmann::json parse_limited(std::string_view const text)
{
	size_t values = 0;
	return nlohmann::json::parse(text, [&values](int const depth, nlohmann::json::parse_event_t const, nlohmann::json const &) {
		++values;
		if (depth > limits::jsonDepth || values > limits::jsonValues)
		{
			throw std::length_error("a message too deep or too long"); // NOSONAR: only parse_server_message() catches it
		}
		return true;
	});
}

std::optional<mp_server_message> read_server_message(nlohmann::json const &msg)
{
	if (!msg.is_object())
	{
		return std::nullopt;
	}
	mp_server_message out;
	if (!read_string(msg, "type", out.type, 64) || out.type.empty())
	{
		return std::nullopt;
	}

	if (out.type == "auth_ok")
	{
		read_bool(msg, "muted", out.muted);
		read_string(msg, "role", out.role, 32);
		read_clamped_int(msg, "dispatcherCount", out.dispatcher_count, 0, static_cast<int>(limits::players));
		read_bool(msg, "needTrackMap", out.need_track_map);
		read_bool(msg, "playerCollisions", out.playerCollisions);
		read_player_id(msg, out.player_id);
		read_login(msg, out.login);
		read_text(msg, "scenery", out.scenery);

		if (auto const p_it = msg.find("players"); p_it != msg.end() && p_it->is_array())
		{
			for (auto const &p : *p_it)
			{
				if (out.players.size() >= limits::players) break;
				if (!p.is_object()) continue;
				mp_player_snapshot snap;
				if (!read_player_id(p, snap.player_id)) continue;
				read_login(p, snap.login);
				read_string(p, "role", snap.role, 32);
				if (auto const c_it = p.find("consist"); c_it != p.end())
				{
					snap.consist = parse_consist_array(*c_it);
				}
				if (auto const s_it = p.find("state"); s_it != p.end())
				{
					snap.state = parse_state_array(*s_it);
				}
				out.players.push_back(std::move(snap));
			}
		}
		return out;
	}

	if (out.type == "auth_error" || out.type == "kicked" || out.type == "chat_error")
	{
		read_text(msg, "reason", out.reason);
		read_string(msg, "code", out.code, 64);
		return out;
	}
	if (out.type == "rejected")
	{
		read_text(msg, "what", out.what);
		read_text(msg, "reason", out.reason);
		return out;
	}
	if (out.type == "player_joined")
	{
		if (!read_player_id(msg, out.player_id)) return std::nullopt;
		read_login(msg, out.login);
		read_string(msg, "role", out.role, 32);
		return out;
	}
	if (out.type == "player_left")
	{
		if (!read_player_id(msg, out.player_id)) return std::nullopt;
		return out;
	}
	if (out.type == "player_consist")
	{
		if (!read_player_id(msg, out.player_id)) return std::nullopt;
		read_login(msg, out.login);
		auto const v_it = msg.find("vehicles");
		if (v_it == msg.end() || !v_it->is_array()) return std::nullopt;
		out.consist = parse_consist_array(*v_it);
		return out;
	}
	if (out.type == "player_state")
	{
		if (!read_player_id(msg, out.player_id)) return std::nullopt;
		auto const v_it = msg.find("vehicles");
		if (v_it == msg.end() || !v_it->is_array()) return std::nullopt;
		out.states = parse_state_array(*v_it);
		return out;
	}
	if (out.type == "chat")
	{
		read_login(msg, out.login);
		read_string(msg, "role", out.role, 32);
		read_text(msg, "text", out.text);
		if (out.text.empty()) return std::nullopt;
		read_text(msg, "time", out.time);
		return out;
	}
	if (out.type == "mute_status")
	{
		if (!read_bool(msg, "muted", out.muted)) return std::nullopt;
		return out;
	}
	if (out.type == "role_status")
	{
		if (!read_string(msg, "role", out.role, 32)) return std::nullopt;
		return out;
	}
	if (out.type == "dispatcher_presence")
	{
		if (!read_clamped_int(msg, "count", out.dispatcher_count, 0, static_cast<int>(limits::players))) return std::nullopt;
		return out;
	}
	if (out.type == "admin_stop")
	{
		if (!read_bool(msg, "active", out.active)) return std::nullopt;
		return out;
	}
	if (out.type == "dispatcher_event")
	{
		if (!read_name(msg, "event", out.event_name) || out.event_name.empty()) return std::nullopt;
		// queueevent reads "event%vehicle": a name with % would run the event with any vehicle as its activator
		if (out.event_name.find('%') != std::string::npos) return std::nullopt;
		read_seq(msg, out.seq);
		return out;
	}
	if (out.type == "dispatcher_light")
	{
		if (!read_name(msg, "model", out.model) || out.model.empty()) return std::nullopt;
		if (!read_int(msg, "index", out.index) || out.index < 0 || out.index >= dispatcherLightCount) return std::nullopt;
		if (!read_clamped_float(msg, "level", out.level, 0.0, 10.0)) return std::nullopt;
		read_seq(msg, out.seq);
		return out;
	}
	if (out.type == "radio_call")
	{
		read_int(msg, "channel", out.channel);
		read_int(msg, "call", out.call);
		if (out.call != 1 && out.call != 3) return std::nullopt;
		read_login(msg, out.login);
		if (!read_position(msg, out.pos)) return std::nullopt;
		return out;
	}
	if (out.type == "radio_stop")
	{
		read_int(msg, "channel", out.channel);
		read_login(msg, out.login);
		if (!read_position(msg, out.pos)) return std::nullopt;
		return out;
	}
	if (out.type == "radio_msg")
	{
		read_int(msg, "channel", out.channel);
		read_login(msg, out.login);
		if (!read_position(msg, out.pos)) return std::nullopt;
		if (!read_string(msg, "sound", out.sound, 256) || !is_safe_relative_path(out.sound))
		{
			return std::nullopt;
		}
		return out;
	}
	if (out.type == "consist_rejected")
	{
		read_text(msg, "reason", out.reason);
		read_string(msg, "code", out.code, 64);
		if (auto const v_it = msg.find("vehicles"); v_it != msg.end() && v_it->is_array())
		{
			for (auto const &v : *v_it)
			{
				if (out.rejected_vehicles.size() >= limits::vehiclesPerConsist) break;
				if (v.is_string())
				{
					out.rejected_vehicles.push_back(clean_text(v.get_ref<std::string const &>(), 256));
				}
			}
		}
		return out;
	}
	if (out.type == "pong")
	{
		return out;
	}

	return std::nullopt;
}

} // namespace

std::optional<mp_server_message> parse_server_message(std::string_view text)
{
	try
	{
		return read_server_message(parse_limited(text));
	}
	catch (std::exception const &)
	{
		return std::nullopt;
	}
}

} // namespace network
