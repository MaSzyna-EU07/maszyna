#include "stdafx.h"
#include "network/mp_protocol.h"

#include <algorithm>
#include <cctype>
#include <cmath>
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

bool read_string(nlohmann::json const &obj, char const *key, std::string &out, size_t max_len = 4096)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_string()) return false;
	auto const &s = it->get_ref<std::string const &>();
	if (s.size() > max_len) return false;
	out = s;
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
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_number_integer()) return false;
	auto const val = it->get<int64_t>();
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

bool read_float(nlohmann::json const &obj, char const *key, float &out)
{
	double val = 0.0;
	if (!read_double(obj, key, val)) return false;
	out = static_cast<float>(val);
	return true;
}

bool read_vec3(nlohmann::json const &obj, char const *key, glm::dvec3 &out)
{
	auto const it = obj.find(key);
	if (it == obj.end() || !it->is_array() || it->size() != 3) return false;
	glm::dvec3 v;
	for (size_t i = 0; i < 3; ++i)
	{
		if (!(*it)[i].is_number()) return false;
		double const c = (*it)[i].get<double>();
		if (!std::isfinite(c)) return false;
		v[static_cast<glm::length_t>(i)] = c;
	}
	out = v;
	return true;
}

std::vector<remote_vehicle_desc> parse_consist_array(nlohmann::json const &arr)
{
	std::vector<remote_vehicle_desc> out;
	if (!arr.is_array()) return out;
	size_t const limit = std::min<size_t>(arr.size(), 64);
	for (size_t i = 0; i < limit; ++i)
	{
		auto const &item = arr[i];
		if (!item.is_object()) continue;
		remote_vehicle_desc desc;
		read_string(item, "name", desc.name, 256);
		read_string(item, "basedir", desc.basedir, 256);
		read_string(item, "skin", desc.skin, 256);
		read_string(item, "typename", desc.type_name, 256);
		read_bool(item, "reversed", desc.reversed);
		read_double(item, "length", desc.length);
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
	size_t const limit = std::min<size_t>(arr.size(), 64);
	for (size_t i = 0; i < limit; ++i)
	{
		auto const &item = arr[i];
		if (!item.is_object()) continue;
		remote_vehicle_state st;
		if (!read_vec3(item, "pos", st.pos)) continue;
		if (!read_vec3(item, "front", st.front)) continue;
		if (!read_vec3(item, "up", st.up)) continue;
		if (!read_vec3(item, "left", st.left)) continue;
		if (!orthonormalize_basis(st.front, st.up, st.left))
		{
			continue;
		}
		read_string(item, "name", st.name, 256);
		read_double(item, "vel", st.vel);
		st.vel = std::clamp(st.vel, -500.0, 500.0);
		read_bool(item, "pant_front", st.pant_front);
		read_bool(item, "pant_rear", st.pant_rear);
		read_int(item, "lights_front", st.lights_front);
		read_int(item, "lights_rear", st.lights_rear);
		read_bool(item, "high_beam", st.high_beam);
		read_bool(item, "dim_headlights", st.dim_headlights);
		read_bool(item, "headlights_a_off", st.headlights_a_off);
		read_bool(item, "headlights_b_off", st.headlights_b_off);
		read_int(item, "cab_active", st.cab_active);
		read_float(item, "interior_light", st.interior_light);
		read_bool(item, "compartment_lights", st.compartment_lights);
		read_float(item, "door_left", st.door_left);
		read_float(item, "door_right", st.door_right);
		read_bool(item, "door_left_opening", st.door_left_opening);
		read_bool(item, "door_left_closing", st.door_left_closing);
		read_bool(item, "door_right_opening", st.door_right_opening);
		read_bool(item, "door_right_closing", st.door_right_closing);
		read_bool(item, "door_locked", st.door_locked);
		read_int(item, "horn", st.horn);
		read_bool(item, "converter", st.converter);
		read_bool(item, "compressor", st.compressor);
		read_bool(item, "pant_comp", st.pant_comp);
		read_bool(item, "br_vent", st.br_vent);
		out.push_back(std::move(st));
	}
	return out;
}

} // namespace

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
	if (path.size() >= 2 && std::isalpha(static_cast<unsigned char>(path[0])) && path[1] == ':')
	{
		return false;
	}
	for (unsigned char const c : path)
	{
		if (c == '\0' || c < 0x20 || c == '<' || c == '>' || c == '"' || c == '|' || c == '?' || c == '*')
		{
			return false;
		}
	}
	size_t start = 0;
	while (start <= path.size())
	{
		size_t const slash = path.find_first_of("/\\", start);
		std::string_view const seg = (slash == std::string_view::npos) ? path.substr(start) : path.substr(start, slash - start);
		if (seg == ".." || seg == ".")
		{
			return false;
		}
		if (slash == std::string_view::npos)
		{
			break;
		}
		if (seg.empty())
		{
			return false;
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

std::optional<mp_server_message> parse_server_message(std::string_view text)
{
	nlohmann::json msg;
	try
	{
		msg = nlohmann::json::parse(text);
	}
	catch (...)
	{
		return std::nullopt;
	}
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
		read_int(msg, "dispatcherCount", out.dispatcher_count);
		read_bool(msg, "needTrackMap", out.need_track_map);
		read_string(msg, "playerId", out.player_id, 128);
		read_string(msg, "login", out.login, 128);
		read_string(msg, "scenery", out.scenery, 256);

		if (auto const ev_it = msg.find("syncedEvents"); ev_it != msg.end() && ev_it->is_array())
		{
			for (auto const &ev : *ev_it)
			{
				if (ev.is_string() && ev.get_ref<std::string const &>().size() <= 256)
				{
					out.synced_events.push_back(ev.get<std::string>());
				}
			}
		}
		if (auto const l_it = msg.find("syncedLights"); l_it != msg.end() && l_it->is_object())
		{
			for (auto const &[model_name, indices] : l_it->items())
			{
				if (model_name.size() > 256 || !indices.is_object()) continue;
				for (auto const &[idx_str, lvl] : indices.items())
				{
					if (!lvl.is_number()) continue;
					double const level_d = lvl.get<double>();
					if (!std::isfinite(level_d)) continue;
					try
					{
						size_t pos_idx = 0;
						int const idx = std::stoi(idx_str, &pos_idx);
						if (pos_idx == idx_str.size())
						{
							out.synced_lights.push_back({model_name, idx, static_cast<float>(level_d)});
						}
					}
					catch (...) {}
				}
			}
		}
		if (auto const p_it = msg.find("players"); p_it != msg.end() && p_it->is_array())
		{
			for (auto const &p : *p_it)
			{
				if (!p.is_object()) continue;
				mp_player_snapshot snap;
				if (!read_string(p, "playerId", snap.player_id, 128) || snap.player_id.empty()) continue;
				read_string(p, "login", snap.login, 128);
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
		read_string(msg, "reason", out.reason, 512);
		return out;
	}
	if (out.type == "player_joined")
	{
		if (!read_string(msg, "playerId", out.player_id, 128) || out.player_id.empty()) return std::nullopt;
		read_string(msg, "login", out.login, 128);
		read_string(msg, "role", out.role, 32);
		return out;
	}
	if (out.type == "player_left")
	{
		if (!read_string(msg, "playerId", out.player_id, 128) || out.player_id.empty()) return std::nullopt;
		return out;
	}
	if (out.type == "player_consist")
	{
		if (!read_string(msg, "playerId", out.player_id, 128) || out.player_id.empty()) return std::nullopt;
		read_string(msg, "login", out.login, 128);
		auto const v_it = msg.find("vehicles");
		if (v_it == msg.end() || !v_it->is_array()) return std::nullopt;
		out.consist = parse_consist_array(*v_it);
		return out;
	}
	if (out.type == "player_state")
	{
		if (!read_string(msg, "playerId", out.player_id, 128) || out.player_id.empty()) return std::nullopt;
		auto const v_it = msg.find("vehicles");
		if (v_it == msg.end() || !v_it->is_array()) return std::nullopt;
		out.states = parse_state_array(*v_it);
		return out;
	}
	if (out.type == "chat")
	{
		read_string(msg, "login", out.login, 128);
		read_string(msg, "role", out.role, 32);
		if (!read_string(msg, "text", out.text, 512)) return std::nullopt;
		read_string(msg, "time", out.time, 64);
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
		if (!read_int(msg, "count", out.dispatcher_count)) return std::nullopt;
		return out;
	}
	if (out.type == "admin_stop")
	{
		if (!read_bool(msg, "active", out.active)) return std::nullopt;
		return out;
	}
	if (out.type == "dispatcher_event")
	{
		if (!read_string(msg, "event", out.event_name, 256) || out.event_name.empty()) return std::nullopt;
		return out;
	}
	if (out.type == "dispatcher_light")
	{
		if (!read_string(msg, "model", out.model, 256) || out.model.empty()) return std::nullopt;
		if (!read_int(msg, "index", out.index)) return std::nullopt;
		if (!read_float(msg, "level", out.level)) return std::nullopt;
		return out;
	}
	if (out.type == "radio_call")
	{
		read_int(msg, "channel", out.channel);
		read_int(msg, "call", out.call);
		read_string(msg, "login", out.login, 128);
		read_vec3(msg, "pos", out.pos);
		return out;
	}
	if (out.type == "radio_stop")
	{
		read_int(msg, "channel", out.channel);
		read_vec3(msg, "pos", out.pos);
		return out;
	}
	if (out.type == "radio_msg")
	{
		read_int(msg, "channel", out.channel);
		read_vec3(msg, "pos", out.pos);
		if (!read_string(msg, "sound", out.sound, 256) || !is_safe_relative_path(out.sound))
		{
			return std::nullopt;
		}
		return out;
	}
	if (out.type == "asset_chunk")
	{
		if (!read_string(msg, "path", out.asset_path, 256) || !is_safe_relative_path(out.asset_path)) return std::nullopt;
		read_string(msg, "data", out.asset_data_b64, 4 * 1024 * 1024);
		read_int(msg, "chunk", out.chunk_index);
		read_int(msg, "total", out.total_chunks);
		return out;
	}
	if (out.type == "asset_error")
	{
		read_string(msg, "path", out.asset_path, 256);
		read_string(msg, "reason", out.reason, 512);
		return out;
	}
	if (out.type == "asset_request")
	{
		if (!read_string(msg, "path", out.asset_path, 256) || !is_safe_relative_path(out.asset_path)) return std::nullopt;
		read_string(msg, "requestId", out.request_id, 128);
		return out;
	}
	if (out.type == "pong")
	{
		return out;
	}

	return std::nullopt;
}

} // namespace network
