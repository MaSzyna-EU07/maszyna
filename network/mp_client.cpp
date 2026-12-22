#include "stdafx.h"
#include "network/mp_client.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <limits>
#include <ranges>
#include <nlohmann/json.hpp>
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "application/uitranscripts.h"
#include "input/command.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"
#include "world/Track.h"

namespace network
{

namespace
{

constexpr double SEND_INTERVAL = 0.05; // 20 Hz
constexpr double PING_INTERVAL = 10.0;
constexpr double RECONNECT_INTERVAL = 5.0;

std::string dump_json_safe(nlohmann::json const &j)
{
	return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

bool vehicle_assets_exist(std::string_view basedir, std::string_view type_name)
{
	if (!is_safe_relative_path(basedir) || !is_safe_relative_path(type_name))
	{
		return false;
	}
	std::error_code ec;
	std::filesystem::path const disk_fiz = std::filesystem::path(paths::dynamic) / std::string(basedir) / (std::string(type_name) + ".fiz");
	std::filesystem::path const disk_mmd = std::filesystem::path(paths::dynamic) / std::string(basedir) / (std::string(type_name) + ".mmd");
	return std::filesystem::exists(disk_fiz, ec) || std::filesystem::exists(disk_mmd, ec);
}

std::string strip_sounds_prefix(std::string_view snd)
{
	auto starts_with_ci = [](std::string_view s, std::string_view prefix) {
		if (s.size() < prefix.size()) return false;
		for (size_t i = 0; i < prefix.size(); ++i)
		{
			if (std::tolower(static_cast<unsigned char>(s[i])) != prefix[i]) return false;
		}
		return true;
	};
	if (starts_with_ci(snd, "sounds/") || starts_with_ci(snd, "sounds\\"))
	{
		return std::string(snd.substr(7));
	}
	return std::string(snd);
}

bool sound_file_exists(std::string_view snd)
{
	if (!is_safe_relative_path(snd))
	{
		return false;
	}
	std::string const rel = strip_sounds_prefix(snd);
	std::error_code ec;
	std::filesystem::path const base = std::filesystem::path(paths::sounds) / rel;
	if (std::filesystem::exists(base, ec))
	{
		return true;
	}
	if (!base.has_extension())
	{
		static constexpr std::array<char const *, 3> exts{".wav", ".ogg", ".flac"};
		for (char const *ext : exts)
		{
			std::filesystem::path p = base;
			p.replace_extension(ext);
			if (std::filesystem::exists(p, ec))
			{
				return true;
			}
		}
	}
	return false;
}

TTrack *find_nearest_track(glm::dvec3 const &pos)
{
	if (!is_finite_vec3(pos))
	{
		return nullptr;
	}
	if (simulation::Region != nullptr && simulation::Region->point_inside(pos))
	{
		auto &cell = simulation::Region->section(pos).cell(pos);
		TTrack *best = nullptr;
		double best_d2 = std::numeric_limits<double>::max();
		for (TTrack *t : cell.m_paths)
		{
			if (!t || (t->iCategoryFlag & 0x100) != 0)
			{
				continue;
			}
			glm::dvec3 const diff = t->location() - pos;
			double const d2 = glm::dot(diff, diff);
			if (d2 < best_d2)
			{
				best_d2 = d2;
				best = t;
			}
		}
		if (best != nullptr)
		{
			return best;
		}
	}

	TTrack *best = nullptr;
	double best_d2 = std::numeric_limits<double>::max();
	for (TTrack *t : simulation::Paths.sequence())
	{
		if (!t || (t->iCategoryFlag & 0x100) != 0)
		{
			continue;
		}
		glm::dvec3 const diff = t->location() - pos;
		double const d2 = glm::dot(diff, diff);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best = t;
		}
	}
	return best;
}

TTrack *resolve_remote_track(std::string_view track_name, glm::dvec3 const &pos)
{
	if (!track_name.empty())
	{
		if (TTrack *named = simulation::Paths.find(std::string(track_name)))
		{
			if ((named->iCategoryFlag & 0x100) == 0)
			{
				return named;
			}
		}
	}
	return find_nearest_track(pos);
}

void attach_vehicle_to_track(TDynamicObject *v, std::string_view track_name, glm::dvec3 const &pos)
{
	if (!v || !is_finite_vec3(pos))
	{
		return;
	}
	if (!track_name.empty())
	{
		if (TTrack *named = simulation::Paths.find(std::string(track_name)))
		{
			if ((named->iCategoryFlag & 0x100) == 0)
			{
				v->update_remote_track(named);
				return;
			}
		}
	}
	if (v->MyTrack != nullptr)
	{
		glm::dvec3 const diff = v->MyTrack->location() - pos;
		if (glm::dot(diff, diff) < 100.0 * 100.0)
		{
			return;
		}
	}
	TTrack *target = find_nearest_track(pos);
	if (!target || target == v->MyTrack)
	{
		return;
	}
	v->update_remote_track(target);
}

remote_vehicle_state const *find_state_for_vehicle(
    std::vector<remote_vehicle_state> const &states,
    std::string_view veh_name,
    size_t fallback_idx)
{
	if (!veh_name.empty())
	{
		for (auto const &st : states)
		{
			if (st.name == veh_name)
			{
				return &st;
			}
		}
	}
	if (fallback_idx < states.size())
	{
		return &states[fallback_idx];
	}
	return nullptr;
}

void append_chat_entry(std::vector<chat_message> &log, chat_message cm, bool &scroll_flag)
{
	log.push_back(std::move(cm));
	if (log.size() > 200)
	{
		log.erase(log.begin());
	}
	scroll_flag = true;
}

} // namespace

mp_client &mp_client::instance()
{
	static mp_client inst;
	return inst;
}

mp_client::~mp_client()
{
	stop();
}

void mp_client::start()
{
	if (!Global.multiplayer.enabled)
	{
		return;
	}
	if (!Global.network_servers.empty() || Global.network_client.has_value())
	{
		ErrorLog("Multiplayer: legacy lockstep network (network.server/network.client) is active; disabling mp_client.");
		return;
	}
	stop();
	m_running = true;
	m_authenticated = false;
	m_rejected = false;
	m_muted = false;
	m_admin_stopped = false;
	m_is_passenger = false;
	m_passenger_vehicle = nullptr;
	m_need_track_map = false;
	m_track_map_sent = false;
	m_dispatcher_count = 0;
	m_role = "driver";
	m_chat_messages.clear();
	m_pending_synced_events.clear();
	m_pending_synced_lights.clear();
	m_applied_synced_events.clear();
	m_reconnect_timer = 0.0;
	m_send_timer = 0.0;
	m_ping_timer = 0.0;
	m_last_consist_ptrs.clear();

	if (Global.multiplayer.password.empty())
	{
		m_waiting_password = true;
		m_status_text = "Wymagane haslo...";
		WriteLog("Multiplayer: waiting for in-game password entry");
		return;
	}
	m_waiting_password = false;
	connect_ws();
}

void mp_client::connect_ws()
{
	m_status_text = std::format("Laczenie z {}:{}...", Global.multiplayer.host, Global.multiplayer.port);
	WriteLog(std::format("Multiplayer: connecting to {}://{}:{} as \"{}\" on scenery \"{}\"",
	    Global.multiplayer.use_tls ? "wss" : "ws",
	    Global.multiplayer.host,
	    Global.multiplayer.port,
	    ensure_utf8(Global.multiplayer.login),
	    ensure_utf8(Global.SceneryFile)));
	m_ws.connect(Global.multiplayer.host, Global.multiplayer.port, Global.multiplayer.use_tls);
}

void mp_client::submit_password(std::string password)
{
	Global.multiplayer.password = std::move(password);
	m_waiting_password = false;
	m_rejected = false;
	if (m_running && !m_ws.is_connected())
	{
		connect_ws();
	}
}

bool mp_client::needs_password() const noexcept
{
	return m_running && m_waiting_password;
}

void mp_client::stop()
{
	for (auto &[id, rp] : m_remote_players)
	{
		despawn_remote_consist(rp);
	}
	m_remote_players.clear();
	m_pending_synced_events.clear();
	m_pending_synced_lights.clear();
	m_applied_synced_events.clear();
	m_ws.disconnect();
	m_running = false;
	m_authenticated = false;
	m_waiting_password = false;
	m_admin_stopped = false;
	m_is_passenger = false;
	m_passenger_vehicle = nullptr;
	m_status_text = "Rozlaczono";
	m_last_consist_ptrs.clear();
}

void mp_client::update(double dt)
{
	if (!m_running || !Global.multiplayer.enabled)
	{
		return;
	}

	auto const events = m_ws.poll_events();
	for (auto const &ev : events)
	{
		handle_ws_event(ev);
	}

	if (!m_ws.is_connected() && !m_rejected && !m_waiting_password)
	{
		m_reconnect_timer += dt;
		if (m_reconnect_timer >= RECONNECT_INTERVAL)
		{
			m_reconnect_timer = 0.0;
			WriteLog("Multiplayer: reconnecting...");
			connect_ws();
		}
	}

	if (m_authenticated && m_ws.is_connected() && simulation::is_ready)
	{
		flush_pending_dispatcher_state();
		send_track_map_if_needed();

		if (m_admin_stopped && simulation::Train != nullptr && simulation::Train->Occupied() != nullptr)
		{
			simulation::Train->Occupied()->BrakeLevelSet(5.0);
			while (simulation::Train->Occupied()->DirActive < 0 && simulation::Train->Occupied()->DirectionForward()) {}
			while (simulation::Train->Occupied()->DirActive > 0 && simulation::Train->Occupied()->DirectionBackward()) {}
		}

		m_send_timer += dt;
		if (m_send_timer >= SEND_INTERVAL)
		{
			m_send_timer = 0.0;
			send_local_consist_if_changed();
			send_local_state();
		}

		m_ping_timer += dt;
		if (m_ping_timer >= PING_INTERVAL)
		{
			m_ping_timer = 0.0;
			auto const now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
			    std::chrono::steady_clock::now().time_since_epoch()).count();
			nlohmann::json ping_msg{{"type", "ping"}, {"t", now_ms}};
			m_ws.send_text(dump_json_safe(ping_msg));
		}
	}

	update_remote_players(dt);
}

void mp_client::handle_ws_event(ws_event const &ev)
{
	if (ev.kind == ws_event::kind_t::connected)
	{
		m_status_text = "Autoryzacja...";
		WriteLog("Multiplayer: WebSocket connected, authenticating...");
		send_auth();
	}
	else if (ev.kind == ws_event::kind_t::message)
	{
		handle_json_message(ev.text);
	}
	else if (ev.kind == ws_event::kind_t::disconnected)
	{
		m_authenticated = false;
		m_admin_stopped = false;
		m_last_consist_ptrs.clear();
		for (auto &[id, rp] : m_remote_players)
		{
			despawn_remote_consist(rp);
		}
		m_remote_players.clear();

		if (ev.close_code == 4001 || ev.close_code == 4002 || ev.close_code == 4003)
		{
			m_rejected = true;
			m_status_text = std::format("Odrzucono ({}): {}", ev.close_code, ev.text.empty() ? "brak dostepu" : ev.text);
			ErrorLog(std::format("Multiplayer disconnected (code {}): {}", ev.close_code, ev.text));
		}
		else
		{
			m_status_text = std::format("Rozlaczono: {}", ev.text.empty() ? "brak polaczenia" : ev.text);
			WriteLog(std::format("Multiplayer disconnected ({}): {}", ev.close_code, ev.text));
		}
	}
}

void mp_client::handle_json_message(std::string const &text)
{
	auto const parsed = parse_server_message(text);
	if (!parsed.has_value())
	{
		return;
	}
	mp_server_message const &msg = *parsed;

	if (msg.type == "auth_ok")
	{
		handle_auth_ok(msg);
	}
	else if (msg.type == "auth_error" || msg.type == "kicked")
	{
		m_rejected = true;
		m_authenticated = false;
		m_admin_stopped = false;
		std::string const reason = msg.reason.empty() ? "disconnected" : msg.reason;
		m_status_text = std::format("Blad: {}", reason);
		ErrorLog(std::format("Multiplayer {}: {}", msg.type, reason));
	}
	else if (msg.type == "consist_rejected")
	{
		std::string const reason = msg.reason.empty() ? "Wybrany pojazd jest juz zajety przez innego gracza." : msg.reason;
		ui::Transcripts.AddLine(std::format("Multiplayer: {}", reason), 0.0, 8.0, false);
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = reason;
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "player_joined")
	{
		if (msg.player_id != m_player_id)
		{
			remote_player &rp = m_remote_players[msg.player_id];
			rp.id = msg.player_id;
			rp.login = msg.login;
			WriteLog(std::format("Multiplayer: {} joined the scenery", rp.login));
		}
	}
	else if (msg.type == "player_left")
	{
		auto it = m_remote_players.find(msg.player_id);
		if (it != m_remote_players.end())
		{
			WriteLog(std::format("Multiplayer: {} left the scenery", it->second.login));
			despawn_remote_consist(it->second);
			m_remote_players.erase(it);
		}
	}
	else if (msg.type == "player_consist")
	{
		if (msg.player_id != m_player_id)
		{
			remote_player &rp = m_remote_players[msg.player_id];
			rp.id = msg.player_id;
			if (!msg.login.empty())
			{
				rp.login = msg.login;
			}
			rp.consist = msg.consist;
			rp.missing_vehicles.clear();
			rp.consist_dirty = true;
		}
	}
	else if (msg.type == "player_state")
	{
		handle_player_state(msg);
	}
	else if (msg.type == "chat")
	{
		chat_message cm;
		cm.login = msg.login.empty() ? "?" : msg.login;
		cm.role = msg.role.empty() ? "driver" : msg.role;
		cm.text = msg.text;
		if (msg.time.size() >= 19 && msg.time[10] == 'T')
		{
			cm.time = msg.time.substr(11, 8);
		}
		if (!cm.text.empty())
		{
			append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
		}
	}
	else if (msg.type == "chat_error")
	{
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = msg.reason.empty() ? "Nie mozna wyslac wiadomosci." : msg.reason;
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "mute_status")
	{
		m_muted = msg.muted;
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = m_muted
		    ? "Twoje konto zostalo wyciszone (mute) przez administratora."
		    : "Wyciszenie (mute) zostalo zdjete przez administratora.";
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "role_status")
	{
		m_role = msg.role.empty() ? "driver" : msg.role;
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = (m_role == "dispatcher")
		    ? "Nadano Ci range: Dyzurny ruchu."
		    : "Zmieniono Twoja range na: Maszynista.";
		cm.is_system = true;
		append_chat_entry(m_chat_messages, std::move(cm), m_chat_scroll);
	}
	else if (msg.type == "dispatcher_presence")
	{
		m_dispatcher_count = msg.dispatcher_count;
	}
	else if (msg.type == "admin_stop")
	{
		m_admin_stopped = msg.active;
		ui::Transcripts.AddLine(
		    m_admin_stopped ? "!! ZATRZYMANO PRZEZ ADMINISTRATORA !!" : "Blokada zatrzymania zdjeta przez administratora.",
		    0.0, 10.0, false);
	}
	else if (msg.type == "dispatcher_event")
	{
		m_applied_synced_events.insert(msg.event_name);
		command_relay relay;
		relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &msg.event_name);
	}
	else if (msg.type == "dispatcher_light")
	{
		command_relay relay;
		relay.post(user_command::setlight, static_cast<double>(msg.index), msg.level, GLFW_PRESS, 0, glm::vec3(0.0f), &msg.model);
	}
	else if (msg.type == "radio_call")
	{
		if (simulation::Train != nullptr && simulation::Train->Occupied() != nullptr && simulation::Train->Occupied()->RadioPowered())
		{
			double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), msg.pos);
			if (simulation::Train->RadioChannel() == msg.channel && dist <= 10000.0)
			{
				std::string const sender = msg.login.empty() ? "?" : msg.login;
				ui::Transcripts.AddLine(std::format("[Radio K{}] Zew{} od {}", msg.channel, msg.call, sender), 0.0, 6.0, false);
				simulation::Events.queue_receivers(msg.call == 1 ? radio_message::call1 : radio_message::call3, msg.pos);
				if (simulation::Train->m_radiostop)
				{
					simulation::Train->m_radiostop->play(sound_flags::exclusive);
				}
			}
		}
	}
	else if (msg.type == "radio_stop")
	{
		if (simulation::Train != nullptr && simulation::Train->Occupied() != nullptr &&
		    simulation::Train->Occupied()->RadioPowered() && simulation::Train->RadioChannel() != 10 &&
		    simulation::Train->RadioChannel() == msg.channel)
		{
			double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), msg.pos);
			if (dist <= 10000.0)
			{
				for (TDynamicObject *v : collect_local_consist())
				{
					if (v != nullptr)
					{
						v->RadioStop(msg.channel);
					}
				}
			}
		}
	}
	else if (msg.type == "radio_msg")
	{
		if (simulation::Train != nullptr && simulation::Train->Occupied() != nullptr && simulation::Train->Occupied()->RadioPowered())
		{
			double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), msg.pos);
			if (simulation::Train->RadioChannel() == msg.channel && dist <= 10000.0 && sound_file_exists(msg.sound))
			{
				sound_source src(sound_placement::internal, 100.0f);
				src.deserialize(strip_sounds_prefix(msg.sound), sound_type::single);
				simulation::Train->radio_message(&src, msg.channel);
			}
		}
	}
}

void mp_client::handle_auth_ok(mp_server_message const &msg)
{
	m_authenticated = true;
	m_admin_stopped = false;
	m_muted = msg.muted;
	m_role = msg.role.empty() ? "driver" : msg.role;
	m_dispatcher_count = msg.dispatcher_count;
	m_need_track_map = msg.need_track_map;
	m_track_map_sent = false;
	m_chat_messages.clear();
	m_player_id = msg.player_id;
	std::string const scenery_label = msg.scenery.empty() ? Global.SceneryFile : msg.scenery;
	m_status_text = std::format("Polaczono ({})", scenery_label);

	m_pending_synced_events = msg.synced_events;
	m_pending_synced_lights = msg.synced_lights;
	if (simulation::is_ready)
	{
		flush_pending_dispatcher_state();
	}

	WriteLog(std::format("Multiplayer: authenticated as \"{}\" in scenery \"{}\"",
	    msg.login.empty() ? ensure_utf8(Global.multiplayer.login) : msg.login,
	    scenery_label));

	for (auto const &p : msg.players)
	{
		if (p.player_id == m_player_id)
		{
			continue;
		}
		remote_player &rp = m_remote_players[p.player_id];
		rp.id = p.player_id;
		rp.login = p.login;
		rp.consist = p.consist;
		rp.missing_vehicles.clear();
		rp.consist_dirty = !rp.consist.empty();
		if (!p.state.empty())
		{
			rp.prev_state = p.state;
			rp.target_state = p.state;
			rp.rendered_state = p.state;
			rp.has_state = true;
			rp.interp_elapsed = rp.interp_duration;
		}
	}
	if (simulation::is_ready)
	{
		send_local_consist_if_changed();
		send_local_state();
	}
}

void mp_client::flush_pending_dispatcher_state()
{
	if (m_pending_synced_events.empty() && m_pending_synced_lights.empty())
	{
		return;
	}
	command_relay relay;
	for (auto const &ev_name : m_pending_synced_events)
	{
		if (m_applied_synced_events.insert(ev_name).second)
		{
			relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &ev_name);
		}
	}
	for (auto const &le : m_pending_synced_lights)
	{
		relay.post(user_command::setlight, static_cast<double>(le.index), le.level, GLFW_PRESS, 0, glm::vec3(0.0f), &le.model);
	}
	m_pending_synced_events.clear();
	m_pending_synced_lights.clear();
}

void mp_client::handle_player_state(mp_server_message const &msg)
{
	if (msg.player_id == m_player_id || msg.states.empty())
	{
		return;
	}
	auto it = m_remote_players.find(msg.player_id);
	if (it == m_remote_players.end())
	{
		return;
	}
	remote_player &rp = it->second;
	if (rp.has_state && rp.target_state.size() == msg.states.size())
	{
		rp.prev_state = (rp.rendered_state.size() == msg.states.size()) ? rp.rendered_state : rp.target_state;
		double const sample_dt = std::clamp(rp.time_since_packet, 0.04, 0.20);
		rp.interp_duration = std::clamp(std::lerp(rp.interp_duration, sample_dt, 0.25), 0.04, 0.20);
		rp.interp_elapsed = 0.0;
	}
	else
	{
		rp.prev_state = msg.states;
		rp.rendered_state = msg.states;
		rp.interp_elapsed = rp.interp_duration;
		rp.has_state = true;
	}
	rp.target_state = msg.states;
	rp.time_since_packet = 0.0;
}

void mp_client::send_auth()
{
	nlohmann::json msg{
	    {"type", "auth"},
	    {"login", ensure_utf8(Global.multiplayer.login)},
	    {"password", ensure_utf8(Global.multiplayer.password)},
	    {"scenery", ensure_utf8(Global.SceneryFile)}};
	m_ws.send_text(dump_json_safe(msg));
}

std::vector<TDynamicObject *> mp_client::collect_local_consist() const
{
	if (m_is_passenger)
	{
		return {};
	}
	TDynamicObject *lead = simulation::Train ? simulation::Train->Dynamic() : nullptr;
	if (!lead && !Global.local_start_vehicle.empty() && Global.local_start_vehicle != "ghostview")
	{
		lead = simulation::Vehicles.find(Global.local_start_vehicle);
	}
	if (!lead)
	{
		return {};
	}

	TDynamicObject *front = lead;
	std::vector<TDynamicObject *> visited;
	while (front->PrevConnected() != nullptr)
	{
		if (std::ranges::find(visited, front) != visited.end())
		{
			break;
		}
		visited.push_back(front);
		front = front->PrevConnected();
	}

	std::vector<TDynamicObject *> consist;
	TDynamicObject *cur = front;
	while (cur != nullptr)
	{
		if (std::ranges::find(consist, cur) != consist.end())
		{
			break;
		}
		consist.push_back(cur);
		cur = cur->NextConnected();
	}
	return consist;
}

void mp_client::send_local_consist_if_changed()
{
	auto const consist = collect_local_consist();
	if (consist.empty())
	{
		return;
	}

	std::vector<TDynamicObject const *> ptrs(consist.begin(), consist.end());
	if (ptrs == m_last_consist_ptrs)
	{
		return;
	}
	m_last_consist_ptrs = std::move(ptrs);

	nlohmann::json vehicles_json = nlohmann::json::array();
	for (TDynamicObject const *v : consist)
	{
		vehicles_json.push_back({
		    {"name", ensure_utf8(v->name())},
		    {"basedir", ensure_utf8(v->mp_basedir)},
		    {"skin", ensure_utf8(v->mp_skin)},
		    {"typename", ensure_utf8(v->type_name())},
		    {"reversed", v->iDirection == 0},
		    {"length", v->GetLength()}});
	}

	nlohmann::json msg{
	    {"type", "consist"},
	    {"vehicles", std::move(vehicles_json)}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_local_state()
{
	auto const consist = collect_local_consist();
	if (consist.empty())
	{
		return;
	}

	nlohmann::json vehicles_json = nlohmann::json::array();
	for (TDynamicObject const *v : consist)
	{
		auto const pos = v->GetPosition();
		auto const front = v->VectorFront();
		auto const up = v->VectorUp();
		auto const left = v->VectorLeft();
		auto const *m = v->physics;

		double vel = 0.0;
		bool pant_front = false;
		bool pant_rear = false;
		int lights_front = 0;
		int lights_rear = 0;
		int cab_active = 0;
		bool comp_lights = false;
		float door_left = 0.0f;
		float door_right = 0.0f;
		bool dl_open = false;
		bool dl_close = false;
		bool dr_open = false;
		bool dr_close = false;
		bool d_locked = false;
		int horn = 0;
		bool converter = false;
		bool compressor = false;
		bool pant_comp = false;
		bool br_vent = false;

		if (m != nullptr)
		{
			vel = m->V() * 3.6;
			pant_front = m->pantographs[VehicleEnd::front].is_active;
			pant_rear = m->pantographs[VehicleEnd::rear].is_active;
			lights_front = m->LitLights()[VehicleEnd::front];
			lights_rear = m->LitLights()[VehicleEnd::rear];
			cab_active = m->CabActive;
			comp_lights = m->CompartmentLights.is_active;
			door_left = m->Doors.instances[VehicleSide::left].position;
			door_right = m->Doors.instances[VehicleSide::right].position;
			dl_open = m->Doors.instances[VehicleSide::left].is_opening;
			dl_close = m->Doors.instances[VehicleSide::left].is_closing;
			dr_open = m->Doors.instances[VehicleSide::right].is_opening;
			dr_close = m->Doors.instances[VehicleSide::right].is_closing;
			d_locked = m->Doors.is_locked;
			horn = m->SoundingHorns(m->WarningSignal());
			converter = m->converter.IsRunning();
			compressor = m->air.compressor.IsRunning();
			pant_comp = m->pantographAir.IsCompressorRunning();
			br_vent = m->brakes.electrodynamic.resistorFansRunning;
		}

		std::string const track_name = (v->MyTrack != nullptr && v->MyTrack->name() != "none")
		    ? ensure_utf8(v->MyTrack->name())
		    : std::string{};

		vehicles_json.push_back({
		    {"name", ensure_utf8(v->name())},
		    {"track", track_name},
		    {"pos", {pos.x, pos.y, pos.z}},
		    {"front", {front.x, front.y, front.z}},
		    {"up", {up.x, up.y, up.z}},
		    {"left", {left.x, left.y, left.z}},
		    {"vel", vel},
		    {"pant_front", pant_front},
		    {"pant_rear", pant_rear},
		    {"lights_front", lights_front},
		    {"lights_rear", lights_rear},
		    {"high_beam", v->HighBeamLights},
		    {"dim_headlights", v->DimHeadlights},
		    {"headlights_a_off", v->HeadlightsAoff},
		    {"headlights_b_off", v->HeadlightsBoff},
		    {"cab_active", cab_active},
		    {"interior_light", v->interior_light_level()},
		    {"compartment_lights", comp_lights},
		    {"door_left", door_left},
		    {"door_right", door_right},
		    {"door_left_opening", dl_open},
		    {"door_left_closing", dl_close},
		    {"door_right_opening", dr_open},
		    {"door_right_closing", dr_close},
		    {"door_locked", d_locked},
		    {"horn", horn},
		    {"converter", converter},
		    {"compressor", compressor},
		    {"pant_comp", pant_comp},
		    {"br_vent", br_vent}});
	}

	auto const now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
	    std::chrono::steady_clock::now().time_since_epoch()).count();

	nlohmann::json msg{
	    {"type", "state"},
	    {"t", now_ms},
	    {"vehicles", std::move(vehicles_json)}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::spawn_remote_consist(remote_player &rp)
{
	if (!rp.has_state || rp.target_state.empty() || rp.consist.empty())
	{
		return;
	}
	despawn_remote_consist(rp);
	rp.consist_dirty = false;
	rp.missing_vehicles.clear();

	auto const local_consist = collect_local_consist();
	for (auto const &desc : rp.consist)
	{
		if (desc.name.empty())
		{
			continue;
		}
		if (TDynamicObject *scn_v = simulation::Vehicles.find(desc.name))
		{
			if (!scn_v->is_remote_mp && std::ranges::find(local_consist, scn_v) == local_consist.end())
			{
				bool const was_ai = (scn_v->Mechanik != nullptr && scn_v->Mechanik->AIControllFlag());
				if (was_ai)
				{
					scn_v->Mechanik->TakeControl(false);
				}
				scn_v->stop_remote_sounds();
				TTrack *orig_track = scn_v->MyTrack;
				scn_v->reset_remote_axles();
				scn_v->bEnabled = false;
				if (was_ai)
				{
					TDynamicObject::bDynamicRemove = true;
				}
				else
				{
					rp.shadowed_scenery.push_back({scn_v, orig_track});
				}
			}
		}
	}

	for (size_t i = 0; i < rp.consist.size(); ++i)
	{
		auto const &desc = rp.consist[i];
		if (!vehicle_assets_exist(desc.basedir, desc.type_name))
		{
			rp.missing_vehicles.push_back(std::format("{}/{}", desc.basedir, desc.type_name));
			WriteLog(std::format("Multiplayer: missing local vehicle {}/{} for player {}", desc.basedir, desc.type_name, rp.login));
			continue;
		}

		remote_vehicle_state const *st = find_state_for_vehicle(rp.target_state, desc.name, i);
		TTrack *track = st ? resolve_remote_track(st->track, st->pos) : nullptr;
		if (!track)
		{
			continue;
		}

		auto *vehicle = new TDynamicObject();
		std::string const unique_name = std::format("mp_{}_{}", rp.id, i);
		double const len = vehicle->Init(
		    unique_name,
		    desc.basedir,
		    desc.skin,
		    desc.type_name,
		    track,
		    0.0,
		    "",
		    0.0,
		    rp.login,
		    0.0f,
		    "",
		    desc.reversed,
		    "");
		if (len == 0.0)
		{
			vehicle->reset_remote_axles();
			delete vehicle;
			rp.missing_vehicles.push_back(std::format("{}/{}", desc.basedir, desc.type_name));
			continue;
		}
		vehicle->is_remote_mp = true;
		simulation::Vehicles.insert(vehicle);
		rp.vehicles.push_back(vehicle);
		rp.vehicle_names.push_back(desc.name);

		if (st != nullptr)
		{
			vehicle->set_remote_transform(st->pos, st->front, st->up, st->left);
			attach_vehicle_to_track(vehicle, st->track, st->pos);
			vehicle->apply_remote_state(*st);
		}
	}
}

void mp_client::despawn_remote_consist(remote_player &rp)
{
	for (TDynamicObject *v : rp.vehicles)
	{
		if (!v)
		{
			continue;
		}
		if (m_passenger_vehicle == v)
		{
			m_passenger_vehicle = nullptr;
			m_is_passenger = false;
		}
		v->stop_remote_sounds();
		v->reset_remote_axles();
		v->bEnabled = false;
		TDynamicObject::bDynamicRemove = true;
	}
	rp.vehicles.clear();
	rp.vehicle_names.clear();

	for (auto const &entry : rp.shadowed_scenery)
	{
		if (entry.vehicle != nullptr)
		{
			entry.vehicle->bEnabled = true;
			if (entry.original_track != nullptr)
			{
				entry.vehicle->update_remote_track(entry.original_track);
			}
		}
	}
	rp.shadowed_scenery.clear();
}

void mp_client::update_remote_players(double dt)
{
	if (!simulation::is_ready)
	{
		return;
	}

	for (auto &[id, rp] : m_remote_players)
	{
		if (!rp.has_state || rp.consist.empty())
		{
			continue;
		}
		if (rp.consist_dirty)
		{
			spawn_remote_consist(rp);
		}
		if (rp.vehicles.empty())
		{
			continue;
		}

		rp.time_since_packet += dt;
		rp.interp_elapsed += dt;
		double const t = (rp.interp_duration > 1e-4)
		    ? std::clamp(rp.interp_elapsed / rp.interp_duration, 0.0, 1.0)
		    : 1.0;
		double const extrap_dt = std::clamp(rp.interp_elapsed - rp.interp_duration, 0.0, 0.2);

		if (rp.rendered_state.size() != rp.vehicles.size())
		{
			rp.rendered_state.resize(rp.vehicles.size());
		}

		for (size_t i = 0; i < rp.vehicles.size(); ++i)
		{
			TDynamicObject *v = rp.vehicles[i];
			if (!v || !v->bEnabled)
			{
				continue;
			}
			std::string_view const vname = (i < rp.vehicle_names.size()) ? std::string_view(rp.vehicle_names[i]) : std::string_view{};
			remote_vehicle_state const *dst = find_state_for_vehicle(rp.target_state, vname, i);
			if (!dst)
			{
				continue;
			}
			remote_vehicle_state const *src = find_state_for_vehicle(rp.prev_state, vname, i);
			if (!src)
			{
				src = dst;
			}

			glm::dvec3 pos = glm::mix(src->pos, dst->pos, t);
			glm::dvec3 front = glm::mix(src->front, dst->front, t);
			glm::dvec3 up = glm::mix(src->up, dst->up, t);
			glm::dvec3 left = glm::mix(src->left, dst->left, t);

			pos = extrapolate_position(pos, front, dst->vel, extrap_dt);
			orthonormalize_basis(front, up, left);

			rp.rendered_state[i] = *dst;
			rp.rendered_state[i].pos = pos;
			rp.rendered_state[i].front = front;
			rp.rendered_state[i].up = up;
			rp.rendered_state[i].left = left;

			v->set_remote_transform(pos, front, up, left);
			attach_vehicle_to_track(v, dst->track, pos);
			v->apply_remote_state(*dst);
			v->update_remote(dt);
		}
	}
}

std::vector<remote_player_summary> mp_client::remote_players_summary() const
{
	std::vector<remote_player_summary> out;
	out.reserve(m_remote_players.size());
	for (auto const &[id, rp] : m_remote_players)
	{
		remote_player_summary s;
		s.login = rp.login;
		s.missing_vehicles = rp.missing_vehicles;
		for (size_t i = 0; i < rp.consist.size(); ++i)
		{
			if (i > 0)
			{
				s.consist_label += " + ";
			}
			s.consist_label += rp.consist[i].type_name;
		}
		if (!rp.vehicles.empty() && rp.vehicles[0] != nullptr)
		{
			s.position = rp.vehicles[0]->GetPosition();
			s.has_position = true;
			if (rp.vehicles[0]->physics != nullptr)
			{
				s.speed_kmh = rp.vehicles[0]->physics->Vel;
			}
		}
		else if (rp.has_state && !rp.target_state.empty())
		{
			s.position = rp.target_state[0].pos;
			s.speed_kmh = rp.target_state[0].vel;
			s.has_position = true;
		}
		out.push_back(std::move(s));
	}
	std::ranges::sort(out, [](remote_player_summary const &a, remote_player_summary const &b) {
		return a.login < b.login;
	});
	return out;
}

void mp_client::send_chat(std::string const &text)
{
	if (!m_authenticated || !m_ws.is_connected() || m_muted)
	{
		return;
	}
	std::string clean = ensure_utf8(text);
	std::ranges::replace(clean, '\r', ' ');
	std::ranges::replace(clean, '\n', ' ');
	if (clean.empty())
	{
		return;
	}
	if (clean.size() > 300)
	{
		clean.resize(300);
	}
	nlohmann::json msg{
	    {"type", "chat"},
	    {"text", clean}};
	m_ws.send_text(dump_json_safe(msg));
}

bool mp_client::consume_chat_scroll() noexcept
{
	bool const v = m_chat_scroll;
	m_chat_scroll = false;
	return v;
}

void mp_client::set_passenger_mode(bool passenger, TDynamicObject *target)
{
	m_is_passenger = passenger;
	m_passenger_vehicle = passenger ? target : nullptr;
}

bool mp_client::is_vehicle_driven_by_remote(TDynamicObject const *v) const
{
	if (!v)
	{
		return false;
	}
	if (v->is_remote_mp)
	{
		return true;
	}
	for (auto const &[id, rp] : m_remote_players)
	{
		for (auto const &desc : rp.consist)
		{
			if (!desc.name.empty() && desc.name == v->name())
			{
				return true;
			}
		}
	}
	return false;
}

void mp_client::send_dispatcher_event(std::string const &event_name)
{
	if (!m_authenticated || !m_ws.is_connected() || !is_dispatcher() || event_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "dispatcher_event"}, {"event", ensure_utf8(event_name)}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_dispatcher_light(std::string const &model_name, int index, float level)
{
	if (!m_authenticated || !m_ws.is_connected() || !is_dispatcher() || model_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "dispatcher_light"}, {"model", ensure_utf8(model_name)}, {"index", index}, {"level", level}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_radio_call(int call_num, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_call"}, {"call", call_num}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_radio_stop(int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_stop"}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_radio_msg(std::string const &sound_name, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected() || sound_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_msg"}, {"sound", ensure_utf8(sound_name)}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(dump_json_safe(msg));
}

void mp_client::send_track_map_if_needed()
{
	if (!m_need_track_map || m_track_map_sent || !m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	m_track_map_sent = true;
	nlohmann::json all_segments = nlohmann::json::array();
	for (TTrack const *t : simulation::Paths.sequence())
	{
		if (!t || (t->iCategoryFlag & 0x100) != 0)
		{
			continue;
		}
		auto const seg = t->CurrentSegment();
		if (!seg)
		{
			continue;
		}
		glm::dvec3 const p0 = seg->FastGetPoint_0();
		glm::dvec3 const p1 = seg->FastGetPoint_1();
		all_segments.push_back({
		    std::round(p0.x * 10.0) / 10.0,
		    std::round(p0.z * 10.0) / 10.0,
		    std::round(p1.x * 10.0) / 10.0,
		    std::round(p1.z * 10.0) / 10.0});
		if (all_segments.size() >= 45000)
		{
			break;
		}
	}

	constexpr size_t CHUNK_SEGMENTS = 1500;
	int const total = std::max(1, static_cast<int>((all_segments.size() + CHUNK_SEGMENTS - 1) / CHUNK_SEGMENTS));
	for (int idx = 0; idx < total; ++idx)
	{
		nlohmann::json chunk = nlohmann::json::array();
		size_t const start = static_cast<size_t>(idx) * CHUNK_SEGMENTS;
		size_t const end = std::min(all_segments.size(), start + CHUNK_SEGMENTS);
		for (size_t i = start; i < end; ++i)
		{
			chunk.push_back(all_segments[i]);
		}
		nlohmann::json msg{
		    {"type", "track_map_chunk"},
		    {"chunk", idx},
		    {"total", total},
		    {"segments", std::move(chunk)}};
		m_ws.send_text(dump_json_safe(msg));
	}
}

} // namespace network
