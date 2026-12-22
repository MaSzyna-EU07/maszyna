#include "stdafx.h"
#include "network/mp_client.h"

#include <algorithm>
#include <chrono>
#include <cmath>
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
#include "world/Track.h"

namespace network
{

namespace
{

constexpr double SEND_INTERVAL = 0.05; // 20 Hz
constexpr double PING_INTERVAL = 10.0;
constexpr double RECONNECT_INTERVAL = 5.0;

glm::dvec3 parse_dvec3(nlohmann::json const &arr, glm::dvec3 const &fallback)
{
	if (!arr.is_array() || arr.size() < 3)
	{
		return fallback;
	}
	return glm::dvec3(
	    arr[0].is_number() ? arr[0].get<double>() : fallback.x,
	    arr[1].is_number() ? arr[1].get<double>() : fallback.y,
	    arr[2].is_number() ? arr[2].get<double>() : fallback.z);
}

std::vector<remote_vehicle_desc> parse_consist_json(nlohmann::json const &arr)
{
	std::vector<remote_vehicle_desc> out;
	if (!arr.is_array())
	{
		return out;
	}
	for (auto const &item : arr)
	{
		if (!item.is_object())
		{
			continue;
		}
		remote_vehicle_desc desc;
		desc.name = item.value("name", std::string{});
		desc.basedir = item.value("basedir", std::string{});
		desc.skin = item.value("skin", std::string{});
		desc.type_name = item.value("typename", std::string{});
		desc.reversed = item.value("reversed", false);
		desc.length = item.value("length", 0.0);
		if (!desc.basedir.empty() && !desc.type_name.empty())
		{
			out.push_back(std::move(desc));
		}
	}
	return out;
}

std::vector<remote_vehicle_state> parse_states_json(nlohmann::json const &arr)
{
	std::vector<remote_vehicle_state> out;
	if (!arr.is_array())
	{
		return out;
	}
	for (auto const &item : arr)
	{
		if (!item.is_object())
		{
			continue;
		}
		remote_vehicle_state st;
		if (item.contains("pos")) st.pos = parse_dvec3(item["pos"], st.pos);
		if (item.contains("front")) st.front = parse_dvec3(item["front"], st.front);
		if (item.contains("up")) st.up = parse_dvec3(item["up"], st.up);
		if (item.contains("left")) st.left = parse_dvec3(item["left"], st.left);
		st.vel = item.value("vel", 0.0);
		st.pant_front = item.value("pant_front", false);
		st.pant_rear = item.value("pant_rear", false);
		st.lights_front = item.value("lights_front", 0);
		st.lights_rear = item.value("lights_rear", 0);
		st.high_beam = item.value("high_beam", false);
		st.dim_headlights = item.value("dim_headlights", false);
		st.headlights_a_off = item.value("headlights_a_off", false);
		st.headlights_b_off = item.value("headlights_b_off", false);
		st.cab_active = item.value("cab_active", 0);
		st.interior_light = item.value("interior_light", 0.0f);
		st.compartment_lights = item.value("compartment_lights", false);
		st.door_left = item.value("door_left", 0.0f);
		st.door_right = item.value("door_right", 0.0f);
		st.door_left_opening = item.value("door_left_opening", false);
		st.door_left_closing = item.value("door_left_closing", false);
		st.door_right_opening = item.value("door_right_opening", false);
		st.door_right_closing = item.value("door_right_closing", false);
		st.door_locked = item.value("door_locked", false);
		st.horn = item.value("horn", 0);
		st.converter = item.value("converter", false);
		st.compressor = item.value("compressor", false);
		st.pant_comp = item.value("pant_comp", false);
		st.br_vent = item.value("br_vent", false);
		out.push_back(st);
	}
	return out;
}

TTrack *find_any_valid_track()
{
	for (TTrack *track : simulation::Paths.sequence())
	{
		if (track != nullptr)
		{
			return track;
		}
	}
	return nullptr;
}

TTrack *find_nearest_track(glm::dvec3 const &pos)
{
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

void attach_vehicle_to_track(TDynamicObject *v, glm::dvec3 const &pos)
{
	if (!v)
	{
		return;
	}
	if (simulation::Region != nullptr && simulation::Region->point_inside(pos))
	{
		auto const &cell = simulation::Region->section(pos).cell(pos);
		if (v->MyTrack != nullptr && std::ranges::find(cell.m_paths, v->MyTrack) != cell.m_paths.end())
		{
			return;
		}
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
		if (best != nullptr && best != v->MyTrack)
		{
			if (v->MyTrack != nullptr && v->MyTrack->CheckDynamicObject(v))
			{
				v->MyTrack->RemoveDynamicObject(v);
			}
			v->MyTrack = nullptr;
			best->AddDynamicObject(v);
			return;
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
	if (v->MyTrack != nullptr && v->MyTrack->CheckDynamicObject(v))
	{
		v->MyTrack->RemoveDynamicObject(v);
	}
	v->MyTrack = nullptr;
	target->AddDynamicObject(v);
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
	m_reconnect_timer = 0.0;
	m_send_timer = 0.0;
	m_ping_timer = 0.0;
	m_last_consist_ptrs.clear();
	m_status_text = std::format("Laczenie z {}:{}...", Global.multiplayer.host, Global.multiplayer.port);

	WriteLog(std::format("Multiplayer: connecting to {}:{} as \"{}\" on scenery \"{}\"",
	    Global.multiplayer.host, Global.multiplayer.port, Global.multiplayer.login, Global.SceneryFile));
	m_ws.connect(Global.multiplayer.host, Global.multiplayer.port);
}

void mp_client::stop()
{
	for (auto &[id, rp] : m_remote_players)
	{
		despawn_remote_consist(rp);
	}
	m_remote_players.clear();
	m_ws.disconnect();
	m_running = false;
	m_authenticated = false;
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

	if (!m_ws.is_connected() && !m_rejected)
	{
		m_reconnect_timer += dt;
		if (m_reconnect_timer >= RECONNECT_INTERVAL)
		{
			m_reconnect_timer = 0.0;
			WriteLog("Multiplayer: reconnecting...");
			m_ws.connect(Global.multiplayer.host, Global.multiplayer.port);
		}
	}

	if (m_authenticated && m_ws.is_connected() && simulation::is_ready)
	{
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
			m_ws.send_text(ping_msg.dump());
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
	nlohmann::json msg;
	try
	{
		msg = nlohmann::json::parse(text);
	}
	catch (...)
	{
		return;
	}
	if (!msg.is_object() || !msg.contains("type") || !msg["type"].is_string())
	{
		return;
	}

	std::string const type = msg["type"].get<std::string>();

	if (type == "auth_ok")
	{
		m_authenticated = true;
		m_muted = msg.value("muted", false);
		m_role = msg.value("role", std::string{"driver"});
		m_dispatcher_count = msg.value("dispatcherCount", 0);
		m_need_track_map = msg.value("needTrackMap", false);
		m_track_map_sent = false;
		m_chat_messages.clear();
		m_player_id = msg.value("playerId", std::string{});
		m_status_text = std::format("Polaczono ({})", msg.value("scenery", Global.SceneryFile));

		if (msg.contains("syncedEvents") && msg["syncedEvents"].is_array())
		{
			command_relay relay;
			for (auto const &ev : msg["syncedEvents"])
			{
				if (ev.is_string())
				{
					std::string const ev_name = ev.get<std::string>();
					relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &ev_name);
				}
			}
		}
		if (msg.contains("syncedLights") && msg["syncedLights"].is_object())
		{
			command_relay relay;
			for (auto const &[model_name, indices] : msg["syncedLights"].items())
			{
				if (!indices.is_object()) continue;
				for (auto const &[idx_str, lvl] : indices.items())
				{
					try
					{
						int const idx = std::stoi(idx_str);
						float const level = lvl.get<float>();
						relay.post(user_command::setlight, static_cast<double>(idx), level, GLFW_PRESS, 0, glm::vec3(0.0f), &model_name);
					}
					catch (...) {}
				}
			}
		}
		WriteLog(std::format("Multiplayer: authenticated as \"{}\" in scenery \"{}\"",
		    msg.value("login", Global.multiplayer.login), msg.value("scenery", Global.SceneryFile)));

		if (msg.contains("players") && msg["players"].is_array())
		{
			for (auto const &p : msg["players"])
			{
				std::string pid = p.value("playerId", std::string{});
				if (pid.empty() || pid == m_player_id)
				{
					continue;
				}
				remote_player &rp = m_remote_players[pid];
				rp.id = pid;
				rp.login = p.value("login", std::string{});
				if (p.contains("consist"))
				{
					rp.consist = parse_consist_json(p["consist"]);
					if (!rp.consist.empty() && simulation::is_ready)
					{
						spawn_remote_consist(rp);
					}
				}
				if (p.contains("state"))
				{
					auto states = parse_states_json(p["state"]);
					if (!states.empty())
					{
						rp.prev_state = states;
						rp.target_state = std::move(states);
						rp.has_state = true;
						rp.interp_elapsed = rp.interp_duration;
					}
				}
			}
		}
		send_local_consist_if_changed();
		send_local_state();
	}
	else if (type == "auth_error" || type == "kicked")
	{
		m_rejected = true;
		m_authenticated = false;
		std::string const reason = msg.value("reason", std::string{"disconnected"});
		m_status_text = std::format("Blad: {}", reason);
		ErrorLog(std::format("Multiplayer {}: {}", type, reason));
	}
	else if (type == "player_joined")
	{
		std::string pid = msg.value("playerId", std::string{});
		if (!pid.empty() && pid != m_player_id)
		{
			remote_player &rp = m_remote_players[pid];
			rp.id = pid;
			rp.login = msg.value("login", std::string{});
			WriteLog(std::format("Multiplayer: {} joined the scenery", rp.login));
		}
	}
	else if (type == "player_left")
	{
		std::string pid = msg.value("playerId", std::string{});
		auto it = m_remote_players.find(pid);
		if (it != m_remote_players.end())
		{
			WriteLog(std::format("Multiplayer: {} left the scenery", it->second.login));
			despawn_remote_consist(it->second);
			m_remote_players.erase(it);
		}
	}
	else if (type == "player_consist")
	{
		std::string pid = msg.value("playerId", std::string{});
		if (pid.empty() || pid == m_player_id)
		{
			return;
		}
		remote_player &rp = m_remote_players[pid];
		rp.id = pid;
		if (msg.contains("login"))
		{
			rp.login = msg["login"].get<std::string>();
		}
		if (msg.contains("vehicles"))
		{
			rp.consist = parse_consist_json(msg["vehicles"]);
			if (simulation::is_ready)
			{
				spawn_remote_consist(rp);
			}
		}
	}
	else if (type == "player_state")
	{
		std::string pid = msg.value("playerId", std::string{});
		if (pid.empty() || pid == m_player_id || !msg.contains("vehicles"))
		{
			return;
		}
		auto it = m_remote_players.find(pid);
		if (it == m_remote_players.end())
		{
			return;
		}
		remote_player &rp = it->second;
		auto new_states = parse_states_json(msg["vehicles"]);
		if (new_states.empty())
		{
			return;
		}
		if (rp.has_state && rp.target_state.size() == new_states.size())
		{
			rp.prev_state = rp.target_state;
			rp.interp_duration = std::clamp(rp.time_since_packet, 0.03, 0.25);
			rp.interp_elapsed = 0.0;
		}
		else
		{
			rp.prev_state = new_states;
			rp.interp_elapsed = rp.interp_duration;
			rp.has_state = true;
		}
		rp.target_state = std::move(new_states);
		rp.time_since_packet = 0.0;
	}
	else if (type == "chat")
	{
		chat_message cm;
		cm.login = msg.value("login", std::string{"?"});
		cm.role = msg.value("role", std::string{"driver"});
		cm.text = msg.value("text", std::string{});
		std::string iso = msg.value("time", std::string{});
		if (iso.size() >= 19 && iso[10] == 'T')
		{
			cm.time = iso.substr(11, 8);
		}
		if (!cm.text.empty())
		{
			m_chat_messages.push_back(std::move(cm));
			if (m_chat_messages.size() > 200)
			{
				m_chat_messages.erase(m_chat_messages.begin());
			}
			m_chat_scroll = true;
		}
	}
	else if (type == "chat_error")
	{
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = msg.value("reason", std::string{"Nie mozna wyslac wiadomosci."});
		cm.is_system = true;
		m_chat_messages.push_back(std::move(cm));
		if (m_chat_messages.size() > 200)
		{
			m_chat_messages.erase(m_chat_messages.begin());
		}
		m_chat_scroll = true;
	}
	else if (type == "mute_status")
	{
		m_muted = msg.value("muted", false);
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = m_muted
		    ? "Twoje konto zostalo wyciszone (mute) przez administratora."
		    : "Wyciszenie (mute) zostalo zdjete przez administratora.";
		cm.is_system = true;
		m_chat_messages.push_back(std::move(cm));
		if (m_chat_messages.size() > 200)
		{
			m_chat_messages.erase(m_chat_messages.begin());
		}
		m_chat_scroll = true;
	}
	else if (type == "role_status")
	{
		m_role = msg.value("role", std::string{"driver"});
		chat_message cm;
		cm.login = "SYSTEM";
		cm.text = (m_role == "dispatcher")
		    ? "Nadano Ci range: Dyzurny ruchu."
		    : "Zmieniono Twoja range na: Maszynista.";
		cm.is_system = true;
		m_chat_messages.push_back(std::move(cm));
		m_chat_scroll = true;
	}
	else if (type == "dispatcher_presence")
	{
		m_dispatcher_count = msg.value("count", 0);
	}
	else if (type == "admin_stop")
	{
		m_admin_stopped = msg.value("active", false);
		ui::Transcripts.AddLine(
		    m_admin_stopped ? "!! ZATRZYMANO PRZEZ ADMINISTRATORA !!" : "Blokada zatrzymania zdjeta przez administratora.",
		    0.0, 10.0, false);
	}
	else if (type == "dispatcher_event")
	{
		std::string const ev_name = msg.value("event", std::string{});
		if (!ev_name.empty())
		{
			command_relay relay;
			relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &ev_name);
		}
	}
	else if (type == "dispatcher_light")
	{
		std::string const model_name = msg.value("model", std::string{});
		int const idx = msg.value("index", 0);
		float const level = msg.value("level", 0.0f);
		if (!model_name.empty())
		{
			command_relay relay;
			relay.post(user_command::setlight, static_cast<double>(idx), level, GLFW_PRESS, 0, glm::vec3(0.0f), &model_name);
		}
	}
	else if (type == "radio_call")
	{
		if (simulation::Train != nullptr && simulation::Train->Occupied() != nullptr && simulation::Train->Occupied()->RadioPowered())
		{
			int const ch = msg.value("channel", 1);
			glm::dvec3 const pos = msg.contains("pos") ? parse_dvec3(msg["pos"], glm::dvec3(0.0)) : glm::dvec3(0.0);
			double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), pos);
			if (simulation::Train->RadioChannel() == ch && dist <= 10000.0)
			{
				int const call_num = msg.value("call", 3);
				std::string const sender = msg.value("login", std::string{"?"});
				ui::Transcripts.AddLine(std::format("[Radio K{}] Zew{} od {}", ch, call_num, sender), 0.0, 6.0, false);
				if (simulation::Train->m_radiostop)
				{
					simulation::Train->m_radiostop->play(sound_flags::exclusive);
				}
			}
		}
	}
	else if (type == "radio_stop")
	{
		if (simulation::Train != nullptr && simulation::Train->Occupied() != nullptr && simulation::Train->Occupied()->RadioPowered())
		{
			int const ch = msg.value("channel", 1);
			glm::dvec3 const pos = msg.contains("pos") ? parse_dvec3(msg["pos"], glm::dvec3(0.0)) : glm::dvec3(0.0);
			double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), pos);
			if (simulation::Train->RadioChannel() == ch && dist <= 10000.0)
			{
				simulation::Train->Dynamic()->RadioStop();
			}
		}
	}
	else if (type == "radio_msg")
	{
		if (simulation::Train != nullptr && simulation::Train->Occupied() != nullptr && simulation::Train->Occupied()->RadioPowered())
		{
			int const ch = msg.value("channel", 1);
			glm::dvec3 const pos = msg.contains("pos") ? parse_dvec3(msg["pos"], glm::dvec3(0.0)) : glm::dvec3(0.0);
			double const dist = glm::distance(simulation::Train->Dynamic()->GetPosition(), pos);
			if (simulation::Train->RadioChannel() == ch && dist <= 10000.0)
			{
				std::string const snd = msg.value("sound", std::string{});
				if (!snd.empty())
				{
					sound_source src(sound_placement::internal, 100.0f);
					src.deserialize(snd, sound_type::single);
					simulation::Train->radio_message(&src, ch);
				}
			}
		}
	}
}

void mp_client::send_auth()
{
	nlohmann::json msg{
	    {"type", "auth"},
	    {"login", Global.multiplayer.login},
	    {"password", Global.multiplayer.password},
	    {"scenery", Global.SceneryFile}};
	m_ws.send_text(msg.dump());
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

	// Walk to the front-most connected vehicle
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
		    {"name", v->name()},
		    {"basedir", v->mp_basedir},
		    {"skin", v->mp_skin},
		    {"typename", v->type_name()},
		    {"reversed", v->iDirection == 0},
		    {"length", v->GetLength()}});
	}

	nlohmann::json msg{
	    {"type", "consist"},
	    {"vehicles", std::move(vehicles_json)}};
	m_ws.send_text(msg.dump());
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
		auto const *m = v->MoverParameters;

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
			vel = m->Vel;
			pant_front = m->Pantographs[end::front].is_active;
			pant_rear = m->Pantographs[end::rear].is_active;
			lights_front = m->iLights[end::front];
			lights_rear = m->iLights[end::rear];
			cab_active = m->CabActive;
			comp_lights = m->CompartmentLights.is_active;
			door_left = m->Doors.instances[side::left].position;
			door_right = m->Doors.instances[side::right].position;
			dl_open = m->Doors.instances[side::left].is_opening;
			dl_close = m->Doors.instances[side::left].is_closing;
			dr_open = m->Doors.instances[side::right].is_opening;
			dr_close = m->Doors.instances[side::right].is_closing;
			d_locked = m->Doors.is_locked;
			horn = m->SoundingHorns(m->WarningSignal);
			converter = m->ConverterFlag;
			compressor = m->CompressorFlag;
			pant_comp = m->PantCompFlag;
			br_vent = m->BRVentilators;
		}

		vehicles_json.push_back({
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
	m_ws.send_text(msg.dump());
}

void mp_client::spawn_remote_consist(remote_player &rp)
{
	despawn_remote_consist(rp);
	TTrack *track = find_any_valid_track();
	if (!track || rp.consist.empty())
	{
		return;
	}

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
				scn_v->stop_remote_sounds();
				scn_v->bEnabled = false;
				TDynamicObject::bDynamicRemove = true;
			}
		}
	}

	for (size_t i = 0; i < rp.consist.size(); ++i)
	{
		auto const &desc = rp.consist[i];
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
			if (vehicle->MyTrack != nullptr)
			{
				vehicle->MyTrack->RemoveDynamicObject(vehicle);
				vehicle->MyTrack = nullptr;
			}
			delete vehicle;
			continue;
		}
		vehicle->is_remote_mp = true;
		simulation::Vehicles.insert(vehicle);
		rp.vehicles.push_back(vehicle);

		if (rp.has_state && i < rp.target_state.size())
		{
			auto const &st = rp.target_state[i];
			vehicle->set_remote_transform(st.pos, st.front, st.up, st.left);
			attach_vehicle_to_track(vehicle, st.pos);
			apply_vehicle_state(vehicle, st);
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
		if (v->MyTrack != nullptr && v->MyTrack->CheckDynamicObject(v))
		{
			v->MyTrack->RemoveDynamicObject(v);
			v->MyTrack = nullptr;
		}
		v->bEnabled = false;
		TDynamicObject::bDynamicRemove = true;
	}
	rp.vehicles.clear();
}

void mp_client::apply_vehicle_state(TDynamicObject *v, remote_vehicle_state const &st) const
{
	if (!v || !v->MoverParameters)
	{
		return;
	}
	auto *m = v->MoverParameters;
	m->Vel = st.vel;
	m->Pantographs[end::front].is_active = st.pant_front;
	m->Pantographs[end::rear].is_active = st.pant_rear;
	m->iLights[end::front] = st.lights_front;
	m->iLights[end::rear] = st.lights_rear;
	v->HighBeamLights = st.high_beam;
	v->DimHeadlights = st.dim_headlights;
	v->HeadlightsAoff = st.headlights_a_off;
	v->HeadlightsBoff = st.headlights_b_off;
	m->CabActive = st.cab_active;
	v->set_interior_light_level(st.interior_light);
	m->CompartmentLights.is_active = st.compartment_lights;

	m->Doors.instances[side::left].position = st.door_left;
	m->Doors.instances[side::right].position = st.door_right;
	m->Doors.instances[side::left].is_opening = st.door_left_opening;
	m->Doors.instances[side::left].is_closing = st.door_left_closing;
	m->Doors.instances[side::right].is_opening = st.door_right_opening;
	m->Doors.instances[side::right].is_closing = st.door_right_closing;
	m->Doors.is_locked = st.door_locked;

	m->WarningSignal = st.horn;
	m->ConverterFlag = st.converter;
	m->CompressorFlag = st.compressor;
	m->PantCompFlag = st.pant_comp;
	m->BRVentilators = st.br_vent;
}

void mp_client::update_remote_players(double dt)
{
	if (!simulation::is_ready)
	{
		return;
	}

	for (auto &[id, rp] : m_remote_players)
	{
		if (rp.vehicles.empty() && !rp.consist.empty())
		{
			spawn_remote_consist(rp);
		}
		if (!rp.has_state || rp.vehicles.empty())
		{
			continue;
		}

		rp.time_since_packet += dt;
		rp.interp_elapsed += dt;
		double const t = (rp.interp_duration > 1e-4)
		    ? std::clamp(rp.interp_elapsed / rp.interp_duration, 0.0, 1.0)
		    : 1.0;
		double const extrap_dt = std::clamp(rp.interp_elapsed - rp.interp_duration, 0.0, 0.2);

		size_t const count = std::min(rp.vehicles.size(), rp.target_state.size());
		for (size_t i = 0; i < count; ++i)
		{
			TDynamicObject *v = rp.vehicles[i];
			if (!v || !v->bEnabled)
			{
				continue;
			}
			remote_vehicle_state const &dst = rp.target_state[i];
			remote_vehicle_state const &src = (i < rp.prev_state.size()) ? rp.prev_state[i] : dst;

			glm::dvec3 pos = glm::mix(src.pos, dst.pos, t);
			glm::dvec3 front = glm::mix(src.front, dst.front, t);
			glm::dvec3 up = glm::mix(src.up, dst.up, t);
			glm::dvec3 left = glm::mix(src.left, dst.left, t);

			if (extrap_dt > 0.0 && std::abs(dst.vel) > 0.1)
			{
				double const v_ms = (dst.vel / 3.6) * (v->iDirection ? 1.0 : -1.0);
				pos += glm::normalize(front) * (v_ms * extrap_dt);
			}

			v->set_remote_transform(pos, front, up, left);
			attach_vehicle_to_track(v, pos);
			apply_vehicle_state(v, dst);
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
			if (rp.vehicles[0]->MoverParameters != nullptr)
			{
				s.speed_kmh = rp.vehicles[0]->MoverParameters->Vel;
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
	std::string clean = text;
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
	m_ws.send_text(msg.dump());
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
	nlohmann::json msg{{"type", "dispatcher_event"}, {"event", event_name}};
	m_ws.send_text(msg.dump());
}

void mp_client::send_dispatcher_light(std::string const &model_name, int index, float level)
{
	if (!m_authenticated || !m_ws.is_connected() || !is_dispatcher() || model_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "dispatcher_light"}, {"model", model_name}, {"index", index}, {"level", level}};
	m_ws.send_text(msg.dump());
}

void mp_client::send_radio_call(int call_num, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_call"}, {"call", call_num}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(msg.dump());
}

void mp_client::send_radio_stop(int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_stop"}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(msg.dump());
}

void mp_client::send_radio_msg(std::string const &sound_name, int channel, glm::dvec3 const &pos)
{
	if (!m_authenticated || !m_ws.is_connected() || sound_name.empty())
	{
		return;
	}
	nlohmann::json msg{{"type", "radio_msg"}, {"sound", sound_name}, {"channel", channel}, {"pos", {pos.x, pos.y, pos.z}}};
	m_ws.send_text(msg.dump());
}

void mp_client::send_track_map_if_needed()
{
	if (!m_need_track_map || m_track_map_sent || !m_authenticated || !m_ws.is_connected())
	{
		return;
	}
	m_track_map_sent = true;
	nlohmann::json segments = nlohmann::json::array();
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
		segments.push_back({
		    std::round(p0.x * 10.0) / 10.0,
		    std::round(p0.z * 10.0) / 10.0,
		    std::round(p1.x * 10.0) / 10.0,
		    std::round(p1.z * 10.0) / 10.0});
		if (segments.size() >= 45000)
		{
			break;
		}
	}
	nlohmann::json msg{{"type", "track_map"}, {"segments", std::move(segments)}};
	m_ws.send_text(msg.dump());
}

} // namespace network
