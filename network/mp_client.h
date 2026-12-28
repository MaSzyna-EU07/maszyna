/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>
#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <nlohmann/json_fwd.hpp>
#include "network/mp_dispatcher.h"
#include "network/mp_limits.h"
#include "network/mp_names.h"
#include "network/mp_protocol.h"
#include "network/mp_tracks.h"
#include "network/mp_websocket.h"
#include "vehicle/dynamic/cutcouplings.h"

class TDynamicObject;
class TTrack;

namespace network
{

// where a vehicle of another player is put on the tracks
struct RemotePlacing
{
	AxleTracks tracks;
	// where the track was looked for last for a vehicle sent without usable places of its axles; at once at first
	glm::dvec3 searchedAt{std::numeric_limits<double>::infinity()};
};

// a vehicle of the scenery which another player drove, to be shown again
struct ReturningVehicle
{
	TDynamicObject *vehicle{nullptr};
	// where the player left it, none for where it was before
	std::optional<std::array<AxlePlace, 2>> places;
	glm::dvec3 position{0.0};
	glm::dvec3 front{0.0, 0.0, 1.0};
};

struct remote_player
{
	std::string id;
	std::string login;
	std::vector<remote_vehicle_desc> consist;
	// those of the consist whose files are here; the type of one that can't be made is emptied
	std::vector<remote_vehicle_desc> wanted;
	std::vector<TDynamicObject *> vehicles;
	// of the consist before, on the tracks until the vehicles of the new one are made
	std::vector<TDynamicObject *> leaving;
	std::unordered_map<TDynamicObject const *, MotionCheck> motion;
	std::unordered_map<TDynamicObject const *, TrackEvents> trackEvents;
	RateLimit vehicleLimit{limits::playerVehicleRate};
	RateLimit searchLimit{limits::trackSearchRate};
	bool budgetTold{false};
	std::vector<std::string> vehicle_names;
	std::vector<std::string> missing_vehicles;
	// the vehicles of this scenery the player drives, hidden here while they do (TDynamicObject::Hide())
	std::vector<TDynamicObject *> shadowed_scenery;
	// where those among them stood which the consist now being made may not have any more
	std::vector<ReturningVehicle> leftScenery;
	std::vector<RemotePlacing> placing; // of the vehicles, in their order
	// a vehicle which found no track is spawned again when this runs out
	double respawnDelay{0.0};
	std::vector<remote_vehicle_state> prev_state;
	std::vector<remote_vehicle_state> target_state;
	std::vector<remote_vehicle_state> rendered_state;
	StateClock clock;
	bool has_state{false};
	bool consist_dirty{false};
	bool statesMissing{false}; // of a vehicle of the consist none came yet
	std::optional<double> leftFor; // [s] since the player, or the line to the server, was lost: the train stands and waits
};

struct remote_player_summary
{
	std::string login;
	std::string consist_label;
	std::vector<std::string> missing_vehicles;
	double speed_kmh{0.0};
	glm::dvec3 position{0.0, 0.0, 0.0};
	bool has_position{false};
};

struct chat_message
{
	std::string login;
	std::string role;
	std::string text;
	std::string time;
	bool is_system{false};
};

class mp_client
{
public:
	static mp_client &instance();

	void start();
	void stop();
	void update(double dt);
	void submit_password(std::string password);
	bool needs_password() const noexcept;

	bool is_active() const noexcept { return m_running; }
	bool is_authenticated() const noexcept { return m_authenticated; }
	bool is_rejected() const noexcept { return m_rejected; }
	// the password goes to another machine in the open (--insecure-ws)
	bool is_unencrypted() const;
	bool is_muted() const noexcept { return m_muted; }
	bool is_dispatcher() const noexcept { return m_role == "dispatcher"; }
	bool has_dispatchers() const noexcept { return m_dispatcher_count > 0; }
	int dispatcher_count() const noexcept { return m_dispatcher_count; }
	bool is_admin_stopped() const noexcept { return m_admin_stopped; }
	bool is_passenger() const noexcept { return m_is_passenger; }
	void set_passenger_mode(bool passenger, TDynamicObject *target = nullptr);
	// whether a session is on, in which a train goes only by driving: the functions of the debug mode which move it elsewhere ask,
	// and the player is told. the server refuses such a move, and after a few disconnects the player
	bool RefuseMove();
	// whether a session is on, in which the game isn't saved: the trains the others drive aren't the scenery's here. the player is told
	bool RefuseSave();
	// whether the switches and signals aren't this player's to change now: they are the dispatchers', whose changes have to reach the
	// others too, so not while the line to the server is down. the dispatcher is told
	bool RefuseSignalChange();
	TDynamicObject *passenger_target() const noexcept { return m_passenger_vehicle; }
	bool is_vehicle_driven_by_remote(TDynamicObject const *v) const;

	std::string const &status_text() const noexcept { return m_status_text; }
	std::vector<remote_player_summary> remote_players_summary() const;
	std::unordered_map<std::string, remote_player> const &RemotePlayers() const { return m_remote_players; }
	void send_chat(std::string const &text);
	void send_dispatcher_event(std::string const &event_name);
	void send_dispatcher_light(std::string const &model_name, int index, float level);
	void send_radio_call(int call_num, int channel, glm::dvec3 const &pos);
	void send_radio_stop(int channel, glm::dvec3 const &pos);
	void send_radio_msg(std::string const &sound_name, int channel, glm::dvec3 const &pos);
	// whether the vehicle is of the consist the player drives here
	bool is_local_vehicle(TDynamicObject const *v) const;
	// the vehicles of the player's consist the server gave to another player
	std::vector<std::string> const &refused_vehicles() const noexcept { return m_refusedVehicles; }
	// the chat and the radio of the player, by the login, aren't taken here until the game is closed; for this player only
	void mute_player(std::string const &login, bool mute);
	bool is_player_muted(std::string const &login) const;
	std::vector<chat_message> const &chat_messages() const noexcept { return m_chat_messages; }
	bool consume_chat_scroll() noexcept;

private:
	mp_client() = default;
	~mp_client();

	void connect_ws();
	void handle_ws_event(ws_event const &ev);
	void handle_json_message(std::string const &text);
	void handle_auth_ok(mp_server_message const &msg);
	void handle_refusal(mp_server_message const &msg);
	void handle_disconnect(ws_event const &ev);
	void handle_consist_rejected(mp_server_message const &msg);
	void handle_rejected(mp_server_message const &msg);
	void handle_player_joined(mp_server_message const &msg);
	void handle_player_left(mp_server_message const &msg);
	void handle_player_consist(mp_server_message const &msg);
	void handle_player_state(mp_server_message const &msg);
	void handle_chat(mp_server_message const &msg);
	void handle_chat_error(mp_server_message const &msg);
	void handle_mute_status(mp_server_message const &msg);
	void handle_role_status(mp_server_message const &msg);
	void handle_dispatcher_presence(mp_server_message const &msg);
	void handle_admin_stop(mp_server_message const &msg);
	void handle_dispatcher_event(mp_server_message const &msg);
	void handle_dispatcher_light(mp_server_message const &msg);
	void handle_dispatcher_ack(mp_server_message const &msg);
	void handle_server_stopping(mp_server_message const &msg);
	void handle_radio(mp_server_message const &msg);
	void hear_radio_call(mp_server_message const &msg, double distance);
	void hear_radio_stop(mp_server_message const &msg, double distance);
	void hear_radio_message(mp_server_message const &msg, double distance);
	// as if the server had: for one which doesn't answer
	void drop_connection(std::string const &reason, std::uint16_t code);
	// whether the server does what it should in time
	void watch_server(double dt);
	void ask_password();
	void hold_stopped_train() const;
	void send(nlohmann::json const &message);
	void add_system_message(std::string text);
	// a line of the log a message from the network leads to: at most so many of them (limits::logRate)
	void log_remote(std::string const &text, bool error = false);
	void show_notice(std::string const &text, float seconds);
	// the other player of this id, made if there's none yet; null for this player, and when there are too many
	remote_player *player_with(std::string const &id, std::string const &login);
	// stops the train of a player who is gone, who may be back soon
	void hold_player(remote_player &rp);
	void forget_players();
	// those who haven't come back in time
	void forget_left_players(double dt);
	void take_states(remote_player &rp, std::vector<remote_vehicle_state> states);
	void set_consist(remote_player &rp, std::vector<remote_vehicle_desc> const &consist);
	void apply_dispatcher_changes();
	void run_dispatcher_change(DispatcherChange const &change);
	void send_auth();
	void send_local_consist_if_changed();
	void send_local_state();
	std::vector<TDynamicObject *> collect_local_consist() const;
	void read_scenery_names();
	std::vector<std::string> sent_names(std::vector<TDynamicObject *> const &consist);

	void send_track_map_if_needed();
	void spawn_remote_consist(remote_player &rp);
	void despawn_remote_consist(remote_player &rp);
	// leaving: the stand-ins the player has no more use for
	void hide_claimed_scenery(remote_player &rp, std::vector<TDynamicObject *> const &leaving);
	// shows those with room where they come back to; the others wait. leaving: the vehicles about to go, which don't stand in the way
	void show_scenery(std::vector<ReturningVehicle> const &vehicles, std::vector<TDynamicObject *> const &leaving = {});
	std::vector<TDynamicObject *> claimed_scenery(remote_player const &rp);
	// where the vehicles of the scenery the player drives stand now
	void remember_scenery(remote_player &rp) const;
	TDynamicObject *take_remote_vehicle(remote_player &rp, std::vector<TDynamicObject *> &previous, remote_vehicle_desc &desc, remote_vehicle_state const &st);
	void give_up_vehicle(remote_player &rp, remote_vehicle_desc &desc) const;
	void park_remote_vehicle(TDynamicObject *v);
	void update_remote_players(double dt);
	void update_remote_player(remote_player &rp, double dt);
	void move_remote_vehicle(remote_player &rp, std::size_t index, double dt);
	void update_collisions(TDynamicObject &v, MotionCheck &motion) const;

	mp_websocket m_ws;
	bool m_running{false};
	bool m_authenticated{false};
	bool m_rejected{false};
	bool m_muted{false};
	bool m_admin_stopped{false};
	bool m_is_passenger{false};
	bool m_need_track_map{false};
	bool m_track_map_sent{false};
	bool m_chat_scroll{false};
	bool m_waiting_password{false};
	int m_dispatcher_count{0};
	std::string m_role{"driver"};
	TDynamicObject *m_passenger_vehicle{nullptr};
	double m_reconnect_timer{0.0};
	double reconnectWait{0.0}; // [s] before the next try
	RetryDelay retryDelay{limits::firstRetrySeconds, limits::longestRetrySeconds};
	int retryAfter{0}; // [s] the server asked to wait
	double silence{0.0}; // [s] since the server was heard from
	bool playing{false}; // the scenery has loaded, the server has been pinged since the login
	std::string busyText; // why the server didn't let the player in now, when it may later; empty when it isn't that
	double m_send_timer{0.0};
	double m_ping_timer{0.0};

	std::string m_player_id;
	std::string sessionToken; // logs the player in again, in place of the password, which isn't kept
	std::string roomEpoch;
	std::string m_status_text;
	std::vector<TDynamicObject const *> m_last_consist_ptrs;
	std::unordered_map<std::string, remote_player> m_remote_players;
	std::vector<chat_message> m_chat_messages;
	DispatcherChanges dispatcherChanges;
	SceneryNames sceneryNames;
	std::vector<std::string> m_refusedVehicles;
	std::vector<ReturningVehicle> waitingScenery; // until there is room for them
	double waitingSceneryTimer{0.0};
	// the vehicles of the other players taken off the tracks, to be used again for one of the same kind
	std::vector<TDynamicObject *> m_vehiclePool;
	int m_spawnedCount{0};
	VehicleBudget m_vehicleBudget;
	RateLimit m_vehicleLimit{limits::vehicleRate};
	RateLimit m_radioCallLimit{limits::radioCallRate};
	RateLimit radioEventLimit{limits::radioCallRate};
	RateLimit m_radioMessageLimit{limits::radioMessageRate};
	RateLimit m_radioStopLimit{limits::radioStopRate};
	RateLimit m_noticeLimit{limits::noticeRate};
	RateLimit m_logLimit{limits::logRate};
	bool playerCollisions{false}; // whether the trains of different players collide, as the server has it
	std::unordered_set<std::string> mutedLogins;
	CutCouplings cutCouplings; // of the vehicles of the scenery hidden here
	std::unordered_set<std::string> m_radioSounds; // the files of the radio messages played
};

} // namespace network
