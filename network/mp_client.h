#pragma once

#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include "network/mp_websocket.h"

class TDynamicObject;

namespace network
{

struct remote_vehicle_desc
{
	std::string name;
	std::string basedir;
	std::string skin;
	std::string type_name;
	bool reversed{false};
	double length{0.0};
};

struct remote_vehicle_state
{
	glm::dvec3 pos{0.0, 0.0, 0.0};
	glm::dvec3 front{0.0, 0.0, 1.0};
	glm::dvec3 up{0.0, 1.0, 0.0};
	glm::dvec3 left{1.0, 0.0, 0.0};
	double vel{0.0};
	bool pant_front{false};
	bool pant_rear{false};
	int lights_front{0};
	int lights_rear{0};
	bool high_beam{false};
	bool dim_headlights{false};
	bool headlights_a_off{false};
	bool headlights_b_off{false};
	int cab_active{0};
	float interior_light{0.0f};
	bool compartment_lights{false};
	float door_left{0.0f};
	float door_right{0.0f};
	bool door_left_opening{false};
	bool door_left_closing{false};
	bool door_right_opening{false};
	bool door_right_closing{false};
	bool door_locked{false};
	int horn{0};
	bool converter{false};
	bool compressor{false};
	bool pant_comp{false};
	bool br_vent{false};
};

struct remote_player
{
	std::string id;
	std::string login;
	std::vector<remote_vehicle_desc> consist;
	std::vector<TDynamicObject *> vehicles;
	std::vector<remote_vehicle_state> prev_state;
	std::vector<remote_vehicle_state> target_state;
	double interp_elapsed{0.0};
	double interp_duration{0.05};
	double time_since_packet{0.0};
	bool has_state{false};
};

struct remote_player_summary
{
	std::string login;
	std::string consist_label;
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

	bool is_active() const noexcept { return m_running; }
	bool is_authenticated() const noexcept { return m_authenticated; }
	bool is_muted() const noexcept { return m_muted; }
	bool is_dispatcher() const noexcept { return m_role == "dispatcher"; }
	bool has_dispatchers() const noexcept { return m_dispatcher_count > 0; }
	int dispatcher_count() const noexcept { return m_dispatcher_count; }
	bool is_admin_stopped() const noexcept { return m_admin_stopped; }
	bool is_passenger() const noexcept { return m_is_passenger; }
	void set_passenger_mode(bool passenger, TDynamicObject *target = nullptr);
	TDynamicObject *passenger_target() const noexcept { return m_passenger_vehicle; }
	bool is_vehicle_driven_by_remote(TDynamicObject const *v) const;

	std::string const &status_text() const noexcept { return m_status_text; }
	std::vector<remote_player_summary> remote_players_summary() const;
	void send_chat(std::string const &text);
	void send_dispatcher_event(std::string const &event_name);
	void send_dispatcher_light(std::string const &model_name, int index, float level);
	void send_radio_call(int call_num, int channel, glm::dvec3 const &pos);
	void send_radio_stop(int channel, glm::dvec3 const &pos);
	void send_radio_msg(std::string const &sound_name, int channel, glm::dvec3 const &pos);
	std::vector<chat_message> const &chat_messages() const noexcept { return m_chat_messages; }
	bool consume_chat_scroll() noexcept;

private:
	mp_client() = default;
	~mp_client();

	void handle_ws_event(ws_event const &ev);
	void handle_json_message(std::string const &text);
	void send_auth();
	void send_local_consist_if_changed();
	void send_local_state();
	std::vector<TDynamicObject *> collect_local_consist() const;

	void send_track_map_if_needed();
	void spawn_remote_consist(remote_player &rp);
	void despawn_remote_consist(remote_player &rp);
	void update_remote_players(double dt);
	void apply_vehicle_state(TDynamicObject *v, remote_vehicle_state const &st) const;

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
	int m_dispatcher_count{0};
	std::string m_role{"driver"};
	TDynamicObject *m_passenger_vehicle{nullptr};
	double m_reconnect_timer{0.0};
	double m_send_timer{0.0};
	double m_ping_timer{0.0};

	std::string m_player_id;
	std::string m_status_text{"Rozlaczono"};
	std::vector<TDynamicObject const *> m_last_consist_ptrs;
	std::unordered_map<std::string, remote_player> m_remote_players;
	std::vector<chat_message> m_chat_messages;
};

} // namespace network
