#pragma once

#include <cstdint>
#include <glm/glm.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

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
	std::string name;
	std::string track;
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

struct mp_player_snapshot
{
	std::string player_id;
	std::string login;
	std::string role{"driver"};
	std::vector<remote_vehicle_desc> consist;
	std::vector<remote_vehicle_state> state;
};

struct mp_light_entry
{
	std::string model;
	int index{0};
	float level{0.0f};
};

struct mp_server_message
{
	std::string type;
	std::string player_id;
	std::string login;
	std::string role{"driver"};
	std::string scenery;
	std::string reason;
	std::string text;
	std::string time;
	std::string event_name;
	std::string model;
	std::string sound;
	bool muted{false};
	bool active{false};
	bool need_track_map{false};
	int dispatcher_count{0};
	int index{0};
	float level{0.0f};
	int call{3};
	int channel{1};
	glm::dvec3 pos{0.0, 0.0, 0.0};
	std::vector<std::string> synced_events;
	std::vector<mp_light_entry> synced_lights;
	std::vector<std::string> rejected_vehicles;
	std::vector<mp_player_snapshot> players;
	std::vector<remote_vehicle_desc> consist;
	std::vector<remote_vehicle_state> states;
};

std::string ensure_utf8(std::string_view input);
bool is_safe_relative_path(std::string_view path);
bool is_finite_vec3(glm::dvec3 const &v) noexcept;
bool orthonormalize_basis(glm::dvec3 &front, glm::dvec3 &up, glm::dvec3 &left) noexcept;
glm::dvec3 extrapolate_position(glm::dvec3 const &pos, glm::dvec3 const &front, double signed_vel_kmh, double extrap_dt) noexcept;
std::optional<mp_server_message> parse_server_message(std::string_view text);

} // namespace network
