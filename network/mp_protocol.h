/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <glm/glm.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace network
{

// of the messages, raised with each change after which an older game or server can't take part
constexpr int protocolVersion{2};

struct remote_vehicle_desc
{
	std::string name;
	std::string basedir;
	std::string skin;
	std::string type_name;
	bool reversed{false};
	double length{0.0};

	bool operator==(remote_vehicle_desc const &) const = default;
};

// where an axle of a remote vehicle stands: the track, empty for one without a name, the way of a switch or a crossing it is on
// (TTrackFollower::Path(), negative on a crossing gone the other way), the distance along the path and the direction it faces on it
struct RemoteAxle
{
	std::string track;
	int path{0};
	double distance{0.0};
	double direction{1.0};

	bool operator==(RemoteAxle const &) const = default;
};

struct remote_vehicle_state
{
	std::string name;
	std::string track;
	// none, or both: the front axle (Axle0) and the rear one
	std::vector<RemoteAxle> axles;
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
	bool driver{false}; // sits in this vehicle: it sets off the events of the tracks meant for one
};

struct mp_player_snapshot
{
	std::string player_id;
	std::string login;
	std::string role{"driver"};
	std::vector<remote_vehicle_desc> consist;
	std::vector<remote_vehicle_state> state;
};

struct mp_server_message
{
	std::string type;
	std::string player_id;
	std::string login;
	std::string role{"driver"};
	std::string scenery;
	std::string reason;
	std::string code; // of the reason, for a text of our own; empty from a server which gives none
	std::string text;
	std::string time;
	std::string event_name; // of the dispatcher's event; of a rejected message, the event or the model it was about
	std::string model;
	std::string sound;
	std::string what; // of a rejected message, the type of the one refused
	bool muted{false};
	bool active{false};
	bool need_track_map{false};
	bool playerCollisions{false}; // whether the trains of different players collide in the session
	int dispatcher_count{0};
	int index{0};
	float level{0.0f};
	int call{3};
	int channel{1};
	int retryAfter{0}; // [s] of a refused login, 0 when the server doesn't say
	int protocol{0}; // of the server, see protocolVersion; 0 when it doesn't say
	std::string epoch; // of the room: another one when the server began the room anew, with the numbers of the changes from the start
	std::string token; // logs the player in again after a lost connection, instead of the password
	// the number the server gave a dispatcher's event or light, 0 if none
	std::int64_t seq{0};
	glm::dvec3 pos{0.0, 0.0, 0.0};
	std::vector<std::string> rejected_vehicles;
	std::vector<mp_player_snapshot> players;
	std::vector<remote_vehicle_desc> consist;
	std::vector<remote_vehicle_state> states;
};

// whether the refusal of a login with the code passes by itself, so that it's worth trying again later
bool IsPassingRefusal(std::string_view code);
std::string ensure_utf8(std::string_view input);
// a text from the network as one line for the player and the log: without control characters, without those that turn the direction
// of the text or aren't drawn, one space for any run of blank ones, at most so many bytes
std::string clean_text(std::string_view text, size_t max_bytes);
// clean_text() of a login. without square brackets, which mark the messages of the system and of the dispatchers in the chat
std::string clean_login(std::string_view login);
// a path of a file of the game data below its folder: it can't leave the folder, nor say anything else to the parser it's given to
bool is_safe_relative_path(std::string_view path);

enum class ServerScheme
{
	none,
	ws,
	wss
};

// a server as given with --ip: [ws://|wss://]host[:port], an IPv6 address with a port or a scheme in []
struct ServerAddress
{
	ServerScheme scheme{ServerScheme::none};
	std::string host;
	std::optional<uint16_t> port;
};

std::optional<ServerAddress> parse_server_address(std::string_view text);
bool is_loopback_host(std::string_view host);
// whether the connection is made with TLS, which the address alone says: with wss:// it is, with ws:// it isn't, and without either
// it is unless the server is on this machine
bool IsEncrypted(ServerAddress const &address);

// the lights of a model a dispatcher can set (TAnimModel, iMaxNumLights)
constexpr int dispatcherLightCount{8};
bool is_finite_vec3(glm::dvec3 const &v) noexcept;
bool orthonormalize_basis(glm::dvec3 &front, glm::dvec3 &up, glm::dvec3 &left) noexcept;
glm::dvec3 extrapolate_position(glm::dvec3 const &pos, glm::dvec3 const &front, double signed_vel_kmh, double extrap_dt) noexcept;
class StateClock;
// the vehicle as it's drawn on the way from the one state to the other, or past it
remote_vehicle_state DrawnState(remote_vehicle_state const &from, remote_vehicle_state const &to, StateClock const &clock);
// whether a dispatcher may send an event of the name
bool IsDispatcherEventName(std::string_view name);
bool IsAsciiAlnum(unsigned char c) noexcept;
std::optional<mp_server_message> parse_server_message(std::string_view text);

} // namespace network
