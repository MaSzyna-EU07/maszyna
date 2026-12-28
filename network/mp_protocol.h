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

struct RemoteVehicleDescription
{
	std::string name;
	std::string basedir;
	std::string skin;
	std::string typeName;
	bool reversed{false};
	double length{0.0};

	bool operator==(RemoteVehicleDescription const &) const = default;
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

struct RemoteVehicleState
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
	bool pantFront{false};
	bool pantRear{false};
	int lightsFront{0};
	int lightsRear{0};
	bool highBeam{false};
	bool dimHeadlights{false};
	bool headlightsAOff{false};
	bool headlightsBOff{false};
	int cabActive{0};
	float interiorLight{0.0f};
	bool compartmentLights{false};
	float doorLeft{0.0f};
	float doorRight{0.0f};
	bool doorLeftOpening{false};
	bool doorLeftClosing{false};
	bool doorRightOpening{false};
	bool doorRightClosing{false};
	bool doorLocked{false};
	int horn{0};
	bool converter{false};
	bool compressor{false};
	bool pantComp{false};
	bool brVent{false};
	bool driver{false}; // sits in this vehicle: it sets off the events of the tracks meant for one
};

struct PlayerSnapshot
{
	std::string playerId;
	std::string login;
	std::string role{"driver"};
	std::vector<RemoteVehicleDescription> consist;
	std::vector<RemoteVehicleState> state;
};

struct ServerMessage
{
	std::string type;
	std::string playerId;
	std::string login;
	std::string role{"driver"};
	std::string scenery;
	std::string reason;
	std::string code; // of the reason, for a text of our own; empty from a server which gives none
	std::string text;
	std::string time;
	std::string eventName; // of the dispatcher's event; of a rejected message, the event or the model it was about
	std::string model;
	std::string sound;
	std::string what; // of a rejected message, the type of the one refused
	bool muted{false};
	bool active{false};
	bool needTrackMap{false};
	bool playerCollisions{false}; // whether the trains of different players collide in the session
	int dispatcherCount{0};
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
	std::vector<std::string> rejectedVehicles;
	std::vector<PlayerSnapshot> players;
	std::vector<RemoteVehicleDescription> consist;
	std::vector<RemoteVehicleState> states;
};

// whether the refusal of a login with the code passes by itself, so that it's worth trying again later
bool IsPassingRefusal(std::string_view code);
std::string EnsureUtf8(std::string_view input);
// a text from the network as one line for the player and the log: without control characters, without those that turn the direction
// of the text or aren't drawn, one space for any run of blank ones, at most so many bytes
std::string CleanText(std::string_view text, size_t maxBytes);
// CleanText() of a login. without square brackets, which mark the messages of the system and of the dispatchers in the chat
std::string CleanLogin(std::string_view login);
// a path of a file of the game data below its folder: it can't leave the folder, nor say anything else to the parser it's given to
bool IsSafeRelativePath(std::string_view path);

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

std::optional<ServerAddress> ParseServerAddress(std::string_view text);
bool IsLoopbackHost(std::string_view host);
// whether the connection is made with TLS, which the address alone says: with wss:// it is, with ws:// it isn't, and without either
// it is unless the server is on this machine
bool IsEncrypted(ServerAddress const &address);

// the lights of a model a dispatcher can set (TAnimModel, iMaxNumLights)
constexpr int dispatcherLightCount{8};
bool IsFiniteVec3(glm::dvec3 const &v) noexcept;
bool OrthonormalizeBasis(glm::dvec3 &front, glm::dvec3 &up, glm::dvec3 &left) noexcept;
glm::dvec3 ExtrapolatePosition(glm::dvec3 const &pos, glm::dvec3 const &front, double signedVelKmh, double extrapDt) noexcept;
class StateClock;
// the vehicle as it's drawn on the way from the one state to the other, or past it
RemoteVehicleState DrawnState(RemoteVehicleState const &from, RemoteVehicleState const &to, StateClock const &clock);
// whether a dispatcher may send an event of the name
bool IsDispatcherEventName(std::string_view name);
bool IsAsciiAlnum(unsigned char c) noexcept;
std::optional<ServerMessage> ParseServerMessage(std::string_view text);

} // namespace network
