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

struct RemotePlayer
{
	std::string id;
	std::string login;
	std::vector<RemoteVehicleDescription> consist;
	// those of the consist whose files are here; the type of one that can't be made is emptied
	std::vector<RemoteVehicleDescription> wanted;
	std::vector<TDynamicObject *> vehicles;
	// of the consist before, on the tracks until the vehicles of the new one are made
	std::vector<TDynamicObject *> leaving;
	std::unordered_map<TDynamicObject const *, MotionCheck> motion;
	std::unordered_map<TDynamicObject const *, TrackEvents> trackEvents;
	RateLimit vehicleLimit{limits::playerVehicleRate};
	RateLimit searchLimit{limits::trackSearchRate};
	bool budgetTold{false};
	std::vector<std::string> vehicleNames;
	std::vector<std::string> missingVehicles;
	// the vehicles of this scenery the player drives, hidden here while they do (TDynamicObject::Hide())
	std::vector<TDynamicObject *> shadowedScenery;
	// where those among them stood which the consist now being made may not have any more
	std::vector<ReturningVehicle> leftScenery;
	std::vector<RemotePlacing> placing; // of the vehicles, in their order
	// a vehicle which found no track is spawned again when this runs out
	double respawnDelay{0.0};
	std::vector<RemoteVehicleState> prevState;
	std::vector<RemoteVehicleState> targetState;
	std::vector<RemoteVehicleState> renderedState;
	StateClock clock;
	bool hasState{false};
	bool consistDirty{false};
	bool statesMissing{false}; // of a vehicle of the consist none came yet
	std::optional<double> leftFor; // [s] since the player, or the line to the server, was lost: the train stands and waits
};

struct RemotePlayerSummary
{
	std::string login;
	std::string consistLabel;
	std::vector<std::string> missingVehicles;
	double speedKmh{0.0};
	glm::dvec3 position{0.0, 0.0, 0.0};
	bool hasPosition{false};
};

struct ChatLine
{
	std::string login;
	std::string role;
	std::string text;
	std::string time;
	bool isSystem{false};
};

class SessionClient
{
public:
	static SessionClient &Instance();

	void Start();
	void Stop();
	void Update(double dt);
	void SubmitPassword(std::string password);
	bool NeedsPassword() const noexcept;

	bool IsActive() const noexcept { return running; }
	bool IsAuthenticated() const noexcept { return authenticated; }
	bool IsRejected() const noexcept { return rejected; }
	// the password goes to another machine in the open (--insecure-ws)
	bool IsUnencrypted() const;
	bool IsMuted() const noexcept { return muted; }
	bool IsDispatcher() const noexcept { return role == "dispatcher"; }
	bool HasDispatchers() const noexcept { return dispatcherCount > 0; }
	int DispatcherCount() const noexcept { return dispatcherCount; }
	bool IsAdminStopped() const noexcept { return adminStopped; }
	bool IsPassenger() const noexcept { return riding; }
	void SetPassengerMode(bool passenger, TDynamicObject *target = nullptr);
	// whether a session is on, in which a train goes only by driving: the functions of the debug mode which move it elsewhere ask,
	// and the player is told. the server refuses such a move, and after a few disconnects the player
	bool RefuseMove();
	// whether a session is on, in which the game isn't saved: the trains the others drive aren't the scenery's here. the player is told
	bool RefuseSave();
	// whether the switches and signals aren't this player's to change now: they are the dispatchers', whose changes have to reach the
	// others too, so not while the line to the server is down. the dispatcher is told
	bool RefuseSignalChange();
	TDynamicObject *PassengerTarget() const noexcept { return passengerVehicle; }
	bool IsVehicleDrivenByRemote(TDynamicObject const *v) const;

	std::string const &StatusText() const noexcept { return statusText; }
	std::vector<RemotePlayerSummary> RemotePlayersSummary() const;
	std::unordered_map<std::string, RemotePlayer> const &RemotePlayers() const { return remotePlayers; }
	void SendChat(std::string const &text);
	void SendDispatcherEvent(std::string const &eventName);
	void SendDispatcherLight(std::string const &modelName, int index, float level);
	void SendRadioCall(int callNum, int channel, glm::dvec3 const &pos);
	void SendRadioStop(int channel, glm::dvec3 const &pos);
	void SendRadioMsg(std::string const &soundName, int channel, glm::dvec3 const &pos);
	// whether the vehicle is of the consist the player drives here
	bool IsLocalVehicle(TDynamicObject const *v) const;
	// the vehicles of the player's consist the server gave to another player
	std::vector<std::string> const &RefusedVehicles() const noexcept { return refusedVehicles; }
	// the chat and the radio of the player, by the login, aren't taken here until the game is closed; for this player only
	void MutePlayer(std::string const &login, bool mute);
	bool IsPlayerMuted(std::string const &login) const;
	std::vector<ChatLine> const &ChatMessages() const noexcept { return chatMessages; }
	bool ConsumeChatScroll() noexcept;

private:
	SessionClient() = default;
	~SessionClient();

	void connectWs();
	void handleWsEvent(SocketEvent const &ev);
	void handleJsonMessage(std::string const &text);
	void handleAuthOk(ServerMessage const &msg);
	void handleRefusal(ServerMessage const &msg);
	void handleDisconnect(SocketEvent const &ev);
	void handleConsistRejected(ServerMessage const &msg);
	void handleRejected(ServerMessage const &msg);
	void handlePlayerJoined(ServerMessage const &msg);
	void handlePlayerLeft(ServerMessage const &msg);
	void handlePlayerConsist(ServerMessage const &msg);
	void handlePlayerState(ServerMessage const &msg);
	void handleChat(ServerMessage const &msg);
	void handleChatError(ServerMessage const &msg);
	void handleMuteStatus(ServerMessage const &msg);
	void handleRoleStatus(ServerMessage const &msg);
	void handleDispatcherPresence(ServerMessage const &msg);
	void handleAdminStop(ServerMessage const &msg);
	void handleDispatcherEvent(ServerMessage const &msg);
	void handleDispatcherLight(ServerMessage const &msg);
	void handleDispatcherAck(ServerMessage const &msg);
	void handleServerStopping(ServerMessage const &msg);
	void handleRadio(ServerMessage const &msg);
	void hearRadioCall(ServerMessage const &msg, double distance);
	void hearRadioStop(ServerMessage const &msg, double distance);
	void hearRadioMessage(ServerMessage const &msg, double distance);
	// as if the server had: for one which doesn't answer
	void dropConnection(std::string const &reason, std::uint16_t code);
	// whether the server does what it should in time
	void watchServer(double dt);
	void askPassword();
	void holdStoppedTrain() const;
	void send(nlohmann::json const &message);
	void addSystemMessage(std::string text);
	// a line of the log a message from the network leads to: at most so many of them (limits::logRate)
	void logRemote(std::string const &text, bool error = false);
	void showNotice(std::string const &text, float seconds);
	// the other player of this id, made if there's none yet; null for this player, and when there are too many
	RemotePlayer *playerWith(std::string const &id, std::string const &login);
	// stops the train of a player who is gone, who may be back soon
	void holdPlayer(RemotePlayer &rp);
	void forgetPlayers();
	// those who haven't come back in time
	void forgetLeftPlayers(double dt);
	void takeStates(RemotePlayer &rp, std::vector<RemoteVehicleState> states);
	void setConsist(RemotePlayer &rp, std::vector<RemoteVehicleDescription> const &consist);
	void applyDispatcherChanges();
	void runDispatcherChange(DispatcherChange const &change);
	void sendAuth();
	void sendLocalConsistIfChanged();
	void sendLocalState();
	std::vector<TDynamicObject *> collectLocalConsist() const;
	void readSceneryNames();
	std::vector<std::string> sentNames(std::vector<TDynamicObject *> const &consist);

	void sendTrackMapIfNeeded();
	void spawnRemoteConsist(RemotePlayer &rp);
	void despawnRemoteConsist(RemotePlayer &rp);
	// leaving: the stand-ins the player has no more use for
	void hideClaimedScenery(RemotePlayer &rp, std::vector<TDynamicObject *> const &leaving);
	// shows those with room where they come back to; the others wait. leaving: the vehicles about to go, which don't stand in the way
	void showScenery(std::vector<ReturningVehicle> const &vehicles, std::vector<TDynamicObject *> const &leaving = {});
	std::vector<TDynamicObject *> claimedScenery(RemotePlayer const &rp);
	// where the vehicles of the scenery the player drives stand now
	void rememberScenery(RemotePlayer &rp) const;
	TDynamicObject *takeRemoteVehicle(RemotePlayer &rp, std::vector<TDynamicObject *> &previous, RemoteVehicleDescription &desc, RemoteVehicleState const &st);
	void giveUpVehicle(RemotePlayer &rp, RemoteVehicleDescription &desc) const;
	void parkRemoteVehicle(TDynamicObject *v);
	void updateRemotePlayers(double dt);
	void updateRemotePlayer(RemotePlayer &rp, double dt);
	void moveRemoteVehicle(RemotePlayer &rp, std::size_t index, double dt);
	void updateCollisions(TDynamicObject &v, MotionCheck &motion) const;

	WebSocket socket;
	bool running{false};
	bool authenticated{false};
	bool rejected{false};
	bool muted{false};
	bool adminStopped{false};
	bool riding{false};
	bool needTrackMap{false};
	bool trackMapSent{false};
	bool chatScroll{false};
	bool waitingPassword{false};
	int dispatcherCount{0};
	std::string role{"driver"};
	TDynamicObject *passengerVehicle{nullptr};
	double reconnectTimer{0.0};
	double reconnectWait{0.0}; // [s] before the next try
	RetryDelay retryDelay{limits::firstRetrySeconds, limits::longestRetrySeconds};
	int retryAfter{0}; // [s] the server asked to wait
	double silence{0.0}; // [s] since the server was heard from
	bool playing{false}; // the scenery has loaded, the server has been pinged since the login
	std::string busyText; // why the server didn't let the player in now, when it may later; empty when it isn't that
	double sendTimer{0.0};
	double pingTimer{0.0};

	std::string playerId;
	std::string sessionToken; // logs the player in again, in place of the password, which isn't kept
	std::string roomEpoch;
	std::string statusText;
	std::vector<TDynamicObject const *> sentConsist;
	std::unordered_map<std::string, RemotePlayer> remotePlayers;
	std::vector<ChatLine> chatMessages;
	DispatcherChanges dispatcherChanges;
	SceneryNames sceneryNames;
	std::vector<std::string> refusedVehicles;
	std::vector<ReturningVehicle> waitingScenery; // until there is room for them
	double waitingSceneryTimer{0.0};
	// the vehicles of the other players taken off the tracks, to be used again for one of the same kind
	std::vector<TDynamicObject *> vehiclePool;
	int spawnedCount{0};
	VehicleBudget vehicleBudget;
	RateLimit vehicleLimit{limits::vehicleRate};
	RateLimit radioCallLimit{limits::radioCallRate};
	RateLimit radioEventLimit{limits::radioCallRate};
	RateLimit radioMessageLimit{limits::radioMessageRate};
	RateLimit radioStopLimit{limits::radioStopRate};
	RateLimit noticeLimit{limits::noticeRate};
	RateLimit logLimit{limits::logRate};
	bool playerCollisions{false}; // whether the trains of different players collide, as the server has it
	std::unordered_set<std::string> mutedLogins;
	CutCouplings cutCouplings; // of the vehicles of the scenery hidden here
	std::unordered_set<std::string> radioSounds; // the files of the radio messages played
};

} // namespace network
