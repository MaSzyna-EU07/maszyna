# Multiplayer Architecture & Design

This document describes the architecture of the client-server multiplayer (`network/mp_client.*`, `network/mp_tracks.*`, `network/mp_protocol.*`, `network/mp_websocket.*`, the server in `network/server/`), how it relates to the existing `network/*` (`network.server` / `network.client`) layer, and the ownership model for simulation state.

## 0. Running it

One program is the game, the server and the panel of the administrators.

| Command | What it does |
| :--- | :--- |
| `eu07 --host 127.0.0.1 --port 42400` | The server, without a window: only the console. `--host` takes the address of an interface of the machine (`0.0.0.0` or `::` for all). |
| `eu07 --ip 127.0.0.1 --port 42400` | The game. It opens with a screen to give the login and the password in and to choose the scenery and the train from lists, or no train for an observer or a dispatcher. |
| `eu07 --ip 127.0.0.1 --port 42400 --admin` | The panel of the administrators: the sessions with a map and the chat, the players, the accounts, the administrators. |

Options of the server:

- `--port <port>`: 42400 without it.
- `--data <folder>`: where the accounts are, `mp_server` in the working folder without it.
- `--player-collisions`: the trains of the players collide with each other.
- `--behind-proxy`: the address of a player is the last one of `X-Forwarded-For`, which a proxy on the same machine writes. Never give it without one.

Any other option stops the server with a message. SIGINT, SIGTERM or Ctrl+C ends it: the players are told and try to come back by themselves.

Options of the game and of the panel, all of them needing `--ip`:

- `--ip <address>`: also `ws://address` or `wss://address`. An address without a scheme is `wss://`, but `ws://` for this machine. A server in the local network or a VPN needs neither a domain nor a certificate: `--ip ws://192.168.0.10`, `--ip 192.168.0.10 --insecure-ws`, or the box "Connect without encryption" on the first screen.
- `--port <port>`, `--login <login>`.
- `--pass-file <file>`: the password is its first line. The variable `EU07_MP_PASS` does the same. There is no option with the password itself, as other programs can read the command line.
- `--insecure-ws`: agrees to a connection without encryption to another machine, and takes an address without a scheme for `ws://`; without it the player has to tick it on the screen. An address with `wss://` is always encrypted.
- `-s` and `-v` choose the scenery and the vehicle on the screen. With the login and the password given too, the game connects at once.

A new server has no administrator, and writes a setup code to its console. The first administrator is made with it in the panel ("Create the first administrator of a new server"), or without the panel by `EU07_MP_ADMIN_LOGIN` and `EU07_MP_ADMIN_PASS` in the environment of the first start. The administrators make the accounts of the players.

## 1. Relation to the Existing `network/*` Layer

MaSzyna already contains a command-step / lockstep network layer (`network::manager`, `network.server`, `network.client`) designed for deterministic lockstep simulation across peers.

The multiplayer subsystem (`network::SessionClient`) uses a **distributed-authority / player-owned physics** model over WebSocket (`ws://` / `wss://`):
- **Single-player / lockstep unaffected:** When `--ip` is not provided (`Global.multiplayer.enabled == false`), `SessionClient` does not connect, allocates no sockets or background threads, and the simulator runs as it does without this subsystem. The texts of a session are in `lang/multiplayer_<language>.po`, read only with `--ip`.
- **Mutual exclusion:** `network::SessionClient` and the legacy `network.server` / `network.client` lockstep layer are mutually exclusive. If `Global.multiplayer.enabled` is true, `network.server` and `network.client` stay off: `--ip` turns off both, also when `eu07.ini` sets them, and says so in the log.

## 2. State Ownership Model

| Domain | Owner | Details |
| :--- | :--- | :--- |
| **Local Player Train** | Local Client | Each connected player simulates their own consist locally (physics, cab controls, brakes, couplers, traction). The client sends consist composition on change and vehicle state snapshots at 20 Hz, also while the player rides as a passenger in another train. The functions of the debug mode that move a train elsewhere (Ctrl+[ and Ctrl+], `dynamicmove`, `consistteleport`) are refused in a session with a message, as the server would take the move for cheating. The boost (Ctrl+Tab) stays: it changes the speed of the train, which is sent as it is. |
| **Remote Player Trains** | Remote Owner (relayed by Server) | Remote consists are spawned on the client as `isRemote` vehicles. Their physics (`UpdateForce`, `FastUpdate`, `Update`) are skipped locally; transforms and auxiliary states (pantographs, lights, doors, horn, signed velocity) are interpolated and extrapolated from server-validated snapshots. Each vehicle of a snapshot carries the track, the way of a switch (`TTrackFollower::Path()`), the distance along the track and the direction of its two axles (`axles`, front axle first). The client puts each axle there with `TTrackFollower::Place()`, which counts the axle in and out of the track sections without setting off events or throwing switches, and sets the vehicle's physical position from it, so axle counters, track occupancy, signals, couplers and the collision checks see the remote train where it is drawn. A new vehicle is put on its first track with both axles inside it (`TDynamicObject::PlaceInside()`), so a vehicle longer than the track throws no switch behind its end. The client uses `axles` only within 5 m of the vehicle's `pos`. A track without a name (or with one that isn't plain ASCII, which another machine may write otherwise) is sent as an empty string. The other clients find it by the place of the vehicle (`network/mp_tracks.cpp`): the unnamed track on which the axles come out where `pos`, `front` and the distance of the axles say. They look first at the tracks the axles were on and those joined to them, then at all within 25 m, at most 64 times a second for a player. A way of a crossing gone the other way is negative. Without usable `axles` the client looks for the nearest track within 25 m of the vehicle, and hides the vehicle where there is none. Remote trains move with the drawn frames: `physics.fixedstep` stays on in a session, and its render poses skip remote vehicles (`simulation/renderposes.cpp`). |
| **Vehicle Ownership & Scenery Vehicles** | Server + Local Client | The server tracks claimed vehicle names per room. Two players cannot claim the same scenery vehicle simultaneously. A name found several times in the scenery, or none, gets a number in the order of the scenery, the same in every game (`tme544242#2`, `network/mp_names.*`); for that the whole scenery is loaded, so `world.regions` is off in a session. The scenery vehicles a remote player drives are hidden on the other clients, with their driver, lights and places kept, and come back when the player leaves or takes another train. They are hidden only when they are vehicles of at most eight trains (`limits::claimedTrains`) of the client's own scenery, so that nobody hides the whole of it by naming its vehicles. What stays of these trains is uncoupled from them, and coupled again in the same way once they are back, if both vehicles stand where they stood and nothing else was coupled there (`vehicle/dynamic/cutcouplings.*`). |
| **Events of the Tracks** | Every Client | The train of another player sets off the events of the tracks it goes over (`event0` .. `eventall2`) here as in its player's game (`network::TrackEvents`): a probe goes along the tracks from where the vehicle stood to where it is, so short tracks between two states aren't missed. `driver` in the state of a vehicle says where the player sits, for the events only a vehicle with a driver sets off. A jump of more than 100 m sets off nothing between its ends, and a train waiting for a lost player nothing at all. |
| **Players who are gone** | Local Client | The train of a player who left stands for 10 s, so that it doesn't vanish and appear again when the player comes back at once, and those of all for 20 s after the line to the server dropped. Meanwhile nothing collides with them and they set off no events. |
| **Collisions between Players** | Server (option `--player-collisions`, off by default) | `auth_ok` carries `playerCollisions`, and the chat tells the player at the login which it is. Off (also when the field is missing or isn't a boolean), the vehicles of the other players take part in no collision, road contact or derailment here, so the trains pass through each other. They still occupy their track sections. On, see "Collisions" in section 4. |
| **Muting** | Local Client | In the list of the players (the driving aid panel) a player can be muted: their chat, radio calls, radio messages and Radio-Stop are then ignored in this game only. It goes by the login, so it holds when they come back, and lasts until the game is closed. Nothing is sent to the server. |
| **Signals, Switches & Dispatcher State** | Server (Canonical Room State) | When one or more dispatchers (`role == "dispatcher"`) are connected to a room, switch/signal UI actions on non-dispatchers are locked. Dispatcher events (`queueevent`) and light overrides (`setlight`) are validated (event names without `%`, light indices 0..7) and numbered by the server: every relayed `dispatcher_event` and `dispatcher_light` carries an increasing `seq`. The server keeps the last 4096 events of a room in order and the latest level of each light, whether or not a dispatcher is online. A room without players is kept for 5 minutes with them, for the players whose lines dropped together. A client sends the highest `seq` it has applied as `last_seq` in `auth`; after the login the server sends the logged events and stored lights numbered above it, in order, as ordinary `dispatcher_event` / `dispatcher_light` messages (all it has when the log no longer reaches back that far). The client keeps them queued until the scenery is loaded, so changes made during the loading or while it was away are applied once and in order. A dispatcher's own change runs at once; when the server numbered one of another dispatcher before it, it runs again in its place, so that all games end with the same switches (`network::DispatcherChanges`). |
| **Radio Calls** | Every Client | What a radio call sets off in the scenery (its receivers) happens in every game, whoever hears it. Only the players near, on the same channel and with the radio on hear a call. **Radio-Stop** works the same way, as in reality: it stops the trains in reach tuned to the channel it was sent on. One sent on R1 doesn't stop a train on R2. |
| **Simulation Clock & Weather** | Local Client (not synced) | The clock is not synchronised between the players: each client runs its own clock and frame timer (`Timer::GetDeltaRenderTime()`), and pause stays local, so the players can see different hours. The time can't be accelerated in a session: the client keeps it at normal speed, as the server refuses a train that moves faster than it says. Packet timestamps (`t`) are monotonic client/server millisecond ticks used solely for interpolation duration clamping and latency ping/pong. |
| **Random Seed** | Local Client | Derived per-vehicle and per-scenery locally; not synchronized across clients because remote trains are state-driven rather than lockstep-simulated. |
| **AI Traffic** | Local Client (not synced) | The AI trains of the scenery run in each game on their own, so the players may see them in different places, with different signals and sections occupied. A player can hand their own train to the AI and take it back (`Shift+Q`, `Q`) as in single player; it goes on being sent. The AI can't take a vehicle another player drives. |

## 3. Protocol, Security & Transport

- **Transport:** WebSocket (RFC 6455) over TLS (`wss://`) with certificate verification, or `ws://`. To another machine `ws://` needs the agreement of the player (`--insecure-ws`, or a box to tick beside the password), and the game warns that others can read the password. On Windows the client uses WinHTTP. On Linux and macOS it uses the system's libcurl, loaded at run time like the editor's downloads, so the game isn't linked with it and still starts without it; `wss://` is then refused with a message saying what to install. The certificate and the host name are always checked, against the certificates of the system (or the file named by `SSL_CERT_FILE`), with TLS 1.2 or newer. On Linux and macOS the client connects directly, without a proxy. Credentials are never passed via `--pass` on the command line in production; they are read from `--pass-file`, `EU07_MP_PASS`, or entered on the first screen.
- **Validation:** All incoming JSON messages are validated against strict per-message schemas in `network/mp_protocol.*` (client) and `network/server/clientmessage.*` (server). Invalid types, non-finite numbers, degenerate orientation vectors, or unsafe relative paths (`..`, absolute paths, NUL bytes) are rejected before reaching simulation or filesystem APIs.
- **Rate budgets:** each kind of message has a budget per connection: so many at once, then so many a second. A `consist` over it is kept (the latest one) and relayed once the budget allows. A `state` over it isn't relayed and nobody is told, but it counts as the place of the train: after a stall of the network many come at once, and nobody needs the old ones. Any other message over its budget is refused, and the sender gets `{"type":"rejected","what":"<type>","reason":"rate"}` (once per type and second).
- **States sent on:** flags that are off, numbers that are 0 (except `vel`) and an empty `track` are left out, and a client takes a missing field for off or 0. A player gets the states of the trains within 3 km of their own as they come and those of trains further away 5 times a second, which the client draws as smoothly (`network::StateClock`). Until the client's first message after the login the server takes its scenery for still loading and sends the states once a second; the client sends a `ping` with the first frame of the simulation, which counts, so an observer without a train gets the states in full too.
- **Refusals:** the reasons of `rejected` are `rate` (over the budget), `movement` (a `state` the train couldn't have reached), `position` (a radio message from where the player's train isn't) and `vehicles` (a `consist` with more new vehicles than an account may show in a time; the server relays it by itself later).
- **Version:** `auth` carries `protocol`, and a server with another one refuses it with the code `protocol_mismatch`. The number is `network::protocolVersion`.
- **Coming back:** `auth_ok` carries a token, good once and for 15 minutes after the line dropped (as long as the server still has the player connected, that time hasn't begun), with which the client logs in again without the password; the client forgets the password once it is in. `epoch` numbers the runs of a room: when it changed (the server was started again) the client applies the state of the room from its beginning.
- **Administrators:** the panel logs in on the same port with `admin_auth` (or `admin_setup` with the setup code) and sends `admin` requests, each answered by an `admin_result` with a `code`, empty when it was done.
- **Codes:** `auth_error`, `kicked`, `consist_rejected` and `chat_error` carry a stable `code` beside the `reason` (`network/mp_texts.*`). The client shows its own text for a code it knows, in the language of the player, and the cleaned `reason` for another one. After a refusal that passes (`room_full`, `server_full`, `too_many_attempts` and the like) it tries again by itself, later each time and not before the `retryAfter` of the server; after `bad_credentials` it asks for the password again, and every other refused login is final.

## 4. Security model

The server doesn't simulate the scenery. It decides who is connected, who they are, which vehicles each of them holds and what may pass, and it takes every message for possibly false. All the limits named here are in `network/server/serverlimits.h` and `network/mp_limits.h`.

### Who it has to hold up against

| Who | What they can reach |
| :--- | :--- |
| Anyone who can connect to the port of the game | The TLS and WebSocket handshake and the login. Nothing else is answered before the login. |
| A web page open in somebody's browser | The same port, with the address of that person. |
| A player | The room of the scenery given at the login: their own consist, its state, chat and radio. |
| A dispatcher | The same, and the events and lights of that room. |
| An administrator | Everything: the accounts, the players connected, the other administrators. |
| Someone on the way between the player and the server | Everything over `ws://`; with TLS only that there is a connection. |

### What the server enforces

- **Identity and roles.** Who sent a message, in which room and with which role comes from the session, never from the message. Only a dispatcher's events and lights are taken, and only for the dispatcher's own room. Accounts are made by an administrator; a login is in Latin letters, can't be a name of the server or the staff, and can't look like another account's. An account has one session.
- **Vehicles.** A vehicle of the scenery belongs to one player at a time, and only the states of vehicles the player holds are passed on. The number of vehicles in a consist, in a room and of new ones an account shows in a time is limited, as every other client has to load them; a consist with too many new ones waits until the account may show them.
- **Movement.** The vehicles of a player are one train (next to each other, or as far apart as the vehicles of the train which the player was refused hold them), and it moves no further than its reported speed (at most 500 km/h) takes it in the time the server measured, both kept for the account also over a new connection, with room for lag: a silence of up to 45 s is made up for, also when the train sped up in it. A state that doesn't fit isn't passed on and the player is told. Vehicles with new names don't make a new train of one which has just moved, and only a new place now and then is taken for an account. A single jump is accepted after 2 s, as the place a train was moved to; more than 3 in 5 minutes disconnect the player and keep the account out for 5 minutes. So a session doesn't allow the time acceleration or repeated moves of the train of the debugging mode. Another train may start anywhere after a change of the consist.
- **Radio.** Radio calls, messages and Radio-Stop are passed on only from near the player's own train.
- **Contents.** Unknown fields are dropped, numbers have to be finite and in range, and strings lose control and invisible characters and are cut by their length in bytes. Names that become paths on the clients can't leave the folder, name a drive or a device of Windows, or end with a dot or a space. What comes from outside can't start a new line in the log.
- **Resources.** There are limits on connections in all and per address (IPv6 by /64), on the time for the handshakes, the headers and the login, on the size of headers and messages, on messages per account and bytes per connection (the pings and pongs of the WebSocket among them), on rooms and players, and on what waits for a slow receiver. A connection that answers no ping for 30 to 45 s is ended. Password checks run a few at a time, and an error in one connection doesn't touch the others.
- **Logins.** Attempts that failed or haven't ended are limited per address, and failures per account and address; logins that succeed don't count. Nobody is locked out for good by the guesses of others: the waits grow with the wrong passwords and end by themselves, and an address the account logged in from before doesn't wait for guesses made elsewhere, and the right token or setup code is taken whatever the guesses of others. An unknown login is answered like a wrong password, in the same time.
- **Browsers.** The game never sends `Origin` and browsers always do, so a WebSocket with one is refused.
- **Transport.** The server itself speaks only `ws://`, and warns about it when it listens beyond the loopback. TLS comes from a proxy in front of it. It protects a login against being read, recorded and sent again; over `ws://` nothing does.
- **Administrators.** Every request but the login needs a connection logged in as an administrator, which ends after 12 hours, by a changed password or by the deletion of the account. The first administrator needs the setup code from the console, which is made anew with each start and is gone once there is an administrator. The changes made are logged with the login of the administrator.
- **Log.** It is written on a thread of its own, so a console which is paused, or reads slowly, doesn't stop the server; what doesn't fit into the queue is dropped and counted.
- **Restarts.** `sessions.json` keeps the tokens of the lost connections, as digests, with the addresses the accounts logged in from, so the players come back by themselves after a restart of the server.
- **Files.** The accounts are written whole or not at all, are readable only by the user of the server (on Windows the rights of the folder decide), and hold salted scrypt hashes. A damaged file stops the start instead of being written over.

### What the client enforces

The client takes the server for possibly false too. All its limits are in `network/mp_limits.h`.

- **Messages.** Size, depth and number of values are limited before memory is taken, and so is what waits for the game. Above that the connection is closed.
- **Files.** The names of vehicles, skins and sounds are ASCII letters, digits and a few signs, and can't lead out of `dynamic/` and `sounds/`. Only files the player already has are opened.
- **Vehicles.** A limited number is made in a session, spread over the frames. The first 64 of each player are always made; the rest is shared, and no player gets more than a quarter of it.
- **The name of the server** is looked up on a thread nothing waits for, at most four at once.
- **Collisions.** Without `--player-collisions` there are none between players. With it on, a vehicle of another player takes part in them only after it moved for 3 s as its speed says, on the track where it is drawn, and with nothing standing there. So one that appears in a train or jumps into it doesn't derail it. Nothing can be coupled to it either way.
- **Tracks.** The places of the axles are taken only where the vehicle is drawn, and the searches for a track are limited in number and reach.
- **Dispatcher and radio.** Only the events and signal lights of the map can be set off. Radio calls, messages and Radio-Stop are limited in number, and a muted player has none of them.
- **Texts** from the network lose control and invisible characters, and nobody can pass for the server or the dispatcher in the chat.
- **Connection.** The certificate and the name of the server are always checked, and redirects aren't followed.

### What they can't check or stop

- **The scenery.** The server doesn't know the tracks, signals and vehicles of a scenery. A changed client can drive past signals, through other trains and off the tracks at a believable speed, name axles on tracks its train isn't on, name parked vehicles as its own, report false lights or doors, or send a false map of the tracks to the panel. The clients check what they can against their own scenery.
- **A dispatcher** can set every switch and signal of the room, and **an administrator** can do everything. Give these roles to people you trust.
- **Ramming**, with `--player-collisions`. A changed client that drives into another player's train steadily, at a believable speed, derails it as a real collision would. Also with it off a Radio-Stop from nearby still stops a train now and then.
- **What people say** in the chat. A player can mute another one for themselves, and an administrator can mute or disconnect a player, or delete the account.
- **A flood of traffic** that fills the line or the table of connections of the system. That needs a firewall, a proxy or the hosting provider in front. The same goes for an attacker with very many addresses, who can keep taking up the places for connections that haven't logged in.
- **A stolen password**, or a machine that somebody else controls: there is no second factor.

### Running it safely

1. For players from other networks leave the server on `127.0.0.1` with `--behind-proxy`, and put a proxy with TLS (nginx, Caddy, HAProxy) in front of it on the same machine, which passes the WebSocket on and writes `X-Forwarded-For`, which is taken only from this machine. The players then connect with `--ip wss://<name>`. Never let players connect over `ws://` through a network you don't trust.
2. Reach the panel through the same TLS, or through SSH or a VPN.
3. Run the server as a user of its own, not as root or an administrator, who can write only to the folder of `--data`, and let something start it again when it ends.
4. Open only the port of the proxy in the firewall and limit new connections per address there too.
5. Choose a long password for the first administrator, and take `EU07_MP_ADMIN_PASS` out of the environment once the account exists.
6. Back up the folder of `--data` where others can't read it.

## 5. Known limits

- The game isn't saved in a session, by the autosave and the menu neither, and no saved game is loaded in it: the trains of the others are away from the scenery, so they would be missing in the save.
- A scenery can't be unloaded. When a session ends for good while the scenery loads, the login screen offers to start the game again rather than to connect. Refused before the loading began, the player just logs in again.
- While the line to the server is down, a dispatcher can't change the switches and signals: the change would stay in their own game.
- A player who joins later sees the wagons which others left elsewhere where the scenery has them: the server keeps no places of vehicles nobody drives.
- A vehicle of another player whose files aren't here isn't drawn, and its track shows free. The list of the players tells which one is missing.
- An event of a track which asks the train for its timetable, or gives its driver a command, finds no driver in a train of another player. What it does then holds for the game of that player only.
- The loads of the vehicles aren't sent: the train of another player is drawn empty.
- A train of more than 64 vehicles is shown to the others up to its 64th one, and the player is told.
- A session loads the whole scenery (`world.regions` is off).
- The AI trains, the clock and the weather aren't shared (section 2).
- The server has no scenery data, so it can't check a route or a signal ("What they can't check or stop").
