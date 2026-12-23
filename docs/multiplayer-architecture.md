# Multiplayer Architecture & Design

This document describes the architecture of the client-server multiplayer (`network/mp_client.*`, `network/mp_websocket.*`, `server/`), how it relates to the existing `network/*` (`network.server` / `network.client`) layer, and the ownership model for simulation state.

## 1. Relation to the Existing `network/*` Layer

MaSzyna already contains a command-step / lockstep network layer (`network::manager`, `network.server`, `network.client`) designed for deterministic lockstep simulation across peers.

The multiplayer subsystem (`network::mp_client`) uses a **distributed-authority / player-owned physics** model over WebSocket (`ws://` / `wss://`):
- **Single-player / lockstep unaffected:** When `--host` is not provided (`Global.multiplayer.enabled == false`), `mp_client` does not connect, allocates no sockets or background threads, and the simulator runs identically to `master`.
- **Mutual exclusion:** `network::mp_client` and the legacy `network.server` / `network.client` lockstep layer are mutually exclusive. If `Global.multiplayer.enabled` is true, `network.server` and `network.client` stay off: `--host` turns off both, also when `eu07.ini` sets them, and says so in the log.

## 2. State Ownership Model

| Domain | Owner | Details |
| :--- | :--- | :--- |
| **Local Player Train** | Local Client | Each connected player simulates their own consist locally (physics, cab controls, brakes, couplers, traction). The client sends consist composition on change and vehicle state snapshots at 20 Hz. |
| **Remote Player Trains** | Remote Owner (relayed by Server) | Remote consists are spawned on the client as `is_remote_mp` vehicles. Their physics (`UpdateForce`, `FastUpdate`, `Update`) are skipped locally; transforms and auxiliary states (pantographs, lights, doors, horn, signed velocity) are interpolated and extrapolated from server-validated snapshots. Each vehicle of a snapshot carries the track, the way of a switch (`TTrackFollower::Path()`), the distance along the track and the direction of its two axles (`axles`, front axle first). The client puts each axle there with `TTrackFollower::Place()`, which counts the axle in and out of the track sections without setting off events or throwing switches, and sets the vehicle's physical position from it, so axle counters, track occupancy, signals, couplers and the collision checks see the remote train where it is drawn. The client uses `axles` only within 5 m of the vehicle's `pos`. Without them, or when a track isn't found, it looks for a track within 25 m of the vehicle, and hides the vehicle where there is none. Remote trains move with the drawn frames: `physics.fixedstep` stays on in a session, and its render poses skip remote vehicles (`simulation/renderposes.cpp`). |
| **Vehicle Ownership & Scenery Vehicles** | Server + Local Client | The server tracks claimed vehicle names per room. Two players cannot claim the same scenery vehicle simultaneously. The scenery vehicles a remote player drives are hidden on the other clients, with their driver, lights and places kept, and come back when the player leaves or takes another train. They are hidden only when they are one coupled consist in the client's own scenery. |
| **Signals, Switches & Dispatcher State** | Server (Canonical Room State) | When one or more dispatchers (`role == "dispatcher"`) are connected to a room, switch/signal UI actions on non-dispatchers are locked. Dispatcher events (`queueevent`) and light overrides (`setlight`) are validated (event names without `%`, light indices 0..7) and numbered by the server: every relayed `dispatcher_event` and `dispatcher_light` carries an increasing `seq`. The server keeps the last 4096 events of a room in order and the latest level of each light, whether or not a dispatcher is online. A client sends the highest `seq` it has applied as `last_seq` in `auth`; after the login the server sends the logged events and stored lights numbered above it, in order, as ordinary `dispatcher_event` / `dispatcher_light` messages (all it has when the log no longer reaches back that far). The client keeps them queued until the scenery is loaded, so changes made during the loading or while it was away are applied once and in order. |
| **Simulation Clock & Weather** | Local Client (not synced) | The clock is not synchronised between the players: each client runs its own clock and frame timer (`Timer::GetDeltaRenderTime()`), and pause stays local, so the players can see different hours. The time can't be accelerated in a session: the client keeps it at normal speed, as the server refuses a train that moves faster than it says. Packet timestamps (`t`) are monotonic client/server millisecond ticks used solely for interpolation duration clamping and latency ping/pong. |
| **Random Seed** | Local Client | Derived per-vehicle and per-scenery locally; not synchronized across clients because remote trains are state-driven rather than lockstep-simulated. |
| **AI Traffic (`Shift+Q`)** | Local Client | AI (`TController`) can be toggled with `Shift+Q` on non-player, non-remote trains in the scenery. As soon as a player connects and claims/loads their own consist, any AI controller on the player's train is disabled (and any replaced AI train is removed) so the player has exclusive control. |

## 3. Protocol, Security & Transport

- **Transport:** WebSocket (RFC 6455) over TLS (`wss://`) with certificate verification, or `ws://`. To another machine `ws://` needs `--insecure-ws` as well, or the game doesn't start, and it warns that others can read the password. On Windows the client uses WinHTTP and always supports `wss://`; on Linux and macOS only builds configured with the CMake option `WITH_MULTIPLAYER_OPENSSL=ON` do (off by default, so the packaged builds don't need the system's OpenSSL). Credentials are never passed via `--pass` on the command line in production; they are read from `--pass-file`, `EU07_MP_PASS`, or entered in-game.
- **Validation:** All incoming JSON messages are validated against strict per-message schemas in `network/mp_protocol.*` (client) and `server/src/protocol.js` (server). Invalid types, non-finite numbers, degenerate orientation vectors, or unsafe relative paths (`..`, absolute paths, NUL bytes) are rejected before reaching simulation or filesystem APIs.
- **Rate budgets:** each kind of message has a budget per second and connection. A `consist` over its budget is kept (the latest one) and relayed once the budget allows; any other message over its budget is refused, and the sender gets `{"type":"rejected","what":"<type>","reason":"rate"}` (once per type and second).
- **Refusals:** the reasons of `rejected` are `rate` (over the budget), `movement` (a `state` the train couldn't have reached), `position` (a radio message from where the player's train isn't) and `vehicles` (a `consist` with more new vehicles than an account may show in a time).

## 4. Security model

The server doesn't simulate the scenery. It decides who is connected, who they are, which vehicles each of them holds and what may pass, and it takes every message for possibly false. All the limits named here are in `server/src/limits.js`.

### Who it has to hold up against

| Who | What they can reach |
| :--- | :--- |
| Anyone who can connect to the port of the game | The TLS and WebSocket handshake and the login. Nothing else is answered before the login. |
| A web page open in somebody's browser | The same ports, with the address of that person. |
| A player | The room of the scenery given at the login: their own consist, its state, chat and radio. |
| A dispatcher | The same, and the events and lights of that room. |
| Anyone who can connect to the port of the panel | The login of the panel and its three static files. |
| An administrator | Everything: the accounts, the players connected, the other administrators. |
| Someone on the way between the player and the server | Everything over `ws://`; with TLS only that there is a connection. |

### What the server enforces

- **Identity and roles.** Who sent a message, in which room and with which role comes from the session, never from the message. Only a dispatcher's events and lights are taken, and only for the dispatcher's own room. Accounts are made by an administrator; a login is in Latin letters, can't be a name of the server or the staff, and can't look like another account's. An account has one session.
- **Vehicles.** A vehicle of the scenery belongs to one player at a time, and only the states of vehicles the player holds are passed on. The number of vehicles in a consist, in a room and of new ones an account shows in a time is limited, as every other client has to load them.
- **Movement.** The vehicles of a player are one train (next to each other), and it moves no further than its reported speed (at most 500 km/h) takes it in the time the server measured, with room for lag. A state that doesn't fit isn't passed on and the player is told. A single jump is accepted after 2 s, as the place a train was moved to; more than 3 in 5 minutes disconnect the player and keep the account out for 5 minutes. So a session doesn't allow the time acceleration or repeated moves of the train of the debugging mode. Another train may start anywhere after a change of the consist.
- **Radio.** Radio calls, messages and Radio-Stop are passed on only from near the player's own train.
- **Contents.** Unknown fields are dropped, numbers have to be finite and in range, and strings lose control and invisible characters and are cut by their length in bytes. Names that become paths on the clients can't leave the folder, name a drive or a device of Windows, or end with a dot or a space. What comes from outside can't start a new line in the log.
- **Resources.** There are limits on connections in all and per address (IPv6 by /64), on the time for the handshakes, the headers and the login, on the size of headers and messages, on messages and bytes per connection, on rooms and players, and on what waits for a slow receiver. Password checks run a few at a time, and an error in one connection doesn't touch the others.
- **Logins.** Attempts are limited per address, and failures per account and address. Many failures of one account from many addresses lock it for the addresses it hasn't logged in from since the server started, so its owner still gets in from the usual one. An unknown login is answered like a wrong password, in the same time.
- **Browsers.** The game never sends `Origin` and browsers always do, so a WebSocket with one is refused.
- **Transport.** Without a certificate the server listens on the loopback only, unless `ALLOW_INSECURE_BIND=1`. With one it takes TLS 1.2 and later, and no `ws://` on that port. TLS also protects a login against being recorded and sent again; over `ws://` nothing does.
- **Panel.** It listens on the loopback by default. Every request but the login needs a session: a random token in an `HttpOnly`, `SameSite=Strict` cookie (`Secure` with TLS), ended after 12 hours or an hour without use, and by a changed password. Requests that change something are refused when they come from another site. The page can't be framed and has a policy without inline scripts and styles, and what players write is shown as text only. The changes made are logged with the administrator's login.
- **Files.** The accounts are written whole or not at all, are readable only by the user of the server (on Windows the rights of the folder decide), and hold salted scrypt hashes.
- **Supply chain.** The server has one dependency, `ws`, installed by `npm ci` from a lockfile with checksums. The workflow runs no install scripts, checks for known vulnerabilities and has read-only rights.

### What the client enforces

The client takes the server for possibly false too. All its limits are in `network/mp_limits.h`.

- **Messages.** Size, depth and number of values are limited before memory is taken, and so is what waits for the game. Above that the connection is closed.
- **Files.** The names of vehicles, skins and sounds are ASCII letters, digits and a few signs, and can't lead out of `dynamic/` and `sounds/`. Only files the player already has are opened.
- **Vehicles.** A limited number is made for each player and in a session, spread over the frames.
- **Collisions.** A vehicle of another player takes part in collisions only after it moved for 3 s as its speed says, on the track where it is drawn, and with nothing standing there. So one that appears in a train or jumps into it doesn't derail it. Nothing can be coupled to it.
- **Dispatcher and radio.** Only the events and signal lights of the map can be set off. Radio calls and Radio-Stop are limited in time.
- **Texts** from the network lose control and invisible characters, and nobody can pass for the server or the dispatcher in the chat.
- **Connection.** The certificate and the name of the server are always checked, and redirects aren't followed.

### What they can't check or stop

- **The scenery.** The server doesn't know the tracks, signals and vehicles of a scenery. A changed client can drive past signals, through other trains and off the tracks at a believable speed, name axles on tracks its train isn't on, name parked vehicles as its own, report false lights or doors, or send a false map of the tracks to the panel. The clients check what they can against their own scenery.
- **A dispatcher** can set every switch and signal of the room, and **an administrator** can do everything. Give these roles to people you trust.
- **Ramming.** A changed client that drives into another player's train steadily, at a believable speed, derails it as a real collision would. A Radio-Stop from nearby still stops a train now and then.
- **What people say** in the chat. An administrator can mute or disconnect a player, or delete the account.
- **A flood of traffic** that fills the line or the table of connections of the system. That needs a firewall, a proxy or the hosting provider in front. The same goes for an attacker with very many addresses, who can keep taking up the places for connections that haven't logged in.
- **A stolen password**, or a machine that somebody else controls: there is no second factor.

### Running it safely

1. Use TLS (`TLS_CERT`, `TLS_KEY`), or a proxy that gives it on the same machine, with `ALLOW_INSECURE_BIND` only if the server really has to listen beyond the loopback, and `TRUST_PROXY=1`. Never let players connect over `ws://` through a network.
2. Leave the panel on `127.0.0.1` and reach it through SSH or a VPN. If it has to be reachable, use TLS and a firewall that lets in only the administrators' addresses.
3. Run the server as a user of its own, not as root or an administrator, who can write only to `server/data`, and let something start it again when it ends.
4. Open only the port of the game in the firewall and limit new connections per address there too.
5. Choose a long password for the first administrator, and remove `ADMIN_PASS` from the environment once the account exists.
6. Keep Node.js up to date, install with `npm ci`, and back up `server/data` where others can't read it.
