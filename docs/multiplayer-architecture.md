# Multiplayer Architecture & Design

This document describes the architecture of the client-server multiplayer (`network/mp_client.*`, `network/mp_websocket.*`, `server/`), how it relates to the existing `network/*` (`network.server` / `network.client`) layer, and the ownership model for simulation state.

## 1. Relation to the Existing `network/*` Layer

MaSzyna already contains a command-step / lockstep network layer (`network::manager`, `network.server`, `network.client`) designed for deterministic lockstep simulation across peers.

The multiplayer subsystem (`network::mp_client`) uses a **distributed-authority / player-owned physics** model over WebSocket (`ws://` / `wss://`):
- **Single-player / lockstep unaffected:** When `--host` is not provided (`Global.multiplayer.enabled == false`), `mp_client` does not connect, allocates no sockets or background threads, and the simulator runs identically to `master`.
- **Mutual exclusion:** `network::mp_client` and the legacy `network.server` / `network.client` lockstep layer are mutually exclusive. If `Global.multiplayer.enabled` is true, `network.server` and `network.client` must remain disabled (and if enabled in `.ini`, `mp_client::start()` logs a warning and refuses to run alongside lockstep networking, or lockstep is suppressed).

## 2. State Ownership Model

| Domain | Owner | Details |
| :--- | :--- | :--- |
| **Local Player Train** | Local Client | Each connected player simulates their own consist locally (physics, cab controls, brakes, couplers, traction). The client sends consist composition on change and vehicle state snapshots at 20 Hz. |
| **Remote Player Trains** | Remote Owner (relayed by Server) | Remote consists are spawned on the client as `is_remote_mp` vehicles. Their physics (`UpdateForce`, `FastUpdate`, `Update`) are skipped locally; transforms and auxiliary states (pantographs, lights, doors, horn, signed velocity) are interpolated and extrapolated from server-validated snapshots. Remote vehicles are attached to the nearest track so axle counters, track occupancy, and signals see them. |
| **Vehicle Ownership & Scenery Vehicles** | Server + Local Client | The server tracks claimed vehicle names per room. Two players cannot claim the same scenery vehicle simultaneously. When a player connects and takes over or replaces a scenery train, any previous AI train occupying that slot is removed cleanly; when a remote player disconnects, their spawned remote consist is despawned without permanently destroying unrelated scenery vehicles. |
| **Signals, Switches & Dispatcher State** | Server (Canonical Room State) | When one or more dispatchers (`role == "dispatcher"`) are connected to a room, switch/signal UI actions on non-dispatchers are locked. Dispatcher events (`queueevent`) and light overrides (`setlight`) are validated and stored in canonical per-room state on the server regardless of whether a dispatcher is currently online, and a single state snapshot is sent to newly joining clients. |
| **Simulation Clock & Weather** | Local Client (synced on join) | Each client runs its own local frame timer (`Timer::GetDeltaRenderTime()`). Packet timestamps (`t`) are monotonic client/server millisecond ticks used solely for interpolation duration clamping and latency ping/pong. |
| **Random Seed** | Local Client | Derived per-vehicle and per-scenery locally; not synchronized across clients because remote trains are state-driven rather than lockstep-simulated. |
| **AI Traffic (`Shift+Q`)** | Local Client | AI (`TController`) can be toggled with `Shift+Q` on non-player, non-remote trains in the scenery. As soon as a player connects and claims/loads their own consist, any AI controller on the player's train is disabled (and any replaced AI train is removed) so the player has exclusive control. |

## 3. Protocol, Security & Transport

- **Transport:** WebSocket (RFC 6455) over TLS (`wss://`) with certificate verification, or `ws://` only for explicit local development. Credentials are never passed via `--pass` on the command line in production; they are read from `--pass-file`, `EU07_MP_PASS`, or entered in-game.
- **Validation:** All incoming JSON messages are validated against strict per-message schemas in `network/mp_protocol.*` (client) and `server/src/protocol.js` (server). Invalid types, non-finite numbers, degenerate orientation vectors, or unsafe relative paths (`..`, absolute paths, NUL bytes) are rejected before reaching simulation or filesystem APIs.
- **Server Hardening:** Asynchronous `scrypt` password hashing, per-IP/connection rate limits, bounded room/player/message sizes, slow-consumer backpressure protection, `Map` / `Object.create(null)` lookups, strict CSP and DOM-safe rendering in the admin panel, and `127.0.0.1` default bind for the admin panel.

## 4. Scenery & Dynamic Asset Streaming (In-Memory)

- The server exposes optional `server/scenery/` and `server/dynamic/` directories managed in the admin panel.
- When a client lacks a required `.scn` or vehicle asset locally, it requests the asset from the server (or the server relays it from the owning client if it is a custom player vehicle/texture).
- Received assets are held **exclusively in an in-memory cache** (`network::mp_asset_cache`) for the duration of the session and are never written to the player's `scenery/` or `dynamic/` folders on disk, preventing trivial extraction while allowing custom liveries and rolling stock to be shared seamlessly.
