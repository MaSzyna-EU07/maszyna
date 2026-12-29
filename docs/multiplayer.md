# Multiplayer: a specification to agree on

As of 29.12.2026. A proposal for discussion: nothing here is implemented, and only section 2 is given. Everything else is a proposal with
the reasons for it, and section 12 lists the questions to answer before any code is written.

## 1. Why a document first

There have been three attempts, each with another model:

| | Model | State |
| --- | --- | --- |
| `network/*` (`network.server`, `network.client`) | lockstep: the host sends the time step and the commands of each frame, and every machine computes everything | on `staging`, works for `.scn` |
| #173 | a rebuild of the old multiplayer mode | draft since September |
| #1078 | every player computes their own train and sends its state; the server passes it on and doesn't know the scenery | closed unmerged on 29.12.2026, +21 145 lines |

#1078 went through twelve reviews in a week. Much of what they found wasn't a slip in the code but followed from decisions nobody had
agreed on: who owns a wagon, who sets off the events of a track, what the server knows of the scenery. Those are settled here first.

## 2. The assumption: the scenery is in the binary format

**A multiplayer session runs only on a scenery in the binary format** (a package of `.eu07` files, `docs/world-format-eu07.md`). A scenery
in text (`.scn`) isn't accepted: the game says so before it connects, and points to `eu07-package`, which converts it. Single player
reads `.scn` as before, for good.

What it gives, against what went wrong without it:

| Problem | With the binary format |
| --- | --- |
| The server of #1078 had no scenery, so it couldn't check a route, a signal or a place of a train | the logic (tracks, signals, events) is apart from the image, so a server can load it without the models and textures |
| Things were named by text. Sceneries repeat names (in `baltyk_skm2.scn` two trains share 12 wagons), 70 thousand tracks have none, and names in cp1250 and UTF-8 didn't match | an object is meant by its place in the package (region, layer, number), the same on every machine |
| Nobody knew whether both players have the same scenery | the same package gives the same bytes on every system, so a hash tells |
| A session had to load the whole scenery | the logic is loaded by regions, by the state of the simulation and not by the camera |
| A scenery is read by a parser that forgives much, so two machines can understand it differently | records with fields, read one way, by a reader made to hold up against hostile files |

What it asks for first:

1. The sceneries of the SVN are still text. A session needs at least one migrated scenery to be developed and tested on.
2. A hash of the logic of a package. It has to leave the image out (other grass is no reason to refuse a player), and to be the same
   for a package saved in an older and a newer version of the format.
3. References to objects which stay valid within a session. They needn't outlive an edit of the scenery, as the hash changes with it.
4. Vehicles stay text (`.fiz`, `.mmd`), outside the format. The physics of the vehicles in the session needs a hash of its own.

## 3. What the first version is

- 2 to 16 players on one scenery, each driving a train, or watching.
- A dispatcher: one player sets the signals and switches for everybody.
- AI trains, the same for everybody.
- Joining under way, leaving, coming back after a lost connection.
- Played among people who know each other: over a local network or a VPN.

Not in the first version: public servers with accounts and an administrators' panel, collisions between players, two players in one cab,
sending game files (never: it is also a matter of the authors' rights).

## 4. The model: the server has the world, the player has the train

Proposed is a third model, between the two tried:

- **The server** loads the logic of the scenery and runs the one true state of the world: the clock, the weather, the signals, the
  switches, the events, the Lua scripts, the AI trains and the occupancy of the tracks.
- **A player's game** computes the physics of the player's own train, so that the controls answer at once, and sends its state. What
  belongs to the world it takes from the server.
- **The server checks** the player's train against its own tracks: it can be only where the tracks lead.

| | Lockstep (`network/*`) | Own train, server without a scenery (#1078) | Proposed |
| --- | --- | --- | --- |
| Physics identical bit for bit on every machine | needed (MSVC, GCC and Clang alike) | no | no |
| The player's controls answer | after the way to the host and back | at once | at once |
| Signals, events, AI trains the same for all | yes | no | yes |
| Joining after two hours | goes through all the frames since the start | the state | the state |
| A cheating client | has the same rights as an honest one in its commands | can do nearly anything on the tracks | is held to the tracks and the signals' state |
| Cost | the determinism of the whole simulation | small server, many special cases in the client | a server which runs the simulation |

This differs from `docs/physics-country-scale.md`, which plans the multiplayer on the lockstep. If this model is agreed on, that document
changes with it: the ordered commit of the physics is no longer needed for the network.

**The server is the game itself**, run without a window (`gfxrenderer null` draws nothing already). A player may host from their own game;
a server on its own comes from the same code.

## 5. Who decides what

| What | Who | Notes |
| --- | --- | --- |
| Clock, time of the year, weather | server | the time isn't accelerated in a session |
| Pause | server | the host pauses for everybody, a player can't |
| Signals and switches | server | by its events and Lua scripts. The program does no interlocking of its own, as in single player |
| A lever clicked by a player or the dispatcher | server | the game asks, the server carries it out and tells everybody. Wherever the command came from: the map, the scene, a key, a script |
| Events of the tracks | server | set off once, by the train as the server sees it. The games of the players set off none |
| Occupancy of the tracks | server | counted from the axles of all the trains |
| AI trains, road traffic at crossings | server | the players draw them |
| The player's own train | player | physics and cab; the server checks the place and the speed |
| Which vehicles a player has | server | see section 6 |
| Loads, doors, lights, pantographs | owner of the train | part of its state |
| Random numbers of the world | server | nothing has to be drawn the same way elsewhere |
| Birds, smoke, distant cars, sounds | each game | may differ |

## 6. Trains

- **One owner.** Every vehicle belongs to one player or to the server. Taking a train is a request, which the server grants or refuses with
  a reason the player sees.
- **The whole consist goes together.** Coupled vehicles have one owner. Coupling a player's train to wagons of the server gives them to the
  player; uncoupled, they go back to the server and stay where they were left, for everybody.
- **Two players' trains coupled together** (a banking locomotive): not in the first version, as the forces would go through two machines.
- **Trains of others** are placed on the track by the track and the distance along it, for each axle, and drawn with a small delay between
  the states received. They are ordinary vehicles without physics, not another kind of object.
- **A lost connection:** the server brakes the train to a stop and keeps it for the player for some minutes, then it's the server's.

## 7. Joining

1. The game and the server exchange the version of the protocol, the hash of the logic and the hashes of the vehicles. On a difference
   the player is told which one, by name.
2. The game loads the scenery.
3. The server sends the state of the world, not its history. The saved games already write such a state (`simulation/simulationsnapshot*`), so
   the same description is to be used where it fits.
4. The player takes a train, or watches.

Coming back after a lost connection starts at step 3.

## 8. Protocol

- One version number; a server and a game of different versions refuse each other with a text which says so.
- Binary messages, each of its own type with its fields. One description and one set of limits, used by both sides.
- Two kinds of traffic: what must arrive in order (commands, signals, joining), and the states of the trains, of which only the newest
  counts.
- The rest of the simulator doesn't see the network: the vehicles, the cab and the AI ask a narrow interface of the simulation, not a
  network class.

## 9. Security

- Each side takes the other for possibly hostile: every message is checked for its size, ranges and finite numbers before it's used, and
  every queue has a limit.
- Who sends is known from the connection, never from the message.
- A server can never act outside the game on a player's machine: no paths, no files, no microphone turned on.
- The first version is for a local network or a VPN. Before a server is meant for strangers, it needs encryption and a login, and a
  review of its own.

## 10. Talking

A text chat, the radio of the cabs, and a voice chat with a key held to speak. None of them changes the model, so they come after the trains.
A working draft of the voice chat for today's `network/*` exists (not published); its microphone and sound parts don't depend on the model.

## 11. Stages

Each stage is one or more small PRs into `staging`, does something that can be tried, and has its check. The next one starts when the previous
one is in.

| | What | Check |
| --- | --- | --- |
| M0 | This document agreed on; one scenery migrated for the tests | the answers to section 12 written in here |
| M1 | The hash of the logic and the references to objects | the same hash with MSVC, GCC and Clang, and before and after a change of the image |
| M2 | The server runs a scenery without a window | an hour of AI trains; memory and time measured against the game |
| M3 | Joining and watching: the state of the world, AI trains, signals | two games show the same trains and signals; joining after an hour takes as long as at the start |
| M4 | A player drives; ownership, coupling, lost connections | a recorded session of two players, with the axle counters back at 0 at its end |
| M5 | The dispatcher | every way to set a signal gives the same result in all the games |
| M6 | Chat, radio, voice | |
| M7 | Servers for strangers: encryption, accounts, administrators | a review of the security of its own |

A session is off unless started, and without one nothing changes in single player. `network.server` / `network.client` stay as they are until M5
covers what they do; what happens to them then is a decision of its own.

From #1078 the ideas for the remote vehicles, the limits and the checks of the messages, and many of its tests, are worth going back to; whether
code is taken over is to be agreed with its author, xvverr.

## 12. Questions

Please answer by the number. A missing answer is not an agreement.

| | Question | Proposed |
| --- | --- | --- |
| Q1 | The model: lockstep, own train with a server that doesn't know the scenery, or the server with the world (section 4)? | the server with the world |
| Q2 | Is a session on `.scn` refused altogether, or may the game convert it by itself first? | refused, with a pointer to `eu07-package` |
| Q3 | Which scenery is migrated first, for the tests? | a small one with signals, AI trains and Lua |
| Q4 | What does a different hash of the vehicles do: refuse the player, or only the trains concerned? | only the trains concerned |
| Q5 | A stopping distance is computed by the player and occupancy by the server. How big a difference may the server accept before it corrects the player? | to be measured in M4 |
| Q6 | Transport: TCP as in `network/*`, WebSocket as in #1078, or UDP for the states of the trains? | TCP first, behind an interface; measured in M3 |
| Q7 | Do trains of players collide with each other? | not in the first version; they do occupy the tracks |
| Q8 | How many players, and how many AI trains, does the first version have to carry? | 16 and what the scenery has |
| Q9 | Does the Lua dispatcher (`LuaDispatcherSystem_*`) run on the server only, and what does its separate client need? | on the server only |
| Q10 | Does #173 go on, or is it closed in favour of this? | closed once Q1 is settled |
| Q11 | Who takes which stage? | open |
