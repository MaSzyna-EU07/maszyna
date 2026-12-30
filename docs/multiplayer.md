# Multiplayer: a specification to agree on

As of 30.12.2026, with the first answers (Hirek193's) worked in. A proposal for discussion: nothing here is implemented, and only section 2
is given. Everything else is a proposal with the reasons for it, and section 12 lists the questions with the answers so far.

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

1. The sceneries of the SVN are still text. A session needs at least one migrated scenery to be developed and tested on: Tomaszewo (Q3).
2. A hash of the logic of a package. It has to leave the image out (other grass is no reason to refuse a player), and to be the same
   for a package saved in an older and a newer version of the format.
3. References to objects which stay valid within a session. They needn't outlive an edit of the scenery, as the hash changes with it.
4. Vehicles stay text (`.fiz`, `.mmd`), outside the format. The physics of the vehicles in the session needs a hash of its own.

## 3. What the first version is

- 2 to 16 players on one scenery, each driving a train, or watching.
- A dispatcher: one player sets the signals and switches for everybody.
- AI trains, the same for everybody.
- Joining under way, leaving, coming back after a lost connection.
- Played among people who know each other: over a local network, a VPN or a forwarded port. There is no relay of our own.

Goals which needn't be in the first stages, but which the ownership (section 6) and the protocol (section 8) allow for from the start:

- two players in one consist (a banking locomotive, double heading) or in one cab;
- collisions between the trains of players;
- public servers with a login.

Never: sending game files. It is also a matter of the authors' rights.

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
| A consist with a player in it | the game of one player | physics and cab; which player is in section 6. The server checks the place and the speed |
| Which vehicles a player has | server | see section 6 |
| Loads, doors, lights, pantographs | owner of the train | part of its state |
| Random numbers of the world | server | nothing has to be drawn the same way elsewhere |
| Birds, smoke, distant cars, sounds | each game | may differ |

## 6. Trains

- **One owner.** Every vehicle belongs to one player or to the server, and the owner's game computes it. The server keeps track of whose it
  is and confirms every change. Taking a train is a request, which the server grants or refuses with a reason the player sees.
- **The whole consist goes together.** Coupled vehicles have one owner. Coupling a player's train to wagons of the server gives them to the
  player; uncoupled, they go back to the server and stay where they were left, for everybody.
- **One consist, one game.** The coupler forces are worked out in steps of about 10 ms, so a consist can't be split between two machines.
  With more players in it, the owner is:

  | Case | Owner |
  | --- | --- |
  | one player in the consist | that player |
  | two locomotives with a player in each | the player in the leading one; a change of direction doesn't change that |
  | two players in one vehicle | the one who was there first; they can hand it over to each other |
  | trains of two players about to touch | the player who runs into the other computes both; once coupled, the leading one |

  The other players in the consist send their controls through the server, and see a local approximation corrected by the states they
  receive. When the owner loses the connection, the next player in the consist takes over from the last state the server has; with
  nobody left, the server does.
- **The handover on the move is the riskiest part**, so it is tried in a prototype before M1 (M0.5 in section 11). If it doesn't hold up, this
  section is written anew before anything is built on it.
- **Trains of others** are placed on the track by the track and the distance along it, for each axle, and drawn with a small delay between
  the states received. They are ordinary vehicles without physics, not another kind of object. A vehicle the player doesn't have is drawn
  as a stand-in of the same length.
- **A lost connection**, with no other player in the consist: the server brakes the train to a stop and keeps it for the player for some
  minutes. After that the AI takes it over in a fixed scenario; in a session with spawned trains it disappears, unless it is coupled to
  another player's consist.

## 7. Joining

1. The game and the server exchange the version of the protocol, the hash of the logic and the hashes of the vehicles. On a difference
   the player is told which one, by name. Another hash of the logic refuses the player; another hash of a vehicle only keeps the player from
   taking the trains concerned.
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
- UDP from the first network stage, encrypted, behind an interface. The candidate is GameNetworkingSockets, still to be tried on Windows,
  Linux and macOS.
- The rest of the simulator doesn't see the network: the vehicles, the cab and the AI ask a narrow interface of the simulation, not a
  network class.

## 9. Security

- Each side takes the other for possibly hostile: every message is checked for its size, ranges and finite numbers before it's used, and
  every queue has a limit.
- Who sends is known from the connection, never from the message.
- A server can never act outside the game on a player's machine: no paths, no files, no microphone turned on.
- The traffic is encrypted from the first network stage.
- Before a server is meant for strangers, it needs a login and a review of its own. Proposed is a login through the forum (OAuth), in the
  browser. A game server never sees the forum's token: the service with the list of servers issues a short-lived signed ticket for one
  server. A session on a local network or a VPN can turn the login off. Who runs that service is open (Q12).

## 10. Talking

A text chat, the radio of the cabs, and a voice chat with a key held to speak. None of them changes the model, so they come after the trains.
A working draft of the voice chat for today's `network/*` exists (not published); its microphone and sound parts don't depend on the model.

## 11. Stages

Each stage is one or more small PRs into `staging`, does something that can be tried, and has its check. The next one starts when the previous
one is in.

| | What | Check |
| --- | --- | --- |
| M0 | This document agreed on; one scenery migrated for the tests | the answers to section 12 written in here |
| M0.5 | A prototype, not to be merged: a consist handed over between two games on the move, and two trains meeting; GameNetworkingSockets tried on the three systems | the jump of the place, the speed and the coupler forces at the handover, measured with delays and losses of an internet connection |
| M1 | The hash of the logic and the references to objects | the same hash with MSVC, GCC and Clang, and before and after a change of the image |
| M2 | The server runs a scenery without a window | an hour of AI trains; memory and time measured against the game |
| M3 | The transport with encryption; joining and watching: the state of the world, AI trains, signals | two games show the same trains and signals; joining after an hour takes as long as at the start |
| M4 | A player drives; ownership, coupling, more players in one consist, lost connections | a recorded session of two players, with the axle counters back at 0 at its end |
| M5 | The dispatcher | every way to set a signal gives the same result in all the games |
| M6 | Chat, radio, voice | |
| M7 | Servers for strangers: login, a list of public servers, sessions with a password, administrators | a review of the security of its own |

Later stages, each to be specified on its own once M5 is in:

- signal boxes with their area and track plan;
- an AI dispatcher for the boxes nobody works;
- spawn points, with a check that the track is free;
- timetables made in the session, based on SKSRJ.

A session is off unless started, and without one nothing changes in single player. `network.server` / `network.client` stay as they are until M5
covers what they do; what happens to them then is a decision of its own.

From #1078 the ideas for the remote vehicles, the limits and the checks of the messages, and many of its tests, are worth going back to; whether
code is taken over is to be agreed with its author, xvverr.

## 12. Questions

Please answer by the number. A missing answer is not an agreement. So far Hirek193 has answered; the column "Now" is what this document
proposes after that, still open to objections.

| | Question | Now |
| --- | --- | --- |
| Q1 | The model: lockstep, own train with a server that doesn't know the scenery, or the server with the world (section 4)? | the server with the world, each consist computed by one player's game (section 6). Hirek193 agrees |
| Q2 | Is a session on `.scn` refused altogether, or may the game convert it by itself first? | refused, with a pointer to `eu07-package`. **Hirek193 disagrees**, see below |
| Q3 | Which scenery is migrated first, for the tests? | Tomaszewo: signals and 336 isolated sections. No Lua was found in its files, so the scripts need a test of their own |
| Q4 | What does a different hash of the vehicles do: refuse the player, or only the trains concerned? | only the trains concerned, with a stand-in of the same length for a missing vehicle |
| Q5 | A stopping distance is computed by the player and occupancy by the server. How big a difference may the server accept before it corrects the player? | to be measured in M4. Between two players' trains about to touch there is none, as one game computes both |
| Q6 | Transport: TCP as in `network/*`, WebSocket as in #1078, or UDP? | UDP from the start, encrypted, behind an interface (section 8) |
| Q7 | Do trains of players collide with each other? | a setting of the server. Hirek193 proposes it on by default; the default is settled by the prototype (M0.5) |
| Q8 | How many players, and how many AI trains, does the first version have to carry? | the host sets the number of players, 16 by default, with a warning about performance; recommended values come from measurements. The AI trains are what the scenery has |
| Q9 | Where do the Lua dispatcher and the interlocking run? | on the server only. The interlocking stays in Lua and events (#1107), as one shared script, with only the data of the signal box in the scenery. The state of the routes is published to the engine, for the dispatcher's screens and the saved games. Lua needs functions to read and lock switches and to work with signals |
| Q10 | Does #173 go on, or is it closed in favour of this? | closed once Q1 is settled; `network/*` goes when the new code covers what it does |
| Q11 | Who takes which stage? | open |
| Q12 | Who runs the service with the login and the list of servers (M7)? | open |

**Q2, the other view.** Hirek193 would accept `.scn` too: the author declares in the `config` section that the scenery is made for multiplayer,
both sides still have to have the same files, and an undeclared scenery runs with a warning, without a dispatcher and without spawning trains.
The snapshots already refer to unnamed objects by their place in the order of the files, so naming things isn't what stands in the way.
What still speaks for the binary format alone: a server can load the logic without the image, the hash leaves the image out, the logic loads
by regions, and there is one way to load a session to write and test instead of two. A declaration that a scenery is made for multiplayer
may be worth having in the binary format as well.
