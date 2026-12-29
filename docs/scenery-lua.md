# Lua in sceneries

The target as of 02.12.2026, "Lua today" as of 26.12.2026. Split out of the design of the world format (`docs/world-format-eu07.md`, #516). Settled on 26.11.2026: in the end
Lua describes the logic of a scenery, and the classic events stay as a compatibility format, always read.

## Lua today

- LuaJIT (Lua 5.1), the `WITH_LUA` option, on by default. A scenery loads a script with the `lua` directive in `.scn`
  (`state_serializer::deserialize_lua`).
- The `eu07.events` API (`scripting/lua.cpp`): creating, finding and triggering events, the occupancy of tracks and isolated sections and
  the length of a section, reading and writing memcells, the vehicles (their name, cabs, length, engine, speed, couplings and the next
  isolated section; `dynobj_putvalues`, `dynobj_settimetable`), `spawn_trainset`, the texture of a model, `random` and the log. An event made
  with `event_create` calls a Lua function; it can't be written in the `.scn`. All of it is described in `docs/script_screens_doc.md`,
  "Scenery scripts".
- Scenery scripts run in a sandbox (`scripting/luasandbox.cpp`): the base library, `table`, `string`, `math`, `bit` and the clock of `os`; files
  only through `eu07.read_file`, `eu07.write_file` and `eu07.read_data_file`. `lua.fulllibraries yes` in `eu07.ini` gives them all the
  libraries back. Unlike the screen scripts (`scripting/luaprogram.cpp`), they have no instruction limit.
- Objects reach Lua as handles of their kind (`eu07.event`, `eu07.track`, `eu07.isolated`, `eu07.vehicle`, `eu07.memcell`), and a function takes
  only the kind it works with.

## Lua: the target

| Stage | Scope | Compatibility |
| --- | --- | --- |
| L1 Full API | every event type, memcells, launchers as callbacks (entering a track, time, radius), model state, sounds | events work as today |
| L2 Lua in `.eu07` | scenery scripts in the logic layer of the package as source text; LuaJIT bytecode isn't portable between versions | the `lua` directive in `.scn` keeps working |
| L3 Converter | the compiler or the editor turns classic events into equivalent Lua code; a self-test compares the result with the original | `.scn` with events always read |
| L4 Lua by default | new sceneries write their logic in Lua, the editor edits it | events still supported |

**Requirements for Lua in the new format:**

- **Handles instead of pointers.** Objects by id from the name table. The handles of today still hold a pointer. Pointers used as table keys give a `pairs` order that depends on
  addresses, that is different on different machines.
- **Determinism.** A network game repeats commands step by step, and the blackbox replays a run. A script uses only simulation time
  and `eu07.random` seeded by the game. `os.time`, `os.clock` and `math.random` are blocked or replaced; today they work.
- **A sandbox as in the screens:** `string`, `math`, `table`, no `io`, `os` or files from outside the scenery, with an instruction
  limit per step. Done but for the limit, and as the default for the scripts of the `lua` directive too: in pctga there isn't a single
  scenery Lua script, so it cost no compatibility.
- **Order.** Lua callbacks run at a fixed place of the simulation step, in the order of the event queue, never from other threads.
- **Positions in the API**, if they come, are in the scenery's system, as in `.scn`. A script then doesn't depend on the world system.
  A separate function transforms them.
- **Streaming.** Lua doesn't touch the data of tiles. Changes of look go through the state in the logic.

## Stages and the world format

The Lua stages go in parallel with the world format. L1 doesn't depend on the format and can start right away on `staging`. L2 needs
the logic layer of the source format (step 2 of the world format plan). L3 and L4 come after the editor saves the source format, as
the converter and the Lua editing go through the editor.
