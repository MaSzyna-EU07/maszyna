# Lua in sceneries

As of 02.12.2026. Split out of the design of the world format (`docs/world-format-eu07.md`, #516). Settled on 26.11.2026: in the end
Lua describes the logic of a scenery, and the classic events stay as a compatibility format, always read.

## Lua today

- LuaJIT (Lua 5.1), the `WITH_LUA` option, on by default. A scenery loads a script with the `lua` directive in `.scn`
  (`state_serializer::deserialize_lua`).
- The `eu07.events` API (`scripting/lua.cpp`): creating, finding and triggering events, the occupancy of tracks and isolated sections,
  reading and writing memcells, `dynobj_putvalues`, `dynobj_settimetable`, `random` and the log. An event of type `lua` calls a Lua function.
- Scenery scripts have the full standard library (`luaL_openlibs`), `io` and `os` included. Screen scripts
  (`scripting/luaprogram.cpp`) already run in a sandbox, with an instruction limit.
- Objects reach Lua as raw pointers (`lightuserdata`).

## Lua: the target

| Stage | Scope | Compatibility |
| --- | --- | --- |
| L1 Full API | every event type, memcells, launchers as callbacks (entering a track, time, radius), model state, sounds | events work as today |
| L2 Lua in `.eu07` | scenery scripts in the logic layer of the package as source text; LuaJIT bytecode isn't portable between versions | the `lua` directive in `.scn` keeps working |
| L3 Converter | the compiler or the editor turns classic events into equivalent Lua code; a self-test compares the result with the original | `.scn` with events always read |
| L4 Lua by default | new sceneries write their logic in Lua, the editor edits it | events still supported |

**Requirements for Lua in the new format:**

- **Handles instead of pointers.** Objects by id from the name table. Pointers used as table keys give a `pairs` order that depends on
  addresses, that is different on different machines.
- **Determinism.** A network game repeats commands step by step, and the blackbox replays a run. A script uses only simulation time
  and `eu07.random` seeded by the game. `os.time`, `os.clock` and `math.random` are blocked or replaced.
- **A sandbox as in the screens:** `string`, `math`, `table`, no `io`, `os` or files from outside the scenery, with an instruction
  limit per step. Scripts from the `lua` directive run by default as today, with the full library. In pctga, however, there isn't a
  single scenery Lua script, so the sandbox can be the default for all at no cost to compatibility. The sandbox applies to the new API
  from L2, and for old scripts a switch in `eu07.ini` turns it on.
- **Order.** Lua callbacks run at a fixed place of the simulation step, in the order of the event queue, never from other threads.
- **Positions in the API**, if they come, are in the scenery's system, as in `.scn`. A script then doesn't depend on the world system.
  A separate function transforms them.
- **Streaming.** Lua doesn't touch the data of tiles. Changes of look go through the state in the logic.

## Stages and the world format

The Lua stages go in parallel with the world format. L1 doesn't depend on the format and can start right away on `staging`. L2 needs
the logic layer of the source format (step 2 of the world format plan). L3 and L4 come after the editor saves the source format, as
the converter and the Lua editing go through the editor.
