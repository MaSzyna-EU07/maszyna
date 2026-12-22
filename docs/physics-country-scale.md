# Physics on the scale of a country

As of 02.12.2026. Split out of the design of the world format (`docs/world-format-eu07.md`, #516), which keeps only what the
format asks of the physics (its section 6). "Today" is `staging` at `cabd53a01`; code is named by function and file, not by line.

Today every awake vehicle computes everything every 10 ms. The force steps can already run on several threads, but at 1000 trains
that won't fit. The solution has three parts: levels of detail of the physics for consists, parallelism by consist with a
deterministic commit, and a cheaper AI. A condition: the level depends on the state shared by all players, never on the camera.

**State today** (`application/drivermode.cpp`, `vehicle_table::update` in `vehicle/dynamic/vehicletable.cpp`; the frame is described
in `docs/vehicle-architecture.md`):

- A physics step of about 10 ms (`m_primaryupdaterate`), with no upper limit of steps per frame. Electrics, brakes and forces are
  computed in every step, the movement along the track once per batch of steps. Over the whole batch the forces are thus computed from
  the gradient and the curve at its start, and the distance between vehicles is estimated: the coupler gap is the distance at the
  start of the batch plus 10× the distance run since (`physics::Vehicle::CouplerForce`).
- **Sleep** (`PhysicActivation`): standing vehicles without a cab. An AI-driven locomotive, EMUs and DMUs never sleep
  (`is_multiple_unit()` in `ComputeTotalForce`). Sleeping vehicles still look for the wire and their neighbours in every batch. Since
  `staging`: a sleeping vehicle wakes when its brakes changed while asleep (`brakes_changed_asleep()`), and `physics.sleepheld` (off
  by default) lets vehicles standing still and held by their brakes sleep (`accelerating()`), waking them on a change of the local,
  hand or spring brake (`wake_for_brake()`). `physics.pipewake` (0, that is off, by default) wakes a neighbour only on a pressure
  change of more than that many bar rather than on any flow along the pipe (`pipe_wakes()` in `GetDVc`).
- **`physics.roadlod`** (off by default): road vehicles farther than 1 km from the camera, with nobody inside, take one physics step
  per frame instead of each 10 ms step. Not in a network session and not with `fullphysics` off. This depends on the camera,
  which the rule above forbids, so it is on the list to fix before streaming (below).
- **`physics.roadsimple`** (off by default): a road vehicle the AI drives with nobody in it, going alone (nothing coupled, nothing
  within touching distance), goes by a light model (`physics/roadmotion.h`): its speed changes by what its driver asks for, within
  limits from its mass and top speed (the power for a kilogram and the speeding up from standing of a car and of a bus), and by the
  slope, the resistance of the full model and the wind, in every step; its engine, brakes, couplers and circuits aren't stepped. A person
  in it, a coupling, a vehicle close by (by the speed the two close at), a derailment, a road wreck or a rail track gives it back to its
  forces. It doesn't depend on the camera. A first step towards the light kinematic car below: the car is still a `TDynamicObject`
  with a mover and the train AI.
- **Threads.** `staging` has `worker_pool` (`utilities/workerpool.h`), behind `performance.multithreading` (on by default). The force
  steps (`UpdateForce` and `FastUpdate`) run in parallel in groups of vehicles that act on each other: coupled vehicles and those seen
  ahead or behind (`vehicle_table::update_steps_parallel()`). Each group goes through all its steps in one thread; groups exchanging
  load run in the main thread. The movement along the tracks, the events and the sounds wait for the serial `Update()`. A group draws
  its random numbers from an engine of its own, seeded from the run's engine and the group. Whether a frame takes the parallel path
  depends on the amount of work and on the number of cores, and a vehicle coupled with one it doesn't see sends the frame back to one
  thread. In a network session the steps stay in one thread, to keep the draws in step across machines.
- Consist cars are separate bodies joined by springs, integrated explicitly. The coupler writes the force into the neighbour, so the
  smallest unit of parallel work is a group of vehicles in contact, not a vehicle; `update_steps_parallel()` already works that way.
- The AI scans 0.75–1.5 km of track every 0.2–0.5 s. Track occupancy and the event queue are global state written during movement.
- A network game needs bit for bit identical physics: the client compares a checksum of the positions of all vehicles. The shared
  random engine (`Global.random_engine`) is used in the physics and the AI (in the parallel steps, the engines of the groups), so the
  order of the draws is part of the state too.
- `train_table::updateAsync` (with `async.trainThreads > 0`) still makes new threads (`std::jthread`) on every call, and only for the
  players' cabs.

**Levels of detail of the physics** (for a whole consist):

| Level | When | Model | Step |
| --- | --- | --- | --- |
| F0 full | the player's consist, consists within 5 km of any player (for a dispatcher, of the signal box), consists in interaction (coupling, shunting, sharing a track with an F0 consist) | today's `physics::Vehicle` for each vehicle | 10 ms |
| F1 consist as one body | the other moving AI consists | sum of forces: traction from the vehicle's characteristic, braking from a simplified pipe model (filling and release times), resistances, gradient from the track, power drawn from the network | about 0.1 s |
| F2 timetable | consists far from players and without interaction | motion along a speed profile (limits, braking before a signal) computed in advance; entering a track and occupancy at computed moments; a new profile after a change of a signal or switch on the route | event-driven |
| Asleep | standing without a cab, AI waiting to depart included | no computation; woken by an event, the timetable or a neighbour | — |

F1 does an order of magnitude less work than F0: a 10 times longer step and one body instead of several vehicles. F2 has no step at
all. The exact figures have to be measured (below).

**Road traffic (cars).** Cars run in the F2 mode, but they are made only around the camera and don't affect the train simulation.

- **Today:** the `spawn` and `despawn` points of roads have pools of vehicles (`world/RoadPoint.cpp`). In pctga there is no such point
  yet: cars there are vehicles in consists on road tracks (track road, 45 thousand segments). Each car is a full `TDynamicObject` with
  `physics::Vehicle` physics, so it costs as much as a wagon. The pool skips the local player's train (`simulation::Train`), so it
  already depends on the local machine. `physics.roadlod` (above) cuts the steps of distant ones, by the camera.
- **Target:** a car is a light kinematic object. It runs along a lane with a speed profile (limits, curves, the car ahead), stops
  before a closed level crossing and at lights. It has no mover, couplers or brakes.
- **Streaming around the camera:** cars appear on lanes in the tiles of a ring around the camera and go away with the tile. The number
  of cars on a lane follows from the traffic intensity stored in the scenery and the time of day. A car's model is an ordinary model
  instance, drawn instanced.
- **No effect on trains:** this is a cosmetic layer, computed locally on each machine, outside the lockstep. A crossing closes by
  trains (the logic), and cars only react to it. In a network game players can see different cars, and nothing breaks.
- **Exception:** a car that is to collide with a train (a crossing accident scenario) has to be a simulation object of the logic, not
  of the cosmetic layer.
- **Compatibility:** existing `spawn` and `despawn` points in `.scn` keep working. The compiler turns them into traffic sources and
  sinks, and the new behaviour goes behind a switch in `eu07.ini`.

**Transitions between levels:**

- F1 → F0: the state of each vehicle rebuilt from F1. A common speed, the coupler gaps in equilibrium for the current force, the
  cylinder pressures from the consist's brake state, the electrics in the "running" state. It happens out of the player's sight, so
  a small jump can't be seen.
- F0 → F1: sum of masses and forces, speed of the centre of mass.
- Hysteresis: promotion on entering the radius, demotion only after leaving a larger radius and a few seconds of steady running.
- The criteria come only from the positions of the trains of all players and the state of the simulation, which each client knows
  from the lockstep. A free camera without a train can ask for F0 by a command that goes through `command_relay` like the others.

**Parallelism by consist.** This runs on `staging` (`worker_pool`, `performance.multithreading`, on by default) and is fast enough
that it isn't a stage of its own any more:

- The constants of the physics, the neighbours and the facts of each vehicle (`vehicle_table::update_neighbours_and_facts()`) are
  worked out on the threads of the pool; a vehicle changes only its own.
- The force steps (`UpdateForce()`, `FastUpdate()`) run in groups of vehicles acting on each other
  (`vehicle_table::update_steps_parallel()`), the groups being the islands of the earlier design.
- The air exchange through the hoses goes a cluster of trains at a time on the pool.
- With `physics.parallelchecks` (off by default) so do the checks of every vehicle that find the few with something to do: those
  off the track, the pairs at the switches and the crossings, the derailments to tell and the buffer stops ahead
  (`vehicle/dynamic/parallelchecks.h`). Each check changes nothing but its own vehicle, and what they find is taken in the order
  of the table, so the results are those of one thread.
- Each group draws from an engine of its own, seeded from the run's engine and the group, so a run of a seed gives the same draws
  whichever thread takes the group. Where the draws mustn't depend on what else the scenery holds (a test run without the assets,
  and the logic loaded by regions, `world.regions` of #676), each vehicle and each event draw from an engine keyed by their names
  (`own_draw_seed()`, `own_draw_key()`).
- What stays serial: the movement along the tracks in `Update()`, with its side effects (the occupancy, the events to the queue, the
  power drawn), and what the contacts off the track, at the flanks and on the roads do to the vehicles.

**What's left is for a network session only**, and so it comes with the multiplayer at the end:

- In a network session the steps run on one thread (the reason "network session" on the debug panel). To run them in parallel there,
  the side effects of the movement go to the buffers of the groups and are committed serially in a fixed order, by the fixed id of
  the consist, so the event queue, the occupancy and the power network come out the same on every machine. The load of the
  substations is then summed in that commit, and the voltage for the next batch taken from the one before (a deterministic delay of
  about 50 ms).
- The draws for a network session: the engines keyed by name, as already used by the test runs and by `world.regions`, made the rule
  there, behind a switch in `eu07.ini`, as `AGENTS.md` asks. With it, the scenario cases and golden traces where a draw enters are
  recorded again in the same PR.
- `train_table::updateAsync` still makes its threads at each call (`Global.trainThreads`); it can go onto the pool.

**A cheaper AI:**

- In F1 and F2 the route is scanned once and kept in memory. A new scan comes only after a change of a switch or a signal on the
  route (subscription instead of polling).
- Long sidings full of stored wagons: standing consists as one object for `find_vehicle`, so the scan isn't linear in the number of
  wagons.
- Sleeping vehicles don't look for the wire or their neighbours in every batch.

**To fix before streaming**, because today the simulation depends on what is drawn or on who plays locally:

- The animation of switch blades and turntables (`basic_cell::RaTrackAnimAdd`, `scene/scene.cpp`) ends at once when the cell has no
  geometry, and otherwise through the renderer. With streaming the presence of geometry depends on the camera. So the state of the
  animation has to go with the simulation time in the logic, and the renderer only shows it.
- `vehicle_table::update_coupler_physics` picks the consists relative to the local player's train (`simulation::Train`). In a network
  game it has to work relative to the trains of all players.
- **`physics.roadlod`** picks the road vehicles that go by one step per frame by their distance from the camera. It is off by default
  and never in a network session, but with streaming the camera mustn't decide what the simulation does. Either the criterion moves to
  the positions of the players' trains, as for F0–F2, or the rule above gets a stated exception for road vehicles, which are a
  cosmetic layer in the target design.

The analysis of the network found more places where the simulation depends on the local machine. They break repeatability in a
single-player game too, so they belong to P0 as well:

- **`train_table::updateAsync`** (with `async.trainThreads > 0`) changes the simulation state from parallel threads without an order,
  draws from the shared engine included. To be replaced by islands and phase B.
- **`TTrain::id()`** is assigned lazily and without a lock (`++prev_train_id`), so the numbers of consists can differ between runs.
  The number has to be made when the consist is made.
- **The state of the Ctrl key** (`Global.ctrlState`) decides in `TTrain::Update` about the return of the master controller in every
  train, not only in the player's.
- **Launchers** are checked only within a section's range of the camera, including those triggered at a time and at intervals
  (`basic_region::update_events`). A time queue and the spatial index in the logic will replace this condition.
- **Python screens** send commands to the simulation from a worker thread, without a lock (`scripting/PyInt.cpp`). The Lua and WASM
  screens already do it properly, through a queue on the main thread.

**Measure first.** On `staging` the frame's parts are timed: `sim_dynamics` for the whole of the physics, with its parts
`vehicles_prepare`, `vehicles_forces`, `vehicles_update` and the AI as `vehicles_ai` (`TController::Update` in
`vehicle/dynamic/update.cpp`), and `sim_events` (`application/drivermode.cpp`); the debug panel counts the vehicles awake and why.
`sim_ai` is still declared but never started (`utilities/Timer.h`). What is missing is the cost per consist, and then a load test: a
scenery with hundreds of AI consists in the self-test, measuring frame time and memory.

## What to simplify in the full F0 physics

F0 is the reference, so the changes fall into two groups. Optimisations that don't change the results can be done right away.
Changes to how the physics runs go behind a switch and with a comparison of runs. The tools exist: `physicslog_writer` records the
state of every vehicle, and `Timer::set_delta_override` lets a run be repeated with the same steps. In the first group the result must
be identical bit for bit.

**Without a change of results:**

| Change | Today | Gain |
| --- | --- | --- |
| Sleeping vehicles really sleep | `update_traction`, `ComputeConstans` and `update_neighbours` run for every vehicle in every batch, sleeping ones included | large at stations and on sidings full of wagons; waking already exists (`switch_physics`) |
| ED/EP brake blending once per batch | the EIM leader walks the consist several times in every batch (`physics::ConsistBrakeBlending`) | small to medium in EMUs and EP consists |
| Purely visual things out of the simulation | wipers, mirrors, compartment lighting, axle clatter computed in `Update` for every vehicle | medium; first check that the simulation reads none of these values |
| A shorter path for unpowered wagons | the same `compute_movement_` as a locomotive | to be checked: how many branches of the electrics a wagon goes through today |
| Compact hot data | `physics::Vehicle` is a very large structure; speed, forces and pressures scattered in memory | fewer cache misses; a large refactor, only after measurement |
| Cheaper queueing of events | a standing vehicle on a track with events queues `m_events0all` in every batch | depends on the scenery; the "every batch" semantics itself stays, as sceneries may rely on it |

**With a change of results** (behind a switch):

| Change | Today | Why it's worth it |
| --- | --- | --- |
| A fixed step of 10 ms with an accumulator and interpolation when drawing | the step is the frame time split into equal parts, so it depends on FPS (`drivermode.cpp`); a fixed step was written but disabled, because without interpolation it jittered | physics independent of FPS, repeatable runs and blackbox; the basis for islands and the levels F0–F2 |
| A limit of steps per frame | no limit: a hitch of 1 s is 100 steps at once and an even longer next frame | no more "spiral" of slowdown; catching up spread over several frames |
| Subsystems at different rates | `compute_movement_` computes relays, compressor, doors, PLC and brakes in every 10 ms step | forces, couplers and the brake pipe still every 10 ms; compressor, doors, heating, lights and slow relays every 50–100 ms |
| Couplers solved implicitly for the whole consist | explicit springs with an artificial stiffening ×10, which is why the step has to be small | stable long freight trains and the option of a longer step; the starting point is the optional `couplerphysics.cpp` |

**A limit of distance per batch (movement along the track).** A batch has up to 5 steps, that is up to about 50 ms. At 160 km/h a
consist covers about 2.2 m in that time, at 300 km/h about 4.2 m. Only after the batch does `Move` update the position, gradient,
curve and the distances to the neighbours (`update_neighbours`). Any change that lengthens the batch or the step (F1, a fixed step,
slow subsystems) must therefore have a limit:

- **Distance, not only time.** The number of steps in a batch follows from the fastest awake vehicle, so that none covers more than
  about 1 m in a batch. At 160 km/h that is 2 steps, at 360 km/h 1 step, and when standing and shunting 5 steps, as today. The
  threshold to be measured on sceneries with sharp breaks of the profile.
- **Distances between vehicles** after each movement along the track, not only at the start of the batch. The 10× multiplier in the
  coupler gap is today a patch for the rare update. With movement every step, or with implicit couplers, it can go, which changes the
  dynamics of the consist, so only behind a switch.
- **In F1 (step of about 0.1 s)** a consist covers several metres per step. The gradient force is then computed from the average over
  the stretch covered, not from a point, and the events on tracks fire at the computed moment of passing.
- **Events and switches** are still detected by `TTrackFollower::Move`, which copes with several tracks in one movement. The distance
  limit, however, shortens the delay with which a vehicle "sees" a new track.

This is a group B change: another split into batches gives other numbers. It goes together with the fixed step and with a comparison
of runs through `physicslog`.

Order: first measurement (P0), then the first group, then the fixed step with interpolation. Without it the remaining changes, the
levels F1 and F2 included, have no stable point of reference.

## A review of the physics code: concrete places

The most costly thing is that consists don't fall asleep. The formulas themselves are cheap: the brake of one wagon is by estimate
under 1 µs per step. The full physics, however, runs for every vehicle in every step, because the brake pipe, pending commands and
control couplers keep waking whole consists. A static review, made on 26.11.2026 on `master` and checked again on `staging` at
`cabd53a01` on 29.11.2026, without timing. Marks: **A** is a result identical bit for bit, **B** a small change of the numbers with
the physics kept. The functions are of `physics::Vehicle` unless a class is named; the files are under `physics/components/`,
`physics/` and `vehicle/dynamic/`.

**Biggest gains:**

1. Real sleep of consists: waking on a departure from the steady state rather than on any air flow.
2. Commands sent only on a change of value, rather than every step.
3. Early exits for subsystems the vehicle doesn't have or which stand still (spring brake, power couplers, doors, a released brake).
4. Slow subsystems computed less often (thermal model of the diesel engine, PLC, pumps, fans).
5. Purely visual things out of the simulation step.

**Sleep and waking:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `GetDVc`, `pipe_wakes()` (`pneumatics.cpp`) | with the default `physics.pipewake 0` a neighbour wakes on a flow over 10⁻⁷ l; leaks always flow (about 5·10⁻⁴ l per step, estimated on `master`), so a powered consist never sleeps. `physics.pipewake` > 0 wakes it only on a change of pressure by more than that | waking when the pressure departs from the steady state, with a tolerance for the steady flow that makes up for leaks: what `physics.pipewake` does; its value and default to be settled by measurement | B |
| `ComputeTotalForce`, `is_multiple_unit()` | EMUs and DMUs never sleep | the same criteria as for other vehicles | B |
| `vehicle_table::update` | a sleeping vehicle in every batch looks for the wire (`update_traction`), computes `ComputeConstans`, scans its neighbours (`update_neighbours`) and takes part in `UpdateForce` | skip when the position, the tracks and the switches haven't changed (a version mark on the track) | A |
| a new level "air only" | a vehicle woken by air alone computes the whole physics | computes only the brake and `BrakeForce`; the full physics when a neighbour moves or the brake force falls on a gradient | B |
| `BrakeReleaser`, `BrakeDelaySwitch`, `AlarmChainSwitch` (`pneumatics.cpp`) | called locally they don't wake the vehicle (only `RunInternalCommand` wakes). On `staging` the local, hand and spring brakes wake it through `wake_for_brake()`, with `physics.sleepheld` on, and `brakes_changed_asleep()` wakes a vehicle whose brakes changed while asleep | waking on every change of the inputs; a condition of safe sleep | bug fix |

**Commands pending in every step:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `RunInternalCommand` / `RunCommand` (`commands.cpp`) | on `staging` the commands are an enum (`VehicleCommand`), parsed once in `PutCommand`; a command not cleared still goes again every step through the eleven groups of `RunCommand` | send only on a change (the rows below) | A (the enum: done on `staging`) |
| EIM sandbox (`SandboxAuto` → `Sandbox`, `body.cpp`) | every step `SendCtrlToNext(VehicleCommand::sandbox)`, whether the state changed or not | send only on a change | A |
| EP brake of FVel6/FVE408 (`UpdateEPBrake`, `pneumatics.cpp`) | every step `SendCtrlToNext(VehicleCommand::brake, EpForce)` down the unit; the next vehicle compares it in `SetInternalCommand` and runs it, waking itself, when it changed | the EP force stored at the receivers and computed locally | A |
| `MainsCheck` (`electrics.cpp`) | while the automatic start can't close the line breaker, `MainSwitch(true)` is called every step | a condition before sending | A |
| loading and unloading (`RunLoadCommand`, `LoadingDone`, `doors.cpp`) | throughout the exchange, every step: the cargo name copied and lowered, `ComputeMass` with a lookup of the cargo's weight by name (`Weights`) | the command parsed once, the mass of a load unit computed on assignment | A |
| `SendCtrlToNext(VehicleCommand::integratedController)` (`vehicle/dynamic/update.cpp`) | every batch, waking the consist on a change | the value read by the receivers rather than sent as a command | A |

**Forces and electrics (every step, every vehicle):**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `BrakeForce` (`body.cpp`) | block friction (`GetFC`, 2 virtual calls, 3× `exp`) computed also with the brake released, then multiplied by 0 | skip at K = 0; `exp(-Vel/25.7)` once instead of twice (`physics/friction.cpp`) | A |
| `GetTrainsetVoltage` / `GetTrainsetHighVoltage` (`electrics.cpp`) | 6–12 calls per locomotive per step, each reads the neighbours' data | one value at the start of the pass | A |
| `PowerCouplersCheck` (`electrics.cpp`) | 3× per vehicle per step, about 10 conditions each time; every freight wagon | an early exit without power couplers; the coupler type as a template parameter | A |
| `UpdateSpringBrake` (`pneumatics.cpp`) | every vehicle has a dummy cylinder; `PF` with a zero area still computes a square root | a flag "has a spring brake", skip without it | A |
| `update_doors` (`doors.cpp`) | about 40 operations per door per step in every wagon | an early exit when the doors are closed and nothing changes | A |
| `TableInterpolation` on `std::map` (`physics/components/internal.h`) | the characteristics of the diesel engine, the hydraulic transmission and the EIM searched in a tree every step; the EIM inverter linearly over 33 positions | flat sorted arrays with a remembered index | A |
| `Adhesive` (`body.cpp`) | up to 3× with the same arguments | once; for a wagon without drive and brake first a test `\|Fwheels\| > 0` | A |
| `dizel_Heat` (`diesel.cpp`) | every step, though the comment says "originally twice a second"; the state in `float` loses small increments at 10 ms | every 0.1–0.5 s with a summed step, or with a double accumulator; cheaper and more accurate | B |
| PLC (`scripting/ladderlogic.cpp`) | timers every 0.1 s, but the whole program every step | the program at the rate of the timers | B |
| pumps, fans, battery, compressor, lights | time constants from seconds to minutes | every 50–100 ms; staying every 10 ms: traction force, current, slip, couplers, cylinders, main pipe | B |

**Brakes:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `TReservoir::P()` (`physics/brakes.h`) | virtual, behind `shared_ptr`; the same pressure read up to 6× in one step | the value remembered in `Act()`, the reservoirs by value, `final` classes | A |
| `PF`, `PFVa`, `PFVd` (`physics/brakes.cpp`) | in a separate file, LTO off by default (`USE_LTO`) | inline in the header; an early exit at a zero area | A (on GCC an FMA is possible; the golden tests allow 10⁻⁹) |
| `GetDVc` | the pipe cross-section computed 2× per step; the flow of each coupler computed from both sides | the cross-section at load (A); the flow once per coupler (B) | A / B |
| `TKE::GetPF` (`physics/brakes.cpp`) | a `typeid` comparison every step | a flag set in `Init` | A |
| `TNESt3::GetPF` (`physics/oerlikonest.cpp`) | `CVs(BCP)` computed twice (`CelBCP` is computed once on `staging`) | once | A |
| `PLC()` of the distributor | called every step, though it depends only on the mass and the load | on a change of mass | A |
| the brake pipe of the consist | explicit flows (`GetDVc` of each vehicle, exchanged through the hoses once all have stepped, `UpdatePipeCouplers`), in the order of the vehicle table, not of the consist; a step of 10 ms at the edge of stability (6–9 ms) | an implicit solution of the whole consist (Thomas); it doesn't give a longer step, but removes the dependence on order and on FPS | B |

**Couplers, the vehicle loop and the AI:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `physics/couplerphysics.cpp`, `series()` | always 60 bisection steps (`series_iterations`), each with 2× a Newton loop of up to 50 iterations; for different devices (locomotive–wagon) always; the pair computed from both sides | stop when the interval doesn't change (A); Newton or Brent starting from the previous force, about 10× less computation (B) | A / B |
| `CouplerForce` (`couplers.cpp`) | the force of a pair computed by both vehicles; the second value overwrites the first | once per pair, written to both ends | A |
| `update_neighbours` → `ABuFindObject` (`vehicle/dynamic/consist.cpp`, `neighbours.cpp`) | each free end scans at least 50 m of track, also when asleep; k loose wagons on a siding is O(k²) | skip without changes on the track (a version mark); `CouplerDist` once per pair | A |
| `update_traction` (`basic_region` → `basic_cell`, `scene/scene.cpp`) | a full search of the traction in the cells in every batch for parallel spans, beyond the pantograph's width and without a wire | skip for a sleeping vehicle in the same position | A |
| ED/EP blending (`physics::ConsistBrakeBlending::DistributeForces`, `physics/consistbraking.cpp`) | 4 vector allocations and 6–8 passes over the consist per batch; a `while(test)` loop up to O(n²) | one consist buffer per batch; `FmaxEP` reused | A |
| `vehicle_table::update_coupler_physics` | every batch two `unordered_set`s built, distances with a square root | flags with an epoch number, a comparison of squared distances | A |
| the AI speed table (`vehicle/ai/speedtable.cpp`, `routescan.cpp`) | a vector allocated per track, a linear `TableNotFound` per event, a new table when trimming, `stable_sort` with a buffer | reusable buffers, removal in place | A |
| `QueueEvents` in `TTrackFollower::Move` (`world/TrkFoll.cpp`) | the "stays on the track" branch without the `m_events` condition the branch for a new track has | add the condition | A |

**Purely visual things computed in the simulation step:** `mMatrix` (a matrix inverse in `Move`), wheel angles, wipers, mirrors,
compartment lights, the load offset (`update_load_offset` every step), extrapolation for drawing. They can be computed when drawing,
only for visible vehicles (A). Not purely visual: the pantograph angle (contact with the wire), the axle clatter (records accelerations
read by the AI and the sleep test) and `fShade` (read by the AI). `update_exchange` and `toggle_lights` draw from the shared engine,
but with random streams per vehicle that stops mattering.

**Logs:** `WriteLog` and `ErrorLog` (`utilities/Logs.cpp`) check on `staging` whether the type of the log is turned off before
formatting (`ShouldSkipLog`), but the callers still build the text (`std::string` concatenation) before the call, and
`ErrorLog(std::string)` writes twice (the error stack and the log). Hot places: "Bad traction" (`vehicle/dynamic/update.cpp`,
`scene/scene.cpp`) can come every batch, "EVENT ADDED TO QUEUE" with every event from the queue. Building the text only when the type
is on (A).

The bugs found along the way are in the findings (`docs/world-format-findings.md`).

## Vehicle data in pctga: what weighs on the physics

A review of 1487 `.fiz` files of the SVN working copy, read by the rules of the loader (with includes expanded). Nothing in the data
was changed, and fixes of the data need a separate consent to an SVN commit.

**How often what the fixes concern occurs:**

| What | Vehicles | Meaning |
| --- | --- | --- |
| valves of the LSt family (LSt, EP2, EStED, EP1) | 864 | the bug in `PF1` (`docs/world-format-findings.md`) concerns most of the rolling stock |
| FVel6 / FVE408 controller (EP) | 190 / 4 | mostly EN57 and ED72; each manned one sends the "brake" command down the consist every step |
| asynchronous motors (EIM) | 184 | 161 with a sandbox that switches on automatically on slip (by default, without a key in `.fiz`) |
| diesel engines | 217 | 116 have a thermal model, which today is computed every step |
| spring brake | 261 | `ValveOnArea` = `ValveOffArea` everywhere |
| KE with disc brakes | 35 | concerns the `DiscFriction` change in KE; identical result |

The oddities found in the files are in the findings (`docs/world-format-findings.md`). Fixes of those files change how the vehicles
behave, so they go separately, with a description in the PR and an SVN commit after consent. The physics fixes of this section need
no change of the data.

**Order:**

1. Measurement: on `staging` the events and the AI are timed (`sim_events`, `vehicles_ai`); still to add: the cost per consist and a
   test scenery with hundreds of consists.
2. Group A from the tables: optimisations only, runs compared bit for bit through `physicslog`.
3. Commands only on a change, and early exits. Still group A, and it already unlocks part of the sleep.
4. The fixed step with interpolation.
5. Real sleep and the "air only" level, starting from `physics.pipewake` and `physics.sleepheld`.
6. Slow subsystems less often, an implicit brake pipe, a faster coupler solver.

**Progress:** #515 (open, against `master`, branch `perf/physics-f0-safe`):

- Measurement: the AI and event timings and the count of the vehicles awake ("vehicles awake: N of M"). On `staging` the same
  measurements came in through other changes (`sim_events`, `vehicles_ai`, the awake counts of the debug panel), so on `staging` the
  PR comes down to its savings.
- First A fixes: a shared `exp` in the P10Bg and P10Bgu friction, the material of the KE brake set once in `Init` instead of a `typeid`
  every step, the pipe cross-section computed once in `GetDVc`, the ED/EP blending buffers without an allocation in every batch. None
  of the four is on `staging` yet.
- Check: 639/639 tests, golden runs recorded on the code before the change and compared bit for bit
  (`EU07_UNIT_TESTS_GOLDEN_EXACT=1`), with no difference. The ED/EP blending and the counters lie outside the core the tests cover.
  There the identity follows from the code (the same computations, another place in memory), without a run in the game.

## Stages

These stages are the physics' own and don't wait for the world format, except where said.

- **P0:** measurement and fixing the dependence of the simulation on the renderer, the camera and the local player
  (`physics.roadlod` included). On `staging`, before the streaming of layers (step 3 of the world format plan).
- **P1:** the physics on the threads of `worker_pool`: done on `staging` (above, "Parallelism by consist"). What's left of it, the
  serial commit and the draws by name for a network session, goes with the multiplayer.
- **P2:** level F1, a consist as one body.
- **P3:** level F2, timetable motion.

P0 doesn't depend on the format, and P1 is done. Without P2 and P3, a scenery of the whole of Poland with hundreds of AI trains won't run.

Multiplayer comes last, after the physics is improved (P0–P3). The current network has been analysed already: the master sends the
time step and the commands executed, and a client joins by replaying the whole session from the start. The conclusions for the physics
are above (P0). A full design of the network will come as a separate document when the physics is ready.

## Open decisions

| | Topic | Options |
| --- | --- | --- |
| D2 | Per-vehicle random streams | no longer open: the engines keyed by name are there for the test runs and `world.regions` (#676); for a network session they go behind a switch, as `AGENTS.md` asks, with the multiplayer |

Still to settle: the thresholds of the transitions between F0, F1 and F2 (the F0 radius settled on 26.11.2026: 5 km from the player;
for a dispatcher, from the signal box).
