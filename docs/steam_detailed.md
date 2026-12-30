# Detailed steam locomotive model (`physics/steam/`, namespace `steam::detailed`)

A crank-angle-resolved model of a two-cylinder simple-expansion steam locomotive, as a **standalone library**. Nothing in it
is wired into the vehicle physics (`physics/vehicle.h`, `physics/components/`): the integration is a change of its own. It is built into `eu07_core`
and tested, but the game doesn't call it, so it changes nothing in the simulator, in the scenery files or in the vehicle files.

## Relation to #504

[#504](https://github.com/MaSzyna-EU07/maszyna/pull/504) (`McZapkie/steam.cpp`, namespace `steam`) is a lumped model: one
control volume for the boiler, mean cylinder cycle, parameters of a Ty2. This library is the other end of the scale: the cycle
is integrated over the crank angle, with the valve gear solved exactly, wall heat exchange, the fire bed, the draught
balance and the superheater. The two don't share a name (`steam/` directory and `steam::detailed` here, `steam.h/.cpp`
and `steam` there), so they coexist. A lumped model may be fitted to the detailed one, or the detailed one may serve as a
reference for it.

## Layout

| File | Contents |
| --- | --- |
| `properties` | IAPWS-IF97 regions 1, 2 and 4 as tables (ln p × superheat grid, built once); equilibrium state from energy and volume; orifice flow |
| `valve_gear` | Heusinger (Walschaerts) gear: piston, valve, die block solved by Newton on the exact geometry; port openings, events, cutoff ↔ reverser position |
| `engine` | steam chest, four cylinder chambers, exhaust, blast nozzle, cylinder walls, friction; `engine::step(dt, omega, input)` |
| `boiler` | fire bed, firebox, tubes and flues with the superheater elements, draught with the ejector, water and steam in equilibrium, safety valves, carry-over, fusible plug |
| `locomotive` | engine + boiler + injectors, air pump, generator, heating and the stores of the tender; outputs in the units of the simulation |
| `parameters.h` | all parameters, with the Pt31 as the default and the source of each value in a comment |

## What the game gives and takes

`locomotive::step(dt, omega, controls, environment)` takes the angular velocity of the driving wheels (rad/s) and the controls,
and returns the force at the rims, the torque, the boiler state, the stores and the masses. Adhesion, slip, resistances and
brakes stay in the game. Units: bar gauge, °C, kW, N, N m, kg, kg/s, m; inside the library SI.

A call takes at most one second of the time it is given (`steam::detailed::longest_step`) and drops the rest. The code that
calls it advances a longer time in parts of a second at most; otherwise the locomotive falls behind the vehicle it drives.
A step that isn't a positive finite number changes nothing.

The coal and the water come out of the tender: with it empty the firing and the injectors give nothing. The injectors need
some 3 bar in the boiler (`boiler::takes_feed()`); under it they feed nothing and take no water. `feed_flow` is what reached
the boiler. The blowdown asked for is the flow at the working pressure: a lower pressure drives less of it, as through an
orifice, and it ends with the water. The blower blows nothing without a pressure over the air outside.

## Limits

* The boiler is a boiler in steam: its pressure is looked for between 0.6 and 24.5 bar absolute (86 °C saturated at the low
  end). A boiler left to cool stays at 0.6 bar, so lighting up from cold isn't modelled.
* The engine goes up to 150 rad/s of the driving wheels (about 500 km/h); a faster turn is taken as that.

* The steam tables reach 575 K over saturation, which is about 800 °C at the highest pressure. Hotter steam is taken on along
  a straight line from there. They end at 25 bar absolute: denser steam than that has no right state in them.
* With the gear against the motion and the regulator open the steam gets far too hot: some 750 °C at 30 km/h with the reverser
  at -0.5, 1000 °C and more faster or in full gear. The work of the wheels heats the steam between the cylinders and the steam
  chests, and it leaves by the relief valves only: the model has no flow back through the regulator into the boiler, and none
  of the smokebox gases into the cylinders. Don't take the figures of such braking for right.

## Cost

One simulated minute of `locomotive::step()` at 60 steps a second, on one core of a 2.3 GHz Xeon, GCC 13 `-O3`:

| Speed | Work for the minute | Share of one core |
| --- | --- | --- |
| standing, regulator shut | 1.0 s | 2% |
| 5 km/h, 80% cutoff | 2.2 s | 4% |
| 60 km/h, 30% cutoff | 2.7 s | 4% |
| 100 km/h, 25% cutoff | 2.9 s | 5% |

The engine takes most of it: its substeps don't get fewer at low speed. It decides how many locomotives a scenery can run
this model for, and at what time acceleration.

## Verification

The code is a port of the Python reference model of the Pt31. That model is kept with the Pt31 project of the author, not
in this repository. What it gives in fifteen steady states (speed 20-110 km/h, cutoff 20-50%) is in
`docs/steam_detailed_reference.json`, one record per state with every output of the model (the names are the Polish ones of
the model, each with its unit at the end: `cisnienie_kotla_bar`, `spalanie_kg_s`, `temp_dymnicy_C`...). The boiler test takes
its state and its figures from the first record. The engine figures of the tests come from runs of the engine of that model
alone, on steam of a fixed state, with the inputs `run_engine()` of the test repeats.

`tests/unit/test_steam_detailed.cpp` holds the checks:

* steam tables against IAPWS-IF97 values (the full tables agreed with the reference CSV to 7·10⁻⁷),
* valve gear: cutoff reached, events in order, marching equal to following,
* engine: torque, steam flow and indicated power at 60 km/h, at a crawl, in reverse gear, with the regulator shut (≤ 1%),
* boiler: the steady state at 20 km/h / 50% cutoff (≤ 0.5%, the reference file is the state after a step).
* the balances and the limits, which have no reference figure: the mass and the energy of the boiler, the feed, the safety
  valves, the fusible plug, the blower and the blowdown, the cylinder cocks, the stores of the tender, bad time steps.

## Not in this change

* no change in the vehicle physics (`physics/vehicle.h`, `physics/components/`), the `.fiz` format or `eu07.ini`; no data is needed from the SVN,
* the `.fiz` section that would fill `parameters` is not defined yet; that belongs with the integration,
* the model keeps the assumptions of the reference model one to one (they are marked "assumed" in `parameters.h`).
