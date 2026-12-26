# BR 189 (Siemens ES64F4): the physics of a four-system locomotive

[`docs/br189_v1/es64f4.fiz`](br189_v1/es64f4.fiz) is the physics file for the BR 189 of the game, for the variants that
run in Poland. Its numbers come from the locomotive's own instructions: S1, (4)E44010-B0552-U990 version 2.0, and S2,
A6Z00035888841 index B. The comments of the file give the page of each, or say that it is assumed. The unit test
`tests/unit/test_br189.cpp` reads that very file through the parser of the game and compares it with the diagrams.

All the keys below are optional and belong to any vehicle with induction motors. Without them a vehicle runs as before.

## Where the braking energy goes (`Engine:`)

| key | meaning | without the key |
|---|---|---|
| `PhRes` | the most power at the wheels the resistors take [kW]; `0`: there are none, and the brake gives way as the line stops taking the energy | `Ph` limits the brake whoever takes the energy |
| `RecupOff=Yes` | nothing goes back to the line | it does |
| `RecupVMax` | the voltage of the line from which it takes no more [V] | `MaxVoltage` of `Power:` |

A BR 189 brakes with 150 kN up to 140 km/h into a line that takes the energy, and with 2600 kW on its resistors: 94 kN at
100 km/h (S1 p. 38-39).

## The electrodynamic brake by the setting of the delays (`EimEDLevel:`)

`G`, `P`, `R` [kN]: the most force of the electrodynamic brake at each setting, whether the train brake or its own lever asks
for it. A setting left out has `Fh`.

These are the levels of the basic setting of a BR 189, the same in a full service and in an emergency application (S2 p. 95,
99). The networks of DB (90, 90 and 130 kN), OBB (100 kN up to 40 km/h) and RFI (none in an emergency application, S1
p. 73) have their own, picked by the country and not by the voltage, and the file doesn't have them. The older S1 (p. 73)
gives 100 kN in an emergency application at G and P.

## The driver's limit of the line current (`Engine:`)

`LineCurrentLimit` is the highest setting [A], `LineCurrentLimitMin` the lowest. `LineCurrentReserve` is the part of the
setting that is left for the auxiliaries. The vehicle starts with no limit. The vehicle command `LineCurrentLimit`, which a
scenery gives with its amperes (0 for none) and a second value of 0, sets it in all the locomotives in multiple; the cab has no command for it yet.
The screens of the cab get `line_current_limit`. The setting doesn't touch the brake nor a
genset.

## Supply systems (`SupplySystem1:` to `SupplySystem4:`)

A line for each system: `Volt`, `MinV` and `MaxVoltage` are needed, `TripVoltage`, `Pmax`, `Imax`, `I0`, `Uzmax`, `Uzh`,
`Ph`, `PhRes`, `RecupOff`, `RecupVMax` and `LineCurrentReserve` take the place of the keys of `Power:` and `Engine:` while the system is
selected; a section given again replaces the one before. `Delta=Yes` joins the motors in delta, as a BR 189 does under 1.5 kV (S1 p. 103). The system is picked by the
voltage of the wire, up to `TripVoltage`, while the line breaker is open; a voltage out of its range opens the breaker first (with
`PantRequiresMain=Yes`, whose breaker holds without voltage, only one over the range does). The screens get
`supply_voltage_nominal`.

`TripVoltage` of `Power:` is the voltage over which the line breaker opens, 200 V over `MaxVoltage` without it.

## The vigilance device

No new key: `AwareSystem=Active,Sifa` with `MaxHoldTime=0` counts the pedal held and the pedal let go at once, as the
time-time Sifa does (S1 p. 191-193). The button works the other way round: pressed is the pedal let go.

## Against the diagrams

| what | speeds | difference |
|---|---|---|
| traction at 15, 25, 3 and 1.5 kV (S1 p. 38) | 10-139 km/h | under 0.5 % |
| traction with 600 A set at 3 kV (S1 p. 281) | 20-40 km/h | under 0.1 % |
| braking into the line (S1 p. 38) | 10-139 km/h | under 0.5 % |
| braking on the resistors (S1 p. 39) | 10-139 km/h | under 0.6 % |
| levels G, P, R of the basic setting, full and emergency (S2 p. 95, 99) | 60 km/h | under 0.5 % |

## What the file assumes

- Under 15 and 25 kV full power from 0.9 of the nominal voltage, the currents from the efficiency of 3 kV.
- The lowest and the highest setting of the current limit (200 and 2400 A).
- The auxiliaries: 180 kW with the drive running (`I0`), 360 kW against a set current (`LineCurrentReserve`).
- The rotating masses (`Mred`, `AIM`) and the output of the compressor.
- The running resistance, the brake linings and the return force of the cylinders, taken over from a BR 285 by mass.
- The parameters of the motors that don't show in the force (`dfmax`, `icif`).
- `Vh1=5.6` is where the brake into the line has its whole force; on the resistors S1 p. 39 has it from about 3 km/h.
- `PhRes=2200` under 1.5 kV is the diagram of S1 p. 39 and S2 p. 50; the table of S1 p. 27 says 2400 kW.

## What the SVN needs

`docs/br189_v1/es64f4.fiz` in place of `dynamic/pkp/e189_v1/es64f4.fiz.inc`, once a build with this
branch is out. An older build
leaves out the new keys: it then drives the locomotive under 3 kV alone, brakes with 150 kN at every setting and with `Ph`
on the resistors too.
