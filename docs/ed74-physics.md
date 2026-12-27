# ED74 (Pesa 16WEk): the emergency position of the universal controller and the power limit of the whole train

The ED74 is a four-car EMU (310Bak + 411Bak + 411Bbk + 310Bbk) with four induction motors, and it runs in trains of up to three
units. Two parts it needs come in this branch; what is still missing is listed at the end:

- **an emergency brake position of the universal controller** (`EIMCtrlType=3`, the positions in the `UCList`), with a key of its own,
  `UniCtrlEmergency`. The Elf's controller (`EIMCtrlType=2`, `EIMCtrlMainEmergency`) is another one and stays as it is;
- **the most power the whole train takes from the line** (`TrainPmax`), shared by the units coupled in multiple.

All the keys are optional. Without them a vehicle is read and runs exactly as before.

There is no ED74 in the game yet: [`docs/ed74_v1`](ed74_v1) holds the data of its cars until there is a model of it, and the unit
test `tests/unit/test_ed74.cpp` reads those very files through the parser of the game.

## The sources

- **L1**: L. Lipiński, M. Miszewski (PESA), TTS 1-2/2010, p. 56-60: the tractive force, the power, the current of the line, the
  limit of 4 MW (formula 1), measured and simulated runs of trains of two and three units.
- **S1**: *Podręcznik dla maszynisty elektrycznego zespołu trakcyjnego 16WEk*, 4th edition: the controllers (p. 23-25), the brakes
  (p. 66-85).
- **L2**: S. Judek, K. Karwowski, L. Lipiński, M. Miszewski, Pojazdy Szynowe 3/2011, p. 25-29 (doi 10.53502/RAIL-139544): the mass
  of 156 t.
- **L3**: TSA, the data of the traction motor TMF 59-39-4.
- **L5**: pl.wikipedia.org, *ED74*: the wheels of 840 mm, the wheelbase of the bogies, the length of 80.33 m, 160 km/h, 310 seats. It gives
  158.9 t for the mass, where the files keep to L2.

## Where the figures of the files come from

Most of the figures of the brakes aren't in any source found so far. *Fitted* is a figure chosen so that the equations of the
simulator give a measured or published run; *assumed* is one with no source, *typical* one usual for an EMU.

| Section, keys | Figures | Where from |
|---|---|---|
| `Param` `M`, `Mred` | 46.8 / 31.2 t, 6.8 / 1.0 t | The unit, 156 t and 10 % of rotating masses: L2, L1. The split between the cars: **assumed**, the same load of every axle |
| `Param` `Vmax`, `PWR` | 160 km/h, 1000 kW | L5, L3 (two motors of 500 kW) |
| `Dimensions` | L 20.08, `Cx` 0.385 | A quarter of the unit, L5. `Cx` fitted to the resistance of L1 |
| `Wheels` `D`; `Axle`, `Ad`, `Bd`, `Rmin` | 0.84; Bo'1', 1'1'; `Ad` 2.5 | L5. The rest **assumed**; the bogies shared by two cars are cut in two |
| `Brake` `BrakeValve` | `EStED` | **Assumed**: S1 has a KE valve (p. 67, 70), a KE0dvK in its EP version (p. 79, 83); this is the valve of the game whose cylinders the blending with the motors works through |
| `Brake` `NBpA`, `BCN` | 2, 6 / 4 | S1 p. 70 |
| `Brake` `MaxBP`, `BCR`, `BCM`, `BRE`, `TareMaxBP`; `MaxBPMass` | 3.8, 4.106, 3.43 bar; 52.9 / 35.3 t | **Assumed**: chosen for 1.2 m/s² at every load. The real distance of an emergency braking may be up to half longer |
| `Brake` `MinCP`, `MaxCP`, `HiPP` | 7.7, 9, 5 bar | S1 p. 22, 66 |
| `Brake` `BVV`, `Vv`, `CompressorSpeed`; the rows of the brake positions | | **Assumed**, typical |
| `SpringBrake` | `MBF` 3.66 | **Assumed**: holds on 40 ‰ loaded; the rest typical |
| `Load`, `Doors`, `BuffCoupl`, `Security`, `Light` | `AwareMinSpeed` 11 km/h | 310 seats: L5. The speed: S1 p. 43 has it for the SHP; **assumed** the same for the vigilance device. The rest typical |
| `Cntrl` `EIMCtrlType`, `UCList` positions | R, BP, V, J, S | S1 p. 23-24. The rates of S and BP (0.15 and 0.25 a second): **assumed** |
| `Cntrl` `UniCtrlEmergency` | `Blending` | **Assumed**, see below |
| `Cntrl` `SBD`, `SBDReleaseDelay` | 0.6 m/s², 1 s | **Assumed** |
| `Cntrl` `BrakeHandle`, `LocBrakeHandle` | `MHZ_K5P`, `FD1` | **Assumed**: the nearest valve of the game to the five positions of S1 p. 25; the second one the code requires |
| `Cntrl` `MainInitTime`, `ConverterStartDelay` | 5, 10 s | **Assumed**, near the times of S1, which measures something else: about 5 s from the start to the picture on the screen (p. 17) and about 10 s from the start of the converters by themselves to the sign of the compressors working (p. 21). The keys delay the line breaker and the start of the converter |
| `Power` `MaxVoltage`, `MinV` | 4000, 2000 V | L1 fig. 2. The rest typical |
| `Engine` `Trans` | 71:343 | **Assumed**: 4.831, published for the Elf and not for the ED74; it agrees with the force and the torque of L1 to 0.3 %. The two numbers aren't those of the teeth |
| `Engine` `cfu`, `fcfu`, `p`, `cim`, `dfic`, `icif`, `Uzmax` | `Uzmax` 2340 V | Worked out from the rating of the motor (L3) and the efficiency of 0.92 (L1) |
| `Engine` `F0`, `Pmax`, `I0`, `dfmax` | 101.55 kN, 1278 kW, 42.5 A | L1 fig. 3, half of the unit; `dfmax` fitted to it |
| `Engine` `Imax`, `TrainPmax` | 552 A, 4000 kW | L1 fig. 2 (all the power from 2700 V), formula 1 |
| `Engine` `Fh`, `Ph`, `Uzh`; `MED_amax` | 93.2 kN, 1442 kW, 2855 V, 1.086 | Fitted to the measured runs of L1 fig. 9 and 11 |
| `Engine` `Vh0`, `Vh1` | 5, 8 km/h | S1 p. 69 |
| `Engine` `DU`, `abed`, `edep`; `MED_FirstDelayED`, `MED_ScndDelayED` | 10 V, 0, 1.3 | **Assumed** |

## The emergency brake position

The unit has two brake controls (S1 p. 23-25): the drive and brake controller with the positions R, BP, V, J and S, for the
motors, the electrodynamic and the electropneumatic brake, and a separate one for the pneumatic train brake. R is the emergency
brake and a stable position.

The universal controllers of the game which reach the emergency brake do it with `IntegratedBrakePN=Yes`: each position of the
controller is a position of the train brake. The ED74 can't be written so, as its two controls are independent.

| Key (`.fiz` Cntrl) | Default | Meaning |
|---|---|---|
| `UniCtrlEmergency` (`EIMCtrlType=3`) | none | The row 0 of the `UCList`, which `MCPN` counts already, is an emergency brake: it asks for all of the braking at once, whatever the steps of its row. `BrakePipe`: it vents the brake pipe of the train. `Blending`: the brake pipe stays charged and the blending of the brakes of the consist asks for the most the friction brakes give at the load, without the limit of the service braking (`MED_amax`); that of each car (`edep`) stays. The motors don't brake then unless `abed` is set, as with the emergency position of the driver's valve. |

- `Blending` works only when the unit is driven from a vehicle with `EngineType=ElectricInductionMotor`: elsewhere the brakes aren't
  blended, so it is taken as `BrakePipe`. An engine of another type gets a line in the log; a car without one (`EngineType` none), as
  the trailers of the ED74, doesn't: the key does nothing in it unless the unit is driven from its cab, and vents the pipe then.
- With another `EIMCtrlType` the key is ignored, with a line in the log.
- With `Blending` only the vehicles joined by the control coupling brake. One coupled by the brake pipe alone, hauled behind the unit,
  doesn't brake in this position, as nothing in its pipe changes; the train brake stops it.
- With `IntegratedBrakePN=Yes` the row 0 sets the train brake too, and its emergency position vents the pipe either way.
- The controller needs a position without power above the row 0. Without one the key is ignored, with a line in the log.
- The AI doesn't go to this position when it brakes or takes the power off, driving from a car without an engine included.

**Assumed:** `Blending` for the ED74. S1 has the vent valves of the brake pipe worked by the vigilance device, the
RadioStop and the passengers' handles (p. 79) and the emergency loop raising the pressure through the electropneumatic valves
(p. 69), and doesn't say what R does to the pipe or to the motors.

## The power of the whole train

L1 formula 1: the train takes at most 4 MW from the line; 250 kW of it go to the auxiliaries of each unit and the drive has the
efficiency of 0.92. One unit never gets there; the units of a longer train share it.

| Key (`.fiz` Engine, `EngineType=ElectricInductionMotor`) | Default | Meaning |
|---|---|---|
| `TrainPmax` [kW] | 0: no limit | The most power all the vehicles coupled in multiple take from the line together, their auxiliaries among it. |

The limit covers the vehicles joined by the control coupling which have the key, the lowest of their values. Of the auxiliaries it counts
what is in the current with no load (`I0`), their motors cut out or not, which comes off it first: the heating, where the vehicle has it
apart, isn't counted. A unit with its line breaker open takes nothing, and one running on its genset is outside the limit. Each takes a part of the rest in proportion to the traction power
(`Pmax`) of its working inverters, so what a unit with its motors cut out leaves goes to the others (**assumed:** L1 gives the
shares for equal units only). It reaches the wheels through the losses of the drive (`cim`, `cfu`, `p`), as with the limit of the
current (`Imax`). It limits the traction only, not the braking.

The force of each unit at 60 km/h in a train of one, two and three: 153, 97 and 60 kN.

## What is still missing

- **The AI doesn't drive the ED74.** With an electric drive on the universal controller it neither asks for power nor brakes with
  the controller; the vehicles of the game with this controller are diesels, driven another way. The AI brakes with it only with
  `IntegratedLocBrake=Yes`, then with the position above the emergency one.
- **The power by the voltage of the line** isn't as in L1 fig. 2: it falls only through `Imax`. At 80 km/h and 2400 V the unit gives
  102 kN in place of 65.7, at 3900 V 115 in place of 28.8.
- **The electrodynamic brake of a car with one inverter cut out** goes off altogether; no source tells what the ED74 does.
- The hand-over between the brakes at 8 to 5 km/h is by the speed, not by the time and the jerk of S1 p. 69.
