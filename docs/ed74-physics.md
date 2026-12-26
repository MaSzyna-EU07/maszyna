# ED74 (Pesa 16WEk): the emergency position of the universal controller and the power limit of the whole train

The ED74 is a four-car EMU (310Bak + 411Bak + 411Bbk + 310Bbk) with four induction motors, and it runs in trains of up to three
units. The simulator has the parts it needs, except two, which come in this branch:

- **an emergency brake position of the universal controller** (`EIMCtrlType=3`, the positions in the `UCList`). The Elf's
  controller (`EIMCtrlType=2`) had one with `EIMCtrlMainEmergency=Yes`; the key now does the same for the first row of a `UCList`.
  A second key, `EIMCtrlEmergencyVent=No`, makes a position which leaves the brake pipe charged;
- **the most power the whole train takes from the line** (`TrainPmax`), shared by the units coupled in multiple.

All the keys are optional. Without them a vehicle is read and runs exactly as before.

There is no ED74 in the game yet: [`docs/ed74_v1`](ed74_v1) holds the data of its cars until there is a model of it, and the unit
test `tests/unit/test_ed74.cpp` reads those very files through the parser of the game.

## The sources

- **L1**: L. Lipiński, M. Miszewski (PESA), TTS 1-2/2010, p. 56-60: the tractive force, the power, the current of the line, the
  limit of 4 MW (formula 1), measured and simulated runs of trains of two and three units.
- **S1**: *Podręcznik dla maszynisty elektrycznego zespołu trakcyjnego 16WEk*, 4th edition: the controllers (p. 23-25), the brakes
  (p. 66-85).
- **L3**: TSA, the data of the traction motor TMF 59-39-4.

A figure none of them gives is marked as assumed below.

## The emergency brake position

The unit has two brake controls (S1 p. 23-25): the drive and brake controller with the positions R, BP, V, J and S, for the
motors, the electrodynamic and the electropneumatic brake, and a separate one for the pneumatic train brake. R is the emergency
brake and a stable position.

The universal controllers of the game which reach the emergency brake do it with `IntegratedBrakePN=Yes`: each position of the
controller is a position of the train brake. The ED74 can't be written so, as its two controls are independent.

| Key (`.fiz` Cntrl) | Default | Meaning |
|---|---|---|
| `EIMCtrlMainEmergency` | `No` | The lowest position of the controller is an emergency brake. With `EIMCtrlType=3` it is the row 0 of the `UCList`, which `MCPN` counts already. It asks for all of the braking at once, whatever the steps of its row. |
| `EIMCtrlEmergencyVent` | `Yes` | `Yes`: the position vents the brake pipe, as the Elf's does. `No`: the brake pipe stays charged and the brakes of the consist (`Blending:`) apply all the friction braking they have, without the limit of the service braking (`MED_amax`); the motors don't brake then unless `abed` is set, as with the emergency position of the driver's valve. |

**Assumed:** `EIMCtrlEmergencyVent=No` for the ED74. S1 has the vent valves of the brake pipe worked by the vigilance device, the
RadioStop and the passengers' handles (p. 79) and the emergency loop raising the pressure through the electropneumatic valves
(p. 69), and doesn't say what R does to the pipe or to the motors.

## The power of the whole train

L1 formula 1: the train takes at most 4 MW from the line; 250 kW of it go to the auxiliaries of each unit and the drive has the
efficiency of 0.92. One unit never gets there; the units of a longer train share it.

| Key (`.fiz` Engine, `EngineType=ElectricInductionMotor`) | Default | Meaning |
|---|---|---|
| `TrainPmax` [kW] | 0: no limit | The most power all the vehicles coupled in multiple take from the line together, their auxiliaries among it. |

The limit covers the vehicles joined by the control coupling which have the key, the lowest of their values. What they use with no
load (`I0`), their motors cut out or not, comes off it first. Each takes a part of the rest in proportion to the traction power
(`Pmax`) of its working inverters, so what a unit with its motors cut out leaves goes to the others (**assumed:** L1 gives the
shares for equal units only). It reaches the wheels through the losses of the drive (`cim`, `cfu`, `p`), as with the limit of the
current (`Imax`). It limits the traction only, not the braking.

The force of each unit at 60 km/h in a train of one, two and three: 153, 97 and 60 kN.
