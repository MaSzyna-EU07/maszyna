# E6ACT Dragon and E6MST Dragon 2: two electric locomotives with induction motors, by their manuals

The two locomotives of Newag share the body, the bogies and the motors, and differ in how their drive and their brakes
behave. The game already has the drive with induction motors; what it lacked for them is on this branch
(`feat/dragon-physics`), each part switched on by optional keys of the `.fiz`. Without the keys a vehicle runs exactly as
before: the unit tests and the golden traces of every vehicle of the game pass number for number.

The sources: **D1**, the maintenance manual of the E6ACT (DTR 015920-3, 2013), and **D2**, the operating manual of the
E6MST (NS/E6/3761/19, 2021); the pages are those of the PDF. `docs/dragon/e6act.fiz` and `docs/dragon/e6mst.fiz` say for
each group of numbers where it comes from: the text (t), read off a curve (c), worked out from those (w) or assumed (a).
`tests/unit/test_dragon.cpp` reads those very files through the parser of the game and drives them against the curves.

## The keys

| key | what it does | E6ACT | E6MST |
|---|---|---|---|
| Engine `EDInverterLoss=Proportional` | with inverters out the electrodynamic brake goes on with the working ones | assumed: each axle has its own inverter (D1 p. 9), the curve isn't given | D2 p. 34: half the drive gives half the curve |
| `EDFList:` ... `END-EDF` | the most force of the electrodynamic brake by the speed | none: 150 kN and 5000 kW (D1 p. 9, 31) | D2 p. 34 |
| Engine `EDLimitPN`, Brake `UBB3=64` | the limit of the electrodynamic brake to the force of the air brake, switched by the driver | none | 102 kN, D2 p. 190 |
| Engine `EDEmergencyOff` | an emergency braking goes by the air alone | D1 p. 46; the 3.0 bar assumed | assumed: D2 doesn't say it |
| `PvsU:` ... `END-PVU` | the power by the voltage of the line | not known | D2 p. 363 |
| Cntrl `OMPAuto`, `BPFillRate` | the overcharge after a braking, the rate of the release | not known | 0.2 bar; 3.5 to 4.9 bar in 5 s, D2 p. 110 |
| Brake `MinCP2` | the second compressor | two compressors, but not when the second one starts | 7.5 bar, D2 p. 113 |
| Param `AutoSand=No` | no sand by itself for slipping wheels | not known, as before | D2 p. 182 |

`docs/behaviour-changes.md` has what each key does in full.

## What to know about them

- `EDFList:` is a limit besides `Fh` and `Ph`, not in their place: the lever and the blending ask for a share of `Fh`. The
  E6MST's curve starts at 154.6 kN and its text gives 150 kN, so the text comes first under 66 km/h.
- `EDLimitPN` is of the whole vehicle. With half of the inverters out the others give their half of the curve, up to it.
  With the limit on, the train brake counts 102 kN of the motors as the whole braking and lets no air in besides. The cab has
  no lamp for it yet, a press is written to the log.
- The overcharge of `OMPAuto` comes in when the handle is back at 4.9 bar, and a braking lets it out, so that a full braking
  after a short release ends at the same pressure as any other.
- Vehicles in multiple keep their own limit: the button works in the vehicle with the driver.
- `PvsU:` is multiplied with `Pmax` and the table by the speed, so at a low speed the whole force is still there with the
  voltage down (D2 p. 363).
- `EDEmergencyOff` tells an emergency braking by the pressure of the brake pipe. A full service braking of the E6MST
  leaves 3.4 bar in it (1.6 bar down, D2 p. 109), and `MHZ_K5P` does the same, so 3.0 bar is between the two.

## What isn't there

The force of the E6MST for a short time and for long (410 kN is the short-time curve; how long it may last isn't given),
the regulator of the wheel slip, the blending by bogie with fewer than two motors working on one (D2 p. 211), the
regeneration into the line and its limits, and the 25 kV AC system. The full service braking of the E6ACT to
3.5 bar (D1 p. 46): `MHZ_K5P` goes to 3.4 bar with every vehicle.
