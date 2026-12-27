# E6ACT Dragon and E6MST Dragon 2: two electric locomotives with induction motors, by their manuals

The two locomotives of Newag share the body, the bogies and the motors, and differ in how their drive and their brakes
behave. The game already has the drive with induction motors; what it lacked for them is on this branch
(`feat/dragon-physics`), each part switched on by optional keys of the `.fiz`. Without the keys a vehicle runs exactly as
before: the unit tests and the golden traces of every vehicle of the game pass number for number.

The sources: **D1**, the operating manual of the E6ACT (DTR 015920-3, volume 2, 2013), and **D2**, the operating manual of the
E6MST (NS/E6/3761/19, 2021); the pages are those of the PDF. `docs/dragon/e6act.fiz` and `docs/dragon/e6mst.fiz` say for
each number where it comes from: the text (t), read off a curve (c), worked out from those (w) or assumed (a).
`tests/unit/test_dragon.cpp` reads those very files through the parser of the game and drives them against the curves.

## The keys

| key | what it does | E6ACT | E6MST |
|---|---|---|---|
| Engine `EDInverterLoss=Proportional` | with inverters out the electrodynamic brake goes on with the working ones | assumed: each axle has its own inverter (D1 p. 9), the curve isn't given | D2 p. 34: half the drive gives half the curve |
| `EDFList:` ... `END-EDF` | the most force of the electrodynamic brake by the speed | none: 150 kN and 5000 kW (D1 p. 9, 31) | D2 p. 34 |
| Engine `EDLimitPN`, Brake `UBB3=64` | the limit of the electrodynamic brake to the force of the air brake, switched by the driver | none | 102 kN, D2 p. 190 |
| Engine `EDEmergencyOff` | an emergency braking goes by the air alone | D1 p. 46; the 3.0 bar assumed | assumed: D2 p. 215 has only the line breaker opened, by the valves on the desk |
| `PvsU:` ... `END-PVU` | the power by the voltage of the line | not known | D2 p. 363 |
| Cntrl `OMPAuto`, `BPFillRate` | the overcharge after a braking, the rate of the release | not known | 0.2 bar; 3.5 to 4.9 bar in 5 s, D2 p. 110 |
| Brake `MinCP2` | the second compressor | two compressors, but not when the second one starts | 7.5 bar, D2 p. 113 |
| Param `AutoSand=No` | no sand by itself for slipping wheels | not known, as before | D2 p. 182 |

`docs/behaviour-changes.md` has what each key does in full.

## What to know about them

- `EDFList:` is a limit besides `Fh` and `Ph`, not in their place: the lever and the blending ask for a share of `Fh`. The
  E6MST's curve starts at 154.6 kN and its text gives 150 kN, so the text comes first under 66 km/h.
- `EDLimitPN` is of the whole vehicle. With half of the inverters out the others give their half of the curve, up to it.
  With the limit on, a full braking by the train brake is 102 kN of the motors and no air besides. One asking for less is
  as without the limit, with inverters out too (assumed: D2 speaks of the most force only). That it is off at the start is
  assumed as well. The cab has no lamp for it yet, a press is written to the log.
- The lever of the electrodynamic brake asks for a share of the full service braking (about 102 kN), as with every induction motor
  drive of the game. The motors give their 150 kN, or the 102 kN of the limit, and no air comes; with half of the inverters out
  they give 75 kN and the air about 1 bar, and with all of them out the air brakes alone, up to 2.9 bar.
- The AI doesn't use the lever of the electrodynamic brake. It brakes a train with the train brake, which brings the motors in, and
  a light engine with the independent brake, which is of the air alone.
- The overcharge of `OMPAuto` comes in when the handle is back at 4.9 bar, and a braking lets it out by 0.03 bar/s, so that
  a full braking after a short release ends at the same pressure as any other; the first seconds of it may be weaker.
- Vehicles in multiple keep their own limit: the button works in the vehicle with the driver.
- `PvsU:` is multiplied with `Pmax` and the table by the speed, so at a low speed the whole force is still there with the
  voltage down (D2 p. 363). The voltage it goes by is smoothed over 0.5 s: the force draws the voltage down, and without that
  the two swung against each other far from the substation. The number is of the model, not of the locomotive.
- The spring brake holds both on 45 per mille, which only D1 p. 47 gives. It works on four wheelsets of the E6ACT there and on
  every one of the E6MST (D2 p. 26); the game has one force for all the axles.
- `EDEmergencyOff` tells an emergency braking by the pressure of the brake pipe. A full service braking of the E6MST
  leaves 3.4 bar in it (1.6 bar down, D2 p. 109), and `MHZ_K5P` does the same, so 3.0 bar is between the two.

- With `AutoSand=No` the sand is the driver's: the button's, or the AI's, which stays on until the AI takes it off. The AI also
  sands over 3/4 of `ImaxHi` of `Circuit:`, so both files have it over the current of the full force (assumed).
- An emergency braking empties the brake pipe in both, whatever starts it (D1 p. 46, D2 p. 377-378), so the handle doesn't
  feed the pipe meanwhile (`EmergencyCutsOffHandle`), and a cab switched off starts one (`InactiveCabFlag`, D1 p. 46, D2
  p. 215). After it the E6MST fills the pipe from the running or the filling position only, and its drive is held off until the
  pipe has 4.5 bar (D2 p. 379, 382: `LPOff`, `HandlePipeUnlockPos`; `LPOn` is assumed). D1 says nothing of that, so the
  E6ACT has no such lock.

## Putting them in the SVN

1. A build with the keys goes out first. An older one skips them, and the files would then run with no electrodynamic brake with
   an inverter out, with it in an emergency braking, and, the E6MST, with its force up to 12 % over the curve.
2. `dynamic/pkp/e6act_v2/e6acta.fiz.inc` takes `docs/dragon/e6act.fiz` whole, but keeps its own `Load:`, `ffList:` and
   `LightsList:`. `e6acta.fiz`, `e6acta_2.fiz`, `e6acta_3.fiz`, `e6actab.fiz`, `e6actab_2.fiz`, `e6actad.fiz` and `e6actadnb.fiz`
   include it and stay as they are, as do the `.mmd`. The electrodynamic brake then has a lever of its own
   (`SplitEDPneumaticBrake`), which the cab doesn't show, only the keys move it.
3. There is no E6MST in the SVN. A vehicle made for it takes `docs/dragon/e6mst.fiz`, with the three sections of its model, and
   `universalbrake3_bt:` in its `.mmd` for the button of the limit.

## What isn't there

The force of the E6MST for a short time and for long (410 kN is the short-time curve; how long it may last isn't given), the
regulator of the wheel slip, the blending by bogie with fewer than two motors working on one (D2 p. 211), the limit of the
current from the line the driver sets, 1000 to 2500 A (D2 p. 182), and the 25 kV AC system. The electrodynamic brake gives
its energy back to the line, as every drive of the game does, while D2 p. 193 has that switched off in Poland. The valves on
the desk of the E6MST don't open the line breaker nor lower the pantographs (D2 p. 215), and its drive isn't held off under
6 bar in the main reservoir (D2 p. 379). The full service braking of the E6ACT to 3.5 bar (D1 p. 46): `MHZ_K5P` goes to 3.4
bar with every vehicle. The leading E6ACT with its electrodynamic brake in order has the cylinders cut off, and no air comes
to them (D1 p. 46); the game blends, and lets the air in when the motors give less, at a low speed or with inverters out.
