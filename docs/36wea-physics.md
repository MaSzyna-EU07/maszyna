# 36WEa (Newag Impuls): the files of the vehicle and where their figures come from

`docs/36wea/36wea-a.fiz`, `-b`, `-c` are the physics proposed for the three cars of the unit: a motor car at each end and
a trailer between them on two shared bogies (Bo'2'2'Bo'), 4 x 400 kW, 3 kV, 160 km/h. The source is its technical and
operating documentation, DTR NS/36WEa/2509/14 (02.2014), given by the page. The place and the output of the compressors and
the delays of the ED brake (Z-16, Z-32) are those of the files of the game; no other figure comes from them.

The files of the variants for the game take every figure of these files but those which stay as they are in the game: of
the couplers between the cars (`AllowedFlag=-255`, here -1343 with the 24 V and the 3x400 V), of the pantograph
(`MinH=0.38` and `CSW=1.4`, here 0.4 and 1.45), the table of the positions of the brake valve in cars a and c (eight of
them, here five), and the `ControlType` of the couplers at the ends, which has the name of the variant. A key these files
don't have stays in the file of the variant with the value it has in the game: the lights, the sounds, the doors, the
speed control, the AI, the lock of the brake pipe, the relays, what brakes in an emergency, and the rest of them. Only
these are left out:

- in cars a and c `eimclf=Yes`: with it half of the demand gives 68% of the force, without it 50% (the position 5 of 10 of
  the variants asks for 0.44: 63% and 44%). The DTR doesn't tell of such a curve. Also `fcfuH`, which is `fcfu` without
  it, `MaxCurrent` of `Power:`, and `MED_EPVC=No` and `MED_Ncor=No`, which are the defaults;
- in car b, which has no pantograph and no cab, the `Power:` section, `HAO` and `OMP`; its brake valve is that of these
  files;
- in all of them `ValvePNBArea` (Z-26) and the `MBF` of the hand brake, which the unit doesn't have.

The comments of the files mark each figure: A the text of the DTR, W worked out of it, L the internet (the card of the
motor by TSA), Z assumed. The assumed ones, by their numbers there:

| No. | Assumed | What it goes by |
|---|---|---|
| Z-01, Z-02 | The masses of the cars (28.8/49.4/28.8 t of the 107 t), the people by car (61/223/61), the inertia of the wheelsets | Equal loads of the axles at 135 t; the usual figures for 840 mm wheels |
| Z-03 to Z-07 | The efficiencies of the gear (0.97) and the motor (0.94), the slip, the voltage drop, the full power from 2700 V up (`Imax`). The losses of the inverter aren't there | Typical; 400 kW has to be there at 160 km/h |
| Z-08 | The ED brake: 100 kN and 1600 kW on the wheels of the unit | The power of the drive and an adhesion of 0.15 of the loaded driving cars (0.18 of the empty ones); the DTR has no figure |
| Z-09 to Z-14 | The pressures and the forces of the friction brake; the 10 inch cylinders of the driving bogies, as the DTR gives them for the trailing ones only (p. 32) | The limits of the DTR: at most 1.2 m/s2 in an emergency (p. 9), taken as the average of the braking (1.18 from 160 km/h; up to 1.27 for a moment, with the resistance of the air), and 40 per mille at 135 t (p. 40) |
| Z-15 | The parking brake 8% over what 40 per mille takes at 135 t (p. 40). The holding brake at 0.72 m/s2 (`SBD`): 2.0 bar in the cylinders of the empty unit, 2.5 with 345 people | 40 per mille takes 0.39, which is 1.2 bar; a user of the unit tells of at least 2 |
| Z-16, Z-17, Z-22 | A compressor in each of the cars a and c (`CompressorSpeed` 0.00625, some 400 l/min, each), and half of the main reservoir (250 l). The one of the car driven from works from 7.7 to 9 bar, the other from 8.5 to 10. The reservoirs of the brakes | The DTR has one unit behind the cab, but on the same page (p. 36) a main compressor from 8.5 to 10 bar, an auxiliary one set to 7.7, and the two changing over. That 7.7 bar is where the second one starts is an assumption: the page gives the one setting, without saying what it does, and p. 44 calls the small compressor of the pantographs auxiliary too, though that one doesn't change over with the main one. Another document of the unit, a page of which a user gave, has two: both at work as the unit is started, up to some 9 bar in the main pipe, then only the one at the cab which isn't active, and the work of both shown on the terminal. The script of its screen doesn't work with one. The output is that of the files of the game |
| Z-18 to Z-21, Z-23 to Z-25 | The fan, the pantographs, the vigilance device, the resistance, the couplers, the sand | Typical |
| Z-26 | The spring brake: its volume, its pressures but the 4.3 bar of the DTR (p. 41), its valves. It isn't joined with the cylinders of the air brake, as the files of the game have it (`ValvePNBArea`), so with both applied their forces add up | Typical. The DTR doesn't tell of the joining, but it has the spring brake hold the full unit on 40 per mille for any time (p. 40): with the key the unit creeps down there, 9 cm in 20 s, without it it stands |
| Z-27 | The opening the main pipe is fed through while hauled | The DTR has the cock D13 and the check valve D14 (p. 36-37), not their size. At ten times of it a locomotive can't charge the brake pipe of the unit empty of air |
| Z-28 | The ED brake handed over at 0.7 m/s3, the EP one 0.2 s ahead | The DTR has one gradient for both, a limited jerk and the dead time of the friction brake (p. 39), not their figures. The time is what the cylinders of this simulator take, for the deceleration to stay even |
| Z-29 | The holding brake lets go at 1.1 times the pull of the grade | The DTR has it wait for a torque enough not to roll back (p. 39) |
| Z-30 | The ED brake gives nothing under 2 km/h (`Vh0`) | The DTR has the 5 to 8 km/h the handing over starts at (p. 39), not where the ED brake ends; it's handed over by then |
| Z-31 | The opening of the valve of the air springs, 0.1 (`SuspArea`) | The DTR has the pressure it opens over (p. 45), not its size |
| Z-32 | The delays of the ED brake, `MED_FirstDelayED=0.5` and `MED_ScndDelayED=0.25` | Those of the other units of the family in the game, asked for by a user of the unit. The DTR has the ED brake as the main one of the service braking and the friction one only where it isn't enough (p. 38), so the EP brake coming in for a moment is not from it. Measured braking by half from 80 km/h, the EP brake gets to 0.55 bar before the ED one takes over if the lever is moved there over 0.8 s (0.24 without the delays; 0.60 with the files of the variants, whose `EIMCtrlEmergency` makes half of the way of the lever a greater demand), and to 1.03 if it's asked for at once (0.66), but for the first braking since the start, which isn't delayed (0.65). Only `MED_ScndDelayED` does it: with the other key at 0 the figures are the same |

## The keys which came with these files

- `Engine:` `EDLosses=Yes`: braking, `Fh` and `Ph` are the force and the power on the wheels, and the losses of the gear, the
  motors and the converter come off the energy given back. Without it the braking has the formulas of the driving.
- `Blending:` `EdFadeRate`, `EdFadeDelay`: the ED brake handed over to the EP one by time. It starts under `Vh1`
  (8 km/h; the DTR has some 5 to 8 km/h). The demand of the EP brake grows from the first moment, that of the ED brake
  falls after the delay, both by the rate times the mass of the unit. The ED brake then stays out until the braking ends
  or the unit is 2 km/h over `Vh1` again. Under `Vh0` nothing is asked of it, handed over or not. The
  rate can't be faster than the drive takes its own force off, 1.2 of its most a second.
- `Cntrl.` `HoldingSpeed`, `HoldingRelease`: the holding brake from 1 km/h, let go of once the motors hold the grade,
  with the weight of the whole train: a unit hauled dead behind it too.
- `Brake:` `HaulSupply`, `SuspVolume`, `SuspMinPress`: hauled with the brake pipe alone (car a); the reservoir of the air
  springs of each car, 75 l, filled over 6.2 bar (p. 45).
  `SuspArea` is the opening of its valve. The springs only take air; what they use on the way isn't there.

`MaxVoltage` is the 3750 V the converter takes (DTR p. 58), not the 3600 V of the line (p. 9): the ED brake lifts the line
over 3600 V, and the main switch opens 200 V over the key, which took the ED brake away on a line without other trains.

Each is off without its key, and a vehicle with none of them runs as before to the last bit; `docs/behaviour-changes.md`
has their defaults.

## What the tests hold

`tests/unit/test_36wea.cpp` runs the unit with these files: the tractive force on the wheels (155.7 kN from 3073 Nm of
the gear and its ratio, then 1600 kW less the gear), the ED brake, the time to 50 km/h, the service braking to the stop,
a start with 345 people on 40 per mille from both cabs and with another unit hauled, the emergency braking from 160 km/h,
the spring brakes alone on that grade, the unit empty of air hauled by a locomotive, the EP brake coming in before the ED
one, the 2 bar of the holding brake, and the work of the two compressors.

The DTR has at least 1.0 m/s2 on average from 0 to 50 km/h (p. 9), without the load. The unit gives 1.20 empty (107 t,
11.6 s) and 0.97 with 345 people (135 t, 14.35 s): with all the seats and the standing places taken it's 3% short.

## Driven in the game

The files were driven on `td.scn` by the AI, in the test mode, with the models of a variant of the game: from a stop
to some 60 km/h and the service braking to the next stop, where the EP brake takes over from the ED one at 8 km/h with the
deceleration kept; and with 345 people a stop and a start on 40 per mille, without rolling back.

Hauling another unit dead, with the mechanical coupler and the brake pipe: it stops and starts again on 20 per mille without
rolling back, on 40 per mille too: 10 km/h after 30 s. With `SBD=0.42` it rolled back 0.58 m there, as `SBD` is for the unit's
own weight and the holding brake didn't hold two of them once the AI let the train brake off. With the doors of the variants
(`DoorMaxShiftL`, `DoorMaxShiftR`) in the files of the dead unit the AI doesn't set off at all, with the files of the game
as well. Coupled with the control wires too, the AI doesn't set off: it waits for the line breakers of the dead unit, with the
files of the game as well.

## Not there

- The lock of the brake pipe (`LPOn`, `LPOff`, `HandlePipeUnlockPos`, the button of `UBB1`) and `FirstPipeFillByButton`, which
  the files of the variants in the game have or take: the DTR doesn't tell of them. That the units of Koleje Dolnośląskie
  take the button for the first filling only is what a user of them tells.
- Two distributors for the three cars, the ED and the EP brake by the bogie, the load the shared bogies take of both cars.
- The curve of the tractive force of the maker, and the voltage of the line it depends on (`PvsU`).
