# SM41 (Ganz-MÁVAG DVM 2-10): a diesel-electric whose exciter regulates the load, by its books

The SM41 is a diesel-electric of another kind than the ST43 (`docs/st43-physics.md`): its engine governor doesn't hold a
power by turning a rheostat. The governor is a centrifugal one with a droop, and pneumatic cylinders give it seven steps
of the fill; the generator is excited by an exciter whose own fields a carbon-pile regulator shunts, so that the engine is
loaded until it falls to the revolutions of the position. Two bogies each carry a group of two motors in series, with a
bridge between the groups for the wheel-slip relay, and the field is shunted once, by a relay on the field current of the
generator. This branch gives MaSzyna those parts, each with the numbers of its own plate and curves. It stands on the
branch of the ST43 (`feat/st43-de-physics`, PR #768, itself on the SM31's #711) and uses its generator, series motor, motor
groups and emergency contactor, extended where the SM41 differs.

Every part is switched on by optional keys and sections of the `.fiz`. Without them a vehicle runs exactly as before: the
whole unit test suite, the ST43 and the golden traces of every vehicle among them, passes number for number.

The sources: **A**, S. Bolewski, *Lokomotywy spalinowe serii SM40 i SM41* (WKiŁ 1968); **B**, *Obsługa i utrzymanie
lokomotywy spalinowej serii SM41* (COBiRTK 1966), with the measurements of the locomotive and of its machines. Every number
comes from the physics model built from the two books (Python, with its base of 391 parameters, its register of sources,
assumptions and contradictions, outside this repository); `docs/sm41_v1/sm41.fiz` is written from the model's own objects
and says for each number whether it is a book's (b), identified from a characteristic (i), assumed (a) or the game's (g).
`tests/unit/test_sm41.cpp` reads that very file through the parser of the game and drives it against the books and the
model.

## The parts

| section | part | file |
|---|---|---|
| `Engine:` `GovernorDroop`, `GovernorDeadBand`, `DieselFillSteps:` | a centrifugal governor with a droop and a dead band; for each position the revolutions its spring holds with no load and the stop of its rack | `dieselgovernor.h/.cpp` |
| `DieselPartLoad:` | the moment of the engine at its part fills and the fuel for the work at each | `dieselgovernor.h/.cpp` |
| `Engine:` `AuxiliaryCubicPower`, `AuxiliaryQuadraticPower`, `CompressorShaftPower`, `CompressorIdleShare` | what the engine drives besides the generator: fans, gears, a compressor on its shaft | `dieselgovernor.h`, `diesel.cpp` |
| `MainGenerator:` new keys, `GeneratorMagnetisation:`, `GeneratorIronLoss:` | the generator on the terminals of an exciter: a measured magnetisation curve, the reaction of the armature, the shunt winding behind its resistors, windings at the temperature of the armature, the losses of the iron | `st43/compoundgenerator.h/.cpp`, `groupedmotors/measuredcurve.h` |
| `Exciter:`, `ExciterMagnetisation:`, `PileRegulator:`, `TachoGenerator:`, `ExcitationSteps:` | the exciter with its three windings, the carbon-pile regulator and the tachogenerator feeding its coil; what each position closes and taps | `sm41/exciterregulation.h/.cpp` |
| `TractionMotor:` `FroelichSlope`, `FroelichBend`, `FluxResidual`, `FieldTempRise` | the flux of a motor by the curve of Froelich, with a residual flux; the field winding with its own temperature | `seriesmotor.h` |
| `MotorGroups:` `ByBogie`, `FieldShuntRes`, `LeadRes`, `BridgeRes`, `BridgeCurrent`, `BridgeDelay`, `BlowersSpeed`, `OneGroupRack` | two groups with their fields ahead of their armatures, a resistor shunting the fields of each, a bridge between the groups with the coil of the wheel-slip relay | `groupedmotors/seriesmotorgroups.h/.cpp` |
| `FieldShunting:` | the field shunting let in by the current of the generator's separate winding and taken out by a thermal relay | `sm41/fieldshuntsequence.h` |

The SM41's own parts are in `physics/components/sm41/` (namespace `physics::sm41`): the exciter with its regulator,
the field shunting, `dieselcircuit.h`, which holds the circuit and steps it as below, and `maincircuit.h`, which is how
the vehicle takes the circuit (`physics/components/dieselelectricmaincircuit.h`): its sections of the `.fiz`, its step,
its record `dieselcircuit` of a snapshot. What it has alike with the ST43 and the SP32 is theirs, once: the traction
motor (`seriesmotor.h`), the groups of motors and the emergency contactor (`groupedmotors/`), and the ST43's generator
(`st43/compoundgenerator.h`). Each of these reads the SM41's keys besides its own, and without them computes what it
did before, so the ST43 and the SP32 give the same numbers. `groupedmotors/measuredcurve.h` is the one reading of the
measured curves of the generator, the exciter and the tachogenerator. The governor
(`dieselgovernor.h`) is the engine's, shared by every diesel-electric. The `.fiz` makes the circuit the SM41's by its
`Exciter:`, wherever it stands in the file; a section of the ST43's own in it (`FieldRegulator:`, `FieldRheostat:`,
`LoadSchedule:`, `FieldWeakening:`) is left out and told in the log.

### How a step goes (`physics::sm41::DieselElectricCircuit::Update`)

1. The emergency contactor, as on the ST43: an overcurrent relay of a group (RT1, RT2) or the vigilance device takes the
   contactors and the excitation off and the engine to idling until the controller is back at 0.
2. The position (`ExcitationSteps:`): the line contactors L1 and L2 close from X, the relays of the excitation G1 and G2
   pick up from 1a. On S the engine runs up to the first step of its fill with nothing closed.
3. The wheel-slip relay: Csj in the bridge picks up Csv, which holds itself until the controller is back under position 2
   and puts U32 into the circuit of the exciter's separate winding; so does the disconnector with a group of motors out.
4. The field shunting (`FieldShuntSequence`): Sr picks up at 16 A in the separate winding of the generator, which it
   reaches at the top of its voltage. It cuts the valve M, so the governor falls back to its first step, and starts Rk;
   1.25 s later Sk1 closes, 0.2 s after it Sk2, and the valve gets its air back. The thermal relay Br opens both at
   1550 A within 10 s (900 A on one group) and keeps them out until it has cooled.
5. The regulator: the tachogenerator's current at the revolutions of the engine and the bias current of the position go
   through the coil of Fs. Off its 4 A the core moves, the whole stroke in 4 s for 1 A; the piles answer the force at once
   as well (`Compliance`). The piles are across the separate and the shunt winding of the exciter.
6. The exciter: its separate winding on the tap of the potentiometer U31 of the position (or on the drop of U35 through
   the rectifier where that is higher), its shunt winding on its own voltage, the third winding against them on the drop
   of the generator's series winding. Its voltage feeds the separate winding IK of the generator; the shunt winding CD of
   the generator follows the generator's voltage.
7. The circuit: each group's current from the balance of the generator's voltage against the drop on its fields (shunted
   or not) and cables and the voltage of its armatures, each motor at the speed of its own wheelset; the bridge carries
   what the difference of the two armature voltages drives. The moment of a motor is the flux of the current of its
   field times the current of its armature. No group takes a current back.
8. The load of the engine: the electromagnetic power of the generator, the losses of its iron by its electromotive
   force, the exciter. The governor adds the fans, the gears, the lighting generator and the compressor.

The governor (`DieselGovernor`, `GovernorDroop` over 0): the rack is `(n0 - n) / (droop n0)`, at most the stop of the
step, behind its dead band (a backlash of the revolutions it feels) and `RackTime`. `n0` and the stop are those of
`DieselFillSteps:` for the position; while the field shunting holds the valve M cut, those of `EnginePosition`; with a
group of motors out the stop is at most `OneGroupRack` (the valve Tk). The moment of the engine at the rack goes in
straight lines from the friction with no fuel through the fills of `DieselPartLoad:` to the full load of
`DieselFullLoad:`; the fuel is that of its map.

### What the cab shows

`EngineVoltage` is the voltage of the generator; the ammeter 0 (`hvcurrent:`) its current, the ammeters 1 and 2 the
currents of the groups; `Im` the current of the group carrying the most. `ScndCtrlPos` is 1 with the field shunted
(`i-scnd1:`). A tripped overcurrent relay blows the fuse (`i-motor_ovld:`), and the controller back at 0 mends it.
`docs/sm41_v1/sm41-111.mmd` is the game's file with the ammeter on the current of the generator, as on the desk (0 to
2500 A, B p. 19): `hvcurrent:` in place of `hvcurrent1:`.

## The new sections and keys

All optional; a table given again replaces the one before, its rows are kept in the order of their first number.

- `Engine:` `GovernorDroop` (of the revolutions set; over 0, the centrifugal governor in place of the PI one),
  `GovernorDeadBand`, `AuxiliaryCubicPower`, `AuxiliaryQuadraticPower` [kW at the greatest revolutions],
  `CompressorShaftPower` [kW at the greatest revolutions against the full pressure], `CompressorIdleShare`.
- `DieselFillSteps:` ... `END-DFS`: a row for each position from 0 on, the revolutions with no load [rpm] and the stop of
  the rack (over 0, at most 1).
- `DieselPartLoad: Fill1=... Fill2=...` ... `END-DPL` (up to 4 fills, rising, under 1): rows of the revolutions [rpm],
  the net moment at each fill [N m] and, optionally, the fuel for the work at each fill and at the full one [g/kWh].
- `MainGenerator:` `ArmatureReactionSq` [A of the separate winding for (1 kA)²], `WindingsFollowArmature` (Yes/No),
  `ShuntWindingRes` [ohm at 20 °C], `ShuntOpenRes` [ohm], `SeriesWindingRes` [ohm at 20 °C], `HeatRes` [ohm at 20 °C].
- `GeneratorMagnetisation:` ... `END-GM`: the excitation [A] and the electromotive force at `RatedSpeed` [V]; with it
  `EmfSat`, `EmfKnee` and `EmfSlope` aren't used.
- `GeneratorIronLoss:` ... `END-GIL`: the electromotive force at `RatedSpeed` [V] and the losses there [W].
- `Exciter:` `GearRatio`, `RatedSpeed` [rpm], `ArmatureRes`, `SeparateRes`, `ShuntRes` [ohm], `ShuntTurns`,
  `SeriesConductance` [A/V], `FieldTime` [s], `RectifierDrop` [V], `Potentiometer`, `SeparateSeriesRes`, `SlipRes`,
  `ShuntSeriesRes`, `FeedbackRes`, `ShuntOpenRes` [ohm], `Efficiency`, `BatteryVoltage` [V], `SlipResetPosition`.
- `ExciterMagnetisation:` ... `END-EXM`: the excitation [A] and the electromotive force at `RatedSpeed` [V].
- `PileRegulator:` `BalanceCurrent` [A], `TravelTime` [s], `Compliance` [1/A], `PileMinRes`, `PileMaxRes`, `TachoRes` [ohm].
- `TachoGenerator:` ... `END-TG`: its current [A] and its electromotive force for a revolution a minute [V/rpm].
- `ExcitationSteps:` ... `END-EXS`: a row for each position from 0 on: the line contactors closed (0/1), the excitation
  on (0/1), the resistance of the potentiometer under the tap [ohm], the bias current of the regulator's coil [A].
- `TractionMotor:` `FroelichSlope` [V s/A], `FroelichBend` [1/A], `FluxResidual` [V s], `FieldTempRise` [K].
- `MotorGroups:` `ByBogie` (Yes/No), `FieldShuntRes`, `LeadRes`, `BridgeRes` [ohm], `BridgeCurrent` [A], `BridgeDelay`
  [s], `BlowersSpeed` [rpm of the engine], `OneGroupRack`.
- `FieldShunting:` `PickupCurrent` [A], `ReturnShare`, `Delay`, `NextDelay` [s], `TripCurrent` [A], `TripTime`,
  `ThermalTime` [s], `TripCurrentOneGroup` [A], `ResetHeat`, `EnginePosition`.

With `Exciter:` the circuit needs `GovernorDroop` with `DieselFillSteps:`, and for `FieldShuntRes` or `BridgeRes` two
groups with `ByBogie=Yes`; without one of them the log says which
(`MainGenerator: the main circuit needs ..., the vehicle runs without it ...`) and the vehicle runs without the circuit,
its current and force by `WWList` as before. The keys of the engine's governor are the engine's and act on their own,
with the circuit or without it, but only with `DieselTorqueModel=Yes`: `GovernorDroop` with `DieselFillSteps:` replaces the PI governor and sets the revolutions
of the positions and the stops of the rack, `DieselPartLoad:` gives the moment and the fuel, `CompressorShaftPower`,
`AuxiliaryCubicPower` and `AuxiliaryQuadraticPower` load the shaft. A partial SM41 is therefore not the vehicle as it was
before these keys, only one without its main circuit; the log line says so.
`BridgeDelay=0` is a wheel-slip relay with no delay: it picks up as soon as the bridge carries `BridgeCurrent`, and not
without it.
The line contactors close on the first position `ExcitationSteps:` closes them at, and stay closed over it.

## Against the books (tests/unit/test_sm41.cpp)

The books' currents are those of a locomotive warmed up, the model's curves are drawn for windings at 90 °C: the tests
set the temperatures so.

| v [km/h] on 7i | 4 | 8 | 12 | 20 | 40 | 60 | 80 |
|---|---|---|---|---|---|---|---|
| the file, at the rims [kN] | 175.1 | 124.9 | 93.0 | 60.4 | 30.1 | 20.7 | 15.8 |
| the physics model [kN] | 174.1 | 127.9 | 95.3 | 62.0 | 31.0 | 21.2 | 15.9 |
| Ganz, at the rims (A fig. 7) [kN] | 182.4 | 120.8 | 94.9 | 57.7 | 28.8 | 18.2 | 12.8 |
| COBiRTK, measured on the hook (B p. 21) [kN] | 152.5 | 113.2 | 87.3 | 59.4 | 27.3 | 15.6 | 8.6 |

The force on the hook is that at the rims less the resistance of the locomotive (3.9 kN at 20 and 8.9 kN at 80 km/h in
the model, by B p. 27). The model's force on the hook is within 4 % of the measurements at 12-24 and 35-70 km/h (its
verification W1; over them by up to 7 % where the books' curves have the field shunted already and the model hasn't, and
under them at 75-80 km/h); the file follows the model within 3 %.

| what | the file | the books |
|---|---|---|
| idling | 463 rpm, 11.3 kg/h | 470 rpm (A; 440-510 in B) |
| on S, no load | 877 rpm (anywhere in the dead band, 873-900) | 900 rpm (A), about 800 (B) |
| revolutions on 2 / 3 / 4 / 5 / 6 / 7a at 10 km/h | 844 / 890 / 930 / 970 / 1005 / 1100 | 845 / 890 / 930 / 970 / 1005 / 1100 (A p. 115) |
| the generator there [kW] | 150 / 195 / 236 / 274 / 308 / 355 | 175-192 / 223-238 / 264-283 / 306-326 / 342-365 / 402-412 on the dynamometer, without the fans, the lighting generator and the compressor of the locomotive (A table 9) |
| the top of the voltage at 760 A | 501 V, 13.5 A in IK, 7.8 A in CD | 510 V, 13.2 A, 8 A (B p. 15, 45) |
| standing on 7i, 60 °C | 2109 A, 20 050 kG | 2000-2200 A (A p. 183); 18 600 kG is what the books take for the limit of adhesion |
| standing on 7g with U32 in | 1478 A | 1000-1350 A (A p. 183) |
| standing on 7a on one group | 1304 A | 1000-1300 A (A) |
| the field shunted, running up on 7i | at 31.5 km/h, the engine down to 805 rpm meanwhile | Sr at about 16 A in IK and 500 V; the curves of both books show the step at 24-25 km/h |
| the thermal relay Br | 10.0 s at 1550 A, never under 1441 A | within 10 s at 1550 A ± 3 % (A p. 183) |

## Where the file departs from the physics model, and why

- **The bridge of the wheel-slip relay, `BridgeRes=0.002`.** The model has 0.075 Ω there (its assumption Z-22, set so that
  the book's test of the relay, with one line contactor open, gives 265 A in the bridge at about 1000 A in the group; the
  book names no current of the group for that test). With 0.075 Ω a bogie spinning at twice the speed of the other
  drives under 100 A through the bridge, so Csj, which picks up at 230-300 A *through its coil* (A p. 183), would never
  pick up in a slip; and 265 A would leave 5 kW in the coil. A coil for such a current with its cables is of the order
  of the cables of a group (`LeadRes`, 2 mΩ). With it a bogie 1 km/h faster at 10 km/h drives 230 A through the bridge
  and 2 km/h 440 A; the armatures of the bogie spinning lose that current to those of the other, which is what stops
  the slip. Nothing else of the model depends on it (with the bogies alike the bridge carries nothing).
- **The overcurrent relays, `Overcurrent=1350`.** The model takes the 1250 A of A's text. A's own test asks for 1000 to
  1300 A standing on 7a on one group, which relays of 1250 A wouldn't let through; the data of the relay in A say
  1300 A ± 5 %, B about 1350 A. With 1250 A the file would trip standing on one group (1304 A).
- **The heat of the windings.** The model heats the armature of a motor by its armature and interpoles but cools it as
  calibrated on the armature alone, so at 700 A it settles at about 140 K, not at the 88.3 K of B p. 53; here each
  winding settles at its measured rise at 700 A.

## What the model itself leaves open (taken as it is)

- **The speed of the field shunting**: 31-34 km/h by Sr at 16 A against the 24-25 km/h of the books' curves (the model's
  R-17: with the characteristic of the motors of B p. 49 the generator doesn't reach 500 V at 24 km/h at the power the
  engine has).
- **Cold, on 7g to 7i the regulator runs out of its range.** With the windings at 20 °C the piles are fully pressed
  between about 12 and 40 km/h and still the generator takes more than the step gives: the engine falls to 1030-1070 rpm
  with its rack on the stop. On 7a to 7f, or warm, it holds its 1100 rpm. Standing cold on 7i the generator gives 2410 A
  (1205 A a group) and 23 900 kG, more than the rails take.
- The power curves of B p. 31 and 33 read up to 3 % over its moment curves; the model, and the file, go by the moments.
- The currents with U32 (1478 A against 1000-1350 A, R-18) and the braking distances (R-20).

## What stays with the parts MaSzyna already has

- The start: the main generator turns the engine as a series motor from the two batteries in series, but the books give
  no numbers of it (the model's own starter doesn't get past its oil pressure switch warm); here it is the cranking of
  the governor (`CrankingRpm`, `CrankingTime`, `SmokeDelay`), assumed.
- The brake: the Knorr valves of MaSzyna with the cylinders, rigging and reservoirs of the book. The braking distance
  isn't checked here.
- The vigilance device: the SM41's is a pedal to be held (released, the pressure relay Pr takes the excitation off after
  7 s and the brake comes on after 17.5 s; A p. 139). MaSzyna has none of that kind, and the game's file has none
  defined; `EmergencyContactor: Security=Yes` is there for when it has.
- The cooling: the thermal model of MaSzyna with the thresholds of the book; the fan is counted as always driven
  (28.5 KM at 1100 rpm), the shutters, worked by hand on the locomotive, open at 75 °C.
- The adhesion: `AdhesionModel=Polach` with the parameters of Polach's paper, not the 0.30 the books count with.
- The lighting generator and the batteries: `Light:` as in the game's file; the regulator of the exciter takes the
  26 V the batteries are held at (`BatteryVoltage`).
- No cab controls yet for: the driver's button of the shunting (`Inputs::manualShunting`), the manual control with Fs
  disconnected (the selector on III, `Inputs::regulatorOut`), the ground relay Fvr, the clutch of the radiator fan. The
  disconnector of the groups is that of `PoweredAxlesEmergency` (the SM31's switch).
- The safety governor (1250 rpm) can't be reached: the governor's last step holds 1230 rpm with no load.
- The SM40 (`dynamic/pkp/sm40_v1`), with its stepless control of the fuel, isn't changed.

## For the SVN

`dynamic/pkp/sm41_v1`: `sm41-111.fiz`, `sm41-126.fiz` and `sm41-164.fiz` (the same file today) take
`docs/sm41_v1/sm41.fiz`; their `.mmd` files take the line `hvcurrent:` of `docs/sm41_v1/sm41-111.mmd` in place of
`hvcurrent1:` (the throw of the needle is to be checked on the model: 0 to 2500 A). A build without this branch doesn't
read the new sections and has no `MotorParamTable:` in the file, so the two go in together.

## Sources

The two books; their figures digitised by calibrated axes in the model. Checked against the web for the general data:
Wikipedia, *MÁV Class M44* (441 kW, 62 t, 182.6 kN, 80 km/h; width 3132 mm) and the Gigant Club technical page of the M44
(width 3060 mm, against the 3050 mm of B). O. Polach, Wear 258 (2005).
