# ST43 (Electroputere 060-DA): the main circuit of a diesel-electric put together of its own parts

The diesel-electrics of MaSzyna take their force from the power of each position (`WWList`, `Ftmax`, `Vhyp`, `Vadd`), or,
with the SM31's physics, from a table of the generator's voltage for each position (`DEGenUI:`). Both describe the outcome.
The ST43 can't be put that way: its three groups of two motors in series, its generator with three field windings and the
field regulator its engine governor turns are what makes it behave as it does. This branch gives a diesel-electric a main
circuit made of those parts themselves, each with the numbers of its own plate and curves. Every part is switched on by
optional sections of the `.fiz`; without them a vehicle runs exactly as before.

It stands on the branch of the SM31 (`feat/sm31-de-physics`, PR #711): the engine is the governor of `DieselTorqueModel=Yes`
with the `DieselFullLoad:` of the Sulzer 12LDA28, the wheelsets are those of `AdhesionModel=Polach`.

The source of every number is J. Gronowicz, H. Obremski, *Lokomotywy spalinowe serii ST43* (WKŁ 1975), and the physics model
built from it (Python, with its register of sources, assumptions and contradictions of the book), from which
`docs/st43_v1/st43.fiz` is written. `tests/unit/test_st43.cpp` reads that very file through the parser of the game and
drives it against the book.

## The parts

| section | part | file |
|---|---|---|
| `TractionMotor:` | a series motor by its magnetisation curve, armature reaction, resistance by the stage of shunting and the temperature, and losses | `physics/components/seriesmotor.h` |
| `MainGenerator:` | the generator by its separately excited, shunt and (differential) series windings and its magnetisation curve; the circuit of the separate winding with its damping resistor and the resistors of the first positions | `st43/compoundgenerator.h/.cpp` |
| `FieldRegulator:`, `FieldRheostat:`, `LoadSchedule:` | the rheostat of 40 contacts the governor's servomotor turns, holding the fuel rack at the fill of the position | `st43/fieldregulator.h/.cpp` |
| `MotorGroups:` | groups of motors in series, in parallel on the generator; the balance of each group at the speeds of its own wheelsets; an overcurrent relay and a wheel-slip relay for each group | `groupedmotors/seriesmotorgroups.h/.cpp`, shared with the SP32 |
| `FieldWeakening:` | the stages of field shunting let in by the microswitches of the rheostat and taken out by the current of the generator | `st43/fieldweakeningrelays.h` |
| `EmergencyContactor:` | what takes the excitation off and the engine to idling until the controller is back at 0 | `groupedmotors/groupedcircuit.h/.cpp`, shared with the SP32 |

The parts of the ST43's own (all but `seriesmotor.h` and those of `groupedmotors/`) are in `physics/components/st43/`, in
the namespace `physics::st43`. What the ST43 and the SP32 have alike is in `physics/components/groupedmotors/`, once: the
groups of motors on a source of voltage (`SeriesMotorGroups`, `VoltageSource`), the traction motor, the emergency contactor
and `LoadSchedule:` (`GroupedCircuit`), and the readers of `TractionMotor:`, `MotorGroups:`, `EmergencyContactor:` and
`LoadSchedule:`, the inputs of a step and the part of the record of a snapshot both write (`GroupedMainCircuit`).
`st43::DieselElectricCircuit` (`st43/dieselcircuit.h`) holds them and steps them together. `st43::MainCircuit`
(`st43/maincircuit.h`) is the circuit as `physics::Vehicle` takes it (`physics/components/dieselelectricmaincircuit.h`): it
reads the sections above, checks itself against the rest of the definition, makes the inputs of a step of what the vehicle
gives it and keeps its record of a snapshot. The vehicle hands it the state of the vehicle and takes the result
(`Vehicle::DieselElectricCircuitStep()` in `physics/components/diesel.cpp`), the same for the circuit of any model. None
of the parts knows the vehicle, so the tests drive them alone as well.

### How a step goes

1. The emergency contactor: an overcurrent relay of a group, the water or the oil too hot, the brake pipe under
   `PipePressure`, the security system braking. Picked up, it stays until the controller is back at 0, which also drops the
   overcurrent relays. The vehicle's own excitation protection (the overspeed relay, `SecurityExcitationOff=Yes`) takes
   the excitation off as well, for as long as it holds its cut itself.
2. The field regulator. The governor's rack over the fill the position is meant to run at (`LoadSchedule:`, the power of the
   engine on each position, at the revolutions the engine has) moves the rheostat towards the least excitation, under it
   towards the most, at most the whole range in `TravelTime`. Below `FirstPosition`, with the boost protection of the engine
   acting or a wheel-slip relay picked up, it goes to the least excitation.
3. The separate winding of the generator takes its current from the auxiliary network through the rheostat, the resistors
   of positions 1 and 2 and its own inductance; the shunt winding follows the voltage of the generator.
4. The circuit: the voltage at which the generator gives what the groups take. Each group's current balances that voltage
   against the electromotive forces of its motors, each at the speed of its own wheelset (with `AdhesionModel=Polach`), the
   drop on their circuits and the inductance of the group.
5. The relays of the field shunting: the next stage comes in when the rheostat has reached the contact of its microswitch,
   that is, when the generator can't hold the power of the position any more; a stage goes out when the current of the
   generator reaches `DropCurrent`, and no stage comes in again until the current has fallen under `ReturnCurrent`:
   otherwise the stage taken out would come in at once, its current would go over the relays again, and the contactors
   would chatter. The relays may let in all the stages of `SCPN`: the driver's switch of the third stage
   has no cab control yet.

The force is that of the moments of the motors through the gear, each wheelset with its own share (`WheelsetAdhesion` takes
the shares). The load of the engine is what the generator takes from the shaft, its gear (`GearEff`) and its constant losses
(`ConstLoss`) with it. `GeneratorEff` of `Engine:` doesn't change it: the circuit hands the governor its load multiplied by
the efficiency the governor divides by, and with `DieselFullLoad:` the governor has no other use for it.

With the reverser at 0 there is no step of the traction, so the circuit runs on with its line contactors open: no current,
the engine's load only the constant losses of the generator. Shunting (`ShuntMode`) and the integrated controller
(`EIMCtrlType`) take the vehicle's older way of the current and the force; the circuit has no part in them.

### What the cab shows

`EngineVoltage` is the voltage of the generator; the ammeter 0 its current, the ammeters 1 to 3 the currents of the groups
(`ShowCurrent()`); `Im` the current of a motor (the group carrying the most). The field shunting shows in `ScndCtrlPos`:
the circuit sets it to the stage of its relays every step, as with `AutoRelay=Yes`, which the file has, so the second
controller of the cab has no say in it. A tripped overcurrent relay blows the fuse, and the controller back at 0 mends the
fuse it blew; one blown by anything else stays blown. The ammeter of the ST43's desk is that of a group of motors, 0 to 1200 A:
`docs/st43_v1/st43-272.mmd` is the present file with the scale of `hvcurrent1:` for it.

## The new sections and keys

All optional. A section missing leaves the circuit undefined, and the vehicle as before. With `MainGenerator:` the circuit
also needs `EngineType=DieselElectric`, `DieselTorqueModel=Yes` (the regulator holds the governor's rack), `LoadSchedule:`
and as many motors in `MotorGroups:` (`Groups` times `InSeries`) as the vehicle has powered axles; without one of them the
log says which and the vehicle runs without the circuit.

- `MainGenerator:` `RatedSpeed` [rpm], `GearRatio`, `GearEff`, `EmfResidual` [V], `EmfSat` [V], `EmfKnee` [A], `EmfSlope`
  [V/A], `ShuntTurns`, `SeriesTurns`, `ArmatureRes` [ohm], `ArmatureTemp` [°C], `BrushDrop` [V], `FieldRes` [ohm at 20 °C],
  `FieldTemp` [°C], `FieldTime` [s], `DampingRes` [ohm], `FixedRes` [ohm], `StartRes1`, `StartRes2` [ohm], `GroupOutRes`
  [ohm], `FieldVoltage` [V], `FieldVoltageSpeed` [rpm], `ShuntRes` [ohm], `ShuntTime` [s], `ConstLoss` [W], `TempRise` [K],
  `RatedCurrent` [A], `ThermalTime` [s].
- `TractionMotor:` `FluxSat` [V s], `FluxKnee` [A], `FluxSlope` [V s/A], `ArmatureReaction`, `Resistance` [ohm],
  `ResistanceTemp` [°C], `FieldResShare`, `BrushDrop` [V], `IdleLoss` [W], `IronLossShare`, `LoadLoss` [W], `RatedSpeed`
  [rpm], `RatedCurrent` [A], `Inductance` [H], `TempRise` [K], `ThermalTime` [s] (with the blowers running).
  `ArmatureReaction` is under 1, `FieldResShare` and `IronLossShare` from 0 to 1; a value out of that is told in the log
  and left.
- `MotorGroups:` `Groups`, `InSeries`, `Overcurrent` [A], `SlipVoltage` [V], `FieldShare1` to `FieldShare4`.
- `FieldRegulator:` `TravelTime` [s], `RackBand`, `RackDeadBand`, `SlipSpeed`, `FirstPosition`.
- `FieldRheostat:` ... `END-FRH`: a row for each contact, its resistance [ohm], from the most excitation on.
- `LoadSchedule:` ... `END-LSCH`: a row for each position from 0 on, the power of the engine on it [kW]. Either list given
  again replaces the one before.
- `FieldWeakening:` `StagePlate1` to `StagePlate4`, `BlockPlate`, `DropCurrent` [A], `DropDelay` [s], `ReturnCurrent` [A]
  (without it 0.85 of `DropCurrent`).
- `EmergencyContactor:` `Blowers`, `Temperatures`, `Security` (Yes/No), `PipePressure` [bar].
- `Brake:` `RapidOnSpeed`, `RapidOffSpeed` [km/h]: the rapid step of an `LSt` comes in over the first and stays until the
  speed falls under the second (the two-stage LSt1: 60 and 50 km/h). Without them, at 55 km/h as before. Only
  `BrakeValve=LSt` reads them: the `EStED` valve switches its rapid step at `RV` and leaves them aside.

With the circuit defined, `Ftmax`, `Vhyp`, `Vadd`, `Cr`, `MotorParamTable:` and the power, voltage and current columns of
`WWList:` aren't read for the force; `WWList:` gives the revolutions of the positions.

## Against the book

The numbers of `tests/unit/test_st43.cpp`, on `docs/st43_v1/st43.fiz`:

| | this branch | the book |
|---|---|---|
| tractive effort on position 24 at 15 / 20 / 30 / 40 / 60 / 80 / 100 km/h [kG], the windings cold (20 °C) | 26 880 / 21 410 / 15 120 / 11 480 / 7 750 / 5 760 / 4 440 | 25 200 / 21 058 / 15 104 / 11 143 / 7 520 / 5 692 / 4 615 (fig. 1-10) |
| the same, the windings warm (the motors at 135 °C, the armature of the generator at 75 °C) | 25 750 / 20 630 / 14 760 / 11 260 / 7 650 / 5 680 / 4 360 | as above; the book doesn't say what temperature its curve is for |
| power at the terminals of the generator [kW] | 1300 to 1373 | about 1350 (p. 109) |
| power of the engine on positions 6 / 10 / 14 / 18 / 22 / 24 [KM] | 453 / 847 / 1139 / 1498 / 1891 / 2104 | 465 / 833 / 1122 / 1487 / 1914 / 2100 (fig. 2-34) |
| force standing on positions 1 / 2 / 3 [kG] | 2030 / 6610 / 11 050 | about 2000 / 7000 / 11 200 (fig. 1-10) |
| short circuit of the generator [A] | 3920 | 3880 (fig. 3-7) |
| stages of shunting come in at [km/h] | 47 / 57.5 / 72.5 | the third one keeps the full power up to 100 km/h |
| overcurrent relay of a group | trips at 1250 A, notched up too fast under about 10 km/h | 1250 A (p. 160) |
| idling | 350 rpm, 30 kg/h | 350 rpm |

Every 2.5 km/h from 12.5 to 100 km/h the tractive effort is within 2.3 % of the book's curve on average with the windings cold
(from -3.9 % at 100 km/h to +10.2 % at 12.5 km/h) and within 2.1 % with them warm (from -5.6 % to +4.2 %): cold motors have less
resistance, so the same power of the generator drives more current through them at a low speed. Under 10 km/h the last
position trips the overcurrent relay.

Alone from rest, a position a second while the groups carry under 1100 A: 60 km/h in 39 s, 98 km/h in 73 s.

## What stays with the parts MaSzyna already has

- The starter: the generator turns the engine as a series motor from the battery, but the start of the engine is the
  cranking of the governor (`CrankingRpm`, `CrankingTime`), set to what that gives.
- The cooling: the thermal model of MaSzyna with the thresholds of the ST43, not its hydrostatic fan drive.
- The brake valve of nr 1 to 276 (Knorr with the DZ driver's valve) has no model; the file is the Oerlikon one (from nr 277).
- The disconnector of the motor groups and the driver's switch of the third stage of shunting have no cab controls of their
  own yet. The disconnector is that of `PoweredAxlesEmergency` (the SM31's): it takes out the last groups, as many as hold
  the motors it leaves without power, and `GroupOutRes` with them. The relays of the field shunting get all the stages of
  `SCPN` (`Inputs::stages`), as though the switch were always on.
- The passive vigilance device of nr 1 to 115 (by the distance run).

## For the SVN

`dynamic/pkp/st43_v1`: `st43-272.fiz` and `st43-r004.fiz` take `docs/st43_v1/st43.fiz` (`st43-r004` with its own
`AllowedFlag=35` and no `ControlType`); the `.mmd` files take the line `hvcurrent1:` of `docs/st43_v1/st43-272.mmd`. A build
without this branch doesn't read the new sections and has no `MotorParamTable:` in the file, so the two go in together.
The blowers of the traction motors have to be switched on (`MotorBlowersStart=Manual`), as on the locomotive.
