# BR 285 (TRAXX F140 DE): the physics of a diesel-electric with asynchronous motors, by its maker's papers

This branch gives MaSzyna the BR 285 (Bombardier TRAXX F140 DE, the variant run in Poland) as its maker's papers describe
it: an MTU 16V 4000 R43L of 2400 kW on a synchronous generator and a diode rectifier, a DC link whose voltage goes with
the revolutions of the engine, two traction converters, one for the two asynchronous motors of each bogie, and a control
of the drive which takes a tractive effort from the integrated master controller and sets the revolutions of the engine
by the power it needs. Under it: the dynamic brake on two braking resistors with their fan, the motors braking by the
train brake with the friction brake making up the rest, the interlocks of the traction, the engine's two circuits of
cooling with its charge air, its derating and its protections, the control of the slip with its sand, the heat of the
motors, of the converters and of the brake discs. The papers are the operating manual 3EGK000001N0607 (S1), the short
description 3EGK000051N0607 (S2), the tractive effort charts ANDI-2011 (S3), the Bombardier presentations (S4-S6), the
UTK certificate (S9) and MTU's and VEM's data; where they have no number the value comes from the author's physics model
of the BR 285 in Python and its register of assumptions (Z-xx), outside this repository.

Every part is switched on by optional keys and sections of the `.fiz`. Without them a vehicle runs exactly as before:
the whole unit test suite, the golden traces of every vehicle among them, passes number for number (compared exactly
against the traces recorded on `staging` before the first change).

The main circuit works only with all it needs: `TraxxDrive:` with `F0`, `Pwheel`, `ForceRate`, `EtaConv`, `EtaMotor` and
`Udc`, a `TraxxLoadLine:` which rises, `DieselTorqueModel=Yes`, and each further section with its own needed keys. A file
with any of the sections but not all it needs logs one line after it is read, naming what is missing
(`TraxxDrive: the main circuit of the BR 285 needs Pwheel of TraxxDrive:, the vehicle has no drive without it`), and the vehicle has no tractive force:
there is no table of positions to fall back to. The engine then idles at the revolutions of the first row of the load
line; with no row at all it is not run.

The data for the game's BR 285 (`dynamic/pkp/br285_v1` in the SVN) is in [`docs/br285_v1/`](br285_v1/):

- `br285.fiz` is the new physics file, one file in place of the present one, which is the SU45's physics moved over
  (2200 kW, `WWList`, `MotorParamTable`). It has no key of the old drive and works only with a build that has this
  model.
- `br285.mmd` is not a whole multimedia file but notes on what the physics drives in it (the SVN's file keeps its models
  and sounds).

The unit tests `tests/unit/test_br285*.cpp` (ten files, with the helpers of `tests/unit/br285.h`) read that very `.fiz`
through the parser of the game. Their case names follow the table of tests of the specification (T1-T29).

The main circuit is a model of its own in `physics/components/br285/` (namespace `physics::br285`), behind the interface
of the main circuits of diesel-electrics (`physics/components/dieselelectricmaincircuit.h`): `maincircuit.*` reads
`TraxxDrive:`, `TraxxLoadLine:`, `TraxxBrakeResistor:`, `TraxxSlipControl:`, `TraxxMotors:`, `TraxxInverters:` and
`TraxxBrakeDiscs:`, any of which makes a vehicle's circuit this one, and `TraxxCooling:`, steps its parts and keeps them in
the snapshot record `dieselcircuit` (44 numbers). It is the only circuit which takes the effort of the integrated controller
(`TakesEffort()`), so it is in charge with `EIMCtrlType` over 0 too (`DieselCircuitInCharge()`), and it sets the
revolutions of the engine (`TargetRevolutions()`, `IdleRevolutions()`, `RatedRevolutions()`). What is the engine's stays
the vehicle's: the governor of `DieselTorqueModel=Yes` with `DieselFullLoad:` and `DieselPartLoad:`, the cooling of
the protections of `engineGuard`, the starter, the adhesion of each wheelset by the law of Polach, the pneumatic brake
and the compressor. The cooling of the engine, its emergency start and the gains of its sand are the circuit's own
(`TraxxCooling:`, `TraxxDrive:`, `TraxxSlipControl:`), not keys of the shared sections: see "The BR 285 apart from the
other vehicles" below.

## The BR 285 apart from the other vehicles

The BR 285 is built apart from every other vehicle on purpose. The diesels of MaSzyna differ from the electrics and from
each other far more than their shared sections let them (the heat of their engines, their losses, their pumps and fans,
the way their drivers start them), and a law of a shared section fitted to one of them moves the numbers of another: a
key added to `Cooling:` for the BR 285 is read by the ST44's cooling too, a gain of the sand added to `Polach:` by every
vehicle with the law of Polach. So what is the BR 285's alone is in its own directory and its own sections, as the SM41,
ST43, ST44 and SP32 have theirs, and a fix to one type of locomotive changes that type's directory and nothing else.

What is the BR 285's own (`physics/components/br285/`, namespace `physics::br285`, read only from its own sections):

- the main circuit and all its parts: the control of the drive, the load line, the DC link, the braking resistor, the
  dynamic brake, the motors braking by the train brake, the control of the slip, the heat of the motors, converters and
  brake discs, the interlocks, the cold engine, the train protection over 145 km/h (`TraxxDrive:`, `TraxxLoadLine:`,
  `TraxxBrakeResistor:`, `TraxxSlipControl:`, `TraxxMotors:`, `TraxxInverters:`, `TraxxBrakeDiscs:`);
- the cooling of the engine, `physics::br285::EngineCooling` (`br285/enginecooling.*`, section `TraxxCooling:`): the HT
  and NT circuits, the hydrostatic fan, the charge air, the thermostat of the water, the block of the engine apart from
  its water, the Webasto with its own pump, the flow of the pumps with the engine stopped. The shared `Cooling:` (`CoolingModel=HeatBalance`, `dieselcooling.*`), which the ST44 reads, is as on `staging`, and a BR 285 file has no `CoolingModel=HeatBalance`; the two coolings share only the formulas of their heat exchangers (`physics/components/heatexchange.h`);
- the emergency start of the cold engine (`TraxxDrive: EmergencyStartTime, EmergencyStartTemp`);
- the gains of the sand, 1.25 before the leading wheelset and 1.12 behind it (`TraxxSlipControl: SandMu0Gain,
  SandMu0GainTrailing`);
- its state in its own snapshot record `dieselcircuit` (44 numbers), the cooling with it; the shared `cooling` record is
  as on `staging` (10 numbers, no `coolingblock`) and empty for the BR 285.

What the shared code has for it, and why each is there:

1. Hooks which do nothing for any other vehicle. The interface of the main circuits of diesel-electrics
   (`dieselelectricmaincircuit.h`) has a default for each, the defaults are the code of `staging`: `TakesEffort()`,
   `TargetRevolutions()`, `IdleRevolutions()`, `RatedRevolutions()` (the circuit sets the revolutions),
   `SandRequested()`, `BrakesForOverspeed()`, the inputs of the interlocks, `Indications()` (the keys of the Python
   dictionary), `DriveIndications()` (the row of the force of the cab), `UpdateBrakeHeat()` and the friction the hot
   pads keep, `OwnCooling()` (a cooling of its own in place of the vehicle's), `UpdateStart()` and `StartsCold()` (the
   emergency start), `Sand()` (the gains of the sand). The vehicle steps and reads a cooling by `physics::EngineCooling`
   (`enginecooling.h`), which the shared `DieselCooling` implements unchanged and the BR 285's cooling as well;
   `Vehicle::CoolingInUse()` gives the circuit's own cooling if it has one, else the vehicle's. The drive (`drive.h`)
   says the revolutions the smoke and the AI go by (`SmokeRatedRpm()`, `AiIdleRevolutions()`), for every other vehicle
   the expressions of `staging`.
2. The running resistance from the file, `Dimensions: Ra, Rb`. Shared because it isn't the BR 285's: the wagons the
   tests pull by the maker's charts take it as well (`Cx=0 Ra=2.5016 Rb=2.4999e-4`), and any vehicle with a measured
   resistance can. Without the keys the resistance is that of `staging`.
3. The pneumatic brake. The KE valve, the driver's valve `MHZ_6P` and the discs are hardware the BR 285 shares with
   other vehicles, and the pneumatics are one code for all of them; a copy of its own would fork the brake of every
   train it runs in. So the keys are of the brake, each optional and doing nothing without it: `Brake: DiskMuV` (the
   friction of the pads falling with the speed), `KEFillG, KEFillPR, KEReleaseG, KEReleasePR` (the nozzles of the KE
   valve's impulse chamber; the defaults are the numbers that were in the code), a limit of the pressure the KE valve
   holds for the dynamic brake's blending (`SetOwnPressureLimit`, set only by the BR 285's circuit) and the share of
   the friction the hot discs keep (`HeatFactor`, likewise).
4. The cab and its handles. The TRAXX's cab is one for the E186, the EU47 and the BR 285 (the operating manual of the
   E186 D-A-PL, the same desk), and the cab code (`vehicle/cab`) is one for every vehicle, so its handles are made the
   TRAXX's by keys any of those may take: `UCList: ReturnPositions` and `Cntrl. BrakeHandleSprings,
   LocBrakeHandleSprings` (controls which spring back when let go, `springreturn.*`, and what holds them,
   `input/heldcontrols.h`), `Cntrl. BrakeHandleFirstStage`
   (the first stage of the `MHZ_6P` at B+), `Cntrl. LocalBrakeTraxxRate` and the watch over the independent brake
   (`LocalBrakeTraxxSpeed, LocalBrakeTraxxTime, LocalBrakeTraxxDistance, LocalBrakeTraxxWarning, LocalBrakeTraxxAck`,
   `independentwatch.*`), `UCList: LocalBrakeED` and the action `ub_EDPriority` of the universal brake buttons. The
   pressures the `MHZ_6P` set badly at B+ were reported on the 31WE and the EU44 as well; they and the E186 keep their
   handles until their files take the keys.
5. Plumbing which only carries what the circuit says: the circuit's indications into the Python dictionary
   (`vehicle/cab/train.cpp`), the force it sets and gives into the cab's row of the force (`vehicle/cab/update.cpp`),
   the smoke and the AI's idling revolutions by the drive (`vehicle/smoke.cpp`, `vehicle/ai/consist.cpp`), the engine's
   revolutions held for a circuit which sets them (the ramp of the governor stops at its target only for such a
   circuit), the snapshot of the brake's new state (`localbrakeackleft`, `localbrakeasked`) and `HasEngineGuard`.
6. One fix for every diesel-electric: the smoke of the engine was not a number while `Im` was under 0; where `Im` is 0
   or over the smoke is as it was.

Every other vehicle runs as before: the golden traces of the base of this branch match exactly, and the tests of every other
model give the numbers they gave.

## The parts

### The control of the drive (`TraxxDrive:`, `TraxxLoadLine:`, `br285/tractioncontroller.h`)

The master controller is the universal controller of `UCList:` (`EIMCtrlType=3`), with the TRAXX's eight positions
(the operating manual of the E186 D-A-PL, table 3-10): EB+, EBconst, EB-, 0, T-, Tconst, T+ and Tmax. EB+, EB-, T- and
T+ spring back to their const when let go (`ReturnPositions=Yes`, `physics/components/springreturn.h`). The effort set
goes up and down by 0.25 a second (none to full in 4 s, S1 4-7). Under 0 it is the dynamic brake. The handle of the
train brake springs back from >5 bar to 5 bar and from B- and B+ to const (`Cntrl. BrakeHandleSprings=Yes`), the handle
of the independent brake has five positions, released, less, const, more and applied, less and more springing back to
const (`LocBrakeHandleSprings=Yes`; table 3-11). A notch of the mouse wheel moves a control and lets it go at once
(`input/heldcontrols.h`): from Tconst it gives T+ for 0.5 s, about an eighth of the effort, and two notches within
0.5 s give Tmax, as two presses of a key do. The button on the head of the controller, which the TRAXX needs
pressed to go from 0 into traction and to raise the force, is taken as always pressed. The button on the head of the
brake handle (`Brake: UBB1=32`, `ub_EDPriority`) turns the precedence of the dynamic brake over the train brake off,
the controller at 0, and on again: off, the friction brake takes the whole train brake.

- The force asked for is the effort times the envelope of the tractive effort at the rims, `F0 + Fslope v` up to
  27.08 km/h and `Pwheel` beyond (300.09 kN - 1.0534 kN per km/h, 2042.8 kW, identified from S3), changing by at most
  `ForceRate` (150 kN/s).
- The power that needs at the shaft goes back through the efficiencies of the gear (`Engine: TransEff`), the motors
  (`EtaMotor`, 0.940, identified so that the 2400 kW give the 2042.8 kW of S3), the converters (`EtaConv`, 0.985) and
  the generator (`GeneratorEff`, 0.9728), with the auxiliaries of the DC link on top: `AuxPower` 12 kW and
  `ConverterPower` 4 kW all the time, the fans of the motors 14 kW over `MotorFanForce` (120 kN) and 2.2 kW under it, the
  compressor's 26.1 kW while it runs (`CompressorDraw`), the fan of the braking resistor while it runs.
- The revolutions of the engine are set by that power along `TraxxLoadLine:` (0 / 0.15 / 0.40 / 0.70 / 1.00 of the
  rated power at 600 / 900 / 1200 / 1500 / 1800 rpm, Z-02), led `Anticipation` (30 kW) ahead of the power of the force,
  and the engine is loaded `LineMargin` (15 kW) over its line while it may give more; they change by at most 450 rpm a
  second (`Engine: AIM`). The force is then held to what the engine gives at the moment, so from idling the BR 285
  comes to its full power in about 8 s, as the physics model does.
- The DC link has `Udc` (1800 V) at the rated revolutions, in proportion to them, and never under `UdcMin` (1409 V).
- The power the engine may give is `PowerShare()`: the derating by the air and the height (`DerateAlt`, `DerateTemp`,
  `DerateSlope`, `DeratePer100m`, `DerateLeast`: the whole power up to 1200 m in air of 30 deg C, 80 m less for each
  degree over it, 1 % less for each 100 m over that, no less than half, MTU and Z-22), 0.8 of it while the charge air is
  over 81 deg C until it is under 76 (`ChargeAirLimit`, `ChargeAirReset`, `ChargeAirDerate`), none while the engine
  guard has shed the load. The height of the track is taken as 0 m: the game has none of its own.

### The interlocks of the traction (`TraxxDrive:`)

No tractive force (the dynamic brake stays):

- with the brake pipe under 3.0 bar (the vehicle's pressure switch, `Engine: PressureSwitchOff=3.0
  PressureSwitchBrakeCylinder=No`);
- from the main reservoir under 6.0 bar until it is back at 7.5 bar (`MainReservoirOff`, `MainReservoirOn`);
- from the handle of the train brake set off running (B-, const, B+, SOS) until it is back at running (5 bar) or at the
  filling stroke with the controller at 0, which acknowledges it (the operating manual of the E186 D-A-PL 4.3, 9.3.1),
  and with the train brake applied over 3 km/h (`BrakedTractionSpeed`); up to it, the handle at running, the
  locomotive may pull against its brake still releasing to start on a gradient. The AI starts uphill that way: it
  releases the train brake first, keeps the controller at 0 until the interlock lets go, and then puts the power on
  (`TController::control_uphill_start()`). In multiple traction (S2 1-64: up to four) the handle is that of the unit
  with the master desk (`physics::Vehicle::vehicleOfControlDesk()`), for every unit coupled for control, and each
  of them has the precedence of the dynamic brake as the button on the head of that handle has set it in the unit with
  the master desk (`IsDynamicBrakePrecedenceOff()`; Z: the papers don't say how the button goes over the control
  line);
- with the spring brake applied (the existing cut-off of the drive), and driven over 5 km/h with it applied the
  locomotive brakes by itself (`Cntrl. SpringBrakeDriveEmergencyVel=5`, S1 9-4).

An engine started with its water under 40 deg C is held to 800 rpm until its water is at 40 deg C (`ColdEngineTemp`,
`ColdEngineRpm`); one with its water under 25 deg C starts only by the emergency start, its start held 5 s, and
not under 7 deg C (`Engine: WaterMinTemperature=25`, `TraxxDrive: EmergencyStartTime=5 EmergencyStartTemp=7`, the
operating manual 9.15; a start asked for at every step of the cab without a break of 0.5 s is held). The Webasto (35 kW,
Z) keeps the water standing between 40 and 45 deg C with its own pump (`Engine: HeaterMinTemperature,
HeaterMaxTemperature`, `TraxxCooling: HeaterOwnPump, HeaterPower`). The engine standing loses
its heat to the air of the scenery by the engine room alone: the thermostat keeps the water off its radiator under
79 deg C (`WaterThermostatOpen=79 WaterThermostatFull=92`), its pumps don't turn (`StandingFlow=0`), the oil is warmed
by the block it stands in (`BlockOilConductance=300`). The block of 7900 kg (S4) is a heat capacity of its own
(`BlockCapacity=3.792e6`), which the water warms through `BlockConductance=400`: the Webasto brings the water from
10 to 40 deg C in 24 min and from -20 deg C in 60 min (the operating manual 6-1: about 10 deg C in 10 min), then holds
it while the block and the oil warm behind it (after 2 h at 10 deg C the block is at 24 and the oil at 21 deg C). Standing
at 0 deg C the water falls from 80 deg C to 75.2 / 59.0 / 39.6 deg C in 1 / 3 / 6 h, at -20 deg C to 74.0 / 53.7 /
29.5 deg C. The train protection
vents the brake pipe from 145 km/h and stops under it again (`OverspeedBrakeSpeed`), through a query of the circuit
(`BrakesForOverspeed()`) as one more cause of the vehicle's own emergency application.

### The dynamic brake and the braking resistor (`TraxxBrakeResistor:`, `br285/brakingresistor.h`)

The motors brake with the share the controller sets of 150 kN at the rims from 10 km/h up (`DynBrakeForce`,
`DynBrakeFullSpeed`, falling evenly to none at rest) and no more than 1600 kW (`DynBrakePower`, 41.1 kN at 140 km/h),
always against the motion, never with the engine stopped, the line breaker open, the reverser in neutral or standing.
What the motors give the DC link feeds its auxiliaries first; the rest goes to the two branches of the resistor, the
chopper holding the link at 1800 V; the engine idles and carries only the fan of its cooling.

Each branch (`Branches=2`, one state for both, as they take the power alike) has `R20` 2.77 ohm rising by `Alpha`
(3.8 ohm at 300 deg C), `Capacity` 81.75 kJ/K, and is cooled by one fan of two speeds (`UA` 3.077 kW/K fast, `UALow`
half of it slow, `UAStill` a twentieth standing; fast over 400 kW a branch or 200 deg C, slow over 20 kW or 80 deg C,
stopping under 60 deg C, taking 16 or 2 kW from the DC link). Between `Tderate` (280 deg C) and `Tmax` (300 deg C) the power it may take is taken back to none, and the power of the brake with it (assumed): the force is whole under the speed at which the envelope needs the power left, and falls with the speed over it. The fan stands while the DC link has no voltage. While
the motors brake the vehicle's dynamic brake shows as on (`brakes.electrodynamic.on`) and the sound
`brakingresistorventilator:` plays while the fan runs.

### The motors braking by the train brake, and the friction brake (`TraxxDrive:`, `Brake:`)

By the brake pipe the locomotive brakes with the share of 130 kN (distributor in R) or 100 kN (P, G) that the drop of
the pipe is of the drop to the full service application, from a drop of 0.15 bar (`TrainBrakeForceR`,
`TrainBrakeForcePG`, `TrainBrakeMinDrop`, S1 4-9). The motors give what the dynamic brake can at that speed with the resistors as hot as they are; the friction brake the rest, counted by the force the motors have at the rims after the control of the slip, so what a slippery rail takes from the motors the friction brake makes up: the KE distributor valve is held to the cylinder pressure of
that force, never over what it would give by itself (`TBrake::SetOwnPressureLimit()`, a limit only the `KE` valve takes,
kept in a snapshot under `brakeownlimit`). The limit is off standing, with the motors out and in an emergency
application (the pipe under 2.5 bar, `EmergencyPipePressure`), where the motors give 30 kN (`EmergencyBrakeForce`,
S1 4-20) beside the whole friction brake. As the brake is let go the cylinders the motors held stay empty.

The friction brake is the papers' KE-GPR-E mZ with discs on the wheels: 32.57 kN/bar at the rims over 0.573 bar at rest,
30.23 kN/bar at 120 km/h (`Brake: DiskMuV`, the friction lost with the speed, a new optional key), fitted to the 21
stopping distances of S5 p. 23 (the reference model's 29.99 / 26.22 kN/bar over 0.338 bar left P from 50 km/h 6.7 %
short), 3.6 bar in R, 2.55 bar
in P and G (`MaxBP=3.60 RM=1.412`). The nozzles of the valve's impulse chamber (`KEFillG`, `KEFillPR`, `KEReleaseG`,
`KEReleasePR`, new optional keys) give 3 s / 18 s to fill and 17 s / 50 s to let go. The friction brake lets its cylinders
out as a wheelset slides under them (`Cntrl. ASB=Yes`, the anti-slip brake of the game; S2 5.6), since on a slippery rail
what the motors lose to the slip comes back through the discs of the same wheels. The independent brake is an air brake
alone, all of it in 5 s (`Cntrl. LocalBrakeTraxx=Yes LocalBrakeTraxxRate=0.20`, `UCList: LocalBrakeED=No`). The spring
brake holds with 36.1 kN and is released 28 s after it is let go. The compressor is electric (`CompressorPower=Converter`): 8.5 to 10 bar in 30 s whatever the
revolutions of the engine, its 26.1 kW taken from the DC link.

### The engine (`DieselTorqueModel=Yes`, `DieselFullLoad:`, `DieselPartLoad:`)

The governor of the game with the MTU 16V 4000 R43L: 95 kg m2 with the generator, the full-load moment 0.55 / 0.80 / 0.95
/ 1 / 1 of the rated 12 732 N m at 600 / 900 / 1200 / 1400 / 1800 rpm (Z-02). The moment without boost, the friction,
`TurboTime`, `BoostRatio` and the gains of the governor are fitted to the physics model's run from idling to full power
(Z-04, B-02). The fuel goes by a map of fills (`DieselPartLoad:`) on the same moments: 199 / 196 / 205 g/kWh at 1000 /
1500 / 2400 kW on the load line (S2, MTU), the idling locomotive with its auxiliaries 11.25 kg/h. The protections are the
existing `engineGuard`, now also for a vehicle whose circuit asks for them (`GuardsEngine()`): the HT water at 99 deg C
idles the engine until it is under 95 deg C (`LoadSheddingWaterTemperature=99 LoadSheddingHysteresis=4`).

### The cooling (`TraxxCooling:`, `br285/enginecooling.h`)

The BR 285's own cooling, `physics::br285::EngineCooling`: the law of the shared `DieselCooling` (the keys of `Cooling:`
mean the same in `TraxxCooling:`) and what the BR 285 has beyond it. Two circuits, the engine's (HT, 920 kW at full
power) and the second (NT, 540 kW, the charge air and the oil), one hydrostatic fan of 55 kW for both. Its keys beyond
those of `Cooling:`: `OilThermostat=Water` (the shutters and the
fan of the second circuit go by its water, not by the oil), `ChargeAirRise` (the charge air 25 K over the NT water at the
rated power, in proportion to the power) and
`HydrostaticFan=Yes` (the fan gets the speed its thermostats ask for at any revolutions of the running engine), and those
of the standing engine above (`WaterThermostatOpen`, `WaterThermostatFull`, `StandingFlow`, `BlockOilConductance`,
`BlockCapacity`, `BlockConductance`, `HeaterOwnPump`). The fan
begins at 88 deg C of the HT and 48 deg C of the NT water and is full at 95 and 53 deg C. The radiators are fitted so that
at full power in air of 40 deg C the NT water stays at 53 deg C and the HT water under 97 deg C. The oil there settles at
76 deg C, within the 60 to 95 deg C before the engine of MTU's operating instructions of the 16V 4000 R43 (MS15042/00E,
the R43 and R43L alike), which give no warning or alarm of its temperature; the 88 to 93 deg C of the R41's
(M015575/06E) are another engine's.

### The control of the slip (`TraxxSlipControl:`, `br285/slipcontroller.h`)

One converter for the two motors of a bogie (S2), so the control works per bogie: the slip of a bogie is that of its
wheelset which slips the most in the direction of its force. Its share of the force falls by `SlipGain` (1.5 1/s for
each km/h) of the slip over `SlipTarget` (0.85) times the slip of the row for the speed, rises again no faster than
`SlipRecovery` (0.10 1/s) and never under `SlipLeast` (0.05); the tractive force and the dynamic brake both go by it. The
rows are the physics model's own slips at which the rail gives the most up to 10 km/h (0.6 km/h at rest, 0.9 at 10), then
those of the dry rail of the file (0.91 to 2.28 km/h up to 140 km/h); the control doesn't see the rail. It asks for sand
when a bogie slips over 1.5 km/h or its share is under 0.98, under 60 km/h, keeps it while the effort set is no less than
when it asked, then 3 s more (`SandSlip`, `SandRelease`, `SandMaxSpeed`, `SandHold`), and whenever the brake pipe is
under 2.5 bar, at any speed (`SandPipe`, the sanding at the rapid, emergency and automatic braking); the vehicle sands
by its automatic sanding where the cab allows it.

The adhesion is the game's law of Polach for each wheelset (`Polach: DryMu0=0.3525 WetMu0=0.2243`, with the loads of the
wheelsets by `CouplerHeight=1.06 PivotHeight=0.30`). The sand gives the rail before the leading wheelset of the
locomotive at least 1.25 times its mu0 and the others 1.12 times (`TraxxSlipControl: SandMu0Gain=1.25
SandMu0GainTrailing=1.12`, read by the circuit and given to the wheelsets by `Sand()`); any other vehicle's sand helps as
before, never past a dry rail.

### The heat of the motors and of the converters (`TraxxMotors:`, `TraxxInverters:`, `br285/motorheat.h`, `br285/inverterheat.h`)

The four motors are one body (Z-29): at 240 kN and 50 km/h with the fans fast they are 150 K over air of 30 deg C, 0.7 of
their losses those of the copper with the square of the force, the rest those of the iron with the speed; 660 s to come
to their temperature; the slow fans take 0.6 of the heat. From 180 deg C the control takes the force back evenly to the
continuous 240 kN at rest at 190 deg C, the whole envelope by the same share; the dynamic brake isn't taken back (Z-30).
The current of a phase of a motor shown in the cab goes with its moment, 250 A at 7088 N m (`RatedMoment`,
`PhaseCurrent`).

Each converter loses `1 - EtaConv` of the power of its bogie and is 45 K over the air at 1125 kW, 4 min to come to it
(Z-31); without its cooling it keeps 0.1 of it. It switches its bogie off at 155 deg C and on again under 100 deg C. With
one bogie off the drive has half its envelope at the file's `Pwheel` and half its dynamic brake; the friction brake
gives what the motors leave of the train brake.

### The heat of the brake discs (`TraxxBrakeDiscs:`, `br285/discheat.h`)

The 16 rings of cast iron (1040 by 660 by 25 mm, 92.59 kg each, Z-34) are two bodies: a layer 3 mm under the faces, which
takes 0.93 of the power of the friction brake (by the effusivities of the iron and the pad), and the core behind it. The
faces give the air `10 + 3.5 v^0.8` W/(m2 K) (v in km/h) and glow with an emissivity of 0.6. Between 300 and 450 deg C of
the faces the pads lose up to 15 % of their friction (UIC 541-3), through a second factor of the friction of the
distributor valve beside that of the weather (`TBrake::SetHeatFactor()`). The ice on the discs is not this part's: it
stays with the weather of the brakes.

### The snapshot

The record `dieselcircuit` keeps 44 numbers: the force and the revolutions set, the power taken from the shaft, the DC
link, the braking resistor, the force left to the friction brake, the interlock of the main reservoir, the alarm of the
charge air, the control of the slip with its sand, the temperatures of the motors and the converters with their latches,
the engine held cold, the share of the power, the train protection, the temperatures of the discs, the interlock of the handle of the
train brake and the precedence of the dynamic brake with its button, and (36 to 43) the cooling: the HT water, the oil,
the NT water, the fan, the shutters of the two circuits, the charge air and the block. A record of any
other length, or with a number out of its range, restores nothing; no earlier layout was ever released. A vehicle
restored from it runs on step for step as the one saved.

### What the cab shows

`Im` is the current of a phase of the motor with the greatest moment, under 0 while they brake. New keys of the Python
dictionary, for a circuit which has indications of its own (only this one): `engine_power_limit`, `t_motor`,
`t_inverter1`, `t_inverter2`, `t_brake_resistor`, `brake_resistor_fan`, `slip_bogie1`, `slip_bogie2`, and of its engine
`t_nt`, `t_charge_air`, `fuel_rate_lh`.

The effort set by the master controller is `eimp_t_pd` (0 to 1, `eimp_t_pdt` of traction and `eimp_t_pdb` of the dynamic
brake, as for every vehicle with the integrated controller). The circuit fills, as a vehicle with induction motors does,
the cab's row of the force (`DriveIndications()`): `eimp_t_fd`, `eimp_t_fdt`, `eimp_t_fdb` the force its control asks
for [kN], and of its unit `eimp_c1_fr`, `_frt`, `_frb` the force at the rims [kN], `_pr`, `_prt`, `_prb` that force over
the force at full effort at the speed (of the dynamic brake while it brakes), `_im` the current of a phase of a motor,
`_ihv` what the DC link takes [A] (with them `eimp_t_itothv`) and `_uhv` its voltage [V]; `_vm` stays 0, no voltage of
the motors being modelled. A screen which reads those keys of a vehicle with induction motors reads them of the BR 285
too; the `traxx_renderer` script its `.mmd` names is in the SVN, not checked here. The smoke of the engine goes up to
1800 rpm, the AI takes the engine as started over 0.8 of its 600 rpm of idling, and the smoke and the exhaust are
those of a start until 0.95 of them.

## The new sections and keys

Every one is described with its unit and its default in `docs/behaviour-changes.md` (the table "Data keys that need new
data"). Sections of the BR 285's circuit: `TraxxDrive:`, `TraxxLoadLine:` ... `END-TLL`, `TraxxBrakeResistor:`,
`TraxxSlipControl:` ... `END-TSC`, `TraxxMotors:`, `TraxxInverters:`, `TraxxBrakeDiscs:`, `TraxxCooling:`. New optional
keys of shared sections, each doing nothing without it (why they are shared: "The BR 285 apart from the other
vehicles"): `Dimensions: Ra, Rb` (the running resistance from the file), `Brake: DiskMuV, KEFillG, KEFillPR, KEReleaseG,
KEReleasePR`, the action 32 of `UBB1`..`UBB3`, `Cntrl. BrakeHandleFirstStage, BrakeHandleSprings, LocBrakeHandleSprings,
LocalBrakeTraxxRate, LocalBrakeTraxxSpeed, LocalBrakeTraxxTime, LocalBrakeTraxxDistance, LocalBrakeTraxxWarning,
LocalBrakeTraxxAck`, `UCList: ReturnPositions, LocalBrakeED`.

## The numbers (tests/unit/test_br285*.cpp)

All in air of 20 deg C unless said, the speed held as on a roller rig where a speed is given.

T1, full effort, the adhesion taken out (the envelope of S3, `w1_F_v.csv`; the numbers of the file give it within 0.01 %, the test checks the game within 1 % of it):

| v [km/h] | 0.5 | 5 | 10 | 20 | 27 | 30 | 40 | 60 | 80 | 100 | 120 | 140 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| the file [kN] | 299.56 | 294.82 | 289.56 | 279.02 | 271.65 | 245.14 | 183.86 | 122.57 | 91.93 | 73.54 | 61.29 | 52.53 |
| S3 [kN] | 299.56 | 294.82 | 289.56 | 279.02 | 271.65 | 245.14 | 183.85 | 122.57 | 91.93 | 73.54 | 61.28 | 52.53 |

| what | the file | the papers / the physics model |
|---|---|---|
| T2 full load at 80 km/h after 40 s (from idling, HT 60 / NT 45 deg C) | 2042.84 kW at the rims, 1772.17 rpm, 1772.17 V, 2333.20 kW at the shaft | 2042.8 kW; 1773.02 rpm, 2335.28 kW |
| T3 balancing speeds, 1000 t on 0 / 2.5 / 7.5 per mille, 2000 t on 0 / 2.5, 3000 t, 4000 t | 113.53 / 92.74 / 61.74 / 82.70 / 59.83 / 66.17 / 55.27 km/h | S3: 113.5 / 92.9 / 62.0 / 82.6 / 59.9 / 66.1 / 55.3 |
| T4 1000 t from rest on a dry rail to 40 / 60 / 80 / 100 km/h | 58.3 / 114.6 / 216.5 / 436.7 s | 58 / 115 / 217 / 437 s |
| T5 dynamic brake at 5 / 10 / 38.4 / 100 / 140 km/h | 75.0 / 150.0 / 150.0 / 57.6 / 41.14 kN | 75 / 150 / 150 / 57.6 / 41.1 |
| T6 full service, R / P at 140 km/h, motors + friction | 41.1 + 88.7 = 129.8 / 41.1 + 58.8 = 99.9 kN | 124.6 / 97.8 (the model's weaker friction at speed) |
| T7 emergency at 80 km/h, R | 30.00 kN of the motors, 3.607 bar | 30 kN, 3.6 bar |
| T8 emergency stops of the locomotive alone, 21 points G / P / R | within +2.1...+4.1 / -4.3...+0.6 / -0.7...+3.9 % | S5 p. 23 |
| T9 emergency fill to 95 %, release to 0.4 bar, P / G | 2.95 / 16.45 s, 17.83 / 49.96 s | 3.0 / 17 s, 18 / 50 s |
| T10 main reservoir 8.5 to 10 bar | 29.97 s | 30 s |
| T11 fuel at 1000 / 1500 / 2400 kW; idling locomotive | 199.26 / 199.05 / 205.00 g/kWh; 11.25 kg/h | 199 / 196 / 205; 11.2 |
| T12 power share at 40 deg C, 400 / 1200 m | 1.00 / 0.92 | 1.00 / 0.92 |
| T13 30 min full power at 60 km/h in air of 40 deg C: NT, charge air, HT | 52.85 / 77.79 / 94.70 deg C (the compressor running all the time, 60 min: 52.83 / 77.83 / 94.84) | <= 53 / < 81 / < 97 |
| T14 NT held at 60 deg C; HT at 99.5 deg C | share 0.8, 98.58 kN at 60 km/h; share 0, 600 rpm | 0.8; 0 |
| T15 from rest, dry rail, with and without sand | 300.09 / 257.49 kN | >= 300 / 270.5 |
| T16 loads of the wheelsets at 300 kN | 189.2 / 223.9 / 211.2 / 245.8 kN | 168 / 203 / 199 / 234 (see below) |
| T17 wet rail at 10 km/h: utilisation, mean and greatest slip | 0.908, 0.765 km/h, 1.45 km/h | >= 0.85, < 1.05, < 3 |
| T18 motors at 240 kN and 50 km/h, 30 deg C | 180.00 deg C (162.6 deg C at 30.64 km/h, the fastest it gives 240 kN) | <= 180 |
| T19 motors at 190 deg C, force from rest | 239.58 kN | 240 |
| T20 converter off / on; one bogie off at 60 km/h | 155.00 / 99.98 deg C; 61.285 kN | 155 / < 100; 61.3 |
| T21 resistor at 800 kW a branch, 40 deg C, 1 h | 299.99 deg C, 3.800 ohm, 852.6 kW at 1800 V | <= 300, 3.8, 852 |
| T22 20 min at 80 km/h on the full dynamic brake | 250.37 deg C, fan fast | <= 300 (model 255.9) |
| T23 core of the discs after two emergency stops from 140 km/h, R | 130.0 deg C at the most, the faces 157.2 | < 400 (model 129.0 with the same 0.93, the faces 154.0) |
| T24 40 wagons of 15 m, emergency: the last wagon's cylinders over 0.1 bar; its pipe 0.5 bar down | 2.03 s (296 m/s); 2.59 s | 2.45 s (250 m/s, the least of UIC 540) |
| T25 the interlocks | no tractive force | no tractive force |
| T26 cold engine, full effort | set and settled 800.00 rpm, 818.4 rpm at the most | 800 |
| T29 snapshot during dynamic braking with the resistor at 248 deg C, and with a converter off | the same 1000 steps on, bit for bit | the same |

## What the SVN needs

1. `docs/br285_v1/br285.fiz` in place of `dynamic/pkp/br285_v1/br285.fiz` once a build with this branch is out. An
   older build can't drive the new file (it has no `WWList`); the old file on the new build drives as before (it has
   none of the new sections). The unit tests' copy of the old file (`tests/unit/data/fiz/br285_v1/br285.json`) stays as
   it is for the golden traces.
2. `docs/br285_v1/br285.mmd` in place of `dynamic/pkp/br285_v1/br285.mmd`: the SVN's file with what the physics drives
   added, each place marked "BR 285 physics:": the engine's pumps, the Webasto, the hydrostatic fan, the turbocharger,
   the fan of the braking resistor, the eight positions of the master controller, and, commented, the switches, lamps
   and gauges the cab models have no submodels for yet. Sounds no vehicle of the SVN has (the water pump, the Webasto,
   the fan of the resistor) are `silence1.wav` until they are recorded. The master controller of the cab models needs an
   eighth mark.
3. The TRAXX screens may read the new keys of the Python dictionary.
4. `lang/*.po`: nothing; no new command, switch or lamp.
5. Recordings: the water pump, the Webasto, the fan of the braking resistor, and the MTU 4000's own turbocharger (the
   `.mmd` takes the 6H1800's).

## Where it departs from the sources

The physics model and its numbers:

- Where the specification's text and the physics model's code differ, the code is followed, as the targets of the tests
  come from it: the power share clamps the share on the load line (0.8 is 1600 rpm), the revolutions change by at most
  450 rpm a second, the revolutions are led 30 kW ahead of the power and the engine loaded 15 kW over its line only while
  it may give more; from idling the full power comes after about 8 s, not the "25 s" of an earlier note; with one bogie
  off the envelope is halved; the dynamic brake from the controller is the effort times the envelope at that speed and
  the train brake's request is absolute, the greater holding; the DC link of the braking is 1800 V.
- T2 is 1772.17 rpm and 2333.20 kW against the model's 1773.02 and 2335.28 (0.05 % and 0.09 %): the game's NT water warms
  through its oil, which the model leaves out, and lags 0.7 K at 40 s, so the fan turns less. The test holds the model's
  values within 0.1 % and 0.2 %.
- The game's fan turns with its thermostats' demand at any revolutions of the engine (`HydrostaticFan`, assumed from S2
  1-34/35).
- The NT circuit takes `OilShare` of the heat of the fuel at every power: 214 kW at 1000 kW and 18 kW idling, where the
  model's NT heat goes with the root of the power (141 kW and 1 kW). Full power, which the radiators are fitted to, is
  the same.
- The pumps of the two circuits (2.9 and 7.7 kg/s, S4) are not given: the game has one `WaterFlow` for both. `WaterFlow`,
  `OilFlow` and `Exchanger` keep the code's defaults (Z), with which the radiators were fitted.
- The engine unloaded idling burns 7.25 kg/h against 7.6 (-4.5 %); the idling locomotive with its auxiliaries 11.25
  kg/h against 11.2. The map gives 199.05 g/kWh at 1500 kW against 196 (+1.6 %).
- T26: the set and settled revolutions of the cold engine are 800 rpm; the game's governor overshoots to 818.4 rpm
  going up from idling.
- The compressor's 26.1 kW are taken from the DC link while it runs, whatever the revolutions (the papers); the model
  counts it nowhere. T13 was run with it standing as the model's; with it running all the time the temperatures are
  the same and the force at 60 km/h after an hour 121.25 kN instead of 122.57. The test holds that force within
  0.15 % of the 26.1 kW taken once at the DC link and carried through the converters, the motors and the gear
  (121.149 kN): the fan, taken from the shaft as well, moves it by 0.057 kN a kW, and is 52.63 kW with the losses of
  the engine to the engine room and its oil warmed by the block.
- The auxiliaries during the dynamic brake are fed from the braking power, the rest goes to the resistors (the
  specification and S2 1-54 as the model cites it); the model's code sends all to the resistors. T22: 250.4 deg C
  against 255.9.
- The fans of the braking resistor take 16 / 2 kW from the DC link; the model has the numbers but doesn't count them.
- The branches of the resistor share one state.
- No `EDRate`: the pace of the dynamic brake is that of the controller and of `ForceRate`.
- Rolling against the reverser the motors give back only what the resistors and the auxiliaries take of the power
  (217.7 kN at 30 km/h); the papers and the model say nothing of the case (assumed).
- The controller is the universal one of `UCList:` (`EIMCtrlType=3`), not type 1 with a `CtrlRate` key; `IniCDelay=0`.
- The independent brake is an air brake alone: the handle doesn't set the controller's dynamic brake (`LocalBrakeED=No`).
- T9: a full service application with the handle at B+ fills the cylinders in 5.8 s (P), not 3 s: the shared driver's
  valve `MHZ_6P`, with its first stage of 0.4 bar at once (`BrakeHandleFirstStage`), still takes its time to bring the
  pipe to 3.4 bar. The valve's own times (emergency fill 2.95 s, release to
  0.4 bar 16.44 s) are those asserted. Released to 0.05 bar the game's valve takes about 33 s (P) and 86 s (G).
- The share of a service application is over 1.6 bar of the pipe (`HiPP - LoPP`), the model's over 1.5 bar.
- One cylinder pressure for the vehicle: with one bogie off the friction brake isn't full on that bogie alone, and there
  is no double gauge C1/C2.
- Up to 3 km/h the locomotive may pull against its applied train brake (S1, S2).
- The train protection's braking over 145 km/h stops under 145 km/h again (S1: "interrupted"); there is no PZB in the
  game's ATP framework to put it in.
- The adhesion is the game's law of Polach, not the model's Curtius-Kniffler: T15 without sand 257.49 kN (the model
  270.53, -4.8 %, inside its 5 %), the slip on the way up to 2.02 km/h; the sand is 1.25 on the leading wheelset of the
  locomotive and 1.12 on the others, as in the model (S2 5.7: four sanders, the sand only before the outer wheelsets). No fall of the adhesion with the
  speed by a key of its own.
- The rows of the control of the slip are the model's 0.6 / 0.9 km/h up to 10 km/h and the dry rail's peak beyond, not
  one value by the state of the rail: on a wet rail the control takes 0.908 at 10 km/h and 0.83 at 20-80 km/h, and 1000 t
  start on the model's wet rail 6 to 19 % later than in the model (104.3 / 171.0 / 276.1 / 496.2 s against 87.9 /
  146.65 / 248.35 / 468.55 s), the sand being the model's.
- T16: the loads are those of the game's law (189.2 / 223.9 / 211.2 / 245.8 kN), not the model's 168 / 203 / 199 / 234:
  the model takes the force at the couplers, leaves out `Mred` and counts the height of the pivots twice.
- The force from the motors' heat: k uses the file's `F0` (300.09 kN), so 190 deg C give 240 kN exactly; the iron losses
  are half fixed, half with the load (a constant of the law). The model anchors the motors' 150 K at 240 kN and 50 km/h,
  outside the envelope (240 kN is given up to 30.64 km/h).
- Nothing in the game stops the cooling of the converters; a test switches it off.
- T23: the specification's "107 deg C" is the model code's heat share 0.742; with the 0.93 of this file the model gives
  129.0 deg C, the game 129.3 at the most. Stefan-Boltzmann 5.670374419e-8 (the model 5.67e-8).
- T24: the game has no speed of a wave in the brake pipe; the delay is what the shared hose exchange and the wagons'
  distributors give. The model's 2.45 s is when the force of the last wagon begins to rise with the signal at 250 m/s,
  the least UIC 540 allows (Z-36; the literature 200 to 280 m/s), the same moment as the game's cylinders passing
  0.1 bar. Asserted: the last wagon brakes after the first, the signal runs the 600 m at no less than 250 m/s, and no
  wagon's pipe falls before that of the one ahead. Measured: the cylinders over 0.1 bar at the 1st / 10th / 20th / 30th
  / 40th wagon after 0.66 / 0.82 / 1.17 / 1.74 / 2.03 s, so 296 m/s over the train (-17 % of the 2.45 s, outside the
  +/-10 % of br285.md 9.2), with the head 0.55 s behind the model's (an ESt3's own delay) and the rest faster; the last
  wagon's pipe 0.5 bar down after 2.59 s (an ESt3 starts to fill on a smaller drop). Changing it is changing the brake
  pipe of every train, which this branch doesn't. The emergency application is the locomotive's pipe forced to
  0 bar by the test, not the `MHZ_6P` handle put to emergency.
- The keys don't all have the names of the specification: `ForceRate` for `FlowRate`; no `EtaGear` (the gear is `Engine:
  TransEff`); `AuxPower`, `ConverterPower`, `MotorFanHigh`, `MotorFanLow`, `MotorFanForce` for `PauxConst` and `PauxEl`;
  `DynBrakeForce`, `DynBrakePower`, `DynBrakeFullSpeed` for `EDForce`, `EDPower`, `EDFadeSpeed` (those names are taken);
  the slip control's keys prefixed (`SlipTarget`, `SlipGain`, ...) for the bare `Target`, `Gain`, and `SlipGain` in the
  model's unit (1/s per km/h); `RatedMoment` for `Moment`. Not in the file, as nothing reads them: `MaxRpm` of
  `TraxxMotors:` (the cut-off at 1.02 times the motors' revolutions is not modelled), `Count` and `Losses` of
  `TraxxInverters:` (the count is the two bogies, the losses are `EtaConv`), `Brake: DiskThermal` (the discs are the
  circuit's `TraxxBrakeDiscs:`). `ConvectionSpeed` of the discs is per km/h, as the source's correlation.
- The sections `LightsList:`, `WiperList:`, `SpeedControl:`, `Switches:` and `Load:` of the specification are not written:
  their cab data have no source at hand, and none is needed to load or drive.
- The track has no height in the game: the circuit is given 0 m above the sea, so only the air's temperature derates the
  engine in play (T12 tests the derating with the height on the part alone). The sky's `gfx.atmosphere.altitude` is not
  used, as it would derate every engine of a scenery.
- The demand of the dynamic brake from the controller is z times the envelope at that speed (`DynBrakeForce`, falling
  under `DynBrakeFullSpeed`, at most `DynBrakePower` over v) times the share the hot resistors allow, as in the model,
  not as the specification's text writes it.
- The fans of the motors are counted by the force of the step before, as the power of the auxiliaries is (as in the model).
- A dynamic brake without a valid braking resistor leaves the circuit undefined (one line in the log), rather than a
  brake into nothing; a file with neither drives without a dynamic brake.
- The wagons of T3 have no rotating mass; those of T4 have the model's 4 %.
- The overspeed target "the pipe under 1 bar" isn't tested: 5 s after 145 km/h the pipe is at 1.94 bar, an emergency
  application by the circuit's threshold (under 2.5 bar), with the cylinders full (2.559 bar in P).
- `Ra`, `Rb` are over the file's 82.0 t (4.5605, 4.7763e-4), not the charts' 81.7 t; `Rb` is per (km/h)^2; `Cx=0` as the
  charts' resistance has the air in it, so the BR 285 has no wind and no shielding behind another vehicle; standing it
  has the 0.5 N/kN of the code on top.
- `SpringBrake: MaxSP=6.0`, the pressure the cylinders of the spring brake are filled to, is over the 4.8 bar of the
  papers so that they reach it: the springs are wholly released at 4.8 bar (`MinFP`), 28 s after they are let go
  (S1 4-2: up to about 30 s).
- The wheel slide protection of the locomotive acts on each wheelset (S2 5.6); the game's anti-slip brake
  (`ASB=Yes`) lets the cylinders of the whole vehicle out at once. On a wet rail it makes the full service stop in R
  from 100 km/h 340 m instead of 319.
- In multiple traction each unit gives what it would alone: the limits of the sum of the tractive forces, 550 kN
  (S1 4-1), and of the dynamic brake asked by the controller, 150 kN shared between the units (S1 4-20), are not
  modelled.
- Not modelled: the traction cut-off at 1.02 times the motors' greatest revolutions, the cab lamps of a bogie off, a
  fuel tank and `fuel_level_*`, `tractionacmotor:` and `inverter:` sounds for a diesel-electric, a second sound of the
  resistor's fan.
- The `.fiz` is 7-bit ASCII (and so Windows-1250), as every file under `docs/`, with comments on lines of their own.

## Known upstream bugs, seen and not changed

- `ConsistBrakeBlending` calls `TBrake::GetFC()` with its two arguments the other way round, so a vehicle braked by it
  shouldn't be given `DiskMuV` until that is put right.
- The force of a gradient is taken by `TotalMassxg`, the weight with `Mred` in it, for every vehicle: the rotating masses
  count as weight on a gradient (6694 kg more for the BR 285, 0.49 kN on 7.5 per mille).
- The ramp of the revolutions set of the governor, coming down to a target, stops a whole step under it for every vehicle
  whose revolutions asked for change by less than a step; the BR 285's circuit stops at its target.
- At steps of 0.1 s the governor settles the BR 285 at 60 km/h at 1724.7 rpm instead of 1777 (not traced; the game never steps by
  more than 0.01 s).
- The smoke of a diesel-electric's engine was not a number while `Im` was under 0 (a DC link feeding braking resistors);
  put right in this branch, where `Im` is 0 or over the smoke is as it was.

## Sources

The maker's papers (A): the operating manual 3EGK000001N0607, the short description 3EGK000051N0607, the tractive effort
charts ANDI-2011 (identified, I), the Bombardier presentations, the UTK certificate, MTU's data of the 16V 4000 R43L
(the operating instructions MS15042/00E of the 16V 4000 R43, R43L and R43R: the oil, the thermostats, the NT water, the
charge air) and VEM's of the DREBZ4514-6A; the literature (L): UIC 540 and 541-3, EN 15551, O. Polach, Wear 258 (2005),
Sawczuk and Szkoda on cast iron discs. All the numbers come from the author's physics model of the BR 285 in Python with
its register of assumptions, outside this repository.
