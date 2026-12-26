# ST44 (M62): the physics of a diesel-electric locomotive, by its book

This branch gives MaSzyna what the ST44 with its 14D40 engine is, as its book describes it (E. Domański, Z. Ożóg,
*Lokomotywy spalinowe serii ST44*, WKiŁ 1984, 3rd ed.): the excitation of the generator by the amplistat AW-3A and its
selective node, the load regulator of the governor moving the core of the inductive transmitter ID, six traction motors
each on its own branch and wheelset, the shunt field relays RP1 and RP2 by U/I of the generator, the slip relays BB303,
the pressure switch RDW of the brake pipe, the starter (the generator as a series motor on the battery), the protections
of the engine and its cooling by the heat balance of its two water circuits, with the shutters and the fan worked by the
thermostats or by hand. It builds on the SM31 branch (`feat/sm31-de-physics`): the governor of `DieselTorqueModel`, the
fuel and the adhesion of each wheelset by the law of Polach are used as they are.

Every part is switched on by optional keys and sections of the `.fiz`. Without them a vehicle runs exactly as before:
the whole unit test suite, the golden traces of every vehicle among them, passes number for number.

The excitation by the amplistat works only with all it needs: `DEExcitation:` with `SelectiveExcitation=Yes`, `DEMotors:`,
`DieselTorqueModel=Yes` (the load regulator follows the governor's rack) and `DEExcitationSettings:` up to the last
position. A file with only some of them logs once, after it is read, what is missing
(`DEExcitation: the excitation by the amplistat needs ..., the vehicle runs without it`), and the vehicle runs as it did
without them.

The data for the game's own ST44 (`dynamic/pkp/st44_v2` in the SVN) is in [`docs/st44_v2/`](st44_v2/):

- `st44.fiz.inc` is the new physics file, included by `st44-1030.fiz`, `st44-282.fiz` and the other ST44 and M62 of the
  folder with the 14D40. The vehicles with the Kolomna 12CzN engine (`st44-12xx.fiz.inc`) are another engine and keep
  their file.
- `st44.mmd.inc` is the present one with the switches of the radiators and the lamp of the load taken off, bound to the
  submodels the cab model `st44_a.e3d` already has.

The unit test `tests/unit/test_st44.cpp` reads that very `.fiz` through the parser of the game.

The main circuit of the ST44 is a model of its own in `physics/components/st44/` (namespace `physics::st44`), behind the
interface of the main circuits of diesel-electrics (`physics/components/dieselelectricmaincircuit.h`, #787):
`maincircuit.*` reads `DEExcitation:`, `DEMotors:` and `DEExcitationSettings:`, steps the amplistat
(`selectiveexcitation.*`) and the branch of each motor (`tractioncircuit.*`), and keeps them in the snapshot record
`dieselcircuit`. Any of its three sections makes a vehicle's circuit the ST44's. It takes part in the vehicle's own drive
as it did before the move (`InVehicleDrive()`): it steps with the traction only, the speed of each motor is that of the
wheels with the slip of its wheelset against the mean of them, `Im` is the current of the generator, and the vehicle's
overcurrent relay and its relays of field shunting by U/I (`RelayType=4`) act after it. What is the engine's or the
vehicle's stays in `physics/components/selective.cpp`: the protections of the engine, its own needs (`OwnNeeds...`), the
starter, the cooling, the switch of the emergency excitation and the relays of `ShuntResistanceOn`.

## The parts

### The excitation of the generator (`DEExcitation:`, `st44/selectiveexcitation.h`)

The amplistat compares its setting with the selective node `F = max(U, r I, c (U + r I))` of the voltage and current
transformers TPN and TPT. Held steady, it gives the generator the three pieces of the selective characteristic:
`U = s`, `U = s/c − r I` and `I = s/r`; r = 0.0926 V/A is the ratio of the voltage limit to the current limit of every
curve of fig. 5-5, c = 0.717 comes from point B of fig. 11-9 (2000 A, 470 V); point A falls at 185 V (the book ~190 V).

- The setting goes with the speed of the engine, as the winding fed from the tachometric block does:
  `s = −182.9 + 1.0095 n` V from position 4 on (from the corners of fig. 5-5). Positions 1–3 have no regulating winding
  (relay RU10); their settings (147.5, 224, 246 V) give the powers of table 11-2 there.
- The regulating winding takes up to 18.7 % of the setting (470 V of the selective characteristic without ID against
  578 V of the external one on position 15). The governor's plunger moves the core of ID in when the rack is over the rack
  that holds the shaft power of the position (`DEExcitationSettings:`), out when under, in 6 s for the whole stroke. That
  is how the hyperbola of the power comes about. The last column of `DEExcitationSettings:`, the shaft power on five
  motors, is used only with `PoweredAxlesEmergency`, which the file doesn't set: without it the column is read and left
  unused.
- The amplistat drives the magnetising winding of the exciter W-600 (188 turns) against its demagnetising one (140 turns,
  1.3 A), 0.5–8.5 A; the stabilising transformer TS feeds the rate of the exciter's voltage back. The exciter, at 2.408
  times the speed of the engine, feeds the field of GP-312 (1.2 Ω, 0.9 s), whose electromotive force goes with the field
  and the speed: 586 V at 110 A and 750 rpm.
- The emergency excitation (`emergencyexcitation_sw:`, the command `emergencyexcitationtoggle`) leaves the amplistat out
  and feeds the exciter from the 75 V circuit: 30 V on positions 1–2, 3600 A at 325 V on 15 (p. 291).

### The motors (`DEMotors:`, `st44/tractioncircuit.h`)

Each of the six motors has its own branch on the generator, its own current, field, temperature and moment, and turns
with its own wheelset: a wheelset that slips takes less current. The branches are integrated implicitly with the counter
electromotive force linearised in the current, so a step holds however stiff the series motors are at speed.

- The magnetisation at full field `kΦ = 4.4895 tanh(F/250.2) + 0.003474 F` [N m/A] is that of the speed curve of fig. 5-9
  at 570 V (rms 0.4 %). The field is shunted by the book's resistors (`ShuntRes=0.023|0.00744`, 0.023 Ω, then with
  0.011 Ω in parallel): the share of the field follows from them and the copper of the field at its temperature, 0.61 and
  0.34 hot. With these the force at 90–100 km/h falls where fig. 1-2 does (the generator reaches 565 V) and the stages
  come at the book's speeds. The shunted curves of fig. 5-9 would give 0.486 and 0.281; they are not consistent with the
  rest of that figure (their moments give more power on the shaft than goes in), so they are left out. A file without
  `ShuntRes` keeps `FieldShare`.
- The resistances at 15 °C (armature 0.013 + interpoles 0.00812, field 0.0105 Ω) are those of the ED-118B; copper goes
  with its temperature. 5.4 kW of iron and mechanical losses a motor: what is left of the losses of the efficiency curve
  of fig. 5-9 at full field (461–904 A at 570 V) after the copper at 110 °C, the temperature of the book's
  characteristics (fig. 5-5), and the brushes.
- The slip relays BB303 watch the bridges of the motors 1-2, 3-4 and 5-6: at 2.7 V across the fields of a pair they take
  the excitation off, back at 0.85 of it (`SlipRelayReturn`, over 0 and up to 1; another value is logged and 0.85
  taken); the lamp of the load taken off blinks meanwhile. With the excitation off the currents die away with the field of
  the generator, so the relays drop out again only once the currents have fallen, not from one step to the next: at
  8 km/h on position 15, in the conditions of the book's fig. 1-2, they pick up about 1.7 times a second and each state
  lasts 0.22 s at the least (the book gives no rate).
- The forces of the motors each go to their wheelsets in the law of Polach (a new optional span of `WheelsetAdhesion`).

### The shunt field relays (`ShuntResistanceOn`, `ShuntResistanceOff`, `shuntresistancerelay.h`)

RP1 and RP2 have a current and a voltage coil: they go by the resistance the generator works into, U/I, which grows with
the speed. They pick up at 0.2116 and 0.2509 Ω and drop out at 0.098 and 0.1067 Ω, after 1 s: the book's currents (on at 2450 and
2250 A, off at 3600 and 3450 A) on the hyperbola of 1270 kW, the power of the generator the book's characteristic is
drawn for. The file
keeps `RelayType=1` with the speeds of `MotorParamTable`: a build without these keys shunts by the speed.

A stage has relays only when it picks up at a value over 0 and drops out under it, and only after a stage that has them:
with `ShuntResistanceOn` of one value the second stage isn't shunted, and a drop-out not under its pick-up, which would
take the stage in and out every `ShuntResistanceDelay`, leaves that stage and those after it without relays and is
told in the log. The relays take a stage over those they have down again. Through the band of each stage the field goes
up once accelerating and down once slowing down, on every position (a test counts it on positions 9, 12 and 15).

### The engine (`DieselTorqueModel=Yes`, `DieselFullLoad:`)

The governor of the SM31 branch, with the 14D40: 520 kg·m², the set speed `400 + MR` (MR1 +50, MR2 +100, MR3 +200,
MR4 −25 rpm) from `WWList`, the moments at full fuel and without the turbochargers (the Roots blower only) from the model
of the engine, which gives 25 kg/h idling and 215 g/kWh at 1470 kW, the boost in 2.5 s. The generator loads the engine by
its electromagnetic power and its losses, the engine's own needs by the machines it drives (`OwnNeedsCubicPower` for
the fans of the motors and of the generator and the water pumps, `OwnNeedsLinearPower` for the A-706A and the WS-652,
`OwnNeedsCompressorPower` for the KT-7, loaded while it pumps and running light once its governor has cut it out, the exciter and the fan of the radiators as they run), with
`GeneratorEff=1` and `AuxiliaryPower=0`.

### The starter (`StarterFluxA`, `CrankingMoment`)

The generator turns the engine as a series motor on the battery 32TN-450, against the compression and the friction of the
engine, the more of them the colder the oil: 1830 A at once, about 790 A after 5–8 s at 80 rpm (the book: 1850 A, then
400–800 A), the fuel after 6 s, idling at about 12 s (the book: 12–15 s). An engine not fired after
`StarterTimeLimit` (20 s when not given, assumed) has failed to start: the starter lets go and the line breaker opens.
`CrankingTime`, the time the simpler starter of the governor takes to `CrankingRpm`, isn't used with this one.

### The protections

- `PressureSwitchOff=3.0 PressureSwitchOn=4.5 PressureSwitchExcitation=Yes`: the RDW takes the excitation off under
  3.0 bar of the brake pipe and gives it back over 4.5, the line contactors stay closed.
- `OilExcitationPressure=0.22`: RDM2, no excitation under 0.22 MPa of oil.
- `LoadSheddingWaterTemperature=93 LoadSheddingOilTemperature=73`: TRW and TRM take the load off; the engine idles and the
  lamp of the load taken off (`i-loadoff:`) is lit. They give the load back `LoadSheddingHysteresis` under their
  temperatures (5 K when not given, assumed as the thermostats of the shutters; the book gives no differential).
- `EngineOverspeedRpm=872`: the safety governor stops the engine, which doesn't start again until it has stopped.

None of these latches until the controller is back at 0: each gives the excitation or the load back by itself once its
cause is gone (the pressure, the temperature, the slip), so the AI, which keeps its controller where it wants the force,
isn't left without power. The safety governor opens the line breaker, which the AI closes again as for any other cause
once the engine has stopped. The ST44 has no overcurrent relay of the motors in this model: `ImaxLo` isn't in the file,
and with `DEMotors:` the current `Im` it would be compared with is that of the generator.

### The snapshot

A snapshot keeps, for a vehicle that has them, the amplistat, the exciter and the core of ID, the current and the
temperature of each motor and of the generator with its voltage, current and electromotive force (the record
`dieselcircuit` of the main circuit, with the shares of the tractive force of the wheelsets after it), the timer of the
shunt field relays, the cooling with its switches, the emergency excitation, the load taken off and the safety governor
(`engineguard`), and the time the starter has been turning the engine. The load of the fan of the radiators on the engine is put back from the
speed of the fan, so the governor's next step goes on from what it had.
### The cooling (`CoolingModel=HeatBalance`, `Cooling:`, `dieselcooling.h`)

The circuit of the engine with its radiator, the oil with its exchanger, the water of the oil with the other radiator, one
fan driven through a hydraulic coupling: the shutters open at 75 °C of the water and 65 °C of the oil, the fan reaches
1395 rpm (at 750 rpm of the engine) at 85 and 70 °C. On the desk the switches `coolingauto_sw:` (automatic control),
`watershutters_sw:`, `oilshutters_sw:` and `radiatorfan_sw:` work them by hand (ch. 7.9.3); without air the cylinders
let the shutters fall shut and the coupling empty. The temperatures go into the heat model, so the gauges and the flags
of the cab follow them. Working on position 15 at +40 °C the oil stays at 71 °C, under the 73 °C of the TRM.
The water heater, switched on with the water pump, warms the block of the engine standing, its water and its oil alike
(`HeaterPower`, 30 kW assumed): at −10 °C the engine is too cold to start (`WaterMinTemperature=8`,
`OilMinTemperature=15`) until the heater has warmed it, which takes it about three hours.

## The numbers (tests/unit/test_st44.cpp)

On position 15 the load regulator holds the rated 1470 kW of the 14D40 less the 14.8 kW its exhaust silencer costs on
the locomotive (p. 91, 150, 401): 1455.2 kW. The other positions hold what table 11-2 gives on the locomotive. The force
is compared in the state of the book's measurement: accelerating on position 15, the engine hot with the fan of the
radiators at its full, the compressor cut out, the windings at 110 °C.

| v [km/h] | 20 | 25 | 30 | 35 | 40 | 45 | 50 | 60 | 70 | 80 | 90 | 100 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| the file [kN] | 193.4 | 161.4 | 134.9 | 117.7 | 102.1 | 90.6 | 82.0 | 67.8 | 58.5 | 51.3 | 45.6 | 37.7 |
| fig. 1-2 [kN] | 191.5 | 164.0 | 137.5 | 118.2 | 103.9 | 92.1 | 82.9 | 68.9 | 58.7 | 51.2 | 44.4 | 38.1 |
| difference | +1.0 % | −1.6 % | −1.9 % | −0.4 % | −1.7 % | −1.6 % | −1.1 % | −1.6 % | −0.4 % | +0.2 % | +2.7 % | −1.0 % |

The generator gives 1241 kW on position 15 at 3600 A (table 11-2: 1232 kW ± 2.5 %) and 1338 kW at 2740 A with the
auxiliaries of the stand (1360 kW; the stand's engine has no silencer, 14.8 kW more). Positions 1–14 fall within the
ranges of table 11-2 on the locomotive; with the auxiliaries of the stand they come out 2–12 % under its column, which
the auxiliaries the book lists don't explain. The external characteristics of fig. 5-5 are met within 2 % on positions
XII and XV up to their current limits; on I–IX the file holds the powers of table 11-2, where fig. 5-5 shows other
ones. Under 12 km/h the slip relays work at the limit of adhesion, as the book's stretch A–B. At 12–16 km/h the file
gives 284 and 233 kN against 316 and 250 kN (points B and C): the generator there gives what fig. 5-5 shows, but the
losses of the motors by fig. 5-9 at 700–800 A don't let the book's force out; the book's figures don't agree there.

| what | the file | the book |
|---|---|---|
| shunting, accelerating on position 15 | 38 and 57 km/h | 35 and 50–55 km/h, 2450 and 2250 A |
| shunting with 1500 t | 38.1 and 53.5 km/h | 35 and 50–55 km/h |
| idling | 25 kg/h | 25 kg/h |
| start | 1505 A at once from the battery run down to 61.5 V with the engine stopped, 725 A at 80 rpm 5–6 s into the cranking, idling 12.3 s after the start is called for | 1850 A, then 400–800 A after 5–8 s; 12–15 s |

## What the SVN needs

1. `docs/st44_v2/st44.fiz.inc` in place of `dynamic/pkp/st44_v2/st44.fiz.inc` once a build with this branch is out. An
   older build ignores the new keys and drives the ST44 by `WWList`, `MotorParamTable` and the speeds of the relays,
   which are those of this model.
2. `docs/st44_v2/st44.mmd.inc` in place of `dynamic/pkp/st44_v2/st44.mmd.inc`. The throw of the levers `sw-*` is to be
   checked on the model.
3. The emergency excitation switch is in the machine room, not in the cab model: until it is modelled, the command
   `emergencyexcitationtoggle` can be bound in `eu07_input-keyboard.ini`.
4. `lang/*.po`: "emergency excitation", "automatic control of the radiators", "water radiator shutters", "oil radiator
   shutters", "radiator fan".

## Where it departs from the book

- The dynamics of the amplistat, the transformers TS, TPT and TPN, the governor and the turbochargers: the book has none;
  they are set for a stable loop and the book's steady states.
- The curves of magnetisation of the exciter and the generator are assumed through the book's working point; in a steady
  state the amplistat makes their shape irrelevant.
- The ground relay RZ and the fire alarm of the cab (`i-przekaznik_uziemienia`, `i-pozar*`) are not modelled.
- The 2M62 and the M62 of other folders with their own `.fiz` aren't changed here.

## Sources

The book (A), its figures 1-2, 1-3, 5-5, 5-9, 11-9 digitised by calibrated axes; Wikipedia (ST44, M62), Kowalski and
Szewczyk 2008, railway.supply (ED-118), Bobyr et al., UST Dnipro 2024 (GP-312, ED-118B, WS-652, W-600), the brake norms
of the M62 (RGUPS), O. Polach, Wear 258 (2005). All the numbers come from the author's physics model of the ST44 in
Python with its register of assumptions, outside this repository.
