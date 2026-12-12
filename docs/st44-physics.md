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

The data for the game's own ST44 (`dynamic/pkp/st44_v2` in the SVN) is in [`docs/st44_v2/`](st44_v2/):

- `st44.fiz.inc` is the new physics file, included by `st44-1030.fiz`, `st44-282.fiz` and the other ST44 and M62 of the
  folder with the 14D40. The vehicles with the Kolomna 12CzN engine (`st44-12xx.fiz.inc`) are another engine and keep
  their file.
- `st44.mmd.inc` is the present one with the switches of the radiators and the lamp of the load taken off, bound to the
  submodels the cab model `st44_a.e3d` already has.

The unit test `tests/unit/test_st44.cpp` reads that very `.fiz` through the parser of the game.

## The parts

### The excitation of the generator (`DEExcitation:`, `selectiveexcitation.h`)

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
  is how the hyperbola of the power comes about.
- The amplistat drives the magnetising winding of the exciter W-600 (188 turns) against its demagnetising one (140 turns,
  1.3 A), 0.5–8.5 A; the stabilising transformer TS feeds the rate of the exciter's voltage back. The exciter, at 2.408
  times the speed of the engine, feeds the field of GP-312 (1.2 Ω, 0.9 s), whose electromotive force goes with the field
  and the speed: 586 V at 110 A and 750 rpm.
- The emergency excitation (`emergencyexcitation_sw:`, the command `emergencyexcitationtoggle`) leaves the amplistat out
  and feeds the exciter from the 75 V circuit: 30 V on positions 1–2, 3600 A at 325 V on 15 (p. 291).

### The motors (`DEMotors:`, `tractioncircuit.h`)

Each of the six motors has its own branch on the generator, its own current, field, temperature and moment, and turns
with its own wheelset: a wheelset that slips takes less current. The branches are integrated implicitly with the counter
electromotive force linearised in the current, so a step holds however stiff the series motors are at speed.

- The magnetisation at full field `kΦ = 4.4895 tanh(F/250.2) + 0.003474 F` [N m/A] is that of the speed curve of fig. 5-9
  at 570 V (rms 0.4 %). The shunted fields carry 0.486 and 0.281 of the current: the curves of fig. 5-9 give these, and
  only with them does the force at 60–100 km/h meet fig. 1-2. The shunts of 0.023 and 0.011 Ω the book lists would give
  0.61 and 0.34: the book contradicts itself there, and the model goes by its characteristics.
- The resistances at 15 °C (armature 0.013 + interpoles 0.00812, field 0.0105 Ω) are those of the ED-118B; copper goes
  with its temperature. 7 kW of constant losses a motor (the balance of fig. 1-2 at the 1232 kW of the generator).
- The slip relays BB303 watch the bridges of the motors 1-2, 3-4 and 5-6: at 2.7 V across the fields of a pair they take
  the excitation off, back at 0.85 of it; the lamp of the load taken off blinks meanwhile.
- The forces of the motors each go to their wheelsets in the law of Polach (a new optional span of `WheelsetAdhesion`).

### The shunt field relays (`ShuntResistanceOn`, `ShuntResistanceOff`, `shuntresistancerelay.h`)

RP1 and RP2 have a current and a voltage coil: they go by the resistance the generator works into, U/I, which grows with
the speed. They pick up at 0.1954 and 0.1804 Ω (35 and 50 km/h of the book; at 35 km/h that is 2494 A, the book's RP1
setting 2450 A) and drop out at 0.095 and 0.1035 Ω (3600 and 3450 A on the hyperbola of 1232 kW), after 1 s. The file
keeps `RelayType=1` with the speeds of `MotorParamTable`: a build without these keys shunts by the speed.

### The engine (`DieselTorqueModel=Yes`, `DieselFullLoad:`)

The governor of the SM31 branch, with the 14D40: 520 kg·m², the set speed `400 + MR` (MR1 +50, MR2 +100, MR3 +200,
MR4 −25 rpm) from `WWList`, the moments at full fuel and without the turbochargers (the Roots blower only) from the model
of the engine, which gives 25 kg/h idling and 215 g/kWh at 1470 kW, the boost in 2.5 s. The generator loads the engine by
its electromagnetic power and its losses, the engine's own needs by the machines it drives (`AuxiliaryCubicPower` for
the fans of the motors and of the generator and the water pumps, `AuxiliaryLinearPower` for the A-706A and the WS-652,
`CompressorShaftPower` for the KT-7 loaded or running light, the exciter and the fan of the radiators as they run), with
`GeneratorEff=1` and `AuxiliaryPower=0`.

### The starter (`StarterFluxA`, `CrankingMoment`)

The generator turns the engine as a series motor on the battery 32TN-450, against the compression and the friction of the
engine, the more of them the colder the oil: 1830 A at once, about 790 A after 5–8 s at 80 rpm (the book: 1850 A, then
400–800 A), the fuel after 6 s, idling at about 12 s (the book: 12–15 s).

### The protections

- `PressureSwitchOff=3.0 PressureSwitchOn=4.5 PressureSwitchExcitation=Yes`: the RDW takes the excitation off under
  3.0 bar of the brake pipe and gives it back over 4.5, the line contactors stay closed.
- `OilExcitationPressure=0.22`: RDM2, no excitation under 0.22 MPa of oil.
- `LoadSheddingWaterTemperature=93 LoadSheddingOilTemperature=73`: TRW and TRM take the load off; the engine idles and the
  lamp of the load taken off (`i-loadoff:`) is lit.
- `EngineOverspeedRpm=872`: the safety governor stops the engine.

### The cooling (`CoolingModel=HeatBalance`, `Cooling:`, `dieselcooling.h`)

The circuit of the engine with its radiator, the oil with its exchanger, the water of the oil with the other radiator, one
fan driven through a hydraulic coupling: the shutters open at 75 °C of the water and 65 °C of the oil, the fan reaches
1395 rpm (at 750 rpm of the engine) at 85 and 70 °C. On the desk the switches `coolingauto_sw:` (automatic control),
`watershutters_sw:`, `oilshutters_sw:` and `radiatorfan_sw:` work them by hand (ch. 7.9.3); without air the cylinders
let the shutters fall shut and the coupling empty. The temperatures go into the heat model, so the gauges and the flags
of the cab follow them. Working on position 15 at +40 °C the oil stays at 71 °C, under the 73 °C of the TRM.

## The numbers (tests/unit/test_st44.cpp)

| | the file | the book |
|---|---|---|
| force at 20 / 50 / 80 km/h, position 15 | 195 / 90 / 57 kN (the fan running as cool as it is) | 191.5 / 82.9 / 51.2 kN |
| generator on position 15 at 20 km/h | 1283 kW | 1232 kW with the fan of the radiators at full |
| shunting with 1500 t | 35.8 and 50.3 km/h | 35 and 50 km/h |
| idling | 25 kg/h | 25 kg/h |
| start | 790 A after 5–8 s, idling at 12.3 s | 400–800 A, 12–15 s |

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
