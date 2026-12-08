# SM31 (Fablok 411D): the physics of a diesel-electric locomotive

This branch gives MaSzyna what it takes to drive the SM31 the way its book describes it: the generator with its
exciter and load regulator, the engine with its Woodward PGEV governor, the shunt field relays, the protection that
takes the excitation away, running on three motors, the cooling fan, the fuel, the adhesion of each wheelset and
the vigilance device standing. Every part is switched on by optional keys of the `.fiz`. Without them a vehicle runs
exactly as before: the golden traces of every vehicle of the unit tests are compared exactly, number for number.

The data for the game's own SM31 (`dynamic/pkp/sm31_v1` in the SVN) is in [`docs/sm31_v1/`](sm31_v1/):

- `411d.fiz` is the new physics file. The same file serves `411d.fiz`, `411d-025.fiz` and `411d-143.fiz`; the three
  files of the SVN differ today only in `MaxHoldTime`.
- `411d.mmd` is the present `411d.mmd` with one more line, the switch `emergencymotors_sw:`. The same line goes into
  `411d-025.mmd` and `411d-143.mmd`.

The unit test `tests/unit/test_sm31_v1.cpp` reads that very `.fiz` (converted to `tests/unit/data/sm31_v1.json`)
through the parser of the game and drives it from a dark cab to the first position, as described below. The numbers
in that section come from this test.

## The model, part by part

### Generator, exciter and load regulator (`DEGenUI:`, K2+K3)

Without the table, the force of a diesel-electric still comes from `WWList`, `Ftmax`, `Vhyp` and `Vadd` as before. With
the `DEGenUI:` ... `END-DGU` section, the current of the motors comes from the balance of the circuit instead: the
generator's terminal voltage U(I) at each position, read from the book's characteristics (figs. 1-3 and 4-1), against
the counter-EMF of six series motors and the resistance of their circuit (`MotorCircuitRes`, or `WindingRes`). The
moment of each motor comes from its own current through the curve of the LSm-430 (fig. 2-9).

- The excitation follows with the time constant of the exciter (`GenExcitationTime=0.35` s).
- The load regulator of the PGEV (the RRW rheostat) moves over its whole range in `LoadRegulatorTime=9` s. When the
  engine can't hold its revolutions, its pilot valve takes the load back. This is the overload pilot of the PGEV: in a
  15 rpm band below the set revolutions, at full speed 40 rpm further down.
- Positions 0 and 1 have no power. Position 1 only closes the line contactors; position 2 is the first with power.

### Engine and governor (`DieselTorqueModel=Yes`, K5)

Without the key the revolutions ramp as before (`AIM`, `RPMDecRate`). With it, they come from the balance of the
moments on the crankshaft:

- The inertia of the engine and the generator is `EngineInertia=210` kg·m².
- The governor is a PI controller on the speed error (`GovernorGain`, `GovernorTi`). It drives the fuel rack through a
  servo with the time constant `RackTime=0.12` s.
- The load on the engine is the power of the generator (`GeneratorEff=0.94`) and the engine's own needs, 15 % of it:
  fans, the auxiliary generator, the compressor.
- The full-load moment is constant, 1.1 times the peak of `WWList`.

The set revolutions of each position are the `WWList` column: 496 rpm on positions 0 to 4, then 72 rpm more each
position, up to 1000 rpm on position 11. These are the four solenoids A, B, C and D of the PGEV: A +1, C +2, B +4,
D −2 steps of 72 rpm. A load step of 600 kW at 1000 rpm costs 16 rpm, made up in 0.3 s.

### Shunt field relays (`RelayType=3`, K1)

Field shunting goes by the speed contacts of the tachometer generator (stage I at 30 km/h, stage II at 43 km/h, from
`MotorParamTable`) and by the current relay PB, as on the real locomotive:

- A step up waits while the motor current is over `ShuntCurrentRelease=180` A.
- Over `ShuntCurrentBlock=272.5` A the field goes back to full.
- Each change waits `ShuntDelay=3` s. Below the speed of a stage less `ShuntSpeedHysteresis=2` km/h, that stage drops.

On a grade with a heavy train the field goes back to full by itself.

### What takes the excitation away (K9)

- `OverspeedExcitationOff=80`: the speed relay takes the excitation off above 80 km/h and gives it back below
  78 km/h. The engine keeps running and the force is zero.
- `SecurityExcitationOff=Yes`: a braking by the vigilance device or the cab signalling takes the excitation off as
  well. Before, only `EmergencyBrakeMainOff` cut the traction, by stopping the engine.

### Running on three motors (`PoweredAxlesEmergency=3`, `WWListEmergency:`, K8)

The motor disconnector OS (`emergencymotors_sw:` in the cab, the command `emergencymotorstoggle`) switches to three
motors. It works only with the master controller at 0. On three motors:

- the positions take the rows of `WWListEmergency` instead of `WWList`;
- solenoid D is also fed on positions 10 and 11, so these give 784 and 856 rpm (book, 3.10.13);
- there is no field shunting.

### Cooling (`CoolingFanStages=4`, K10)

The SM31 has one fan for both water circuits, with four blade angles; the two thermostats set it. The primary
circuit gives up to 2/3 of the speed, the auxiliary circuit up to 1/3. The hysteresis of the thermostats comes from
`WaterCoolingOffTemperature=75` (TCH1 85/75 °C) and `WaterAuxCoolingOffTemperature=54` (TCH2 65/54 °C); without
these keys it stays 8 °C.

### Fuel (`FuelSFC`, `FuelIdle`, K4)

- The engine burns `FuelSFC=225` g/kWh of its power and `FuelIdle=14.5` kg/h besides; an hour idling is the book's 14.5 kg.
- The debug panel shows the fuel of every diesel-electric now (it showed 0 before).

### Adhesion of each wheelset (`AdhesionModel=Polach`, `Polach:`, K6)

Each of the six wheelsets has its own slip, solved implicitly by the creep force law of Polach (Wear 258, 2005). Its
normal load includes the weight transfer of the force at the coupler and at the bogie pivots: the leading bogie and
the leading wheelset of each bogie unload. The bases default to `Ad` and `Bd` of `Wheels:`.

- The rail is dry or wet by the friction of the track, so the weather works as before; sand adds `SandMu0Add`.
- Until a wheelset slips, the forces are those of the vehicle as a whole, as they were, so a vehicle standing braked
  doesn't change. On a dry rail at full power the SM31 runs as fast as without the law. On leaves the wheelsets slip
  up to about 1.4 m/s, and the force is held at the peak of the law.

### Vigilance device standing (`StandAwareDelay=15`, `StandMaxSpeed=30`, K7)

With the reverser in neutral and under 30 km/h, the vigilance device of the SM31 resets itself every 15 s, so it gives
no alarm (book, pp. 102-105). In forward or backward it counts as before: 60 s, then 2.5 s of light, then 2.5 s of
buzzer, then the brake. An alarm already on stays until it is acknowledged.

## What the driver does, from a dark cab to the first position

The keys are those of the default `eu07_input-keyboard.ini`. The cab of `sm31_v1` has clickable items only for some
of these steps.

| step | what the driver does | what the model does (measured on the new `.fiz`) | before (game's 411d.fiz, `DumbDE`) |
|---|---|---|---|
| 1 | battery (`j`), cab activation (`ctrl j`) | 24 V circuits on | same |
| 2 | fuel pump (`f`, cab: `fuelpump_sw`), oil pump (`shift f`), water pump (`ctrl w`, `w`) | the oil reaches `OilMinPressure=0.15` MPa in **5 s**; the engine won't start before | same |
| 3a | cold start only (scenery `T A`): water heater (`ctrl shift w`, `shift w`) | under `WaterMinTemperature=40` °C water or `OilMinTemperature=20` °C oil the start is refused. From 5 °C the heater needs **about 9 min** | no limits, the engine starts cold |
| 3 | starter (`m`, cab: `main_on_bt`) | fires within 1 s; the governor holds **496 rpm** **5 s** after the starter | the ramp of `AIM` |
| 4 | compressor (`c`) | the converter starts by itself 7 s after the engine (`ConverterStart=Automatic`); the main reservoir goes from 4.1 to 7.5 bar in **78 s** | same |
| 5 | release: FV4a to running (`num 6`), FD1 off (`num 7`) | **the pressure switch keeps the line contactors open while the cylinders are over 2 bar** or the brake pipe under 3.6 bar. From 4.3 bar the cylinders are under 2 bar **34 s** after the release | same |
| 6 | reverser forward (`d`) | the vigilance device counts 60 s once moving; rolling under 30 km/h in neutral it resets itself every 15 s | rolling in neutral it counted |
| 7 | master controller to 1 (`num +`) | the line contactors close after **1 s**; **no force**, position 1 has no power | row 1 of the old `WWList` had 30 kW |
| 8 | master controller to 2 | **24 kN at once** (484 A, 24 V); the engine stays at 496 rpm. Alone on a level track: 4.1 km/h after 10 s | the old SM31 crawled at 0.3 km/h at full power |
| 9 | further positions | positions 3 and 4 raise the voltage at 496 rpm; from position 5 the engine runs up 72 rpm a position; the load regulator follows in 9 s | — |

How this changes the driving:

- **Position 1 doesn't move the locomotive.** It is the position on which the driver checks the line contactors; the
  first force comes on position 2. On the old file position 1 already pulled.
- **The force follows the controller with a lag.** Notched up fast, the voltage follows within the exciter's 0.35 s,
  but the load regulator needs up to 9 s to the full load of a position, and the engine has to run up to the
  revolutions of each position first.
- **Full force at standstill: 3150 A, about 400 kN at the wheels.** On a dry rail the wheels hold; on a wet rail or
  leaves the leading wheelsets slip first, so sand (`shift s`) and slower notching are what helps.
- **Over 30 and 43 km/h the field is shunted by itself, with a 3 s delay.** A heavy train on a grade brings it back to
  full field by the current.
- **Over 80 km/h the force goes**, and comes back below 78 km/h.
- **A brake application by the vigilance device or the cab signalling takes the force at once**, with the engine
  left running.
- **With a motor out of order**: the master controller to 0, then the OS switch (`emergencymotors_sw`, or a key bound
  to `emergencymotorstoggle`). Positions 10 and 11 give less revolutions, and there is no field shunting.

## What the SVN needs

1. Replace `dynamic/pkp/sm31_v1/411d.fiz`, `411d-025.fiz` and `411d-143.fiz` with `docs/sm31_v1/411d.fiz`, only once
   a build with this branch is out. An older build reads the file without errors but ignores the new keys and
   sections: it then drives the SM31 from `WWList` alone, which is closer to the book than the present file, but
   without the generator's balance.
2. Add the line `emergencymotors_sw:` of `docs/sm31_v1/411d.mmd` to the three `.mmd` files.
3. Add a submodel `przelacznik_os` to `cab.e3d` and the low-poly cabs for the switch. Until then the switch has no
   clickable item; the command `emergencymotorstoggle` has no default key and can be bound in
   `eu07_input-keyboard.ini`, for example `emergencymotorstoggle ctrl shift o`.
4. `lang/*.po`: the new text "running on part of the motors", the tooltip of the switch.

Nothing in the code needs the SVN: without the new keys every vehicle, the present SM31 among them, runs as before.

## Where the model departs from its specification

- K1: a step up that has started waits until the speed drops a hysteresis under its threshold. Without this, with
  zero force during the 3 s, the locomotive hovered at 30 km/h.
- K2+K3: the effect of the revolutions on the voltage is limited to 2.0 (not 1.2). "Settles in 16 s" is read as
  within 2 % of the final value. `WindingRes` of a diesel-electric, never used before, is now the resistance of the
  motors' circuit in the generator's balance (or `MotorCircuitRes`).
- K4: the fuel leaves out the `powerfactor` of the heat model (1.40 for the SM31). Vehicles with `DEGenUI` lose the
  +15 % of `EnginePower`.
- K5: the full-load moment is constant. The specification's per-rpm curve from `WWList` gives 104 kW at 496 rpm,
  which stalled the engine at the start. The overload pilot is added. The dip for a 600 kW step is 16 rpm (the
  specification wanted 20–80; the book allows swings up to 20).
- K6: there is no reaction of the motor noses. `LeavesMu0` isn't read, since the rail state comes from the friction
  of the track.
- K7: the device still counts only over `AwareMinSpeed`, so standing in forward it never alarms either.
- K9: the vigilance braking takes the excitation off only with `SecurityExcitationOff=Yes`.

## Sources

### The book

S. Węclewski, *Lokomotywy spalinowe serii SM31*, a scan of 151 pages. It is the source of every number of the `.fiz`
marked (A).

- The text was read by OCR (tesseract, Polish) at 300 dpi; every number was checked against the image of its page.
- Figures 1-3, 1-4, 2-1, 2-4, 2-7, 2-9 and 4-1 were digitised by calibrated axes and line tracing. They give U(I) of
  the generator per position, F(v), the generator, the exciter, the auxiliary generator and the traction motor.
- The pages used are 10, 20, 48-49, 57, 70, 98-105, chapter 3.10.7 (the PGEV solenoids) and 3.10.13 (running on three
  motors).

### Articles, standards and manuals

- O. Polach, "Creep forces in simulations of traction vehicles running on adhesion limit", *Wear* 258 (2005), table 2:
  the adhesion law and its dry and wet parameters. https://www.oldrich.polach.ch/data/object_4/Wear_2005.pdf
- M. Babeł, M. Szkoda, *Eksploatacja i Niezawodność* 18(1) 2016, pp. 38–49, DOI 10.17531/ein.2016.1.6: the a8C22 and
  a8C22W engines (885 kW, fuel 17.74 kg/h in service, 850 K before the turbine).
  https://archive.ein.org.pl/sites/default/files/2016-01-06.pdf
- M. Babeł, B. Szachniewicz, "Modernizacja spalinowej lokomotywy manewrowej serii SM31": the LSm-430 motors, mass of
  the generator. https://yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-article-BPK6-0026-0038/c/Babel.pdf
- M. Babeł, *TTS* 1-2/2012: the working profile of the SM31 (idling 50–60 % of the time, 20–30 % load).
- Pęsik et al., "Stacja diagnostyczna lokomotyw spalinowych", *Technika* 7–8/2000, table 1: the generator's 3300 A and
  800 V. https://yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-article-BGPK-0055-2087/c/Pesik.pdf
- Walicki, Węclewski, *Przegląd Kolejowy Mechaniczny* 3/1975: 178 kN continuous force at 12.4 km/h, power per
  position, the steady speeds of 1000 t and 3040 t trains.
- Woodward, PGEV Governor Operation Manuals 36628 and 36703: the solenoid weights A/B/C/D, the times of the load
  regulator. https://www.woodward.com/products/publication-asset/36628
- PKP Cargo, instruction Cw-1, annexes 8 (FV4a) and 9 (the brake of each class): 0.43 MPa in the cylinders of the SM31.
- UIC leaflet 540, 5th ed. (2006); UIC 547: the filling and release times in G and P.
- DSU 6Dh Kolprem (modernised SM42, the same PGEV, LSt1/FV4a/FD1 and motors): the load regulator 8–10 s both ways,
  the FV4a reservoirs (1+3+7) l, the brake tests, the relay settings 272/180 A and 550 A.
  https://www.scribd.com/document/932572361/6Dh-Z072-01-17-Kolprem-DSU
- DSU SM42, JSW Logistics 2019: the engine runs up from 500 to 1000 rpm in 7 s (6–8 s), the relay settings.
- P. Kortas, dissertation, Gdańsk University of Technology 2015 (ST44): inertias of a traction motor rotor and of a
  wheelset, the idling fuel.
- TCDD, DE24000 manual: the control and expansion reservoirs of the LSt1.
- The Karwatzki formula for cast-iron brake blocks (PKP/UIC), already in `friction.cpp` as P10. The Röckl curve
  resistance. Chen–Flynn engine friction, Walther oil viscosity, ε-NTU for the heat exchangers (the Python model only).

### Other

- The sale notice of a 411D after a P4 overhaul (data in the DSU format): mass, pivot spacing 8750 mm.
  https://gospodarka.sos.pl/lokomotywa-spalinowa-typu-411d-sm31-3904239.html
- enkol.pl/411D: catalogue data.
- The game's present `pkp/sm31_v1/411d*.fiz`: buffers and couplers, the FV4a position table, lights. It is also the
  baseline of the comparison.

### The physics model

All the data and the acceptance numbers come from a physics model of the SM31 in Python, built from the sources above,
with a register of its assumptions (Z) and gaps. The tables `WWList`, `MotorParamTable` and `DEGenUI` of the `.fiz`
are generated from it (`model/maszyna_eksport.py`), and the references of the tests (`k3_transients.csv`, the steady
state per position, the force at 11 positions, the acceleration with 0 t and 1000 t) are its output. It is the
author's own, outside this repository.
