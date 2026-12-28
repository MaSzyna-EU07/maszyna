# Script screens

Screens drawn by scripts, alongside the Python screens (`pyscreen:`, `pydestinationsign:`): Lua scripts, run by
LuaJIT, and WebAssembly modules, run by the WAMR interpreter (`ref/wamr`). A script gets the same input a Python
screen gets (see "The input of a screen"), returns an RGBA image and, in the cab, may send commands.

A Lua script is text, kept with the vehicles and the `scripts/` folder like the Python screens, and changed with any
editor. A WebAssembly module is compiled from another language (Rust, C, Zig and the like).

Both run sandboxed: a script reaches only the functions of `eu07` below, and reads files only from its own folder and
below. A Lua script gets no `io`, `os`, `ffi`, `debug` or `require`, and no precompiled code is loaded.

Unlike a Python screen, which refreshes after a time (`python.updatetime`, `updatetime:`), a script screen refreshes
every so many rendered frames, set in `eu07.ini`. A call into a script may run at most 200 million instructions
(Lua runs without the JIT compiler so that the limit holds). A script that fails, or runs over, is switched off, and
the reason goes to the log.

## eu07.ini

| key                      | default | meaning                                                                        |
|--------------------------|---------|--------------------------------------------------------------------------------|
| `luascreens.enabled`     | 1       | 0: no Lua screens; the vehicles show what they did before                      |
| `wasm.enabled`           | 1       | 0: no WebAssembly screens; the vehicles show what they did before              |
| `screens.cabframes`      | 4       | a screen in the cab is refreshed every so many frames (1-1000)                 |
| `screens.externalframes` | 30      | a screen outside the cab (destination sign) is refreshed every so many frames  |
| `screens.gpupost`        | 1       | 0: `led_post` and `resize` of the Lua screens always run on the cpu; neither renderer runs them on the gpu at present, see "Lua scripts" |

`wasm.cabframes` and `wasm.externalframes`, the first names of the last two, are read as well.

A screen may ask for a longer interval of its own (`frames:` below); the longer of the two counts. Screens sharing
an interval are spread over its frames, so they don't all refresh on the same one. A screen in the cab is refreshed
only while the player sits in that cab, a screen outside only while its vehicle is drawn.

## .mmd

In the cab section, next to `pyscreen:`:

```
luascreen: { ekran.lua target: screen01 frames: 6 parameters: id=1&mode=full }
wasmscreen: { ekran.wasm target: screen02 }
```

| key           | meaning                                                                                           |
|---------------|---------------------------------------------------------------------------------------------------|
| (first token) | the script, relative to the vehicle folder when it has no path of its own                         |
| `target:`     | the submodel the screen is drawn on (its texture is replaced); `none` for a screen that only sends commands |
| `frames:`     | the screen's own refresh interval, used when longer than `screens.cabframes`                      |
| `parameters:` | extra `key=value` pairs, `&`-separated, added to the input                                        |

A touch on the screen's submodel comes in the input as the list of points `touches`, as for the Python screens.

In `internaldata:`, next to `pydestinationsign:`:

```
luadestinationsign: { scripts/led_111a20.lua parameters: kod_e=IC&kod_p=TLK&kod_o=R instance: name }
destinationsignbackground: make:scripts/led_111a20.lua?dummy=1
```

`luadestinationsign:` and `wasmdestinationsign:` take the keys of `pydestinationsign:` (`instance:`, `parameters:`,
`background:`) and `frames:`. The input is what a Python sign gets: the timetable (`$timetable`), `_id1` (the
train), `_id2` (the instance) and the parameters, read anew on every refresh, so the sign can follow the journey. The
vehicles of one train showing the same request share one screen and one texture. A static destination texture, when
there is one, still comes first.

A blank sign (`background:`, or the older `destinationsignbackground:`) named `make:<script>.lua?<parameters>` or
`make:<script>.wasm?<parameters>` is drawn once by that script, with the parameters as its input.

A vehicle may have `pydestinationsign:`, `luadestinationsign:` and `wasmdestinationsign:` side by side. The Lua sign is
used while the Lua screens are on, else the WebAssembly one while those are on, else the Python one; a release without
the script screens reads only the Python one. An unknown key in any of the blocks is skipped together with its value.

## The input of a screen

As of 26.12.2026, from `vehicle/cab/train.cpp` (`TTrain::GetTrainState()`), `vehicle/cab/etcsstate.cpp` and `world/mtable.cpp`
(`TTrainParameters::serialize()`). The same for a Python screen (`state['velocity']` in `_render`), a Lua one (`state.velocity`) and a
WebAssembly one (`get_float("velocity")`).

- A screen of a cab gets all the tables below. A destination sign gets only the timetable, `_id1`, `_id2` and its parameters.
- The types: **f** a number, **i** a whole number, **b** true or false, **t** text. Text comes in UTF-8.
- The parameters of the `.mmd` come as text, their names in small letters. One named as a variable of the game which is a number
  takes its place.
- The keys are there in every refresh, unless the table says otherwise. A key which isn't there stops a Python screen with a
  `KeyError`; it is `nil` in Lua, and 0 with `value_type` 0 in WebAssembly.
- "Occupied" is the vehicle the player sits in. "Controlled" is the one with the motors the cab drives, which in a multiple unit
  is another car. Pressures are in bar.

**The vehicle and the cab**

| key | type | meaning |
|---|---|---|
| `name` | t | the name of the vehicle in the scenery |
| `cab` | i | the cab taken: 1 front, −1 rear, 0 none |
| `cabactive` | i | the cab the train is driven from, the same way |
| `master` | b | the vehicle leads the train |
| `battery` | b | 24 V is there |
| `converter` | b | 110 V is there, from the converter of this vehicle or of another one |
| `converter_overload` | b | the overload relay of the converter of the controlled vehicle tripped |
| `linebreaker` | b | the line breaker of the controlled vehicle is closed |
| `main_init` | b | it is being made ready |
| `main_ready` | b | it is open and can be closed |
| `compress` | b | the main compressor of the controlled vehicle runs |
| `pant_compressor` | b | the compressor of the pantographs runs |
| `pantpress` | f | the pressure in the tank of the pantographs |
| `fuse` | b | the overcurrent relay of the motors tripped |
| `epfuse` | b | the fuse of the electro-pneumatic brake is on |
| `door_lock` | b | the lock of the doors is on |
| `door_step` | b | the steps are enabled |
| `door_permit_left`, `door_permit_right` | b | the doors of the side of the vehicle may be opened |
| `radio` | b | the radio is on |
| `radio_fuse` | b | its fuse is on |
| `radio_channel` | i | its channel |
| `radio_volume` | f | 0–1 |
| `universal0` … `universal29` | b | the switches `universal0:` … of the `.mmd`; `universal3` is the light of the instruments |

**The lights**

The sum of: 1 left headlight, 2 left red marker, 4 upper headlight, 16 right headlight, 32 right red marker, 64 rear-end signals, 128 left
and 256 right auxiliary light, 512 left, 1024 right and 2048 upper high beam.

| key | type | meaning |
|---|---|---|
| `lights_front`, `lights_rear` | i | lit at the front and the rear end of the vehicle |
| `lights_train_front`, `lights_train_rear` | i | at the ends of the train, the front being the one the cab faces |
| `off_from_dimmer` | b | the dimmer is in a position which puts the lights out |
| `lights_compartments` | b | the light of the compartments is on, or switched off by its own switch |

**Driving**

| key | type | meaning |
|---|---|---|
| `direction` | i | the reverser: 1 forward, 0 neutral, −1 back |
| `mainctrl_pos`, `mainctrl_pos_count` | i | the position of the master controller, and its last one |
| `main_ctrl_actual_pos` | i | the position the switch group reached (the row of `RList` in the `.fiz`) |
| `scndctrl_pos` | i | the position of the second controller |
| `scnd_ctrl_actual_pos` | i | the one reached (the row of `MotorParam`) |
| `dynamicbrake_pos` | f | the controller of the electrodynamic brake, 0–1, on a vehicle which has it apart from the air brake |
| `new_speed` | f | the speed set at the cruise control, not yet taken [km/h] |
| `speedctrl` | f | the speed it keeps [km/h], 0 when off |
| `speedctrlpower` | f | the share of the power it may take, 0–1 |
| `speedctrlactive`, `speedctrlstandby` | b | it works; it waits |
| `velocity` | f | the speed [km/h], never below 0 |
| `tractionforce` | f | the force of the motors [N], never below 0 |
| `slipping_wheels` | b | the wheels of the vehicle slip |
| `sanding` | b | it sands |
| `odometer` | f | the way run in this session [km] |
| `odometer_total` | f | the odometer kept between the sessions [km] |
| `distance_counter` | f | the counter of the length of the train [m], −1 when off |

**The brakes and the safety devices**

| key | type | meaning |
|---|---|---|
| `brakectrl_pos` | f | the position of the train brake |
| `localbrake_pos` | f | the position of the independent brake, 0–1 |
| `manual_brake` | b | the hand brake is on |
| `dir_brake` | b | the independent brake is applied, or the electrodynamic one of a vehicle with induction motors |
| `indir_brake` | b | the electrodynamic brake works through the distributor (only with the `LSt` and `EStED` ones) |
| `emergency_brake` | b | the emergency brake is pulled |
| `brake_delay_flag` | i | 1 G, 2 P, 4 R, 8 Mg, or their sum |
| `brake_op_mode_flag` | i | 1 PS, 2 PN, 4 EP, 8 MED |
| `pipelock` | b | the brake pipe is cut off |
| `ca`, `shp` | b | the lamp of the alerter or of SHP is to blink. It stays true all that time: the screen makes the blinking itself |

**The current**

| key | type | meaning |
|---|---|---|
| `traction_voltage` | f | the voltage at the pantographs [V] |
| `voltage` | f | the voltage of the motor circuit of the controlled vehicle [V]: not that of the wire |
| `im` | f | the current of a motor [A] |
| `power_drawn`, `power_returned` | f | the energy taken from the wire and given back [kWh] |
| `genset_fitted` | b | a dual-mode vehicle, with a genset. The keys below are 0 without it |
| `genset_running`, `genset_starting` | b | it runs; it is being started |
| `genset_rpm`, `genset_voltage`, `genset_power` | f | [rpm], [V], [kW] |
| `genset_fuel`, `genset_fuel_capacity` | f | [l]; a capacity of 0: the fuel isn't counted |
| `genset_fault` | i | 0 none, 1 out of fuel |
| `traction_mode` | i | 0 the catenary, 1 the genset |

**The motors, one number for each powered vehicle**

`<n>` is 1–8: the powered vehicles joined by the control coupling, counted from the end the cab faces. Those that aren't there read 0 or false. A
vehicle with both induction motors and a diesel engine takes two numbers in a row, the first for its motors, the second for its engine.

| key | type | meaning |
|---|---|---|
| `eimp_t_pd`, `eimp_t_pdt`, `eimp_t_pdb` | f | the force asked for, as a share −1 to 1; its driving and its braking part, 0–1 |
| `eimp_t_fd`, `eimp_t_fdt`, `eimp_t_fdb` | f | the same in [kN], of the controlled vehicle |
| `eimp_t_itothv` | f | the current all of them take from the wire [A] |
| `eimp_t_1`, `eimp_t_2`, `eimp_t_3` | f | always 0 |
| `eimp_c<n>_fr`, `_frt`, `_frb` | f | the force of the motors [kN], its driving and its braking part |
| `eimp_c<n>_pr`, `_prt`, `_prb` | f | the same as a share of the most it can give now |
| `eimp_c<n>_im`, `_vm` | f | the field current of the motors [A] and their voltage [V] |
| `eimp_c<n>_ihv`, `_uhv` | f | the current taken from the wire [A] and the voltage of the motor circuit [V] |
| `eimp_c<n>_ms` | b | the line breaker is closed |
| `eimp_c<n>_cv` | f | the voltage of the battery [V] |
| `eimp_c<n>_fuse`, `_batt`, `_conv`, `_heat` | b | the overcurrent relay tripped; the battery, the converter and the heating are on |
| `eimp_c<n>_invno` | i | the number of inverters. This key and the next ones are there only for the vehicles which exist, and count only those with induction motors |
| `eimp_c<n>_inv<k>_act`, `_error`, `_allow` | b | the inverter `<k>` works; is faulty; is switched on |
| `diesel_param_<n>_enrot` | f | the revolutions of the engine [rpm] |
| `diesel_param_<n>_nrot` | f | those of the wheels [1/s] |
| `diesel_param_<n>_fill_des`, `_fill_real` | f | the fuel dose of the position, and the one given, 0–1 |
| `diesel_param_<n>_clutch_des`, `_clutch_real` | f | the clutch of the position, and as it is |
| `diesel_param_<n>_water_temp`, `_engine_temp` | f | [°C] |
| `diesel_param_<n>_oil_press` | f | the pressure of the oil |
| `diesel_param_<n>_retarder_fill` | f | the filling of the retarder, 0–1 |

**The units and the compressors**

`<n>` is 1–8: a unit is a group of vehicles with a permanent coupling between them.

| key | type | meaning |
|---|---|---|
| `eimp_u<n>_pf`, `eimp_u<n>_pr` | b | a pantograph is raised at the front or the rear end of a vehicle of the unit |
| `eimp_u<n>_comp_a`, `eimp_u<n>_comp_w` | b | a compressor of it is enabled; runs |
| `compressors_no` | i | the number of compressors, the keys below being there for as many, from 1 |
| `compressors_<k>_allow`, `_work` | b | the compressor is enabled; runs |
| `compressors_<k>_car_no` | i | its car, **counted from 0**, while the other keys count the cars from 1 |

**The cars**

| key | type | meaning |
|---|---|---|
| `car_no` | i | the number of cars joined by the control coupling, at most 20 |
| `power_no` | i | how many `<n>` of the motors are taken |
| `unit_no` | i | the number of units |

`<n>` is 1–20, a car, counted from the end the cab faces. **Ask only up to `car_no`.** Past it the values are 0, false or empty, but for `doors_no_<n>`,
which means nothing there.

| key | type | meaning |
|---|---|---|
| `car_name<n>` | t | the name of the car in the scenery. No `_` before the number |
| `code_<n>` | t | the number of its unit and the last character of the name of its type: `1a` |
| `doors_<n>`, `doors_l_<n>`, `doors_r_<n>` | b | doors are open on any side, on the left, on the right |
| `doorstep_l_<n>`, `doorstep_r_<n>` | b | the steps are out |
| `doors_no_<n>` | i | the number of its doors in the model |
| `slip_<n>` | b | its wheels slip |
| `eimp_pn<n>_bc`, `_bp`, `_sp`, `_cp`, `_rp` | f | the pressure of the brake cylinder, the brake pipe, the main reservoir pipe, the control and the auxiliary reservoir |
| `eimp_pn<n>_spring` | f | the pressure of the spring brake |
| `eimp_pn<n>_mass` | f | the mass of the car with its load [t] |
| `brakes_<n>_spring_active`, `_spring_shutoff` | b | the spring brake is applied; is cut off |

**What the driver goes by**

As the assistant or the AI driver works it out from the signals and the signs. Speeds are in km/h, −1 is no limit.

| key | type | meaning |
|---|---|---|
| `velocity_desired` | f | the speed to run at now |
| `velroad` | f | the limit of the line |
| `vellimitlast` | f | the last speed restriction |
| `velsignallast`, `velsignalnext` | f | the speed given by the last signal and by the next one |
| `velnext` | f | the next speed, to be reached after `actualproximitydist` |
| `actualproximitydist` | f | the way to it [m] |
| `train_atpassengerstop` | b | the train stands at its stop |
| `train_length` | f | the length of the train [m] |

**The timetable**

| key | type | meaning |
|---|---|---|
| `trainnumber` | t | the number of the train, `none` without a timetable |
| `traincategory`, `trainname` | t | its category and its name |
| `train_brakingmassratio` | f | the braked weight percentage |
| `train_enginetype`, `train_engineload` | t, f | the type of the engine and the load of the train [t] |
| `train_stationfrom`, `train_stationto` | t | the first and the last station |
| `train_stationcount` | i | the number of stations. The keys below are there for 1 to it, and not at all when it is 0 |
| `train_stationindex` | i | the station ahead |
| `train_stationstart` | i | the one a list of the timetable starts from |
| `train_station<n>_name` | t | its name, without Polish letters and with `_` for a space |
| `train_station<n>_fclt` | t | what is at the station, by the timetable |
| `train_station<n>_lctn` | f | its kilometre |
| `train_station<n>_vmax` | f | the speed on the way to it [km/h] |
| `train_station<n>_ah`, `_am` | i, f | the hour and the minute of the arrival, −1 where the train doesn't stop |
| `train_station<n>_dh`, `_dm` | i, f | the same of the departure |
| `train_station<n>_tracks` | i | the number of tracks of the line |

**The world**

| key | type | meaning |
|---|---|---|
| `scenario` | t | the file of the scenery |
| `hours`, `minutes`, `seconds` | i | the time in the simulation |
| `air_temperature` | f | [°C] |
| `light_level` | f | the light outside: 0 in the dark, more the brighter it is, and less under rain clouds |
| `touches` | list of `x`, `y` | where the screen was touched since the last refresh |

**The ETCS**

`etcs` (b) tells whether the vehicle has it. **The other keys are there only when it does.** Distances are in metres from the head of the train, speeds in km/h. A
level is `0`, `ntc` (SHP), `1`, `2` or `?` for none.

| key | type | meaning |
|---|---|---|
| `etcs_powered` | b | it is switched on |
| `etcs_levels` | t | the levels of the vehicle, with commas: `0,1,2,ntc` |
| `etcs_mode` | t | `NP`, `SB`, `SR`, `FS`, `OS`, `SH`, `TR`, `PT`, `SN`, `UN`, `IS`, `SF`, `NL`, `LS` |
| `etcs_level`, `etcs_level_stored` | t | the level in force, and the one kept from before |
| `etcs_announced_level`, `etcs_announced_distance` | t, f | the level announced and the way to its border, −1 for none |
| `etcs_start` | i | the start of a mission: 0 not begun, 1 the driver, 2 the level, 3 the RBC, 4 the number of the train, 5 the data of the train, 6 waits for Start, 7 it runs |
| `etcs_ack` | i | what to acknowledge: 0 nothing, 1 UN, 2 SN, 3 SR, 4 OS, 5 the change of the level, 6 the trip, 7 the test of the brake is due, 8 SH, 9 LS, 10 a text, 11 the train rolled back |
| `etcs_ack_level` | t | the level of a change to acknowledge |
| `etcs_status` | i | 0 normal, 1 indication, 2 overspeed, 3 warning, 4 intervention |
| `etcs_monitoring` | i | 0 the ceiling speed, 1 braking to a target, 2 the release speed |
| `etcs_target_monitoring` | b | 1 or 2 of the above |
| `etcs_v_permitted`, `etcs_v_warning`, `etcs_v_sbi`, `etcs_v_ebi` | f | the permitted speed, and those of the warning, the service and the emergency brake |
| `etcs_v_target`, `etcs_d_target` | f | the target speed and the way to it, −1 for none |
| `etcs_v_release` | f | the release speed |
| `etcs_d_indication`, `etcs_tti` | f | the way [m] and the time [s] to the indication, below 0 for none |
| `etcs_planning` | b | the planning area is shown |
| `etcs_brake` | i | 0 none, 1 the service, 2 the emergency brake |
| `etcs_override` | b | the override is on |
| `etcs_radio`, `etcs_rbc` | i | 0 no session, 1 being set up, 2 open, 3 failed; the number of the RBC |
| `etcs_driver_id`, `etcs_trn` | i | the numbers of the driver and of the train |
| `etcs_td_length`, `etcs_td_brake_percentage`, `etcs_td_max_speed` | f | the data of the train |
| `etcs_td_regime` | i | 0 G, 1 P |
| `etcs_td_category` | i | 0 PASS 1, 1 PASS 2, 2 PASS 3, 3 FP, 4 FG |
| `etcs_td_valid` | b | the data was confirmed |
| `etcs_brake_test` | i | 0 none, 1 due, 2 runs, 3 passed, 4 one valve of two, 5 failed, 6 broken off |
| `etcs_info_sound` | i | grows by one with each event the information sound belongs to |
| `etcs_speeds` | t | the speeds ahead: `<m>:<km/h>;…` |
| `etcs_gradients` | t | the gradients ahead: `<m>:<per mille>;…`, uphill above 0 |
| `etcs_messages` | t | `<id>:<code>:<class>;…`, the class 0 auxiliary, 1 important, 2 to be acknowledged. A text of the track has the code `text:<its text>` |
| `etcs_conditions` | t | `<kind>:<m>:<length>:<value>:<phase>;…`, the numbers of `EtcsTrackConditionKind` and `EtcsConditionPhase` in `physics/etcs/`, from 0 |
| `etcs_conditions_auto` | b | the vehicle acts on them by itself |
| `etcs_shp_active` | b | SHP works |
| `etcs_sr_speed`, `etcs_sr_distance` | f | the speed of the mode SR and what is left of its distance, below 0 for none |
| `etcs_lx` | b | a level crossing ahead isn't protected |

## The image

`width * height` pixels of 4 bytes, R G B A, in sRGB, row by row from the top, as an image is drawn (PIL's
`tobytes()` of what a Python screen's `_render` returns). The game turns it bottom row first for the texture, as the
Python screens' `abstractscreenrenderer` does with `FLIP_TOP_BOTTOM`. Up to 4096 pixels on either side.

## Lua scripts

A script returns a table with `render(state)`, and optionally `init()`, called once after loading. Each screen has its
own Lua state, so what a script keeps in its variables stays between the refreshes of its screen.

```lua
local screen = {}

function screen.render(state)
	local image = eu07.image(256, 128, { 32, 32, 32 })
	image:fill_rect(0, 0, math.floor(state.velocity * 256 / 160), 128, { 0, 192, 0 })
	return image -- or nil: nothing changed, the previous image stays
end

return screen
```

`state` is a table of the input: numbers, booleans and strings (UTF-8), and `touches`, a list of `{ x, y }`. A
colour is a table `{ r, g, b }`, each 0-255. Coordinates are in pixels, `(0, 0)` the top left corner.

| function                                   | meaning                                                                       |
|--------------------------------------------|-------------------------------------------------------------------------------|
| `eu07.image(width, height [, color])`      | a new image, black or in the colour, up to 4096 on either side                 |
| `eu07.font(path)`                          | a font of the Python LED screens: `path .. ".png"` and `path .. ".txt"`, as `led_util.load_font()` reads them |
| `eu07.sprite(path)`                        | a sprite: `path .. ".png"`, as `led_util.load_spr()` reads it                  |
| `eu07.include(path)`                       | runs another script and returns what it returns (`local util = eu07.include("led_util.lua")`) |
| `eu07.read_file(path)`                     | the contents of a file, or `nil`                                               |
| `eu07.time()`                              | seconds of a steady clock shared by all screens, for animations (scrolling) that keep their pace whatever the refresh interval |
| `eu07.command(name, param1, param2)`       | sends a command (the names of `simulation::commandMap`) to the vehicle of the cab; ignored outside the cab |
| `eu07.log(...)`, `print(...)`              | writes a line to the log                                                       |

Paths are relative to the script's folder and lead no higher. A character a font lacks is drawn with the font's first
glyph (`led_util` picks a random one).

| method                                                     | meaning                                                         |
|------------------------------------------------------------|-----------------------------------------------------------------|
| `image:width()`, `image:height()`                          | the size                                                        |
| `image:fill(color)`                                        | fills the image                                                 |
| `image:set(x, y, color)`, `image:get(x, y)`                | a pixel; `get` returns `r, g, b`                                |
| `image:fill_rect(x, y, width, height, color)`              | a rectangle, clipped                                            |
| `image:draw_text(font, x, y, text, color [, spacing])`     | text from `x` rightwards, `spacing` columns between the characters (1); returns the `x` after it (`led_util.draw_str`) |
| `image:draw_text_right(...)`, `image:draw_text_centered(...)` | the same, ending at `x` or centred on it (`draw_strl`, `draw_strc`) |
| `image:draw_sprite(sprite, x, y, color)`                   | the lit pixels of the sprite (`draw_spr`)                       |
| `image:draw_image(image, x, y)`                            | another image, clipped                                          |
| `image:led_post([bloom])`                                  | `led_util.render_post()`: a new image, each pixel a 2x2 diode with a darker grid, glowing (`bloom`, on by default), in a 1 pixel black frame. see below for when it runs |
| `image:resize(width, height)`                              | a new image, scaled as Pillow's `resize(..., Image.LANCZOS)`, with the same pixels. see below for when it runs |
| `image:copy()`                                             | a new image, the same                                           |
| `font:height()`, `font:text_width(text [, spacing])`       | the height, the width of a text (`get_str_len`)                 |
| `sprite:width()`, `sprite:height()`                        | the size                                                        |

The drawing, `led_post` and `resize` run natively in the game, so a script only says what goes where.

`led_post` and `resize` only note what is to be done; the image's size is known right away. They run when the image is
used:

- on the image `render` returns, on the gpu, into the screen's texture. Only the screens that ask for them pay for
  them, and the texture gets the small image as drawn rather than the large one. The gpu gives the pixels of the cpu,
  give or take one step of brightness here and there, from rounding in single precision.
- on the cpu, as soon as the script reads the image (`get`), draws on it, or draws it on another image.
- on the cpu, in the screens' worker, when the renderer can't do it on the gpu or `screens.gpupost` is 0. At present that is
  every screen: neither the OpenGL 4.6 nor the Vulkan renderer has the step. A gpu step that fails is logged once, and the
  cpu takes over.

### Limits of a call

For a Lua and a WebAssembly screen alike: at most 64 commands in a refresh, with names of at most 64 characters, and at most
32 lines to the log in a call, of 1024 bytes each. What is over them is dropped, and the log says so (a line too long is
cut). A script, and a file it reads, has at most 16 MB.

### Limits of a Lua script

Besides the 200 million instructions of a call, a Lua screen is held to what runs in C, where the count doesn't reach:

- memory: a screen holds at most 128 MB: its Lua heap and the pixels of its images, fonts and sprites (4 bytes a pixel
  of an image, 1 of a font or a sprite). An object that would take the screen over is refused (`memory limit
  exceeded`), and a screen found holding more stops with that error. Garbage doesn't count: the check collects it
  first, every thousand instructions and before the calls below. Between the checks the screen's heap goes through a
  counter of the game's, in front of LuaJIT's own allocator, which refuses a block that would take the screen over
  twice the limit as it is asked for (`not enough memory`, an error the script may catch). So what one instruction
  makes is held as well: a loop doubling a string (`for i = 1, 11 do s = s .. s end` on a 1 MB `s`) stops at the
  concatenation that would go over 256 MB, not at LuaJIT's own heap limit of about 2 GB;
- `string.rep` makes no string over 1 MB; `string.format`, `table.concat` and `string.gsub` (with a string or a table to
  replace with) refuse a result that may be over the memory of a screen, counted from the lengths of what they are
  given;
- the pattern functions (`string.find`, `match`, `gmatch`, `gsub`) backtrack, and some patterns take hours on a long
  subject (`("a"):rep(1e6):find(".-b")`). A call is refused (`the pattern may take too long`) when the steps it may
  take at worst are over 100 million, about a tenth of a second at worst: the length of the subject (plus one), times the
  length of the pattern, times the subject again for each repetition (`*`, `+`, `-`, `%b`, a back reference `%1`) but
  one followed by what always matches (nothing, as in a repetition that ends the pattern, or `(.-)%s*$`), times 2 for
  each `?`, and taken once rather than from every position for a pattern anchored with `^` (not in `gmatch`). A
  repetition of a character or a `%` class right before the final `$` (`%s*$`) counts the longest run of it in the
  subject rather than the whole subject. A plain search (`find` with `plain`, or a pattern of no special characters) is
  the subject times the pattern. So a pattern ending in its only repetition (`"[^\n]+"`, `"%d+"`) works on any subject,
  one more repetition (`"(%w+)=(%w+)"`) on some 3 000 to 5 000 bytes, and each further one divides that a lot. The
  usual trim, `s:match("^%s*(.-)%s*$")`, costs the line times its longest run of spaces: a line of words, even a
  megabyte long, is fine, but a long run of spaces inside it is refused, since the trim really takes the square of that.
  A trim that stays linear on any string:

  ```lua
  local function trim(s)
      local first = s:find("%S")
      if not first then return "" end
      return s:sub(first, #s - s:reverse():find("%S") + 1)
  end
  ```
- `xpcall` is made of `pcall`: the handler gets the error once it has left the function, and a coroutine may yield
  inside either. There is no `newproxy`, so no finalizer (`__gc`) of the script's own: LuaJIT runs those without the
  instruction count;
- the game reads `render` and `init` of the script's table in protected mode, so a metatable of the script's
  (`__index`) may provide them; one that fails or runs over switches the screen off.

## WebAssembly modules

A module exports:

| export                        | meaning                                                                                  |
|-------------------------------|------------------------------------------------------------------------------------------|
| `memory`                      | the linear memory                                                                        |
| `screen_init() -> i32`        | optional; called once after loading. anything but 0 disables the screen                  |
| `screen_render() -> i32`      | called on every refresh. returns the address of the image, or 0 to keep the previous one |
| `screen_width() -> i32`       | the width of the image, asked after every `screen_render` that returned an image         |
| `screen_height() -> i32`      | the height of the image                                                                  |

Imports, module `eu07` (keys and texts are a pointer and a length in bytes, in the module's memory):

| import                                                          | meaning                                                         |
|-----------------------------------------------------------------|-----------------------------------------------------------------|
| `value_type(key, key_len) -> i32`                               | 0 no such value, 1 float, 2 int, 3 bool, 4 string, 5 list of points |
| `get_float(key, key_len) -> f64`                                | the value as a number (int and bool too); 0 when there is none  |
| `get_int(key, key_len) -> i32`                                  | the value as an integer (a float is truncated)                   |
| `get_bool(key, key_len) -> i32`                                 | 1 or 0                                                           |
| `get_string(key, key_len, buffer, capacity) -> i32`             | copies the text, in UTF-8; returns its whole length, -1 when there is none |
| `get_vec2_count(key, key_len) -> i32`                           | the number of points in a list (`touches`)                       |
| `get_vec2(key, key_len, index, out) -> i32`                     | writes the point as two f32 at `out`; returns 1, or 0 when there is none |
| `command(name, name_len, param1, param2)`                       | sends a command (the names of `simulation::commandMap`) to the vehicle of the cab; ignored outside the cab |
| `log(text, text_len)`                                           | writes a line to the log                                         |
| `time() -> f64`                                                 | seconds of a steady clock shared by all screens                  |
| `led_post(source, width, height, target, bloom) -> i32`         | `led_util.render_post()`, run natively: `target` takes `(2 width + 2) x (2 height + 2)`; `bloom` not 0 for the glow. returns 1, or 0 for sizes over 4096 |
| `resize_lanczos(source, width, height, target, target_width, target_height) -> i32` | Pillow's `resize(..., Image.LANCZOS)`, run natively, giving the same pixels. returns 1, or 0 for sizes over 4096 |
| `file_read(path, path_len, buffer, capacity) -> i32`            | reads a file from the module's folder or below; returns the file's whole size, -1 when there is none or the path leads outside |

`led_post` and `resize_lanczos` take RGBA images in the module's memory and write alpha 255; the source and the
target may overlap. They are what makes LED boards fast enough: in the interpreter the same filters take some 30
times longer.

The module gets 64 KiB of stack and no heap from the host: it manages its own memory, of at most 128 MB, as a Lua script. A module
which starts with more isn't loaded; `memory.grow` over it returns -1. `led_post`, `resize_lanczos` and `file_read` don't count as
instructions, but have a limit of their own in one call: about 1000 led boards of 200 x 150 with the glow, or 20 000 small files. The call
which goes over it ends, and the screen is switched off.

### Building a module

With clang (any version with the `wasm32` target), no C library:

```c
// ekran.c
#include <stdint.h>

#define IMPORT(name) __attribute__((import_module("eu07"), import_name(name)))
IMPORT("get_float") double get_float(const char *key, int key_len);
IMPORT("command") void command(const char *name, int name_len, int param1, int param2);

#define WIDTH 256
#define HEIGHT 128
static uint32_t pixels[WIDTH * HEIGHT];

__attribute__((export_name("screen_width"))) int screen_width(void) { return WIDTH; }
__attribute__((export_name("screen_height"))) int screen_height(void) { return HEIGHT; }

__attribute__((export_name("screen_render"))) int screen_render(void) {
	double const velocity = get_float("velocity", 8);
	int const filled = (int)(velocity * WIDTH / 160.0);
	for (int y = 0; y < HEIGHT; ++y)
		for (int x = 0; x < WIDTH; ++x)
			pixels[y * WIDTH + x] = x < filled ? 0xFF00C000u : 0xFF202020u; // A B G R, little-endian
	return (int)(uintptr_t)pixels;
}
```

```
clang --target=wasm32 -O2 -nostdlib -Wl,--no-entry -o ekran.wasm ekran.c
```

Any language that compiles to WebAssembly works the same way (Rust `wasm32-unknown-unknown`, Zig, AssemblyScript),
as long as the module imports nothing but the `eu07` functions above.

## Scenery scripts

A scenery runs a Lua script with `lua <file>` in its `.scn`, while the scenery loads. The script registers events
and works with memcells, tracks and vehicles through the table `eu07.events` (see "The functions of `eu07.events`"). It shares the sandbox of the Lua screens:

- the file is a path relative to the scenery folder (`scenery/`), and stays inside it: no `..`, no drive, no leading
  `/`. `/` and `\` both separate folders, on Linux too. It is text, of at most 16 MB; precompiled code is not loaded;
- the script gets the base library, `table`, `string`, `math` and `bit`, and of `os` only the clock: `os.time`,
  `os.clock`, `os.difftime` and `os.date` (with the C89 conversions only, `%Y`, `%d`, `%H` and so on). It gets no
  `io`, the rest of `os`, `ffi`, `debug`, `jit`, `package`, `require`, `dofile`, `load`, `loadfile` or `loadstring`;
- a script that fails stops there, the error goes to the log with the file name and line, and the scenery goes on
  loading. An event handler that fails is logged with the name of the event, and the simulation goes on;
- the events, tracks, isolated circuits, memcells and vehicles the functions give (`event_find`, `track_find`,
  `memcell_find`, the event and the vehicle an event handler gets...) are handles of their kind: equal for the same
  object, usable as keys of a table, and taken only where that kind goes. Another kind, or any other value, is an
  error (`bad argument #1 to 'memcell_update' (eu07.memcell expected, got userdata)`); `nil`, which the find
  functions give for a missing object, is taken as no object, as before. An event run without a vehicle gives its
  handler `nil` for the vehicle.

`eu07.events.dynobj_settimetable(vehicle, text[, speed[, shift]])` gives the driver of a vehicle a timetable read from
`text`, in the format of the timetable files, as the command `Timetable` sent with `dynobj_putvalues` gives one from a
file next to the scenery; `speed` and `shift` are the two values of that command, the shift of the times in minutes, at most
a day either way. Unlike with the command, an AI driver keeps the direction they drive in, or takes the one of the cab they sit
in when they have none yet, so a standing train isn't turned round. It returns `true`, or `nil` and the reason: no vehicle, a
vehicle without a driver, a speed or a shift out of range, or a text which can't be read or has no station; the driver then
keeps the timetable they had. A snapshot keeps the text and the shift of such a timetable, so it comes back without a file.

`eu07.events.dynobj_getnextisolated(vehicle, end)` gives the name of the first isolated circuit past the end `0` (front) or `1`
(rear) of a vehicle which the track under the axle at that end isn't in, going along the tracks as the switches are set, e.g. to
tell which way a vehicle standing within one circuit faces. It gives `nil` at the end of the tracks, on a loop, or past 1000
pieces of track without another circuit.

`eu07.events.dynobj_getcabs(vehicle)` tells the driver's cabs of a vehicle, as its `.mmd` defines them
(`cab1definition:`, `cab2definition:`): whether it has one at its front end and at its rear end, and the end of the cab its
driver sits in, `0` front or `1` rear, or `nil` for a vehicle without a driver and for a driver in the middle cab. These are the
cabs modelled for the player, not the directions the vehicle can be driven in: a single-desk locomotive may define its one cab
only, and the AI still drives it both ways.

A script reads the consist of a vehicle with `eu07.events.dynobj_getcoupler(vehicle, end)`: for the end `0` (front) or `1`
(rear) it gives the vehicle coupled to that end, the end of that vehicle facing it, and what the coupling joins, as the bits
of the couplings of the scenery (`1` coupler, `2` brake pipe, `4` control, `8` high voltage, `16` gangway, `32` main
reservoir pipe, `64` heating, `128` permanent, `256` 24 V, `512` 110 V, `1024` 3x400 V), or `nil` when nothing is coupled
to it: vehicles which only touch aren't coupled, nor are those whose coupling broke. Going from coupler to coupler gives the
vehicles of the consist in their order.
`dynobj_getlength(vehicle)` gives the length of the vehicle in metres, over the buffers with the adapters of its
couplers, and `dynobj_getenginetype(vehicle)` the kind of its drive by the word of the `.fiz` (`ElectricSeriesMotor`,
`DieselEngine`... and `None` for a vehicle without one; `DieselElectric` also for the older word `DumbDE`). The kind of drive
alone doesn't tell whether the vehicle needs the overhead line: one fed from a battery or a cable has an electric motor too.
`dynobj_getvelocity(vehicle)` gives the speed of the vehicle in km/h, never below zero whichever way it goes, e.g. to tell a
train standing at a station from one still braking there.

`eu07.events.isolated_getlength(name)` gives the length of the isolated circuit of that name in metres: the sum of the lengths of
the pieces of track in it, e.g. to tell whether a train fits on a station track. It gives `nil` when no track is in that circuit.

`eu07.events.model_settexture_n(name, index, texture)` puts a texture on the model of that name in the scenery, in place of its
replaceable skin of that index (`1` to `4`), as an event of type `texture` does, but with a texture the script works out when it runs,
e.g. for a departure board. The texture is given as in the scenery, a `make:` one too. A missing model goes to the error log.

### The functions of `eu07.events`

Those described above are not repeated. "Handle" is what a `_find` function gives, or what a handler gets. A function given `nil`
for a handle does nothing and returns nothing, but for `memcell_read`, which gives the table of a missing one.

| function | meaning |
|---|---|
| `event_create(name, delay, randomdelay, handler)` | a new event: `delay` seconds after it is called, and up to `randomdelay` more, it calls `handler(event, vehicle)`. Returns its handle |
| `event_find(name)`, `event_exists(name)` | the handle; whether there is such an event |
| `event_getname(event)` | its name |
| `event_dispatch(event, vehicle, delay)`, `event_dispatch_n(name, vehicle, delay)` | calls the event for the vehicle (`nil` for none), after `delay` seconds and its own delay |
| `track_find(name)`, `track_isoccupied(track)`, `track_isoccupied_n(name)` | a track, and whether a vehicle stands on it |
| `isolated_find(name)`, `isolated_isoccupied(isolated)`, `isolated_isoccupied_n(name)` | the same for an isolated circuit |
| `memcell_find(name)` | the handle of a memcell |
| `memcell_read(memcell)`, `memcell_read_n(name)` | a table `{ str, num1, num2 }`; for a missing one the numbers are 0 and there is no `str` |
| `memcell_update(memcell, values)`, `memcell_update_n(name, values)` | writes such a table. All three are written: a field left out is an empty text or 0 |
| `dynobj_getname(vehicle)` | the name of the vehicle |
| `train_getname(vehicle)` | the name of the train its driver runs, nothing without a driver |
| `dynobj_putvalues(vehicle, values)` | sends such a table as a command to the driver, or to the vehicle without one |
| `spawn_trainset(text)` | places the trainsets of the text, written as in a scenery (`trainset ... endtrainset`), at the next step |
| `random(a, b)` | a number between the two, from the generator of the simulation |
| `writelog(text)`, `writeerrorlog(text)` | a line to the log, or to the log of errors |

A name which isn't there goes to the log of errors, but for `event_exists`. The functions with `_n` take the name in place of the handle.

### Files of a scenery script

Instead of `io`, a scenery script reads and writes files through `eu07`, as the Lua screens read theirs:

| function                         | meaning                                                                                  |
|----------------------------------|------------------------------------------------------------------------------------------|
| `eu07.read_file(path)`           | the contents of a file of the scenery folder (`scenery/`), or `nil`: a regular file of at most 16 MB, the path as for `lua <file>` |
| `eu07.write_file(path, text)`    | writes `text` (any bytes) to a file of the scenery's data folder, replacing what was there, and makes the folders of `path`; returns `true`, or `nil` and the reason |
| `eu07.read_data_file(path)`      | the contents of a file of the scenery's data folder, or `nil`: what `write_file` wrote there |

The data folder is the scenery's own, in the player's folder of the game: `%APPDATA%\MaSzyna\scenery_data\<scenery>\`
on Windows, `~/.config/MaSzyna/scenery_data/<scenery>/` on Linux (`~/Library/Application Support/MaSzyna/...` on a
Mac), `<scenery>` being the `.scn` file without `.scn` (`td.scn`: `scenery_data/td/`). The game writes nowhere else
for a script, and never into its own folder; the log says where the folder is when the scenery loads its first
script. What is written there stays for the next run of the scenery, and the player may delete it.

A path to write to is relative, with `/` or `\` between the folders, at most 8 folders deep and 200 bytes long, and
each name in it portable: no `..`, no `.`, no empty name, no drive, no `:` `<` `>` `"` `|` `?` `*` or control
characters, no `.` or space at the end, and none of the names Windows keeps for its devices (`con`, `nul`, `com1`,
`lpt1`... with or without an extension). A file is at most 1 MB (1048576 bytes), and the data folder of a scenery holds at most 256
files and 16 MB together; a write over these limits is refused, and leaves the file as it was.

```lua
local saved = eu07.read_data_file("state.txt")
local runs = tonumber(saved or "0") + 1
local ok, reason = eu07.write_file("state.txt", tostring(runs))
if not ok then eu07.events.writelog("state not saved: " .. reason) end
```

A script written for the earlier full libraries stops at the first call to one of them (`attempt to index global
'io' (a nil value)` in the log). For a scenery you trust, `eu07.ini` can give the scripts all of LuaJIT's libraries
again:

| key                 | default | meaning                                                                                  |
|---------------------|---------|------------------------------------------------------------------------------------------|
| `lua.fulllibraries` | no      | yes: the scenery scripts get all of LuaJIT's libraries (`io`, `os`, `ffi`, `require`...), and with them the files and programs of the computer. The Lua screens stay sandboxed |

Only `eu07.ini` turns it on: a `config` block of a scenery doesn't (the log says the key was ignored). Nor does it set
the other keys that would take a scenery out of its sandbox or reach the computer: `execonexit`, `extcam.cmd`,
`extcam.rec`, `screenshotsdir`, `snapshotsdir`, `network.server`, `network.client`, `zmq.address`, `motiontelemetry`, `uart`,
`feedbackmode`, `feedbackport`, `remotetimetable.port`, `odometer.expiry`, `fmradio.stations`, `sceneryfile`, `multiplelogs`,
`test.noassets`, `test.roadtraffic`, nor does it switch on `python.enabled`, `luascreens.enabled` or `wasm.enabled` when
`eu07.ini` has them off. A scenery may still switch those three off, or `lua.fulllibraries` off, as it always could.
