# Vehicle definitions: the .fiz file

As of 26.12.2026. The sections and the keys the simulator reads from a `.fiz`, with their units and defaults, and what it does with
wrong data. Taken from the parser (`physics/components/fizparser.cpp` and `physics/components/fizsections.cpp`), not from older
descriptions of the format. The looks, the cab and the sounds of a vehicle are in its `.mmd`: `docs/vehicle-mmd.md`.

## How the file is read

`physics/components/fizparser.cpp`: `LoadFIZ()`, `LoadFIZ_Parse()`; `utilities/utilities.h`: `extract_value()`

The file is `<type>.fiz` in the folder of the vehicle. Without it the log says `E8 - FIZ FILE NOT EXIST.`

- **A section is one line.** The line starts with the name of the section, dot or colon included (`Param.`, `Brake:`), and all the
  keys of the section are on that line. A key moved to the next line is lost.
- Names of sections and of keys are case sensitive. Spaces at the start of a line are dropped.
- A line starting with `//` is skipped, and so is **any line with a `#` in it**. A `//` later in a line starts no comment.
- A key is `Key=value` with a space before it (a tab does not count). The value ends at the next space, so it can't contain one.
  Spaces after the equals sign are allowed.
- A key given twice in one line: the first one counts.
- An unknown key is skipped without a message. A line starting with no known name is a row of the table being read, or is skipped
  without a message when no table is open.
- The sections are read in the order of the file, each one at once. A few depend on earlier ones, see "Order of the sections".
- A section given twice is read twice: the second one changes what it gives. Some keys missing in it go back to their defaults.

| Kind of value | How it is read |
| --- | --- |
| number | With a dot. `1,5` is read as 1. A word is read as 0 |
| yes/no | `yes` in any case is yes, everything else is no |
| word | Compared with the words of the table, case sensitive unless stated otherwise. An unknown word takes the default without a message |
| list | Items joined with `\|` or `,` as stated, without spaces |

The defaults in the tables are what the vehicle has without the key.

### Values out of range

| What | Result |
| --- | --- |
| Keys marked `>0`, `≥0` or `0..1` in the tables (`physics/components/fizvalues.h`) | The value is not taken: `<key>=<value> ignored: it has to be over 0, <value> kept` |
| Sizes and positions of tables: `MCPN`, `Size` and `Default` of `RList:`, `LightsList:` and `CompressorList:` | Cut to the table: `Bad data: ... is outside of its table, ... used instead` in the error log |
| `SCPN` over 10 with `ElectricSeriesMotor`, `DieselEngine` or `DieselElectric` | Cut to 10: `SCPN=... exceeds motor parameter table size` |
| `MCPN` over 32 with `DieselElectric`, `DieselEngine` or `EIMCtrlType=3` | Cut to 32: `MCPN=... exceeds the table of the positions` |
| Rows of tables | A short row or one out of the table is left out: `Read <table>: arguments missing in line <n>` |

`SCPN` and the 32 positions of `MCPN` are checked in `physics/components/setup.cpp`: `LimitControllerPositions()`. The line
`CERROR: 0, SUCCES: 1` at the end is always the same: it does not say that the data are right.

### Order of the sections

| Section | Has to come after | Why |
| --- | --- | --- |
| all | `Param.` | `Type=ezt` changes defaults of `Cntrl.` and `Engine:`, `Vmax` those of `Blending:` and `Security:`, `PWR` switches `Power:` |
| `Brake:` | `Engine:` | The default of `ReleaserPowerPosLock` is `yes` for diesels |
| `BuffCoupl.` | `Engine:` | With `CType=Bare` the strength is made from `M` and `Ftmax` |
| `SpeedControl:` | `Cntrl.`, `Engine:` | The speed control of old files without `SpeedCtrl` |
| `MotorParamTable:` | `Engine:` | The columns depend on `EngineType` |

## Sections

| Section | Contents |
| --- | --- |
| `Param.` | Mass, speed, power, kind |
| `Load:` | What the vehicle carries |
| `Dimensions:`, `Wheels:`, `Polach:` | Body, wheels, adhesion |
| `Brake:`, `SpringBrake:`, `Blending:`, `DCEMUED:` | Brakes |
| `BuffCoupl.`, `BuffCoupl1.`, `BuffCoupl2.` | Couplers and buffers |
| `Doors:` | Doors, steps, mirrors |
| `Cntrl.` | Controllers, handles, how the devices start; opens the table of the brake pressures |
| `Light:`, `Clima:`, `Power:` | Sources of power |
| `Headlights:`, `LightsList:`, `DimmerList:` | Outer lights |
| `Security:` | Vigilance device, cab signal, train protection |
| `SpeedControl:` | Speed control |
| `Engine:` | The drive, by `EngineType` |
| `Circuit:`, `RList:`, `MotorParamTable:`, `MotorParamTable0:` | Electric traction circuit |
| `DList:`, `DMList:`, `V2NList:`, `HTCList:` | Diesel with a mechanical or hydraulic drive |
| `WWList:`, `DEGenUI:`, `DEMotor:`, `DieselFullLoad:`, `Cooling:` and others | Diesel-electric |
| `PmaxList:`, `ffList:`, `ffBrakeList:` | Induction motor drive |
| `UCList:` | Universal controller |
| `Switches:`, `CompressorList:`, `WiperList:`, `TurboPos:`, `AI:` | The rest |

## Param.

`LoadFIZ_Param()`

| Key | Default | Meaning |
| --- | --- | --- |
| `M` | 0 | Mass of the empty vehicle [kg] |
| `Mred` | 0 | Reduced mass of the turning parts [kg]. Worked out from the wheels when `Wheels:` has no `AIM` over 0 |
| `Vmax` | 0 | Greatest speed [km/h] |
| `PWR` | 0 | Power [kW]. With 0 the source of `EnginePower` in `Power:` is dropped |
| `SandCap` | 0 | Sand [kg] |
| `HeatingP` | 0 | Power of the train heating [kW] |
| `LightP` | 0 | Read, without an effect |
| `Category` | none | `train`, `road`, `unimog`, `ship`. Another word: `Unknown vehicle category: "..."` in the error log |
| `Type` | generic | Handling of its own: `pseudodiesel`, `ezt`, `dmu`, `sn61`, `et22`, `et40`, `et41`, `et42`, `ep05`, `181`, `182`, in any case. Anything else is generic, without a message |

The word for planes in the code is `airplane,` with a comma, so `Category=airplane` is reported as unknown. No vehicle uses it.
`181` and `182` are one kind. `ezt` also sets `IminLo` to 1 and `IminHi` to 2.

## Load:

`LoadFIZ_Load()`. Without `LoadAccepted` the whole section is skipped.

| Key | Default | Meaning |
| --- | --- | --- |
| `LoadAccepted` | | Names of the loads, joined with `,` |
| `LoadMinOffset` | 0 | Shift of the model of the empty load, one number for each name, joined with `,`. The last one counts for the rest of the names |
| `MaxLoad` | 0 | Greatest load, in the units of `LoadQ` |
| `LoadQ` | | Unit. `tonns` in any case: tonnes. Anything else: pieces, each of the mass the list of the load weights gives, 1000 kg without one there |
| `OverLoadFactor` | 0 | How much more may be loaded, a share of `MaxLoad` |
| `LoadSpeed`, `UnLoadSpeed` | 0 | Units loaded and unloaded in a second |

## Dimensions:

`LoadFIZ_Dimensions()`

| Key | Default | Meaning |
| --- | --- | --- |
| `L`, `H`, `W` | 0 | Length over buffers, height, width [m] |
| `CoGH` | worked out | Centre of gravity of the empty vehicle over the rail [m] |
| `Cx` | 0.3 | Coefficient of the air drag, taken with `W` times `H` |
| `Floor` | `H` with `H` up to 2 m, else 0 | Height of the floor for the loads [m] |

## Wheels:

`LoadFIZ_Wheels()`

| Key | Default | Meaning |
| --- | --- | --- |
| `D` | 1 | Diameter of the driving wheels [m] |
| `Dl`, `Dt` | `D` | Diameter of the front and the rear carrying wheels [m] |
| `Tw` | 1.435 | Gauge [m] |
| `AIM` | worked out | Moment of inertia of the wheelsets [kg m²]. Without one over 0 it is `472/4·D⁴` for each axle, and `Mred` becomes `472·D²` for each axle, also when `Param.` gives it |
| `Axle` | | Arrangement of the axles. Capital letters are powered axles (`A` 1, `B` 2, `C` 3), digits unpowered ones, other characters don't count: `Bo'Bo'` has 4 powered axles, `2'2'` has 4 unpowered ones |
| `BearingType` | sliding | `Roll`: roller bearings |
| `AdhesionModel` | whole vehicle | `Polach`: the adhesion of each wheelset, with the section `Polach:` |
| `Ad`, `Bd` | 0 | Distance of the axles in a bogie and of the bogie pivots [m] |
| `Rmin` | 0 | Tightest curve [m], 0 for none given |

An `o` in `Axle` with `ElectricSeriesMotor` makes the simulator compare `Bn` times `Mn` of the second row of `RList:` with the
number of powered axles (`physics/components/setup.cpp`).

## Polach:

`LoadFIZ_Polach()`, `physics/components/wheelsetadhesion.h`. Used with `AdhesionModel=Polach` of `Wheels:`.

| Key | Default | Meaning |
| --- | --- | --- |
| `DryMu0`, `WetMu0` | 0.55 | Friction with no slip, dry and wet rail. Give the wet ones: the defaults of both are the same |
| `DryKA`, `WetKA` | 1 | Reduction of the stress gradient in the area of adhesion |
| `DryKS`, `WetKS` | 0.4 | The same in the area of slip |
| `DryA`, `WetA` | 0.4 | Friction at an infinite slip to `Mu0` |
| `DryB`, `WetB` | 0.6 | How fast the friction falls with the slip [s/m] |
| `SandMu0Add` | 0.1 | Added to `Mu0` by sand |
| `CouplerHeight` | 1.06 | Coupler over the rail [m] |
| `PivotHeight` | 0: radius of the wheels | Bogie pivots over the rail [m] |
| `PivotBase` | 0: `Bd` | Distance of the pivots [m] |
| `BogieBase` | 0: `Ad` | Distance of the outer wheelsets of a bogie [m] |
| `SpeedMuA` `≥0`, `SpeedMuB` `≥0`, `SpeedMuC` `>0` | 0, 0, 1 | Fall of the friction with the speed: `A + B / (C + V)`, V in km/h, taken relative to its value standing |

## Brake:

`LoadFIZ_Brake()`, `readBrakeCylinders()`, `BrakeValveDecode()`

### Distributor valve and shoes

| Key | Default | Meaning |
| --- | --- | --- |
| `BrakeValve` | other | `W`, `W_Lu_L`, `W_Lu_XR`, `W_Lu_VI`, `K`, `Kg`, `Kp`, `Kss`, `Kkg`, `Kkp`, `Kks`, `Hikp1`, `Hikss`, `Hikg1`, `KE`, `SW`, `EStED`, `NESt3`, `ESt3`, `LSt`, `ESt4`, `ESt3AL2`, `EP1`, `EP2`, `M483`, `CV1_L_TR`, `CV1`, `CV1_R`. Another name with `ESt` in it is taken as `ESt3` |
| `Size` | 0 | Size of the distributor valve, used by the `ESt3` family (`NESt3`, `ESt3`, `ESt3AL2`, `ESt4`) |
| `NBpA` | 0 | Blocks on an axle: 0, 1, 2 or 4 |
| `BM` | 0 | Material: `P10-Bg`, `P10-Bgu`, `FR513`, `FR510`, `Cosid`, `P10yBg`, `P10yBgu`, `Disk1`, `Disk1+Mg`, `Disk2`. Read only with cylinders |
| `MBF` | 0 | Greatest force of the hand brake (`ManualBrake=yes` or `LocalBrake=ManualBrake`) and of the hydraulic local brake [kN] |
| `TBF` | 0 | Force of the magnetic track brake [kN] |

### Cylinders

Read only with `MaxBP` and `BCN` over 0.

| Key | Default | Meaning |
| --- | --- | --- |
| `MaxBP` | 0 | Greatest pressure, loaded [bar] |
| `BCN` | 0 | Number of cylinders |
| `MaxLBP` | `MaxBP` | Greatest pressure of the local brake [bar] |
| `TareMaxBP`, `MedMaxBP` | 0 | Greatest pressure empty and half loaded [bar] |
| `MaxASBP` | 0 | Pressure of the anti-slip brake [bar] |
| `BCR`, `BCD` | 0 | Radius and stroke of a cylinder [m] |
| `BCS`, `BSA` | 0 | Force of the return springs and of the slack adjuster [kN] |
| `BRE` | 1 | Efficiency of the rigging |
| `BCM`, `BCMlo`, `BCMHi` | 0 | Ratio of the rigging: the one at the start, and those the settings for the empty and for the loaded vehicle put in its place when over 0 |
| `BVV` | worked out | Volume of the auxiliary reservoir |
| `RM` | 1 | Ratio of the rapid brake |
| `RV` | 55 | Speed the rapid brake switches at [km/h] |
| `RapidOnSpeed`, `RapidOffSpeed` | 0: 55, 0: the same | The two speeds of the rapid step of an `LSt` [km/h]. `EStED` uses `RV` |

`BCMlo` or `TareMaxBP` over 0 gives the vehicle the settings of the brake by the load.

### Pipe, reservoir, compressor

| Key | Default | Meaning |
| --- | --- | --- |
| `HiPP` | about 5 | Highest working pressure of the brake pipe [bar]. The default differs by up to 0.01 bar between vehicles |
| `LoPP` | 3.5, or `HiPP` when lower | Lowest one [bar] |
| `Vv` | 0 | Volume of the main reservoir. 0: no main reservoir |
| `MinCP`, `MaxCP` | 0 | The compressor starts under and stops over [bar] |
| `MinCP_B`, `MaxCP_B` | as above | The same with the rear cab active. Given over 0, `MinCP` and `MaxCP` are those of the front cab |
| `CompressorTankValve` | no | The pressure over the top is let out of the tank of the compressor at once |
| `CompressorSpeed` | 0 | Output of the compressor |
| `CompressorPower` | converter, switched by hand | `Main` (with a diesel the same as `Engine`), `Converter`, `Engine`, `Coupler1` and `Coupler2` (converter of the next unit in front, behind) |
| `CompressorStartDelay` | 0 | From getting its power to the start [s] |
| `AirLeakRate` | 1 | Multiplier of the usual leaks |
| `MinEVP`, `MaxEVP` | 0 | Safety valve of the main reservoir: closes under, opens over [bar] |
| `EVArea` | 0 | Its area |
| `LPOn`, `LPOff` | -1 | Pressures of the lock of the brake pipe [bar] |
| `HandlePipeUnlockPos` | -3 | Position of the driver's valve which unlocks the pipe |
| `FirstPipeFillByButton` | no | The first filling of the pipe since the low voltage came on takes the button (`UBB` with 2) held until `LPOff`, `HandlePipeUnlockPos` alone doesn't unlock it. Ignored, with a line in the log, without that button or an `LPOff` over 0 and under `HiPP` |
| `EmergencyCutsOffHandle` | no | An emergency application cuts the driver's valve off |
| `ReleaserPowerPosLock` | `yes` for diesels, else `no` | The releaser works only with the controller at a position without power |
| `UBB1`, `UBB2`, `UBB3` | 0 | What the universal brake buttons do, a sum: 1 releaser, 2 unlocks the pipe, 4 high pressure stroke, 8 controlled overcharge, 16 anti-slip braking (`physics/brakes.h`) |

## SpringBrake:

`LoadFIZ_SpringBrake()`, `physics/components/pneumatics.cpp`: `UpdateSpringBrake()`. The section by itself fits the vehicle with
the brake.

| Key | Default | Meaning |
| --- | --- | --- |
| `Volume` | 1 | Volume of the cylinder |
| `MBF` | 0 | Force of the spring for each bar the pressure is under `MinFP` [kN/bar] |
| `MaxSP` | 0 | Pressure of the brake let off [bar] |
| `ResetP` | 0 | Pressure which arms the cylinder [bar] |
| `MinFP` | 0.1 | Least pressure with no force [bar]. With no air the force is `MBF` times `MinFP` |
| `PressOff`, `PressOn` | -1, -2 | The brake counts as off over the first and as on under the second one [bar] |
| `ValveOnArea` | 0 | Valve which **fills** the cylinder, so lets the brake off |
| `ValveOffArea` | 0 | Valve which **empties** it, so puts the brake on |
| `ValvePNBArea` | 0 | Over 0: joined with the cylinders of the air brake. The number itself has no effect |
| `MTC` | 127 | Couplings the command needs to pass on, see "Kinds of coupling" |

## Blending:

`LoadFIZ_Blending()`, `physics/components/braking.h`. The electro-pneumatic brake with the electrodynamic one
(`BrakeOpModes=PNEPMED`).

| Key | Default | Meaning |
| --- | --- | --- |
| `MED_Vmax`, `MED_Vref` | `Vmax` | Greatest speed the momentary force is worked out for, and the speed for the available force [km/h] |
| `MED_Vmin` | 0 | Lowest speed [km/h] |
| `MED_amax` | 9.81 | Greatest deceleration of service braking [m/s²] |
| `MED_EPVC` | no | Corrects the EP brake while the ED one is unavailable |
| `MED_EPVC_Time` | 7 | How long that correction lasts once the ED brake is gone [s]. 0: only while the ED brake works, negative: without an end |
| `MED_Ncor` | no | Read, without an effect |
| `MED_MinBrakeReqED` | 0 | Under this demand only the EP brake works |
| `MED_FrEDFactor` | 1 | Factor of the force of the ED brake |
| `MED_FirstDelayED`, `MED_ScndDelayED` | 0 | Delay of the ED brake: coming in, and growing afterwards [s] |
| `MED_DelayEachBraking` | No | `MED_FirstDelayED` before every braking. Without it the first braking after loading has no delay, nor has one the unit has only coasted before |

## DCEMUED:

`LoadFIZ_DCEMUED()`. The electrodynamic brake of a unit with series motors.

| Key | Default | Meaning |
| --- | --- | --- |
| `CouplerCheck` | 0 | Ends the ED brake of the unit is checked on, a sum: 1 front, 2 rear |
| `EP_max_Vel` | 0 | Trailers: greatest speed of the EP brake with the ED brake on [km/h] |
| `EP_min_Im` | 0 | Motor cars: current from which the EP brake is off [A] |
| `EP_delay` | 0 | Read, without an effect |

## BuffCoupl., BuffCoupl1., BuffCoupl2.

`LoadFIZ_BuffCoupl()`. `BuffCoupl.` gives both ends, `BuffCoupl1.` the front and `BuffCoupl2.` the rear one.

| Key | Default | Meaning |
| --- | --- | --- |
| `CType` | no coupler | `Automatic`, `Screw`, `Chain`, `Bare`, `Articulated` |
| `kC`, `kB` | | Stiffness of the coupler and of the buffers [kN/m] |
| `DmaxC`, `DmaxB` | 0.1 | Their travel [m] |
| `FmaxC`, `FmaxB` | | Force the coupler breaks at, greatest force of the buffers [kN] |
| `beta` | 0 | Damping |
| `AllowedFlag` | 3 | Kinds of coupling the end can make, a sum. **A negative number** adds the permanent coupling |
| `AutomaticFlag` | 1 | Kinds made at once when the vehicles touch |
| `PowerCoupling` | 128 | Kind of coupling which passes the power |
| `PowerFlag` | 768 | Kinds of power passed |
| `ControlType` | | Name of the control system: only ends with the same one work together |

With `Bare` the numbers are worked out from `M` and `Ftmax`, and with `Articulated` they are fixed (850 kN pulled, 320 kN
pressed), so the numbers of the file don't count.

### Kinds of coupling

`physics/vehicletypes.h`: `Coupling`. The numbers add up, here, in `MTC`, in `InvCtrCplFlag` and in the trainsets of the sceneries.

| Number | Coupling | Number | Coupling |
| --- | --- | --- | --- |
| 1 | coupler | 64 | train heating, high voltage |
| 2 | brake pipe | 128 | permanent, not parted by usual shunting |
| 4 | control cable | 256 | 24 V |
| 8 | high voltage | 512 | 110 V |
| 16 | gangway | 1024 | 3x400 V |
| 32 | main reservoir pipe | | |

### Optional keys of the physical model

`coupler_physics_parameters()`, `collision_definition()`

| Key | Default | Meaning |
| --- | --- | --- |
| `Slack` | screw 0, automatic 0.005, chain 0.05 | Play [m]. Negative: a screw coupling tightened, up to `DmaxB` |
| `ProgB`, `ProgC` | 0.5, 0.3 | Progression of the buffers and of the draw gear, 0 to 0.9 |
| `UnloadB`, `UnloadC` | `beta` between 0 and 1, else 0.5 | Force of the unloading to that of the loading, 0.05 to 1 |
| `FyieldC` | 0.8 of `FmaxC` | Force the link stretches for good past [kN] |
| `DbreakC` | 0.02 | Elongation it breaks at [m] |
| `kL` | `FmaxC` / 0.003 | Stiffness past the travel of the springs [kN/m] |
| `FcrushB` | 2.5 of the greater of `FmaxB`, `FmaxC` | Force the buffers crush under [kN] |
| `RestitutionSolid` | 0.2 | Restitution of a hit on springs gone solid, 0.05 to 0.95 |
| `FcrushPeak`, `FcrushPlateau`, `FcrushMax` | by the kind of vehicle | Force the end starts to crush at, keeps crushing at, and the greatest one [kN] |
| `CrushOnset`, `CrushDensify`, `CrushLimit` | by the kind | Crush the peak drops at, it packs down past, and can't go past [m] |
| `CrushHardening` | by the kind | Growth of the force past `CrushDensify` [1/m] |
| `CrashZone`, `AntiClimber` | by the kind | yes/no: built to EN 15227; anticlimbers alone |
| `BufferHeight` | by the kind | Of the empty vehicle over the rail [m] |
| `BufferCategory` | | `A`, `B`, `C`, `L`, `P` of EN 15551 in place of `kB` and `DmaxB` |

Those from `FcrushPeak` on work with `physics.collisions new` in `eu07.ini`. A negative number there counts as not given.

## Doors:

`LoadFIZ_Doors()`, `physics/components/devices.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `OpenCtrl`, `CloseCtrl` | `Passenger` | Who opens and closes: `Passenger`, `AutomaticCtrl`, `DriverCtrl`, `Conductor`, `Mixed` (by hand and remotely) |
| `DoorStayOpen` | -1: off | Time to the automatic closing [s] |
| `DoorAutoCloseVel` | -1: off | Speed of the automatic closing [km/h] |
| `DoorAutoCloseRemote` | no | The automatic closing also for doors opened remotely |
| `DoorNeedPermit` | no | The doors open only with a permit |
| `DoorPermitList` | | Presets of the permit switch, numbers joined with `\|` |
| `DoorPermitListDefault` | 1 | The preset at the start, counted from 1 |
| `DoorOpenWithPermit` | -1: off | The doors open after the permit button is held this long [s] |
| `DoorsPermitLightBlinking` | 0 | Permit lamps: 0 steady, 1 steady with the doors open, 2 the same without counting the steps, 3 always blinking |
| `DoorClosureSignal` | no | The door closure lamp shows the doors of the whole consist |
| `OpenSpeed`, `CloseSpeed` | 1 | Speed of the doors, in the units of the shift for a second |
| `DoorOpenDelay`, `DoorCloseDelay` | 0 | [s] |
| `DoorOpenMethod` | `Rotate` | `Shift`, `Rotate`, `Fold`, `Plug` |
| `DoorMaxShiftL`, `DoorMaxShiftR` | 0 | Shift [m] or angle [deg]. One value for both sides: with both keys given `DoorMaxShiftR` counts |
| `DoorMaxShiftPlug` | 0 | Move outwards of plug doors [m] |
| `DoorFoldHold` | 0 | Folding doors: stop half way on closing [s] |
| `DoorClosureWarning`, `DoorClosureWarningAuto` | no | A departure signal; it sounds by itself while the closing button is held |
| `DoorBlocked` | no | The doors have a lock |
| `DoorLockSpeed` | 10 | Speed the lock works from [km/h] |
| `DoorVoltage` | 24 for `DriverCtrl`, `Conductor`, `Mixed` of `OpenCtrl`, else 0 | [V], 0: no power needed |
| `PlatformSpeed` | 0.5 | Speed of the step |
| `PlatformMaxShift` | 0 | Its move, 0: no step |
| `PlatformOpenMethod` | rotates | `Shift`: slides |
| `MirrorMaxShift` | 90 | Angle of the mirrors [deg] |
| `MirrorVelClose` | 5 | They fold over this speed [km/h] |

## Cntrl.

`LoadFIZ_CntrlBrakes()`, `LoadFIZ_CntrlTrainBrake()`, `LoadFIZ_CntrlControllers()`, `LoadFIZ_CntrlStarts()`. The lines after it,
up to an empty line or another section, are the table of the brake pressures.

### Brakes

| Key | Default | Meaning |
| --- | --- | --- |
| `BrakeSystem` | individual | `Pneumatic`, `ElectroPneumatic`. Without either the keys down to `ASB` are skipped |
| `BCPN` | 0 | Positions of the driver's valve |
| `BDelay1` to `BDelay4` | | Read, without an effect |
| `BrakeDelays` | none | Settings: `G`, `P`, `R`, `GP`, `PR`, `GPR`, `PR+Mg`, `GPR+Mg` |
| `BrakeOpModes` | none | `PN`, `PNEP`, `PNEPMED` |
| `BrakeHandle` | none | `FV4a`, `test`, `D2`, `MHZ_EN57`, `MHZ_K5P`, `MHZ_K8P`, `MHZ_6P`, `M394`, `Knorr`, `Westinghouse`, `FVel6`, `FVE408`, `St113` |
| `LocBrakeHandle` | none | `FD1`, `Knorr`, `Westinghouse` |
| `LocBrakeFillSpeed` | 3.5 with `Type=ezt`, else 1 | Only with `LocBrakeHandle=FD1`, which the EP brake of a unit with induction motors goes through: how fast it fills the cylinders, a multiplier |
| `LocBrakeReleaseSpeed` | as the filling | How fast it releases them, a multiplier |
| `HAO`, `HMO` | no | The overcharge comes in by itself; by a button |
| `HGDP1`, `HGDP2` | 0 | Two numbers whose meaning depends on the driver's valve |
| `OMP`, `OPD` | 1, 0.002 | Greatest rise of the pressure by the overcharge [bar], how fast it goes |
| `MaxBPMass` | none | Mass at which the pressure in the cylinders is `MaxBP` [t]: a brake weighing the load |
| `ASB` | none | `yes`, and with `BCPN` over 0 `manual` or `automatic`, in any case |
| `LocalBrake` | none | `ManualBrake`, `PneumaticBrake`, `HydraulicBrake` |
| `ManualBrake` | no | A hand brake |
| `DynamicBrake` | none | `Passive`, `Switch`, `Reversal`, `Automatic` |
| `DBAM` | 2 | Ammeters the ED brake shows on |
| `SplitEDPneumaticBrake` | no | A lever of its own for the ED brake |
| `DBPN` | 10 | Its positions, 10 for a number under 1 |
| `LocalBrakeTraxx` | no | Local brake as in the Traxx |
| `SBD`, `SBDReleaseDelay` | 0 | Deceleration of the holding brake [m/s²], and how long the power has to be demanded before it lets go [s]. With that delay the motors stay off until then, unless `HoldingRelease` has the brake wait for them |

A vehicle starts with the brake set to `P`; to `G` when `BrakeDelays` has it and no `R`, to `R` when it has `R` and no `G`.

### Controllers

| Key | Default | Meaning |
| --- | --- | --- |
| `MCPN`, `SCPN` | 0 | Positions of the main and of the second controller |
| `SCIM` | 0 | 1: the shunting goes with the main controller, by the last column of `RList:` |
| `DirChangeMaxPos` | 0 | Highest position the reverser moves at |
| `AutoRelay` | no | `Yes`: automatic start, `Optional`: with a switch, in any case |
| `FieldShuntSwitch` | no | The switch of `AutoRelay=Optional` of a diesel-electric is the one of the field shunting |
| `CoupledCtrl` | no | The second controller is the end of the main one |
| `Camshaft` | no | Camshaft controller |
| `ScndS` | no | Field shunting in series |
| `ScndCtrlResistiveLock` | no | No shunting at zero and on resistive positions |
| `FSCircuit` | no | `Yes`: straight to the series connection |
| `BackwardsBranchesAllowed` | 1 | Branches of the motors allowed running backwards |
| `IniCDelay`, `SCDelay` | 0 | Delay of the first and of the next positions [s] |
| `SCDDelay` | `SCDelay` | The same going down [s] |
| `EIMCtrlType` | 0 | Kind of the controller of a computer-driven vehicle, cut to 0..3. 3: by `UCList:` |
| `EIMCtrlAddZeros` | no | Additional zeros of driving and of braking |
| `EIMCtrlEmergency` | no | The local brake at its end makes an emergency application |
| `EIMCtrlMainEmergency` | no | With type 2: an emergency position under 0. It needs `MCPN` of 5 at least, else `Bad fiz: EIMCtrlMainEmergency needs MCPN=5` |

### Desk

| Key | Default | Meaning |
| --- | --- | --- |
| `MaxTachoSpeed` | 0 | End of the scale of the speedometer [km/h] |
| `HornType`, `Horn3Type` | `Pneumatic`, as `HornType` | `Pneumatic`, `Electric` |
| `AutomaticCabActivation` | yes | The control follows the crew to the other cab |
| `InactiveCabFlag` | 0 | What leaving the cab does, a sum: 1 emergency brake, 2 mirrors folded, 4 pantographs up, 8 red lights, 16 door permit, 32 spring brake on, 64 spring brake off, 128 reverser neutral |
| `ReleaseParkingBySpringBrake`, `ReleaseParkingBySpringBrakeWhenDoorIsOpen` | no | The spring brake replaces the parking of the air brake; also with open doors |
| `SpringBrakeCutsOffDrive` | yes | No power with the spring brake on |
| `SpringBrakeDriveEmergencyVel` | -1: off | Speed from which it makes an emergency application [km/h] |
| `HideDirStatusWhenMoving`, `HideDirStatusSpeed` | no, 1 | The lamps of the direction go out over this speed [km/h] |
| `DCMB`, `DCDPP` | no, 1 | The distance counter starts by a double press, within this time [s] |
| `IBTB` | no | One button for the battery |
| `SBBBH`, `BBHT` | no, 1 | The battery button has to be held, this long [s] |

### How the devices start

The words are `Disabled`, `Manual`, `Automatic`, `Mixed` (by hand, else by itself), `Battery`, `Converter` and `Direction` (with
that device or with the reverser).

| Key | Default |
| --- | --- |
| `MainStart`, `BatteryStart`, `ConverterStart`, `CompressorStart`, `PantCompressorStart`, `PantValveStart`, `FuelStart`, `OilStart`, `WaterStart`, `GensetStart`, `MotorBlowersStart` | `Manual` |
| `PantEPValveStart`, `CompartmentLightsStart` | `Automatic` |
| `GroundRelayStart` | `Automatic` with `Type=ezt`, else `Manual` |
| `ConverterOverloadRelayStart` | `Converter` with `Type=ezt`, else `Manual` |

| Key | Default | Meaning |
| --- | --- | --- |
| `MainInitTime` | 0 | From the power to the line breaker ready to close [s] |
| `PantRequiresMain` | no | The pantographs need the line breaker |
| `EmergencyBrakeMainOff` | 0: off | Pressure of the brake pipe which opens the line breaker under power [bar] |
| `ConverterStartDelay` | 0 | [s] |
| `ConverterOverloadWhenMainIsOff` | `yes` with `Type=ezt`, else `no` | The overload relay trips with the line breaker open |
| `PantAutoValve` | `yes` with `Type=ezt`, else `no` | Automatic valve of the pantograph compressor |
| `PantEPValveSpring`, `PantValveSpring` | yes | The valve goes back by a spring |
| `PantValveSolenoid` | yes | The valve is driven electrically |
| `LineContactorsInterlock` | none | `Converter`, `MotorBlowers`: what the line contactors need |
| `LouvresOpenPressure` | 5 | Pressure the louvres of the fans open at [bar] |

### Table of the brake pressures

`readBPT()`. Five words in a row; a row without them is reported as `Read BPT: arguments missing`.

| Column | Meaning |
| --- | --- |
| 1 | Position of the driver's valve, negative ones allowed |
| 2 | Pressure in the pipe [bar] |
| 3 | Pressure in the cylinders [bar] |
| 4 | Flow |
| 5 | `Pneumatic`, `ElectroPneumatic`, anything else is individual |

## Light:, Clima:, Power:

`LoadFIZ_Light()`, `LoadFIZ_Clima()`, `LoadFIZ_Power()`, `LoadFIZ_PowerParamsDecode()`

| Section | Key of the source | Prefix of its keys |
| --- | --- | --- |
| `Light:` | `Light` | `L` |
| | `AlterLight` | `AlterL` |
| `Clima:` | `Heating` | `H` |
| | `AlterHeating` | `AlterH` |
| `Power:` | `EnginePower` | none |
| | `SystemPower` | none |

The source is `Transducer`, `Generator`, `Accumulator` (or `Accu`), `CurrentCollector`, `PowerCable`, `Heater`, `Internal` or
`Main`. `EnginePower` and `SystemPower` share the keys: both have no prefix.

| Source | Keys, after the prefix |
| --- | --- |
| all but `Heater` and `Internal` | `MaxVoltage` [V], `MaxCurrent` [A], `IntR` [ohm] (0.001, without an effect) |
| `Internal`, none | `PowerType`: `BioPower`, `MechPower`, `ElectricPower`, `SteamPower` |
| `Transducer` | `TransducerInputV` [V], without an effect |
| `Generator` | `GeneratorEngine` (only `Main`, the engine of the vehicle, turns it), `GeneratorMinVoltage`, `GeneratorMaxVoltage` [V], `GeneratorMinRPM`, `GeneratorMaxRPM` [rpm] |
| `Accumulator` | `Cap` [Ah], without an effect, `RS` (source it is charged from) |
| `PowerCable` | `PowerTrans` as `PowerType`, `SteamPress` [bar], without an effect |
| `CurrentCollector` | The keys below, **always without a prefix** |

| Key of `CurrentCollector` | Default | Meaning |
| --- | --- | --- |
| `CollectorsNo` | 0 | Number of pantographs |
| `PhysicalLayout` | 3 | Which ones there are: 1 front, 2 rear, 3 both. Given, it sets `CollectorsNo` to 1 or 2 |
| `PantType` | other | `AKP_4E`, names starting with `DSA`, `EC160`, `EC200`, `WBL85` |
| `MinH`, `MaxH` | 0 | Folded and raised [m], for pantographs of the model animated by a clip. Without `MaxH` over `MinH` the clip is not used |
| `CSW` | 0 | Working width of the strip [m] |
| `MaxVoltage` | 0 | Greatest voltage of the line [V] |
| `MinV` | 0.5 of `MaxVoltage` | The line breaker opens under it [V] |
| `InsetV` | 0.6 of `MaxVoltage` | Read, without an effect |
| `OverVoltProt` | no | Overvoltage relay |
| `MinPress` | 3.5 | Pressure the switch of the pantographs trips under [bar] |
| `MaxPress` | 5 | Pressure after the reducer [bar] |
| `FakePower` | no | Power without a line |

`Light:` also has `LMaxVoltage`, the voltage of the battery [V]: 0 leaves the vehicle without a battery. `Volt` there and `Volt`
of `Engine:` set the same number, so the later one counts. Without a source in `Clima:` a vehicle with
`EnginePower=CurrentCollector` heats from its main circuit, and another one with `HeatingP` over 0 from the cable
(`physics/components/setup.cpp`).

### Genset of a dual-mode vehicle

`LoadFIZ_Genset()`, in `Power:`. Works with `ElectricInductionMotor` and `CurrentCollector` only, else `GensetPower ignored: ...`.

| Key | Default | Meaning |
| --- | --- | --- |
| `GensetPower` | 0 | Power [kW], 0: no genset |
| `GensetVoltage` | 0.65 of `MaxVoltage`, or 3000 | [V] |
| `GensetIdleRPM`, `GensetMaxRPM` | 600, 1800 | [rpm] |
| `GensetStartTime`, `GensetSpinUpTime` | 8, 3 | [s] |
| `GensetPmaxRatio` | 1 | Share of the power for the traction, 0 to 1 |
| `GensetNomFuelConsRate` | 250 | [g/kWh] |
| `GensetFuelCapacity` | 0 | Tank [l], 0: never runs dry |

## Headlights:

`LoadFIZ_Headlights()`

| Key | Default | Meaning |
| --- | --- | --- |
| `LampRed`, `LampGreen`, `LampBlue` | 255 | Colour, 0 to 255 |
| `DimmedMultiplier`, `NormalMultiplier` | 0.6, 1 | Brightness dimmed and usual |
| `HighbeamDimmedMultiplier`, `HighBeamMultiplier` | 2.5, 2.8 | The same of the high beam. Mind the small `b` in the first one |

## Security:

`physics/components/securitysystem.cpp`: `TSecuritySystem::load()`; `LoadFIZ_ControlSection()`

| Key | Default | Meaning |
| --- | --- | --- |
| `AwareSystem` | none | Words found anywhere in the value: `Active` (vigilance), `Passive` (vigilance, held pressed), `CabSignal` (SHP), `Sifa`, `SeparateAcknowledge` (own button of the cab signal) |
| `AwareDelay` | 30 | Time between the calls [s] |
| `AwareMinSpeed` | 0.1 of `Vmax` | It works from this speed [km/h] |
| `SoundSignalDelay` | 5 | From the lamp to the buzzer [s] |
| `EmergencyBrakeDelay` | 5 | From the buzzer to the brake [s] |
| `MaxHoldTime` | 1.5 | Longest press of the button [s] |
| `RadioStop` | no | |
| `MagnetLocation` | half of the length less 0.5 | Place of the magnet, from the end of the active cab [m]. Kept within the length |
| `CabDependent` | no | Changing the cab sets the cab signal off, as switching the battery on does |
| `AwareOffInShuntMode` | no | The shunt mode switches the vigilance off |
| `StandAwareDelay`, `StandMaxSpeed` | 0 | Resetting itself in neutral under that speed [s, km/h]. The first without the second one is reported in the log |
| `EmergencyBrakeWarningSignal` | 0 | Horns of the emergency brake, a sum: 1 low, 2 high, 4 the third one |
| `AtpSystems` | none | `ETCSL1`, `ETCSL2` in the value, in any case |
| `EtcsTractionCutOff` | 1 | From the command of the brake to the traction gone [s] |
| `EtcsTrainInterface` | no | The ETCS works on the train by its interface |

## SpeedControl:

`LoadFIZ_SpeedControl()`, `physics/vehicle.h`: `speed_control`

| Key | Default | Meaning |
| --- | --- | --- |
| `SpeedCtrl` | no | Fitted. Also without the key with `ElectricInductionMotor` and `SCPN` over 0 |
| `SpeedCtrlDelay` | 2 | Delay of a chosen speed [s] |
| `SpeedCtrlType` | | `Time`: set by time |
| `SpeedCtrlATOF` | 0 | It switches off, a sum: 1 with the main controller moved, 2 with braking |
| `SpeedButtons` | 30 to 120 by 10 | Speeds of the buttons, up to ten, joined with `\|` [km/h] |
| `OverrideManual` | yes | While it works any demand of the driver counts as the full one, and switching it off sets the demand to zero |
| `BrakeIntervention` | no | It brakes with the air brake as well |
| `BrakeIntMaxVel` | 30 | With `DieselEngine` only under this speed, over it the retarder brakes alone [km/h] |
| `InitPwr`, `MaxPwrVel` | 1, -1 | Greatest share of the power under that speed [km/h] |
| `StartVel` | -1 | Under it no power by itself [km/h] |
| `VelStep`, `PwrStep` | 5, 0.1 | Steps of the speed [km/h] and of the power |
| `MinPwr`, `MaxPwr` | 0, 1 | Range of the power |
| `MinVel`, `MaxVel` | 0, 120 | Range of the speed [km/h] |
| `Offset` | -0.5 | Added to the set speed [km/h] |
| `kPpos`, `kPneg`, `kIpos`, `kIneg` | 0.5, 0.5, 0, 0 | Regulator: proportional and integral, driving and braking |
| `PowerUpSpeed`, `PowerDownSpeed` | 1000 | How fast the demand may change [1/s] |

## Engine:

`LoadFIZ_Engine()`. `EngineType` is `ElectricSeriesMotor`, `ElectricInductionMotor`, `DieselEngine`, `DieselElectric` (or
`DumbDE`), `WheelsDriven`, `Dumb`, `SteamEngine` or `Main`. Without a known word the vehicle has no drive.

### All drives

| Key | Default | Meaning |
| --- | --- | --- |
| `Trans` | | Gear, teeth of the motor and of the wheel: `18:79`. **The colon and both numbers are required**: without them the gear is 1:1, and the error log says `Wrong transmition definition` |
| `TransEff` | 1 | Efficiency of the gear, read with `Trans` |
| `JointEngineStart` | yes | The switch of the line breaker works on the whole consist |
| `MotorBlowersSpeed`, `MotorBlowersSustainTime`, `MotorBlowersStartVelocity` | 0, 0, -1 | Fans of the motors: speed, run after the stop [s], speed of the vehicle they start at [km/h] |
| `PressureSwitch` | `no` with `Type=ezt`, else `yes` | The brake takes the power away |
| `PressureSwitchBrakeCylinder` | yes | It watches the cylinders as well |
| `PressureSwitchOff`, `PressureSwitchOn` | 3.6, as `PressureSwitchOff` | Pressures of the pipe it trips under and picks up over [bar] |
| `PressureSwitchExcitation` | no | It takes only the excitation of the generator away |

`WheelsDriven` and `Dumb` have `Ftmax`, the greatest force [N].

### ElectricSeriesMotor

| Key | Default | Meaning |
| --- | --- | --- |
| `Volt` | 0 | Voltage [V] |
| `WindingRes` | 0.01 | Resistance of the motor [ohm] |
| `nmax` | 0 | Greatest revolutions [rpm] |

The rest is in `Circuit:`, `RList:` and `MotorParamTable:`.

### ElectricInductionMotor

`LoadFIZ_EngineInductionMotor()`, `physics/components/inductionmotor.h`. Without a default given: 0.

| Key | Meaning |
| --- | --- |
| `Volt` | Voltage [V] |
| `dfic`, `dfmax` | Current for a hertz of slip, greatest slip [Hz] |
| `p` | Pairs of poles |
| `cfu` | Voltage for a hertz at full flux |
| `cim`, `icif` | Moment for flux and current, field current for the torque current |
| `Uzmax`, `Uzh` | Greatest voltage of the inverter in driving and in braking [V] |
| `DU`, `I0` | Voltage lost in the inverter [V], current without a load [A] |
| `fcfu`, `fcfuH` | Voltage for a hertz of the inverter, driving and braking. `fcfuH` is `fcfu` by default |
| `F0`, `a1` | Starting force [kN], how much each km/h takes from it |
| `ForceRiseTime`, `ForceFallTime` | How long the demand of the traction takes from none to all of it, and back [s]. 0: about a second. With `eimclf=Yes` the force itself goes up faster at first. The ED brake keeps its own rate |
| `Pmax`, `Imax` | Greatest power [kW] and current [A] |
| `Fh`, `Ph` | Greatest force [kN] and power [kW] of braking |
| `Vh0`, `Vh1` | No electric braking under, the full one over [km/h] |
| `abed` | Share of the cylinder pressure the ED brake takes. 0: the air brake cuts it off |
| `edep` | 1.5 by default: greatest deceleration of a vehicle by the EP brake [m/s²] |
| `InvNo` | Inverters. 0 with `Pmax` and `PWR` over 0 means 1 |
| `InvCtrCplFlag` | 4 by default: couplings needed to control them, see "Kinds of coupling" |
| `Imaxrpc`, `BRVto` | Greatest current of the resistor without fans [A], how long they run after it [s] |
| `Flat` | yes/no |
| `eimclf` | yes/no: the force follows the demand by a logarithmic curve, ln(1 + 4 x) / ln 5, instead of evenly |

### DieselEngine

`LoadFIZ_EngineDiesel()`, `physics/components/dieselengine.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `nmin`, `nmax` | 0 | Idling and greatest revolutions [rpm] |
| `nmin_hdrive` | `nmin` | Least ones on the converter [rpm] |
| `nmin_hdrive_factor` | 0 | How much they rise with the demand [rpm] |
| `nmin_retarder` | `nmin` | Those braking with the retarder [rpm] |
| `nmax_cutoff` | 0 | The limiter cuts the fuel [rpm] |
| `nreg_acc` | 999 | How fast the governor raises the revolutions [rpm/s] |
| `AIM` | 1 | Moment of inertia of the shaft [kg m²] |
| `RPMDecRate` | 2 | How fast the revolutions fall |
| `EUS`, `EDS` | 0.5, 0.9 | How fast the clutch comes in and goes out |
| `ShuntMode` | none | Ratio of an additional gear. A number under 1 is turned over |

With `IsTC=yes` (a hydraulic converter):

| Key | Default | Meaning |
| --- | --- | --- |
| `TC_TMMax`, `TC_CP` | 2, 0.85 | Greatest rise of the moment, relative speed of the coupling point |
| `TC_LT`, `TC_LR` | 3000, 1 | Lock-up clutch: moment [N m] and rate of coming in |
| `TC_ULR` | 1 | Read, without an effect |
| `TC_LS`, `TC_ULS` | 1, 1 | Speeds it comes in and goes out at |
| `TC_FRI`, `TC_FRD` | 1, 1 | Rate of filling and emptying |
| `TC_TII`, `TC_TIO`, `TC_TOO` | 4.5, 0, 0 | Moment by the squares of the revolutions in, by their difference, by those out |
| `MaxVelANS` | 3 | Speed the converter is let go at [km/h] |

With `IsTC=yes` and `IsRetarder=yes`:

| Key | Default | Meaning |
| --- | --- | --- |
| `R_Place` | 0 | 0 behind the gearbox, 1 between the converter and the gears, 2 before the gearbox |
| `R_TII`, `R_MT`, `R_MP` | 1, 1, 1 | Moment by the square of the revolutions, greatest moment and power |
| `R_FRI`, `R_FRD` | 1, 1 | Rate of filling and emptying |
| `R_MinVel`, `R_EngageVel` | 1, 1 | Least speed it works at, and of the clutch staying in |
| `R_IsClutch`, `R_ClutchSpeed` | no, 10 | A clutch and its speed |
| `R_WithIndividual` | no | Works with the local brake, as in buses |

### DieselEngine and DieselElectric

`LoadFIZ_EngineDieselShared()`

| Key | Default | Meaning |
| --- | --- | --- |
| `OilMinPressure`, `OilMaxPressure` | 0, 0.65 | Least pressure of the oil, and that at the greatest revolutions |
| `SmokeDelay` | 0 | How long the starter turns the engine before it fires and smokes [s] |
| `FuelSFC`, `FuelIdle` | 210, 12 | Fuel: for the power [g/kWh] and besides it [kg/h] |
| `HeatKW`, `HeatKV`, `HeatKFE`, `HeatKFS`, `HeatKFO`, `HeatKFO2` | 0.35, 0.6, 1, 80, 25, 25 | Factors of the exchange of heat |
| `WaterMinTemperature`, `WaterMaxTemperature` | -1: none | Limits of the water [°C] |
| `WaterFlowTemperature`, `WaterCoolingTemperature` | -1: none | The flow and the cooling start [°C] |
| `WaterCoolingOffTemperature` | 8 under | The cooling stops [°C] |
| `WaterShutters` | no | |
| `WaterAuxCircuit` | no | A second circuit, with `WaterAuxMinTemperature`, `WaterAuxMaxTemperature`, `WaterAuxCoolingTemperature`, `WaterAuxCoolingOffTemperature`, `WaterAuxShutters` |
| `OilMinTemperature`, `OilMaxTemperature` | -1: none | Limits of the oil [°C] |
| `EngineMaxTemperature` | -1: none | Of the engine [°C] |
| `WaterCoolingFanSpeed` | 0.075 | Fan: a share of the revolutions, or its own speed with a minus |
| `CoolingFanStages` | 0 | 4: one fan with blades at four angles for both circuits |
| `HeaterMinTemperature`, `HeaterMaxTemperature` | -1: none | Water heater [°C] |
| `NominalCoolingPower` | 1235 | The heat is multiplied by 1235 over this number |

### DieselElectric

`LoadFIZ_EngineDieselElectric()`

| Key | Default | Meaning |
| --- | --- | --- |
| `Ftmax` | 0 | Greatest force [N] |
| `Flat` | no | `1`, not `yes`: here the key is compared with `1` |
| `Vhyp`, `Vadd` | 1 | Speed the hyperbola of the power begins at, and the one added in it [km/h] |
| `Cr` | 1 | Correction of the power |
| `RelayType` | 0 | Kind of the shunting relays |
| `ShuntCurrentBlock`, `ShuntCurrentRelease`, `ShuntDelay`, `ShuntSpeedHysteresis` | 0 | Relays of type 3: currents of one motor [A], delay [s], speed [km/h] |
| `ShuntResistanceOn`, `ShuntResistanceOff` | none | Relays of type 4: voltage by current of the generator for each stage, joined with `\|` [ohm] |
| `ShuntResistanceDelay` `≥0` | 1 | Their delay [s] |
| `ShuntButtonFirst`, `ShuntButtonLast` | 0 | Positions with a shunting button of the driver |
| `ShuntMode` | none | `1`: a shunt mode |
| `MotorCircuitRes` | `WindingRes` times the motors | Circuit of one motor [ohm] |
| `WindingRes` | 0 | [ohm] |
| `GenExcitationTime`, `GenFieldTime`, `LoadRegulatorTime`, all `≥0` | 0 | Exciter, field of the generator, whole travel of the load regulator [s] |
| `OverspeedExcitationOff` | 0: none | Speed the excitation goes off over [km/h] |
| `SecurityExcitationOff`, `SecurityEngineIdle` | no | The vigilance device braking takes the excitation, and the revolutions, away |
| `PoweredAxlesEmergency` | 0: none | Axles left when running on part of the motors |
| `HeatingRPM` | 0 | Least revolutions with the train heating on [rpm] |
| `AIM`, `RPMDecRate` | 1.25, 2 | As for `DieselEngine` |

The engine by the balance of its moments, with `DieselTorqueModel=yes` (`physics/components/dieselgovernor.h`) and the table
`DieselFullLoad:`:

| Key | Default | Meaning |
| --- | --- | --- |
| `EngineInertia` `>0` | 210 | Engine with the generator [kg m²] |
| `GovernorGain` `>0`, `GovernorTi` `>0` | 3, 1.2 | Governor: gain, integral time [s] |
| `RackTime` `≥0` | 0.12 | Servo of the rack [s] |
| `GovernorDroop` `≥0`, `GovernorDeadBand` `≥0` | 0 | Droop of a centrifugal governor, change it doesn't feel, shares of the revolutions |
| `GeneratorEff` `>0` | 0.94 | Efficiency of the generator |
| `AuxiliaryPower` `≥0` | by `WWList:` | Own needs [kW] |
| `AuxiliaryCubicPower`, `AuxiliaryQuadraticPower`, both `≥0` | 0 | Besides, by the cube and the square of the revolutions [kW] |
| `CompressorShaftPower` `≥0`, `CompressorIdleShare` `≥0` | 0, 0.12 | Compressor driven by the engine [kW], its share running light |
| `TurboTime` `≥0`, `BoostRatio` `≥0` | 0, 1 | Turbocharger: time [s], fuel with the boost to that without it |
| `CrankingRpm` `≥0`, `CrankingTime` `>0` | 0, 1.5 | Starter: revolutions [rpm], how fast it gets there [s] |

Protections, own needs and the starter of an engine with `DEExcitation:` (`physics/vehicle.h`, `engineGuard`):

| Key | Default | Meaning |
| --- | --- | --- |
| `OilExcitationPressure` `≥0` | 0: none | No excitation under it [MPa] |
| `LoadSheddingWaterTemperature`, `LoadSheddingOilTemperature`, both `≥0` | 0: none | The engine idles over it [°C] |
| `LoadSheddingHysteresis` `≥0` | 5 | [K] |
| `EngineOverspeedRpm` `≥0` | 0: none | The engine stops over it [rpm] |
| `OwnNeedsCubicPower`, `OwnNeedsLinearPower`, both `≥0` | 0 | By the cube of the revolutions and in proportion to them [kW] |
| `OwnNeedsCompressorPower` `≥0`, `OwnNeedsCompressorLightShare` `≥0` | 0, 0.15 | Compressor [kW], its share running light |
| `StarterFluxA` `≥0`, `StarterFluxB` `>0`, `StarterRes` `>0`, `StarterBatteryEmf` `≥0` | 0, 700, 0.034, 64 | Starter |
| `CrankingMoment` `≥0`, `CrankingOilFactor` `≥0` | 0, 0.008 | Moment to turn the engine at 75 °C of the oil [N m], more for each degree under it |
| `StarterTimeLimit` `>0` | 20 | Longest start [s] |

Dynamic brake (`LoadFIZ_DieselElectricDynamicBrake()`), with `EDBrake=Controller` or `EDBrake=Lever` only:

| Key | Default | Meaning |
| --- | --- | --- |
| `EDBrakeFmax` | 0 | Greatest force at the rims [kN] |
| `EDBrakePmax` | 0: no limit | Power of the resistors [kW] |
| `EDBrakeV0`, `EDBrakeV1` | 0 | No force under, the full one over [km/h] |
| `EDBrakeRate` | 0.5 | How fast it follows the demand [1/s] |
| `EDBrakeBlending` | no | The train brake of the engine lets off while it works |

## Cooling:

`LoadFIZ_Cooling()`, `physics/components/dieselcooling.h`. Used by `DieselElectric` with `CoolingModel=HeatBalance` (in any case)
in `Engine:`.

| Key | Default | Meaning |
| --- | --- | --- |
| `WaterShare` | 0.25 | Share of the heat of the fuel not turned into work which goes into the water |
| `OilShare` | 0.14 | The one into the oil |
| `FuelHeat` | 4.27e7 | Lower heating value of the fuel [J/kg] |
| `EngineCapacity` | 4.49e6 | Heat capacity of the engine with its water [J/K] |
| `OilCapacity` | 2.2e6 | Of the oil [J/K] |
| `OilWaterCapacity` | 1.59e6 | Of the circuit cooling the oil [J/K] |
| `EngineRadiator` | 30000 | Radiator of the engine [W/K] |
| `OilRadiator` | 40000 | Radiator of the circuit of the oil [W/K] |
| `Exchanger` | 60000 | Exchanger between them [W/K] |
| `WaterFlow` | 20.8 | Water of a circuit at the rated revolutions [kg/s] |
| `OilFlow` | 13.6 | Oil [kg/s] |
| `FanFlow` | 40 | Air of the fan [m³/s] |
| `NaturalFlow` | 1.5 | Air with the fan standing [m³/s] |
| `RamFlow` | 0.3 | More of it for a metre per second of the vehicle [m³/s] |
| `FanRpm` | 1395 | Fan at the rated revolutions of the engine [rpm] |
| `FanPower` | 64.4 | Its power there [kW] |
| `FanTime` | 4 | Time its coupling fills in [s] |
| `RatedRpm` | 750 | Rated revolutions of the engine [rpm] |
| `WaterShutterTemperature` | 75 | Shutters of the water open [°C] |
| `WaterFanFullTemperature` | 85 | The fan at the full speed for the water [°C] |
| `OilShutterTemperature` | 65 | The same shutters for the oil [°C] |
| `OilFanFullTemperature` | 70 | The same fan for the oil [°C] |
| `ShutterHysteresis` | 5 | [K] |
| `EngineLoss` | 150 | Heat of the engine lost to its room [W/K] |
| `OilLoss` | 50 | Heat of the oil lost [W/K] |
| `HeaterPower` | 30 | Water heater, works with the water pump [kW] |

## Main circuits of diesel-electrics

`physics/components/dieselelectriccircuits.cpp`, `physics/components/dieselelectricmaincircuit.h`

A diesel-electric can have its main circuit given by its own parts instead of `WWList:` alone. Which circuit it is follows from the
sections in the file; the first one that fits in this order:

| Circuit | Section which decides | Its other sections |
| --- | --- | --- |
| SM41 | `Exciter:` | `MainGenerator:`, `PileRegulator:`, `FieldShunting:`, `GeneratorMagnetisation:`, `GeneratorIronLoss:`, `ExciterMagnetisation:`, `TachoGenerator:`, `ExcitationSteps:` |
| ST43 | `MainGenerator:` | `FieldRegulator:`, `FieldWeakening:`, `FieldRheostat:`, `LoadSchedule:` |
| SP32 | `Alternator:` | `FieldRegulator:`, `FieldWeakening:`, `RheostaticBrake:`, `AlternatorLimit:`, `LoadSchedule:` |
| ST44 | `DEExcitation:`, `DEMotors:` or `DEExcitationSettings:` | the other two |

The first three also share `TractionMotor:`, `MotorGroups:` and `EmergencyContactor:`. A section of another circuit is left out:
`<section>: a section of the main circuit of another model than the vehicle's, left out`. Without a deciding section all of them are
skipped without a message. The circuits need more of the vehicle than their own sections (as `DieselTorqueModel=yes` and
`LoadSchedule:`), and say in the log what is missing. The vehicles themselves are described in `docs/sm41-physics.md`,
`docs/st43-physics.md`, `docs/sp32-physics.md` and `docs/st44-physics.md`.

### TractionMotor:

`physics/components/seriesmotor.h`, one motor

| Key | Default | Meaning |
| --- | --- | --- |
| `FroelichSlope` `≥0` | 0 | Given, the flux is `FroelichSlope·F/(1 + FroelichBend·F) + FluxSlope·F` [V s/A] |
| `FroelichBend` `≥0` | 0 | [1/A] |
| `FluxResidual` `≥0` | 0 | Flux left with no current in the field [V s] |
| `FieldTempRise` `≥0` | 0 | Rise of the temperature of the field winding at `RatedCurrent` [K], where it is kept apart from the armature; 0: `TempRise` |
| `FluxSat` `>0` | 0 | Flux by the current of the field F: `FluxSat·tanh(F/FluxKnee) + FluxSlope·F` [V s] |
| `FluxKnee` `>0` | 1 | [A] |
| `FluxSlope` `≥0` | 0 | [V s/A] |
| `ArmatureReaction` `0..1` | 0 | Share of the current of the armature its reaction takes off the field, under 1 |
| `Resistance` `>0` | 0 | The circuit of the motor at `ResistanceTemp` [ohm]. Needed, with `FluxSat` or `FroelichSlope` |
| `ResistanceTemp` | 135 | [°C] |
| `FieldResShare` `0..1` | 0.45 | Share of the field winding in that resistance: the part the shunting goes round |
| `BrushDrop` `≥0` | 2 | Voltage lost on the brushes [V] |
| `IdleLoss` `≥0` | 0 | Losses in the iron, the bearings and the air at `RatedSpeed` and `RatedCurrent` with the full field [W] |
| `IronLossShare` `0..1` | 0.5 | Share of the iron in them |
| `LoadLoss` `≥0` | 0 | Additional losses at `RatedCurrent` [W] |
| `RatedSpeed` `>0` | 1 | Continuous rating [rpm] |
| `RatedCurrent` `>0` | 1 | Continuous rating [A] |
| `Inductance` `>0` | 0.006 | Of the circuit of the motor [H] |
| `TempRise` `>0` | 115 | Rise of the temperature of the armature at `RatedCurrent` [K] |
| `ThermalTime` `>0` | 3000 | Of the windings with the fans running [s] |

### MotorGroups:

`physics/components/groupedmotors/seriesmotorgroups.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `Groups` | 0 | Groups of motors in parallel on the generator |
| `InSeries` | 1 | Motors in a group |
| `Overcurrent` `≥0` | 0: none | Current of a group its relay trips over [A] |
| `SlipVoltage` `≥0` | 0 | Half the difference of the voltages of a group's motors its relay picks up over [V] |
| `FieldShare1` | none | `FieldShare1` to `FieldShare4`: share of the current left in the field at each stage of shunting, over 0 and up to 1. The first one out of range ends the list |
| `ByBogie` | no | A group takes the motors next to each other, not one of each bogie in turn |
| `FieldShuntRes` `≥0` | 0 | Resistor across the fields of a group at its stage of shunting, in place of `FieldShare1` [ohm] |
| `LeadRes` `≥0` | 0 | Of the cables, contactors and reverser of a group [ohm] |
| `BridgeRes` `≥0` | 0 | Of the bridge with the coil of the wheel-slip relay [ohm]; 0: no bridge |
| `BridgeCurrent` `≥0` | 0 | Of the bridge, its relay picks up over [A]; 0: no relay |
| `BridgeDelay` `≥0` | 0.3 | Of that relay [s] |
| `BlowersSpeed` `≥0` | 0 | The blowers of the motors are driven by the engine, at these revolutions of it they cool as at the continuous rating [rpm]; 0: they have their own drive |

### EmergencyContactor:

`physics/components/groupedmotors/groupedcircuit.h`: what takes the excitation off and the engine to idling until the controller
is back at 0

| Key | Default | Meaning |
| --- | --- | --- |
| `Blowers` | no | The engine only idles while the blowers of the motors stand |
| `Temperatures` | no | The water or the oil of the engine too hot |
| `Security` | no | The vigilance device or the cab signalling braking |
| `PipePressure` `≥0` | 0 | Of the brake pipe, under which it acts [bar]; 0: never |

### MainGenerator:

`physics/components/st43/compoundgenerator.h`, of SM41 and ST43

| Key | Default | Meaning |
| --- | --- | --- |
| `RatedSpeed` `>0` | 1080 | Of the generator, at which the magnetisation curve is given [rpm] |
| `GearRatio` `>0` | 1 | The revolutions of the generator to those of the engine |
| `GearEff` `>0` | 1 | Of the gear between them |
| `EmfResidual` | 0 | Voltage at `RatedSpeed` with no excitation [V] |
| `EmfSat` `>0` | 0 | Curve of the magnetisation, as that of `TractionMotor:` [V] |
| `EmfKnee` `>0` | 1 | [A] |
| `EmfSlope` `≥0` | 0 | [V / A] |
| `ShuntTurns` `≥0` | 0 | The excitation an ampere of the shunt winding gives |
| `SeriesTurns` `≥0` | 0 | The excitation an ampere of the armature takes away |
| `ArmatureRes` `≥0` | 0 | Of the armature's circuit at ArmatureTemp [ohm] |
| `ArmatureTemp` | 75 | [°C] |
| `BrushDrop` `≥0` | 2 | [V] |
| `FieldRes` `>0` | 0 | Of the separate winding at 20 °C [ohm] |
| `FieldTemp` | 20 | The winding runs at [°C] |
| `FieldTime` `≥0` | 0 | Of the separate winding [s] |
| `DampingRes` `≥0` | 0 | Across the separate winding [ohm]; 0: none |
| `FixedRes` `≥0` | 0 | Of the circuit of the separate winding besides the rheostat [ohm] |
| `StartRes1` `≥0` | 0 | In the circuit on the first position only [ohm] |
| `StartRes2` `≥0` | 0 | In the circuit on the first two positions [ohm] |
| `GroupOutRes` `≥0` | 0 | In the circuit with a group of motors disconnected [ohm] |
| `FieldVoltage` `>0` | 170 | Of the auxiliary network feeding the separate winding [V] |
| `FieldVoltageSpeed` `≥0` | 0 | The revolutions of the generator from which the auxiliary generator holds that voltage [rpm] |
| `ShuntRes` `≥0` | 0 | Of the circuit of the shunt winding [ohm]; 0: no shunt winding |
| `ShuntTime` `≥0` | 0 | Of the shunt winding [s] |
| `ConstLoss` `≥0` | 0 | Of the iron, the bearings and the air at RatedSpeed [W] |
| `TempRise` `>0` | 55 | Of the armature at RatedCurrent [K] |
| `RatedCurrent` `>0` | 1 | Of the continuous rating [A] |
| `ThermalTime` `>0` | 2400 | [s] |
| `ArmatureReactionSq` `≥0` | 0 | The excitation the reaction of the armature takes away besides SeriesTurns, by the square of its current [A for (1 kA)^2] |
| `WindingsFollowArmature` | no | The separate and the shunt winding at the temperature of the armature, FieldRes and ShuntWindingRes being theirs at 20 °C; without it the separate one at FieldTemp |
| `ShuntWindingRes` `≥0` | 0 | Of the shunt winding itself at 20 °C, besides ShuntRes [ohm] |
| `ShuntOpenRes` `≥0` | 0 | More in the circuit of the shunt winding with the excitation off [ohm] |
| `SeriesWindingRes` `≥0` | 0 | Of the series winding at 20 °C [ohm]: the drop on it feeds the differential winding of the exciter |
| `HeatRes` `≥0` | 0 | Of the armature winding alone at 20 °C [ohm], which heats it; 0: `ArmatureRes` heats it, at any temperature |

### FieldRegulator: of ST43

`physics/components/st43/fieldregulator.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `TravelTime` `>0` | 6 | Of the whole range of the rheostat [s] |
| `RackBand` `>0` | 0.2 | The fill of the rack off its schedule at which the servomotor runs at its full speed |
| `RackDeadBand` `≥0` | 0.008 | The fill off the schedule the pilot valve doesn't move for |
| `SlipSpeed` `>0` | 1.6 | How much faster the wheel-slip relay drives it than the servomotor alone |
| `FirstPosition` | 1 | Of the controller, from which the regulator holds the load |

### FieldWeakening: of ST43

`physics/components/st43/fieldweakeningrelays.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `StagePlate1` | none | `StagePlate1`, `StagePlate2` and so on: contact of the rheostat at which the switch of each stage closes |
| `BlockPlate` | 0 | The contact up to which the microswitch that allows any stage is closed; 0: none |
| `DropCurrent` `≥0` | 0 | Of the generator, which takes a stage out [A]; 0: none does |
| `DropDelay` `≥0` | 2 | Before each next stage goes out [s] |
| `ReturnCurrent` `≥0` | 0 | Current of the generator under which a stage taken out may come in again [A]; 0: a share of `DropCurrent` |

### Exciter: of SM41

`physics/components/sm41/exciterregulation.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `GearRatio` `>0` | 1 | The revolutions of the exciter and the tachogenerator to those of the engine |
| `RatedSpeed` `>0` | 2800 | At which `ExciterMagnetisation:` is given [rpm] |
| `ArmatureRes` `≥0` | 0 | With the reaction of the armature [ohm] |
| `SeparateRes` `>0` | 0 | Of the separate winding [ohm] |
| `ShuntRes` `>0` | 0 | Of the shunt winding [ohm] |
| `ShuntTurns` `≥0` | 0 | The excitation an ampere of the shunt winding gives |
| `SeriesConductance` `≥0` | 0 | The excitation the winding against the others takes away for a volt of the drop on the series winding of the main generator [A / V] |
| `FieldTime` `≥0` | 0.25 | Of the field of the exciter [s] |
| `RectifierDrop` `≥0` | 0.6 | Voltage lost on a blocking rectifier [V] |
| `Potentiometer` `>0` | 0 | The whole of it, across the battery [ohm] |
| `SeparateSeriesRes` `≥0` | 0 | Between the tap and the separate winding [ohm] |
| `SlipRes` `≥0` | 0 | Put in there by the wheel-slip relay and with a group of motors out: about half the current [ohm] |
| `ShuntSeriesRes` `≥0` | 0 | Between the armature and FeedbackRes [ohm] |
| `FeedbackRes` `>0` | 0 | Between that and the negative: its drop feeds the separate winding through a rectifier where it is over the voltage of the tap [ohm] |
| `ShuntOpenRes` `≥0` | 0 | In series with the shunt winding with the excitation off [ohm] |
| `Efficiency` `>0` | 0.75 | Of the exciter |
| `BatteryVoltage` `>0` | 26 | [V] |
| `SlipResetPosition` | 1 | Position of the controller under which the wheel-slip relay lets its resistor out of the circuit again |

### PileRegulator: of SM41

`physics/components/sm41/exciterregulation.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `BalanceCurrent` `>0` | 4 | Of the coil, at which the core stays where it is [A] |
| `TravelTime` `>0` | 4 | Of the whole stroke with the coil 1 A off its balance [s] |
| `Compliance` `≥0` | 0 | The piles answer the force of the coil at once, before the oil damper lets the core move: the stroke an ampere off the balance is worth |
| `PileMinRes` `>0` | 4 | Of a pile pressed [ohm] |
| `PileMaxRes` `>0` | 150 | Of a pile let loose [ohm] |
| `TachoRes` `>0` | 0 | Of the tachogenerator, its resistors and the coil together [ohm] |

### FieldShunting: of SM41

`physics/components/sm41/fieldshuntsequence.h`. `Sr` is the relay of the shunting. `OneGroupRack` belongs to `MotorGroups:`: the
stop of the rack with a group of motors out (0..1, 1: none)

| Key | Default | Meaning |
| --- | --- | --- |
| `PickupCurrent` `≥0` | 0 | Of the generator's separate winding, at which Sr picks up [A]; 0: no shunting |
| `ReturnShare` `0..1` | 0.85 | Of it, under which Sr drops out |
| `Delay` `≥0` | 1.25 | Of the time relay before the first contactor [s] |
| `NextDelay` `≥0` | 0.2 | Of the second contactor after the first [s] |
| `TripCurrent` `≥0` | 0 | Of the generator, which trips the thermal relay in TripTime [A]; 0: none |
| `TripTime` `>0` | 10 | [s] |
| `ThermalTime` `>0` | 5 | Of the thermal relay [s] |
| `TripCurrentOneGroup` `≥0` | 0 | The same with a group of motors out [A]; 0: `TripCurrent` |
| `ResetHeat` `0..1` | 0.7 | Of the heat that trips it, under which the thermal relay lets the shunting in again |
| `EnginePosition` | 0 | While Sr holds its valve cut the engine runs as on this position of the controller, the last of the first step of its governor |

### Alternator: of SP32

`physics/components/sp32/rectifiedalternator.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `RatedSpeed` `>0` | 1500 | At which `AlternatorLimit:` is given [rpm] |
| `GearRatio` `>0` | 1 | The revolutions of the alternator to those of the engine |
| `MaxVoltage` `≥0` | 0 | The rectified voltage the regulation doesn't let it go over [V]; 0: no such limit |
| `Efficiency` `0..1` | 1 | Of the alternator with its rectifier |

### FieldRegulator: of SP32

`physics/components/sp32/fieldregulator.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `Plates` | 0 | Its contacts |
| `TravelTime` `>0` | 6 | Of the whole range of the regulator [s] |
| `RackBand` `>0` | 0.2 | The fill of the rack off its schedule at which the servomotor runs at its full speed |
| `RackDeadBand` `≥0` | 0.008 | The fill off the schedule the pilot valve doesn't move for |
| `SlipSpeed` `>0` | 1.6 | How much faster the wheel-slip relay drives it than the servomotor alone |
| `FirstPosition` | 1 | Of the controller, from which the regulator holds the load |
| `CurrentLimit` `≥0` | 0 | Of the alternator, which the regulator doesn't let it go over [A]; 0: it doesn't watch the current |
| `SpeedBand` `≥0` | 0 | The revolutions of the engine under those set, of its greatest ones, at which the servomotor runs at its full speed towards the least excitation, and over them towards the most; 0: it doesn't see the revolutions |
| `BoostProtection` | yes | The boost protection of the engine holding its fuel back runs the servomotor towards the least excitation; No, it only holds the fuel back, and the regulator sees the revolutions fall (SpeedBand) |

### FieldWeakening: of SP32

`physics/components/sp32/fieldvoltagerelays.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `OnVoltage` `≥0` | 0 | Of the generator, at which a stage comes in [V]; 0: no such relays |
| `OffVoltage` `≥0` | 0 | Under which a stage goes out [V] |
| `StageDelay` `≥0` | 10 | After a stage has come in or gone out before the next one may come in [s] |
| `OffDelay` `≥0` | 0 | The voltage has to stay under OffVoltage for a stage to go out [s] |

### RheostaticBrake: of SP32

`physics/components/sp32/rheostaticbrake.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `Resistance` `≥0` | 0 | Of the resistor of a group of motors [ohm]; 0: no such brake |
| `FieldCurrent` `≥0` | 0 | Of the fields at the last position of the brake [A] |
| `CurrentLimit` `≥0` | 0 | Current of the resistors the regulator doesn't go over [A]; 0: none |
| `SwitchDelay` `≥0` | 0 | Between driving and braking, either way [s] |
| `FanVoltage` `≥0` | 0 | Of a resistor, at which its fans run at their rated speed [V]; 0: no fans |

### DEExcitation: of ST44

`physics/components/st44/selectiveexcitation.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `SelectiveExcitation` | no | Switches the model on |
| `CurrentRatio` `>0` | 0.0926 | Selective node: voltage to current of its limits [V/A] |
| `Slope` `>0` | 0.717 | Its sloping piece, a share |
| `SettingA` | -182.9 | From `SettingFromPosition` on the setting is `SettingA + SettingB·n`, n in rpm [V] |
| `SettingB` `≥0` | 1.0095 | [V/rpm] |
| `SettingFromPosition` | 4 | Under it the settings come from `DEExcitationSettings:` |
| `RegulatingShare` `≥0` | 0.187 | Share of the setting the load regulator can take |
| `RegulatorFromPosition` | 4 | The load regulator works from this position on |
| `RegulatorTime` `≥0` | 6 | Its whole stroke [s] |
| `RegulatorDeadBand` `≥0` | 0.01 | Share of the rack set it doesn't move for |
| `AmplistatMin` `≥0` | 0.5 | Least output of the amplistat [A] |
| `AmplistatMax` `>0` | 8.5 | Greatest one [A] |
| `AmplistatBias` `≥0` | 4.25 | Bias [A] |
| `AmplistatGain` `>0` | 0.25 | Gain [A/V] |
| `AmplistatTime` `>0` | 0.15 | Time constant with the field of the exciter [s] |
| `StabilisingGain` `≥0` | 0.12 | Stabilising transformer: gain [A/(V/s)] |
| `StabilisingTime` `>0` | 0.3 | Its time constant [s] |
| `MagnetisingTurns` `>0` | 188 | Exciter: turns of the magnetising winding |
| `DemagnetisingTurns` `≥0` | 140 | Turns of the demagnetising one |
| `DemagnetisingCurrent` `≥0` | 1.3 | Its current [A] |
| `ExciterEmf` `>0` | 240 | Voltage of the exciter: `ExciterEmf·tanh(AT/ExciterAT)` at `ExciterRpm` [V] |
| `ExciterAT` `>0` | 1200 | Ampere-turns |
| `ExciterRpm` `>0` | 1800 | [rpm] |
| `ExciterRatio` `>0` | 2.408 | Its revolutions to those of the engine |
| `ExciterRes` `≥0` | 0.08 | Its armature [ohm] |
| `GenFieldRes` `>0` | 1.2 | Field of the generator at 20 °C [ohm] |
| `GenFieldTimeConst` `>0` | 0.9 | Its time constant [s] |
| `EmfA` `≥0` | 687.5 | Voltage of the generator: `EmfA·tanh(If/EmfB) + EmfC·If` at `GenRpm` [V] |
| `EmfB` `>0` | 120 | [A] |
| `EmfC` `≥0` | 0.8 | [V/A] |
| `GenRpm` `>0` | 750 | [rpm] |
| `EmergencyLow` `≥0` | 1 | Emergency excitation: current on the first positions [A] |
| `EmergencyHigh` `≥0` | 4.6 | On the others [A] |
| `EmergencyLowPositions` | 2 | Number of the first positions |

### DEMotors: of ST44

`physics/components/st44/tractioncircuit.h`

| Key | Default | Meaning |
| --- | --- | --- |
| `FluxA` `>0` | 4.4895 | Magnetisation of a motor at the full field, as `EmfA`, `EmfB`, `EmfC` of the generator |
| `FluxB` `>0` | 250.2 | [A] |
| `FluxC` `≥0` | 0.003474 | Of the straight part |
| `FieldShare` | 0.486\|0.281 | Share of the current left in the field at both stages of shunting, joined with `\|`, 0.01 to 1 |
| `ShuntRes` | none | Resistors of the stages in place of `FieldShare`, joined with `\|` [ohm] |
| `ArmatureRes` `>0` | 0.02112 | Armature with the interpoles at 15 °C [ohm] |
| `FieldRes` `≥0` | 0.0105 | Field at 15 °C [ohm] |
| `Inductance` `>0` | 0.0045 | Of a branch [H] |
| `BrushDrop` `≥0` | 2 | Voltage lost on the brushes [V] |
| `ConstantLoss` `≥0` | 7000 | Of a motor, iron, friction and windage, from MinLossRpm on [W] |
| `MinLossRpm` `>0` | 300 | [rpm] |
| `GenArmatureRes` `≥0` | 0.0019 | Generator: armature with the interpoles at 20 °C [ohm] |
| `GenBrushDrop` `≥0` | 2 | Its brushes [V] |
| `GenConstantLoss` `≥0` | 30000 | Its constant losses at `GenRatedRpm` and 500 V [W] |
| `GenRatedRpm` `>0` | 750 | [rpm] |
| `MotorHeatCapacity` `≥0` | 499100 | Of a motor [J/K] |
| `MotorHeatTime` `>0` | 3600 | Its time constant [s] |
| `GenHeatCapacity` `≥0` | 1021200 | Of the generator [J/K] |
| `GenHeatConductance` `≥0` | 1600 | [W/K] |
| `SlipRelayVoltage` `≥0` | 0 | Voltage of the bridge of a pair the slip relay picks up at [V]; 0: none |
| `SlipRelayReturn` `≥0` | 0.85 | Share of it the relay drops out at |

The meanings in these tables complete the name of the key: `SeparateRes`, "of the separate winding".

### Tables of the main circuits

| Table | End | Row |
| --- | --- | --- |
| `GeneratorMagnetisation:` | `END-GM` | excitation [A], voltage [V] |
| `GeneratorIronLoss:` | `END-GIL` | two numbers, a point of the curve |
| `ExciterMagnetisation:` | `END-EXM` | excitation, voltage at `RatedSpeed` |
| `TachoGenerator:` | `END-TG` | two numbers, a point of the curve |
| `ExcitationSteps:` | `END-EXS` | line contactors closed (1/0), excitation on (1/0), resistance under the tap [ohm], bias current of the regulator [A] |
| `FieldRheostat:` | `END-FRH` | resistance of the next contact [ohm], from the most excitation on |
| `AlternatorLimit:` | `END-ALT` | rectified current [A], rising from row to row, and voltage [V] |
| `LoadSchedule:` | `END-LSCH` | power of the engine at the next position, from 0 on [kW] |
| `DEExcitationSettings:` | `END-DXS` | position (0 to 32), setting of the amplistat [V], power of the shaft [kW], optionally the power on part of the motors [kW] |

## Circuit:

`LoadFIZ_Circuit()`

| Key | Default | Meaning |
| --- | --- | --- |
| `CircuitRes` | 0 | Resistance of the circuit [ohm] |
| `IminLo`, `IminHi` | 0 (1 and 2 with `Type=ezt`) | Currents of the automatic start, low and high [A] |
| `ImaxLo`, `ImaxHi` | 0 | Currents of the overload relay, low and high start [A] |
| `TUHEX_Sum`, `TUHEX_Sum1` to `TUHEX_Sum3` | 750 | ED brake: setting now, and those of the stages |
| `TUHEX_Diff` | 10 | Its hysteresis |
| `TUHEX_MinIw`, `TUHEX_MaxIw` | 60, 400 | Range of the excitation [A] |
| `TUHEX_Stages` | 0 | Number of stages |

## Tables

A table is opened by its section and read up to its end line. **Without the end line the table stays open**, and the following
unknown lines are read as its rows. An empty line does not end a table, except the table of the brake pressures.

### RList: ... END-RL

`LoadFIZ_RList()`, `readRList()`. Up to 66 rows, from position 0 on.

| Key of the line | Default | Meaning |
| --- | --- | --- |
| `Size` | 0 | Last position, up to 64 |
| `RVent` | no | Fans of the resistors: `Yes`, `Automatic`, in any case |
| `RVentnmax` | 1 | Their revolutions [rpm], read with `RVent`. Give it: the default is next to nothing |
| `RVentCutOff` | 0 | Resistance they stop at [ohm], read with `RVent` |
| `RVentMinI` | 50 | Current they stop under [A] |
| `RVentSpeed` | 0.5 | How fast they speed up [1/s²] |
| `DynBrakeRes`, `DynBrakeRes1`, `DynBrakeRes2` | 5.8 | Braking resistors, in all and in both modes [ohm] |

| Column | Electric | Diesel |
| --- | --- | --- |
| 1 | Number of the position of the automatic start | |
| 2 | Resistance [ohm] | Fill, 0 to 1 |
| 3 | Branches of motors | |
| 4 | Motors in a branch | Clutch, see `DList:` |
| 5 | 1: the position is passed by itself | |
| 6, optional | Stage of shunting with `SCIM=1`, 255 for the second controller | |

### MotorParamTable: ... END-MPT

`readMPT()`. The first column is the position, 0 to 10. The rest depends on `EngineType`; for other drives than these three the
rows are skipped.

| `EngineType` | Columns after the position |
| --- | --- |
| `ElectricSeriesMotor` | `mfi`, `mIsat` (moment by the current), `fi`, `Isat` (voltage by the current), optionally 1 for a position passed by itself |
| `DieselElectric` | `mfi`, `mIsat`, `fi`, `Isat`, `Iup`, `Idown` (when the shunting goes up and down: a speed or a current, by `RelayType`) |
| `DieselEngine` | Ratio of the gear, speed to go down and to go up [km/h], optionally 1 for a gear passed by itself |

With `DieselEngine` the line of the section has keys:

| Key | Default | Meaning |
| --- | --- | --- |
| `minVelfullengage` | 0 | Least speed with the clutch fully in [km/h] |
| `engageDia` | 0.5 | Diameter of the clutch [m] |
| `engageMaxForce` | 6000 | Greatest force on it [N] |
| `engagefriction` | 0.5 | Friction |

`MotorParamTable0:` with the same end has seven columns: with `DieselEngine` the position, `mIsat`, `fi0`, `fi`, `mfi0`, `mfi`,
`Isat`, with others the position, `mfi`, `mIsat`, `mfi0`, `fi`, `Isat`, `fi0`. The optional eighth one is as above. With
`DieselEngine`, `mfi0` and `fi0` other than 0 are the speeds to go up and down with no demand, and those between follow the
demand.

### DList: ... END-DL

`LoadFIZ_DList()`, `readDList()`. The keys are of the engine. **The revolutions here are for a second**, not for a minute as in
`Engine:` and in `DMList:`.

| Key | Default | Meaning |
| --- | --- | --- |
| `Mmax`, `nMmax` | 1, 1 | Greatest moment [N m] and its revolutions [1/s] |
| `Mnmax`, `nmax` | 2, 2 | Moment at the greatest revolutions, and those [1/s] |
| `Mstand` | 0 | Moment of the losses [N m] |
| `NomFuelConsRate` | 250 | Fuel at the full power [g/kWh] |
| `nominalfill` | 0 | Read, without an effect |

A row has the position of the automatic start, the fill (0 to 1) and the clutch: 0 out, 1 half in, 2 in, 3 half in and fully in
over `minVelfullengage`, 4 the same with two thirds, 5 the same by the fill (`physics/components/diesel.cpp`:
`dizel_ClutchByController()`). The table is the same one as `RList:`, so a file has one of them.

### Other tables

| Table | End | Row |
| --- | --- | --- |
| `DMList:` | `END-DML` | revolutions [rpm], moment [N m]: the curve in place of `Mmax` and the rest of `DList:` |
| `V2NList:` | `END-V2NL` | speed [km/h], greatest revolutions [rpm] |
| `HTCList:` | `END-HTCL` | hydraulic converter: ratio of the speeds, ratio of the moments |
| `PmaxList:` | `END-PML` | speed [km/h], greatest power [kW] |
| `ffList:`, `ffBrakeList:` | `endff` | supply frequency and frequency of the inverters, for the sound, the second one while braking. `Size` in the line gives the number of rows, up to 33 |
| `WWList:` | `END-WWL` | diesel-electric, from position 0 on, up to 33: revolutions [rpm], power [kW], greatest voltage [V] and current [A], optionally the least and greatest voltage and the power of the shunt mode |
| `WWListEmergency:` | `END-WWLE` | the first four of `WWList:`, on part of the motors |
| `DEGenUI:` | `END-DGU` | position (0 to 32), current [A], voltage [V] of the generator |
| `DEGenUIEmergency:`, `DEGenUIShunt:` | `END-DGUE`, `END-DGUS` | the same on part of the motors, and with the field shunted |
| `DieselFullLoad:` | `END-DFL` | revolutions [rpm], moment with the boost, moment without it, optionally the friction [N m] |
| `DieselPartLoad:` | `END-DPL` | revolutions [rpm], moment at each fill [N m], optionally the fuel at each fill and at the full one [g/kWh]. The fills are in the line: `Fill1`, `Fill2` and so on, rising, over 0 and under 1 |
| `DieselFillSteps:` | `END-DFS` | revolutions without a load [rpm], stop of the rack (over 0, up to 1) |

`Size` of `ffList:` and `ffBrakeList:` is not checked against the table: keep it to the number of rows.

### DEMotor:

`LoadFIZ_DEMotor()`. One line: the traction motor for `DEGenUI:`, with the keys of `TractionMotor:` and `FieldShare1` to
`FieldShare4`, the shares of the current left in the field at the stages of shunting (over 0, up to 1). The first one out of range
ends the list.

### UCList: ... END-UCL

`LoadFIZ_UCList()`, `readUCList()`. The universal controller, `EIMCtrlType=3`. Up to 33 rows of ten columns; missing ones are not
reported.

| Key of the line | Default | Meaning |
| --- | --- | --- |
| `Size` | 0 | Read, without an effect: the number of positions is `MCPN` |
| `IntegratedBrake`, `IntegratedBrakePN`, `IntegratedLocBrake` | no | The controller also works the brake, the air brake, the local brake |
| `CtrlValStep` | 0 | Step of the demand, 0: smooth |

| Column | Meaning |
| --- | --- |
| 1 | Number, not used: the rows count from 0 |
| 2 | Position of the brake |
| 3, 4, 5 | Least, greatest and target demand |
| 6, 7 | How fast the demand rises and falls |
| 8 | Position the controller springs back to |
| 9, 10 | Next position of the fast move up and down |

### LightsList: ... endL

`LoadFIZ_LightsList()`, `readLightsList()`. The switch of the outer lights.

| Key of the line | Default | Meaning |
| --- | --- | --- |
| `Size` | 0 | Number of positions, up to 18. The table takes 17 rows |
| `Wrap` | no | The switch goes round |
| `Default` | 1 | Position at the start, from 1 |

A row has the lights of the front and of the rear end, each a sum (`physics/vehicletypes.h`: `light`), and optionally the light of
the cab: 0 off, 1 on, 3 on and dimmed. Another word in the third column leaves the light of the cab alone.

| Number | Light | Number | Light |
| --- | --- | --- | --- |
| 1 | left | 64 | markers of the end of the train |
| 2 | red left | 128 | left auxiliary |
| 4 | upper | 256 | right auxiliary |
| 16 | right | 512 | left high beam |
| 32 | red right | 1024 | right high beam |
| | | 2048 | upper high beam |

### DimmerList: ... endDimmerList

`LoadFIZ_DimmerList()`, `readDimmerList()`. Keys `Cycle` (no) and `DefaultPos` (0). A row has three yes/no words: high beam,
dimmed, off. The rows are added after two positions every vehicle has: 0 usual, 1 dimmed. `ModernDimmer=yes` in `Switches:`
switches the use of the table on.

### CompressorList: ... endCL

`LoadFIZ_CompressorList()`, `readCompressorList()`. The programmer of the compressors, up to 8 rows, from position 1 on.

Keys: `Size` (0), `Wrap` (no), `Default` (1). A row has four numbers: whether the compressor may work (over 0.5), and the
multipliers of `CompressorSpeed`, `MinCP` and `MaxCP`.

### WiperList: ... endwl

`LoadFIZ_WiperList()`, `readWiperList()`, `physics/components/wipers.h`. Up to 16 rows.

| Key of the line | Default | Meaning |
| --- | --- | --- |
| `Size` | 0 | Number of positions |
| `Default` | 0 | Position at the start |
| `Angle` | 45 | Sweep [deg], turned the other way for every other wiper |
| `Angle1` to `Angle4` | `Angle` | Sweep of one wiper as given [deg] |
| `Drive` | `Electric` | `Pneumatic`; any other word is electric |
| `Control` | `Common` | `Single`: a switch for each wiper |
| `MinPress` | 0 | Pneumatic: least pressure of the main reservoir [bar] |
| `ReducerMax` | 0: none | Pressure after the reducer at the full setting [bar] |
| `ManualTime` | 1 | One stroke by hand [s], over 0 |
| `CabWipers` | 0 | Wipers at the glass of one cab, in a vehicle with two cabs |

A row has four numbers: the wipers which work, a sum (1, 2, 4, 8 and so on, cut to 0..255; with `Common` counted from the active
cab), the time of a stroke out or back, the wait parked before the next one and the wait at the far end, in seconds.

## Switches:

`LoadFIZ_Switches()`

| Key | Default | Meaning |
| --- | --- | --- |
| `Pantograph`, `Converter`, `TrainHeating` | | `Impulse` for a button in place of a switch, in any case |
| `MotorConnectors` | | `Toggle` for a switch in place of a button, in any case |
| `RelayResetButton1` to `RelayResetButton3` | 0 | Relays the button resets, a sum: 1 ground of the main circuit, 2 of the auxiliary one, 4 motor overload, 8 and 16 overload of the converters, 32 fans, 64 heating, 128 ED brake |
| `ModernDimmer` | no | See `DimmerList:` |
| `PantographPresets` | `0\|1\|3\|2` | Positions of the selector of the pantographs, a digit for each: 0 none, 1 the one at the active cab, 2 the other one, 3 both |

## AI: and TurboPos:

`LoadFIZ_AI()`, `LoadFIZ_TurboPos()`

| Key | Default | Meaning |
| --- | --- | --- |
| `Pantstate`, `ShuntPantstate` | 0 | Pantographs the computer driver uses in a train and in shunting |
| `IdlePantUp` | yes | It raises both when standing for long |
| `LocalBrakeAccFactor` | 1.05 | How it judges braking with the local brake |
| `TurboPos` of `TurboPos:` | 0 | Position of the controller from which the sound of the turbocharger plays |
