// ST44 (M62, Lugansk), the 14D40 engine: the physics of the book, E. Domanski, Z. Ozog, "Lokomotywy spalinowe serii ST44",
// WKiL 1984 (A), checked on the Internet (L), identified from its figures (I), the rest assumed (Z): docs/st44-physics.md.
// Replaces dynamic/pkp/st44_v2/st44.fiz.inc; the vehicles with the Kolomna 12CzN engine (st44-12xx.fiz.inc) are not this one.
Param. Category=train M=116500 Mred=16300 Vmax=100 PWR=1470 SandCap=600 Type=st44
Dimensions: L=17.55 H=4.615 W=2.95 Cx=0.9
// D 1.050 m new wheels, the base of the book's characteristics (A); AIM 6 x 749 kg m2: wheelset 210, rotor 25 x 4.533^2, pinion (Z)
// Ad - the base of a bogie 2 x 2.1 m (A), Bd - between the pivots 8.6 m (A), Rmin 75 m (A)
Wheels: D=1.05 AIM=4494 Tw=1.435 Axle=Co'Co' BearingType=Roll Ad=4.2 Bd=8.6 Rmin=75 AdhesionModel=Polach
// the adhesion of each wheelset by the law of Polach, its peak the design adhesion of the book: mu = 0.2539 + 0.2723/(3.567 + V),
// 380 kN standing, 316 kN at 12 km/h (fig. 1-2, I); wet 0.62 of it (Z); the load transfer at the couplers (1.05 m, A) and the pivots (0.75 m, Z)
Polach: DryMu0=0.341 DryKA=1.0 DryKS=0.4 DryA=0.4 DryB=0.6 WetMu0=0.211 WetKA=0.3 WetKS=0.1 WetA=0.4 WetB=0.2 SandMu0Add=0.10 CouplerHeight=1.05 PivotHeight=0.75 PivotBase=8.6 BogieBase=4.2 SpeedMuA=0.2539 SpeedMuB=0.2723 SpeedMuC=3.567
// Oerlikon: LSt1 4.1 bar, FD1 3.7 bar, no antiskid valve (A); 8 cylinders 8" (BCR 0.1016 m), stroke 90 mm, spring 1.26 kN (A),
// rigging 8.2 (L: the norm of the M62, 12 tf a wheelset), efficiency 0.95 (Z); 24 cast iron blocks (NBpA=4, A); main reservoirs 888 l (A),
// auxiliary reservoir 78 l (Z); the governor of the compressor 7.0/8.5 bar (A); KT-7 4.6 m3/min at 750 rpm from the shaft of the engine (A)
Brake: BrakeValve=LSt NBpA=4 MaxBP=4.1 MaxLBP=3.7 MaxASBP=0 BCN=8 BCR=0.1016 BCD=0.09 BCS=1.26 BCM=8.2 BRE=0.95 HiPP=5.0 LoPP=3.4 Vv=0.888 BVV=78 MinCP=7.0 MaxCP=8.5 CompressorSpeed=0.0767 CompressorPower=Main BM=P10-Bgu
BuffCoupl. CType=Screw kB=9200 DmaxB=0.15 FmaxB=740 kC=4800 DmaxC=0.15 FmaxC=780 beta=0.58 AllowedFlag=39 ControlType=ST44
Cntrl. BrakeSystem=Pneumatic BCPN=6 BrakeDelays=GP BrakeHandle=FV4a LocBrakeHandle=FD1 LocalBrake=PneumaticBrake ASB=No MCPN=15 SCPN=2 AutoRelay=Yes CoupledCtrl=No ManualBrake=Yes IniCDelay=0.5 SCDelay=0.1 OilStart=Automatic WaterStart=Battery ConverterStart=Automatic
-1 0.54 -1 15 Pneumatic
 0 0.50 -1 9 Pneumatic
 1 0.45 -1 9 Pneumatic
 2 0.41 -1 9 Pneumatic
 3 0.37 -1 9 Pneumatic
 4 0.34 -1 9 Pneumatic
 5 0.29 -1 9 Pneumatic
 6 0.00 -1 15 Pneumatic
// FV4a [MPa in the brake pipe]: running 0.50, first step 0.45, full 0.34, overcharge cut at 0.54, supplementary 0.29, emergency (A)

// the vigilance device: 50 s, 5.5 s to react, from 10 km/h; it brakes by the EPK valve and takes the excitation (KW) away (A)
Security: AwareSystem=Active,CabSignal AwareDelay=50 AwareMinSpeed=10 SoundSignalDelay=2.5 EmergencyBrakeDelay=3.0 MaxHoldTime=6 RadioStop=Yes

// the auxiliary generator WGT-275/120: 75 V, 160 A (A)
Light: Light=Generator LGeneratorEngine=ElectricSeriesMotor LMaxVoltage=75 LMaxCurrent=160
Clima: HMaxVoltage=3000 Heating=Generator HGeneratorEngine=Main HGeneratorMinRPM=400 HGeneratorMinVoltage=2400 HGeneratorMaxRPM=750 HGeneratorMaxVoltage=3300

// the engine 14D40 and its governor: 400 + MR1 50, MR2 100, MR3 200, MR4 -25 rpm by the position (A); isodromic, the rack through a servo
// (Z: gain, Ti, servo); the moments of the engine by DieselFullLoad (the model of the engine, I: 25 kg/h idling, 215 g/kWh at 1470 kW, A);
// the turbochargers 2.5 s (Z), the boost 100 kPa at full load (A). The generator and the engine's own needs by their power at the shaft:
// GeneratorEff=1, AuxiliaryPower=0, the needs from OwnNeedsCubicPower (fans of the motors 2 x 11, of the generator 8.8, water pumps 22 kW, A)
// and OwnNeedsLinearPower (A-706A, WS-652), the compressor 40.5 kW loaded (A) and 15 % light (Z), the fan of the radiators by the cooling.
// The starter: the generator as a series motor on the battery 32TN-450 (A): 1850 A at once, 400-800 A after 5-8 s (A, p. 330; I)
// The protections (A): RDM2 0.22 MPa no excitation, TRW 93 / TRM 73 C the load off, 872 rpm the engine stopped; RDW the excitation off
// under 3.0 bar of the brake pipe, back over 4.5 (A). Without a current relay: the selective node limits the current (6200 A, A: 6000 A)
Engine: EngineType=DieselElectric Trans=15:68 TransEff=0.975 Volt=570 WindingRes=0.00727 nmax=38.17 Ftmax=383027 Flat=0 Vhyp=14.0 Vadd=1.8 Cr=1.062 RelayType=1 ShuntResistanceOn=0.2116|0.2509 ShuntResistanceOff=0.098|0.1067 ShuntResistanceDelay=1.0 AIM=1.0 RPMDecRate=1.0 DieselTorqueModel=Yes EngineInertia=520 GovernorGain=24.2 GovernorTi=25 RackTime=0.15 GeneratorEff=1.0 AuxiliaryPower=0 TurboTime=2.5 BoostRatio=0.493 CrankingRpm=85 CrankingTime=1.0 SmokeDelay=6.0 StarterFluxA=5.12 StarterFluxB=700 StarterRes=0.0349 StarterBatteryEmf=66 CrankingMoment=2120 CrankingOilFactor=0.008 OwnNeedsCubicPower=52.8 OwnNeedsLinearPower=5.5 OwnNeedsCompressorPower=40.5 OwnNeedsCompressorLightShare=0.15 OilExcitationPressure=0.22 LoadSheddingWaterTemperature=93 LoadSheddingOilTemperature=73 EngineOverspeedRpm=872 PressureSwitchBrakeCylinder=No PressureSwitchOff=3.0 PressureSwitchOn=4.5 PressureSwitchExcitation=Yes FuelSFC=215 FuelIdle=25 CoolingModel=HeatBalance WaterAuxCircuit=Yes WaterShutters=Yes WaterAuxShutters=Yes WaterCoolingTemperature=85 WaterCoolingOffTemperature=75 WaterAuxCoolingTemperature=70 WaterAuxCoolingOffTemperature=65 WaterMaxTemperature=93 WaterAuxMaxTemperature=73 WaterMinTemperature=8 OilMinTemperature=15 OilMaxTemperature=73 WaterCoolingFanSpeed=1.86 OilMinPressure=0.16 OilMaxPressure=0.62 HeaterMinTemperature=50 HeaterMaxTemperature=80

// the excitation (ch. 6, 7, 11): the selective node r = 0.0926 V/A, c = 0.717 (figs. 5-5, 11-9, I); the setting s = -182.9 + 1.0095 n V
// from position 4 (I), the regulating winding 18.7 % of it with the core of ID in (I), ID 6 s for its stroke (Z); AW-3A 0.5-8.5 A (A),
// its gain and the transformer TS (Z, set for a stable loop); the exciter W-600: 188 and 140 turns, 1.3 A demagnetising, 1806 rpm at 750 (A),
// its magnetisation (Z); the field of GP-312 1.2 ohm, 0.9 s (Z), 110 A at 570 V (A), its electromotive force (Z through the point of A);
// the emergency excitation: 30 V on positions 1-2 and 3600 A / 325 V on 15 (A) by the magnetising current (I)
DEExcitation: SelectiveExcitation=Yes CurrentRatio=0.0926 Slope=0.717 SettingA=-182.9 SettingB=1.0095 SettingFromPosition=4 RegulatingShare=0.187 RegulatorFromPosition=4 RegulatorTime=6.0 RegulatorDeadBand=0.01 AmplistatMin=0.5 AmplistatMax=8.5 AmplistatBias=4.25 AmplistatGain=0.25 AmplistatTime=0.15 StabilisingGain=0.12 StabilisingTime=0.3 MagnetisingTurns=188 DemagnetisingTurns=140 DemagnetisingCurrent=1.3 ExciterEmf=240 ExciterAT=1200 ExciterRpm=1800 ExciterRatio=2.408 ExciterRes=0.08 GenFieldRes=1.2 GenFieldTimeConst=0.9 EmfA=687.5 EmfB=120 EmfC=0.8 GenRpm=750 EmergencyLow=1.0 EmergencyHigh=4.6 EmergencyLowPositions=2
// the six motors ED-107/ED-118 each on its own branch (ch. 5): the magnetisation at full field from fig. 5-9 (I, rms 0.4 %); the fields
// shunted by the book's resistors, 0.023 ohm, then 0.011 ohm in parallel with it (A): 0.61 and 0.34 of the current with the field hot
// (R-05; the shunted curves of fig. 5-9 would give 0.486 and 0.281, not consistent with the rest of that figure); resistances at 15 C (L);
// 4.5 mH (Z); 5.4 kW of iron and mechanical losses a motor (I, fig. 5-9); the generator 1.9 mohm (Z);
// the slip relays BB303 between the motors 1-2, 3-4, 5-6: 2.7 V of the bridge, back at 0.85 of it (A)
DEMotors: FluxA=4.4895 FluxB=250.2 FluxC=0.003474 ShuntRes=0.023|0.00744 ArmatureRes=0.02112 FieldRes=0.0105 Inductance=0.0045 BrushDrop=2.0 ConstantLoss=5400 MinLossRpm=300 GenArmatureRes=0.0019 GenBrushDrop=2.0 GenConstantLoss=30000 GenRatedRpm=750 MotorHeatCapacity=499100 MotorHeatTime=3600 GenHeatCapacity=1021200 GenHeatConductance=1600 SlipRelayVoltage=2.7 SlipRelayReturn=0.85
// the two water circuits (ch. 3): 950 l of water, 800 kg of oil, pumps 75 m3/h, oil 930 l/min (A); the fan 1600 mm, 1395 rpm at 750,
// 64.4 kW (A), the shutters and its full speed: water 75/85, oil 65/70 C (A); the radiators, the exchanger, the air 40 m3/s and the shares
// of the heat (Z, I: working on position 15 at +40 C the oil stays at 71 C, under the 73 of TRM)
Cooling: WaterShare=0.25 OilShare=0.14 FuelHeat=42.7e6 EngineCapacity=4.49e6 OilCapacity=2.2e6 OilWaterCapacity=1.59e6 EngineRadiator=30000 OilRadiator=40000 Exchanger=60000 WaterFlow=20.8 OilFlow=13.6 FanFlow=40 NaturalFlow=1.5 RamFlow=0.3 FanRpm=1395 FanPower=64.4 FanTime=4 RatedRpm=750 WaterShutterTemperature=75 WaterFanFullTemperature=85 OilShutterTemperature=65 OilFanFullTemperature=70 ShutterHysteresis=5 EngineLoss=150 OilLoss=50

// the position, the setting of the amplistat under position 4 [V] (I, by table 11-2), the shaft power the load regulator holds [kW]
// (table 11-2 on the locomotive / the efficiency of the generator + the needs then, I), and on five motors (1075 kW of the generator, A)
// position 15: the rated 1470 kW of the 14D40 less the 14.8 kW the exhaust silencer of the locomotive costs (A, p. 91, 150, 401)
DEExcitationSettings:
1 147.5 153.5 138.2
2 224.0 313.6 278.4
3 245.8 376.2 333.6
4 0 521.6 461.1
5 0 597.7 528.2
6 0 648.2 573.1
7 0 727.7 643.3
8 0 777.4 687.6
9 0 868.4 768.0
10 0 936.0 828.0
11 0 1011.2 894.8
12 0 1096.4 970.4
13 0 1160.0 1027.2
14 0 1285.7 1138.3
15 0 1455.2 1274.7
END-DXS

// the engine at full fuel: rpm, the net moment with the boost settled, that without the turbochargers (Roots only), the friction with the
// Roots blower [N m] (the model of the engine, I)
DieselFullLoad:
150 11113 9537 2538
200 11743 9644 2563
250 12431 9785 2593
300 13564 9960 2629
350 14600 10168 2673
400 15537 10409 2724
450 16375 10684 2783
500 17115 10992 2851
550 17758 11334 2929
600 18310 11709 3017
650 18773 12145 3116
700 19153 12902 3226
750 19456 13643 3349
800 19685 14358 3484
END-DFL

// for a build without DEExcitation: the motors by their moment and the shunting by the speed, 35 and 50 km/h (A)
MotorParamTable:
0 8.8973 156.7 1395 70.469 35 0
1 7.6198 238.4 1817 125.168 50 27
2 7.1427 371.4 3097 209.258 999 40
END-MPT

// RPM by the solenoids MR1-MR4 (A); the power of the generator, the voltage and the current limits of the selective node (I)
WWList: Size=15
400 0 0 0
400 122 148 1593
425 266 224 2420
450 319 246 2655
475 445 297 3204
500 520 322 3476
525 564 347 3749
550 641 372 4022
575 680 398 4294
600 756 423 4567
625 819 448 4839
650 884 473 5112
675 954 499 5385
700 993 524 5657
725 1104 549 5930
750 1242 574 6202
END-WWL
