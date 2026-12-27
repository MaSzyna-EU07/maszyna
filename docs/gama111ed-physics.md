# Pesa Gama 111Ed: an electric locomotive with a last mile genset

The data are in [`docs/gama111ed_v1/gama111ed.fiz`](gama111ed_v1/gama111ed.fiz). The game has no model of this vehicle, so the
file is a proposal for the day it gets one; `tests/unit/test_gama111ed.cpp` reads that very file through the parser of the game.

## The source

The presentation of the maker (PESA, 22 slides, 14 December 2015). Used of it: slides 5, 10, 12 to 16 and 18 (the layout, the
technical data), 19 (the tractive force from the catenary and the resistance of the train; the curves are vectors, read as such)
and 20 (the same from the genset, a raster of 0.34 kN and 0.026 km/h a pixel). **No physics file of the game was a source.**
The one exception is the spring brake, whose numbers are those of the BR 285 (`docs/br285_v1/br285.fiz` of the branch
feat/br285-physics), an assumption. The numbers of the air brake (`Brake:`) are assumed and have no source: of the BR 285, a
vehicle of a like mass and like discs, only the cylinder pressures come, 2.55 bar in P and 3.60 bar in R (`MaxBP`, `RM`); its
valve and the rest of its line are different.
The comment over each line of the `.fiz` says where its numbers come from; what is marked Z is assumed.

The slides disagree with themselves here and there. The 5600 kW of slide 18 are the four motors of 1400 kW; the chart of slide
19 gives 5262 kW at the wheels, and the file follows the chart. "7 %" for a train of 3200 t (slide 15) can only be 7 per mille.

## What the game does against the charts

| | the maker | the test allows |
|---|---|---|
| catenary, 0 to 158 km/h, 8 points | 300 kN at the start, 270.7 kN at 70 km/h, 120.0 kN at 158 km/h | 1 % |
| genset, 1 to 39 km/h, 11 points | 300 kN to 2 km/h, then 170 kW at the wheels | 3 % |
| genset over 40 km/h | no curve | no force |

The force is measured with the speed held and the wheels kept from slipping: 300 kN of 80 t need an adhesion of 0.38.

## The keys it needs

- `GensetVmax=40` (`Power:`), the end of the curve of slide 20: no traction over that speed on the genset. New, see
  `physics/components/tractioncut.h`.
- `GensetHeating=Yes` (`Power:`): the heating of the train takes its power of the 370 kW before the traction does. New.
- `GensetTakeover=Yes` (`AI:`): the AI goes on with the genset by itself where the wire gives no voltage. New.
- The rest of the genset (`GensetPower`, ...) and of the drive is as any vehicle's.

On the genset the heating is served before the traction, so the 170 kW hold with the heating off.

## Assumed, and what it does

- `GensetPower`: 400 kW of the engine by the efficiencies of the alternator and the rectifier; `GensetPmaxRatio` is then what
  gives the 170 kW of slide 20, so a wrong efficiency changes the fuel, not the force.
- The voltage and the revolutions of the genset, its start (8 s) and speeding up (3 s): the force in the first seconds.
- The gear 22:98, the inverter and the motor: the currents shown, not the force.
- The electrodynamic brake but for its 150 kN, the whole air brake and the spring brake (see The source), the couplings, the masses of the rotating parts.
- Not in the simulator: the supercapacitor of slide 15 and the HEPOS brake, for want of data.
