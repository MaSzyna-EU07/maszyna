# Findings to be filed as issues

As of 02.12.2026. Split out of the design of the world format (`docs/world-format-eu07.md`, #516), where it was appendix A.

Bugs in the code and in the game data found while writing this document. They are not design, and here they would go out of date, so
each is to be filed: an issue in this repository for the code, a ticket for the SVN for the data. Once filed, the entry here is
replaced by a link. None is filed yet. Read on `staging` at `cabd53a01` (code) and on the pctga working copy (data).

## 1. The code

A fix changes behaviour, so its PR has to say so.

- **Spring brake:** the keys `ValveOnArea` and `ValveOffArea` from `.fiz` go into swapped fields (the spring brake section of
  `physics/components/fizsections.cpp`; on `staging` the swap is noted in a comment at `valveOffArea` in `physics/components/braking.h`).
  Checked in pctga: all 261 vehicles with this section have both values equal, so today the swap has no effect, and the fix is safe.
- **`PF1`** (`physics/brakes.cpp`): the soft clip condition `sg < DPS` lies inside `sg > 0.5` and can't be met. The LSt flows oscillate
  around the equilibrium and never reach zero, which also blocks sleep.
- **ED/EP blending:** a division by zero when all vehicles are saturated (`physics::ConsistBrakeBlending::DistributeForces`,
  `przek / (np - nPrzekrF)`). Today without effect, as the result isn't added, but to be guarded.
- **The speed of the braking signal** in the pipe depends on the step, and the step on FPS. A fixed step of 10 ms fixes it.

## 2. Vehicle data (`.fiz`)

| File | What is wrong | Effect in the game |
| --- | --- | --- |
| `pkp/t448p_v2/t448.fiz.inc`, `cd/t478_12_v1/749.fiz.inc`, `749_tlumik.fiz.inc` | the `Clima:` section glued to the `Light:` line (`LMaxCurrent=227.8Clima: …`) | the settings of the heating generator (H\*) read as part of `Light:` and skipped; 52 vehicles through includes |
| `pkp/21xm_v1/218ma_b*.fiz`, `pkp/sa134_v1/218m*_b.fiz` (7) | `BuffCoupl2. CType=Screw` without spring parameters | a coupler with zero stiffness and travel; with the physical coupler model NaN is possible (an inference from the code, not tested) |
| `pkp/ew58_v1/ew58-sb.fiz` | `BuffCoupl1.` without `CType` | the front coupler as no coupler, springs not rescaled (kB = 4200 instead of 4.2·10⁶) |
| `pkp/eu04_v1/eu04-01.fiz`, `-04`, `-24` | `BrakeDelays=GPRR … BrakeDelays=GPR`; the first counts, and is unknown | brake settings = 0 |
| `river/zaglowka/zaglowka.fiz` | `CType=bare` in lower case | no coupler |
| `pkp/en57al_v1/*_s.fiz` and others | sections repeated with different content (Engine, Switches, Circuit, Clima) | the last copy counts |
| various | keys the loader doesn't know: `fcfuh` (22, impulse), `InactivaCabEmergencyBrake` (112), `type=` in lower case (6), `Comressor`, `DoorClosexDelay` | the setting skipped |
| `pkp/pt31_v1/pt31.fiz` and 2 others | a `Steam:` section, which the loader doesn't have | skipped |
| 19 vehicles `ESt4HBG300*` | a valve name outside the map, the enum falls back to `ESt3` | the valve itself is built right; code checking for `ESt4` sees ESt3 (an inference, not checked) |

## 3. Scenery data

The compiler should log these; a fix is an SVN commit after consent.

- `baltyk/mod/nowa_roslinnosc.scm`: the number `239906.00` once as the x of grass (line 186), once as the height of a tree (line
  20165), that is 240 km up. Almost surely a typo; the same file has `2399.95`.
- `braniewo_szeroki.scn:24`: `terrain nmt/nmt100_warmaz_ter.scm`, while the disk has `.txtf`, so the terrain is silently skipped.
- `linia053/scenariusz_os/l053_posers_debicawschod.scm`: 17 events of type `0`.
- `linia61/l61_tory.scm:46585`: a track of length `-118416.73`.
- `linia053_wrzosy/scm_wrzosy/9-flora.scm`: trees at height 0 in the corners of the area (e.g. `31374.7 0 -103064`).
- 20 missing files in 227 includes, e.g. `kolejowe/barak-wsk.inc`, `6-9-9/l41594.inc`.
- `td/drogi.scm`: a placeholder georeference `//$g EU07-424 0 0`.
