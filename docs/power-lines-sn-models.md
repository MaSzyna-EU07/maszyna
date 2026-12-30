# Power lines, SN: the 15 kV pole models of the game's pack

The game's data has ready models of the poles of 15 kV lines: `models/elektryczne/slupy_sn/` (25 `.e3d` files) with the
files `scenery/elektryczne/slupy_sn/*.inc` and the textures `textures/elektryczne/slupy_sn/`. The power line tool of the
editor (Ctrl+Shift+F7, page SN) doesn't know them: it puts up a spun pole E of the catalogue `data/powerline_catalog.txt`
with one crossarm, `SN-flat`, whose dimensions are estimated.

This document says what the models hold, what the editor would need to use them, and what would have to be put right in
the pack itself. It changes nothing in the code or the data. The state of the pack: files of 28.06.2026, the Steam release.

The author of the models and their licence aren't given anywhere with the files.

## What the pack holds

Each model is one mesh a level of detail (`slup_lod0` … `slup_lod3`, 2 to 4 levels), with no separate sub-models of the
pole, the crossarm and the insulators. The ground is at y = 0, and the part of the pole under the ground is modelled. The
textures are three atlases: `slupy_sn_bet_atlas`, `slupy_sn_bet_atlas_2`, `slupy_sn_drew_atlas`.

The `.inc` files hold the fixing points of the conductors in a comment (entries for druty.exe): three points a side, one
a phase. The column "sides" below says how many such sets a pole has.

| Model (`slup_15kv_…`) | Pole, layout of the conductors | Duty | Sides | Height of the fixings, m | Triangles (lod0) |
| --- | --- | --- | --- | --- | --- |
| `bet_+_przel` | concrete, triangle | suspension | 1 | 11.82–13.47 | 4 622 |
| `bet_+_nar` | concrete, triangle | angle, A-frame | 1 | 10.39–12.23 | 9 056 |
| `bet_+_odciag` | concrete, triangle | with a stay | 1 | 11.46–14.14 | 3 998 |
| `bet_+_odp` | concrete, triangle | tension | 2 | 10.92–12.85 | 6 442 |
| `bet_+_odl` | concrete, triangle | with a disconnector | 2 | 11.39–13.43 | 10 646 |
| `bet_+_odpzej` | concrete, triangle | tension, the line going down to the ground | 1 | 10.94–12.87 | 7 579 |
| `bet_+_odejscie` | concrete, triangle | A-frame with a branch | 2 (main line, branch) | 11.40–14.66 | 7 066 |
| `bet_+_odpnar_90_l` | concrete, triangle | tension angle 90°, to the left | 2 | 10.85–14.31 | 11 894 |
| `bet_+_odpnar_90_p` | concrete, triangle | tension angle 90°, to the right | 2 | 10.86–14.32 | 11 894 |
| `bet_+_odpnar_90_p_+_odejscie` | concrete, triangle | the same, with a way out straight on | 3 | 10.86–14.32 | 17 016 |
| `bet_lesny` | concrete, vertical | suspension, of the forest type | 1 | 11.39–13.86 | 3 562 |
| `bet_t_przel` | concrete, flat | suspension | 1 | 12.29 | 4 872 |
| `bet_t_nar` | concrete, flat | angle | 1 | 12.23 | 7 638 |
| `bet_t_odp` | concrete, flat | tension | 2 | see "Faults" | 10 772 |
| `bet_t_odl` | concrete, flat | with a disconnector | 2 | 10.58 | 15 280 |
| `bet_t_odpnar` | concrete, flat | tension angle | 2 | 12.21–12.27 | 12 314 |
| `bet_t_odejscie` | concrete, flat | A-frame with a branch | 2 (main line, branch) | 8.61–10.08 | 11 306 |
| `bet_t_trafo_stsa-20_100` | concrete, flat | pole-mounted transformer station STSa-20/100 | 1 SN + 4 points of 0.4 kV | 11.69 (SN), 8.34–9.09 (nN) | 18 018 |
| `drew_+_przel` | wood, triangle | suspension | 1 | 10.31–12.81 | 3 282 |
| `drew_+_przel_mocny` | wood, triangle | suspension, strong | 1 | 10.39–12.15 | 4 340 |
| `drew_i_przel` | wood, vertical | suspension | 1 | 10.31–13.06 | 3 172 |
| `drew_+_nar` | wood, triangle | angle, A-frame | 1 | 10.23–12.62 | 6 850 |
| `drew_+_odp` | wood, triangle | tension | 1 | 10.44–13.38 | 8 572 |
| `drew_+_odp_wask` | wood, triangle | tension, narrow | 1 | 10.28–13.19 | 8 076 |
| `drew_+_odejscie` | wood, triangle | A-frame with a branch | 2 (main line, branch) | 9.27–12.62 | 12 182 |

The duties are those of the names of the files and of the comments in the `.inc` files (przelotowy, narożny, odporowy,
odporowo-narożny, z odłącznikiem, z odejściem, z odciągiem).

### The fixing points and the mesh

A point `a b h` of an `.inc` file lies at (−a, h, b) in the axes of the model. The points of all 25 files, converted so,
were compared with the vertices of `slup_lod0`: in 24 models every point lies on the mesh to within a centimetre, in
`bet_t_odp` they don't (below).

## What the editor would need

The models can't be put together with the poles and the fittings of the catalogue: the pole, the crossarm and the
insulators are one mesh. They can be put up whole, as a pole of a model with a list of its fixing points.

- **A new kind of catalogue entry**: the model, the voltage, the duty of the pole, the axis of the line, the fixing points
  of each side. The catalogue beside the models (`models/<set>/powerline_catalog.txt`) reads only `source` and `luminaire`
  entries now, and the `powerpole` entry of a scenery has no family for a ready model.
- **The axis of the line for each model.** In `bet_t_przel` the line runs along the z axis of the model, in `bet_t_nar`
  along x.
- **Strength.** The tool checks that a pole bears the pull of its span, with the force of the catalogue. The models give
  none, nor the type or the length of their poles. Such poles would carry a `check=` mark until someone says which poles of
  an album they stand for.
- **The angle.** The tension angle poles have 90° in the mesh; they make no other angle.
- **Branches and the transformer station** need a line that branches and a way from SN to nN. The 0.4 kV way out of the
  station is four separate conductors, while the nN line of the tool is an AsXSn bundle fixed at one point.

## Faults in the pack

- `slup_15kv_bet_t_odp.inc`: the fixing points are those of `slup_15kv_bet_t_odl.inc`, and miss the mesh of `bet_t_odp`
  by 1.3 m.
- `slup_15kv_bet_+_odpnar_90_p_+_odejscie.e3d`: the texture is named `textures/elektryczne/slupy_sn/slupy_sn_bet_atlas_2`,
  in the other 24 models without the leading `textures/`. Whether the game loads it wasn't checked.
- The `.inc` files name `.t3d` models, the pack has `.e3d` only.
- The entries for druty.exe in `…_odpnar_90_p_+_odejscie.inc` carry the file name `…_odpnar_90_p.inc`, and those of the
  transformer station a name with `STSa` in capitals.
- The comment in `slup_15kv_bet_+_odciag.inc` describes an A-frame angle pole (the same text as in `bet_+_nar`).

## What wasn't checked

- The models weren't seen in the game or rendered. The description comes from the meshes, the names of the files and the
  comments in the `.inc` files.
- The dimensions weren't compared with any album of SN lines: neither the heights of the fixings (8.6 to 14.7 m above the
  ground) nor the spacing of the phases (in the flat suspension layout the outer phases 2.3 m from the axis).
- Which sceneries of the pack use these poles wasn't checked.
