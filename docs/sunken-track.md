# Track sunk into the ground

A proposal to discuss. Nothing here is implemented on `staging`. The questions are in section 7; answer them by their numbers in the
pull request.

## 1. What it should look like

A neglected siding, a forest or a narrow-gauge line:

- the ground has come up between the rails and beside them, so only the head and a part of the web of the rail stick out;
- the sleepers are nearly buried. Their tops still show **slightly**, as a row of faint ridges, some more than others;
- there is no ballast prism. The soil and the leaves on the track go over into the ground beside it with no shoulder and no straight edge.

![Cross-sections of a track on ballast and of a sunk one](sunken-track.svg)

### On real lines

What is seen there, and what it takes:

| Seen | What it takes |
| --- | --- |
| The depth differs between the two rails, not only along the track | Values and patches of each side by itself (section 4) |
| The rails vanish and come back | The scale goes on past the top of the rail (section 4) |
| Heads level with the ground, a groove along each | The groove (section 4) |
| Kinks at the joints, a wavy line | On `staging` already: `uneven`, with its dip at the joints |
| Rusty or shiny rails | The author's choice of the texture of the rails, as today |
| Another soil between the rails than outside | One texture for the whole ballast today; Q12 |
| Plants in a row along the foot of the rail | Not in this proposal |

The tufts of grass by the rails are a subject of their own and aren't a part of this.

## 2. How the ballast is drawn now

`TTrack::create_track_bed_profile()` (`world/Track.cpp`) makes a cross-section of 5 points: two at the foot, two at the edges of the
top and one in the middle. `TSegment::RenderLoft()` draws it along the track.

- The top lies at the foot of the rail, 0.18 m under its head, or lower where 3D sleepers are laid (by 0.06 m, `bed_drop`).
- `height`, `width` and `slope` of the track shape only what is outside the rails.
- The surface is flat across and along the track, so the edge with the ground is a straight line.

What is on `staging` already and is close to this:

| What | What it gives | What it lacks here |
| --- | --- | --- |
| The last number of `sleepermodel` | Moves the whole ballast up or down | Only with `sleepermodel`; the foot moves too, the surface stays flat |
| Ramps at the joints (#1213) | Ballasts of different heights meet over 30 degrees | Works along the track only. Can be used here as it is |
| `blendballast` (#1213 for `pbr_parallax`) | The texture fades into that of the next track | Not into the ground beside the track |
| Track presets of the editor | A saved set of properties put on other tracks | Made by each user for themselves; none come with the editor |
| Verge tool of the editor | Zones of ground and plants beside the track bed | Starts at the edge of the bed, doesn't touch the bed itself |

Textures of soil with leaves are in the game data already (`ground02`, `ground07`), so a first version needs nothing new in the SVN.

## 3. Ways to do it

**A. The shape of the ballast.** The top of the cross-section is raised over the foot of the rail, the strip is cut into a finer mesh,
and its surface goes up and down by a few centimetres. Sleepers laid as models then show through where the ground is lower.
It works the same in both renderers with no change to the shaders.

**B. The material.** The ballast stays as it is and a shader blends the texture of the ground into it, by a mask or by height.
The edge gets soft, but the rails and the sleepers don't look sunk from close by, as nothing covers them. It needs the texture of the
ground beside the track, which the track doesn't know, and there are only 8 texture units for a material.

**C. The terrain.** The ground itself is raised over the sleepers and the ballast isn't drawn. The edge disappears completely, but it
works only on terrain made for it, and the grid of the terrain is too coarse for a groove by the rail.

**Proposed: A first.** B can come later for the edge alone. C stays possible for authors who want it, by hand.

## 4. Proposal in detail

### The scenery format

A new optional attribute of a plain track:

```
sunken <between>[;<left>;<right>[;<patches>]]
```

- `between`, `left`, `right`: how far the ground has come up between the rails, and outside the left and the right one, looking from the
  first point of the track to the second. `0` is the ballast as today, `1` is level with the top of the rail, and above `1`, up to
  `1.3`, the ground covers the rails, by some 7 cm at the most.
- One number alone is for all three, so the usual case stays short: `sunken 0.25`.
- `patches`, `0` to `1`: how much the depth changes along the track, in waves of some 10 to 30 m, each side by itself. `0`, the
  default: the same all along.

By calculation the sleepers laid as models should just show at about `0.25`; this has to be checked on screenshots. As with `uneven`,
the values with semicolons are one word.

### Degrees and variations

![Eight ways a track can lie in the ground](sunken-track-variants.svg)

The degrees differ only by how deep the track lies:

| Degree | sunken | What shows |
| --- | --- | --- |
| Fouled ballast | 0.1 | The sleepers whole, the gaps between them filled |
| The sleepers just show | 0.25 | Faint ridges of the sleepers, the rails whole |
| The sleepers covered | 0.5 | Only the rails, about two thirds of their height |
| The heads stick out | 0.75 | The heads of the rails and a little of the web |
| Level with the heads | 1 | The tops of the heads, with a groove along each |
| Covered | 1.2 | Nothing, until a train goes over it |

The variations differ by where the ground has come up:

| Variation | sunken | Where it is met |
| --- | --- | --- |
| Filled between the rails | 0.4;0;0 | People walk or carts drive along the track; the shoulders are still ballast |
| Worn hollow | 0.1;0.4;0.4 | The middle trodden or washed out, the ground higher outside |
| Higher on one side | 0.25;0.25;0.45 | A path along the track, or soil washed down from a slope |
| One rail gone | 0.8;1.2;0.4 | Soil and grass creeping in from one side |
| In patches | 0.3;0.3;0.3;0.5 | The sleepers come out and go under again |
| Covered in patches | 0.9;0.9;0.9;0.6 | The rails themselves vanish and come back |

They combine: a hollow on a track sunk deep in patches is `0.5;0.8;0.8;0.6`.

### The grooves

Where the ground lies less than 55 mm under the top of the rail, the flanges would cut into it. There a groove is left along the inner
side of each rail, by itself, with nothing to set.

**Its shape comes from the structure gauge** (skrajnia budowli). The outline the editor has (`common_lower` in `editor/editorGauge.cpp`)
leaves the wheel a rectangle 58 mm wide and 38 mm deep, from the running edge of the rail. The groove has to hold all of it, down to its
bottom, and may only get wider upwards. The regulation in force (Dz.U. 2025 item 1105, § 36) says the same: it gives no figures of its own and
points to the gauge, as small as that allows.

The grooves in the roads (`world/RoadCrossing.h`) should take it from there too, so there is one source and the two go on into each other.
Today they are 67 mm wide at 14 mm under the top of the rail, but their sloped wall leaves only 49 mm at the depth of 38 mm. A steeper wall
holds both: 58 mm at the bottom and 67 mm at 14 mm. In sharp curves they are wider (75 and 80 mm), which stays.

A rail profile with a groove of its own (`ri60n`) doesn't need it.

At `1` the unevenness of the ground only goes down, so the heads stay clear.

### Covered, until a train goes over it

- Where the ground covers a rail, a strip of it over the head and the groove is made as pieces of its own, some 2 m long. As the wheels go
  over a piece, it is no longer drawn, and the head and the groove under it show. The mesh isn't made again during the ride.
- Which stretches the wheels went over is kept the way the snow on the tracks does it (`DrawnSnow`, #1564): by the wheels themselves,
  and saved with the simulation. The ground doesn't grow back until the scenery is loaded anew.
- The piece goes away under the first wheel, so the change is hidden by the vehicle. The edge of the cleared strip should be ragged, not cut
  with a ruler.
- The editor shows the track covered. It has to stay easy to find and select there, as nothing of it can be seen.
- It is only a picture. The train isn't slowed down, and it doesn't derail (Q11).

### Roads and models over the rails

A lot of this is on `staging` already (#506, #678). A road which the editor lays over a track (`node ... road` with the word
`crossing`) lies at the heads of the rails, cuts its own grooves, leaves room for the crossing panels and leads its lanes over the
heads. None of it knows of the ballast, which lies well under the road today. A track sunk by about `0.8` or more would bring the soil into the
grooves and over the panels.

| What crosses the rails | On `staging` | Proposed |
| --- | --- | --- |
| A road with `crossing`, the panels CBP | Cut along the rails | The ground keeps under them by itself, as at `sunken 0`, and comes up again within 1 m past their edge. The groove of the road goes on in that of the track |
| A model of slabs (`plyta_przejazdowa` and the like) | Known as a panel to a road with `crossing` only | The same, where the model is known as a panel |
| A road of an older scenery (`track road`, triangles) | Not cut, on purpose | Stays as it is. The author splits the track there and sets the piece to `0`, or lays the road anew in the editor |
| Paving along the rails: a street, a yard, a depot, a loading place | Nothing; made of models or triangles laid to the rails by hand | `sunken 1` with a texture of setts, concrete or asphalt: a paved track with grooves, with no model at all |
| Any other model lying over the rails: planks, a floor, a deck | Not cut | Not cut by itself. If it is needed, a mark the author puts on that one model (Q15) |
| Another track | The rails are cut at each other | Left out at first: the two beds would lie in one place |

**Paving along the rails** is the largest gain here, as it comes with the grooves for nothing. Its limits: the pattern of the texture runs along
the track, and the edge has to be fitted to the paving beside it.

Other models aren't cut by themselves for a reason: one model stands in many places, and the program can't tell a floor over the rails
from a bridge, a vehicle or a buffer stop.

### The shape

- The ground can lie at another height on each side of a rail; the rail itself hides the step. This takes more points in the
  cross-section than the 5 of today, and the ramps of #1213, written for 5, have to take them too.
- The foot of the ballast doesn't move, so what the author fitted to the terrain still fits.
- The unevenness is up to 3.5 cm either way, worked out from the place in the world, so it is the same at every load. It fades out over
  the last metre before each end of the track, so joined tracks meet.
- Where a sunk track joins one which isn't, the ramps of #1213 lead one into the other. A gentler change is made with a few tracks
  of growing values.

### Ready shapes in the editor

A list in "Shape of the trackbed" which sets `height`, `width`, `slope` and `sunken` at once. The numbers are a starting point:

| Name | height | width | slope | sunken |
| --- | --- | --- | --- | --- |
| Full ballast | 0.6 | 0.9 | 0.9 | 0 |
| Low ballast | 0.2 | 0.5 | 1.1 | 0 |
| Fouled ballast | 0.2 | 0.5 | 1.1 | 0.1 |
| Sunk, the sleepers show | 0.2 | 0.6 | 1.1 | 0.25 |
| Sunk, the sleepers covered | 0.2 | 0.6 | 1.1 | 0.5 |
| Level with the heads, grooves | 0.2 | 0.6 | 1.1 | 1 |
| Covered, a train uncovers it | 0.2 | 0.6 | 1.1 | 1.2 |
| Filled between the rails | 0.2 | 0.5 | 1.1 | 0.4;0;0 |
| Worn hollow | 0.2 | 0.6 | 1.1 | 0.1;0.4;0.4 |
| Path on the right | 0.2 | 1.2 | 1.1 | 0.25;0.25;0.45 |
| One rail gone | 0.2 | 0.6 | 1.1 | 0.8;1.2;0.4 |

After choosing one, the sliders (between, left, right, patches) change it further. A shape of the author's own can be kept as a track
preset, which the editor has already.

The file gets the plain numbers, not the name of the shape, so changing the list later doesn't change any scenery. The texture of the
ballast stays the author's choice.

## 5. What it touches

- **The ground beside the track.** This matters most for the result. The editor lowers the terrain to the foot of the ballast
  ("Formation under the ballast of the track"), so a sunk track would lie on a low bank of soil. For it to look sunk, the ground beside it
  has to reach about the tops of the sleepers (Q4).
- **Sleepers.** They show only where they are models (`sleepermodel`, `sleepers3d`). On a track with sleepers painted on the texture the
  picture just comes up with the ground, and a plain soil texture shows no sleepers at all (Q3).
- **Switches** have moving blades which need room (section 8). Turntables are left out.
- **Unevenness, cant, buckling.** The bed is drawn by the same code, so it should follow them; to be checked.
- **Lying snow.** How it looks on a raised bed has to be checked.
- **Roads over the rails.** See section 4. The ground has to be made after the roads and the panels are known, or again once they are.
- **Physics.** Nothing changes. Rolling resistance or a speed limit stay with the author.

## 6. Compatibility and cost

- A scenery without `sunken` is drawn as before, so there is no switch in `eu07.ini`.
- A release without this feature logs `Bad track: unknown property` and draws the ordinary ballast.
- **The binary form of the sceneries** (`docs/world-format-eu07.md`) needs care, as it is typed. An attribute the build doesn't know is left out of the record of
  the track as it is written, and kept only as a comment. A record with a keyword the reader doesn't know is refused, **and the whole
  package with it**. So `sunken` isn't added to the 33 keywords of the attributes. It comes in as optional fields of a new layout of the track
  record, `Since(2)`, all four values at once so the layout is raised only once. A track without them is written in the old layout,
  byte for byte as before, and older builds read it. A package with a sunk track is refused by an older build as newer than it reads, with
  the reason in the log.
- The finer mesh costs vertices. With cells of 0.4 m by 0.25 m and the low ballast above, it is about 110 vertices for a metre of track, or
  11 thousand for 100 m; up to about 170 for a metre with the grooves. This is a calculation, not a measurement. The pieces a train
  uncovers cost draw calls on top, which has to be measured. Only sunk tracks pay it. If a large station shows a
  difference, the tracks far from the camera can go back to the simple strip.

## 7. Questions

Each has the answer proposed now.

- **Q1. The way.** Shape (A), material (B), terrain (C) or a mix? *Proposed: A, then B for the edge if A isn't enough.*
- **Q2. The values.** Shares, `1` being the top of the rail, or centimetres over the foot of the rail? A share fits every rail profile; centimetres are
  easier to match with a photo. *Proposed: the shares.*
- **Q3. Sleepers without models.** Should the program make faint ridges every sleeper spacing where a track has no sleeper models, or is
  laying the models up to the author? *Proposed: up to the author.*
- **Q4. The ground beside the track.** Should the formation tool of the editor bring the terrain up beside a sunk track by itself?
  *Proposed: yes, as a second step.*
- **Q5. Ready shapes.** A fixed list in the editor, or cross-sections in files, as the rail profiles are
  (`models/tory/railprofile_*.txt`)? Files let authors add shapes of their own, but they are a new format to keep. *Proposed: the list first.*
- **Q6. Switches.** Is one depth for a whole switch enough, with the ballast as today at the blades (section 8)? *Proposed: yes.*
- **Q7. The edge.** Is an uneven but sharp edge with the ground enough, or does it have to fade? *Proposed: judge it on screenshots of A.*
- **Q8. Variations.** Are separate values for the middle and the sides, and the patches, worth having, or is one depth enough? It has to be
  settled before the first version, as it decides how the attribute is written. *Proposed: all four values in the format, the last three
  optional.*
- **Q9. Which ones.** Is a variation met on real lines missing from the tables in section 4, or is one of them of no use? Photos help most.
- **Q10. The groove.** Made by itself wherever the ground is that high, or something to switch on? *Proposed: by itself, its shape from the
  structure gauge.*
- **Q11. Uncovering.** Is a covered track which a train uncovers worth its cost, and should it do more than look so: hold the train back,
  as `physics.snow` does, or raise dust? *Proposed: worth it, as a stage of its own; the picture alone at first.*
- **Q12. Two soils.** Should the ground between the rails have a texture of its own? *Proposed: not now. The format can take it later
  as another optional attribute.*

- **Q13. Under a road.** Should the ground keep under a road with `crossing` and its panels by itself, or does the author split the track?
  *Proposed: by itself there, by the author under the older roads.*
- **Q14. Paving.** Is a sunk track with a paving texture good enough for streets, yards and depots, or do they need more, such as a pattern
  which doesn't follow the track? *Proposed: enough for a start.*
- **Q15. Other models.** Is cutting a model along the rails, on a mark put by the author, needed at all? *Proposed: not now; first see what
  the paving leaves undone.*

- **Q16. Yards made of triangles.** Should the editor help to change them into a paved track: take the texture from the triangles under the
  cursor, and cut out the part the track covers? *Proposed: yes, with the paving. Until then they stay as they are.*

## 8. The first version

As little as makes a neglected siding look right, **switches included**, as a siding always has one:

![A sunk switch from above, and the panel of the editor](sunken-track-mvp.svg)

**In it**

- One depth for a track, `sunken <between>`, drawn up to `0.75`: the ground stays at least 55 mm under the top of the rail. The flanges have room, so
  no grooves are needed, and the ground can't come out through a road or panels lying at the heads of the rails, nor through
  the triangles of a yard laid there. A higher value is read and kept, and drawn as `0.75`.
- Plain tracks and switches. A switch has a value of its own and doesn't take it from the tracks joined to it, so a sunk siding doesn't sink a
  switch of the main line.
- In a switch the ballast stays as it is today, no higher than the feet of the rails, from 0.5 m before the tips of the blades to their heel,
  for the blades and their rods to move. From there the ground comes up to the value set within 1 m. This is also what is seen on real ones: whoever still throws
  a switch keeps its blades clear.
- The uneven surface, and the ramps of #1213 at the joints.
- The binary form, with all four values in the record from the start.

**In the editor**

- A slider "Sunk into the ground" and the list "Ready shapes" in "Shape of the trackbed", for one track or for many at once, switches among
  them. The list has only what this version draws: full, low, fouled, the sleepers show, the sleepers covered, the heads stick out.
- Undo, copying of the properties, the track presets and the splitting of a track take the value along.
- Saved both as text and in the binary form. The package tool shows the value among the fields of the track.

**Not in it:** separate values for the sides, patches, grooves, paving, covered tracks, the ground beside the track. Their values are in the
format already, or need nothing new in it.

**Done when**

| Check | How |
| --- | --- |
| It looks right | Screenshots of a siding with a switch at 0, 0.25, 0.5 and 0.75, Vulkan and OpenGL, summer and snow |
| The blades have room | The switch thrown both ways: no ground over the blades, by a unit test and on a screenshot |
| Nothing old changes | The track records of the sceneries in the SVN come out byte for byte the same; the mesh of a track without `sunken` too |
| It isn't lost | Text to the binary form and back, the editor's save and load, undo, a split: the value stays |
| An older build says why | A package with a sunk track opened in the build before: refused as newer, not as broken |
| It is cheap enough | Frame times on a ride through a station with all of its sidings sunk, before and after |

**The riskiest part is the switch.** Its ballast is made of two strips, one along each path, which overlap and are kept from flickering by
lowering one edge by 25 mm. A finer, uneven mesh has to keep them apart in another way. It is worth a trial before anything else, and if it doesn't
work out, the first version goes without the unevenness in switches.

**The order for the data:** first a release which reads `sunken`, then the sceneries which use it.

## 9. Steps

1. This document agreed on.
2. The first version (section 8).
3. The sides and the patches.
4. The grooves, the paving with them, and the ground kept under the roads with `crossing`. Check: screenshots with a vehicle standing on
   the track, its flanges in the groove; the check for holes of the crossings (`crossingholes`) passes with a sunk track under the road.
5. Covered tracks and their uncovering. Check: a train goes over a part of a track, the simulation is saved and loaded, and the same part
   is uncovered; frame times as in section 8.
6. The ground beside the track (Q4) and the edge (Q7), if the answers call for them.
