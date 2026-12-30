# Track sunk into the ground

A proposal to discuss. Nothing here is implemented on `staging`. The questions are in section 7; answer them by their numbers in the
pull request.

## 1. What it should look like

A neglected siding, a forest or a narrow-gauge line:

- the ground has come up between the rails and beside them, so only the head and a part of the web of the rail stick out;
- the sleepers are nearly buried. Their tops still show **slightly**, as a row of faint ridges, some more than others;
- there is no ballast prism. The soil and the leaves on the track go over into the ground beside it with no shoulder and no straight edge.

![Cross-sections of a track on ballast and of a sunk one](sunken-track.svg)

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
sunken <share>
```

`0` (the default) draws the track as today, `1` brings the ground up to 55 mm under the head of the rail, so the flanges of the wheels
have room. In between, the top of the ballast moves in proportion. By calculation the sleepers should just show at about `0.25`; this has
to be checked on screenshots.

### The shape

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
| Sunk, the sleepers show | 0.2 | 0.6 | 1.1 | 0.25 |
| Sunk deep | 0.2 | 0.6 | 1.1 | 0.6 |

The file gets the plain numbers, not the name of the shape, so changing the list later doesn't change any scenery. The texture of the
ballast stays the author's choice.

## 5. What it touches

- **The ground beside the track.** This matters most for the result. The editor lowers the terrain to the foot of the ballast
  ("Formation under the ballast of the track"), so a sunk track would lie on a low bank of soil. For it to look sunk, the ground beside it
  has to reach about the tops of the sleepers (Q4).
- **Sleepers.** They show only where they are models (`sleepermodel`, `sleepers3d`). On a track with sleepers painted on the texture the
  picture just comes up with the ground, and a plain soil texture shows no sleepers at all (Q3).
- **Switches** have moving blades which need room, so they are left out at first, as are turntables.
- **Unevenness, cant, buckling.** The bed is drawn by the same code, so it should follow them; to be checked.
- **Lying snow.** How it looks on a raised bed has to be checked.
- **Physics.** Nothing changes. Rolling resistance or a speed limit stay with the author.

## 6. Compatibility and cost

- A scenery without `sunken` is drawn as before, so there is no switch in `eu07.ini`.
- A release without this feature logs `Bad track: unknown property` and draws the ordinary ballast.
- In the binary form of the sceneries the attribute goes at the end of the list of the attributes of a track. A build without it
  can't read a track record which uses it. What that does to the rest of the file has to be checked before this goes in.
- The finer mesh costs vertices. With cells of 0.4 m by 0.25 m and the low ballast above, it is about 110 vertices for a metre of track, or
  11 thousand for 100 m. This is a calculation, not a measurement. Only sunk tracks pay it. If a large station shows a
  difference, the tracks far from the camera can go back to the simple strip.

## 7. Questions

Each has the answer proposed now.

- **Q1. The way.** Shape (A), material (B), terrain (C) or a mix? *Proposed: A, then B for the edge if A isn't enough.*
- **Q2. The value.** A share from 0 to 1, or centimetres over the foot of the rail? A share fits every rail profile; centimetres are
  easier to match with a photo. *Proposed: the share.*
- **Q3. Sleepers without models.** Should the program make faint ridges every sleeper spacing where a track has no sleeper models, or is
  laying the models up to the author? *Proposed: up to the author.*
- **Q4. The ground beside the track.** Should the formation tool of the editor bring the terrain up beside a sunk track by itself?
  *Proposed: yes, as a second step.*
- **Q5. Ready shapes.** A fixed list in the editor, or cross-sections in files, as the rail profiles are
  (`models/tory/railprofile_*.txt`)? Files let authors add shapes of their own, but they are a new format to keep. *Proposed: the list first.*
- **Q6. Switches.** Is a sunk switch needed soon? In sidings the track beside a switch is often as neglected as the rest.
  *Proposed: not in the first version.*
- **Q7. The edge.** Is an uneven but sharp edge with the ground enough, or does it have to fade? *Proposed: judge it on screenshots of A.*

## 8. Steps

1. This document agreed on.
2. The attribute, the shape and the unit tests. Check: screenshots of one track not sunk, at 0.25 and at 0.6, with both renderers;
   frame times on a station with all the tracks sunk.
3. The slider and the ready shapes in the editor. Check: a scenery saved without them is unchanged byte for byte.
4. The ground beside the track (Q4) and the edge (Q7), if the answers call for them.
