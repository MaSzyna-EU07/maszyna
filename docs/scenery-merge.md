# Merging two sceneries in the editor

File / Merge sceneries... puts a scenery into the one open and writes the two as a new scenery. Both have to be of the binary
format: a stored scenario with the packages of its maps (`docs/world-format-eu07.md`, section 13). Text sceneries aren't taken. The
two merged stay as they are, to the byte: the new one has a package, a stored scenario, an index and, where there is any, a heightmap
terrain of its own.

The code: `world/scenerymerge.*` (what is left where, the names, the writing), `world/scenerymergescene.*` (a scenery as records with
the transformations each is read with), `world/scenerymergeground.*` (the heightmap terrains), `application/editormodemerge.*` (the
window). All but the window is in `eu07_core`, with its tests in `tests/unit/test_scenery_merge.cpp`.

## Where the added scenery goes

- **Both on one grid** (`//$g`, PUWG 1992 or EU07-424): by the difference of their zeros. A place set in the editor against the
  orthophoto counts before the line. The transformation is a shift alone, so nothing of the added scenery is rounded or turned.
  Where at least 8 ends of tracks, and two fifths of those near the other scenery, agree on one shift of up to 60 m, both were made
  of the same data and the added one goes by that shift; otherwise the heights are evened by the tracks both have.
- **Otherwise** the user drags the added one on the plan, or clicks an end of a track in each. It is turned and moved so that the
  tracks go on in one line.

Either way the added scenery can be dragged by its tracks and turned by its handle (Shift: by 5 degrees). An end which comes within
16 pixels of one it faces is put on it: with the turn where the two aren't on one grid, only moved where they are. Alt leaves it where
the mouse is. A close-up in the corner of the plan shows the two ends nearest to each other, from above and from the side (ten times as
steep), with the gap, the difference of the heights, the bend and the gradients; a click on it brings the plan there. Every move can be undone. The merge is worked out anew when the mouse is let go.

A turn is made in the numbers, as `rotate` of a scenery is absolute and a template sets its own: the angle and the place among the
parameters of an instance are changed where the template uses them for that alone. The statements of any other template go in its
place. What the loader places by the origin alone, passing over a `rotate` around it (the tracks, the traction, the roads with their
junctions and points, the sweeps, the catenary and the power lines), is turned by its points.

Moved by hand, an added scenery that isn't on the same grid goes to the height of the tracks of the other one nearest to its own
("Height of the nearest tracks"); joined by ends it always has the height of the joint.

## Where both have the same land

With "One terrain where they overlap" on:

- a track which runs within 2.5 m of a track of the other scenery the same way is left in one of them, the one chosen; a plain track
  which goes on past it is cut there;
- the rest (terrain, objects, roads, catenary) goes to the scenery whose tracks left are nearer, in the squares where the other one has
  land too. Triangles are left out only when they are whole on the other side and the ground of the other one really covers them,
  looked at every 5 m, so the seam overlaps rather than gapes;
- what a thing left names stays with it, even on the land of the other scenery: the distant signal of a signal, the signal a track
  sets;
- events, circuits and launchers lose what isn't there any more, and go when nothing is left of them;
- the ends which face each other within 250 m get a track across the gap, with the look and the speed of the track it goes on from.
  Where they are too near for an even curve, the added track is shortened first.

The signalling at the seam is that of the two sceneries, side by side: block and entry signals there have to be put in order by hand.

## Names

A name of a track, an event, a cell, a circuit... both sceneries use gets a prefix in the added one, with all that refers to it: the
fields of the records, the parameters of the templates which make such names, the trains and the strings of the Lua scripts (a changed
script is written beside the new scenery). A script which puts names together of parts has to be corrected by hand.

An event the game binds by its name alone goes with the thing it is bound to, even when only one of the sceneries has it:
`<track>:event1`, `<circuit>:inc`, `<cell>:sent`, `<switch>+` and the like. In a name starting with `none_` the prefix goes behind that
(`none_b_name`), so that an event switched off by its name stays off.

## What else changes its form

The files of the catenary (`catenary <file>`) and of the terrain (`terrain <file>`) are taken into the map as its statements, so that
they are placed, divided and renamed with the rest. The entries of the catenary go into one file, their names marked by the file they
come from when there is more than one. Two heightmap terrains become one: moved whole where they lie on one net of chunks, sampled
anew otherwise, led into each other over 50 m to both sides of the seam.

The model of the tracks the editor keeps (`docs/world-format-eu07.md`, version 10) isn't taken over: the tracks go into the new scenery
as they are, without their lines, and the window says so. The two sceneries merged keep theirs.

The budget categories of the models and the marks of what is never left out go with both; of a model both have, the category is that of
the scenery open.

The scenario is that of the scenery open: its time, weather and description. The trains of both go into it, unless turned off.
