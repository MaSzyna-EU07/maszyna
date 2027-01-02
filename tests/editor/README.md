# Self-tests of the track editor

Scripts that drive the track editor through the commands of its self-test (`application/editormodeselftest*.cpp`) and check
what came out with `expect` commands. A failed expectation makes the run fail: the editor ends with a non-zero exit code.

The game data isn't in this repository, so these run against a local game install only, not in CI.

## Running

The editor has to be built with the self-tests, which a normal build leaves out (a script takes over the input of the editor):

```
cmake -S . -B build -DWITH_EDITOR_SELFTESTS=ON
cmake --build build --config RelWithDebInfo
```

Then, with the game folder (one with `scenery/`, `models/` and `dynamic/` of the game data):

```
python tests/editor/run.py --game-dir C:/MaSzyna                       # all cases
python tests/editor/run.py --game-dir C:/MaSzyna 1_inspector_cant      # chosen cases
python tests/editor/run.py --game-dir C:/MaSzyna --ini low.ini         # with settings of your own over the runner's
```

- `--exe` names the executable; by default it's the newest `eu07*.exe` under `build/bin`.
- `--ini` is read over the runner's settings (a 640x480 window, no sound, `convertmodels 0`, `log.txt` in the game folder),
  which are read over the player's own `eu07.ini`. A file with low settings of the picture makes the runs quicker.
- `--timeout` (240 s) and `--memory-mb` (8192 MB) limit each run of the editor. On Windows the editor runs in a job object
  which keeps its memory under the limit and ends it with the runner; the runner also stops it when it goes over the limit.
- `--show` shows the window of the editor; without it the window is never shown nor focused (`EU07_EDITOR_SELFTEST_HIDDEN`),
  so the computer can be used meanwhile.
- `--keep` keeps the copies of the scenery, to look at what a script saved.

The cases run one after another, one editor at a time. Each prints the exit code of the editor, its time and memory, the
`SELFTEST FAIL` lines, and `PASS` or `FAIL`; a summary follows. The runner exits with 1 when any case failed. The scripts as
they were run and the logs of the editor are in `tests/editor/out/<case>/`.

## How it works

For each case the runner:

1. copies the fixture, `scenery/autotest_editor.scn`, into the `scenery` folder of the game as `autotest_editor_<case>.scn`,
2. starts `eu07 -ini <runner's settings> [-ini <--ini>] -edit autotest_editor_<case>.scn` in the game folder, with the script in
   `EU07_EDITOR_SELFTEST` (the settings first: a `sceneryfile` in them would take the place of the scenery otherwise),
3. waits until the editor quits, or stops it at the limits of time and memory,
4. reads the exit code and the `SELFTEST` lines of `log.txt`,
5. deletes the copy of the scenery and whatever the editor wrote next to it under its name, and says what else the run added
   to the `scenery` folder or changed there.

A case passes when every run of the editor ended with the exit code 0, its log has `SELFTEST result: 0 failed of N`, and the
case checked something (N above 0 over all its runs). The editor ends with 2 when an expectation failed or a command of the
script wasn't taken by any group of the self-test (a typo would otherwise let the expectations after it pass for nothing),
with 1 when it couldn't start or an error ended it, and with the system's code on a crash.

The fixture holds plain tracks only, no terrain: lines of straights (`a`, `s`, `d`, the pair `p` and `q` 4.5 m apart), a track
of 1000 mm gauge (`g1`) beside one of the standard gauge (`g2`), a turntable of 16 m with `velocity 10` (`tt1`, with the
include of its model and events), two curves of 600 and 604.5 m side by side with a cant of 60 mm (`i0`..`i9`, `o0`..`o9`,
the straights at their ends taking the cant on and off), a straight taking a cant of 60 mm on along its middle track (`r1`..`r3`),
a curve without cant of 60 m of R 2000 m and 60 m of R 400 m turning the same way between straights (`k0`..`k3`), and a track
apart with a vehicle (`v1`), without which the editor would put one of its own onto a track of the cases on saving. It uses only what every install of the game has.

## Writing a case

A case is `cases/<name>.txt`: one command a line, `#` for comments, as for `EU07_EDITOR_SELFTEST`. The commands are listed at
the top of `application/editormodeselftest.cpp`. Start with a `wait` of a few frames and end with `quit`, which logs
`SELFTEST result: <failed> failed of <expectations>`.

The expectations (`expect <what> ...`), each logged as `SELFTEST PASS <what>` or `SELFTEST FAIL <what>: got <value>, expected <value>`:

| expectation | checks |
| --- | --- |
| `expect cant <track> <start\|end> <mm> <tolerance mm>` | the cant at the end of the first path, as the inspector shows it (1500 mm between the rail axes) |
| `expect joint <track> <start\|end> <gap m> <angle deg> <cant step mm>` | the end of the first path against the nearest end of another track (within 1 m): the gap, the kink and the step of the cant between them, each at most the value given |
| `expect records <name> <count> [kind]` | the records of the switches (`//$r`) of the name, with the connections having the switch among theirs; only those of the kind (`switch`, `slip`, `crossing`, `double`, `connection`) when given |
| `expect wings <m>` | no wing rail of any track is laid farther out from its own rail, and there is one |
| `expect speed <track> <km/h> [tolerance]` | the speed of the track as the editor shows it (`editor_track::velocity`) |
| `expect gauge <track> <m> [tolerance]` | the gauge of the track |
| `expect track <name> <present\|removed>` | a track of the name is in the scenery, or isn't |
| `expect route <track> <in\|out>` | the track is a part of the line open in the route tool, or isn't |
| `expect plan <m>` | the line drawn by the route tool lies along the tracks it's opened from, at most as far from them; `expect plan none`: the tracks are bent freely and the tool shows no curve for them |
| `expect topview <0\|1>` | the view is the one from above, or the one of the camera |
| `expect norms gauge <mm> [tolerance]` | the rail axes distance of the norms the tracks are laid to |
| `expect height <track> <start\|end> <m> <tolerance>` | the height of the end of the first path |
| `expect lift <track> <start\|end> <label> <m> <tolerance>` | how far the end is above the height `mark <label> <track> <start\|end>` kept |
| `expect includes <track> <count>` | the includes whose parameters name the track: the model and the events of a turntable |
| `expect file <name> <present\|absent>` | a file in the folder of the sceneries: a layer as a text, or `source/files/<name>.eu07` in the binary format |
| `expect status <text>` | the status of the switch tool, as its panel shows it, holds the text (the rest of the line) |
| `expect statuslacks <text>` | the status of the switch tool doesn't hold the text |
| `expect refusal <holds\|lacks> <text>` | what the cursor tells while it's shown (a refusal or a warning) holds the text, or doesn't |
| `expect statusline <holds\|lacks> <text>` | the status line of the editor (also shown in the layers window) holds the text, or doesn't |
| `expect laycursor <x> <z> <tolerance>` | the point the line of the lay tool goes to from its last point clicked, in the plan |
| `expect terrain <grow\|area\|prompt\|loading\|question> <0\|1>` | the terrain model is made under the tracks as they're laid / around the camera within the download area / the line of the terrain of a new scenery is shown in the panel of the laying / its terrain is being loaded in the background / a window asking (a modal popup) is open |
| `expect photo <on\|chosen\|zoom4k\|tracksover> <0\|1>` | the aerial photo is shown / it was turned on or off by the user or the scenery (the terrain model leaves it be) / the 4K photos are asked for by themselves, the view zoomed in / the tracks were drawn over the view in the last frame (the top view) |
| `expect laypanel <ready\|clicking\|laid\|extending> <shown\|folded>` | the state of the panel of the lay tool, as the step at its top tells it, and whether its settings are shown or folded to the line of their summary |
| `expect switchpanel <ready\|dragging\|placed\|selected>` | the state of the panel of the switch tool, as the step at its top tells it |
| `expect steps <count>` | the steps of the history Ctrl+Z takes back, the ones made together counted once: none made by a change refused |
| `expect tool <name>` | the tool of the surroundings in use: `select`, `insert`, `brush`, `fill`, `copy`, or `track` while the field of work of the tracks is |
| `expect window <shortcuts\|settings\|weather\|orthophoto> <0\|1>` | the window of the shortcuts (F1), of the settings of the editor, of the weather and the time, of the settings of the orthophoto is open |
| `expect selected <x> <y> <z> <tolerance>` | the node selected stands at the point |
| `expect roadsurface <x> <z> <height> <tolerance>` | the surface of the road at the point of the plan, the roll counted in |
| `expect railhead <track> <left\|right> <m> <tolerance>` | the surface of the road over the middle of the head of the rail of the track, at the distance along it, against the top of the head |
| `expect roadgaps <x> <z> <0\|1>` | the surface of the road at the point is cut away along a rail (the head or the flangeway of a level crossing), or not |
| `expect roadpieces <count>` | the pieces of the roads in the scenery |
| `expect roadlength <length> <tolerance>` | the length of the pieces of the roads in the scenery together, each straight from end to end in the plan |
| `expect crossing <holds\|lacks> <text>` | what the last level crossing laid told in the status line holds the text, or doesn't |
| `expect crossingrefused <0\|1> [cant\|ramp]` | a level crossing was refused for the cant of a track, its fix offered (`cant`, the default), or for a cant ramp (`ramp`), or not |
| `expect roadcovered <x> <z> <0\|1>` | the surface of the road at the point is left out under a crossing panel lying on the crossing, or not |
| `expect crossingholes <count>` | what the last `crossingholes` found: holes, seams, slits, the road over a panel, flangeways not clear |
| `expect cbprows <count> [model]` | the rows of the crossing panels CBP made of their drawings laid along the tracks, all of them or the ones named (`@cbp/in180-1435x3`) |

With the editing on the model (`modelediting 1`, the setting for the run only), a track may be named `@<line>.<index>`: the track of
the line of the model at the index from its start. The commands `modelplan <track>` (the route design opened on the line),
`routeradius|routecant <vertex> <value>`, `routemove <vertex> <x> <z>`, `modelsplit <m>`, `modeljoin <x> <z> <x> <z>`, `modeldelete`
(of the line open in the route design), `modelselect|modeldel <track>`, `modelrename <track> <name>`, `modelwait` (until the scenarios are looked through),
`modelanswer <yes|no>` (the window asking), `modelmark <label>`, `modeltracks`; `modelturnoutside <track>` (the turnout of the switch track
given the other side), `modelgrade <track> <m> <height> <vertical radius>` (a break put into the grade line of the profile opened on the
line, applied), `modelvertexadd <m>`, `modelvertexdel <index>` (a curve added to the line open in the route design, or taken out); the
switch tool's own `switchplace`, `switchcurve`, `curvedswitch`, `switchslide`, `switchreplace`, `connection crossover` and the parallel
tool's `parallel <spacing> <side>` lay turnouts, crossovers and lines of the model on a line of the model; and the expectations:

| expectation | checks |
| --- | --- |
| `expect managed <track> <line\|none\|any>` | the track is made by the model of the line, or isn't |
| `expect modellines <count>` | the lines of the model |
| `expect modelkept <present\|absent>`, `expect modelkept lines <count>` | the model of the tracks in the file they are in, the lines it holds |
| `expect modelends` | the tracks of each line end at the numbers of its nodes and at each other, to the bit |
| `expect modelrefused <0\|1>`, `expect modelmessage <holds\|lacks> <text>` | the last command of the model was refused / what it told, its notes of the norms with it |
| `expect modelvertex <line> <index> <radius\|in\|out\|cant> <value>` | a value of a curve of a line of the model |
| `expect modelsame <label>` | the lines and nodes of the model are the ones `modelmark` kept |
| `expect hand <line> <0\|1>` | the line is taken for changed by hand |
| `expect question <none\|hand\|waiting\|scenarios> [count or line]` | the window asking the user |
| `expect handlines <count>` | the lines taken for changed by hand |
| `expect modelnodes <count>` | the nodes of the model |
| `expect modelproposal <holds\|lacks> <text>` | the solver's best proposal for the crossover refused last |
| `expect modelgrades <line> <count>`, `expect modelvertices <line> <count>` | the breaks of the grade line / the vertices of a line of the model |
| `expect modelvertexat <line> <index> <x> <z> <tolerance>` | where the vertex of a line of the model is in the plan |
| `expect modelpreview <shown\|none\|current>` | a handle of the route design dragged on a line of the model: the line as the model would lay it is tried and told; current: tried for the design as it is now |
| `expect modelspacing <line> <other> <m> <low> <high>` | how far the other line runs from the point of the line at the chainage: above 0 to its left as it runs, below 0 to its right |
| `expect modelside <switch> <left\|right>` | the side the diverging track of the switch leaves to as the switch runs from its start |
| `expect setup none`, `expect setup <key> <value>` | the assumptions of the project of the scenery: none said yet, or the value of a key as their record writes it (`norms`, `speed`, `traffic`, `track`, `gauge`, `rail`) |
| `expect setupmark <present\|absent>` | the scenery holds the line of the assumptions (`//$j setup ...`), or not |
| `expect layspeed <km/h>` | the speed the lay tool lays at |
| `expect laid curves <count>`, `expect laid clicks <at most>`, `expect laid length <m> <tolerance>`, `expect laid departure <m>` | the line traced on the photo laid last: its curves, the points it was traced through, its length, how far the points clicked are off it at most |
| `expect photosnap <x> <z> <tolerance>`, `expect photosnap none` | the cursor of the laying traced on the photo snapped onto the axis of a track seen on it (`layhover`), there within the tolerance; or not snapped |
| `expect photofollow end <lost\|laid\|edge\|closed\|stopped>`, `expect photofollow length <m> <tolerance>`, `expect photofollow clicks <at least>`, `expect photofollow runs <count>` | the run along the photo made last with Space: why it ended, its length, the points it added; the runs there are |
| `expect laid radius <curve> <R>[/<R>...] <tolerance %>`, `expect laid speed <curve> <km/h>`, `expect laid nearly <curve> <0\|1>` | a curve of it: the radii of its arcs, the speed it's laid for, nearly straight (R 5 km and more) |
| `expect laid slowtracks <km/h> <at least>`, `expect laid joined <0\|1>` | its tracks given the speed of a curve slowed down; its first track joined at its start to the one it goes on from |
| `expect laykeys <tabs> <enters>`, `expect laycontinue <0\|1>` | the shapes switched with Tab and the lines laid with Enter so far; the lay tool goes on from the end of the line laid |
| `expect layheights <fitted\|points\|level>` | the heights the line is laid at now: fitted to the ground (from the photo by itself till the heights are chosen), through the points clicked, level |
| `expect laid steepest <per mille>`, `expect laywait <0\|1>`, `expect layguessed <count>` | the steepest grade of the tracks of the line laid last; the line waits for the terrain under its points to be laid; the points clicked whose height is a guess, no ground under them yet |
| `expect station turnouts <count>`, `expect station turnout <0\|1> <type>`, `expect station moved <0\|1> <m> <tolerance>`, `expect station crossover <0\|1>` | the station traced on the photo last: the switches laid with its line; the type of the turnout it starts with (0) or ends with (1), `_` for spaces; how far the norms of the head moved that turnout; laid as a crossover of the solver |
| `expect station alongside <spacing> <tolerance>`, `expect station free <count>`, `expect station status <text>`, `expect station shown <turnouts\|crossover\|alongside\|refused> <count>` | its run alongside a track: the spacing it was laid at, the tracks laid off it by no more than the tolerance; the free ends of the tracks of its line; the status of the lay tool holds the text; the same of the line shown while the points are clicked |

Files `scenery/autotest_editor.<part>.scn` are copied next to the copy of the fixture as `autotest_editor_<case>_<part>.scn`, the name of
the fixture in them made the name of its copy: scenarios of its map, for the scenario index (`autotest_editor.uses.scn`, a trainset on `s1`).

A line `#> reopen` ends a run of the editor there (the part before it saves and ends with `quit`) and starts the editor again
on the scenery as it was saved, for what has to be checked after a save and a load. A line `#> binary` has the
copy of the scenery in the binary format alone (`eu07-package store`), as the model of the tracks needs it. A line `#> append <text>` adds the text at the end
of the copy of the fixture before the first run (`m_14_layer_origin`: an origin the editor adds its items under). The editor's own `openscenery` starts a
new editor without the script, so it isn't for the cases.

## The cases

The cases check the fixes of PR #450 (the numbers are those of its test plan):

| case | fix |
| --- | --- |
| `1_inspector_cant` | the cant typed into the inspector goes on into the track joined at that end, in the same undo step |
| `3_norms_after_delete` | deleting a track of the line open in the route tool keeps the laying norms |
| `4_gauge_paste_group` | the gauge is a paste group of its own, off by default |
| `5_turntable_speed` | the speed of a turntable set in the editor is the one saved |
| `6_set_delete_records` | deleting a set of tracks takes the records of its switches, and the model and the events of a turntable |
| `6b_set_delete_whole` | a double switch, a slip and a crossover in a set go whole, with their records |
| `7_crossover_delete` | deleting a switch of a crossover on a curve takes the crossover out whole: the outer track comes down, the record goes |
| `7b_bent_switch_delete` | a switch bent out of the shape of its record still takes the record along when deleted |

and the quick fixes of the switches (Q2 of the plan of the track editing):

| case | fix |
| --- | --- |
| `q2_1_switch_speed` | a switch laid, or given another template, gets the speed of its diverging track written: of its type, bent into a curve with the cant taken with its sign and the cant deficiency of its frog |
| `q2_2_switch_refusals` | a switch with the cant changing within it or a ramp ending nearer than 6 m, a double switch or a slip bent, or the curvature of its diverging track turning from one side to the other isn't laid; 1:9.403 bent is only warned of |
| `q2_3_switch_move` | a switch moved along its curve or its straight is judged as when it's laid: moved too near a cant ramp, or onto one, it stays |

and the first steps in the editor (P1 of the plan of the editor's interface):

| case | fix |
| --- | --- |
| `fs_1_preview_over_panel` | while the pointer is over a panel the line the lay tool shows stays as it was, no leg following the pointer under the panel; back over the view it follows again |
| `fs_2_switch_refusal_cleared` | a switch refused is told in the panel of the switch tool and by the cursor, not in the status line as well, and what it told goes once the next switch is laid |
| `fs_3_without_terrain` | Without terrain, the button of the line of the terrain of a new scenery (no question in a window any more), turns off the terrain made of the terrain model by itself: under the tracks as they're laid and around the camera within the download area |

and the consistency of the interface of the editor (P2 of the plan of the editor's interface):

| case | fix |
| --- | --- |
| `c_1_bank_card_arms_insert` | a model of the node bank clicked with the select tool of the surroundings arms the insert tool with it; inserted where there's no ground under the cursor it stands at the height 0 where the cursor points, and the status says where |
| `c_2_esc_closes_shortcuts` | Esc closes the window of the shortcuts, as F1 does, also in the tracks |

and the flow of the lay and the switch tools, a step at a time:

| case | fix |
| --- | --- |
| `lf_1_lay_panel_states` | the panel of the lay tool goes from ready, its settings shown, to clicking, its settings folded to a line, to the line laid told over the settings, and back to ready when it's taken back; the same traced on the photo |
| `lf_2_switch_panel_states` | the panel of the switch tool stays ready after a switch refused, is placed after a switch laid, and tells a switch selected again after another one was laid |

and the editing on the model of the track geometry (E4a of the plan of the track editing), with the setting on:

| case | checks |
| --- | --- |
| `m_0_setting_off` | the setting off, a line laid is an old track and no project file is written |
| `m_1_lay_managed` | a line laid in the straights is a line of the model, its tracks marked as its, the project file written with the scenery, the ends to the bit before and after a reopen |
| `m_2_plan_refusal` | a curve changed in the route design past the norms is refused with the value, the limit and the paragraph, nothing changed; within them, laid in one step |
| `m_3_model_undo` | Ctrl+Z takes a command of the model back with its tracks, Ctrl+Y brings it again, a split taken back; the project saved after an undo has the line as it was |
| `m_4_hand_change` | a track of a line changed by another tool asks before the line is laid anew: kept, nothing changes; overwritten, laid anew; saved, found after a reopen |
| `m_5_index_delete` | Del on a track a scenario names, or renaming it, waits for the scenario index and asks; cancelled it stays, confirmed it goes; a line of the model goes at once |
| `m_6_split_join` | two lines joined with a new one, split and deleted from the route design, each a step |
| `m_7_plan_converts` | the route design applied to old tracks makes them a line of the model, after the scenarios are looked through; Ctrl+Z brings the old tracks back |

and the rest of the editing on the model (E4b), with the setting on:

| case | checks |
| --- | --- |
| `m_8_turnout` | a switch dragged on a line of the model is a turnout of the catalogue inserted by the model, one step, taken back and brought again; moved, given another type and the other side, taken out by Del, a step each; one bent into an arc 2 m off the end of a cant ramp refused (9.6 pkt 16), nothing changed; the switch track saved and found after a reopen, nothing changed by hand |
| `m_9_crossover` | a crossover dragged between two lines of the model 4.75 m apart is the solver's, one step; between lines 4 m apart refused with the solver's proposal, nothing changed |
| `m_10_grade_curves` | a break of the grade line put in the profile tool is the line's command, one step; one the model can't lay refused; a curve added in the route design, bent, taken out, a step each |
| `m_11_vertex_drag` | the vertex of a curve dragged on the map with the mouse: the line as the model would lay it tried while it's dragged, one command let go |
| `m_12_lay_from_end` | a line laid on from the free end of a line of the model shares its node, the ends to the bit before and after a reopen |
| `m_13_parallel` | the parallel tool beside a line of the model lays a line of the model, its arc concentric at the spacing, one step |
| `bl_1_new_layer` | a layer made in a scenery of the binary format: kept in the binary format with its track and the model of it, no text written, read back after opening again and saved a second time |
| `m_14_layer_origin` | a line of the model saved into a file under an origin and opened again: nothing taken for changed by hand, also after a second save |

and the aerial photo with no fuss (stage 3 of laying the tracks over the aerial photos):

| case | checks |
| --- | --- |
| `ph_1_photo_per_scenery` | the photo turned on or off is the scenery's, kept with the editor: off over the wizard's `//$o on 1` after a reopen, on again after the next |
| `ph_2_terrain_no_question` | the first L in a new scenery placed on the map asks nothing: the terrain loads in the background, the line in the panel of the laying tells it, Without terrain stops it |
| `ph_3_tracks_over_photo` | in the top view zoomed in under 0.5 m a pixel the tracks are drawn over the photo; without the photo they aren't |
| `ph_4_toolbar_toggle` | the photo button of the toolbar of the tracks and ~ turn the photo on and off as the user's choice, the terrain of the model doesn't turn it on again; F1 lists ~ |

and laying traced on the photo (`laymode traced`, `laysigma`, `laysample`: the points along a line of known curves of the norms, clicked
as on the photo):

| case | checks |
| --- | --- |
| `tr_1_three_curves` | a line of 3.2 km with three curves, clicked in 20 points at most, no Tab, one Enter: the three curves found, their radii within 3 %, laid at the speed of the line; the heights fitted to the ground by themselves |
| `tr_2_nearly_straight` | a curve of R 9 km over 800 m, clicked every 200 m: a curve, nearly straight, its radius within 10 % |
| `tr_3_compound` | a compound curve of R 600 and 400 m clicked along it: one curve of two radii, each within 3 % |
| `tr_4_below_norms` | a curve of R 300 m on a line of 120 km/h laid slowed down to 70 km/h, its tracks given it; one of R 150 m, below the least radius of a main track, not laid |
| `tr_5_continue` | after Enter the next clicks carry the line on from its end, joined to it; Esc ends it |
| `tr_6_terrain_late` | the points clicked before the terrain under them came (the NMT held back with `nmtsettings hold 1`, the terrain made by the case with `terrainadd`, `terrainlevel`: no network, nothing waited for by the time): Enter waits for it with a line in the panel, Esc gives the wait up keeping the points, the line laid by itself once the terrain came; a first point clicked before it takes its height, no jump in the grade at the second point |
| `st_1_station_track` | a station track between two heads in one run of clicks, no tool switched: from a click on the main track, along the diverging track of the turnout, the reverse curve and the track alongside, into the other turnout, a click on the main track; two turnouts Rz 60E1-300-1:9 fitted to the clicks, the track between them exactly 4.75 m off the main one and joined at both ends, one step of the history |
| `st_2_crossover` | from a click on a track to one on the track 4.75 m beside it, only the points along the crossover between them: the crossover of the solver, two turnouts Rz 60E1-300-1:9, one step |
| `st_3_alongside` | a line clicked about 4.08 m off a straight track laid exactly alongside it at 4.0 m |
| `st_4_head_moved` | a turnout traced 6.3 m past the end of the one before it on the main track moved on to keep the 7.5 m straight the norms ask between them at 50 km/h, told so |

and the cursor snapped onto the axis of a track seen on the photo (`photosynth`: a photo of tracks drawn by the case in place of the
tiles, the fixture having none; `layhover`: the cursor put there as the mouse puts it, Alt held or clicked):

| case | checks |
| --- | --- |
| `sn_1_photo_snap` | of two tracks 5 m apart on the photo, at 25 cm a pixel and at 6 cm, the cursor beside one goes onto its axis, never onto the other; with Alt it stays where it is; half way between them it snaps onto neither; points clicked off the axis either way are laid as a straight on it |
| `sn_2_photo_follow` | from a point clicked on one of two tracks 5 m apart, Space follows it on the photo the way of the cursor to the edge of the photo, never onto the other, its points added as clicks; Backspace takes the run back whole; Enter lays the line along the axis |
| `pt_1_photo_tracks` | the two tracks of a photo at 6 cm a pixel found in a part of the map (`phototracks`) and laid through the model as one step; one undo takes both back; looked for again there's nothing to lay, both being in the scenery |

the curves of any turn and the switches with little room for them:

| case | checks |
| --- | --- |
| `ct_1_half_circle` | two free ends side by side joined with a half circle at once; a vertex of it dragged in the plan tool slides the whole curve, the ends still joined. Needs a window of 1600x900 (`--ini`) |
| `ct_2_oval` | a closed oval: its half circle opened and laid again in the plan tool |
| `ct_3_switch_finds_room` | a switch let go where it doesn't fit: the track lengthened at its free end, a shorter switch of the rail laid, refused where nothing fits, the tracks as they were |
| `ct_4_closed_line` | the curves of a closed line laid again, taking over parts of the straights beside them, which lie in both orders of their ends |

and the assumptions of the project and the norms enforced when laying (`editor-project-setup.md`):

| case | checks |
| --- | --- |
| `ps_1_setup_saved` | a scenery with none has no assumptions; set as the card's Start sets them they're the defaults of the laying and of the norms, written into the scenery (`//$j`) and read back the same after a reopen |
| `ps_2_setup_project` | with the editing on the model the assumptions go into the project file, none into the scenery, and are read from there after a reopen with the setting off |

The level crossings (stage 6): `roadlay <x0> <z0> <x1> <z1> <height> [lanes each way] [lane width]` lays a straight road as the road tool lays one, one step of
the history; `crossingprobe` logs the pieces of the roads, their heights, rolls and gaps; `crossingfix` applies the fix of a crossing refused
for the cant, as its button does; `crossinglaypanels <x> <z> [cbp | <inner> <outer>]` lays the crossing panels on the crossing of the
road at the point, as the button of its window does (the panels CBP made of their drawings, or the models named); `crossingholes <x>
<z> [file]` checks the crossing of the road at the point as built for what shows through it (road_crossing::check), writing the
triangles and what it finds to the file for a map of it; `crossingpanels` logs
the crossing panels found; `roadlanes <0|1>` draws the lanes of the roads or not;
`workarea <surroundings|tracks|roads|terrain>` chooses the field of work.

| case | checks |
| --- | --- |
| `rx_1_two_cants` | a road across two tracks side by side, one of them canted 35 mm, laid into the plane of the heads of each and cut along their rails; the cant changed, the road follows; one undo takes back the cant and the road over it, one more the road |
| `rx_2_gaps_after_load` | the road laid into the rails is cut along them again as the scenery is loaded, by the road itself; a road away from the rails isn't |
| `rx_3_panel` | crossing panels laid on the crossing: the road stays at the heads, cut along the rails, its surface left out under the panels, so its lanes stay at their top; moved away, the surface comes back; undo |
| `rx_4_double_track_cant` | a road across the double track of a curve canted 150 mm, more than the 119 mm a crossing square to the tracks allows (Dz.U. 2025 poz. 1105, § 31 ust. 4): refused with its fix, the fix lowers the cant of each curve with its ramps and limits its speed; at 119 mm the grade line breaks at the facing heads by 12%, over the 5% of annex 5 pt 3: refused with its two fixes, o brought by its grade line into the plane of i, the road laid over both; undo takes the level back, then the fix of the cant |
| `rx_5_cant_ramp` | a road across the straights on which the curves take their cant on is refused (no crossing on a cant ramp, § 31 ust. 3), left as laid; a road past the ramp, refused at 60 mm for the 6.2% break of the grade line at the heads side by side, is laid once its fix lowers both cants alike to 49 mm |
| `rx_7_watertight` | the crossings as built checked for what shows through them (rays down every 2 cm, beside the edges, at slants, down the flangeways): a single track, 60 degrees, a curve, the double track at 119 mm in one plane, double tracks on curves 5.5 m apart crossed at 60 degrees (the cants lowered to keep the break of the grade line to 5%) and at 45 degrees (150 mm, in one plane), 4.5 m apart at 60 degrees, all with the panels CBP; nothing found (a ray through a crack under 0.02 mm the welded corners leave isn't counted) |
| `rx_6_cbp_panels` | the crossing panels CBP made of their drawings laid along the double track of a canted curve (its cant lowered to keep the break of the grade line to 5%), inner and outer rows, the road leaving its surface out under them; undo; none on a curve of R 300 m (Id-111: R 600 m and more) |
