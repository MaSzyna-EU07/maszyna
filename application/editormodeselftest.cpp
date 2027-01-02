/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "editor/editorSettings.hpp"
#include "editor/editorGeometry.hpp"
#include "application/application.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editorgestures.h"
#include "imgui/imgui.h"

#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "scene/scenelayers.h"
#include "utilities/Logs.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "world/MemCell.h"
#include "world/Event.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "world/Sweep.h"
#include "input/keyboardinput.h"
#include "launcher/textures_scanner.h"
#include <format>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "scene/sceneterrain.h"
#include "editor/editorSpeed.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>

#include "application/editormoderoad.h"
#include "application/editormodeselftest.h"

editor_mode::selftest_result editor_mode::selftest_dispatch(std::string const &command, std::istringstream &words)
{
	using enum editor_selftest_result;
	for (auto const group : {&editor_mode::selftest_scene, &editor_mode::selftest_sleepers, &editor_mode::selftest_sweep, &editor_mode::selftest_track, &editor_mode::selftest_switch, &editor_mode::selftest_rails, &editor_mode::selftest_join, &editor_mode::selftest_signal, &editor_mode::selftest_terrain, &editor_mode::selftest_props, &editor_mode::selftest_monkey})
		if (auto const result{(this->*group)(command, words)}; result != unhandled)
			return result;
	for (auto const group : {&editor_mode::selftest_model, &editor_mode::selftest_setup, &editor_mode::selftest_crossing, &editor_mode::selftest_expect})
		if (auto const result{(this->*group)(command, words)}; result != unhandled)
			return result;
	for (auto *tool : m_tools)
		if (auto const result{tool->selftest(command, words)}; result != unhandled)
			return result;
	return roadTool->selftest(command, words);
}

// the script is a text file, one action a line:
//   wait <frames>
//   camera <x> <y> <z> <x> <y> <z>        from the first point, looking at the second
//   select <track name>
//   selectat <x> <z>                     the path nearest the point, within 3 m, as a click on it
//   trackends <name>                     logs the ends of the first path of the track against the ground under them
//   kbreak <x> <z>                       K on the track nearest the point: split there, a break of the grade at the height of the ground
//   blade [name]                         logs the blades of each switch cut from the rails: tip, 50 mm head, full head, heel, drop of the head, open flangeway, the gauge lines apart against x^2/2R, vertices in both positions
//   frog [name]                          logs where the inner rails of each switch cross: distance on both paths, 1:n, throat, nose, check rails
//   guards [name]                        logs each guard rail and what each of its ends and breaks is cut along; a fault when a cut is not along a rail or a glued end not on the guard rail of the other track
//   railtime                             lays out the rails of every track, as when its geometry is made, and logs how long it took
//   throw <0|1>                          sets every switch to the path and moves its blades there at once
//   crossings [name]                     logs where rails of tracks cross rails of other tracks and of what kind (acute, obtuse, middle acute or obtuse, wide), checks that each acute crossing has one partner and one nose
//   fastentour [cell] [frames]           the camera over each cell of the grid with switches laying timbers in turn, for a fastencheck after of the whole scenery
//   switchtimbers <model|none>           the model of the timbers set on all the switches and crossings, as the buttons of the switch tool do it
//   frogkey name [on|off]                sets or clears the frogs key of a switch (one undo step); logs the key, whether it is written, the frog and the crossings
//   geomhash [name]                      logs the number of vertices and a hash of the drawn geometry of each rail track (rails, trackbed, cut faces), to compare builds; exact: the bits of every value, userdata and tread materials too
//   catconvert <file> [scenery|-] [prefix] the old catenary of the scenario file (- or none: the loaded one) turned into the entries of the new one (world/catenary_conversion.h): the entries and the problems written into the file, the counts logged
//   catreview                            the Conversion page of the catenary: the scenery analysed, waited for
//   catreviewgroup <n> / catreviewitem <n> the n-th kind of doubt (from 1), the n-th place of it selected and flown to, logged with its entry
//   catreviewset keep|card <c> <e>|pole <name>|clear  the choice for the selected place, analysed again, the place logged
//   sweep <key>=<value>...               model, params (separated by commas), lateral, height, side (origin, near, far,
//                                        centre), top (origin, bottom, top, edge), mode (bend, repeat), step,
//                                        length (original, all, or metres), from, to, widen (0, 1), face (0, 1), tilt (0, 1)
//   selectmodel <x> <z>                  the model instance nearest the point
//   bankpick <index>                     the template of the node bank at the index (the headers of its groups left out) clicked
//   bend <key>=<value>...                the selected model bent along a track: track (index on the list), axis (auto, z, x),
//                                        turned (0, 1), along (start, origin, middle, end, point), side (origin, near, far,
//                                        middle, point), height (origin, bottom, top, edge, point), point=<x>,<y>,<z>,
//                                        pick=<x>,<y>,<z> (a point of the scene picked as the reference point), go (0, 1)
//   selectinclude <x> <z>                the include placed nearest the point
//   includeparam <index> <value>         a parameter of the selected include set as its field sets it; logs the models shown
//   busbay <x> <y> <z> <left|right|remove|at <m>|length <m>|depth <m>|shelter <model|none>|rename <name>|stop|nostop|status>   the road under the
//                                        point picked, a bay for the buses added on that side, or the last one of it changed, or its
//                                        shelter given another name; logs the bays with the models of their shelters
//   roadbridge <x> <y> <z> <add|remove|fit|from <m>|to <m>|spans <n>|depth <m>|girders <0|1>|rails <0..2>|status>   the road under the
//                                        point picked, a bridge added to it, or the first one of it changed; logs the bridges
//   roadsign <x> <y> <z> <left <code> <m>|right <code> <m>|code <code>|at <m>|over|turn|remove|status>   the road under the point picked,
//                                        a sign put beside it, or the first one of it changed; logs the signs of the road
//   addmodel <x> <z>                     the model instance nearest the point added to the selection, or taken out (Shift+LMB)
//   selection                            logs the selected models, with the models of their groups
//   moveselection <x> <y> <z>            the selection moved by the offset, as the gizmo moves it
//   turnselection <degrees>              the selection turned around the model with the gizmo
//   copy, paste <x> <y> <z>, group, ungroup, drop, delete   as the keys of the selection do them
//   bendset <key>=<value>...             the bent model being edited: length, lateral, height, along, side, height
//   bendprobe                            logs the bent model being edited
//   undo, redo
//   treegenxclassic                      the classic trees of the whole scenery turned into trees of TreeGenX (F2), logged
//   key <S|W|CTRL|RMB> <press|release> [ctrl]  a key or right button event, as the window gives it
//   lineside <vehicle|hekto|fouling|parallel>  the tab of the objects along the track in the track window
//   event <name>                         queues the event
//   eventrun <name>                      runs the event at once, its targets found first, as the simulation does (the editor runs none)
//   channel <node> <name> <value>        sets a channel of the model of the instance (EU07M)
//   clip <node> <name> [speed]           starts an animation clip of the model of the instance (EU07M), by the simulation time
//   simtime <seconds>                    the simulation time moved on, which stands in the editor, the wind and the fireworks with it (the sway of the
//                                        trees and of the grass goes by them)
//   animate <node> <submodel> <x> <y> <z>   turns a submodel of a model instance to the angles, as an animation event does (the
//                                        editor doesn't run the events); the animation goes by the simulation time
//   memcell <name>                       logs the memory cell
//   bendpanel                            unfolds the bend section of the toolset
//   openscenerypopup                     the window of File / Open scenery, its list searched for zz_
//   openscenery <scenery file>           the editor starts again with the scenery
//   checkspans                           logs whether the text the scenery files hold at each node's place starts and ends it
//   spread <track> <stop 0..2> <reach>   logs the paths the spread from the track takes
//   newscenery                           the editor starts again with the wizard of a new scenery
//   photos open|close|read <folder>|look <n>|over <0..1>|set|state  the field photos (Map, GeoTools): the window, a folder read, the view
//                                        from a photo, the photo over the view, the pose taken from the camera; state logs them all
//   mapstate                             logs the orthophoto, the top view and the //$o line of the scenery
//   palette <0..3>                       the colours of the editor, not saved: 2 and 3 lay out the islands, 0 and 1 the docks
//   docks                                logs the islands, the kept layout of the docks, the dock of each window of the editor and the free view
//   trainset <track> <vehicle path> <skin> <facing> [km/h]  the trainset tool puts the vehicle in the middle of the track
//   vehicles                             logs each vehicle: its head, facing, and what its couplers hold
//   terrainmode                          the terrain field of work, with its texture browser
//   terrainsculpt <x> <z> <radius> <metres>, terrainpaint <x> <z> <radius> <palette entry>,
//   terrainlevel <x> <z> <radius> <target height> [mode]   as a stroke of the brush
//   terrainadd <count> <spacing>          chunks made around the camera, count x count, as the button of the chunks panel does it
//   terrainprobe <x> <z>                 logs the height of the heightmap terrain and the materials of the chunk
//   terrainconvert                       converts every material of the terrain files of the scenery
//   terrainmodifier <name> <x0> <z0> <x1> <z1> <formation> <half width>   a straight modifier, as the vertical profile makes them
//   trackbedcut                          the track bed cut along the modifiers near the camera, as the button of the modifiers panel
//                                        does it; logs the extent of each piece the cut made or changed
//   terraintouchup <0|1>                 the brushes touch up over the modifiers, or shape the ground under them
//   terrainrestore <x> <z> <radius>      a stroke of the restore brush
//   terrainbake <name>                   the modifier baked into the ground
//   terrainselect <cx> <cz> [add]        the chunk selected with the spacing tool (add: Ctrl)
//   terrainresolution <spacing> [paint 0|1]   the selected chunks converted, as the button of the resolution panel does it
//   terrainfill <palette entry> <blur> <rotation> <x> <z> <x> <z> <x> <z>...   the area outlined filled, as the fill tool does it
//   terrainturn <palette entry> <degrees>  the textures of the palette entry turned
//   terrainwater <index> <material> [size]    material and repeat of a body of water; terrainwaterdefault <material>
//   terraincut <x> <z> <radius> <1 cut|0 close>   a stroke of the holes brush; terraincutarea <1|0> <x> <z>...   the area outlined
//   terraingrasskind <preset name>       a preset added to the grass palette; terraingrass <x> <z> <radius> <kind> [erase 0|1]   a stroke
//                                        of the grass brush; terraingrassarea <kind, -1 takes the grass away> <x> <z>...   the area outlined
//   terraincursor                        logs the point of the ground under the cursor, found along the ray (over holes too)
//   terraintool <holes|grass|paint|sculpt|none>   the tool the left button works on the terrain, with a brush of 3 m
//   orthophoto <north> <east> <radius> <fit 0|1> [in scene 0|1]   the imagery layer on, placed and fitted as given; orthophoto off: turned
//                                        off as the user does it, for the scenery; orthophoto forget: what the editor keeps of the photo of
//                                        the scenery (whether it's on, its origin) forgotten
//   toolbar <key|name>                   the button of the toolbar of the field of work with the key or the name clicked (toolbar `: the photo)
//   orthoarea <x> <z>... | clear         the download area through the points of the world, as drawn on the map; orthoareapause 0|1
//   externaldata open|draw|move|corner <x> <z>|done|cancel|state|years|year [name]|remake state|plain|all   the external data opened, the
//                                        area drawn there step by step, the terrain model of a year, the terrain made anew; logs what's downloaded
//                                        and its condition (editor_download::condition)
//   orthohires 0|1                       the 4K tiles on or off; orthostats logs the tiles, the area and the requests made
//   orthosettings [on|radius|opacity|lift|height|year|hires|drape|scene <value>]...   the settings of the orthophoto changed as its
//                                        panel and its checkbox change them, kept with the editor, and logged with the origin of the scenery
//   nmtsettings [band|around|shape|common|follow|grow|offset|fitted|hold|downloadphotos|downloadterrain <value>]...   the settings of the terrain model changed as the
//                                        terrain panel changes them, and logged with the offset of the model to the scenery; hold 1: the
//                                        terrain held back as if still on its way, the chunks waiting not made, the model not read
//   join <x> <z> <x> <z> [radius] [variant] [transitions 0|1]   the free ends at the points joined, as a drag from one to the other
//   layto <x> <z> <x> <z> <layout 0..3> <radius>   from the free end at the first point towards the second, as a drag in the layout
//   layclicks <layout 0..3> <radius> <x> <z>...   clicks of the lay tool at the points, a free end within 3 m joined
//   laymonkey <seed> <count> [case]      random lines laid to and from the free ends of the scenery, as the preview shows them: gaps and
//                                        angles at the joints, loops, the turning wasted and the sharpest curve logged; case: that one alone
//   layspeed <km/h> <own 0|1>            the speed set for the laying, and whether it goes also on from a track with its own
//   laymode <traced|straights|curve|default>, laytrace <radii 0..3> <straights between 0|1>   as the panel of the laying sets them, not counted as
//                                        Tab: traced in the digitizing tool, the bends and the curve in the one of laying; default: as the
//                                        tool open starts
//   laysigma <m>                         the noise of the clicks from now on; 0: two pixels of the view at each
//   laysettings <0|1>                    the settings of the lay tool opened under the line of their summary, or folded into it, as a
//                                        click on that line does while the points are clicked
//   endcurves                            logs every free end of the rails: where, the way out and the curvature its track goes on with
//   curvejoint <x> <z>                   logs the paths meeting at the end nearest the point, the curvature of each and its jump from the ones before to the ones after
//   cantcheck <label>                    logs each jump of the cant at a joint of plain tracks, and the steepest ramp of the cant on a path
//   fitcheck <label>                     logs the steps and grade breaks at the joints, the switches off their plane, the rails against the ground
//   laywalk <from|into> <x> <z> <spacing> <noise> <k0> <k1> <L>...   a line of known curves on from the free end nearest the point,
//                                        the points along it clicked traced on the photo, from the end or towards it (see the command)
//   laybends <x> <z> <distance> <degrees> ... <distance>   the bends of straights clicked from the free end nearest the point
//   layp <x> <z>...                      the points clicked in the mode set, on the ground, a free end within 3 m reached
//   photosynth <m a pixel> <half> <x> <z> <degrees> <offset>... | off   a photo drawn in place of the tiles of the orthophoto: tracks
//                                        running so many degrees from north at the offsets across a line through the point
//   phototracks <x> <z> <x> <z> [accept]   the tracks seen on the photo between the two corners found and laid beside; accept: into the scenery
//   layhover <x> <z> [alt] [click] [follow]   the cursor of the lay tool there, as the mouse puts it (alt: Alt held), the frame worked
//                                        out: traced on the photo, snapped onto the axis of the track seen on it; click: clicked there then;
//                                        follow: Space pressed with the cursor there, the track followed on the photo from the last point
//   layreport <label>                    logs the line the points clicked make, as Enter would lay it: its bends and curves, warnings, traces
//   layenter, layback, laycancel         as Enter, Backspace and Esc while laying
//   laysample <x> <z> <heading> <lead> <straight> <spacing> <noise> <deflection> <R[/R2]> <after> [<deflection> <R> <after>]...
//                                        a line of known curves of the norms, lead and after the metres from vertex to vertex, the points
//                                        along it clicked traced on the photo every straight
//                                        metres on its straights and every spacing metres along its curves, the line they make logged
//   laychain <layout> <R> <x> <z> | b | u | r | e | t | p...   the points clicked, Backspace, undo, redo, Enter, Tab, the line logged
//   joints <x> <z>...                    the joints check over the scenery, the issues around the points logged, every issue with free ends without points
//   normsreport <file> [scope 0|1] [plk|tsi|en|ch] [km/h]   the tracks checked against the norms of the profile, the line through the
//                                        selected path (0) or the whole scenery (1), the speed of the line class where the tracks have none:
//                                        the report written to the file, its counts logged
//   route <x> <z> <single 0|1>          the route design of the path nearest the point, a curve or the whole line
//   routevertex <i> <R> <L in> <L out> <cant>, routearc <i> <R> <L> <share>, routeshare <i> <share>, routekm <km>
//   routeapply, routetake                as the buttons of the route design do it
//   routefit                             every curve fitted to the points clicked, or to the old track where none are kept, as its button
//   alignments                           logs the alignments kept in the scenery and the element under each path
//   digitizeall                          every line not digitized yet kept in the scenery, as the button of the route design does it
//   splitkind <kind>, nudgekind <kind> <dx> <dz>   the first path over an element of the kind split in two, or moved; selected: the one selected
//   switchplace <template> <x> <z> <direction> <side>   the catalogue template whose label starts so put into the straight
//                                        nearest the point, or into the curve (switchcurve); slipplace <template> <x> <z>
//   switchslide <name|selected> <metres|back|ahead>   the switch moved along its straight or the curve it's bent into, as dragged
//   switchreplace <name|selected> <template>   the switch given the catalogue template whose label starts so, as the inspector gives it
//   switchpieces <R> <n> [name]          logs the diverging path made of pieces of each switch: length, the arc R of 1:n against the axis
//   switchbreak [name]                   the first piece of the diverging path moved off its neighbour, the switch committed
//   switches                             logs the switches kept in the scenery and the speed of each diverging track
//   deletetrack <name>, deletekind <kind>   the path deleted as Del does it, or the first path over an element of the kind
//   tracksel <name>...                   the tracks selected together, as Shift+clicks select them; none: nothing selected
//   trackprop <key> [value]              the value given to the selected tracks, as typed into the inspector; trackprops logs their values,
//                                        the lines shown under the rows and how many tracks aren't saved
//   trackstyle copy [name] | groups <n>... | tick <key> <0|1> | paste | panel | list   the properties of a track taken, the groups ticked
//                                        or a property by itself, set on the selected tracks; list logs what they'd change
//   tracksimilar <key>                   the tracks of the scenery with the value of the property of the selected ones selected
//   btfcheck <terrain file>              the .txtf converted to .btf, the editor lines the binary file keeps logged
//   mouse <x> <y>, mouseat <x> <y> <z>   the cursor moved to the point of the window, or to where the point of the scene is seen, as the mouse moves it
//   glide <x> <y> <z> <steps> <frames> [shot]   the cursor led to where the point is seen in steps, frames apart, a screenshot after each step with shot
//   button <left|right|middle> <press|release>, wheel <offset>   the buttons and the wheel of the mouse, with the keys held
//   press <key>, release <key>, tap <key>   a key held, let go, or both (ctrl, shift, alt, esc, enter, backspace, del, space, tab, grave (~), a..z, 0..9, f1..f12)
//   softcursor <0|1>                     the cursor drawn into the picture, for screenshots
//   type <text>                          the characters typed into the text field with the focus
//   screenshot [ui]                      the picture of the view; with ui that of the window, the interface included, where the renderer has it
//   contextcard [on|off]                 the switch of the card of the right click set, unsaved; then logs it, whether the card shows and of what
//   save
//   layermerge <file> <file>             the layer of the first file merged into the layer of the second, as the layers panel does
//   layer list | create <file> | active <file> | lock <file> <0|1>   the layers logged, or one made in the scenery file, made active,
//                                        locked or unlocked as the layers panel does
//   expect file <name> <present|absent>  a file in the folder of the sceneries, source/files/<name>.eu07 for one of the binary format
//   log <text>
//   perf <label>                         the frames drawn since the last perf and the time per frame logged, the longest frame and those over 33 ms,
//                                        with the timings and counts of the renderer
//   fittime <metres>...                  the grade line of a straight over rolling ground of each length fitted, as at a click, and the time the
//                                        frame waits for it while the track is laid, the line fitted on the thread of the fitter
//   nmtauto [unfitted]                   the tracks put onto the terrain model, all or the ones whose grade line isn't fitted yet
//   turntables                           the height of each turntable and of the model in its pit, and the heights of the tracks running up
//                                        to it out along their lines from the rim, against the model there
//   nmtstate                             logs how far the tracks going onto the terrain model are
//   nmtquestion <open|flat|restore>      the terrain of a new scenery offered as the first L offers it (loaded in the background where the
//                                        scenery is placed, the line in the panel of the laying), or gone without as its button does;
//                                        restore: the terrain made by itself as it was before that answer, which leaves the settings be
//   gradelines <file>                    the grade line each track shares written to the file, for a map of them
//   fitreport <file>                     to the file: the tracks off the terrain model, the switches off their plane, the rails on common timbers apart in height
//   gradeline <lift m|off|on|whole 0/1|state>   the common grade line of the route open in the profile tool: its design lifted and applied, the route taken off it and back
//   trackheights <file>                  the heights of the ends of all the paths and how each track stands to the terrain model
//   profiledump <file>                   the route open in the profile tool to the file: its heights and the points of its grade line
//   fittedstate [reload]                logs how many tracks have their grade line fitted, and which; reload: read again from the //$t lines
//   trackterrain <pull|restore|list> [track]...   the terrain drawn to the tracks (none: the one selected), or their formations taken out of
//                                        it, as the panel of the tracks; list: the names of the formations and the other modifiers logged
//   terrainhash                          a hash of the heights of the terrain chunks in memory, to compare the ground two builds made
//   rebuildall                           the geometry of every path in the sections made already laid anew, the time it took logged,
//                                        and the 3d sleepers of all the tracks laid anew, timed apart
//   sleepercheck                         the 3d sleepers of all the tracks checked for beams over each other and rails without enough under them
//   beams <track> <z from> <z to>        the beams the track lays with their middles between the two z
//   sharedzones <track>                  where the timbers shared with other tracks reach along the paths of the track and past its ends
//   ride <track> [path] [s]              the camera riding along the track from the distance on the path, looking towards the growing distance
//   ridewalk <metres> [choice]           the ride moved ahead (negative: back) as far, the switches from their blades left by the path of the
//                                        choice (0 straighter, 1 the other); logs the place and whether any switch was thrown on the way
//   ridejump <-1|1>                      the ride over to the track alongside on the left or the right of the way ahead
//   rideahead, rideprobe, rideleave      logs the switch ahead from its blades / logs the place of the ride / ends the ride
//   minimap <0|1|2>, stations            the minimap shown or hidden (2: the whole scenery in it) / logs the stations the W4 name with their stops
//   station <text>, minimapclick <x> <z> the camera to the next stop of the station whose name holds the text / as a click on the map there
//   trackcant <track> <path> <start mm> <end mm>   the cant typed into the field of the inspector: the tracks joined at the ends follow,
//                                        in the same undo step
//   routegauge <mm> [track]              the rail axes distance of the norms set as the route tool sets it, the line of the track opened in
//                                        it first unless it's open already
//   tracksetdelete <name>...             the tracks made the set, one too, and deleted as Del deletes the set
//   mark <label> <track> <start|end>     the height of the end of the first path kept, for expect lift
//   expect cant <track> <start|end> <mm> <tolerance mm>   the cant at the end of the first path, as the inspector shows it
//   expect joint <track> <start|end> <gap m> <angle deg> <cant step mm>   the end of the first path against the end of another track
//                                        nearest to it within 1 m: the gap, the kink and the step of the cant between them, each at most
//   expect records <name> <count> [kind] the records of the switch store of the name, with the connections having the switch among theirs
//   expect shaped <switch> <yes|no>      the switch keeps the shape its record says, or was bent out of it
//   expect wings <m>                    no wing rail of any track is laid farther out from its own rail
//   expect speed <track> <km/h> [tolerance], expect gauge <track> <m> [tolerance]   as editor_track::velocity gives it / the gauge
//   expect track <name> <present|removed>
//   expect route <track> <in|out>        the track is a part of the line open in the route tool, or not
//   expect plan <m>, expect plan none    the line of the route tool is at most as far from its tracks, or it shows none for tracks bent freely
//   expect norms gauge <mm> [tolerance]  the rail axes distance of the norms the tracks are laid to
//   expect findings <note|warning|block|any> <least> <most>   how many of the tier the last check of the norms found (normsreport)
//   expect height <track> <start|end> <m> <tolerance>   the height of the end of the first path
//   expect lift <track> <start|end> <label> <m> <tolerance>   how far the end of the first path is above the height marked
//   expect includes <track> <count>      the includes whose parameters name the track: the model and the events of a turntable
//   expect status <text>                 the status of the switch tool, as its panel shows it, holds the text (the rest of the line)
//   expect statuslacks <text>            the status of the switch tool doesn't hold the text
//   expect refusal <holds|lacks> <text>  what the cursor tells while it's shown holds the text, or doesn't
//   expect statusline <holds|lacks> <text>   the status line of the editor holds the text, or doesn't
//   expect laycursor <x> <z> <tolerance> the point the line of the lay tool goes to from its last point, in the plan
//   expect terrain <grow|area|prompt> <0|1>   the terrain model made under the tracks as they're laid / around the camera within the
//                                        download area / the question of the terrain open
//   expect laypanel <ready|clicking|laid|extending> <shown|folded>   the state of the panel of the lay tool, as its step tells it, and
//                                        whether its settings are shown or folded to the line of their summary
//   expect switchpanel <ready|dragging|placed|selected>   the state of the panel of the switch tool, as its step tells it
//   expect steps <count>                 the steps of the history Ctrl+Z takes back, the ones made together counted once
//   modelediting <0|1>                   the editing on the model on or off for the run (the setting isn't kept); then a track may be named
//                                        @<line>.<index>, the track of the line of the model at the index from its start
//   modelplan <track>, routeradius|routecant <vertex> <value>, routemove <vertex> <x> <z>   the route design opened on the line of the
//                                        track, a field of a curve typed into, a vertex moved
//   modelsplit <m>, modeljoin <x> <z> <x> <z>, modeldelete   the line of the model open in the route design split at the distance from
//                                        its start, its free end at the first point joined to the free end of another line nearest the
//                                        second, deleted; modelselect|modeldel <track>: selected, deleted as Del deletes it;
//                                        modelrename <track> <name>: renamed as the inspector renames it
//   modelwait, modelanswer <yes|no>      until the scenarios of the map are looked through / the window asking answered
//   modelmark <label>, modeltracks       the network of the model kept for expect modelsame / the lines and their tracks logged
//   expect managed <track> <line|none|any>, expect modellines <count>, expect modelkept <present|absent|lines <count>>,
//   expect modelends, expect modelrefused <0|1>, expect modelmessage <holds|lacks> <text>, expect modelvertex <line> <index>
//   <radius|in|out|cant> <value>, expect modelsame <label>, expect hand <line> <0|1>, expect question <none|hand|waiting|scenarios> [what]
//                                        the editing on the model (editormodemodel.cpp, tests/editor/README.md)
//   modelturnoutside <track>, modelgrade <track> <m> <height> <vertical radius>, modelvertexadd <m>, modelvertexdel <index>   a turnout
//                                        given the other side, a break of the grade line put in the profile and applied, a curve added
//                                        to the line open in the route design or taken out (E4b)
//   expect handlines <count>, expect modelnodes <count>, expect modelproposal <holds|lacks> <text>, expect modelgrades|modelvertices
//   <line> <count>, expect modelvertexat <line> <index> <x> <z> <tolerance>, expect modelpreview <shown|none>, expect modelspacing
//   <line> <other> <m> <low> <high>      the editing on the model of E4b (editormodemodel.cpp, tests/editor/README.md)
//                                        each expect logs SELFTEST PASS or SELFTEST FAIL; a failed one, or a command no group takes,
//                                        makes the run end with editor_selftest::failed_exit_code
//   setup [<key> <value>]..., setupwindow [close]   the assumptions of the project set as the Start of their card sets them, the keys
//                                        of their record over the ones there are (norms, speed, traffic, track, gauge, rail); their window
//   expect setup none|<key> <value>, expect setupmark <present|absent>   the assumptions of the scenery, their line in it (editormodesetup.cpp)
//   expect layspeed <km/h>               the speed the lay tool lays at
//   quit                                 logs SELFTEST result: <failed> failed of <expectations>, the editor closes
void editor_mode::selftest_step()
{
	auto &test{m_selftest};
	if (false == test.loaded)
	{
		test.loaded = true;
		auto const *file{selftest_script("EU07_EDITOR_SELFTEST")};
		if (file == nullptr)
			return;
		std::ifstream stream(file);
		std::string line;
		while (std::getline(stream, line))
			// an indented comment or a line of blanks is no command either
			if (auto const first{line.find_first_not_of(" \t\r")}; first != std::string::npos && line[first] != '#')
				test.lines.push_back(line.substr(first));
		WriteLog(std::format("SELFTEST: {} steps from {}", test.lines.size(), file));
		// the lay tool lays the bends whatever the orthophoto of the settings of the player: a case traces the photo by laymode traced
		m_lay.mode = lay_mode::straights;
	}
	++editor_selftest::frames();
	// how long each frame took, for the longest one perf tells
	{
		static auto last{std::chrono::steady_clock::now()};
		auto const now{std::chrono::steady_clock::now()};
		auto const frame{std::chrono::duration<double, std::milli>(now - last).count()};
		last = now;
		editor_selftest::frame_longest() = std::max(editor_selftest::frame_longest(), frame);
		if (frame > 33.0)
			++editor_selftest::frames_slow();
	}
	// the gesture of the clip being recorded, its bottom left corner where the clip has it
	if (false == test.badge.empty())
	{
		auto const words{gesture_picture(test.badge)};
		auto const height{std::round(ImGui::GetTextLineHeight() * 1.6f)};
		auto const pad{std::round(height * 0.25f)};
		ImVec2 const at{test.badge_at.x + pad, test.badge_at.y - pad - height};
		auto &list{*ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
		list.AddRectFilled(ImVec2(at.x - pad, at.y - pad), ImVec2(at.x + gesture_width(height, words) + pad, at.y + height + pad), IM_COL32(16, 20, 26, 225), pad);
		gesture_draw(list, at, height, words, IM_COL32(235, 235, 235, 255));
	}
	if (test.wait > 0)
	{
		--test.wait;
		return;
	}
	while (test.next < test.lines.size())
	{
		std::istringstream words(test.lines[test.next++]);
		std::string command;
		words >> command;
		if (command == "wait")
		{
			words >> test.wait;
			return;
		}
		auto const result{selftest_dispatch(command, words)};
		if (result == selftest_result::pause || result == selftest_result::again)
		{
			if (result == selftest_result::again)
				--test.next;
			return;
		}
		if (command == "quit")
		{
			if (false == test.quitting)
			{
				WriteLog(format("SELFTEST result: %zu failed of %zu", editor_selftest::failures(), editor_selftest::expectations()));
				WriteLog("SELFTEST done");
				test.quitting = true;
				test.wait = 30;
				--test.next;
				return;
			}
			// a script ends without the question about what isn't saved
			m_leave_confirmed = true;
			Application.queue_quit(true);
			return;
		}
		// a command no group took does nothing: a script mistyped, whose expectations after it would pass for nothing
		if (result == selftest_result::unhandled)
		{
			++editor_selftest::expectations();
			++editor_selftest::failures();
			WriteLog("SELFTEST FAIL " + command + ": no group took the command");
		}
	}
}
