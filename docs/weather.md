# Weather: clouds, fog and precipitation

The weather of a scenery is a set of cloud layers, a fog and a precipitation. The simulation keeps it
(`environment/weather.h`), the OpenGL 4.6 renderer draws it: volumetric clouds with their shadows on the ground, and a
fog with the shafts of the sun and the light of lamps and headlights in it (see `opengl46-renderer.md`, *Weather*).

A scenery describes it in a `weather` section. A scenery without one is drawn from its `atmo` section as before: the
overcast gives the clouds and the precipitation, the fog range the visibility. Whatever sets the old overcast or fog range
while the simulation runs (the sliders of the user interface, the `__simulation.weather` memory cell, the `setweather`
command of the network) does so too, and the clouds and the visibility follow it.

While the weather is described, the overcast and the fog range the rest of the simulation goes by (lamps turning on, the
sound and the look of the rain, friction, the `__simulation.weather` memory cell) are worked out from it.

## The weather section

```
weather
  metar "27015KT 3000 -RA BR BKN008 OVC015 08/06"
  visibility 12000
  haze 800
  groundfog 40 180
  fognoise 0.6
  clouds cumulus sct 1100 2600
  clouds cirrus 3 8500 9200 0.8
  precipitation rain 0.5
  cloudwind 250 12
  temperature 8
  elevation 310
  seed 7
endweather
```

Every entry is optional and they may come in any order; a later entry changes what an earlier one (or the report) set.
The section wins over an `atmo` section, wherever the two are in the scenery. Heights are in metres above the ground
reference (see `elevation`).

| Entry | Meaning |
|---|---|
| `location latitude longitude` | where the scenery lies, in degrees, for `climate`. Without it the place the editor keeps for the scenery (the origin of its aerial photos) is taken, and without that the middle of Poland |
| `climate [kind]` | the weather the place has in the month of the simulation (see *The weather of the climate*), in place of everything set before it; the entries after it change it. Give `location` and `seed` before it |
| `metar "report"` | a weather report (METAR) read first: the wind at the ground with its gusts (`27015G25KT`), the visibility, the present weather (rain, snow, drizzle, mist, fog, shallow and patchy fog, haze, showers, thunderstorms), the clouds with their heights in feet, the vertical visibility, the temperature and the dew point. The station, time, pressure, runway visual range and anything after `TEMPO`, `BECMG`, `NOSIG` or `RMK` are skipped. Reports name only the convective genera (`CB`, `TCU`); the others are taken from the height, the amount and the precipitation (low and broken: stratocumulus; low, overcast and precipitating: nimbostratus; very low: stratus; middle: altocumulus or altostratus; high: cirrus or cirrostratus) |
| `visibility m` | meteorological visibility at the ground: how far a dark object is still seen against the horizon (5% contrast) |
| `haze m` | how fast the haze thins out with the height: it is e times less dense this many metres higher. Low for a mist, high for a dusty or smoky air |
| `groundfog thickness visibility` | fog lying on the ground, this many metres thick, with this visibility inside it. It fills the valleys below the ground reference too. `0` removes it |
| `fognoise 0..1` | how patchy the ground fog is |
| `clouds genus amount base [top [density]]` | a layer of clouds (at most 4, the ones covering the most are kept). The genus: `cumulus` (`cu`), `towering_cumulus` (`tcu`), `cumulonimbus` (`cb`), `stratocumulus` (`sc`), `stratus` (`st`), `nimbostratus` (`ns`), `altocumulus` (`ac`), `altostratus` (`as`), `cirrus` (`ci`), `cirrostratus` (`cs`), `cirrocumulus` (`cc`). The amount: `few`, `sct`, `bkn`, `ovc`, or oktas 0..8. Without the top the layer gets the typical depth of the genus; the density multiplies the typical one (0..4) |
| `noclouds` | removes the layers set before (by a report, say) |
| `precipitation kind [intensity]` | `rain`, `snow`, `auto` or `none`, intensity 0..1. With `auto`, where the moisture of the air is described (a dew point, a humidity, a report with one, the climate), snow falls up to a wet-bulb temperature of 1 degree: in dry air at a few degrees above zero, in saturated air only just above it; without the moisture up to an air temperature of 1 degree, as the overcast above 1 always did. `rain` in a frost is freezing rain, which glazes the wires |
| `wind direction speed [gust]` | the wind at the ground: where it blows from (degrees from the north, clockwise), its mean speed and the speed of its gusts in m/s (without the gusts: half as much again). The wind of the simulation (the smoke, the grass, the rain, the drifting snow) follows it, wandering between lulls and gusts, and the clouds go the same way half as fast again. Without it (and without a report) the simulation keeps its light changing wind of up to 4 m/s |
| `cloudwind direction speed` | the wind at the height of the clouds: where it blows from (degrees from the north, clockwise) and its speed in m/s. The higher the layer, the faster it goes |
| `temperature degrees` | the air temperature, applied with the weather, the same all day |
| `temperaturerange lowest highest` | the lowest and the highest temperature of the day: the air temperature follows the time of the day between them, lowest about 5 and highest about 15 o'clock |
| `dewpoint degrees` | the dew point: the moisture of the air |
| `humidity percent` | the same given as the relative humidity at the temperature set before it |
| `elevation m` | world height (y) of the ground the heights of the weather are counted from. By default the ground under the camera where the simulation starts; give it for hilly sceneries, so the clouds and the valley fog stay at the same height whichever place the simulation starts at |
| `seed n` | another arrangement of the clouds |
| `snowcover depth [drift [loose]]` | snow lying from the start: its depth over open flat ground in metres, how far the wind has worked it into drifts (0..1, by default 0.5, the drifts turned to the wind at the ground of the section) and how much of it the wind can still carry (0..1, by default 0.5). Applied once: a later change of the weather keeps the snow as it lies then |
| `ice thickness [snow]` | ice on the water from the start: its thickness on still water in metres (flowing water gets what the same frost makes on it; 0: open water) and the snow lying on it in metres, none by default. Without the entry the ice is the one the climate of the place makes up to the day. Applied once: a later change of the weather keeps the ice as it is then, and the first report of the live weather replaces it with the ice of the days before at the place |

What each genus looks like:

| Genus | Drawn as |
|---|---|
| cumulus, towering cumulus | heaps with flat bases and rounded tops of different heights; towering ones a few kilometres tall |
| cumulonimbus | storm towers up to the tropopause, whose tops spread into anvils |
| stratocumulus, altocumulus | lumpy sheets; altocumulus higher, thinner and of smaller lumps |
| stratus, nimbostratus | even, grey sheets; nimbostratus thick and dark, the rain cloud |
| altostratus | a thin, even veil the sun shines through dimly |
| cirrus, cirrostratus, cirrocumulus | thin sheets of ice high up: strands drawn out along the wind, an even veil, small ripples |

## The weather of the climate

`climate kind` in the weather section (or in the text given to `__simulation.metar`), and the **Weather** window, make the weather
a place typically has in a month: the temperatures of the day, the dew point, the wind at the ground with its gusts, drawn from the
wind rose of the season, the clouds, the visibility, what falls and the snow lying. The kinds:

| Kind | Weather |
|---|---|
| `typical` | an average day of the month (the default) |
| `fair` | a high: little cloud, a wide range of the temperature, a light wind |
| `overcast` | a low grey sky, dry, the temperature nearly the same all day |
| `precipitation` | steady rain or snow from a thick layer |
| `showers` | passing showers from heaped clouds, gusty |
| `storm` | a thunderstorm: a cumulonimbus, heavy rain, strong gusts |
| `fog` | a still foggy day |
| `frost` | a winter high: clear, still, well below the average, from the east, over snow |
| `thaw` | mild wet air from the south-west over old snow, drizzle |
| `blizzard` | heavy snow in a strong wind over deep drifting snow |
| `gale` | a deep low passing: a very strong gusty wind from the west |
| `heat` | a hot spell |
| `random` | one of the above, each as often as the month has it: by its days with precipitation, fog and storms, its cloudiness, its snow |

The winter kinds come only in the months cold enough for them, the storms and the heat in the warm ones. `seed` before `climate`
makes the same day each time; without it it is another day each time.

The months are the climate normals of the weather station nearest to the scenery (within 150 km; the summit stations, Sniezka
and Kasprowy Wierch, are given to no scenery): 1991-2020 of 57 synoptic stations of IMGW-PIB, built into the simulator
(`environment/climatestations.cpp`). `tools/weather/imgw_normals.py --cpp environment/climatestations.cpp` makes that file again from
the public monthly measurements (it needs the network once). A `climate/stations.txt` in the folder of the simulator, which the
script writes too, takes the place of the table built in: for other normals, other stations, or wind roses of the stations
(`--roses`; the stations built in share typical roses of central Poland). With no station near, Lodz-Lublinek stands in: the
lowlands in the middle of Poland, away from the sea and the mountains.

Source of the data: Instytut Meteorologii i Gospodarki Wodnej - Panstwowy Instytut Badawczy; the data of IMGW-PIB were processed.

```
weather
  location 50.06 19.94
  seed 12
  climate blizzard
  visibility 400
endweather
```

## Where the weather comes from (weather.mode)

| `weather.mode` | Weather |
|---|---|
| `scenery` (the default) | as the scenery and the starter set it, and nothing else: the weather section, the old `atmo`, the temperature and the date of the starter |
| `preset` | a kind of the climate of the place (the table above) set by `weather.preset <kind>`, or `weather.preset random` (the default): one drawn as often as each comes in the month. Where the place of the scenery isn't known, the climate of the stand-in station |
| `live` | the weather now at the vehicle driven (the camera without one), from [Open-Meteo](https://open-meteo.com) (free, no key), on a scenery laid on the map: a `//$g` line of Rainsted in the scenery file or a file it includes near its top (the IRT sceneries), or the place the editor keeps for the scenery. Fetched when the scenery starts (the first report goes at once, with the snow lying there), then every `weather.live.interval` seconds of real time (60..300, 300 by default; the time of the simulation sped up doesn't bring the fetches closer, and none goes out in a pause) for the place the vehicle is at, the change going over two minutes. A failed fetch is tried again in a minute; until the first report comes, and on a scenery off the map or without the network, the weather of the scenery stands |
| `manual`, `auto` | the body of a weather section of `weather.manual` over the one of the scenery; `auto` as `preset` with `random`, but only where the place of the scenery is known |

In the mode `scenery` a weather section of a scenery is taken as it was before the weather model, so the existing sceneries look
and run as they did. `weather.scenerymodel yes` (off by default) takes it the way the other modes take their weather:

- the light under its clouds is the grey, dimmer one of a sky covered over (the sky and the fog greyer, the exposure 0.6 to 1.2 EV
  lower, the key light without the colour of a low sun);
- the wind group of its `metar` gives the wind at the ground with its gusts, not only the wind the clouds go with;
- the dew point of its `metar` tells the snow from the rain (see `precipitation`), not the air temperature alone.

The entries the weather model added to the section (`wind`, `dewpoint`, `humidity`, `temperaturerange`, `location`, `climate`,
`snowcover`) are taken either way: a scenery that has them was written for it.

The live weather is the weather now, so with it the simulation goes by the date and the clock of the system, whatever the scenario
and the starter set (`live_weather::active()`): the day of the year and its season are today's, and the clock is shifted to the one
of the system as `scenario.time.current` shifts it, the timetables with it. On a scenery off the map, or without the network, the
live weather doesn't start, and the date and the clock of the starter stand as in the other modes. With `weather.live.locktime yes` (the default)
the time can't go faster while the live weather goes (F6, the slider of the debug panel and `timespeed` are left without effect) nor
be set by hand (the window Time and environment, the sliders of the day and the time of the debug panel, the command `setdatetime`),
so the clock of the simulation stays the one of the system; `no` lets it go faster, the weather staying the one of now. The answer of Open-Meteo goes into the simulation as a
weather report (`environment/liveweather.h`, `environment/liveweatherreport.cpp`): the wind at 10 m with its gusts, the visibility,
what falls by the weather code of the WMO (the freezing rain and drizzle and the fog leaving rime too), the low clouds with a base the
spread of the temperature and the dew point gives, the middle and the high ones, the temperature and the dew point. The window
**Time and environment** shows the last report and the place it is of, with the source of the data named under it ("Weather data by
Open-Meteo.com (CC BY 4.0)"): the free API of Open-Meteo is for non-commercial use, its data under CC BY 4.0, which asks for the
source to be named where they're shown, and it takes fewer than 10 000 calls a day, 5 000 an hour and 600 a minute from one user.
One simulator fetches at most one report a minute (`weather.live.interval` 60..300 s of real time, the retry after a minute), so it
stays far within them. The first fetch of a scenery also asks for the lowest and the highest temperatures of the 92 days before,
which the ice on the water comes from; the later ones ask for the weather of now only.

## Snow lying

The snow falls, lies, drifts and melts with the weather (`environment/snowcover.h`, kept by the simulation):

- it piles up while it snows, about 7 cm an hour in the heaviest snowfall of a frost, less near zero, where the new snow is
  denser (by the wet-bulb temperature of the air it falls through); it settles as it lies, faster in the warmth, melts above
  zero (3 mm of water a degree and a day, more in the rain), and dry air and wind take a little of it straight off;
- the wind at the ground (the wind of the simulation, gusts included) carries the loose snow along the ground once
  it is over about 4 m/s for new dry snow, more for old, crusted or wet snow, and the more the stronger it is (the cube of the wind
  over the threshold). As long as it carries it, the drifts grow and turn to it; new snow falling in a calm evens them out;
- in a wind, the falling snow sticks to the faces turned to it (poles, signals, walls; not drawn on the vehicles), best when it is wet,
  at a wet-bulb temperature about zero, and goes in the warmth and, slowly, in dry air;
- the ice on the wires grows too: the glaze of freezing rain, the rime of a freezing fog or of saturated air in the wind and a sleeve of wet snow, with
  its thickness and density. Nothing reads it yet; it is there for the look of the catenary and the contact of the pantographs.

Both renderers, OpenGL 4.6 and Vulkan, draw the snow with `gfx.snow drifts` (or `surfaces`, see below), the same way and from the
same shaders (`snow.glsl`, `snow_drift.comp`, `snow_settle.comp`, `snow_surface.*` of `shaders/common/`;
what is worked out when is `gfx::SnowDrifts` of `rendering/common/snowdrifts.h`). It is off by default (`gfx.snow no`): the
existing sceneries look as they did until the player turns it on. The snow in the physics (`physics.snow`, off by default too: the
snow lying on the tracks holds the trains back) is the same with either renderer.

What the renderers draw:

- on every surface lit in the open, by how much it faces the sky and how deep the snow is: thin snow lies in patches on flat ground
  only, deeper snow on steeper slopes too. Nothing lies under a roof, a bridge or in a tunnel, on the vehicles and inside them,
  on the water and on the grass, whose blades stick out of it by what they are taller than it is deep;
- around the camera (as far as the maps of `gfx.skyvisibility` reach: 192 m at the medium level), from the shape of the scenery
  seen from above, how the wind worked the snow: the drifts in the lee of what stands in its way (as long as about 10 to 15 times
  the height of the obstacle, never higher than it), less in front of it with a gap swept at its foot, the hollows, ditches and
  cuttings filled, the crests and the slopes facing the wind blown bare; over the tracks the snow is kept 3 cm under the top of the
  rails, whose heads stay clean, the ploughs leave slopes beside them, and a road keeps a packed layer. Where the snow is deeper than
  a few centimetres it is a surface of its own over the ground, which buries what is lower than it (the foot of the poles, the
  sleepers, the grass, low fences). Past the maps the rails under more than 17 cm of snow are drawn white, as nothing buries them;
- the snow is whiter when new and dry, greyer when old and wet, soiled over the tracks and roads; its crystals glint in the sun up
  close, the wind leaves ripples on the drifts and blows streaks along it in a strong wind.

`gfx.snow surfaces` leaves out the surface of the drifts, `gfx.snow no` all of it. Without `gfx.skyvisibility` the snow lies evenly
on the surfaces turned up, and there are no drifts. In the **Weather** window (and in the editor, **Weather and time**) the depth,
the drifts and the looseness of the snow can be set by hand, and the snow made to go faster than the simulation, to watch it pile up,
drift and melt.

The drifts are worked out on the gpu again only when something they're made of changed: the maps (a tile worked out, the snow on
the tracks), the snow (its depth, the drifting, its wind) or the place of the camera (4 texels on). Then a quarter of the maps a
frame, all of them in 4 frames, and at once the first time and after a jump of the camera. The surface of the drifts is drawn by
blocks of 16 x 16 texels, the ones out of the view left out. The debug panel shows the gpu time of the last quarter worked out and
of the last surface drawn (the Vulkan renderer: the passes `snow drifts` and `snow` of its gpu times).

With `gfx.wetsurfaces yes` (off by default) both renderers show the water and the ice the weather leaves on the
surfaces in the open, as the physics has them on the rails: darker and glossier where wet, glassy where iced; none under a roof, a
bridge, in a tunnel or under the snow.

A downpour (an intensity of the rain over 0.55, the most of them from 0.85 on) leaves puddles a few metres across in random places of
the ploughed and the harrowed fields, in both renderers (`gfx.puddles`, on by default). They come up in some ten minutes and stand
there from the start when the scenery starts in a downpour. Once the rain is over they soak in within some two or three hours, more
slowly the more it still rains, and not at all in a frost (they go on looking like water then). The fields are told by
their texture: `uprawy/zaorane` and `uprawy/zbronowane` of the terrain, `farm02`, `farm03`, `farm08` and `field_plowed_*` of the older
sceneries (the last one is what the `farm` materials show in the autumn). Outside of the layers of the terrain
the material has to use the shader `default`, `default_1` or `normalmap`, without `weathering` or a tint. A simulation snapshot doesn't
keep them (they are those of the weather the scenery starts with), and with `world.planet` they come out coarse.

## Snow thrown up by the trains

A vehicle going through loose snow throws up a cloud of it (`gfx.snow.wake`, with `gfx.snow` and `physics.snow` on: it comes
from the snow lying on the tracks). How much depends on the snow and on the speed: none from a few millimetres, from wet or packed
snow hardly any, the full cloud from 10 cm of dry powder; hardly any up to 10 km/h, the full cloud from about 35 km/h. The first
vehicle meets the snow on the track, the ones behind it lift what lies beside the track; in a tunnel none lies there.

`gfx.snow.wake` has three levels:

| `gfx.snow.wake` | what is drawn |
|---|---|
| `no` | nothing |
| `medium` (the default; `yes` is the same) | the haze of the snow on a map of 3 m a texel, and up to 700 particles a vehicle for the 32 vehicles nearest the camera within 110 m of it |
| `max` | the haze on a map of 1.5 m a texel, and up to 1400 particles a vehicle for the 48 vehicles nearest the camera within 200 m of it |

The cloud has two parts:

- **the haze**: the snow hanging in the air over the track. Each vehicle stirs the air over the places under it; the cloud is
  low and thin under the first vehicle, grows along the train up to the roofs, rolls up higher and wider than the train behind
  its last vehicle, where it is thickest, follows the train a little, drifts with the wind at the ground, and thins and settles:
  thick for a few seconds, gone in 10 to 15, sooner in the wind. The renderers draw it as fog: a map of the ground 768 m
  across around the camera holds how thick the haze is, how high it reaches and at what height it lies, and the fog volume of the
  main view takes it into its density. So it is lit as the fog is (the sun and its shadows, the shadows of the clouds, the lamps
  and the headlights, which show as beams in it), it has the colour of the light around, not white whatever the light, and it
  costs the same however many vehicles there are. It needs the fog volume (`gfx.fog 1`, the default); with the fog drawn along
  the ray only (`gfx.fog 0`) there is no haze;
- **the particles**: soft puffs coming out from under the floor all along a vehicle, thrown out to either side, gone in two or
  three seconds. They are the detail of the cloud next to the camera, and all of it in the views which have no fog volume (the
  mirrors, the reflections): the vehicles further from the camera than the table says throw none.

Only what can be seen is worked out:

- the haze goes into the map only where the main view can show it: within the distance the fog lets one see (twice the
  fog range, where the renderers stop drawing the scenery as well; and the depth of the fog volume, `gfx.fog.range`), over the ground the view takes in, with a margin of 10 degrees to
  either side and 30 m all around the camera. The fog volume of the main view is the only reader of the map; with a headset, more
  viewports or the debug camera the haze is worked out all around;
- the vehicles stir the haze as far as it can be seen and as far beyond as the camera gets while a cloud hangs (15 s at the
  speed of the camera), 900 m at most. A camera standing in thick fog leaves the trains it can't see alone; one in a train
  at speed stirs all of the 900 m;
- the air inside the vehicle the camera is in is clear of the haze (the box of its width, height and length), so the cab doesn't
  fill with it when the train meets another one or runs in its own cloud;
- a vehicle standing, or on a track with no snow to lift, throws no particles and holds no source of them.

The debug panel shows how many slices of the haze are in the map and how much of the map was given to the gpu in the frame.

Why the cloud isn't made of particles alone: it was at first, with a source under each wheel set and particles kept for up to
half a minute. A vehicle then took 48 000 places of particles (all of them simulated and looked through every frame, used or
not), the particles of a long train in deep powder were half a million billboards of 2.4 m drawn over one another, and behind
the last vehicle the sources of its wheel sets showed as separate jets. The haze has no such places, and the particles take 700
or 1400 places a vehicle, only for the vehicles within the reach of the particles of the camera (110 or 200 m).

The sources of the particles are a fixed number, 32 at `medium` and 48 at `max`, made together the first time a vehicle throws up
snow within their reach of the camera, so the storage of the particles on the gpu is laid out once and a train coming near doesn't
make it lay them out again, and a train far from the camera costs no particles at all. Their places grow with the fidelity of the
smoke, up to 131 072 for all the sources together (a quarter of the places of particles of the gpu).
A vehicle stirs the haze from the first time it throws up snow. While it's within the reach of the particles it's lent a free
source, the nearest to the camera first, and keeps it up to a tenth further than the reach. A source given back (the vehicle went
beyond that, left the tracks, or a snapshot was put back) throws no more and is lent again only once the particles it threw are
gone, so none of them goes over to another vehicle. When there are more vehicles within the reach than sources, one 25 m or more
nearer the camera than the furthest with a source gets that source once its particles are gone; the ones without a source show
their cloud with the haze. Putting a snapshot back clears the haze, which hung where the vehicles were before.

## In a network session and in a test run

The weather model isn't kept the same on the machines of a network session yet: each would work out a weather of its own from
its own `eu07.ini`, its camera and the live reports, and the physics of the vehicles would go apart. So in a network session
(`network.server` or `network.client` in `eu07.ini`) it is off, whatever `eu07.ini` says: `physics.weather 0`, `physics.snow 0`
`weather.mode scenery` and `weather.scenerymodel 0`, the log says so at the start, and the **Weather physics** window has nothing to set. The weather is the
one of the scenery and the starter, as before the weather model. What only draws (`gfx.snow`, `gfx.wetsurfaces`, `gfx.precipitation.flakes`) is left to each
machine: it changes nothing in the simulation.

A test run (`--test`) turns the same settings off, so the `eu07.ini` of whoever runs a scenario test doesn't decide its result:
the live weather would put the date and the clock of the system in place of the scenario's, a random preset would change the run,
the weather in the physics the braking and the adhesion the test checks.

## Fog over the water

Apart from the fog of the weather, the simulation keeps the fog which rises over the rivers, the ponds and the lakes
(`environment/waterfog.h`), from the air of the weather and the temperature of the water (`environment/waterice.h`: the water
follows the air of the days before, a pond over about two days, a river over about five). Nothing draws it yet and nothing in
the vehicles or the drivers reads it; the **Weather** window shows it.

- The steam fog comes over water warmer than the air, where the air saturated at the water, mixed with the colder air over it,
  holds more vapour than it can: over any warmer water in saturated air, and in drier air only over water warm enough (about
  4.5 degrees warmer than air of 2 degrees at a humidity of 95%, 6 at 90%, 8.5 at 80%, 10 at 70%). It is the fog of the autumn
  dawns over a river still warm, and of a frost coming over open water. A strong wind leaves less of it, the ice none.
- The fog of the valleys comes in a clear night with little wind (up to about 2.5 m/s, none of it left at 5 m/s), as the air cools
  past the dew point it had, and goes with the wind, under the clouds, in the rain and as the day warms the air up. It needs the
  moisture of the air described (a dew point, a humidity, a report with one, the climate, the live weather): without it the air
  is never taken past its dew point, and only a mist comes.

The numbers of the two fogs (how thick, how deep, how fast they come and go) are starting values.

With `gfx.water.fog yes` in `eu07.ini` (`no` by default) the simulation also keeps a map of the water around the camera
(`environment/watermap.h`, `rendering/common/watersurroundings.h`), which will tell the renderers where that fog lies: a square
of 2560 m in cells of 8 m, each with the distance to the nearest water (up to 400 m) and the level of that water. The water is
what the scenery draws with the `water` and `water_specgloss` shaders, where it lies nearly flat, and the bodies of water of the
heightmap terrain; water which is a part of a model isn't found. The map is made anew as the camera goes 320 m from its middle,
and when the water around changed. The **Weather** window shows the water found at the camera. Nothing is drawn of it yet.

## Changing the weather while the simulation runs

The `__simulation.metar` memory cell holds a report of the weather the simulation goes to. Setting its text (with an
`updatevalues` event, or from a script) changes the weather: the text is a report, or entries of the weather section
(`visibility 800 groundfog 60 300 clouds stratus ovc 150 400`); its value 1 is the time of the change in seconds. A text
of an event holds spaces only in quotes (`"clouds cumulonimbus bkn 900"`); without them the words are separated with commas
(`clouds,cumulonimbus,bkn,900`), those of a report with underscores too (`24015G25KT_4000_TSRA_BKN030CB`). The entries of
the section don't take underscores, and a semicolon without quotes ends the text of the event. The change goes smoothly:
the layers of the same genera change their sizes and heights, different ones fade out and in. A change of the old overcast
or fog range takes over the clouds or the fog at once, as it always did.

The weather can also be changed in the editor (**Weather and time**, *Clouds, fog and weather report*) and in the
**Weather** debug window of the renderer. These change the weather of this computer only; they are not sent over the
network.

## What the weather made of the old overcast looks like

| Overcast | Clouds |
|---|---|
| up to 0.5 | fair weather cumulus, more and taller with the overcast, and a high cirrus |
| 0.5 to 0.9 | a broken stratocumulus sheet and altocumulus above it |
| 0.9 to 1 | an overcast stratocumulus sheet and altostratus |
| above 1 | nimbostratus, lower and denser the heavier the precipitation, with cumulonimbus above 1.6 |

The visibility is 2.5 times the old fog range, divided by the overcast as the old fog was. The old fog thinned out
a dark object to 5% at 1.7 fog ranges, the new one at the visibility: the two cross about where the old fog took a
third.

The cloud model of the `sky` section (`Global.asSky`) and the model of the starry dome (`skydome_stars.t3d`) are no
longer loaded: the clouds come from the weather, the stars from a catalogue built into the simulator (the Yale Bright Star
Catalogue, 5th edition, about 9100 stars down to magnitude 6.5), turned with the sidereal time of the scenery.
