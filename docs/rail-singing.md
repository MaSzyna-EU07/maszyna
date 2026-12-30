# The singing of the rails

The rails sing as a train comes: a high ringing heard from the rail next to the listener well before the train arrives,
lost in the noise of the train once it's near. The sound came in #584 and was adjusted in #655, #661, #685, #786 and in
the change that took it away from under the train and shifted it with the move of the listener. This note says where every number of the model comes from, as issue #692 asks:
from a standard, from the literature, or "by ear" when it was set by listening to one recording.

The code is in `audio/railsingingmodel.*` (the model, no simulation in it, unit tested in
`tests/unit/test_rail_singing.cpp`) and `audio/railsinging.*` (the rails and the trains around the listener). Every
constant is in `audio::rail_singing::tuning`; the ones `eu07.ini` sets are listed at the end.

## Where the sound comes from

One point source is played for each of the two lines of rails nearest the listener: **the rail by the listener**, its point
nearest the listener, which moves along the rail with the listener. Its volume is that of the trains along the rail, as far
as the way along the rails lets their sound through (below).

- **Near the train it falls silent.** From `near_from` (60 m along the rails) in, the singing is lost in the noise of the
  train, and from `near_to` (20 m) in it isn't heard at all: 10-20 m from a train only its wheels, its air and its engines
  are heard, which the vehicles play themselves. Where the walks along the rails both ways find the same train, the listener
  is beside it or under it, and nothing is played. So neither a listener by the track nor one in a cab hears the singing
  of a train they stand by or ride in.
- **The pitch follows the move of the listener.** The rail stands still. Its point played moves with the listener, so the
  audio gives it no Doppler shift of its own, and the effect shifts its pitch itself (`ListenerPitch`), as OpenAL shifts a
  still source for a moving listener: by `sound.doppler` (default 0.25) times the speed of the listener towards where the
  sound comes from over the speed of sound (343.3 m/s, `speedOfSound`). The sound comes along the rail from the trains of
  both ways, played as one, so the speed along the rail counts towards the way ahead with the share of the sound power its
  trains give, less that of the way behind. Riding at 100 km/h towards a train it is about 2% higher (0.35 of a
  semitone), riding away as much lower; a listener standing still hears it as it is. The speed of the listener is taken
  from the move of the camera, a jump of the camera faster than 250 km/h (the limit the audio sets the speeds of sounds to)
  leaving it as it was.

So a listener standing by the track hears the rail sing as a train comes, louder and louder, then its noise takes over as
it runs in, and the rail sings again after it has gone. Before, the wheels of the nearest train were played too, from the
point of the train nearest the listener, and in a cab the listener heard those of their own train.

## How loud a train is

### Speed and axle load: CNOSSOS-EU

The source is the rolling noise of an axle in the third of an octave the rail sings in, 1250 Hz (`bandFrequency`; the
close tones of the recording lie at 1.2-1.5 kHz). It follows CNOSSOS-EU, Commission Directive (EU) 2015/996, Annex II,
section 2.3.2:

- (2.3.7): the total effective roughness is the energy sum of the roughness of the rail and that of the wheel, plus the
  contact filter A3, which "depends on the rail and wheel type and the load".
- The roughness is given against the wavelength and turned into a frequency by f = v / lambda, so at the fixed band of
  the singing a faster train excites the rail with a longer wavelength.
- (2.3.8): the sound power of the track is L_W,0,TR,i = L_R,TOT,i + L_H,TR,i + 10 lg(N_a). The transfer function L_H
  depends on neither the speed nor the load, so it drops out of a level taken against another speed and load.

The tables are those of Appendix G:

- Table G-1, the roughness of the rail of an "average network (normally maintained smooth)" and of a wheel braked with
  composite blocks.
- Table G-2, the contact filter of a wheel of 920 mm under 25, 50 and 100 kN. The table heads these "axle load"; read so,
  every rail vehicle (above 10 t an axle) would fall beyond its last column. The contact patch the filter is of is that of
  one wheel, and read as the load of a wheel (half the axle load) the columns span axles of 5 to 20 t, so the model reads
  them per wheel. This is the model's reading, not something the Directive says.

Between the bands the values are interpolated on a logarithmic scale of the wavelength (the Directive averages the two
bands "energetically and proportionally"), between the loads on a logarithmic scale of the load. Beyond the table the
last value holds.

What comes out, against 4 axles of 20 t at 100 km/h, before the coming in of the slowest trains (below):

| speed | 12 t (EMU) | 20 t (locomotive) | 22.5 t (loaded wagon) | 30 lg(v / 100) |
|---|---|---|---|---|
| 60 km/h | -5.0 dB | -6.3 dB | -6.4 dB | -6.7 dB |
| 100 km/h | +1.9 dB | 0.0 dB | -0.1 dB | 0.0 dB |
| 160 km/h | +7.0 dB | +6.4 dB | +6.4 dB | +6.1 dB |
| 200 km/h | +8.8 dB | +8.4 dB | +8.4 dB | +9.0 dB |

- For a 20 t axle it is within 0.6 dB of the 30 lg(v) known for rolling noise (Thompson, *Railway Noise and Vibration*).
- A heavier axle is a little quieter in this band: its larger contact patch filters more of the short roughness. 22.5 t is
  as 20 t, the table going no higher. The faster, the less it matters.
- A heavy train is louder than a light one by its axles, not by their load (below).

`speed_silent` (50 km/h) is the "minimum speed of 50 km/h" of the same section, which CNOSSOS uses to reckon the rolling
noise of slower trains as that of 50 km/h, slower trains being heard by their brakes, traction and impacts. The model
takes it as the speed up to which the rail doesn't sing at all, so a crawling train is silent (as #685 asked). From there
the sound comes in up to `speed_full` (70 km/h), by ear. `source_cap` (3, about 250 km/h) is by ear.

### Every axle

The axles add up as sound powers, the 10 lg(N_a) of (2.3.8):

- The rail by the listener hears every vehicle of the train, each taken at its distance along the train from the vehicle
  nearest the listener, and losing on that way what the rail takes (`EffectiveAxles`). A volume of 1 is for
  `axlesReference` axles (4, a locomotive), so 16 axles near the listener give twice the volume.
- A vehicle whose data tells no axles is taken as of 4, as the collisions take it.
- They are capped at `axlesCap` (2.5, by ear).

The load of the axles is the mean of the consist (`TotalMass / NAxles`).

### The overall volume

`volume` (0.14) is reckoned, not yet set by listening. It was 0.45 up to the change that lowered it, set in #584 when
the axles of a train didn't count and the speed gave at most 1.5. Since #786 a long train gives up to 2.5 times the
volume of a locomotive and a fast one up to 3 times, so a passenger train at 160 km/h drove the sources past their full
volume from 200 m away. 0.14 takes 10 dB off every train, about half as loud to the ear. `audible` went down with it, so
a train is heard from as far as before.

### The way along the rails

By ear, set so that on a welded rail in the quiet a heavy or fast train is heard from about 2 km, a jointed line carrying it
much shorter:

- `decay_welded` (0.012 dB/m): what the rail itself takes. EN 15461 measures the track decay rate in dB/m per third of an
  octave, but can't measure much below 0.1 dB/m (issue #692), so this needs a source of its own.
- `loss_joint` (0.5 dB a joint, the joints counted from the existing sound distance of the track) and `loss_switch`
  (3 dB a switch).
- `search_distance` (2500 m), `fade_far` (100 m), `fade_depth` (30 dB) and `fade_power` (2): the coming in of a far
  train, so that it doesn't start with a step at the end of the search.
- Tunnels and bridges make the rail 1.3 and 1.5 times louder, as they do the vehicles.

What that gives against the full sound of the rail, before the volume of the train; a train is played while it's above
`audible` (0.001, at the `volume` of 0.14 that is -43 dB):

| along the rails | welded | jointed, rails of 25 m |
|---|---|---|
| 200 m | -5 dB | -9 dB |
| 500 m | -15 dB | -25 dB |
| 1000 m | -30 dB | -50 dB |
| 1500 m | -43 dB | -73 dB |
| 2000 m | -53 dB | -93 dB |

A locomotive at 100 km/h (4 axles of 20 t, 0 dB) is heard to about 1.5 km on a welded rail and 900 m on a jointed one;
a long train of heavy axles at 160 km/h (about +14 dB, the axles capped) to about 2.4 km on a welded rail.

### The parts of the sound

The sound itself, its spectrum and its parts (the singing, the near and far smacks, the near and far plums), is as in #584,
built from a recording. The voice of #786, the steady tones of a recording under a train, went with the wheels. Without
it the parts are scaled to the same peak of what a near train gives, -3 dB of the full scale, which leaves them as loud
as they were (the singing 0.002 dB louder). Their constants (`smack_*`, `smacks_near`, `smacks_far`, `plums_*`) are by ear.

## In a cab

### What a cab takes of the noise outside

The singing is rolling noise in the third of an octave of 1250 Hz, so what counts is how much the cab takes of the rolling
noise outside about 1 kHz. No measurement of the level outside and inside a cab at once, band by band, was found in the
open literature, so the loss is taken from the levels measured in cabs against the pass-by levels of the same kind of
vehicles:

- **In the cab of an EU07 and an ET22.** Tomaszewski and Orczyk measured the level in running locomotives at 1.6 m above
  the floor, 0.1 m from the driver's ear (PN-K-11000):
  - EU07 (three locomotives) at 80, 100 and 120 km/h: LAeq 76-78, 77-79 and 77-81 dB;
  - ET22 (three locomotives) at 60, 80 and 100 km/h: 77-78, 77-80 and 78-79 dB;
  - in the octave bands, an EU07 at 120 km/h goes above the NR 70 curve between 125 and 1000 Hz, at most by 5 dB at 500 Hz.
    NR 70 is 70 dB at 1 kHz, so the octave of 1 kHz is about 70-75 dB in the cab.

  Sources: F. Tomaszewski, M. Orczyk, "Ocena poziomu hałasu w kabinie maszynisty lokomotyw elektrycznych podczas jazdy",
  *Pojazdy Szynowe* 3-4/2004, pp. 61-63
  ([PDF](https://www.railvehicles.eu/pdf-200923-121228?filename=Ocena-poziomu-halasu-w-ka.pdf)); F. Tomaszewski,
  M. Orczyk, "Porównanie hałasu panującego we wnętrzu wybranych typów pojazdów szynowych podczas jazdy", *Pojazdy
  Szynowe* 3/2014, Tables 2 and 3 ([PDF](https://www.railvehicles.eu/pdf-138979-65848?filename=Porownanie+halasu.pdf)).
- **Outside the same trains.** The 2014 paper puts a passenger or freight train at up to 100 km/h at about 90 dB at
  7.5 m. With the 30 lg(v) of rolling noise that is about 92 dB(A) at 120 km/h. Rolling noise peaks about the octave of
  1 kHz, which takes about 89 dB of it (an estimate: about 3 dB under the total).
- **At the cab.** The side window of a cab is about 3.5 m from the wheels of the bogie under it, against the 7.5 m of
  the pass-by. A bogie is near a point source and a train near a line, so the level there is about 4-7 dB higher (an estimate): about
  93-96 dB in the octave of 1 kHz.

So an EU07-era cab takes 93-96 less 70-75, about **18-26 dB**, of the rolling noise in the band of the singing. This is
an upper bound for the inside: the levels in the cab hold the traction, the converter and the blowers too, which matter
mostly below 500 Hz. The model takes **20 dB** (`cabLoss`), the low end, so the singing stays just audible in a cab.

A modern cab:

- The TSI Noise (Commission Regulation (EU) No 1304/2014, Annex, 4.2.4, Table 5) allows at most 78 dB LpAeq,T "in the
  vicinity of the driver's ear" at the top speed of a vehicle up to 250 km/h, measured as EN 15892:2011 sets out (6.2.2.4).
- Its pass-by limit for an EMU is 80 dB at 80 km/h at 7.5 m (Table 4), which is about 89 dB at 160 km/h, and 93-96 dB at
  the cab as above.
- So the TSI asks a modern cab for at least about 15-18 dB, every source inside counted.
- The glazing of a modern cab (laminated or double) has a sound reduction index of about 30-35 dB about 1.25 kHz by the
  mass law, so it likely takes 25-30 dB. No measurement of it was found, so the model doesn't use it.

`cabLoss` is one value for every cab; a value for each vehicle from its data is left for later.

### What the game applied before

Every sound from the outside comes into a cab through the soundproofing of the vehicle for outside sounds,
`EU07_SOUNDPROOFING_STRONG` = sqrt(0.2), unless its `.mmd` sets its own:

- `openal_source::sync_with` multiplies the gain by it, and the reference distance too, which the distance law of OpenAL
  keeps the gain full within (clamped inverse distance, rolloff 1.75). Within the reference distance times the
  soundproofing it is taken once: **-7 dB**. A sound of the wheels under the cab, a few metres from the listener, is in
  that range. At the reference distance the rolloff makes it **-17 dB**, and far beyond it comes to the soundproofing
  taken twice, 0.2: **-14 dB**.
- The low-pass filter of `sound.efx.lowpass` sets the gain at the 5 kHz of the EFX to the same 0.447. OpenAL Soft makes
  it a high shelf at 5 kHz, which takes only about 0.03 dB at 1250 Hz. It muffles the ring at 7.84 kHz, not the
  singing.

That is 3-13 dB short of the 20 dB measured, the most for the near sounds. So the singing takes the rest itself
(`CabShare`): in a closed cab (the listener in a vehicle, neither the outside view nor an open window) it is lowered so
that what the audio applies and what it applies itself make `cabLoss`, at the distance of each source.

The same holds for every sound from the outside, and most for the near ones, which lose only 7 dB in a cab: the wheels,
the brakes, the couplers of the train the listener rides in. #786 doesn't change them, as they are set for
each vehicle in its `.mmd`. A proposal for later: soundproofing for outside sounds made of a loss in dB at 1 kHz and a
slope over the frequency, not one factor taken once or twice depending on the distance.

## eu07.ini

| key | default | |
|---|---|---|
| `sound.railsinging` | `yes` | `no` turns the singing off: the simulator then sounds as the release does, which has no singing |

The keys that tuned it before, `sound.railsinging.volume`, `.range`, `.full`, `.decay` and `.nearboost`, are still read
but do nothing: the values are those above, set in the code.

## Not done yet

Of what #692 asks, these are left for later:

- The roughness of the wheels by the brakes of each vehicle. Table G-1 has cast-iron blocks (up to 12 dB rougher at
  40-50 mm than composite ones), composite blocks and disc brakes; the model takes composite blocks for every vehicle.
- The range following from the level reaching audibility, with `search_distance` only a cap on the work.
- The track decay rate by the type of track, and the losses at joints and switches from a source.
- Recordings of real trains as reference cases for the tests.
- The low rumble of heavy trains, a path of its own (ground vibration).
- The loss of each cab from the data of its vehicle, a modern cab likely taking 25-30 dB, and a measurement of it.
