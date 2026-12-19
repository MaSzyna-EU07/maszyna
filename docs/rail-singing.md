# The singing of the rails

The rails sing as a train comes and passes: a high ringing heard from the rail next to the listener well before the train
arrives, and from under its wheels as it runs past. The sound came in #584 and was adjusted in #655, #661, #685 and in
#786. This note says where every number of the model comes from, as issue #692 asks:
from a standard, from the literature, or "by ear" when it was set by listening to one recording.

The code is in `audio/railsingingmodel.*` (the model, no simulation in it, unit tested in
`tests/unit/test_rail_singing.cpp`) and `audio/railsinging.*` (the rails and the trains around the listener). Every
constant is in `audio::rail_singing::tuning`; the ones `eu07.ini` sets are listed at the end.

## Where the sound comes from

Two kinds of point sources are played for each of the two lines of rails nearest the listener:

- **The rail by the listener.** Its point nearest the listener, which moves along the rail with the listener. The rail stands
  still, so it has no Doppler shift: a listener moving along a rail has every next point of it at the same distance. Its
  volume is that of the trains along the rail, as far as the way along the rails lets their sound through (below). Near a
  train the rail by the listener is the rail under its wheels, so from `near_from` (40 m along the rails) in it gives way to
  the wheels, and from `near_to` (5 m) in only the wheels are heard. By ear.
- **The wheels of the nearest train** on that line. The point of the line through the bogies of the train nearest the
  listener: the front of a train coming, the rear of one going, and the point beside the listener while the train runs past.
  It moves with the train, so the audio gives it the Doppler shift of OpenAL (the same as every moving sound, its strength
  set by `sound.doppler`, default 0.25), and it is spatialised and falls with the distance as every positional sound does
  (OpenAL's clamped inverse distance law with the rolloff factor of 1.75 every source of the game has, from
  `pointReference` out: ref / (ref + 1.75 (d - ref))). While the train runs past, the point stays beside the listener and
  the pitch doesn't shift; it shifts as the train comes and goes. A slot that takes another train lets the wheels of the
  one it played fade out first, so the point doesn't jump (which the audio would take for a fast move and shift the pitch
  for), and beyond 150 m, where the audio gives a source of their range nothing, the wheels take no source.

So a listener standing by the track hears the rail sing as a train comes, then its wheels come, pass with a drop of pitch,
and go, and the rail sings after them. A camera moving with a train hears what a listener riding along does: the wheels at
a steady distance, no shift. In a closed cab both kinds are muffled by as much as measurements say a cab takes of the
rolling noise outside (below, "In a cab"). The listener's own train is heard too, from its wheels, through the cab. Before,
it wasn't heard at all, and the singing of the other trains came from a point at the listener whatever they did.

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
- The wheels are played from one point, but every bogie (half the axles of a vehicle) is counted at its own distance from
  the listener, with the distance law the audio applies (`InverseDistance`), so that heard from the point the sum is that
  of every bogie heard from where it is (`PointShare`).
- A vehicle whose data tells no axles is taken as of 4, as the collisions take it.
- Both are capped at `axlesCap` (2.5, by ear).

The load of the axles is the mean of the consist (`TotalMass / NAxles`).

### The way along the rails

These are as they were in #584, by ear:

- `decay_welded` (0.02 dB/m, `sound.railsinging.decay`): what the rail itself takes. EN 15461 measures the track decay
  rate in dB/m per third of an octave, but can't measure much below 0.1 dB/m (issue #692), so this needs a source of its own.
- `loss_joint` (0.5 dB a joint, the joints counted from the existing sound distance of the track) and `loss_switch`
  (3 dB a switch).
- `search_distance` (1500 m, `sound.railsinging.range`), `fade_far` (100 m, `sound.railsinging.full`), `fade_depth`
  (30 dB) and `fade_power` (2): the coming in of a far train.
- Tunnels and bridges make the rail 1.3 and 1.5 times louder, as they do the vehicles.

### The wheels against the rail

- `pointReference` (7.5 m) is the distance of the pass-by measurement of EN ISO 3095. The audio takes the volume of the
  wheels down from there out (the range of their source is 16 times it, `openal_source::sync_with`).
- `near_boost` (6 dB, `sound.railsinging.nearboost`) is how much louder the wheels heard from 7.5 m are than the rail by
  the listener a train in full gives. By ear.

### The parts of the sound

The sound itself, its spectrum and its parts (the singing, the near and far smacks, the near and far plums and the voice),
is as in #584, built from a recording. The near smacks and plums and the voice are played by the wheels, all the parts but
the voice by the rail. Their constants (`smack_*`, `smacks_near`, `smacks_far`, `plums_*`) are by ear.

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
  it a high shelf at 5 kHz, which takes only about 0.03 dB at 1250 Hz. It muffles the voice of the rail at 5-6 kHz
  (-3.5 dB) and the ring at 7.84 kHz, not the singing.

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
| `sound.railsinging.volume` | `0.45` | the overall volume |
| `sound.railsinging.range` | `1500` | m, the farthest along the rails a train is heard from |
| `sound.railsinging.full` | `100` | m, from here in a train is heard in full |
| `sound.railsinging.decay` | `0.02` | dB/m taken by the rail |
| `sound.railsinging.nearboost` | `6` | dB, the wheels from 7.5 m louder than the rail a train in full gives |

## Not done yet

Of what #692 asks, these are left for later:

- The roughness of the wheels by the brakes of each vehicle. Table G-1 has cast-iron blocks (up to 12 dB rougher at
  40-50 mm than composite ones), composite blocks and disc brakes; the model takes composite blocks for every vehicle.
- The range following from the level reaching audibility, with `sound.railsinging.range` only a cap on the work.
- The track decay rate by the type of track, and the losses at joints and switches from a source.
- Recordings of real trains as reference cases for the tests.
- The low rumble of heavy trains, a path of its own (ground vibration).
- The loss of each cab from the data of its vehicle, a modern cab likely taking 25-30 dB, and a measurement of it.
