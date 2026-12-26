# Timetables of the SKSRJ generator (`<train>.json`)

The simulator reads a timetable from `<scenery folder>/<train>.txt`, the text form, or from `<scenery folder>/<train>.json`,
which the [SKSRJ timetable generator](https://github.com/Hirek193/sksrj) exports. `<train>` is the name given in the
`trainset`. The json file is looked for first. Without it, or with one which can't be read (the log says why), the text
file is read as it always was.

The format is described with the generator, in its `docs/format-symulatora.md`. What the simulator does with it:

- **Counting the stations.** `stopPoint` of a station is compared with the W4 of the scenery
  (`PassengerStopPoint:<name>`) the way the names of the text timetables are: regardless of case, of the marks of the
  Polish letters and of spaces or underscores. `name` is the one shown.
- **The rest of the timetable.** Times, speeds, the radio channel, `pt`, `@` and the service flags (`drzwi_centralne=tak`
  and the like, entries of `ware`) fill the same table as the text timetable, so the AI, the events, the screens of the
  cabs (`train_station*`) and the black box get them as before.
- **The card under F2.** The expanded timetable panel (F2 pressed twice) shows the card as drawn by the generator, in a
  window of its own size; making it wider makes the card larger. It scrolls to the station the train makes for as the
  stations are counted. The stations passed are dimmed, the current one is marked with the colours of the text table:
  red for passengers getting on and off, orange for standing at the stop, green for the time to go. A text timetable is
  shown as the table it always was.
- **Times.** A timetable moved in time (`scenario.time.offset`, the shift given with the timetable command) moves the
  times printed on the card too.

`eu07.ini`:

| Key | Default | Meaning |
|---|---|---|
| `ui.timetable.dark` | `yes` | the card as light print on dark paper; `no`: black on white, as printed |

The card is set in Times from `fonts/times.ttf` and `fonts/timesbd.ttf` of the game folder. Without them the font of the
interface is used, each text fitted to the width it has on the card.

Code: `world/timetablejson.*` (the reader), `world/timetablecard.*` (the card), `application/timetablecardview.*` (drawing
it), `tests/unit/test_timetable_json.cpp`.
