# The //$ lines of a scenario

As of 26.12.2026. The lines `//$...` of a `.scn` file: the name, the description, the picture and the links of a scenario, and the
descriptions of its trainsets. For the simulation they are comments. They are read by

- **StarterNG**, a program of its own (its code as of 18.12.2026: `Infrastructure/Sceneries/`, `Classes/Trainset.cs`),
- **the built-in launcher**, the one which opens when the game is started without a scenario (`launcher/scenery_scanner.cpp`,
  `launcher/scenery_list.cpp`, `world/scenarioindex.cpp`),
- **the game** in two places: the list of saved games and the place on the map (`simulation/simulationsnapshotlist.cpp`,
  `environment/georeference.cpp`).

The older starter isn't described here. The files a scenario includes: `docs/scenery-includes.md`.

## An example

```
//$n The morning commuter
//$l Line 100
//$i line100_morning.jpg
//$d A stopping train with an electric multiple unit, 40 minutes.
//$d Summer, a clear morning.
//$f en docs/line100/timetable.pdf Timetable
//$g PUWG1992 488 320

include line100/tracks.scm end
include line100/morning_events.ctr end
firstinit

trainset line100/r1234 track_12 150 0
//$o R 1234, departure 6:40
node -1 0 en57-001 dynamic ...
endtrainset

trainset none track_30 80 0
//$o - freight train, driven by the computer
...
endtrainset
```

## Which files are listed

Both starters list the `.scn` files which lie in `scenery/` itself, not those of its folders, and leave out names starting with `$`.
**The list shows the name of the file, not `//$n`.** Name the file so that the player can tell the scenarios apart.

## How the lines are written

- `//$` stands at the very beginning of the line, the letter right behind it, then **one space** and the text up to the end of the
  line. The built-in launcher takes a second space for a part of the text: of the name of a picture too, which isn't found then.
- The letters are small ones.
- The text is in windows-1250 or in UTF-8, both starters tell them apart.
- In a UTF-8 file with a byte order mark the built-in launcher misses a `//$` in the first line. Save the file without the mark, or
  leave the first line empty.
- An empty `//$d` is an empty line in StarterNG. The built-in launcher leaves it out.
- The lines may stand anywhere in the file. Those about a trainset have to be inside it, see below.
- Only the lines of the scenario itself count, not those of the files it includes.

## The scenario

| Line | Meaning | Built-in launcher | StarterNG |
| --- | --- | --- | --- |
| `//$n <text>` | Name | Above the description. The last one counts | The first one counts. Used where the picture is read aloud and on the speed recorder tapes |
| `//$d <text>` | Description, one line of it. Give as many as needed | All, one under another | All, one under another |
| `//$l <text>` | Group in the list. Without it the scenario stands outside the groups | The last one counts | The first one counts |
| `//$i <file>` | Picture | From `scenery/images/` | From the folder of the game, `scenery/` or `scenery/images/`, the first found |
| `//$f <language> <file> <label>` | A button which opens a file: a timetable, a plan of the line | See below | See below |
| `//$a` | An old scenario | Not read | Hidden while old scenarios are turned off in the list |
| `//$g <system> <easting> <northing>` | The place on the map | Not read | Not read |

The saved games show the first `//$n` of their scenario.

A scenario belongs to one group only, and the groups can't be put inside one another. `Line 100` and `line 100` are two groups.

### Links: `//$f`

```
//$f pl docs/line100/timetable.pdf Rozkład jazdy
```

- The path starts in the folder of the game. It can't hold spaces: they split it into the file and the label.
- **Always give the language and the label.** The built-in launcher takes the first word for the language whatever it is, so without
  one it opens the label. StarterNG takes the first word for the language when it has one or two characters and there are at least three
  words.
- The language isn't used to choose: both show all links to everyone.
- The built-in launcher opens documents and pictures (`.pdf`, `.html`, `.txt`, `.md`, `.doc`, `.xls`, `.png`, `.jpg` and the like,
  `launcher/scenery_link.cpp`) and the addresses of web pages. StarterNG opens files only.
- StarterNG turns the button off when the file isn't there. The built-in launcher shows it and writes `Bad link: ...` in the log.

### Descriptions in more languages

StarterNG only. A text of `//$d`, `//$l` or `//$o` starting with `@` is a key looked up in

```
scenery/i18n/<name of the .scn>_<language>.json
```

with `pl`, `en`, `cz`, `hu`, `ru` and so on as the language. The English file is read first and the one of the player's language over
it, so what isn't translated stays in English. Objects inside one another make keys with dots: `//$d @trip.intro` is

```
{ "trip": { "intro": "A stopping train ..." } }
```

A key which isn't found is shown as written, with the `@`. The built-in launcher always shows it so.

### The place on the map: `//$g`

Read by the game, `environment/georeference.cpp`. It gives the place on Earth of the point 0 0 0 of the scenery.

```
//$g PUWG1992 488 320
```

- `PUWG1992`: easting and northing in the Polish grid 1992. When both are below 10000 they are kilometres, otherwise metres. Give the
  metres when you know them, a kilometre is a lot on a map.
- `EU07-424`: the grid of the invented sceneries, kilometres. Used by `world.planet` only.
- Any other system is ignored without a message.
- The line is looked for in the first 200 lines of the file.
- `world.planet` reads the main `.scn` only, and takes no place outside Poland. The live weather and the tools of the editor also look
  in the files the scenario includes in its first 200 lines, seven of them at most. A place set in the editor wins over the line.

## Trainsets

These lines stand between `trainset` and `endtrainset`. **A line above `trainset` belongs to no trainset and isn't shown.**

| Line | Meaning | Built-in launcher | StarterNG |
| --- | --- | --- | --- |
| `//$o <text>` | Description. One line | The last one counts | The first one counts |
| `//$o - <text>` | A train driven by the computer | Shown with the dash, can be started | In the standard mode it can't be started; hidden while such trains are turned off in the list. The dash isn't shown |
| `//$decor` | A decoration | **Not known, see below** | In the standard mode it can't be started |
| `//$il <name>` | Picture of the loading screen | **Not known, see below** | From `textures/logo/`: `.bmp`, `.jpg`, `.jpeg` or `.png` |

- Without `//$il` StarterNG takes the picture from `textures/logo/` named as the scenario, and without that one of `logo*.*` at random.
- An empty `//$o` makes StarterNG take the next line for the description. Leave the whole line out.
- StarterNG lets `//$o` and `//$il` be indented, the built-in launcher doesn't.
- The vehicle the player starts in needs a crew: a trainset with `nobody` in all vehicles can't be started from the built-in launcher.

**The built-in launcher looks only at the first letter.** `//$decor` adds a line to the description of the scenario, and
`//$il` replaces its picture with one which doesn't exist. A scenario for both starters does without the two: a picture named as the
scenario in `textures/logo/` needs no line at all.

### Trainsets in included files

- StarterNG also lists the trainsets of the files included **after `firstinit`**, when the include stands alone in its line, without
  parameters: `include line100/trains.scm end`.
- The built-in launcher lists only those written in the `.scn` itself. Keep the trains the player can drive there.

## Files loaded at will

StarterNG only:

```
include line100/fog_lights.scm end //$optional 1, Lamps for the fog
endoptional
```

| Number | Meaning |
| --- | --- |
| 1 | Loaded |
| 2 | Loaded only when there is no `.sbt` file named as the scenario beside it |
| Any other | Not loaded |

- `include`, its `end` and `//$optional` have to be in one line. What stands between that line and `endoptional` is left out.
- The player has no list to choose from yet.
- **`endoptional` is unknown to the simulator.** Started in another way than from StarterNG, the scenario loads the file whatever the
  number and logs `unexpected token "endoptional"`.

## Lines of the editor

`//$p`, `//$h`, `//$r`, `//$b`, `//$c`, `//$s`, `//$k`, `//$z`, `//$w`, `//$t`, `//$u`, and `//$e` in `.inc` files, are kept by the editor
of the game for itself. In a file edited there don't use these letters for notes of your own, and don't delete them.

## Checking a scenario

In the advanced mode StarterNG marks the scenarios with mistakes and lists them with the file and the line: a trainset or a comment
not closed, a missing `end` of an include, a file or a vehicle which isn't there, a word in place of a number, one word too many in front
of `enddynamic`. It checks the scenario and the files with trainsets it puts in place of their includes, not the whole scenery.

## Mistakes

| Entry | What happens |
| --- | --- |
| `//$o` above `trainset` | No description |
| `//$f file label` without the language | The built-in launcher opens the label |
| A path with spaces in `//$f` | A file which doesn't exist |
| Two spaces after `//$i` | No picture in the built-in launcher |
| `//$il` or `//$decor` | The built-in launcher loses the picture, or shows `cor` in the description |
| `//$n` alone to tell the scenarios apart | The list shows the names of the files |
| An empty `//$o` | StarterNG shows the next line of the file |
| `//$g` below the line 200 | Not read |
| `//$` in the first line of a UTF-8 file with a byte order mark | Missed by the built-in launcher |
| The trains of the player in an included file | Not listed by the built-in launcher |
