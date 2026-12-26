# Lists of vehicle liveries: the textures.txt file

As of 26.12.2026. What the launcher and the editor read from the `textures.txt` files of the vehicles, what they do with it and what
they do with wrong data. Taken from the parser, not from older descriptions of the format: the source file is named at each part.
The other files of a vehicle are in `docs/vehicle-fiz.md` and `docs/vehicle-mmd.md`.

## What the file is for

`launcher/textures_scanner.cpp`: `scan_textures()`

The file tells which skins there are for the vehicles of its folder, how they are called and which small picture shows them. Only
the vehicle pickers read it: the launcher and the vehicle tool of the editor. **Loading and driving a scenery doesn't use it**, so a vehicle or a
skin missing from the list still works in a scenery, only it can't be picked.

- Every `textures.txt` under `dynamic/` is read, at any depth. The vehicles of a file are those of its folder.
- A folder whose name has characters outside the code page of the system is left out, on Windows.
- The file is read line by line. The order of the lines matters for the `!` line only.
- **A wrong line is not reported.** There are no messages about this file in the log.

## The lines

`launcher/textures_scanner.cpp`: `parse_entry()`

The first character tells the kind of the line. What stands behind `//` is a comment, except for the skins, where it describes the
skin.

| Line | Meaning | Used by |
| --- | --- | --- |
| `!=<type>,<picture>` | The type of the vehicles below | launcher |
| `@<vehicle>=<0 or 1>` | Whether the vehicle has a cab to drive from | editor |
| `<skin>=<vehicle>,<group>,<picture>//<description>` | A skin of the vehicle | launcher, editor |
| `*<vehicle>=…` | What the vehicle is coupled with | nothing |
| `**<vehicle>=…` | How the skin follows from the vehicle in front | nothing |

- A line without `=` and a line shorter than three characters are skipped.
- `<vehicle>` is the name of the `.mmd` file without the extension. The case of the ASCII letters doesn't matter: the names are
  folded to lower case.
- There is no space around `=` and the commas: a space there becomes a part of the name. Only one
  space at the end of a value, before `//`, is taken off.
- Two `=` one after the other are a mistake to avoid: the reader doesn't check for an empty value between them.

```
!=e,EP07
*303E-ZEZ=?
@303E-ZEZ=1
303E-ZEZ-443.mat=303E-ZEZ,EU07,EU07-443//v2,EU07-443,PKPIC,Depot_name,29.09.2011,Works_name,Author_name,Photo_author
```

### `!`: the type

`launcher/textures_scanner.cpp`: `parse_category_entry()`; `launcher/vehicle_picker.h`: `type_names`

Only the first character of the type counts.

| Type | In the launcher |
| --- | --- |
| `e` | Electric locos |
| `s` | Diesel locos |
| `p` | Steam locos |
| `a` | Railcars |
| `z` | EMU |
| `r` | Utility |
| `d` | Draisines |
| `t` | Trams |
| `c` | Trucks |
| `b` | Buses |
| `o` | Cars |
| `h` | People |
| `f` | Animals |
| a capital letter `A`–`Z` | Carriages, whatever the letter |
| anything else, for example `*` or `w` | Unknown |

- **The case matters here**: `B` is a carriage, `b` a bus.
- A vehicle takes the type in force at its first mention, in any kind of line. A later `!` doesn't change it.
- The type stays in force past the end of the file. A file without a `!` line gives its vehicles the type of the file read before
  it, and the order of the files depends on the system, so each file should have one before the first vehicle.
- `<picture>` is the picture of the type in the first column of the launcher. The first file read with the type decides.
- The names after the second comma are not read.

### `@`: the cab

`launcher/textures_scanner.cpp`: `parse_controllable_entry()`; `application/editormodevehicle.cpp`: `find_skins()`

`1` marks a vehicle with a cab, anything else and no line at all one without it. The editor lists only the marked ones as long as
"Only the ones with a cab" is on, which is the default. The launcher doesn't look at the mark.

### Skins

`launcher/textures_scanner.cpp`: `parse_texture_info()`

| Part | Meaning |
| --- | --- |
| `skin` | The file of the skin, in the folder of the vehicle. The extension is taken off, the name is folded to lower case |
| `vehicle` | The vehicle the skin is for |
| `group` | The name the launcher groups the skins by with "Group by: texture group". Also a picture, shown at the group and at a skin without one of its own |
| `picture` | The picture of this skin |

- One skin may serve several vehicles: `<skin>=<vehicle>,<group>,<picture>=<vehicle>,<group>,<picture>//…`. Each gets an entry of its
  own, with the same description.
- The groups are common to all the files: the same group name in two folders is one group.
- The vehicle doesn't have to exist. The pickers show it anyway, and a scenery made with it can't load it.
- The same skin given twice for a vehicle is listed twice.

### The description of a skin

`launcher/textures_scanner.cpp`: `parse_meta()`; `launcher/vehicle_picker.cpp`: `skinTooltip()`

Behind `//`, separated by commas, always in this order:

| No. | Meaning | In the tooltip of the launcher |
| --- | --- | --- |
| 1 | The version of the description, `v2` in most of the files. Not compared with anything | |
| 2 | The name of the vehicle, shown in place of the name of the skin. The launcher takes `?` for no name, the editor shows it | |
| 3 | The carrier | Carrier code |
| 4 | The depot | Depot |
| 5 | The date of the maintenance | Maintenance |
| 6 | The company which made it | Maintenance, by |
| 7 | The author of the skin | Skin author |
| 8 | The author of the photo | Photo author |

- `_` in the fields 4, 6, 7 and 8 is shown as a space.
- The year is taken from a date in the form `day.month.year` only. The day and the month may be anything, for example
  `xx.xx.2011`.
- A comma inside a field shifts all the fields after it.
- The text may be in UTF-8 or in windows-1250.
- A skin without a description has no tooltip and is found by its file name only.

## Pictures

`launcher/deferred_image.h`; `launcher/vehicle_picker.cpp`: `vehicleRows()`, `skinRows()`

All the pictures are `textures/mini/<name>.bmp`, the name in lower case. They are loaded when they are first shown. A skin with
neither its own picture nor a group gets a placeholder in the launcher; a vehicle on the list gets the picture of its first skin
which names one.

## Searching in the launcher

`launcher/vehicle_picker.cpp`: `parse_search_query()`, `skin_filter()`

The words are separated by spaces and all of them have to match. A word is looked for in the name of the skin and in the fields 2–8
of the description, there with `_` as it stands in the file: a depot of two words is found by `first_second`.

| Word | Finds |
| --- | --- |
| `<2005`, `>2005` | Maintenance in this year or earlier, in this year or later. A skin without a year is not found |
| `!word` | Skins without the word |
| `\|word` | With several such words one of them is enough |

`|` goes first, then `!`, then `<` or `>`.

## Skins of the vehicles in a scenery

`launcher/scenery_scanner.cpp`: `addTrainset()`

The launcher looks the vehicles of the trains of a scenario up in these lists, to show their pictures. What it doesn't find goes to
the error log, though the scenario may run well:

- `vehicle type not found: <vehicle>, file: <scenario>` – no line of the lists names the vehicle,
- `skin not found: <skin>, vehicle type: <vehicle>, file: <scenario>` – the vehicle is there, without the skin. Not reported for the
  skin `none`.

## The lines nothing uses

`launcher/textures_scanner.cpp`: `parse_coupling_rule()`, `parse_texture_rule()`

The lines with `*` and `**` are read and kept, but nothing in the simulator looks at them. The only effect of such a line is that the
vehicle is known, without a skin: the launcher doesn't show it on the list, and a scenario with it is reported with `skin not
found` instead of `vehicle type not found`.

- `*<vehicle>=<coupling>,<vehicle in front>`, or `*<vehicle>=?` for no rule. The coupling is the number of a coupling, as in a
  scenery.
- `**<vehicle>=<vehicle in front>,<from>-<to>,…`: the text `from` in the name of the skin of the vehicle in front replaced by `to`.
  `-` ends the list.
