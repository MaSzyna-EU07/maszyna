# Packs of game files: considered, not built

**Decision, 28 Dec 2026: no packs.** The game goes on reading loose files. The first load of the whole of `tomaszewo_raj40821` took 17.3 s
from a prototype with packs, 16.2 s from loose files with a list of what the last load opened (`file.openahead`, in the game already), and
47.9 s from loose files without a list; warm, all three take 10–11 s ("The three ways compared"). So packs would bring a layer under
everything that opens a file, and a change to the releases, for no faster load than the list gives.

What the list doesn't cover is the first load ever of a scenario. A list shipped with the release might, which isn't measured; it would
be a separate piece of work.

The rest of this document is the proposal as it was discussed (#1202), kept with its measurements for whoever takes the question up again.
Nothing described in it is built.

## The problem

Loading a scenario opens thousands of small files one after another on the main thread. The scenario `tomaszewo_raj40821`
opens about 7,650 files (8.7 GiB): 3,300 `.dds`, 1,570 `.e3d`, 1,440 `.ogg` and 1,050 `.mmd`, `.inc`, `.fiz` and `.mat`.
Its 521 vehicles take 8 s of the load. A sampling profile of those 8 s shows the time going to the operating system, not to
parsing:

| Main thread, vehicles of tomaszewo | Share |
|---|---|
| opening files (`NtCreateFile`) | 58% |
| asking whether files exist (`NtQueryFullAttributesFile`) | 24% |
| reading bytes | 4% |
| parsing, building the models, the rest | 14% |

This profile is of 23 Dec 2026, before the load cache (#1183) kept the listings of folders during a load. Measured again on
28 Dec, the questions whether files exist take 3% of a cold load and 15% of a warm one (see "The three ways compared").

Measured on Windows 11 with Defender on and an NVMe SSD (WD SN3000), 23 Dec 2026:

| Operation | Time |
|---|---|
| first open of a file not opened lately | 3.0–6.6 ms (127 and 11,948 files) |
| the same open again | 0.05–0.14 ms |
| asking whether a file exists | 0.08 ms |
| the 7,650 files of tomaszewo read loose, past the cache | 6.4 s |
| the same bytes read from one pack, past the cache | 3.3–3.8 s |
| first open of an 8.7 GiB pack just written | 1.3 ms |

The cost is per file, not per byte. It is mostly the first open, most likely because the antivirus checks the file then. (The
slow loads were the first ones after an update of its signatures; that this is the cause isn't proven.) `tomaszewo_raj40821` from
its text files, drawn, on 24 Dec 2026: 78 s for such a first load, 33 s for the next ones, also with the file cache dropped.

Fresh copies of game files behave like files not opened yet, so the first open can be measured without a restart. Two samples of
300 files each (`.dds` and `.e3d`, 407 and 693 MB), 24 Dec 2026, with a build running beside:

| First open of | Per file | 7,650 files (computed) |
|---|---|---|
| loose files, one after another, as today | 5.7–6.3 ms | 44–48 s |
| loose files, 8 threads | 0.73–0.77 ms | 5.6–5.9 s |
| loose files, 16 threads | 0.44–0.48 ms | 3.4–3.7 s |
| the same 300 files as one pack | 7–9 ms for the whole pack | about 1 s for 100 packs |

Any later open took less than 0.1 ms a file. So the large gain of packs is on a first start. With everything warm, a pack saves
about 3 s on tomaszewo (6.4 s against 3.3–3.8 s), not tens of seconds on every load. Defender did not seem to scan a large pack as
a whole when it was opened: 1.3 ms for the 8.7 GiB one, 7–9 ms for the two smaller ones.

## What is done without packs

These help with today's data:

- **Reading each small file once a load** (`file.loadcache`, #1183, in `staging`). The load cache keeps the files up to 1 MiB and
  the answers to "does it exist" until the load ends.
- **Opening ahead** (`file.openahead`, #1206, in `staging`). The game notes which files a load of a scenario opened. The next load of it opens them
  on 8 threads ahead of the main thread. `tomaszewo_raj40821` from its version 8 packages, drawn, on fresh copies of the files: 34 s
  without a list, 11 s with one; 8 s warm. It needs no change of the data, but the first load ever of a scenario has no list. A
  release could ship lists ready made, used until the player has one of their own. A list is only a hint: a file on it that isn't
  there fails to open ahead, and the load goes on as it does without the list.
- **Stores of geometry.** `.ng3d` models keep the geometry their family shares in one `geometry.ng3p` per folder. That takes
  some files and bytes away from the models, but not from the textures and sounds.

Opening ahead hides most of the cost but doesn't remove it: every file is still opened and checked, only on several threads at once,
and without a list shipped it doesn't help the first load of a new map.

## The proposal

A virtual file system under everything that opens a game file. It answers "open", "read", "does it exist" and "list the
folder" from the loose files and from read-only packs:

- **A loose file always wins over a pack.** Authors, add-ons and the SVN working copy keep working on single files as today. A
  file put beside a pack, or a changed one, replaces the packed copy without a repack.
- **The index of a pack also answers "it isn't there"**, for every folder the pack covers. Most lookups that fail today (five
  sound formats, eight texture formats, three folders) then cost nothing. A loose file is still looked for first. Because the
  loose files of a covered folder can be listed once and kept, that stays cheap.
- **The paths that open files** and would go through the layer:
  - `cParser` and `load_cache`
  - `FileExists()` and `FileCased()`
  - `read_whole_file()`, used by the `.e3d` and `.ng3d` readers
  - the `geometry.ng3p` stores, which `geometry_store` (`model/eu07m/eu07m_store.cpp`) opens and reads by itself
  - the shader files (`rendering/common/shadersource.cpp`), if those are to be packed
  - the texture loaders. DDS, KTX and STBI read from memory once the bytes are there.
  - the sound decoder. libsndfile has a virtual-IO entry point (`sf_open_virtual`).
  - Lua scripts, through `luaL_loadbuffer`
  - the Python screens, which open their own `.py` files and textures. They could stay loose at first.
- **The code that lists folders** has to go through the layer too. With the loose files of a release gone, it would find nothing:
  - The launcher in the game. `launcher/textures_scanner.cpp` walks `dynamic/` for every `textures.txt`, and
    `launcher/scenery_scanner.cpp` lists `scenery/` for the `.scn`. Without them the lists of vehicles and scenarios are empty.
  - The scenery editor and the model viewer. They list `models/`, `textures/` and `scenery/` with `directory_iterator` in more than
    ten places, for example `application/editoruimodel.cpp`, `editormodetextures.cpp`, `editormodesweep.cpp` and `modelview.cpp`.
  - Smaller ones, such as the search for power line poles in `models/` (`world/powerline_pole.cpp`).
- **Programs outside the game can't use the layer.** StarterNG reads `textures.txt`, the vehicle pictures and the `.scn` by itself.
  Either these files stay loose in every release, or the starters learn to read the packs. Leaving them loose is the smaller step:
  they are few beside the textures, models and sounds.

### The container

| | ZIP64, stored, entries aligned | Our own container | `.cab` |
|---|---|---|---|
| Random access to an entry | yes | yes | no: entries are compressed together in folders, so reaching one means unpacking those before it |
| Map the file, read in place | yes, with entries stored and aligned to 4 KiB, as Android's `zipalign` does | yes | no |
| Opened by authors with common tools (7-Zip, Windows) | yes | no, needs our tool | yes |
| Size limit | none (ZIP64) | none | 2 GiB per cabinet |
| Index | central directory at the end. For 100,000 entries it is 10 MiB, which a C++ reader turns into a hash map in about 10–20 ms. In Python it took 0.2 s. | index first, sorted, read in one go | per cabinet |
| Compression per entry | possible, but a compressed entry can't be mapped | zstd per entry, as the `.eu07` packages do | per folder only |

Compression is a question apart from the packs. zstd level 3 takes a random sample of the installed `.dds` to 31–33% and of the
`.e3d` to 39–40% (two samples, 300 and 500 `.dds`, 150 and 300 `.e3d`), Ogg sounds stay at 98–99%. It can be done inside the files,
as KTX2 and `.ng3d` do, which works for loose files too. The gain expected is mostly disk space; load times with it aren't measured.
Storing every entry of a pack as the file is keeps the pack mappable and simple. ZIP64 with stored, aligned entries gives that and stays
open to authors, and to StarterNG, as .NET reads ZIP by itself. A container of our own would only gain a
slightly faster index.

### Who makes the packs

- **The release pipeline.** Steam and GOG get packs, for example one per vehicle family (`dynamic/<family>`) and one for each of the
  larger folders of `textures/`, `sounds/` and `models/`. The SVN keeps the loose files. This is the cleanest option.
  The cost per pack open is negligible at this count: about 100 packs against 7,650 files.
- **The game, as a cache on the player's disk.** This works for any install, but doubles the space: 18 GB of vehicles, and much
  more with sceneries. It is also one more thing to keep in step with the loose files.
- **Only the small files** (`.mmd`, `.fiz`, `.inc`, `.mat`, sounds). That removes about a third of the opens of tomaszewo (2,500 of 7,650) for a few
  hundred MiB, and leaves the large textures and models loose.

### A damaged or missing pack

One bad pack can take out a whole folder rather than one file, so the layer has to say which one it is and let the game go on:

- **Cut short or with a broken index:** the pack isn't used, and the log names it with the reason. Its files are missing then, as loose
  files that aren't there are today, and the message to the player names the pack and says to have the store check the files of the
  game.
- **Missing altogether:** the game can only tell when something says that the pack should be there. So a release has a list of its packs,
  as a small file beside them, and the game checks it at the start and names each one that isn't there. Without the list the player
  would see only the files that weren't found.
- **A damaged entry:** its CRC-32, which ZIP keeps for each entry, is checked when the entry is read. A wrong one counts as a file
  that can't be read, and the log names the pack and the entry.
- **A read error of the disk:** an ordinary read returns an error, a mapped file raises an exception which closes the game unless it is
  handled. So the entries are read with ordinary reads. Mapping comes only if it is measured to be worth it, and then with that
  exception handled.

## What it means for

- **Steam.** Steam transfers the changed 1 MiB chunks of a file. A pack whose entries keep a stable order (sorted by path) and
  whose entries are aligned changes only around the entries that changed. An added file shifts what follows it unless new entries
  go at the end. A pack per family keeps an update to one vehicle small either way.
- **GOG.** The same packs. Its patches are binary deltas.
- **SVN and authors.** No change: they keep and commit loose files. A loose file beside a pack wins, so an author tests a change
  without repacking.
- **Add-ons and mods** that replace a game file put it loose in its place. The loose file wins as above. An add-on may also ship
  a pack of its own, which is looked into before the game's packs.
- **Old loose files.** "A loose file always wins" holds for old ones too. A file a player changed, or an add-on left behind years
  ago, stays on the disk when a release turns to packs and hides the newer packed copy, and a vehicle looks wrong or fails with
  nothing to tell why. The log names every loose file that hides a packed one, and the starter could list them for the player to
  remove.
- **Disk.** For releases with packs, no more than today (the loose files go). For a pack made by the game itself, double.

- **The starters.** No change as long as the files they read stay loose. See "Programs outside the game" above.

## The three ways compared

The first load of the whole of `tomaszewo_raj40821` from its version 8 packages, drawn (Vulkan, RTX 5060 Laptop, NVMe, Defender on), on
the code of `staging` c629d282b, 28 Dec 2026. Cold means freshly written copies of the files. Seconds from the start of the program to
"Scenario loading time" in the log, all with one build: a throwaway prototype of the layer, its packs on or off.

| | Cold, each run | Cold, mean | Warm, mean |
|---|---|---|---|
| loose files, no list | 46.1, 48.9, 48.8 | 47.9 | 11.0 |
| loose files, with a list (`file.openahead`) | 14.4, 15.8, 16.6, 16.7, 17.2 | 16.2 | 10.4 |
| packs, no list | 15.5, 17.1, 17.4, 19.2 | 17.3 | 10.1 |
| packs, the threads of the list read the bytes ahead too | 14.7, 15.1 | 14.9 | – |
| loose files, the threads of the list read the bytes ahead too | 16.3, 16.4 | 16.3 | – |

- **Packs are not faster than loose files with a list.** The difference is within the spread of the runs. Both take a third of the time of
  loose files without one.
- **Packs need no list,** so they give that already on the first load ever of a scenario. A list shipped with the release may give the
  same; that isn't measured. The list here came from an earlier load on the same machine, with the same data.
- **Packs with the bytes read ahead** were the fastest, by about 1.3 s against loose files with a list, from two runs.
- **What is left on the main thread** in both is 2–2.5 s of opening files. These are most likely the 971 `.eu07` files of the scenery, which
  neither the list nor the packs of the prototype held.
- **Whether files exist** takes 1.0–1.4 s of the main thread, 3% of a cold load without a list, 10–12% of the other cold ones and 15% of a warm
  one. Packs barely lower it.

The prototype read textures, `.e3d` models, sounds and the text files of the vehicles from 41 packs (30,496 files, 8.1 GB, ZIP64, stored,
aligned to 4 KiB). It favours packs a little: it didn't check the CRC of the entries, and its packs held only the files of this load and
the small ones beside them. Every counted run had the same 1,265 models and 1,250 error lines, with no build or other game running.
Other disks, other antivirus programs and a machine just restarted aren't measured. The times differ from the 34 s and 11 s above, which
count the load alone and are from other copies of the files, so they compare only within this table.

## Settled in the review

- **The container:** ZIP64, entries stored and aligned.
- **The split:** by folder, one pack for each larger folder of vehicles, textures or models, the small ones merged. Not one per scenery, as
  the sceneries share their files. The files are found by path across all the packs.
- **Who makes them:** the release pipeline. The SVN keeps the loose files.

## Left open

These would have to be settled if packs were taken up again:

1. Whether Python and Lua read through the layer from the start or stay loose.
2. How a pack relates to the `.ng3p` stores: whether a family's store could become an entry of its pack.
3. What is done about old loose files that hide packed ones: only logged and listed by the starter, or also a way to set them
   aside (a folder they're moved into, a switch that ignores loose files under a pack).
4. Whether `textures.txt`, the vehicle pictures and the `.scn` stay loose in every release, or the starters learn to read the packs.
