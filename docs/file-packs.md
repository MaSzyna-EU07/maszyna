# Packs of game files: a plan for review

Status: a proposal only. Nothing described here is built. It is put up so that the developers can decide whether, and in what
form, the game should read its assets from packs.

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
- **Opening ahead** (not in `staging` yet). The game notes which files a load of a scenario opened. The next load of it opens them
  on 8 threads ahead of the main thread. The whole load hasn't been measured with it yet. It needs no change of the data, but the
  first load ever of a scenario has no list.
- **Stores of geometry.** `.ng3d` models keep the geometry their family shares in one `geometry.ng3p` per folder. That takes
  some files and bytes away from the models, but not from the textures and sounds.

Opening ahead hides most of the cost but doesn't remove it: every file is still opened and checked, only on several threads at once,
and it doesn't help the first load of a new map.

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

Compressing per entry gains little. Textures (DDS, already block-compressed) and Ogg sounds are four fifths of the bytes and
don't shrink. The 1,050 text files of tomaszewo go from 1.9 MiB to 0.6 MiB with deflate, which doesn't matter at this scale.
Storing every entry uncompressed keeps the pack mappable and simple. ZIP64 with stored, aligned entries gives that and stays
open to authors, and to StarterNG, as .NET reads ZIP by itself. A container of our own would only gain a
slightly faster index.

### Who makes the packs

- **The release pipeline.** Steam and GOG get packs, for example one per vehicle family (`dynamic/<family>`), one for the shared
  `textures/`, `sounds/` and `models/` folders, and one per scenery. The SVN keeps the loose files. This is the cleanest option.
  The cost per pack open is negligible at this count: about 100 packs against 7,650 files.
- **The game, as a cache on the player's disk.** This works for any install, but doubles the space: 18 GB of vehicles, and much
  more with sceneries. It is also one more thing to keep in step with the loose files.
- **Only the small files** (`.mmd`, `.fiz`, `.inc`, `.mat`, sounds). That removes about a third of the opens of tomaszewo (2,500 of 7,650) for a few
  hundred MiB, and leaves the large textures and models loose.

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

## For the reviewers to decide

1. Whether packs are wanted at all, or whether opening ahead and the `.ng3p` stores are enough.
2. ZIP64 (stored and aligned) or a container of our own.
3. The split of the packs: per family, per folder, per scenery, or one for all.
4. Who makes them: the release pipeline, the game as a cache, or only for the small files.
5. Whether Python and Lua read through the layer from the start or stay loose.
6. How a pack relates to the `.ng3p` stores: whether a family's store could become an entry of its pack.
7. What is done about old loose files that hide packed ones: only logged and listed by the starter, or also a way to set them
   aside (a folder they're moved into, a switch that ignores loose files under a pack).
8. Whether `textures.txt`, the vehicle pictures and the `.scn` stay loose in every release, or the starters learn to read the packs.
