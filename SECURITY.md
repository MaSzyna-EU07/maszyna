# Security policy

## Reporting a vulnerability

**Please do not report security problems in public issues, pull requests, the forum or Discord.** A public report shows everyone how to attack players before a fix is out.

Report them privately on GitHub instead:

1. Open the [Security tab](https://github.com/MaSzyna-EU07/maszyna/security) of this repository.
2. Click **Report a vulnerability** and fill in the form.

Only the maintainers can see the report. Please include:

- what is affected (the simulator, a tool in `tools/`, the CI workflows, the crash-report servers);
- the commit or build you looked at;
- how to reproduce it, with the smallest file, scenery or packet that shows it;
- what an attacker gains (code execution, reading or writing files, leaking data, crashing the game).

The maintainers reply in the report. A fix is prepared in a private fork linked to the report. The advisory is published once the fix has shipped. With your agreement, you are credited in it.

## Scope

In scope:

- the simulator itself (`eu07.exe` and the code in this repository), including how it loads vehicles, sceneries, models, textures, sounds and scripts;
- the multiplayer and other network code;
- the tools in `tools/`, the crash-report servers and the GitHub Actions workflows that build and publish releases.

Out of scope here:

- add-on packs made by third parties; report those to their authors;
- the starter (StarterNG) and the asset packs, which are distributed separately; report those through [eu07.pl](https://eu07.pl/).

## Supported versions

Fixes go to the `staging` branch and are carried to `master`. Only the latest release and the current development builds are supported.

## Getting the simulator safely

- Official sources: [Steam](https://store.steampowered.com/app/1033030/MaSzyna/), the [Epic Games Store](https://store.epicgames.com/pl/p/maszyna-79052a), [eu07.pl](https://eu07.pl/) and the Releases page of this repository.
- On the Releases page, prereleases named `build-<branch>` are automatic test builds of work branches, not releases; only `build-staging` and `build-master` are the current development builds.
- Treat add-on packs like any other downloaded software: install them only from sources you trust.
