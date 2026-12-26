# Crash reports of MaSzyna

What happens when the simulator goes down, and how a maintainer gets from a player's "it crashed" to a line of code.

## On the player's computer

1. **The simulator** (`utilities/crashdump*.cpp`) writes a report folder `crashdumps/crash_<date>_<time>_<MSZ-id>/`:
   `crash.dmp` (the full dump, stays home), `crash.upload.dmp` (a small dump: threads, stacks, modules, without the
   environment, handles or the memory the stack points to), `crash.json` (`eu07.crash/1`: build, system, graphics
   card and driver, phase, what it was doing, exception, the end of the log), `log.txt`, `errors.txt`.
   Fast-fail crashes, which bypass the process's own handler, are written by `eu07_wer.dll` through Windows Error
   Reporting (`crashdump.wer` in eu07.ini, on by default).
   Every report has an id, `MSZ-XXXXX-XXXXX`, that the player can quote on Discord or in an issue.
2. **The start marker** (`crashdumps/session.json`, `eu07.session/1`) lives from the start until the first frame
   with the scenery loaded. Left behind by a process that's gone, it is a start that failed.
3. **StarterNG** reads the marker before the next start and offers the safe mode (the other renderer, lower
   settings, the shader cache made anew), shows the crash id after a crash, and, when a server is set, asks
   whether to send the report. Nothing is sent without the player's word (`starter.crashreports`: ask, always,
   never). What goes is `report.json` (crash.json with the user's name, home folder, computer name and e-mail
   addresses taken out, plus a random installation id and the consent), `crash.upload.dmp` and the end of the log,
   scrubbed the same way. A report that can't go now is tried again at a later start.

## On the server: eu07.ingest/1

One protocol, two implementations, the same tests:

| | |
|---|---|
| `server/ingest_server.py` | one file, the standard library only, HTTPS only: any machine with Python; tokens and certificate from the environment |
| `worker/` | a Cloudflare Worker over an R2 bucket (`wrangler.toml` says what to create first) |

```
PUT  /v1/reports/{crash id}            report package (.zip) from the starter      201 new, 200 already there
GET  /v1/reports/{crash or short id}   the package                                 maintainer token
GET  /v1/reports?since=<unix>          what came in since                           maintainer token
PUT  /v1/symbols/{path}, /v1/builds/…  symbol store and build manifests from CI     CI token
GET  /symbols/{path}, /builds/{name}   the symbol store, for cdb and the stackwalker  anyone
```

The server checks each package without trusting the sender (size, id, only the three expected names, the report
names the same crash, the dump is a minidump), stores the same crash once however often it comes, limits uploads
per address and per installation, and keeps reports for 90 days (`--purge` from cron, or the Worker's own cron).

Until a server is deployed nothing changes for players: with no server set the starter offers nothing and sends
nothing. Sentry can take over later behind the same starter interface (`ICrashTransport`).

## For a maintainer

```
export EU07_CRASH_SERVER=https://… EU07_CRASH_TOKEN=…                                # never on the command line
python3 tools/crash/analyze.py --id MSZ-7K3FQ-9QX2M                                   # one report, symbolized
python3 tools/crash/analyze.py crashdumps/crash_…/                                  # a report folder or .zip
```

`analyze.py` takes the symbols from the build's symbol store (CI keeps one per build, `symstore.py`, and sends it to
the server when `vars.EU07_SYMBOL_SERVER` and `secrets.EU07_SYMBOL_TOKEN` are set) and prints the crashing stack,
the signature that groups the same crash across reports, and what crash.json says of the run.

Many reports at once:

```
python3 tools/crash/aggregate.py --server --days 14 --markdown week.md
python3 tools/crash/aggregate.py reports/ --compare <commit before> <commit after>
```

groups them by signature, ranks the groups by installations (a player who crashed a hundred times counts once),
shows what each group's crashes have in common (GPU vendor and architecture, driver, renderer, phase, builds, Wine)
and, with `--compare`, which signatures are new, worse, better or gone between two builds, as shares of the
installations that sent anything from each build. Walked reports are cached by crash id (`--cache`).

## The GPU policy

What the project knows of graphics cards and drivers the simulator crashes on, changeable without a new build
(`eu07.gpupolicy/1`, `utilities/gpupolicy.h`). A rule names cards (maker, architecture, device ids), a range of drivers,
a renderer and a system, and says what to do there: `use_opengl` (vulkan is not used; opengl being supported, the run
isn't marked for that), `unsupported` (the run and its reports are marked, `gpu.unsupported` and the tag
`gpu_unsupported`, so they don't weigh as the simulator's own bugs), or `warn` (a line in the log). Each kind of rule
does its own: a card matched by both is marked and moved to opengl. The simulator reads `gpupolicy.json` from the installation and `starter/gpupolicy.json`,
the one StarterNG fetched and checked the signature of; the newer version counts; `gpu.policy no` in eu07.ini turns it
off. No policy ships yet: which cards are supported (the legacy 580 branch of nvidia, for one) is the maintainers'
decision; `gpupolicy.example.json` only shows the format.

```
python3 tools/crash/gpupolicy.py check gpupolicy.json
python3 tools/crash/gpupolicy.py match gpupolicy.json --vendor-id 0x10de --device-id 0x13c2 --driver 576.02 --renderer vulkan
python3 tools/crash/gpupolicy.py keygen policy-key.pem       # once, by whoever holds the key
python3 tools/crash/gpupolicy.py sign gpupolicy.json --key policy-key.pem
```

StarterNG takes a published policy only with a signature one of its built-in public keys verifies (ECDSA P-256),
only when its version is newer than the one it has, and looks for one once a day at most
(`starter.gpupolicy.url`). Until a key is built in, nothing is fetched.

## Before a release candidate

`gate.py` sorts the candidate's signatures into P0, P1 and P2 against the release before, by the rules of
`triage.json`; the *Crash gate* workflow runs it on the server's reports and fails on a P0. The process around it,
the priorities and the text for players are in `docs/crash-triage.md`.

The tools read and write only inside the folder they are run in (reports, symbol stores, outputs; a downloaded or
unpacked report goes to `.crash-work/`), find `minidump-stackwalk` and `dump_syms` on the PATH or in `~/crash-tools/bin`,
and talk to servers over https only (http only to this computer).

## Testing it

```
python3 -m unittest discover -s tools/crash/tests
python3 -m unittest discover -s tools/crash/server -p "test_*.py"
node --test tools/crash/worker/test/*.test.js
eu07.exe -crashtest av|cpp|abort|stack|fastfail startup|afterload   # a real crash of a real build
```
