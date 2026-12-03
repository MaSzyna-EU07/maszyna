# Crash triage

How a crash gets from a player to a fix, and what stops a release candidate. The tools are in `tools/crash`
(its README says how each works); this is the process around them.

## What a player does

After a crash StarterNG shows the crash id (`MSZ-XXXXX-XXXXX`) and, when a report server is set, asks whether to send
the report. A player who wants to tell of it quotes the id, which is all a maintainer needs to open the report:

> **Discord / forum, for players**
>
> The simulator crashed? StarterNG shows an id like `MSZ-7K3FQ-9QX2M` in its message. Post it here with a sentence of
> what you were doing (scenery, vehicle, what happened just before). If you didn't send the report from the starter,
> zip the folder `crashdumps/crash_…_MSZ-…` of your installation and attach it. Please don't post screenshots of the
> log instead: the id finds everything.

A crash at the start (before the first frame) is caught by the start marker: at the next start the starter offers
the safe mode (the other renderer, lower settings, the shader cache made anew). If the safe mode starts and the normal
start doesn't, that difference is the first thing to note in the report.

## Triage, once a week and before every release candidate

1. `python3 tools/crash/aggregate.py --server --days 7 --markdown week.md` (the server and the token in
   `EU07_CRASH_SERVER` and `EU07_CRASH_TOKEN`) — the week's reports grouped by
   signature, ranked by installations.
2. For each signature without an issue: open one example with `analyze.py --id MSZ-…`; open an issue titled with the
   signature, labelled with its priority, with the table row and the example ids. One issue per signature: further
   reports of it are a count on the issue, not new issues.
3. A signature whose installations are all, or nearly all, on one card architecture or driver range is a candidate for
   the GPU policy (`tools/crash/gpupolicy.py match` tries a rule on the examples before it is published) rather than
   for a code change; one in a driver's own module with nothing of ours on top is usually such.
4. Close an issue when the build with the fix has been out for the window of `triage.json` without the signature.

## Priorities

| | What | Expected |
|---|---|---|
| **P0** | A signature of the candidate hitting at least the threshold of `tools/crash/triage.json` (installations, or a share of the candidate's reporting installations), on supported cards | the candidate doesn't go out until it is fixed or explained |
| **P1** | New in the candidate, or worse than in the release before (twice the share of installations) | fixed before the release, or knowingly carried with an issue |
| **P2** | The rest: as before, better, or only on cards the GPU policy marks unsupported | the normal backlog |

Reports from cards marked unsupported (`gpu.unsupported`, tag `gpu_unsupported`) never make a P0: they are counted
apart, so a known driver bug doesn't hold a release.

**The threshold of P0 is not set yet.** It is the maintainers' decision (how many installations, or what share, out of
how many players usually report in a two-week window). Until `p0_min_installs` or `p0_min_share` is set in
`triage.json`, the gate shows the table and passes.

## The release candidate gate

Actions → *Crash gate* → the candidate's commit and the previous release's commit. It aggregates the last two weeks
from the report server with the symbols of the builds, sorts the candidate's signatures as above and fails on a P0.
The tables stay as the run's artifact (90 days) for the release notes.

## Who holds what

To be decided by the maintainers, and written here when it is:

- the report server (a VPS with `tools/crash/server/ingest_server.py`, or the Cloudflare Worker) and its two tokens:
  the maintainers' (reads reports) and the CI's (writes symbols)
- the private key of the GPU policy, and the public key built into StarterNG
- who runs the weekly triage
