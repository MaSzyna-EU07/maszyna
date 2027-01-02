# Contributing to MaSzyna

How a pull request gets into this repository: what it has to pass, who merges it and when. The rules for the code itself
(naming, compilers, compatibility with the game data) are in [AGENTS.md](AGENTS.md); they hold for people as much as for coding
agents. How to build the simulator is in [README.md](README.md). Report a security problem as [SECURITY.md](SECURITY.md) says,
never in a public issue or pull request.

A maintainer is a person with write access to this repository.

## Branches

- Branch from `staging`, and open the pull request against `staging`.
- `master` gets `staging` through one release pull request (`staging` into `master`) before a release, when the maintainers agree
  on it.
- A change needed on both `staging` and `master` before the next release goes in as two pull requests with the same commit, one
  to each branch, linked to each other.
- A fix merged straight into `master` only is merged back into `staging` by a pull request from `master`, or from a branch of this
  repository named `merge/master-into-staging-<N>`. The checks of the title and labels skip these.

## The description

Say in the pull request:

- what changes, and why;
- what changes for players. A feature that changes what existing sceneries or vehicles do can be turned off in `eu07.ini`;
- what changes for the authors of data. The formats stay backward compatible;
- whether it needs new or changed assets in the SVN, and in what order the two go in. Without them the code falls back to the old
  behaviour;
- how it was tested.

The title follows [Conventional Commits](https://www.conventionalcommits.org/), for example
`fix(brakes): keep the pipe pressure after decoupling`.

The pull request needs at least one label of a kind or an area; `.github/workflows/pr-checks.yml` lists them. If you can't set
labels, the maintainer who reviews the pull request sets one.

## What has to pass before the merge

- **The builds**: Windows x64 / MSVC and Linux x64 / GCC, with the unit tests, and the validation of the shaders when they change.
  A red build doesn't block the pull request when the failure is shown to come from `staging` and not from the change, for example
  by a test already fixed on `staging` that passes once `staging` is merged into the branch. A change of documentation only isn't
  built, and its skipped builds count as passed.
- **macOS arm64** isn't required yet. A failure there is read, not ignored.
- **SonarQube Cloud** rates the new code of the pull request:
  - it has the rating A and no new issues, code smells included, also old ones the pull request only moves;
  - a false positive is marked as one, with the reason, and then no longer counts;
  - once that holds, a later merge of `staging` or a change of the target branch doesn't need
    another wait for the analysis.
- **The title and the label**, as above.

## Review and merge

- One approval is needed, from a maintainer other than the author. GitHub drops the approval at every push, a merge of `staging`
  included, so merge `staging` into an approved branch only when there is a conflict or a failure to fix.
- `.github/CODEOWNERS` tells GitHub whom to ask for the review. The approval can come from any maintainer.
- An author with write access merges their own pull request once it is approved and passes the above. For everyone else a
  maintainer merges it then, without further waiting.
- The author resolves the conflicts with `staging`. Maintainers don't push to a contributor's branch unless the author asks.
- A pull request whose author hasn't answered the review for 30 days may be closed, not earlier. It can be reopened at any time.
- Pull requests are merged with a merge commit, so that their commits stay as they are. They are squashed only when the
  author asks for it, and never rebased. The release pull request and the merges of `master` back into `staging` are always
  merge commits.
