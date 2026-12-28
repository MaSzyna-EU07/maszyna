# Code signing of the Windows binaries

The Windows binaries of the game and of StarterNG are signed through [SignPath](https://signpath.io), with a certificate of
the [SignPath Foundation](https://signpath.org), which is free for open source projects. The publisher Windows shows is then
"SignPath Foundation".

This is a trial setup: it does nothing until the variable `SIGNPATH_SIGNING_POLICY` of the repository is set.

## What is signed

| Repository | SignPath project | Files | Job |
| --- | --- | --- | --- |
| `maszyna` | `maszyna` | `eu07-x64_*.exe`, `eu07_starter.exe`, `eu07-package.exe`, `eu07_wer.dll` | `sign` of `build_bin.yml` |
| `StarterNG` | `starterng` | `Starter.exe` | `sign` of `dotnet.yml` |

- Only our own binaries. The Foundation doesn't allow its certificate on the libraries of other projects (OpenAL Soft,
  libsndfile, zlib, Python), so they stay as their publishers made them.
- Every signed file has the product name of the project and the same product version, and SignPath refuses a file without
  them. For the game they come from `eu07.rc.in` and, for the programs beside it, from `eu07_tool.rc.in`.
- Pushes to `master` (`main` of StarterNG) and manual runs only. The subscription has a yearly quota of 48 GB and 48,000
  signatures, which a signature of every push to `staging` would use up, and a person approves every release signature.
  A push runs the workflow of its own branch, so pushes to `master` are signed only once `staging` with the job `sign` is
  merged into it. Until then only manual runs, on `staging` or a branch made from it, sign anything.

## The variable `SIGNPATH_SIGNING_POLICY`

| Value | What happens |
| --- | --- |
| not set | nothing is signed, the workflow is as it was |
| `test-signing` | signed with the test certificate, which Windows doesn't trust; the result is only an artifact of the run (`maszyna-windows-x64-signed-*`, `starter-signed`) |
| `release-signing` | signed with the certificate of the Foundation after an approval in SignPath; the result goes into the public download |

A signing that fails, or that nobody approves within an hour, stops neither the check `Build binaries` nor the download: the
download then has the unsigned binaries, and the job `sign` is red.

## Setting up the trial

1. SignPath, project `maszyna`: the artifact configuration with the slug `windows` and the XML of
   `.signpath/artifact-configurations/maszyna/windows.xml` (added on 2026-12-28). The configuration there from the start,
   "Initial version", is for a single file and doesn't fit.
2. SignPath: the project `starterng` with the repository URL `https://github.com/MaSzyna-EU07/StarterNG.git`. The page of our
   open source subscription has no button to add a project, so SignPath is asked for it (support@signpath.io). It needs the
   trusted build system GitHub.com, the policy `test-signing` with the test certificate and the user "CI builds" as a
   submitter, and the artifact configuration `windows` from `.signpath/` of the StarterNG repository. Until it is there,
   StarterNG gets neither the secret nor the variable below.
3. GitHub: the [SignPath app](https://github.com/apps/signpath) in the organisation, for the selected repositories only.
   Without it SignPath refuses every request ("Failed to retrieve GitHub App token"). It asks for write access to the
   administration of the repositories and of the organisation. It has `maszyna` since 2026-12-28; StarterNG is to be added.
4. GitHub: the secret `SIGNPATH_API_TOKEN`, the API token of "CI builds", in both repositories.
5. GitHub: the variable `SIGNPATH_SIGNING_POLICY` with the value `test-signing`, in both repositories.
6. Run the workflow by hand on the branch of the trial. The job `sign` prints the signature of each file; `UnknownError` is
   what Windows says of the test certificate, whose root it doesn't trust.

The game was signed this way on 2026-12-28, both variants, with the test certificate. Apart from the signature the files are
the ones that were built, with the same build ids, so the symbol store fits the signed binaries too.

SignPath doesn't read the XML files from the repository. A change to one is pasted there by hand. The open source
subscription refuses the attribute `description` of `authenticode-sign`: it puts a text of its own there.

## Before the release certificate is used

- The release certificate has to be issued. Until then the policy `release-signing` is invalid.
- StarterNG needs a policy `release-signing` of its own, set as in the project `maszyna`: approval, trusted build system, origin
  verification.
- The policy has to allow only the branch `master` (`main` of StarterNG) instead of `**`: a manual run signs whatever branch
  it is started on. The person who approves a request checks its branch and commit too.
- The [conditions of the Foundation](https://signpath.org/terms.html) ask for:
  - a section "Code signing policy" on the home page and the download pages, with the text the conditions give, the people who
    commit, review and approve, and a privacy policy, which has to say what the crash reports send;
  - two-factor authentication for every member of the team, on GitHub and SignPath;
  - an approval by hand of every release.
- Then set `SIGNPATH_SIGNING_POLICY` to `release-signing`.
