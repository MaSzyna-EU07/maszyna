---
name: eu07-build
description: Build MaSzyna and run its unit tests with a short summary instead of the full MSBuild/Ninja output. Use for every build of this repository, and to sum up a build log written before.
---

Build with the wrapper, never with a bare `cmake --build`: it prints only the errors, the warnings (each once, counted)
and the `Unit tests:` line, and puts the whole output in `<build dir>/agent-build.log`.

```
python tools/agent/build.py                     # everything, unit tests included
python tools/agent/build.py --target eu07       # one target
python tools/agent/build.py --from-log <file>   # only the summary of an existing log
```

- Use `python3` where `python` is not Python 3 (Linux).
- Jobs, build folder and configuration come from `--jobs`, `--build-dir`, `--config`, or from `EU07_BUILD_JOBS`,
  `EU07_BUILD_DIR`, `EU07_BUILD_CONFIG`. If the user names a number of jobs, pass it with `--jobs`.
- The build folder must be configured already (CMakeCache.txt). cmake is found on the PATH, in `EU07_CMAKE`, or in the
  usual Windows installation folders.
- Read the full log only for an error the summary doesn't explain, and then only around the line with `grep`.
