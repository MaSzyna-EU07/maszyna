---
name: eu07-selftest
description: Run an editor self-test script (EU07_EDITOR_SELFTEST) of MaSzyna safely, on a copy of the scenery, with a timeout and a memory limit, and get back only the exit code, the screenshots and the self-test lines of the log. Use for every self-test run and for screenshots taken in the editor.
---

```
python tools/agent/selftest.py --script <case.txt> --scenery <file under scenery/> [--timeout 600] [--max-mem-gb 8] [--hidden]
```

- The exe must be built with `-DWITH_EDITOR_SELFTESTS=ON` (best in its own build folder). Exe and game folder: `--exe`,
  `--game-dir`, or `EU07_SELFTEST_EXE` (else `EU07_EXE`) and `EU07_GAME_DIR`. Ask the user once if neither is set.
- The game folder can be a Steam/GOG install (what players have: DDS textures, Steam may overwrite changed files on an
  update) or a working copy of the data SVN (`https://svn.eu07.pl/pctga`, the sources: TGA, T3D, WAV; a change there
  shows in `svn status`). Ask which one the user means if it matters for the test; never commit to the SVN unasked.
- The script handles the rules of AGENTS.md: it works on a copy of the scenery and deletes it, writes the logs of the run
  into `logs/` (so the user's `log.txt` stays), sets `convertmodels 0`, stops the run at the timeout or memory limit, and
  moves logs and screenshots out of the game folder. The game ends with the script, however the script ends.
- Give the shell call a timeout longer than `--timeout` (the default of a Bash call is 120 s), or run it in the background.
- A `save` patches the files the scenery includes, not only the copy. A script with `save` (or `layermerge`,
  `terrainconvert`, `btfcheck`) runs only with `--allow-save`: the included files are backed up and put back afterwards,
  what the run wrote is in `<out>/saved/`, the terrain the editor saved for the copy (`terrain/<copy>/`) too, before it is
  deleted. A changed scenery file the script couldn't put back is listed as NOT restored. `--out` has to be empty or new.
- Commands: the comment at the top of `application/editormodeselftest.cpp` (grep it, don't read the file whole). Leave
  `wait 15` after a `screenshot` before any click, and end the script with `quit`.
- Look at the screenshots with Read only as needed; crop or name the region you check.
