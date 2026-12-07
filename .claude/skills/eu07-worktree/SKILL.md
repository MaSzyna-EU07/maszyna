---
name: eu07-worktree
description: Make a new git worktree of MaSzyna buildable (submodules, nested ones too, from the local checkout; the DLLs the unit tests need). Use right after creating a worktree or a clone, before its first build.
---

```
python tools/agent/setup_worktree.py --target <new worktree>
```

- The submodules come from the main worktree (or `--source <checkout>`) without a download, when it has their commit;
  otherwise from their URL, and as the last resort as copied files.
- The DLLs (lua51.dll and the runtime) are copied from `<source>/build/bin/RelWithDebInfo` (or `--runtime-from`) into
  the new build folder. Without lua51.dll the unit tests end with 0xC0000135.
- Then configure the build folder and build with the eu07-build skill.
