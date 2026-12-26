---
name: eu07-gamelog
description: Sum up a MaSzyna log.txt (errors and warnings grouped and counted, the last lines) instead of reading the whole log. Use whenever a game or editor run has to be checked through its log.
---

```
python tools/agent/gamelog.py <log file or game folder>          # groups of errors and warnings, the last 15 lines
python tools/agent/gamelog.py <log> --grep "selftest|track"      # only the matching lines
python tools/agent/gamelog.py <log> --since 120 --tail 40        # from 120 s of the log on
```

- A game folder means its newest log (`logs/log (...).txt` of a run with `multiplelogs`, or `log.txt`). Without an
  argument: `EU07_GAME_DIR`.
- The same message with other names or numbers is one line with `(xN)`. To see every name, use `--grep`.
- Don't read the log with Read or cat. A log has 10 000+ lines.
