---
name: eu07-gpuperf
description: Measure and compare the GPU time of the passes of a MaSzyna frame (shadows, depth prepass, colour, clouds, post) on fixed views of a scenery, for two builds or two settings. Use before and after every change meant to make the renderer faster.
---

```
python tools/agent/selftest.py --script tools/agent/gpuviews.txt --scenery <file under scenery/> --out <folder A> [--ini <settings>]
python tools/agent/selftest.py --script tools/agent/gpuviews.txt --scenery <same file> --out <folder B> [--exe <other build>]
python tools/agent/gpuperf.py <folder A>/logs/<log>.txt <folder B>/logs/<log>.txt [--views]
```

- Visible window only (no `--hidden`): with a hidden window the gpu isn't kept busy and the times swing 2x.
- Another program on the gpu (a game, a video) makes every time longer: check the gpu load before, and compare runs made in
  the same conditions, one right after the other.
- Vulkan: a pass which didn't run in the last frames (the noise of the clouds, the environment map) is left out. OpenGL: a part
  holds the time the gpu waited for the cpu too, so where the frame is limited by the cpu its parts look longer.
- The renderer and its settings go in an `--ini` file (`gfxrenderer vulkan`, `gfxrenderer default`, `shadowtune ...`).
