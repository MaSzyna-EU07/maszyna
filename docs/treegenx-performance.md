# What the TreeGenX trees cost

Measured on 2026-12-18 at `0a6540cee` (`feat/grass-ground`), as stage 0 of the plan for the trees and the grass asked. The
numbers are a point of reference for later changes to the trees; measure again the same way before comparing.

## How it was measured

- Machine: Windows 11, Ryzen 7 9800X3D, GeForce RTX 5070 Ti (driver 621.24), 1920×810 in a window, no vsync.
- Scenery: `calkowo_osobowy.scn`, 15 June, 12:00, `weather.mode preset`, `weather.preset fair`, `treegenx.season summer`.
  Its classic trees are TreeGenX trees with `treegenx.classic yes` (290 variants), and classic trees with `no`.
- The models were made before the runs, so the load grows none of them.
- Editor self-test (`tools/agent/selftest.py`): at each of three views it waits 300 frames, then `perf` over the next 600
  frames.
  - Switch: `camera 21255 1.8 18196 21215 0 18178`, by the switch at the station end.
  - Road: `camera 21060 1.8 18212 21110 0 18226`, by the road.
  - Above: `camera 21100 20 18120 21140 0 18190`, the station from 20 m up.
- Three runs of each setting, alternated: OpenGL without and with the trees, then Vulkan without and with, three times. The
  runs of a setting differed by less than 0.14 ms.

## Results

Whole frame, mean of the three runs:

| View | OpenGL 4.6, classic | OpenGL 4.6, TreeGenX | Vulkan 1.4, classic | Vulkan 1.4, TreeGenX |
|---|---|---|---|---|
| Switch | 2.43 ms | 3.76 ms (+55%) | 1.34 ms | 2.78 ms (+107%) |
| Road | 1.72 ms | 2.21 ms (+28%) | 1.08 ms | 1.69 ms (+56%) |
| Above | 1.67 ms | 2.27 ms (+36%) | 1.13 ms | 1.73 ms (+53%) |

The scene by the switch, OpenGL (Shift+F12):

| | Classic | TreeGenX |
|---|---|---|
| Triangles | 0.56 million | 3.44 million |
| Draw calls | 762 | 1615 |
| Instanced (batches) | 334 (31) | 1662 (242) |

On Vulkan the trees take 0.25 GiB more of the GPU's memory (1.52 → 1.77 GiB in all; the vertices 111 → 416 MiB, while the textures go down 273 → 238 MiB with fewer classic tree textures).

The first load of the scenery grows the 290 models: 7.2 s on 16 threads (39.6 s one by one before). Scenario loading takes
28 s then, against 6 s with the models made.
