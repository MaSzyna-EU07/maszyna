# PBR materials

How to make a material of the metallic and roughness workflow (PBR) for MaSzyna, and how to move an existing spec-gloss material
to it. This is for the people who make models, vehicles and sceneries.

## Where it works

The `pbr` shaders are in the OpenGL 4.6 and the Vulkan renderer on `staging`. The current release (`master`) doesn't have them:
for `shader: pbr` it logs `invalid shader` and draws the material with the default shader. **A PBR
material goes into the game data (SVN) only once a release with these renderers is out**, or as a new file nothing in the
shipped data points to yet.

All the materials, the old ones too, are lit by the same physically based light model (GGX) in both renderers. What a PBR material
adds is the data in the form the texturing tools make it: base colour, roughness and metalness maps instead of the glossiness of
the old shaders.

## The material file

A `.mat` file beside the texture or in the folder of the vehicle, as any other material:

```
shader: pbr
texture_diffuse: dynamic/pkp/ep09_v2/skins/104e-046,1
texture_normalmap: dynamic/pkp/ep09_v2/skins/104e-046,1_norm
texture_orm: dynamic/pkp/ep09_v2/skins/104e-046,1_orm
param_specular: 0.434
param_reflection: 0.184
```

Texture names are found as for the other materials: in the folder of the model or vehicle being loaded, then from the game
folder, then from `textures/`, without the extension (`.dds`, `.ktx2`, `.tga`, `.png` and the rest the game reads).

### Textures

| Key | Holds | Without it |
|---|---|---|
| `texture_diffuse` | the base colour, sRGB; the opacity in the alpha | needed |
| `texture_normalmap` | the tangent-space normal in red and green, green up (the OpenGL convention, as glTF) | needed |
| `texture_orm` | linear: occlusion of the ambient light in red, roughness in green, metalness in blue | no occlusion, roughness 1 (scaled by `param_roughness`), no metal |
| `texture_emissive` | the light the surface gives off, sRGB, whatever falls on it | none |

The ORM packing is the one of glTF and Unreal Engine. A tool that exports a separate occlusion map and a combined
roughness-metalness map needs them packed into one texture (occlusion to red). A normal map made for DirectX (green down) shows
the relief inverted: flip its green channel.

### Parameters

| Key | Default | Meaning |
|---|---|---|
| `param_specular` | 1 | the specular level of the non-metal parts: 1 is a reflectance of 4% (the level 0.5 of the tools) |
| `param_reflection` | 1 | how much of the reflection is the environment and the scene; the rest is the ambient light |
| `param_roughness` | 1 | scales the roughness of the ORM map |
| `param_emissive` | 1 | scales the emissive texture |
| `param_color`, `param_diffuse` | | as in the other materials |

The glossiness of the old shaders (`param_glossiness`) means nothing here, and a parameter the shader doesn't declare is logged as
`unknown param binding`.

### Variants

| Shader | Adds | Keys |
|---|---|---|
| `pbr_detail` | a second normal map repeated over the first | `texture_detailnormalmap`, `param_detail_scale` (repeats), `param_detail_height_scale` (strength) |
| `pbr_parallax` | the height of the surface shifts the textures (up to 100 m from the camera) | `texture_heightmap` (red, white the highest), `param_height_scale` (depth of the black, as a share of the texture's size) |
| `pbr_coat` | a clear varnish over the surface, as on a painted car body | `texture_coatmap` (red: amount, green: roughness added), `param_coat`, `param_coat_roughness` |

## Making the textures

Any tool that exports for glTF or Unreal Engine gives what the shader takes. In Substance 3D Painter that is the "glTF PBR Metal
Roughness" output template. Check in its export window that the occlusion, roughness and metalness go into one map, and set the
normal map to OpenGL. With another tool, check the same two things on the exported files.

What the old textures usually do wrong for PBR:

- Light and shadow painted into the colour. The base colour is the colour of the surface in even, shadowless light. Dirt and wear
  stay in it, highlights and shadows don't: the renderer adds them.
- Pure black or pure white in the base colour. No real surface reflects all the light or none of it: keep the colour away from
  both ends.
- Metalness in between. A surface is metal (1) or not (0). Values in between are only for the edge between the two, such as rust
  over steel.
- Gloss taken for metal, or metal for gloss. They are two channels: metalness says what the surface is (bare metal or not: paint,
  rust, dirt, plastic), roughness how smooth it is. Bare steel can be rough (a cast bogie frame) and a non-metal smooth
  (varnish, glass). Where something wears it, steel is both: metal 1 and roughness about 0.1–0.3, as the tread of a wheel.

## Moving a spec-gloss material

`tools/pbr/specgloss_to_pbr.py` repacks materials of the `normalmap_specgloss` shader. It needs Pillow and numpy:

```
python tools/pbr/specgloss_to_pbr.py --data <game folder> --out <folder> dynamic/pkp/ep09_v2/104e-046,1.mat ...
```

It only reads the game folder. Under `--out` it writes each new `.mat` and its ORM map at their paths in the game data. Laid over the
game folder, the output is the migrated data. `--check` runs its self-check.

What it does, from what the spec-gloss shader makes of the same data:

- ORM: occlusion white, roughness = 1 − the green of the specgloss map (the shader turns the glossiness into the roughness that
  way, so `param_glossiness` cancels out), metalness = its blue.
- The normal map and the diffuse texture stay as they are.
- `param_specular` = twice the mean of the red of the specgloss map: the spec-gloss shader takes 8% × red for the reflectance of
  a non-metal, the pbr shader 4% × `param_specular`.
- `param_reflection` = the old `param_reflection` × the mean alpha of the normal map, which was the reflection mask.

It reports what a parameter can't carry: a specular level or a reflection mask that varies over the texture (now one value), and
parameters the pbr shader doesn't have.

What it doesn't do:

- **The colour isn't de-lit.** Light painted into the diffuse texture stays. The material is in the PBR format, but it looks as it
  did, which is the point of a repack. Repainting the base colour is what makes it look better.
- `parallax_specgloss` and `reflmap_specgloss` aren't converted. The old parallax keeps the height in the blue of the normal map and
  shifts it on another scale than `pbr_parallax`. The reflection-map shaders have no counterpart.
- The parts of the catenary stay on spec-gloss: that shader lays the dust of the wires on them (`param_dust`) and snow on the
  poles, and the pbr shader does neither.

## The examples

Compared on staging, macOS, OpenGL 4.6 and Vulkan, with the same cameras and a fixed `randomseed`. The log has no new errors.

Repacked with the tool, at noon:

| Material | Notes |
|---|---|
| `dynamic/pkp/ep09_v2/104e-046,1.mat`, `104e-046,2.mat` | the body of the EP09. The reflection mask of side 1 varied (spread 0.16), now 0.184 |
| `textures/miejskie/sportowe/bramki_new.mat`, `bramki_old.mat`, `bramki_old2.mat` | football goals. The specular level of `bramki_old` varied (spread 0.22) |

Under 4% of the pixels changed, by at most 71 of 765 (the sum of the three channels), where a varying mask became one value.

Made anew, to show what the format gives: `dynamic/pkp/ep09_v2/components/wozek.mat`, the bogies of the EP09. The texture had no
`.mat`, so the game drew it with the default shader and left its normal and specgloss maps unread (both are flat: no gloss, no
metal). The new material has an ORM map with the tread of the wheels as bare polished steel (metalness 1, roughness 0.15) and the
rest of the bogie as the specgloss map gives it (roughness 1, `param_specular` 0.44), and a copy of the diffuse texture with the
tread in the colour of steel (`wozek_base`). The tread is the UV island of the faces of the `wheel*` submodels that face away from
the axle at the full radius. Seen from the rail, the tread now reflects the sky where it was black.
