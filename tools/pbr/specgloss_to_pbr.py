"""Repacks materials of the normalmap_specgloss shader into materials of the pbr shader (docs/pbr-materials.md).

The textures of a spec-gloss material hold the specular level in the red of the specgloss map, the glossiness in its green and
the metalness in its blue, and how much of the surroundings is reflected in the alpha of the normal map. A pbr material takes the
same normal map and diffuse texture and an ORM map: the occlusion of the ambient light in the red, the roughness in the green,
the metalness in the blue. The roughness is 1 - glossiness: the spec-gloss shader turns the glossiness into the roughness that
way, so the param_glossiness of the material cancels out. What the pbr shader has no texture for becomes a parameter, its mean
over the texture: the specular level (twice the mean red, the pbr shader takes 0.5 for the reflectance of 4%) and the
reflection. The tool reports the materials which lose detail by that, and the parameters it can't carry over.

The albedo is not touched: the light painted into the diffuse texture stays. This repacks the data the material already has, it
doesn't make it physically based.

Writes the new .mat files and the ORM maps under --out at the paths they have in the game folder, so that the folder laid over
the game data is the migrated data; the game data itself is only read.

    python tools/pbr/specgloss_to_pbr.py --data <game folder> --out <folder> <material.mat relative to the game folder>...
    python tools/pbr/specgloss_to_pbr.py --check

Needs Pillow and numpy (as tools/zielsko/uprawy.py).
"""

import argparse
import sys
from pathlib import Path

import numpy as np
from PIL import Image

IMAGE_EXTENSIONS = (".dds", ".tga", ".png", ".bmp")  # those of the game Pillow reads, in its order
# the params of the spec-gloss shader that the pbr shader takes as they are
KEPT_PARAMS = {"param_color", "param_diffuse"}
# a texture whose values spread more than this around their mean loses detail as a single parameter
SPREAD_REPORTED = 0.05


def read_material(path):
    """The keys of a .mat file in their order, each with its value."""
    entries = []
    for line in path.read_text(encoding="latin-1").splitlines():
        if ":" not in line or line.lstrip().startswith("//"):
            continue
        key, value = line.split(":", 1)
        entries.append((key.strip(), value.strip()))
    return entries


def find_texture(data, material, name):
    """The image file a texture name of the material stands for, looked up as texture_bank::find_on_disk() does: from the
    folder of the model or vehicle being loaded (the folder of the material, for those that sit there), then from the game
    folder, then from textures/."""
    for base in (material.parent, data, data / "textures"):
        for extension in IMAGE_EXTENSIONS:
            candidate = base / (name + extension)
            if candidate.is_file():
                return candidate
    return None


def orm_of(specgloss):
    """The ORM map of a specgloss map (RGB or RGBA uint8): no occlusion, roughness = 1 - glossiness, the metalness as it was."""
    orm = np.empty(specgloss.shape[:2] + (3,), dtype=np.uint8)
    orm[..., 0] = 255
    orm[..., 1] = 255 - specgloss[..., 1]
    orm[..., 2] = specgloss[..., 2]
    return orm


def orm_name(specgloss_name):
    for suffix in ("_specgloss", "_params"):
        if specgloss_name.endswith(suffix):
            return specgloss_name[: -len(suffix)] + "_orm"
    return specgloss_name + "_orm"


def convert(data, out, relative):
    """Writes the pbr version of one material under out. Returns the lines of its report."""
    material = data / relative
    entries = read_material(material)
    keys = dict(entries)
    if keys.get("shader") != "normalmap_specgloss":
        return [f"{relative}: skipped, shader {keys.get('shader')!r} is not normalmap_specgloss"]
    report = []
    specgloss_file = find_texture(data, material, keys["texture_specgloss"])
    normal_file = find_texture(data, material, keys["texture_normalmap"])
    if specgloss_file is None or normal_file is None:
        return [f"{relative}: skipped, its specgloss or normal map isn't in the game folder"]

    source = Image.open(specgloss_file)
    specgloss = np.asarray(source.convert("RGBA"))
    specular = specgloss[..., 0] / 255.0
    normal = np.asarray(Image.open(normal_file).convert("RGBA"))
    reflection = normal[..., 3] / 255.0
    if specular.std() > SPREAD_REPORTED:
        report.append(f"  the specular level varies over the texture (spread {specular.std():.2f}), now one value")
    if reflection.std() > SPREAD_REPORTED:
        report.append(f"  the reflection varies over the texture (spread {reflection.std():.2f}), now one value")

    # the orm map beside the specgloss map, under out
    orm_texture = orm_name(keys["texture_specgloss"])
    orm_file = out / specgloss_file.relative_to(data).with_name(Path(orm_name(specgloss_file.stem)).name + ".tga")
    orm_file.parent.mkdir(parents=True, exist_ok=True)
    # the rows in the order of the source: the game flips a texture by the origin its file states
    Image.fromarray(orm_of(specgloss), "RGB").save(orm_file, orientation=source.info.get("orientation", -1))

    legacy_reflection = float(keys.get("param_reflection", "1"))
    lines = []
    for key, value in entries:
        if key == "shader":
            lines.append("shader: pbr")
        elif key == "texture_specgloss":
            lines.append(f"texture_orm: {orm_texture}")
        elif key.startswith("param_") and key not in KEPT_PARAMS:
            if key not in ("param_specular", "param_glossiness", "param_reflection"):
                report.append(f"  {key} dropped, the pbr shader has no such parameter")
        else:
            lines.append(f"{key}: {value}")
    lines.append(f"param_specular: {2.0 * specular.mean():.3f}")
    lines.append(f"param_reflection: {legacy_reflection * reflection.mean():.3f}")

    target = out / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text("\n".join(lines) + "\n", encoding="latin-1")
    return [f"{relative}: {orm_file.relative_to(out)}"] + report


def self_check(scratch):
    """Converts a material made up here and checks what comes out."""
    data = scratch / "data"
    out = scratch / "out"
    (data / "textures/t").mkdir(parents=True)
    specgloss = np.zeros((4, 4, 4), dtype=np.uint8)
    specgloss[..., 0] = 64
    specgloss[..., 1] = [[0, 85, 170, 255]] * 4
    specgloss[..., 2] = 200
    specgloss[..., 3] = 255
    Image.fromarray(specgloss, "RGBA").save(data / "textures/t/a_specgloss.tga")
    normal = np.full((4, 4, 4), 128, dtype=np.uint8)
    normal[..., 3] = 102
    Image.fromarray(normal, "RGBA").save(data / "textures/t/a_normal.tga")
    (data / "textures/t/a.mat").write_text(
        "shader: normalmap_specgloss\ntexture_diffuse: t/a\ntexture_normalmap: t/a_normal\ntexture_specgloss: t/a_specgloss\n"
        "param_glossiness: 150\nparam_reflection: 0.5\nsize: -1 6\n", encoding="latin-1")
    convert(data, out, "textures/t/a.mat")
    orm = np.asarray(Image.open(out / "textures/t/a_orm.tga"))
    assert (orm[..., 0] == 255).all()
    assert (orm[0, :, 1] == [255, 170, 85, 0]).all()
    assert (orm[..., 2] == 200).all()
    material = dict(read_material(out / "textures/t/a.mat"))
    assert material["shader"] == "pbr"
    assert material["texture_orm"] == "t/a_orm"
    assert material["texture_normalmap"] == "t/a_normal"
    assert material["size"] == "-1 6"
    assert "param_glossiness" not in material and "texture_specgloss" not in material
    assert material["param_specular"] == f"{2 * 64 / 255:.3f}"
    assert material["param_reflection"] == f"{0.5 * 102 / 255:.3f}"
    print("self-check passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--data", type=Path, help="the game folder, only read")
    parser.add_argument("--out", type=Path, help="where the migrated files go, at their paths in the game folder")
    parser.add_argument("--check", action="store_true", help="run the self-check and nothing else")
    parser.add_argument("materials", nargs="*", help=".mat files, relative to the game folder")
    args = parser.parse_args()
    if args.check:
        import tempfile
        with tempfile.TemporaryDirectory() as scratch:
            self_check(Path(scratch))
        return 0
    if args.data is None or args.out is None or not args.materials:
        parser.error("--data, --out and at least one material are needed")
    for relative in args.materials:
        print("\n".join(convert(args.data, args.out, relative)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
