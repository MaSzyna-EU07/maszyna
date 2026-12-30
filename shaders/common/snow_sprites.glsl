// the snow on the windscreens laid together from the sprites of the atlas (mat_snow_windscreen.frag, water_snowlayer.comp): the
// tuning of the look of the snow and the laying of the lumps, the dots and the drops. the including file declares the samplers
// raindropsatlas and normalmap (the atlas of the snow and its normal map) and includes random.glsl and water.glsl before

#ifndef SNOW_SPRITES_GLSL
#define SNOW_SPRITES_GLSL

// --- tuning ------------------------------------------------------------------------------------------------------------------
const float snow_flake_cell = 0.010; // a dot, a small puff or a drop at most every this many metres of the glass (its size)
const float snow_crystals   = 0.35;  // share of the cells with a little dry snow showing a dot or a small puff
const float snow_drops      = 0.05;  // share of the texels with the water of a melted flake showing a drop (more with more water)
const float snow_deep       = 2.5;   // mm of snow from which the cover is opaque (no picture behind it)
const float snow_cover      = 0.25;  // the lumps get opaque from three times this many mm of snow
const float snow_lump_cell  = 0.0225; // a lump at most every this many metres of the glass (its size: up to two of them)
const vec2  snow_lump_grow  = vec2(0.75, 0.88); // a lump's size as it comes .. on thick snow, of its size (small gaps stay open)
const float snow_heap_cells = 2.85;  // the heaps the lumps come in, cells of the lumps (bigger: bigger heaps)
const float snow_heap_wide  = 7.3;   // and the wider ones they lie in (two sizes: no even pattern of patches)
const float snow_opaque     = 1.8;   // mm of fresh snow letting 1/e of the light through (packed: half of it)
const float snow_ice        = 0.75;  // opacity of a lump until the snow gets thick (icy: the picture shows through, bent)
const vec3  snow_ice_tint   = vec3(0.93, 0.97, 1.0);   // the colour of the icy snow
const float snow_thin       = 0.5;   // opacity of the most glassy flake; each flake is at random from it to fully white
const float snow_glassy     = 0.45;  // opacity of the most glassy lump until the snow gets thick; each lump from it to fully white
const float snow_lump_white = 0.88;  // opacity of the whitest lump until the snow gets thick (the flakes under it show through)
const float snow_bump       = 1.0;   // strength of the relief from the normal map, 0 = flat
const float snow_gloss      = 0.8;   // glints of the sun / headlights on the wet snow, 0 = matt
const float snow_ice_bend   = 1.0;   // how strongly the icy snow bends the picture behind it, of the bend of a drop
const float snow_translucency = 0.8; // glow of thin snow when you look towards the sun / a lamp, 0 = off
const float snow_haze       = 1.0;   // blur of the scene behind thin snow (frosted glass), 0 = off
const float snow_drop_bend  = 1.0;   // how strongly the drops bend the picture behind them
const float snow_wet_blur   = 0.6;   // blur of the scene behind a wet film
const vec2  snow_blur_mm    = vec2(0.05, 0.6); // the scene behind the snow blurred from .. fully at this many mm of it (as the rain
                                               // mists the glass up: the gaps between the lumps too, clear again behind a blade)

const float WS_REFR_MAXPX = 96.0;    // the largest picture shift the post-processing makes, screen pixels; as rain_windscreen_haze.glsl
const float WS_BEND_ENC   = 60.0;    // the bend request in the velocity target; as rain_windscreen_haze.glsl
const float WS_DROP_BIAS  = 192.0;
const float WS_ENC        = 64.0;    // the haze request in the velocity target; as rain_windscreen_haze.glsl

const float SNOW_FRESH  = 0.1;       // water in a mm of fresh snow, mm (as water_snow.comp)
const float SNOW_PACKED = 0.4;       // and of packed snow

// tiles of the atlas
const int TILE_DROP = 15;

vec2  snUV   = vec2(0.0); // the place on the glass laid, uv
int   snSlot = 0;
uint  snMap  = 0u;
bool  snBig  = true;      // a 4 x 4 atlas (else the older 2 x 2)
float snHaze = 0.0;       // the picture behind is blurred (thin snow, a wet film)
vec2  snBend = vec2(0.0); // the drops bend the picture behind (their normals, weighted)
float snBendA = 0.0;

struct sprite_acc
{
    vec3 rgb;     // premultiplied
    float a;
    vec3 n;       // premultiplied, tangent space
    float tr;     // translucency, premultiplied
};

// the corner of a tile in the atlas; an older 2 x 2 atlas stands its four tiles in for the sixteen
// the rows of the tiles counted from the top of the picture of the atlas (as snieg_atlas_maszyna.py makes it), the v of the
// texture from its bottom: the first row is at the top of the texture (the tiles of the old 2 x 2 atlas the same way)
vec2 snTile(int tile)
{
    if (snBig)
        return vec2(float(tile % 4), float(3 - tile / 4)) * 0.25;
    int old = 0;                                  // a fluffy flake
    if ((tile == 6) || (tile == 7))
        old = 2;                                  // crumbs
    else if ((tile >= 8) && (tile != 10) && (tile != 11) && (tile != TILE_DROP))
        old = 1;                                  // a wet lump
    else if (tile == TILE_DROP)
        old = 3;                                  // a melted spot
    return vec2(float(old % 2), float(1 - old / 2)) * 0.5;
}

float snTileSize()
{
    return snBig ? 0.25 : 0.5;
}

// the snow under the middle of a sprite: the texel of the map there, not filtered between four (a sprite reads it once for all
// of its pixels, so it changes nothing of its shape; two reads of the storage instead of eight, for each sprite of each pixel)
vec4 snSnowAt(vec2 uv)
{
    return water_snow_texel(uint(snSlot), snMap, ivec2(floor(uv * float(WATER_MAP))));
}

// how white a sprite is (0 glassy, stuck and half melted, 1 dry powder), at random from its Random, whiter where the snow is
// Thick (0 .. 1); another number than Random, so it goes its own way of the tone
float snWhite(float random, float thick)
{
    float r = fract(random * 13.731 + 0.377);
    return smoothstep(0.0, 1.0, clamp(r + (thick - 0.5) * 0.7, 0.0, 1.0));
}

// a sprite over the accumulator: Local the place in it (0 .. 1), Rot its rotation (cos, sin), Tone its colour
void snSprite(vec2 local, int tile, float alpha, vec3 tone, vec2 rot, float flip, float lod, float bend, inout sprite_acc acc)
{
    vec2 uv = snTile(tile) + local * snTileSize();
    vec4 t = textureLod(raindropsatlas, uv, lod);
    vec4 n = textureLod(normalmap, uv, lod);
    float a = clamp(t.a * alpha, 0.0, 1.0);
    if (a <= 0.002)
        return;
    vec2 nxy = (n.rg * 2.0 - 1.0) * snow_bump;
    nxy.x *= flip;
    vec2 nuv = vec2(rot.x * nxy.x - rot.y * nxy.y, rot.y * nxy.x + rot.x * nxy.y);
    vec3 nT = vec3(nuv, sqrt(max(1.0 - dot(nuv, nuv), 0.02)));
    // front to back: the sprites come from the top one down (the same picture as laying them back to front), so the pixel stops
    // looking once the snow over it covers it
    float w = a * (1.0 - acc.a);
    acc.rgb += t.rgb * tone * w;
    acc.n   += nT * w;
    acc.tr  += (1.0 - t.a * 0.55) * w;
    acc.a   += w;
    // all the snow bends the picture behind it (wet icy snow, slush, drops), as the drops of the rain; the drops and the slush
    // the most
    float bends = snow_ice_bend * bend;   // the atlas holds icy snow only
    float wb = a * (1.0 - snBendA);
    snBend  += nuv * bends * wb;
    snBendA += wb;
}

// where in a sprite the pixel is: P the pixel and C the centre of the sprite, in the units of its grid (the size of the sprite
// in them), Aspect the cells as they lie on the glass; false outside the sprite
bool snLocal(vec2 p, vec2 c, float size, vec2 aspect, vec2 rot, float flip, float aniso, out vec2 local)
{
    vec2 d = (p - c) * aspect;
    vec2 r = vec2(rot.x * d.x + rot.y * d.y, -rot.y * d.x + rot.x * d.y);
    r.x *= flip / aniso;
    local = r / size + 0.5;
    return all(greaterThanEqual(local, vec2(0.0))) && all(lessThanEqual(local, vec2(1.0)));
}

float snLod(float pixelUV, float sizeUV)
{
    float tilePx = float(textureSize(raindropsatlas, 0).x) * snTileSize();
    return clamp(log2(max(pixelUV / sizeUV * tilePx, 1.0)), 0.0, 6.0);
}

// how wet the snow of a state of the map is (0 dry .. 1 slush)
float snWetness(vec4 q)
{
    return q.y / (q.y + q.x * mix(SNOW_FRESH, SNOW_PACKED, q.z) + 1e-4);
}

// the tone of the snow: grey and darker when wet (slush), a little grey when packed
vec3 snTone(vec4 q, float random)
{
    vec3 tone = vec3(mix(0.94, 1.04, random)) * snow_ice_tint;
    tone *= mix(vec3(1.0), vec3(0.95, 0.96, 0.98), q.z);
    return tone * mix(vec3(1.0), vec3(0.88, 0.91, 0.94), smoothstep(0.3, 0.8, snWetness(q)));
}

// how much a cell of the lumps lies in a heap: the snow landing side by side runs together, so the lumps come in heaps with
// barer glass between them; a random number for every few cells, blended between them (the same for every pixel of the cell)
float snHeapNoise(ivec2 cell, float cells, uint salt)
{
    vec2 c = (vec2(cell) + 0.5) / cells;
    ivec2 i = ivec2(floor(c - 0.5));
    vec2 f = c - 0.5 - vec2(i);
    f = f * f * (3.0 - 2.0 * f);
    uint s00 = Hash(uvec3(uvec2(i + 8192), salt));
    uint s10 = Hash(uvec3(uvec2(i + ivec2(1, 0) + 8192), salt));
    uint s01 = Hash(uvec3(uvec2(i + ivec2(0, 1) + 8192), salt));
    uint s11 = Hash(uvec3(uvec2(i + ivec2(1, 1) + 8192), salt));
    return mix(mix(RandF(s00), RandF(s10), f.x), mix(RandF(s01), RandF(s11), f.x), f.y);
}
// heaps of two sizes, the small ones in the wide ones, so the glass shows no even pattern of patches
float snHeap(ivec2 cell)
{
    return 0.6 * snHeapNoise(cell, snow_heap_cells, 53u) + 0.4 * snHeapNoise(cell, snow_heap_wide, 59u);
}

// the lumps, in grids of cells of snow_lump_cell metres of the glass, shifted against each other. every cell of a grid has its
// lump fixed once (its tile, place, turn, size and the snow it takes to be there): the lump comes when the snow of the map around
// it reaches that, grows a little with more snow, and stays as it is until the snow goes (a blade, the melting); it never turns
// into another lump. the grids come one after the other as the snow piles up: dots and crumbs first, then puffs, clumps, and last
// the big lumps of packed snow which close the glass. in a heap (the snow landing side by side runs together) they come sooner
struct lump_grid
{
    vec2 shift;      // the grid shifted, cells
    uint salt;
    vec2 snow;       // the snow it takes for a lump of the grid to come, mm: from .. to (random per cell)
    vec2 size;       // the size of its lumps, cells: from .. to (random per cell)
    int tiles;       // its tiles, in sn_lump_tiles: the first one and how many
    int count;
    float share;     // the share of its cells having a lump at all (1: all of them)
};

// the tables of the snow below are worked out by branches and sums, not read from constant arrays indexed by a number known only
// while running, and the lists of the layer are written whole words at a time (snRefPut()): the compiler of the NVIDIA driver
// 610.88 crashed on water_snowlayer.comp made the other way (a read of address 8 in nvgpucomp64.dll), which took the whole
// simulator down as the cab loaded

// the tiles of the lumps, as the grids take them: the fleece (2-5, and the clumps made of it, 8, 9) and the packed snow (10-15).
// Index 0 .. 11: the tiles 2, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15
int snLumpTile(int index)
{
    return index + ((index < 4) ? 2 : 4);
}

// the grids of the lumps, coming one after the other as the snow piles up, each on the ones before, in the order they are laid
// (front to back, the top one first): all of them icy fleece (the dense puffs and clumps, tiles 2-5, 8, 9), more and bigger, closing
// the glass by 2-3 mm; now and then a single lump of packed snow on top (tiles 10-15)
const int SN_GRIDS = 5;
// Grid 0 .. SN_GRIDS - 1. one return at the end: with a return of the struct in every branch the compiler of the NVIDIA driver
// 610.62 crashes in Vulkan on both programs which use the table, water_snowlayer.comp and mat_snow_windscreen.frag (a read of
// address 8 in nvgpucomp64.dll)
lump_grid snGrid(int grid)
{
    lump_grid row;
    switch (grid)
    {
    case 0:
        row = lump_grid(vec2(0.4, 0.6), 271u, vec2(0.6, 2.0), vec2(1.2, 1.6), 6, 6, 0.03);
        break;
    case 1:
        row = lump_grid(vec2(0.75), 251u, vec2(1.0, 2.6), vec2(1.2, 3.0), 2, 4, 1.0);
        break;
    case 2:
        row = lump_grid(vec2(0.0, 0.5), 233u, vec2(0.6, 1.8), vec2(1.4, 3.0), 0, 6, 1.0);
        break;
    case 3:
        row = lump_grid(vec2(0.75, 0.25), 151u, vec2(0.2, 1.0), vec2(1.0, 3.0), 2, 4, 1.0);
        break;
    default:
        row = lump_grid(vec2(0.0), 31u, vec2(0.02, 0.5), vec2(0.8, 2.6), 2, 4, 1.0);
        break;
    }
    return row;
}
// (nine grids before: each grid alone covers the glass a few times over, so five close it as well, with fewer sprites one on
// another at a pixel)

const float SN_COVERED = 0.998;   // the snow over the pixel covering it: the sprites under it are not looked at

// the dots and the drops, in cells of snow_flake_cell metres of the glass: in many of the cells holding a little dry snow a dot
// or a small puff sits between the lumps, in some of those holding only water a drop of a melted flake. the flake of a Cell at P
// (the place in cells): true when it is there and comes within Reach (cells) of P; laid over Acc where it covers P
bool snFlakeCell(vec2 p, ivec2 cell, vec2 perUV, float pixelUV, float reach, inout sprite_acc acc)
{
    uint seed = Hash(uvec3(uvec2(cell + 8192), 17u + 7u * uint(snSlot)));
    vec2 centre = vec2(cell) + 0.15 + 0.7 * vec2(RandF(seed), RandF(seed));
    // every draw of the cell first, in the order they always came, so the flake doesn't change: the map is the costly part, so
    // it is read only for a flake which, as big as it gets, covers the pixel
    float chance = RandF(seed);
    float ang = RandF(seed) * 6.2831853;
    vec2 rot = vec2(cos(ang), sin(ang));
    float flip = (RandF(seed) < 0.5) ? -1.0 : 1.0;
    float kind = RandF(seed);
    float random = RandF(seed);
    float sizeDraw = mix(0.6, 1.0, RandF(seed));
    vec2 local;
    if (false == snLocal(p, centre, sizeDraw * 1.4 + 2.0 * reach, vec2(1.0), rot, flip, 1.0, local))
        return false;
    vec4 q = snSnowAt(centre / perUV);
    // only the dry snow has its flakes: no drops of the melted ones (the round drops and the wet lumps with their film, tiles 8, 9,
    // 14, 15, aren't used)
    bool drop = false;
    bool crystal = (q.x >= 0.05);
    if (false == crystal)
        return false;
    if (chance > (drop ? snow_drops * smoothstep(0.03, 0.2, q.y) : snow_crystals))
        return false;
    float size = sizeDraw * (drop ? mix(0.7, 1.4, smoothstep(0.03, 0.3, q.y)) : 1.0);
    if (false == snLocal(p, centre, size + 2.0 * reach, vec2(1.0), rot, flip, 1.0, local))
        return false;
    if (false == snLocal(p, centre, size, vec2(1.0), rot, flip, 1.0, local))
        return true;
    int tile = min(int(kind * 4.0), 3);                    // the small clump, the dots and the scattered crystals (tiles 0, 1, 6, 7)
    tile += (tile < 2) ? 0 : 4;
    float white = snWhite(random, smoothstep(0.05, snow_cover * 3.0, q.x));
    float alpha = mix(snow_thin, 1.0, white);
    vec3 tone = mix(snTone(q, random), vec3(1.0), white * 0.6);
    snSprite(local, tile, alpha, tone, rot, flip, snLod(pixelUV, size / max(perUV.x, perUV.y)), 1.0 - white, acc);
    return true;
}

// the lump of a Cell of a Grid at P (the place in the cells of the grid, shifted): true when it is there and comes within Reach
// (cells) of P; laid over Acc where it covers P
bool snLumpCell(vec2 p, ivec2 cell, vec2 perUV, lump_grid grid, float pixelUV, float reach, inout sprite_acc acc)
{
    uint seed = Hash(uvec3(uvec2(cell + 4096), grid.salt + 7u * uint(snSlot)));
    vec2 centre = vec2(cell) + 0.1 + 0.8 * vec2(RandF(seed), RandF(seed));
    // every draw of the cell first, in the order they always came, so the lump doesn't change: the map is the costly part, so it
    // is read only for a lump which, as big as it grows, covers the pixel (most of the nine cells don't)
    float needsDraw = RandF(seed);
    if (RandF(seed) >= grid.share)
        return false;
    float ang = RandF(seed) * 6.2831853;
    vec2 rot = vec2(cos(ang), sin(ang));
    float flip = (RandF(seed) < 0.5) ? -1.0 : 1.0;
    int tile = snLumpTile(grid.tiles + min(int(RandF(seed) * float(grid.count)), grid.count - 1));
    float random = RandF(seed);
    float aniso = mix(0.6, 1.0, RandF(seed));
    float sizeDraw = mix(grid.size.x, grid.size.y, RandF(seed));
    vec2 local;
    if (false == snLocal(p, centre, sizeDraw * snow_lump_grow.y + 2.0 * reach, vec2(1.0), rot, flip, aniso, local))
        return false;
    // the snow it takes, sooner in a heap
    // the snow it takes, sooner in a heap; the thicker the snow, the less the heaps show (it evens out over the glass)
    vec4 q = snSnowAt((centre - grid.shift) / perUV);
    float even = smoothstep(snow_cover * 3.0, snow_deep, q.x);
    float needs = mix(grid.snow.x, grid.snow.y, needsDraw) * mix(mix(1.25, 0.75, snHeap(cell)), 1.0, even);
    if (q.x <= needs)
        return false;
    float size = sizeDraw * mix(snow_lump_grow.x, snow_lump_grow.y, smoothstep(needs, needs * 2.0 + 0.2, q.x));
    if (false == snLocal(p, centre, size + 2.0 * reach, vec2(1.0), rot, flip, aniso, local))
        return false;
    if (false == snLocal(p, centre, size, vec2(1.0), rot, flip, aniso, local))
        return true;
    // fading in over the first snow (no flicker on the edge), opaque when thick; the thick snow bends nothing
    float deep = smoothstep(snow_cover * 3.0, snow_deep, q.x);
    float white = snWhite(random, smoothstep(snow_cover, snow_deep, q.x));
    float alpha = smoothstep(needs, needs + 0.04, q.x) * mix(mix(snow_glassy, snow_lump_white, white), 1.0, deep);
    vec3 tone = mix(snTone(q, random), vec3(1.0), white * 0.6);
    snSprite(local, tile, alpha, tone, rot, flip, snLod(pixelUV, size / max(perUV.x, perUV.y)), (1.0 - deep) * (1.0 - white), acc);
    return true;
}

// the snow of the glass laid together: the flakes over the lumps, as water_snowlayer.comp lists them for the texels of the layer
// and mat_snow_windscreen.frag lays them at its pixels (or, for a glass without the layer, all of them at its pixels)
struct snow_layer_s
{
    vec3  rgb;    // premultiplied
    float a;
    vec3  n;      // premultiplied, tangent space
    float tr;     // translucency, premultiplied
    vec2  bend;   // the bend of the picture behind, weighted
    float bendA;  // its weight
    float haze;   // the blur of the picture behind the thin snow
};

snow_layer_s snFinish(sprite_acc flakes, sprite_acc layer)
{
    snow_layer_s s;
    // the flakes over the layer
    s.rgb = flakes.rgb + layer.rgb * (1.0 - flakes.a);
    s.a   = flakes.a + layer.a * (1.0 - flakes.a);
    s.n   = flakes.n + layer.n * (1.0 - flakes.a);
    s.tr  = flakes.tr + layer.tr * (1.0 - flakes.a);
    s.bend = snBend;
    s.bendA = snBendA;
    // the picture behind thin flakes is blurred
    s.haze = smoothstep(0.0, 0.3, flakes.a + layer.a) * (1.0 - smoothstep(0.5, 0.9, layer.a)) * 0.6;
    return s;
}

// the snow of the glass laid together at UV from all the cells around it. Span: metres of the glass in a unit of its uv;
// PixelUV: the uv a pixel covers (the level of the atlas). snSlot, snMap and snBig set before
snow_layer_s snCompose(vec2 uv, vec2 span, float pixelUV)
{
    snUV = uv;
    snBend = vec2(0.0);
    snBendA = 0.0;
    sprite_acc layer = sprite_acc(vec3(0.0), 0.0, vec3(0.0), 0.0);
    sprite_acc flakes = sprite_acc(vec3(0.0), 0.0, vec3(0.0), 0.0);
    // laid front to back: the flakes, then the grids from the top one down, so a pixel stops looking once the snow over it covers
    // it
    vec2 perF = span / snow_flake_cell;
    vec2 pF = uv * perF;
    ivec2 hereF = ivec2(floor(pF));
    for (int oy = 1; oy >= -1; --oy)
        for (int ox = 1; ox >= -1; --ox)
            snFlakeCell(pF, hereF + ivec2(ox, oy), perF, pixelUV, 0.0, flakes);
    vec2 perL = span / snow_lump_cell;
    for (int g = 0; g < SN_GRIDS; ++g)
    {
        lump_grid grid = snGrid(g);
        vec2 pL = uv * perL + grid.shift;
        ivec2 hereL = ivec2(floor(pL));
        for (int k = 0; k < 9; ++k)
        {
            if (layer.a >= SN_COVERED)
                return snFinish(flakes, layer);   // the grids over this one cover the pixel
            snLumpCell(pL, hereL + ivec2(1 - k % 3, 1 - k / 3), perL, grid, pixelUV, 0.0, layer);
        }
    }
    return snFinish(flakes, layer);
}

// the layer of the snow of a glass (water_snowlayer.comp writes it, mat_snow_windscreen.frag reads it) holds for each of its
// texels (~1 mm of the glass) the sprites coming within it, in the order they are laid: up to SN_REFS bytes in four uint, each
// 1 + the list (0 the flakes, 1 .. SN_GRIDS the grids of the lumps) times 16 + the cell around the texel (0 .. 8: 1 - the column
// offset + 3 * (1 - the row offset)), 0 after the last one (a layer cleared to zeros lists nothing). the glass lays only those at
// its pixels, sharp from the atlas as when it laid all of the cells around itself, at a fraction of the cost
const int SN_REFS = 6;    // the top ones, the listing stops when full (sixteen fit in the four uint; 8 if thick snow shows gaps)
// which of the sprites at a texel get listed does not hang on what lies over them (the cover of the sprites over it changes
// as the snow grows, and the sprites under it would come and go): of the cells of a list touching the texel those of the lowest
// rank, fixed per cell, so the texels side by side keep the same sprites

// the list Refs with the sprite Ref put at its place Count (0 .. 15)
uvec4 snRefPut(uvec4 refs, int count, uint ref)
{
    uint shift = 8u * uint(count & 3);
    uint keep = ~(255u << shift);
    uint bits = (ref + 1u) << shift;
    int word = count >> 2;
    if (word == 0)
        refs.x = (refs.x & keep) | bits;
    else if (word == 1)
        refs.y = (refs.y & keep) | bits;
    else if (word == 2)
        refs.z = (refs.z & keep) | bits;
    else
        refs.w = (refs.w & keep) | bits;
    return refs;
}

// the word of the list Refs holding its place Count (0 .. 15)
uint snRefWord(uvec4 refs, int count)
{
    int word = count >> 2;
    if (word == 0)
        return refs.x;
    if (word == 1)
        return refs.y;
    if (word == 2)
        return refs.z;
    return refs.w;
}

// the rank of the cell Cell of the list List: the cells of the lowest rank are listed first
uint snRank(ivec2 cell, uint list)
{
    return Hash(uvec3(uvec2(cell + 4096), 977u + 131u * list));
}

// the list Refs with up to Room of the cells Found (bits 0 .. 8, the cells around Here) of the list List put at its place Count
// and on, those of the lowest rank first. the cells are looked over anew for every one taken (no arrays indexed while running)
uvec4 snKeep(uint found, ivec2 here, uint list, int room, uvec4 refs, inout int count)
{
    for (int taken = 0; taken < room; ++taken)
    {
        if (found == 0u)
            break;
        int best = 0;
        uint low = 0xffffffffu;
        for (int k = 0; k < 9; ++k)
        {
            if ((found & (1u << uint(k))) == 0u)
                continue;
            uint rank = snRank(here + ivec2(1 - k % 3, 1 - k / 3), list);
            if (rank <= low)
            {
                best = k;
                low = rank;
            }
        }
        found &= ~(1u << uint(best));
        refs = snRefPut(refs, count, 16u * list + uint(best));
        ++count;
    }
    return refs;
}

// the sprites of the texel of the layer centred at UV (PixelUV its size in the uv), as the layer holds them
uvec4 snList(vec2 uv, vec2 span, float pixelUV)
{
    snUV = uv;
    snBend = vec2(0.0);
    snBendA = 0.0;
    uvec4 refs = uvec4(0u);
    int count = 0;
    // the sprites coming within the corners of the texel (cells of the list), as big as they grow before it is listed anew
    float half_diagonal = 0.75 * pixelUV;
    vec2 perF = span / snow_flake_cell;
    vec2 pF = uv * perF;
    ivec2 hereF = ivec2(floor(pF));
    float reachF = half_diagonal * max(perF.x, perF.y) * 1.25;
    uint found = 0u;
    for (int k = 0; k < 9; ++k)
    {
        sprite_acc one = sprite_acc(vec3(0.0), 0.0, vec3(0.0), 0.0);
        if (snFlakeCell(pF, hereF + ivec2(1 - k % 3, 1 - k / 3), perF, pixelUV, reachF, one))
            found |= 1u << uint(k);
    }
    refs = snKeep(found, hereF, 0u, 2, refs, count);   // two flakes at most, the rest of the list for the lumps
    vec2 perL = span / snow_lump_cell;
    float reachL = half_diagonal * max(perL.x, perL.y) * 1.25 + 0.05;
    for (int g = 0; g < SN_GRIDS; ++g)
    {
        if (count >= SN_REFS)
            break;   // the list is full
        lump_grid grid = snGrid(g);
        vec2 pL = uv * perL + grid.shift;
        ivec2 hereL = ivec2(floor(pL));
        found = 0u;
        for (int k = 0; k < 9; ++k)
        {
            sprite_acc one = sprite_acc(vec3(0.0), 0.0, vec3(0.0), 0.0);
            if (snLumpCell(pL, hereL + ivec2(1 - k % 3, 1 - k / 3), perL, grid, pixelUV, reachL, one))
                found |= 1u << uint(k);
        }
        refs = snKeep(found, hereL, uint(g + 1), SN_REFS - count, refs, count);
    }
    return refs;
}

// the snow of the glass laid together at UV from the sprites Refs of the texel of the layer centred at CentreUV (the cells
// counted around that). Span: metres of the glass in a unit of its uv at the texel; PixelUV: the uv a pixel covers
snow_layer_s snComposeRefs(vec2 uv, vec2 centreUV, vec2 span, float pixelUV, uvec4 refs)
{
    snUV = uv;
    snBend = vec2(0.0);
    snBendA = 0.0;
    sprite_acc layer = sprite_acc(vec3(0.0), 0.0, vec3(0.0), 0.0);
    sprite_acc flakes = sprite_acc(vec3(0.0), 0.0, vec3(0.0), 0.0);
    vec2 perF = span / snow_flake_cell;
    vec2 perL = span / snow_lump_cell;
    for (int r = 0; r < SN_REFS; ++r)
    {
        uint ref = (snRefWord(refs, r) >> (8u * uint(r & 3))) & 255u;
        if (ref == 0u)
            break;
        --ref;
        int list = int(ref >> 4u);
        int k = int(ref & 15u);
        ivec2 offset = ivec2(1 - k % 3, 1 - k / 3);
        if ((list == 0) && (k < 9))
        {
            snFlakeCell(uv * perF, ivec2(floor(centreUV * perF)) + offset, perF, pixelUV, 0.0, flakes);
            continue;
        }
        if ((list > SN_GRIDS) || (k >= 9) || (layer.a >= SN_COVERED))
            continue;   // nothing laid, or the grids over this one cover the pixel
        lump_grid grid = snGrid(list - 1);
        ivec2 here = ivec2(floor(centreUV * perL + grid.shift));
        snLumpCell(uv * perL + grid.shift, here + offset, perL, grid, pixelUV, 0.0, layer);
    }
    return snFinish(flakes, layer);
}

// the K-th (0 .. 8) of the texel itself, the ones beside it and the corners: (0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1),
// (-1, 1), (1, -1), (-1, -1)
ivec2 snNear(int k)
{
    if (k == 0)
        return ivec2(0);
    if (k <= 4)
    {
        int side = ((k & 1) == 1) ? 1 : -1;
        return (k <= 2) ? ivec2(side, 0) : ivec2(0, side);
    }
    return ivec2(((k & 1) == 1) ? 1 : -1, (k <= 6) ? 1 : -1);
}

// the metres of the glass in a unit of its uv at UV, from the texel of its map there or, at the edge of the glass, the nearest
// one next to it the glass is on; false when there is none
bool snSpan(uint slot, vec2 uv, out vec2 span)
{
    span = vec2(0.05);
    ivec2 at = clamp(ivec2(floor(uv * float(WATER_MAP))), ivec2(0), ivec2(WATER_MAP - 1));
    // the texel itself first, then the ones beside it, then the corners
    for (int k = 0; k < 9; ++k)
    {
        ivec2 t = clamp(at + snNear(k), ivec2(0), ivec2(WATER_MAP - 1));
        uint axis = (slot * uint(WATER_MAP * WATER_MAP) + uint(t.y * WATER_MAP + t.x)) * 2u;
        if (water_vector(WATER_AXES_VECTOR + axis).w > 0.0)
        {
            span = max(vec2(length(water_vector(WATER_AXES_VECTOR + axis).xyz), length(water_vector(WATER_AXES_VECTOR + axis + 1u).xyz)), vec2(0.05));
            return true;
        }
    }
    return false;
}

#endif
