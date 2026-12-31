#pragma once

#include "object.h"
#include "bindable.h"
#include "buffer.h"
#include "world/worldgeometry.h"
#include <glm/glm.hpp>
#include <algorithm>
#include <cmath>
#include <vector>
#include <cstddef>
#include <array>
#include <utility>
#include <span>

#define UBS_PAD(x) uint8_t PAD[x]

// 12-byte vec3 for structs that must match an exact binary layout (UBOs, vertex data).
// Stays packed regardless of GLM_FORCE_DEFAULT_ALIGNED_GENTYPES.
// Guard prevents redefinition when stdafx.h also defines it.
#ifndef PACKED_VEC3_DEFINED
#define PACKED_VEC3_DEFINED
using packed_vec3 = glm::vec<3, float, glm::packed_highp>;
#endif

namespace gl
{
    class ubo : public buffer
    {
        int index;

    public:
	    ubo(size_t size, int index, GLenum hint = GL_DYNAMIC_DRAW);

        void bind_uniform() const;

        void update(const uint8_t *data, int offset, GLsizeiptr size) const;
        // the bytes given, put from the offset on
        void update(std::span<std::byte const> Data, int Offset) const;
        template <typename T> void update(const T &data, size_t offset = 0) const
        {
            update(std::as_bytes(std::span{&data, 1}), static_cast<int>(offset));
        }
    };

    // layout std140
    // structs must match with GLSL
    // ordered to minimize padding

#pragma pack(push, 1)

    const size_t MAX_TEXTURES = 8;
    const size_t ENVMAP_SIZE = 1024;
    const size_t MAX_CASCADES = 3;
    const size_t HELPER_TEXTURES = 4;
    const size_t SHADOW_TEX = MAX_TEXTURES + 0;
    const size_t ENV_TEX = MAX_TEXTURES + 1;
    const size_t HEADLIGHT_TEX = MAX_TEXTURES + 2;
    // environment map prefiltered with the GGX lobe, see envmapping.glsl
    const size_t ENV_GGX_TEX = MAX_TEXTURES + 3;
    // the prefiltered map: size of its first level and the number of levels. level k holds the reflection of a surface of
    // perceptual roughness ENVMAP_GGX_ROUGHNESS_MIN + (1 - ENVMAP_GGX_ROUGHNESS_MIN) * k / (ENVMAP_GGX_LEVELS - 1); smoother
    // surfaces read the mipmaps of the plain map, which differ little from the lobe there
    const size_t ENVMAP_GGX_SIZE = 256;
    const size_t ENVMAP_GGX_LEVELS = 7;
    const float ENVMAP_GGX_ROUGHNESS_MIN = 0.2f;
    const size_t ENVMAP_GGX_GROUP_SIZE = 8;
    // sky-view table of the atmosphere (sky_atmosphere.frag). past the units the texture cache keeps track of, bound directly
    const size_t SKY_VIEW_TEX = MAX_TEXTURES + HELPER_TEXTURES + 0;
    // cube shadow maps of the lamps (cube map array, depth compared; opengl46_local_shadows). bound directly, like the one above
    const size_t LOCAL_SHADOW_TEX = MAX_TEXTURES + HELPER_TEXTURES + 1;
    // the same for the lamps of scenery models (a texture of its own: the maps have another size)
    const size_t LOCAL_SHADOW_LAMPS_TEX = MAX_TEXTURES + HELPER_TEXTURES + 2;
    // shadow maps of the headlights of vehicles (2d array, depth compared; opengl46_local_shadows), and how many of them there may be
    const size_t HEADLIGHT_SHADOW_TEX = MAX_TEXTURES + HELPER_TEXTURES + 3;
    const size_t MAX_HEADLIGHT_SHADOWS = 4;
    // lights of the occupied cab the probe of the cab is drawn with (gfx::cab_probe, gl::scene_ubs::cab_probe_lamp), at most
    const size_t MAX_CAB_PROBE_LAMPS = 16;
    // the places along the sweep of a blade (dWiperPos 0 .. 1) the rain fallen when it last went over them is kept for
    // (gl::scene_ubs::wiper_rain_pass)
    const size_t WIPER_PASS_BUCKETS = 64;
    // weather (opengl46_weather): the fog of the main view (3d, apply_fog.glsl) and the shadows the clouds cast (2d), read by the
    // shading. bound directly, like the ones above
    const size_t FOG_VOLUME_TEX = MAX_TEXTURES + HELPER_TEXTURES + 4;
    const size_t CLOUD_SHADOW_TEX = MAX_TEXTURES + HELPER_TEXTURES + 5;
    // the clouds drawn into the sky, and the noise the clouds and the fog are made of; bound by the passes which read them
    const size_t CLOUD_TEX = MAX_TEXTURES + HELPER_TEXTURES + 6;
    const size_t CLOUD_SHAPE_TEX = MAX_TEXTURES + HELPER_TEXTURES + 7;
    const size_t CLOUD_DETAIL_TEX = MAX_TEXTURES + HELPER_TEXTURES + 8;
    const size_t CLOUD_COVERAGE_TEX = MAX_TEXTURES + HELPER_TEXTURES + 9;
    const size_t CLOUD_HISTORY_TEX = MAX_TEXTURES + HELPER_TEXTURES + 10;
    // the depth of the opaque scene of the main view drawn before its colour, resolved, for the contact shadows (light_common.glsl).
    // bound directly, like the ones above
    const size_t SCENE_DEPTH_TEX = MAX_TEXTURES + HELPER_TEXTURES + 11;
    // the image of the last frame of the main view with its mipmaps, which the screen space reflections take their colour from
    // (light_common.glsl, gl::scene_ubs::ssr_params). bound directly, like the ones above
    const size_t SSR_HISTORY_TEX = MAX_TEXTURES + HELPER_TEXTURES + 12;
    // (MAX_TEXTURES + HELPER_TEXTURES + 13 is WATER_MASK_TEX, below)
    // the ambient occlusion of the main view worked out from the depth in SCENE_DEPTH_TEX before the colour, half its size, which
    // the shading takes into the ambient light (gfx.postfx.ao.lighting, gl::scene_ubs::ao_params). bound directly, like the ones above
    const size_t SCENE_AO_TEX = MAX_TEXTURES + HELPER_TEXTURES + 14;
    // the probe of the occupied cab (gfx::cab_probe, gl::scene_ubs::cab_probe_box): cube maps of the light of its lamps reflected by
    // the cab and of its albedo. bound directly, like the ones above
    const size_t CAB_PROBE_TEX = MAX_TEXTURES + HELPER_TEXTURES + 15;
    const size_t CAB_PROBE_ALBEDO_TEX = MAX_TEXTURES + HELPER_TEXTURES + 16;
    // the occlusion of the sky and of the sun by the scenery around the camera (gfx::sky_occlusion, gl::scene_ubs::sky_occlusion_*):
    // the heights of the scenery (RGBA32F: the top, the ceiling, the limit of the key light under it, the height of the deep share of
    // the sky under it) and the shares of the sky and the limit of the key light above the top (RGBA16F), toroidal maps read texel by
    // texel with textureGather. bound directly, like the ones above
    const size_t SKY_OCCLUSION_HEIGHT_TEX = MAX_TEXTURES + HELPER_TEXTURES + 17;
    const size_t SKY_OCCLUSION_TEX = MAX_TEXTURES + HELPER_TEXTURES + 18;
    // the probe of the cab drawn last, a small level of its albedo, which the drawing of the probe reads to tell where the windows of
    // the cab are (gfx::cab_probe, gl::scene_ubs::cab_probe_sun). bound directly, like the ones above
    const size_t CAB_PROBE_MASK_TEX = MAX_TEXTURES + HELPER_TEXTURES + 19;
    // the haze of the snow the vehicles throw up, a map around the camera (gfx.snow.wake, gfx::SnowWakeField,
    // gl::weather_ubs::snow_wake_*; RGBA16F: the extinction at the ground, the height of its top, the height of its base), which the
    // fog volume takes into its density. bound directly, like the ones above (20 and 21 are WATER_SNOW_*_TEX, below)
    const size_t SNOW_WAKE_TEX = MAX_TEXTURES + HELPER_TEXTURES + 22;
    // the snow lying around the camera (opengl46_snow, snow.glsl): a texel of four floats (RGBA32F) for every texel of the maps of
    // the occlusion of the sky (gfx::sky_occlusion), toroidal as they are: the height of the surface of the snow, its depth, the
    // ceiling over it and how much it is blown off (-1) or blown in (1). a texture and not a storage buffer: integrated Intel
    // graphics offer 16 storage buffer points, and the point 18 it had was the one of the cells of the rain as well. bound directly
    // with every pass, a stand-in of one texel without the drifts
    const size_t SNOW_CELLS_TEX = MAX_TEXTURES + HELPER_TEXTURES + 23;

    struct scene_ubs
    {
        glm::mat4 projection;
        glm::mat4 inv_view;
        std::array<glm::mat4, MAX_CASCADES> lightview;
        packed_vec3 cascade_end;
        float time;
    	glm::vec4 rain_params;
    	glm::vec4 wiper_pos;
    	glm::vec4 wiper_timer_out;
    	glm::vec4 wiper_timer_return;
        // view space of the pass to the space of the shadow map of a set of headlights (HEADLIGHTS lights with headlight_weights.w
        // above 0 read the map w - 1): x, y 0..1 across the map, z / w the depth of the map, w the distance along the axis of the
        // projector. and x: size of a texel of the map one metre from the projector, y: radius of the filter in texels
        std::array<glm::mat4, MAX_HEADLIGHT_SHADOWS> headlight_shadow;
        std::array<glm::vec4, MAX_HEADLIGHT_SHADOWS> headlight_shadow_params;
        // contact shadows, read from SCENE_DEPTH_TEX; set only for the colour pass of the main view, zero elsewhere.
        // x: length of the rays towards the lights, metres (0: off), y: distance from the camera at which they end, z: steps
        // of the ray towards the sun, w: steps of the rays towards lamps and headlights
        glm::vec4 contact_shadow_params;
        // x: how many lamps and headlights a pixel traces the rays to (0: only the sun), yzw unused
        glm::vec4 contact_shadow_lamps;
        // x: 1 when the cascades of the sun shadows are fitted to the depth of the view (gfx.shadow.sdsm, opengl46_shadow_fit):
        // a point outside the map of its cascade goes to the next cascade whose map holds it. y: the near plane of the cube shadow
        // map of a scenery lamp being drawn by the vulkan renderer (shadowcube.vert), 0 otherwise. z: gfx.shadow.blend. w unused
        glm::vec4 shadow_fit;
        // the screen space reflections (gfx.ssr, gfx::screen_reflections), set only for the colour pass of the main view, zero
        // elsewhere: the view space of the pass to the clip space of the frame whose image the history (SSR_HISTORY_TEX) holds, for
        // the world standing still and for the cab with its vehicle, which moves with the camera
        glm::mat4 ssr_reprojection;
        glm::mat4 ssr_reprojection_cab;
        // the view space of the pass to the box around the vehicle of the cab, -1 .. 1 inside: what is in it is taken to the history
        // with ssr_reprojection_cab
        glm::mat4 ssr_cab_box;
        // x: steps of a ray (0: off), y: the longest ray, metres, z: the roughest surface they're traced for, w: the noise of the
        // frame, 0 .. 1
        glm::vec4 ssr_params;
        // x: the last level of the mipmaps of the history, y: 1 with the box of the cab, z: 1 when the ray tracing fills in what the
        // screen doesn't hold (the vulkan renderer, gfx.raytracing), w: the longest traced ray, metres
        glm::vec4 ssr_params2;
        // the reflection of the surroundings the screen space reflections and the ray tracing don't find, for every pass: x: albedo
        // of the ground below the horizon of the environment map (gfx.ambient.groundalbedo), y used by the vulkan renderer (the
        // foliage traced), z: the share of the light of the sun the low poly interiors (and the cab without its probe) get as the light
        // which comes in through their windows and bounces around them (gfx.interior.bounce), w: 1 when the water of the scenery is drawn
        // as realistic (gfx.water.realistic, water_surface.glsl), 0 as before
        glm::vec4 env_params;
        // the water on the windscreens (mat_rain_windscreen): xyz the velocity of the air against the vehicle of the camera (the
        // share of the wind the particles of the rain drift with, less the velocity of the vehicle), world space, m/s; w the insects
        // the vehicle met so far, at both its ends (bugs_ends.x + bugs_ends.y): what the glasses outside the occupied cab take
        glm::vec4 rain_wind;
        // the ambient occlusion in the light of the surfaces (gfx.postfx.ao.lighting), set only for the colour pass of the main view,
        // zero elsewhere: x 1 when SCENE_AO_TEX holds the occlusion of the depth in SCENE_DEPTH_TEX, y the power it's raised to
        // (gfx.postfx.ao.strength), z the share of it the cab and the low poly interiors take (gfx.postfx.ao.cab), w unused
        glm::vec4 ao_params;
        // the probe of the occupied cab (gfx::cab_probe), set only for the colour pass of the main view, zero elsewhere: the view
        // space of the pass to the space of the probe (the axes of the cab model, metres, the origin in the middle of its box)
        glm::mat4 cab_probe_view;
        // xyz half the size of the box of the cab, w 1 when the probe is there
        glm::vec4 cab_probe_box;
        // x the share of the light of the lamps the cab reflects which lights it again (gfx.cabprobe.bounce), y 1 when the cab reflects
        // itself (gfx.cabprobe.reflections), z the last level of the mipmaps of the probe, w 1 when the
        // ambient light of the cab holds the light of its lamp (it isn't among the lights)
        glm::vec4 cab_probe_params;
        // the drawing of the probe (cabprobe.glsl), set for it only: the lights of the cab (gfx::local_lights::cab_lights()), the
        // brightest first, each: xyz the light in the space of the probe, w 1 / its range squared (0: no more lights); rgb its light,
        // a 1 with a shadow map (LOCAL_SHADOW_TEX); the headlight_weights of that map; xyz the axis of its cone in the space of the
        // probe, w the cosine of its outer half angle (-1: all around); x the cosine of the inner one, y its radius (negative: the
        // soft falloff), zw unused; xyz the light the map was drawn for (the light itself, or the closest one with a map), w unused
        std::array<glm::vec4, MAX_CAB_PROBE_LAMPS> cab_probe_lamp;
        std::array<glm::vec4, MAX_CAB_PROBE_LAMPS> cab_probe_lamp_color;
        std::array<glm::vec4, MAX_CAB_PROBE_LAMPS> cab_probe_lamp_shadow;
        std::array<glm::vec4, MAX_CAB_PROBE_LAMPS> cab_probe_lamp_cone;
        std::array<glm::vec4, MAX_CAB_PROBE_LAMPS> cab_probe_lamp_shape;
        std::array<glm::vec4, MAX_CAB_PROBE_LAMPS> cab_probe_lamp_map;
        // the occlusion of the sky and of the sun by the scenery around the camera (gfx.skyvisibility, gfx::sky_occlusion), zero when
        // there are no maps: x, y the world x, z of the camera of the pass wrapped to the size of the maps (the place of the camera on
        // them), metres; z the world height of the camera; w 1 with the maps, 2 when the volumetric fog reads them too
        glm::vec4 sky_occlusion_origin;
        // x the size of the maps, metres, y their texels across, z the distance from the middle of the maps (the larger of the ones
        // along x and z) the occlusion fades out from, w the distance it fades over
        glm::vec4 sky_occlusion_params;
        // xy the middle of the maps (the main camera they follow) less the camera of the pass, world x and z, metres; z 1
        // when a texel of the maps holds the light back, 0 when none does and they needn't be read; w unused
        glm::vec4 sky_occlusion_center;
        // the drawing of the probe of the cab (cabprobe.glsl), set for it only: the sun (the moon) coming in through the windows. xyz
        // the direction towards it in the space of the probe, w 1 when it lights the probe (CAB_PROBE_MASK_TEX holds the cab); rgb its
        // light, held back by the scenery around the cab (gfx::sky_occlusion) and scaled by gfx.cabprobe.sun, a unused; xyz half the
        // size of the box of the cab, w unused; xyz the middle of the box less the camera of the main view, world space (the shadows
        // of the clouds), w unused
        glm::vec4 cab_probe_sun;
        glm::vec4 cab_probe_sun_color;
        glm::vec4 cab_probe_sun_box;
        glm::vec4 cab_probe_sun_world;
        // the dust on the poles and the fittings of the catenary (catenary_dust, the materials with param_dust): xyz the world position
        // of the camera wrapped to the period of the noise of the dust (catenary_dust::kPeriod), w 1 when it's drawn; rgb its colour
        // (linear), a its strength; x the share of it on the vertical faces, y on the faces looking down, z how patchy it is, w the
        // height above the rails taken for the models which don't know theirs; x, y, z the share of the gloss, the metalness and the
        // reflection full dust takes away, w unused; the profile over the height above the rails, two points (height, amount) a vector
        glm::vec4 dust_origin;
        glm::vec4 dust_color;
        glm::vec4 dust_params;
        glm::vec4 dust_params2;
        std::array<glm::vec4, 4> dust_profile;
        // the snow on the same parts in winter (dust.glsl): xyz colour (linear), w how much (0: none - not winter, switched off)
        glm::vec4 snow_color;
        // x on the tops, y on the windward sides, z on the lee sides and underneath, w patchiness
        glm::vec4 snow_params;
        // x, y, z: how much full snow takes of the gloss, the metal and the reflection; w: size of the regions of one wind, m
        glm::vec4 snow_params2;
        // the insects the glasses at the front end had met (bugs_ends.x) when the blades were at the ends of their sweep, as
        // wiper_timer_out and wiper_timer_return (mat_bugs_windscreen: what hit the glass since a blade went over it); -1 not known.
        // those of the rear end in wiper_bugs_out_rear and wiper_bugs_return_rear
        glm::vec4 wiper_bugs_out;
        glm::vec4 wiper_bugs_return;
        // the place of the camera of the pass in the world, which the models are drawn relative to: xyz of camera_hi the place
        // rounded down to whole 64 metres, of camera_lo the rest (both exact in floats), w unused. mat_vat.vert puts a model in the
        // world with them, inv_view and its modelview (the moment of its animation from its place)
        glm::vec4 camera_hi;
        glm::vec4 camera_lo;
        // the rain the glass meets (mat_rain_windscreen): x the rain fallen so far, in seconds of the heaviest rain standing still (more
        // at speed: the glass runs into it); y how wet the glass is, 0 dry .. 1 as full of drops as it gets (it fills with the rain,
        // dries when it stops); z how fast the glass fills: the share left to fill goes down as exp(-z x the rain fallen); w 1 when the
        // cells of the rain (RAIN_CELLS_SSBO_BINDING) were worked out in this frame, 0 else: the glasses read them only then
        glm::vec4 rain_state;
        // the rain fallen (rain_state.x) when a blade last went over a place of its sweep: element b for the places b / 64 .. (b + 1)
        // / 64 of dWiperPos (the value of the wiper mask of a pixel), x .. w the blades (as wiper_pos); -1 not known. the drops and the
        // haze come back with the rain fallen since. (the moments the blades were at the ends of their sweep, which the pixel took
        // the one of by the way the blade went, gave the rain of a whole sweep back to the place a blade had just wiped)
        std::array<glm::vec4, WIPER_PASS_BUCKETS> wiper_rain_pass;
        // the local frame of the body at the camera of the pass (world_geometry::local_frame): the world space of the scene to the axes
        // the sky and the weather are worked out in, x to the west, y up, z to the north. the identity on the plane, where the world
        // space is these axes everywhere (docs/world-format-eu07.md, step 4)
        glm::mat4 world_frame{1.f};
        // the world space to the axes the maps of the occlusion of the sky are laid out in (gfx::sky_occlusion): on a curved body the
        // local axes of the body at an anchor near the camera, the identity on the plane
        glm::mat4 sky_occlusion_frame{1.f};
        // the wind swaying the trees of TreeGenX (tree_sway.glsl): xyz the wind in the world, m/s (none with treegenx.wind off), w
        // the time, seconds, wrapped every trees::sway_period. the same in every pass of a frame
        glm::vec4 tree_wind;
        // the script screens drawn as displays (gfx::exposure_settings::screen_display()): x 1 when they are (screens.display), y the
        // fixed exposure multiplier the tonemapping applies, z 1 when it applies the automatic exposure too, w the share of the bloom
        // in the image
        glm::vec4 screen_display;
        // xyz: the gains of the white balance of the tonemapping, 0 when there is none (gfx::exposure_settings::white_balance())
        glm::vec4 screen_white_balance;
        // tree_wind of the frame the velocities of the colour pass point to (model_ubs::future): the last frame with the temporal
        // anti-aliasing, where the trees swayed as the wind of then took them; tree_wind itself without it, the sway giving no
        // velocity
        glm::vec4 tree_wind_past{0.f};
        // the gusts of the field the trees of TreeGenX and the grass sway in (wind_gust.glsl, world/windgust.h): xy how far the wind
        // has carried them in this frame, zw in the frame of tree_wind_past, m in x and z of the world wrapped to wind::gustPeriod;
        // x below 0 with gfx.wind.gusts off. the same in every pass of a frame
        glm::vec4 wind_gust{-1.f};
        // x: 1 when the grass and the plants of the scenery are in shades by their place (gfx.grass.light, plant_shade.glsl); y: 1 when
        // the leaves of the trees let the light from behind them through (treegenx.leaflight, light_common.glsl)
        glm::vec4 vegetation{0.f};
        // the insects the glasses of the occupied cab of the vehicle of the wipers meet (mat_bugs_windscreen), counted in seconds of
        // driving at 100 km/h, none below 20 km/h, more the faster: those ahead of the camera along the vehicle only while it goes
        // forward, those behind it only while it goes back, so the glass behind gets none and keeps what it had. xyz of bugs_axis the
        // front of the vehicle (VectorFront()), world space, zero with no vehicle; w unused. x of bugs_ends the insects of the glasses
        // ahead (the front end), y of those behind (the rear end), zw unused. A glass takes them as much as it faces along the vehicle
        glm::vec4 bugs_axis{0.f};
        glm::vec4 bugs_ends{0.f};
        // the insects the glasses at the rear end had met (bugs_ends.y) when the blades were at the ends of their sweep, as
        // wiper_bugs_out and wiper_bugs_return for the front end
        glm::vec4 wiper_bugs_out_rear{-1.f};
        glm::vec4 wiper_bugs_return_rear{-1.f};
    };

    static_assert(sizeof(scene_ubs) == 1472 + 16 * WIPER_PASS_BUCKETS + 80 * MAX_HEADLIGHT_SHADOWS + 96 * MAX_CAB_PROBE_LAMPS, "bad size of ubs");

    // the bucket of scene_ubs::wiper_rain_pass a place of a blade (dWiperPos, 0 .. 1) falls in
    inline std::size_t wiper_pass_bucket(double const Position)
    {
        return std::min(static_cast<std::size_t>(std::max(Position, 0.0) * static_cast<double>(WIPER_PASS_BUCKETS)), WIPER_PASS_BUCKETS - 1);
    }

    // the places blade Wiper went over from From to To (dWiperPos) get the rain fallen Value (-1: not known)
    inline void wiper_pass_mark(scene_ubs &Scene, glm::length_t const Wiper, double const From, double const To, float const Value)
    {
        auto const last{wiper_pass_bucket(std::max(From, To))};
        for (auto bucket{wiper_pass_bucket(std::min(From, To))}; bucket <= last; ++bucket)
            Scene.wiper_rain_pass[bucket][Wiper] = Value;
    }

    // the place of a blade (dWiperPos) the glasses are given: 0 where it is not a number (the park), as nothing of the glass is wiped
    inline double wiper_place(double const Position)
    {
        return std::isfinite(Position) ? Position : 0.0;
    }

    // the moments blade Wiper left its park and its far end (scene_ubs::wiper_timer_out, wiper_timer_return) and the insects met
    // then by the glasses at the front and the rear end (Bugs x, y: wiper_bugs_out, wiper_bugs_return and their _rear), which give
    // the glass under the blade its insects (mat_bugs_windscreen): taken in the
    // frames the blade goes by an end, from it or to it, and kept while it rests at one (the moment made anew in every frame of the
    // rest gave a place which took it a new set of insects in every frame: they flickered where the blades go, until a blade moved).
    // A blade leaving an end in one step past its band (dWiperPos goes by dt / WiperSpeed a frame: past .025 at once below 50 fps
    // for 0.8 s) takes the moment in that step, as it came from the end. Last: the place of the blade in the frame before, -1 for
    // none yet. A blade at rest keeps its place exactly (the park 0, the far end 1); a change below a millionth counts as rest
    inline void wiper_moments(scene_ubs &Scene, glm::length_t const Wiper, double const Position, double const Last, glm::vec2 const Bugs)
    {
        if ((Last >= 0.0) && (std::abs(Position - Last) < 1e-6))
            return;
        auto const from{(Last < 0.0) ? Position : Last};
        if (std::min(Position, from) < .025)
        {
            Scene.wiper_timer_out[Wiper] = Scene.time;
            Scene.wiper_bugs_out[Wiper] = Bugs.x;
            Scene.wiper_bugs_out_rear[Wiper] = Bugs.y;
        }
        if (std::max(Position, from) > .975)
        {
            Scene.wiper_timer_return[Wiper] = Scene.time;
            Scene.wiper_bugs_return[Wiper] = Bugs.x;
            Scene.wiper_bugs_return_rear[Wiper] = Bugs.y;
        }
    }

    // blade Wiper of the vehicle the camera is in, for the glasses of this frame: the places of its sweep it went over since the
    // frame before get the rain fallen now (wiper_pass_mark), its place goes to scene_ubs::wiper_pos (+1 on its way Back) and the
    // moments it left its ends are kept (wiper_moments). Position: dWiperPos; Last: its place in the frame before, -1 for none
    // yet. Gives back its place now, the Last of the next frame
    inline double wiper_blade(scene_ubs &Scene, glm::length_t const Wiper, double const Position, bool const Back, double const Last, float const Rain, glm::vec2 const Bugs)
    {
        auto const position{wiper_place(Position)};
        wiper_pass_mark(Scene, Wiper, (Last < 0.0) ? position : Last, position, Rain);
        Scene.wiper_pos[Wiper] = static_cast<float>(((position > 0.0) && Back) ? position + 1.0 : position);
        wiper_moments(Scene, Wiper, position, Last, Bugs);
        return position;
    }

    // the blades of the vehicle the camera is in, for the glasses of this frame (wiper_blade), in the channels of the masks: the
    // Positions (dWiperPos) and the Directions (wiperDirection) of the vehicle, in the channels Channels gives.
    // Last: their places in the frame before, kept for the next one. a channel with no blade gets none: not wiped, no moments
    // Channels: the wiper each channel of the masks follows, -1 none (TDynamicObject::WiperMaskChannels())
    inline void wiper_blades(scene_ubs &Scene, std::array<double, 4> &Last, std::vector<double> const &Positions, std::vector<bool> const &Directions, std::array<int, 4> const &Channels, float const Rain, glm::vec2 const Bugs)
    {
        auto const count{static_cast<int>(Positions.size())};
        for (std::size_t blade = 0; blade < Last.size(); ++blade)
        {
            auto const wiper{static_cast<glm::length_t>(blade)};
            if (auto const index{Channels[blade]}; index >= 0 && index < count && static_cast<std::size_t>(index) < Directions.size())
            {
                Last[blade] = wiper_blade(Scene, wiper, Positions[index], Directions[index], Last[blade], Rain, Bugs);
                continue;
            }
            Scene.wiper_pos[wiper] = 0.f;
            Scene.wiper_timer_out[wiper] = -1000.f;
            Scene.wiper_timer_return[wiper] = -1000.f;
            Scene.wiper_bugs_out[wiper] = -1.f;
            Scene.wiper_bugs_return[wiper] = -1.f;
            Scene.wiper_bugs_out_rear[wiper] = -1.f;
            Scene.wiper_bugs_return_rear[wiper] = -1.f;
            wiper_pass_mark(Scene, wiper, 0.0, 1.0, -1.f);
            Last[blade] = -1.0;
        }
    }

    // the insects the glasses at the two ends of a vehicle meet in Step seconds at Speed (m/s along the vehicle, signed: forward
    // towards its front): none below 20 km/h, above it the more the faster, counted in seconds of driving at 100 km/h. Only the end
    // the vehicle goes towards meets them, so the glass behind keeps what it had. Bugs: [0] the front end, [1] the rear end
    inline void MeetInsects(std::array<double, 2> &Bugs, double const Speed, double const Step)
    {
        auto &end{(Speed < 0.0) ? Bugs[1] : Bugs[0]};
        end += Step * std::max(std::abs(Speed) * 3.6 - 20.0, 0.0) / 80.0;
    }

    // the gusts of a frame for the scene block (scene_ubs::wind_gust): on with gfx.wind.gusts; scroll how far the wind has carried
    // them (simulation::Environment.GustScroll()), in this frame and, until WindGustPast() says otherwise, in the past one
    inline glm::vec4 WindGust(bool const on, glm::dvec2 const &scroll)
    {
        if (false == on)
            return glm::vec4{-1.f};
        glm::vec2 const carried{scroll};
        return glm::vec4{carried, carried};
    }
    // now with the gusts of the frame the velocities point to: those of past, a WindGust() of then, when the gusts were on then too;
    // otherwise those of now, so a pass without a past (a viewport without the temporal anti-aliasing) gets no velocity of the gusts
    inline glm::vec4 WindGustPast(glm::vec4 const &now, glm::vec4 const &past)
    {
        if (now.x < 0.f)
            return now;
        if (past.x < 0.f)
            return glm::vec4{now.x, now.y, now.x, now.y};
        return glm::vec4{now.x, now.y, past.x, past.y};
    }

    // the camera of a pass in the world for the scene block (scene_ubs::camera_hi, camera_lo)
    inline void set_camera_place(scene_ubs &Ubs, glm::dvec3 const &Place)
    {
        auto const high{glm::floor(Place / 64.0) * 64.0};
        Ubs.camera_hi = glm::vec4{glm::vec3{high}, 0.f};
        Ubs.camera_lo = glm::vec4{glm::vec3{Place - high}, 0.f};
        Ubs.world_frame = glm::mat4{glm::mat3{world_geometry::local_frame(world_geometry::current_body(), Place)}};
    }

    const size_t MAX_PARAMS = 3;

    struct model_ubs
    {
        glm::mat4 modelview;
        glm::mat3x4 modelviewnormal;
        std::array<glm::vec4, MAX_PARAMS> param;

        glm::mat4 future;
        float opacity;
        // the light of a lit submodel, 0 for the rest. negative for the surface of a script screen drawn as a display (screens.display):
        // the shaders take the same light from it (abs), and show the image of the script as it is on the monitor
        float emission;
        float fog_density;
        float alpha_mult;
        float shadow_tone;
        // 1 for the parts of the occupied cab, which the probe of the cab lights and reflects (gl::scene_ubs::cab_probe_box), 2 for the
        // low poly interiors of the vehicles (gl::scene_ubs::env_params). BURIED_RAILS for the rails of a track the snow lying on it
        // hides, which the shaders lay the snow over past the maps of the drifts (snow.glsl). VEHICLE_OUTSIDE for the rest of a vehicle,
        // which the shaders lay no snow on (light_common.glsl). SUNK_BED for the bed of a sunk track, which lies as high as the heads of
        // its rails or over them, and has the snow the wheels keep off those, and where there is one for the ground beside it; anywhere else it's as 0
        static constexpr float BURIED_RAILS{-1.f};
        static constexpr float VEHICLE_OUTSIDE{-2.f};
        static constexpr float SUNK_BED{0.25f};
        float cab_interior{0.f};
        // the part of a numbered light the draw is of, for the instanced draws of the models with lights (gfx.instancedlights):
        // 0 none, 1 + slot for the part lit (Light_On##), 9 + slot for the part dark (Light_Off##). the shaders hide it for the
        // instances whose light state (the word in their matrix) doesn't show it
        float light_part{0.f};
        // 1 while a tree of TreeGenX is drawn (TModel3d::sways()): its vertices sway in the wind by their userdata (tree_sway.glsl).
        // a flag of the draw, not a mark in the vertices: the userdata of other geometry (the blending of the tracks) holds anything
        float swaying{0.f};

        void set_modelview(const glm::mat4 &mv)
        {
            modelview = mv;
            // normal matrix = transpose(inverse(modelview)). The modelview is
            // always affine, so its 3x3 normal matrix depends only on the
            // upper-left 3x3 block; inverting that mat3 directly is markedly
            // cheaper than a full mat4 inverse and yields an identical result
            // (for affine M, mat3(inverse(M)) == inverse(mat3(M))).
            modelviewnormal = glm::mat3x4(glm::transpose(glm::inverse(glm::mat3(mv))));
        }
    };

    static_assert(sizeof(model_ubs) == 208 + 16 * MAX_PARAMS, "bad size of ubs");

    // layout std430 (shader storage buffers)
    // structs must match with GLSL, offsets checked below

    // binding points of the shader storage blocks: layout(std430, binding = ...) in glsl_common
    const GLuint LIGHT_SSBO_BINDING = 0;
    // uniform block of the header of light_data and of its first light, the sun (light_header): what changes from object to object
    // within a pass, written to its own place for every change
    const GLuint LIGHT_HEADER_UBO_BINDING = 8;

    // one light source, element of light_ssbo.lights[] (GLSL: light_s)
    struct light_element
    {
        enum class type_e : uint32_t
        {
            SPOT = 0,
            POINT,
            DIR,
            HEADLIGHTS
        };

        packed_vec3 pos;
        type_e type;

        packed_vec3 dir;
        float in_cutoff;

        packed_vec3 color;
        float out_cutoff;

        float linear;
        float quadratic;

		float intensity;
		// SPOT and POINT (lamps): the radius of the sphere the light shines from, metres (0: a point), below 0 when its light falls
		// off as 1 / (d^2 + r^2) (the soft falloff of blender), see lamp_falloff() of common.glsl
		float ambient;

        // HEADLIGHTS: view space to the space of the beam texture, and the weights of its channels; w: 1 + the shadow map of the
        // headlights (scene_ubs::headlight_shadow), 0 when they have none.
        // SPOT and POINT (lamps): view space to the space of the cube shadow map of the lamp (origin at the lamp), and
        // x: layer of the cube map array the map is in, below 0 when the lamp has no shadow map, y then 1 when it casts no shadows at
        // all (no contact shadows either); y: near plane of the map;
        // z: size of a texel of the map one metre from the lamp; w: radius of the filter, in texels. the map is in the array of
        // the scenery lamps (LOCAL_SHADOW_LAMPS_TEX) when linear is 1, in the one of the cab lamp (LOCAL_SHADOW_TEX) otherwise
        glm::mat4 headlight_projection;
        glm::vec4 headlight_weights;
    };

    // std430 array stride of a struct is its size rounded up to its alignment (16, from mat4/vec4)
    static_assert(sizeof(light_element) == 144, "bad size of light_element");
    static_assert(sizeof(light_element) % 16 == 0, "light_element must be a whole std430 array stride");
    static_assert(offsetof(light_element, pos) == 0, "bad layout of light_element");
    static_assert(offsetof(light_element, type) == 12, "bad layout of light_element");
    static_assert(offsetof(light_element, dir) == 16, "bad layout of light_element");
    static_assert(offsetof(light_element, in_cutoff) == 28, "bad layout of light_element");
    static_assert(offsetof(light_element, color) == 32, "bad layout of light_element");
    static_assert(offsetof(light_element, out_cutoff) == 44, "bad layout of light_element");
    static_assert(offsetof(light_element, linear) == 48, "bad layout of light_element");
    static_assert(offsetof(light_element, quadratic) == 52, "bad layout of light_element");
    static_assert(offsetof(light_element, intensity) == 56, "bad layout of light_element");
    static_assert(offsetof(light_element, ambient) == 60, "bad layout of light_element");
    static_assert(offsetof(light_element, headlight_projection) == 64, "bad layout of light_element");
    static_assert(offsetof(light_element, headlight_weights) == 128, "bad layout of light_element");

    // capacity of light_data.lights; slot 0 is the sun. a buffer size, not a limit of the shaders: they take the
    // number of lights from the header
    const size_t MAX_LIGHTS = 1024;

    // contents of light_ssbo: global lighting header followed by the light array
    struct light_data
    {
        packed_vec3 ambient;
        // number of lights stored in lights[] (the sun included): what the light clusters are culled from
        uint32_t lights_total;

        packed_vec3 fog_color;
        // number of lights (the sun included) the shading loop over lights[] goes through when the lights are not clustered
        uint32_t lights_count;
        // 1 if the shading takes the lights of a fragment from the list of its cluster (lights_count is not used then), 0 if not.
        // set per pass: the cluster grid exists only for the color pass of a perspective view
        uint32_t lights_clustered;
        // scale of the directional part of the sky ambient light (sky_ubo): the factor the ambient light of the object
        // is scaled with (tunnels), 0 where the ambient light is not the sky's (model previews)
        float sky_ambient_factor;
        // 1 if the shading reads rough reflections from the prefiltered environment map, 0 if from the mipmaps of the plain one
        uint32_t env_ggx;
        // lights[] begins at a multiple of 16 bytes
        uint32_t padding;

        std::array<light_element, MAX_LIGHTS> lights;
    };

    static_assert(offsetof(light_data, ambient) == 0, "bad layout of light_data");
    static_assert(offsetof(light_data, lights_total) == 12, "bad layout of light_data");
    static_assert(offsetof(light_data, fog_color) == 16, "bad layout of light_data");
    static_assert(offsetof(light_data, lights_count) == 28, "bad layout of light_data");
    static_assert(offsetof(light_data, lights_clustered) == 32, "bad layout of light_data");
    static_assert(offsetof(light_data, sky_ambient_factor) == 36, "bad layout of light_data");
    static_assert(offsetof(light_data, env_ggx) == 40, "bad layout of light_data");
    static_assert(offsetof(light_data, lights) == 48, "bad layout of light_data");
    static_assert(sizeof(light_data) == 48 + sizeof(light_element) * MAX_LIGHTS, "bad size of light_data");
    // the bytes of light_data in the block of LIGHT_HEADER_UBO_BINDING (std140 lays them out as std430 does)
    constexpr std::size_t LIGHT_HEADER_SIZE = offsetof(light_data, lights) + sizeof(light_element);

    // light clusters (see gl/cluster_grid.h): the view frustum is cut into CLUSTER_GRID_X x CLUSTER_GRID_Y screen
    // tiles and CLUSTER_GRID_Z depth slices, spaced exponentially between the near and far plane of the pass.
    // cluster index = x + CLUSTER_GRID_X * (y + CLUSTER_GRID_Y * z), with x and y counted from the lower left corner
    const GLuint CLUSTER_GRID_X = 16;
    const GLuint CLUSTER_GRID_Y = 9;
    const GLuint CLUSTER_GRID_Z = 24;
    const GLuint CLUSTER_COUNT = CLUSTER_GRID_X * CLUSTER_GRID_Y * CLUSTER_GRID_Z;
    // capacity of the light list of a single cluster
    const GLuint MAX_LIGHTS_PER_CLUSTER = 64;
    // work group size of cluster_build.comp and cluster_cull.comp, which handle one cluster per invocation
    const GLuint CLUSTER_BUILD_GROUP_SIZE = 64;
    const GLuint CLUSTER_CULL_GROUP_SIZE = 64;

    // binding points of the blocks of the scene and of the model being drawn (common.glsl)
    const GLuint SCENE_UBO_BINDING = 0;
    const GLuint MODEL_UBO_BINDING = 1;

    // binding points of the cluster buffers: layout(binding = ...) in common.glsl.
    // the uniform block numbers go together with scene (0), model (1) and instance (3) blocks
    const GLuint CLUSTER_UBO_BINDING = 2;
    const GLuint CLUSTER_AABB_SSBO_BINDING = 1;
    const GLuint CLUSTER_RANGE_SSBO_BINDING = 2;
    const GLuint CLUSTER_INDEX_SSBO_BINDING = 3;
    const GLuint CLUSTER_COUNTER_SSBO_BINDING = 4;

    // layout std140: grid parameters for the pass it was built for (GLSL: cluster_ubo)
    struct cluster_ubs
    {
        glm::mat4 projection;
        float znear;
        float zfar;
        // depth slice of a point with clip space w: floor(log(w) * slice_scale + slice_bias), znear..zfar covers all slices
        float slice_scale;
        float slice_bias;
        // size of the render target the tiles are laid over, in pixels
        float viewport_width;
        float viewport_height;
        // 0 if there is no grid for the pass (orthographic projection)
        uint32_t valid;
        UBS_PAD(4);
    };

    static_assert(sizeof(cluster_ubs) == 96, "bad size of cluster_ubs");
    static_assert(offsetof(cluster_ubs, projection) == 0, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, znear) == 64, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, zfar) == 68, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, slice_scale) == 72, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, slice_bias) == 76, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, viewport_width) == 80, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, viewport_height) == 84, "bad layout of cluster_ubs");
    static_assert(offsetof(cluster_ubs, valid) == 88, "bad layout of cluster_ubs");

    // layout std430: bounding box of a cluster in view space, element of cluster_aabb_ssbo (GLSL: cluster_aabb_s), w unused
    struct cluster_aabb
    {
        glm::vec4 lower;
        glm::vec4 upper;
    };

    static_assert(sizeof(cluster_aabb) == 32, "bad size of cluster_aabb");
    static_assert(offsetof(cluster_aabb, lower) == 0, "bad layout of cluster_aabb");
    static_assert(offsetof(cluster_aabb, upper) == 16, "bad layout of cluster_aabb");

    // layout std430: lights of a cluster, element of cluster_range_ssbo (GLSL: cluster_range_s). the lights are
    // light_data.lights indices stored in the cluster_index_ssbo list from offset on
    struct cluster_range
    {
        uint32_t offset;
        uint32_t count;
    };

    static_assert(sizeof(cluster_range) == 8, "bad size of cluster_range");
    static_assert(offsetof(cluster_range, offset) == 0, "bad layout of cluster_range");
    static_assert(offsetof(cluster_range, count) == 4, "bad layout of cluster_range");

    // layout std430: cluster_counter_ssbo, zeroed before every culling pass. index_count is the allocator of the shared
    // index list, overflow_count the number of (cluster, light) pairs dropped because the cluster already held
    // MAX_LIGHTS_PER_CLUSTER lights
    struct cluster_counters
    {
        uint32_t index_count;
        uint32_t overflow_count;
    };

    static_assert(sizeof(cluster_counters) == 8, "bad size of cluster_counters");
    static_assert(offsetof(cluster_counters, index_count) == 0, "bad layout of cluster_counters");
    static_assert(offsetof(cluster_counters, overflow_count) == 4, "bad layout of cluster_counters");

    // binding points of the sky, exposure and atmosphere buffers: layout(binding = ...) in glsl_common. the sky is a uniform
    // block: 9 vec4 every fragment reads the same of, which keeps a storage buffer point free (see MAX_SSBO_BINDINGS). the
    // result of the atmosphere is written by one compute pass only, which binds it right before its dispatch, so it shares
    // a point with the other compute passes
    const GLuint SKY_UBO_BINDING = 3;
    const GLuint EXPOSURE_SSBO_BINDING = 6;
    const GLuint ATMOSPHERE_RESULT_SSBO_BINDING = 9;
    const GLuint ATMOSPHERE_UBO_BINDING = 4;

    // binding point of the per-instance modelview matrices of instanced draws (glsl: instance_ssbo, mat4 per instance).
    // element 0 is identity, the matrix of every draw which isn't instanced
    const GLuint INSTANCE_SSBO_BINDING = 8;

    // number of coefficients of the spherical harmonics of order 2 (bands 0..2)
    const size_t SKY_SH_COEFFICIENTS = 9;

    // layout std140 and std430 alike: directional part of the sky ambient light (GLSL: sky_ubo). the coefficients of the real spherical
    // harmonics of the light a surface facing a world space direction gets, in units of light_data.ambient, without the
    // constant band (that one is light_data.ambient itself); rgb used, w is padding
    struct sky_data
    {
        std::array<glm::vec4, SKY_SH_COEFFICIENTS> ambient_sh;
    };

    // layout std140 and std430 alike: the light of the lamps the occupied cab reflects, which lights the cab again (GLSL:
    // cab_probe_ubo, written by cabprobe_sh.comp from the probe of the cab as cab_probe_result_ssbo): the coefficients of the real spherical harmonics of the light a surface facing a
    // direction of the space of the probe gets, bands 0..2, in units of light_data.ambient; rgb used, w is padding
    struct cab_probe_data
    {
        std::array<glm::vec4, SKY_SH_COEFFICIENTS> bounce_sh;
    };
    // binding points of the opengl renderer: the shading reads the buffer as a uniform block, bound with the colour passes;
    // cabprobe_sh.comp writes it as a storage buffer, bound right before its dispatch, so it shares that point with the other
    // compute passes
    const GLuint CAB_PROBE_UBO_BINDING = 7;
    const GLuint CAB_PROBE_SSBO_BINDING = 9;
    // the work groups of the passes working the drifts of the snow out (opengl46_snow), 8x8 cells
    const GLuint SNOW_GROUP_SIZE = 8;
    // the face of the level of the probe the spherical harmonics are taken from, at most, and the work group of cabprobe_sh.comp
    const size_t CAB_PROBE_SH_SIZE = 16;
    // the face of the level of the probe CAB_PROBE_MASK_TEX is a copy of, at most
    const size_t CAB_PROBE_MASK_SIZE = 32;
    const size_t CAB_PROBE_SH_GROUP_SIZE = 64;

    static_assert(sizeof(sky_data) == 144, "bad size of sky_data");

    // layout std430: luminance histogram of the image and the exposure worked out from it (GLSL: exposure_ssbo)
    const GLuint EXPOSURE_HISTOGRAM_BINS = 256;
    const GLuint EXPOSURE_HISTOGRAM_GROUP_SIZE = 16;

    struct exposure_data
    {
        std::array<uint32_t, EXPOSURE_HISTOGRAM_BINS> histogram;
        // luminance the exposure is adapted to, the time-smoothed average of the image
        float adapted_luminance;
        // multiplier the tonemapping applies to the image
        float exposure;
        // average luminance of the last image
        float average_luminance;
        // 0 until the first average was taken, the adaptation starts from it
        uint32_t valid;
    };

    static_assert(sizeof(exposure_data) == 4 * EXPOSURE_HISTOGRAM_BINS + 16, "bad size of exposure_data");
    static_assert(offsetof(exposure_data, adapted_luminance) == 4 * EXPOSURE_HISTOGRAM_BINS, "bad layout of exposure_data");

    // sizes of the look-up tables of the atmosphere (Hillaire 2020)
    const GLuint ATMOSPHERE_TRANSMITTANCE_WIDTH = 256;
    const GLuint ATMOSPHERE_TRANSMITTANCE_HEIGHT = 64;
    const GLuint ATMOSPHERE_MULTISCATTERING_SIZE = 32;
    const GLuint ATMOSPHERE_SKYVIEW_WIDTH = 192;
    const GLuint ATMOSPHERE_SKYVIEW_HEIGHT = 108;
    // work group of atmosphere_ambient.comp, which projects the sky on the spherical harmonics in one group
    const GLuint ATMOSPHERE_AMBIENT_GROUP_SIZE = 256;
    // binding points of the look-up tables in the compute passes (images and samplers)
    const GLuint ATMOSPHERE_TRANSMITTANCE_UNIT = 0;
    const GLuint ATMOSPHERE_MULTISCATTERING_UNIT = 1;
    const GLuint ATMOSPHERE_SKYVIEW_UNIT = 2;

    // layout std140: parameters of the atmosphere (GLSL: atmosphere_ubo). distances in kilometres, coefficients per kilometre
    struct atmosphere_ubs
    {
        // scattering and absorption per kilometre at four wavelengths: x 630, y 560, z 490, w 430 nm
        glm::vec4 rayleigh;
        glm::vec4 mie_scattering;
        glm::vec4 mie_extinction;
        glm::vec4 ozone;
        // x: rayleigh scale height, y: mie scale height, z: altitude of the middle of the ozone layer, w: its half width
        glm::vec4 heights;
        // x: albedo of the ground, y: asymmetry of the mie phase function, z: 1 with the spectral atmosphere, w unused
        glm::vec4 ground;
        // world space direction towards the sun (y up), w unused
        glm::vec4 sun_direction;
        float bottom_radius;
        float top_radius;
        // distance of the observer from the centre of the planet
        float observer_radius;
        // the sky-view table holds the radiance times this: kept near 1 from the day to the deep twilight, where the radiance
        // falls by eight orders of magnitude, out of the range of the 16 bit floats of the table
        float skyview_exposure;
        // xyz: world space direction towards the moon, w: average brightness of the sky it lights, as drawn (0 when it is down)
        glm::vec4 moon;
        // rgb: the night sky without the moon at the zenith, as drawn (airglow and starlight), w unused
        glm::vec4 night;
        // rows of the matrix from the light at the four wavelengths (a sun of irradiance 1 at each) to linear rgb
        glm::vec4 spectral_r;
        glm::vec4 spectral_g;
        glm::vec4 spectral_b;
    };

    static_assert(sizeof(atmosphere_ubs) == 208, "bad size of atmosphere_ubs");

    // layout std430: what atmosphere_ambient.comp works out for the cpu (GLSL: atmosphere_result_ssbo). radiance with
    // the sun of illuminance 1
    struct atmosphere_result
    {
        // radiance arriving at the observer from every direction, ground included, as real spherical harmonics (world, y up)
        std::array<glm::vec4, SKY_SH_COEFFICIENTS> radiance_sh;
        // transmittance of the atmosphere towards the sun at the observer
        glm::vec4 sun_transmittance;
        // average radiance of the sky just above the horizon
        glm::vec4 horizon;
        // average radiance of the upper hemisphere
        glm::vec4 average;
        // transmittance of the atmosphere straight up from the observer: the colour of the sun high in the sky
        glm::vec4 zenith_transmittance;
    };

    static_assert(sizeof(atmosphere_result) == 16 * (SKY_SH_COEFFICIENTS + 4), "bad size of atmosphere_result");

    // weather of the opengl 4.6 renderer (opengl46_weather, weather_common.glsl): fog, clouds, their shadows
    const GLuint WEATHER_UBO_BINDING = 5;
    // layers of clouds drawn, see weather_conditions::max_cloud_layers
    const size_t MAX_CLOUD_LAYERS = 4;
    // colours of the fog towards the horizon, by the angle from the azimuth of the sun (0-180 degrees)
    const size_t FOG_HORIZON_SAMPLES = 32;
    // work groups of the weather passes: 8x8 for the images, 8x8x1 for the fog volume
    const GLuint WEATHER_GROUP_SIZE = 8;
    // the slices of the fog volume are spaced exponentially in the view depth plus this many metres: fewer of them go to the first
    // metres in front of the camera, more to the distance, where thick slices draw the shafts of light in steps
    const float FOG_VOLUME_BIAS = 10.0f;

    // layout std140: one layer of clouds (GLSL: cloud_layer_s), see weather_common.glsl
    struct cloud_layer_ubs
    {
        glm::vec4 heights;
        glm::vec4 shape;
        glm::vec4 profile;
        glm::vec4 motion;
        glm::vec4 extra;
    };

    static_assert(sizeof(cloud_layer_ubs) == 80, "bad size of cloud_layer_ubs");

    // layout std140: the weather for the shading and the weather passes (GLSL: weather_ubo), see weather_common.glsl
    struct weather_ubs
    {
        glm::vec4 fog_haze;
        glm::vec4 fog_ground;
        glm::vec4 fog_noise;
        glm::vec4 fog_light;
        glm::vec4 fog_volume_params;
        glm::vec4 fog_volume_target;
        glm::vec4 weather_camera;
        glm::vec4 weather_sun_direction;
        glm::vec4 weather_sun_color;
        glm::vec4 weather_ambient;
        glm::vec4 cloud_shadow_params;
        glm::vec4 cloud_wind;
        // the snow cover (environment/snowcover.h, snow.glsl): x the depth over open flat ground, m, y the share of it the wind can
        // carry, z how wet it is, w how heavily the snow falls now, 0..1
        glm::vec4 snow_cover;
        // xy world x and z of the direction the wind which made the drifts blew to (unit), z how far the drifts are made, 0..1, w the
        // speed of that wind, m/s
        glm::vec4 snow_drift;
        // xy world x and z of the wind at the ground now, m/s, z how much snow it carries along the ground, 0..1, w how much snow is
        // stuck to the faces turned to the wind (the wind of the drifts), 0..1
        glm::vec4 snow_wind;
        // what lies on the heads of the rails and the surfaces in the open (environment/railsurface.h, the same state the adhesion of
        // the rails comes from): x the water, y the ice, z the leaves, 0..1, w the ice on the wires of the catenary, mm
        glm::vec4 surface_state;
        // the haze of the snow the vehicles throw up (gfx.snow.wake, gfx::SnowWakeField, SNOW_WAKE_TEX): xy world x and z of the
        // middle of its map from the camera of the pass, z the height the bases of its texels are from, from the camera, w 1 when the
        // map holds any
        glm::vec4 snow_wake_origin;
        // x 1 / the side of the map, m, y the texels across it, z the width of its edge the haze fades out over, as a share of the
        // side, w how much the haze billows (the noise of the fog taken into its density and its top), 0..1
        glm::vec4 snow_wake_params;
        // the vehicle the camera is in, whose air is clear of that haze (gfx::SnowWakeField::ClearBoxOf()): the world around the
        // camera of the fog volume to the box of the vehicle, -1 .. 1 inside. all zero when the camera is in none
        glm::mat4 snow_wake_clear;
        // x: 1 with the spectral atmosphere (gfx.atmosphere.spectral): the air between the camera and the land, the light of a thick fog.
        // y: 1 when the surface of the drifts of the snow is drawn (gfx::weather_state::snow_surface())
        // z: how much of the hollows of the bare fields is under water, 0..1 (environment/fieldpuddles.h)
        glm::vec4 sky_model;
        std::array<cloud_layer_ubs, MAX_CLOUD_LAYERS> cloud_layers;
        // filled on the gpu (fog_horizon.comp) while the atmosphere is used, by the cpu otherwise
        std::array<glm::vec4, FOG_HORIZON_SAMPLES> fog_horizon;
    };

    static_assert(offsetof(weather_ubs, snow_wake_clear) == 288, "bad layout of weather_ubs");
    static_assert(offsetof(weather_ubs, cloud_layers) == 368, "bad layout of weather_ubs");
    static_assert(offsetof(weather_ubs, fog_horizon) == 368 + 80 * MAX_CLOUD_LAYERS, "bad layout of weather_ubs");
    static_assert(sizeof(weather_ubs) == 368 + 80 * MAX_CLOUD_LAYERS + 16 * FOG_HORIZON_SAMPLES, "bad size of weather_ubs");

    // the weather buffer is written by fog_horizon.comp as a storage block bound here for the pass. the point is one of the
    // instance culling, which binds its buffers before every use
    const GLuint WEATHER_SCRATCH_SSBO_BINDING = 9;

    // culling of model instances in compute passes (instance_cull.comp, instance_cull_offsets.comp). binding points of
    // the shader storage blocks, apart from the ones bound for the shading so the passes don't disturb them
    const GLuint INSTANCE_RECORD_SSBO_BINDING = 9; // scene::basic_cell::instance_record of the queued buckets
    const GLuint INSTANCE_JOB_SSBO_BINDING = 10; // instance_cull_job, one per queued bucket (or track with sleepers)
    const GLuint INSTANCE_GROUP_SSBO_BINDING = 11; // instance_cull_group, one per model and skins
    const GLuint INSTANCE_LOD_SSBO_BINDING = 12; // sorted lod bounds (squared distances) of the groups
    const GLuint INSTANCE_COUNTER_SSBO_BINDING = 13; // header, then count[entries], cursor[entries] and first[entries]
    const GLuint INSTANCE_OUTPUT_SSBO_BINDING = 14; // modelview matrices of the instances which passed, by entry
    const GLuint INSTANCE_COMMAND_SSBO_BINDING = 15; // indirect draw commands of the entries (instance_cull_commands.comp)
    // the model blocks of the draws of a multi draw of the instances drawn from the gpu culling, one gl::model_ubs per draw
    // (std430, the same layout), read by gl_DrawID in programs built with MODEL_DRAWS. the point is the one of the jobs of the
    // instance culling, which binds its buffers before every use; the draws bind theirs before every multi draw
    const GLuint MODEL_DRAW_SSBO_BINDING = 10;
    const GLuint INSTANCE_CULL_GROUP_SIZE = 64;
    const GLuint INSTANCE_OFFSETS_GROUP_SIZE = 1024;
    const GLuint INSTANCE_COMMAND_GROUP_SIZE = 64;
    // uints of the header of the counter buffer: frame number, survivors of the tests but the occlusion one in total,
    // entries, instances left out as hidden behind the depth already drawn (occlusion test), instances drawn first in two
    // phases (seen in the previous frame), unused.
    // an entry is a lod band of a group: survivors of group g in band b are counted at entry entryfirst(g) + b
    const GLuint INSTANCE_COUNTER_HEADER = 8;
    // work group of the passes which make the depth pyramid of the occlusion test (hiz_build.comp), 8x8
    const GLuint HIZ_GROUP_SIZE = 8;

    // the cascades of the sun shadows fitted to the depth of the main view (opengl46_shadow_fit, shadow_fit_*.comp): work group
    // of its passes, 16x16 pixels, and the binding point of its buffer. the point is one of the instance culling, which binds
    // its buffers before every use; the fit binds its own before its passes
    const GLuint SHADOW_FIT_GROUP_SIZE = 16;
    const GLuint SHADOW_FIT_SSBO_BINDING = 9;

    // the particles of the gpu (opengl46_gpu_particles, particles_*.comp, particle_common.glsl): work group of their passes and the
    // binding points of their buffers. the points are ones of the instance culling, which binds its buffers before every use; the
    // particles bind their own before their passes. the draws read the particles as attributes of instances, not from storage
    const GLuint PARTICLE_GROUP_SIZE = 64;
    const GLuint PARTICLE_SSBO_BINDING = 9; // the smoke particles
    const GLuint PARTICLE_SOURCE_SSBO_BINDING = 10; // their sources, as the last update of the simulation left them
    const GLuint PARTICLE_OWNER_SSBO_BINDING = 11; // the source of every place of the particles
    const GLuint PARTICLE_OUTPUT_SSBO_BINDING = 12; // what the draw reads, a particle_draw per particle drawn
    const GLuint PARTICLE_COMMAND_SSBO_BINDING = 13; // the indirect draw command, whose instances the passes count

    // the instances of the timbers of the tracks (opengl46_timbers, timber_instances.comp): work group of the pass and the binding
    // points of its buffers, ones of the instance culling, which binds its buffers before every use; the pass binds its own
    const GLuint TIMBER_GROUP_SIZE = 64;
    const GLuint TIMBER_LOCAL_SSBO_BINDING = 9; // the transforms of the instances of the tracks, relative to the origins of the tracks
    const GLuint TIMBER_RANGE_SSBO_BINDING = 11; // the runs of them drawn, a timber_range each
    const GLuint TIMBER_OUTPUT_SSBO_BINDING = 12; // the instance buffer of the frame, their modelviews written there
    const GLuint TIMBER_ORIGIN_SSBO_BINDING = 13; // the modelviews of the origins of the cells of the runs

    // layout std430: GLSL timber_range. a run of instances: count of them from source in the transforms, to target in the output,
    // turned by the modelview of origin
    struct timber_range
    {
        uint32_t source;
        uint32_t count;
        uint32_t target;
        uint32_t origin;
    };

    // layout std430: GLSL smoke_particle_s
    struct particle_smoke
    {
        glm::vec4 position;
        glm::vec4 velocity;
        glm::vec4 state;
    };
    static_assert(sizeof(particle_smoke) == 48, "bad size of particle_smoke");

    // layout std430: GLSL smoke_source_s
    struct particle_smoke_source
    {
        glm::uvec4 pool;
        glm::vec4 location;
        glm::vec4 previous;
        glm::vec4 launch;
        glm::vec4 initial;
        glm::vec4 sizechange;
        glm::vec4 opacitychange;
        glm::vec4 motion;
        glm::vec4 settling;
        glm::vec4 color;
        glm::vec4 oldcolor;
        // xyz: the births are spread along this vector, half of it to either side of the emitter (the cloud of snow of a vehicle,
        // along it), w: 1 when the particles are launched across it, to either side, instead of all around
        glm::vec4 span;
        // the local axes of the body at the emitter (x to the west, y up, z to the north) in the world: the velocities of the
        // particles and the wind are in them. the axes of the world on the plane
        glm::vec4 axis_x;
        glm::vec4 axis_y;
        glm::vec4 axis_z;
    };
    static_assert(sizeof(particle_smoke_source) == 240, "bad size of particle_smoke_source");

    // layout std430: GLSL particle_draw_s, read by the draws as attributes of instances
    struct particle_draw
    {
        glm::vec4 place;
        glm::vec4 shape;
        glm::vec4 color;
    };
    static_assert(sizeof(particle_draw) == 48, "bad size of particle_draw");

    // the water on the windscreens (gfx::windscreen_water, water_*.comp, water.glsl, mat_rain_windscreen.frag): the glasses of the
    // cab of the train simulated at once (each a material of mat_rain_windscreen), the drops a glass holds, the cells of the grid
    // the drops are looked up by along each coordinate of the texture of the glass (uv) and the drops a cell lists, the texels of
    // the map of the wetted paths and of the map of the glass (its axes, the blades of the wipers) along each coordinate, the work
    // group of the passes
    const GLuint WATER_SLOTS = 4;
    const GLuint WATER_DROPS = 65536;
    const GLuint WATER_GRID = 128;
    const GLuint WATER_CELL_DROPS = 32;
    const GLuint WATER_TRAIL = 1024;
    const GLuint WATER_MAP = 256;
    // the snow of a glass laid together (water_snowlayer.comp): WATER_LAYER_TEXELS texels over the rectangle of its uv the glass
    // takes (across and down as the glass is wide and high, ~1 mm a texel), a band of every WATER_LAYER_BANDS-th row laid anew in
    // a step (and wherever a blade goes over it), read by mat_snow_windscreen.frag. one layer: the first glass of the snow of the
    // cab has it (a cab has one glass of the snow as a rule), the others lay their snow at every pixel as they're drawn
    const GLuint WATER_LAYER_TEXELS = 2 * 1024 * 1024;
    const GLuint WATER_LAYER_BANDS = 8;
    const GLuint WATER_GROUP_SIZE = 64;
    // the binding points of the opengl renderer: the storage of the water (read by the glasses, written by the passes), the block
    // of the step of the simulation (water_ubs) and the texture unit of the mask of the wipers the map is baked from. the storage
    // point is used by nothing else, bound with the colour passes
    const GLuint WATER_SSBO_BINDING = 5;
    // the same storage as vectors (water_vectors_ssbo), only for the passes of the simulation, which bind it right before their
    // dispatches: a point shared with the other compute passes. with the five blocks of common.glsl their programs have seven
    // storage blocks, opengl guarantees eight
    const GLuint WATER_VECTORS_SSBO_BINDING = 9;
    // the drops and the rivulets of the cells of the glasses with rain (mat_rain_windscreen, rain_cells.comp, rain_cells.glsl): worked
    // out once a frame for every cell, so a glass only reads them. RAIN_CELLS_COUNT uvec4, as rain_cells.glsl lays them out
    const GLuint RAIN_CELLS_SSBO_BINDING = 7;
    const size_t RAIN_DROP_CELLS = 512;
    const size_t RAIN_RIV_CELLS = 128;
    const size_t RAIN_RIV_LAYERS = 5;
    // the cells (the first pass of rain_cells.comp), then the reach of the drops into the quarters of each drop cell (the second)
    const size_t RAIN_MASK_BASE = RAIN_DROP_CELLS * RAIN_DROP_CELLS + RAIN_RIV_LAYERS * RAIN_RIV_CELLS * RAIN_RIV_CELLS;
    const size_t RAIN_CELLS_COUNT = RAIN_MASK_BASE + RAIN_DROP_CELLS * RAIN_DROP_CELLS;
    const size_t RAIN_CELLS_GROUP_SIZE = 64;
    const GLuint WATER_UBO_BINDING = 6;
    const size_t WATER_MASK_TEX = MAX_TEXTURES + HELPER_TEXTURES + 13;
    // the atlas and the normal map of the snow of a glass, for the laying of its snow (water_snowlayer.comp)
    const size_t WATER_SNOW_ATLAS_TEX = MAX_TEXTURES + HELPER_TEXTURES + 20;
    const size_t WATER_SNOW_NORMAL_TEX = MAX_TEXTURES + HELPER_TEXTURES + 21;
    // the parts of the storage of the water (std430, GLSL water_ssbo), offsets in bytes: the header of every glass (vec4), the
    // counts of every glass (uvec4), the drops (two vec4 each), the axes of the map (two vec4 a texel), the blades of the map (vec4
    // a texel), the state of the drops (uint), the drops they flow into (uint), what they gather (four int), what they keep
    // (vec4), then the cells of the grids (a count and the drops of each cell) and the wetted paths (uint)
    const size_t WATER_SLOT_DROPS = static_cast<size_t>(WATER_SLOTS) * WATER_DROPS;
    const size_t WATER_SLOT_TEXELS = static_cast<size_t>(WATER_SLOTS) * WATER_MAP * WATER_MAP;
    const size_t WATER_HEADER_OFFSET = 0;
    const size_t WATER_COUNTS_OFFSET = WATER_HEADER_OFFSET + 16 * WATER_SLOTS;
    const size_t WATER_DROPS_OFFSET = WATER_COUNTS_OFFSET + 16 * WATER_SLOTS;
    const size_t WATER_AXES_OFFSET = WATER_DROPS_OFFSET + 32 * WATER_SLOT_DROPS;
    const size_t WATER_BLADES_OFFSET = WATER_AXES_OFFSET + 32 * WATER_SLOT_TEXELS;
    const size_t WATER_STATE_OFFSET = WATER_BLADES_OFFSET + 16 * WATER_SLOT_TEXELS;
    const size_t WATER_TARGET_OFFSET = WATER_STATE_OFFSET + 4 * WATER_SLOT_DROPS;
    const size_t WATER_GATHER_OFFSET = WATER_TARGET_OFFSET + 4 * WATER_SLOT_DROPS;
    const size_t WATER_EXTRA_OFFSET = WATER_GATHER_OFFSET + 16 * WATER_SLOT_DROPS;
    const size_t WATER_CELLS_OFFSET = WATER_EXTRA_OFFSET + 16 * WATER_SLOT_DROPS;
    const size_t WATER_CELLS_SIZE = 4 * static_cast<size_t>(WATER_SLOTS) * WATER_GRID * WATER_GRID * (1 + WATER_CELL_DROPS);
    const size_t WATER_TRAIL_OFFSET = WATER_CELLS_OFFSET + WATER_CELLS_SIZE;
    // the snow on the glasses (water_snow.comp, mat_snow_windscreen.frag): two maps of every glass, WATER_MAP x WATER_MAP texels of
    // two uint each (four halves: the snow, mm; the water, mm; how packed the snow is, 0 .. 1; random 0 .. 1, the shape of its
    // flakes), a step reads one and writes the other (the header of the glass says which one is the latest)
    const size_t WATER_SNOW_OFFSET = WATER_TRAIL_OFFSET + 4 * static_cast<size_t>(WATER_SLOTS) * WATER_TRAIL * WATER_TRAIL;
    const size_t WATER_SNOW_SIZE = 8 * static_cast<size_t>(WATER_MAP) * WATER_MAP;
    // the snow of the glass of the snow laid together (water_snowlayer.comp): first eight uint of every glass (the rectangle of its
    // uv the layer takes, four floats; the texels of the layer across and down, 0 when the glass has no layer), then the layer,
    // WATER_LAYER_TEXELS texels of four uint each (the sprites of the snow coming within the texel, see water.glsl and
    // snow_sprites.glsl)
    const size_t WATER_LAYER_INFO_OFFSET = WATER_SNOW_OFFSET + 2 * WATER_SNOW_SIZE * WATER_SLOTS;
    const size_t WATER_LAYER_INFO_SIZE = 32;
    const size_t WATER_LAYER_OFFSET = WATER_LAYER_INFO_OFFSET + WATER_LAYER_INFO_SIZE * WATER_SLOTS;
    const size_t WATER_LAYER_SIZE = 16 * static_cast<size_t>(WATER_LAYER_TEXELS);
    const size_t WATER_STORAGE_SIZE = WATER_LAYER_OFFSET + WATER_LAYER_SIZE;
    // the same places as the shaders reach them (water.glsl): the storage bound whole as an array of vectors and as one of words,
    // both without a size, a part at the vector or the word it starts with. the parts aren't bound as ranges, so the alignment
    // the driver wants of the offsets of storage buffers doesn't matter
    const GLuint WATER_HEADER_VECTOR = static_cast<GLuint>(WATER_HEADER_OFFSET / 16);
    const GLuint WATER_DROPS_VECTOR = static_cast<GLuint>(WATER_DROPS_OFFSET / 16);
    const GLuint WATER_AXES_VECTOR = static_cast<GLuint>(WATER_AXES_OFFSET / 16);
    const GLuint WATER_BLADES_VECTOR = static_cast<GLuint>(WATER_BLADES_OFFSET / 16);
    const GLuint WATER_EXTRA_VECTOR = static_cast<GLuint>(WATER_EXTRA_OFFSET / 16);
    const GLuint WATER_COUNTS_WORD = static_cast<GLuint>(WATER_COUNTS_OFFSET / 4);
    const GLuint WATER_STATE_WORD = static_cast<GLuint>(WATER_STATE_OFFSET / 4);
    const GLuint WATER_TARGET_WORD = static_cast<GLuint>(WATER_TARGET_OFFSET / 4);
    const GLuint WATER_GATHER_WORD = static_cast<GLuint>(WATER_GATHER_OFFSET / 4);
    const GLuint WATER_CELLS_WORD = static_cast<GLuint>(WATER_CELLS_OFFSET / 4);
    const GLuint WATER_TRAIL_WORD = static_cast<GLuint>(WATER_TRAIL_OFFSET / 4);
    const GLuint WATER_SNOW_WORD = static_cast<GLuint>(WATER_SNOW_OFFSET / 4);
    const GLuint WATER_LAYER_INFO_WORD = static_cast<GLuint>(WATER_LAYER_INFO_OFFSET / 4);
    const GLuint WATER_LAYER_WORD = static_cast<GLuint>(WATER_LAYER_OFFSET / 4);
    static_assert(((WATER_COUNTS_OFFSET | WATER_DROPS_OFFSET | WATER_AXES_OFFSET | WATER_BLADES_OFFSET) % 16 == 0) &&
                  ((WATER_STATE_OFFSET | WATER_TARGET_OFFSET | WATER_GATHER_OFFSET | WATER_EXTRA_OFFSET) % 16 == 0) &&
                  ((WATER_CELLS_OFFSET | WATER_TRAIL_OFFSET | WATER_SNOW_OFFSET | WATER_LAYER_INFO_OFFSET | WATER_LAYER_OFFSET) % 16 == 0),
                  "a part of the storage of the water doesn't start at a whole vector");
    static_assert(WATER_STORAGE_SIZE / 4 <= 0xffffffffu, "the words of the storage of the water don't fit the indices of the shaders");
    // the parts of a glass in the storage: its drops and what the passes keep of them, its map (the axes the second part), its
    // cells and its paths, its header and its counts, its two maps of the snow, the layer of the snow (the one of the cab, laid
    // anew whichever glass it goes to), (offset, size) in bytes
    inline std::array<std::pair<size_t, size_t>, 14> water_slot_parts(size_t const Slot)
    {
        auto const drops{static_cast<size_t>(WATER_DROPS)};
        auto const texels{static_cast<size_t>(WATER_MAP) * WATER_MAP};
        auto const cells{4 * static_cast<size_t>(WATER_GRID) * WATER_GRID * (1 + WATER_CELL_DROPS)};
        auto const trail{4 * static_cast<size_t>(WATER_TRAIL) * WATER_TRAIL};
        return {{{WATER_DROPS_OFFSET + 32 * drops * Slot, 32 * drops},
                 {WATER_AXES_OFFSET + 32 * texels * Slot, 32 * texels},
                 {WATER_BLADES_OFFSET + 16 * texels * Slot, 16 * texels},
                 {WATER_STATE_OFFSET + 4 * drops * Slot, 4 * drops},
                 {WATER_TARGET_OFFSET + 4 * drops * Slot, 4 * drops},
                 {WATER_GATHER_OFFSET + 16 * drops * Slot, 16 * drops},
                 {WATER_EXTRA_OFFSET + 16 * drops * Slot, 16 * drops},
                 {WATER_CELLS_OFFSET + cells * Slot, cells},
                 {WATER_TRAIL_OFFSET + trail * Slot, trail},
                 {WATER_HEADER_OFFSET + 16 * Slot, 16},
                 {WATER_COUNTS_OFFSET + 16 * Slot, 16},
                 {WATER_SNOW_OFFSET + WATER_SNOW_SIZE * Slot, WATER_SNOW_SIZE},
                 {WATER_SNOW_OFFSET + WATER_SNOW_SIZE * (WATER_SLOTS + Slot), WATER_SNOW_SIZE},
                 {WATER_LAYER_OFFSET, WATER_LAYER_SIZE}}};
    }

    // layout std140: the step of the simulation of the water on the windscreens (GLSL water_ubo), every vector in the space of the
    // model of the cab
    struct water_ubs
    {
        // x: seconds of the step, y: seconds the simulation runs (the wetted paths are marked with it), z: how heavy the rain or
        // the snow is, 0 .. 1, w: 1 for snow
        glm::vec4 step;
        // xyz: up, w: the temperature of the air, degrees Celsius
        glm::vec4 up;
        // xyz: the air against the cab (the share of the wind the rain drifts with, less the velocity of the vehicle), m/s; w: how
        // fast the rain or the snow falls, m/s
        glm::vec4 air;
        // the blades of the wipers (the channels of their mask) now and at the step before: 0 at rest .. 1 at the far end of
        // their sweep, below 0 where there's none
        glm::vec4 blades;
        glm::vec4 blades_before;
        // the drops of the rain: x the smallest diameter which lands as a drop of its own, mm (the smaller ones are the mist of the
        // glass), y: 1 / the mean of the diameters above it, 1 / mm (they go as Marshall-Palmer), zw: unused
        glm::vec4 rain;
        // x: random seed of the step, y: the most landings tried on a glass in the step, z: the glass the passes for a single glass
        // work on (the baking of the mask of the wipers, the laying of the snow), w: the step (the band of rows the laying of the
        // snow lays anew)
        glm::uvec4 counts;
        // every glass: x the landings tried in the step, y 1 / the most metres squared of the glass a unit of its uv holds (the
        // landings tried at the densest place are all taken), z 1 when it's simulated, w the size of its drops (the param
        // rain_scale of its material)
        std::array<glm::vec4, WATER_SLOTS> slots;
        // the snow (water_snow.comp): x the flakes coming to a square metre of the ground in a second, y how much warmer than the
        // air the glass is (the cab heats it), degrees, z the speed of the vehicle, m/s, w the map of the snow the step reads (0, 1)
        glm::vec4 snow;
        // every glass: 1 when its snow is simulated
        glm::vec4 snow_slots;
    };
    static_assert(WATER_SLOTS == 4, "snow_slots holds a glass in a component");
    static_assert(sizeof(water_ubs) == 144 + 16 * WATER_SLOTS, "bad size of water_ubs");

    // layout std430: a bucket of a scene cell queued in the pass (GLSL: instance_cull_job)
    struct instance_cull_job
    {
        packed_vec3 origin; // origin of the records of the bucket, relative to the camera of the pass
        uint32_t first; // first record of the bucket in the record buffer
        packed_vec3 distanceorigin; // the same origin, relative to the camera the distance is measured from
        uint32_t count; // records of the bucket
        uint32_t group;
        uint32_t candidatestart; // records of the jobs before this one
        uint32_t flags; // instance_cull_job_flags
        uint32_t pad;
    };

    enum class instance_cull_job_flags : uint32_t
    {
        // the sleepers of a track (opengl46_renderer::Render_Sleepers()): the lod goes by the plain distance from the camera of
        // the pass, without the range and size tests of the model instances (the range of the whole track is tested on the cpu)
        INSTANCE_JOB_SLEEPERS = 1u
    };

    static_assert(sizeof(instance_cull_job) == 48, "bad size of instance_cull_job");

    // layout std430: instances of one model with one set of skins, the unit drawn together (GLSL: instance_cull_group)
    struct instance_cull_group
    {
        uint32_t lodfirst; // first bound in the lod buffer
        uint32_t lodcount; // bounds; the group has lodcount + 1 bands
        uint32_t entryfirst; // first entry of the counters
        // 1: a tree in the crossfade of its levels (treegenx.lodfade): lodcount + 1 more entries follow the bands, those of the
        // instances drawn again by the level starting at the bound they're fading to (trees::lod_fade(), instance_cull.comp)
        uint32_t lodfade;
    };

    static_assert(sizeof(instance_cull_group) == 16, "bad size of instance_cull_group");

    // layout std430: an indirect draw of the submodel of a group in one of its lod bands. the first five fields are the
    // command of glDrawElementsIndirect (count, instance count, first index, base vertex, base instance), or with indexed 0
    // the one of glDrawArraysIndirect (count, instance count, first vertex, base instance). the cpu fills in what it knows
    // of the geometry, instance_cull_commands.comp the instances, from the counts of the entry. the command buffer holds the
    // commands of a pass three times over (instances drawn first, all, drawn second), see opengl46_instance_cull
    struct instance_draw_command
    {
        uint32_t count;
        uint32_t instancecount;
        uint32_t first;
        uint32_t basevertex; // the base instance of an array draw
        uint32_t baseinstance;
        uint32_t entry;
        uint32_t indexed;
        uint32_t pad;
    };

    static_assert(sizeof(instance_draw_command) == 32, "bad size of instance_draw_command");

    // layout std430: what the passes of the cascades fitted to the depth of the view leave for the cpu (GLSL: shadow_fit_ssbo).
    // the cpu writes it before the passes: the number of the measurement, no pixels, the nearest distance infinite, the bounds
    // empty. the passes take the extremes with atomic operations on the bits: positive floats order as uints, and the bounds,
    // which can be negative, are stored in an order preserving form (shadow_fit_order() in shadow_fit_bounds.comp)
    struct shadow_fit_data
    {
        uint32_t measurement; // number given by the cpu, to find the camera and the light it was made with
        uint32_t samples; // pixels of the view which aren't the sky
        float depthmin; // nearest and farthest distance of those from the camera, metres
        float depthmax;
        std::array<float, 4> splits; // distances the cascades go from and to (MAX_CASCADES + 1 of them), from the two above
        std::array<uint32_t, 4> counts; // pixels taken into the bounds of each cascade (MAX_CASCADES of them)
        // per cascade the lowest x, y, z, unused, then the highest x, y, z, unused, of the pixels it takes, in metres in the
        // space of the light (its rotation only), relative to the camera
        std::array<uint32_t, MAX_CASCADES * 8> bounds;
    };

    static_assert(MAX_CASCADES + 1 <= 4, "shadow_fit_data holds the splits of at most 3 cascades");
    static_assert(offsetof(shadow_fit_data, splits) == 16, "bad layout of shadow_fit_data");
    static_assert(offsetof(shadow_fit_data, counts) == 32, "bad layout of shadow_fit_data");
    static_assert(offsetof(shadow_fit_data, bounds) == 48, "bad layout of shadow_fit_data");
    static_assert(sizeof(shadow_fit_data) == 48 + 32 * MAX_CASCADES, "bad size of shadow_fit_data");

    // the storage buffer binding points the renderer may use: GL_MAX_SHADER_STORAGE_BUFFER_BINDINGS of the drivers of integrated
    // Intel graphics, which is 16. a shader with a point past it doesn't compile there, and the material falls back to pink. what
    // the shading reads uniformly and is small goes into a uniform block instead (sky_ubo, cab_probe_ubo); a point a compute pass
    // binds right before its dispatch is shared by such passes
    const GLuint MAX_SSBO_BINDINGS = 16;
    static_assert(std::max({LIGHT_SSBO_BINDING, CLUSTER_AABB_SSBO_BINDING, CLUSTER_RANGE_SSBO_BINDING, CLUSTER_INDEX_SSBO_BINDING,
                            CLUSTER_COUNTER_SSBO_BINDING, EXPOSURE_SSBO_BINDING, ATMOSPHERE_RESULT_SSBO_BINDING, INSTANCE_SSBO_BINDING,
                            CAB_PROBE_SSBO_BINDING, WEATHER_SCRATCH_SSBO_BINDING, INSTANCE_RECORD_SSBO_BINDING, INSTANCE_JOB_SSBO_BINDING,
                            INSTANCE_GROUP_SSBO_BINDING, INSTANCE_LOD_SSBO_BINDING, INSTANCE_COUNTER_SSBO_BINDING, INSTANCE_OUTPUT_SSBO_BINDING,
                            INSTANCE_COMMAND_SSBO_BINDING, MODEL_DRAW_SSBO_BINDING, SHADOW_FIT_SSBO_BINDING, PARTICLE_SSBO_BINDING,
                            PARTICLE_SOURCE_SSBO_BINDING, PARTICLE_OWNER_SSBO_BINDING, PARTICLE_OUTPUT_SSBO_BINDING, PARTICLE_COMMAND_SSBO_BINDING,
                            TIMBER_LOCAL_SSBO_BINDING, TIMBER_RANGE_SSBO_BINDING, TIMBER_OUTPUT_SSBO_BINDING, TIMBER_ORIGIN_SSBO_BINDING,
                            WATER_SSBO_BINDING, WATER_VECTORS_SSBO_BINDING, RAIN_CELLS_SSBO_BINDING}) < MAX_SSBO_BINDINGS,
                  "a storage buffer binding point past what integrated Intel graphics offer");

#pragma pack(pop)
}
