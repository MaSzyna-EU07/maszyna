#include "stdafx.h"
#include "glsl_common.h"
#include "utilities/globalgraphics.h"
#include "rendering/common/shadersource.h"
#include <format>
#include <iterator>

namespace
{
std::string &constants()
{
    static std::string lines;
    return lines;
}
} // namespace

std::string const &gl::glsl_common()
{
    return constants();
}

void gl::glsl_common_setup()
{
    // the values shaders/ogl46/common.glsl takes instead of its own (MASZYNA_CONSTANTS). the settings of the game aren't here,
    // they are specialization constants of the binaries (glsl_settings_defines(), glsl_settings_values())
    constants() = "#define MASZYNA_CONSTANTS 1\n";
    auto const out { std::back_inserter(constants()) };
    std::format_to(out, "#define MAX_LIGHTS {}U\n", MAX_LIGHTS);
    std::format_to(out, "#define MAX_CASCADES {}U\n", MAX_CASCADES);
    std::format_to(out, "#define MAX_PARAMS {}U\n", MAX_PARAMS);
    std::format_to(out, "#define SHADOW_TEX {}\n", SHADOW_TEX);
    std::format_to(out, "#define ENV_TEX {}\n", ENV_TEX);
    std::format_to(out, "#define HEADLIGHT_TEX {}\n", HEADLIGHT_TEX);
    std::format_to(out, "#define ENV_GGX_TEX {}\n", ENV_GGX_TEX);
    std::format_to(out, "#define SCENE_UBO_BINDING {}\n", SCENE_UBO_BINDING);
    std::format_to(out, "#define MODEL_UBO_BINDING {}\n", MODEL_UBO_BINDING);
    std::format_to(out, "#define INSTANCE_SSBO_BINDING {}\n", INSTANCE_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_RECORD_SSBO_BINDING {}\n", INSTANCE_RECORD_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_JOB_SSBO_BINDING {}\n", INSTANCE_JOB_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_GROUP_SSBO_BINDING {}\n", INSTANCE_GROUP_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_LOD_SSBO_BINDING {}\n", INSTANCE_LOD_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_COUNTER_SSBO_BINDING {}\n", INSTANCE_COUNTER_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_OUTPUT_SSBO_BINDING {}\n", INSTANCE_OUTPUT_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_COMMAND_SSBO_BINDING {}\n", INSTANCE_COMMAND_SSBO_BINDING);
    std::format_to(out, "#define MODEL_DRAW_SSBO_BINDING {}\n", MODEL_DRAW_SSBO_BINDING);
    std::format_to(out, "#define INSTANCE_CULL_GROUP_SIZE {}\n", INSTANCE_CULL_GROUP_SIZE);
    std::format_to(out, "#define INSTANCE_OFFSETS_GROUP_SIZE {}\n", INSTANCE_OFFSETS_GROUP_SIZE);
    std::format_to(out, "#define INSTANCE_COMMAND_GROUP_SIZE {}\n", INSTANCE_COMMAND_GROUP_SIZE);
    std::format_to(out, "#define HIZ_GROUP_SIZE {}\n", HIZ_GROUP_SIZE);
    std::format_to(out, "#define SHADOW_FIT_GROUP_SIZE {}\n", SHADOW_FIT_GROUP_SIZE);
    std::format_to(out, "#define SHADOW_FIT_SSBO_BINDING {}\n", SHADOW_FIT_SSBO_BINDING);
    std::format_to(out, "#define TIMBER_GROUP_SIZE {}\n", TIMBER_GROUP_SIZE);
    std::format_to(out, "#define TIMBER_LOCAL_SSBO_BINDING {}\n", TIMBER_LOCAL_SSBO_BINDING);
    std::format_to(out, "#define TIMBER_RANGE_SSBO_BINDING {}\n", TIMBER_RANGE_SSBO_BINDING);
    std::format_to(out, "#define TIMBER_OUTPUT_SSBO_BINDING {}\n", TIMBER_OUTPUT_SSBO_BINDING);
    std::format_to(out, "#define TIMBER_ORIGIN_SSBO_BINDING {}\n", TIMBER_ORIGIN_SSBO_BINDING);
    std::format_to(out, "#define PARTICLE_GROUP_SIZE {}\n", PARTICLE_GROUP_SIZE);
    std::format_to(out, "#define PARTICLE_SSBO_BINDING {}\n", PARTICLE_SSBO_BINDING);
    std::format_to(out, "#define PARTICLE_SOURCE_SSBO_BINDING {}\n", PARTICLE_SOURCE_SSBO_BINDING);
    std::format_to(out, "#define PARTICLE_OWNER_SSBO_BINDING {}\n", PARTICLE_OWNER_SSBO_BINDING);
    std::format_to(out, "#define PARTICLE_OUTPUT_SSBO_BINDING {}\n", PARTICLE_OUTPUT_SSBO_BINDING);
    std::format_to(out, "#define PARTICLE_COMMAND_SSBO_BINDING {}\n", PARTICLE_COMMAND_SSBO_BINDING);
    std::format_to(out, "#define WATER_SLOTS {}\n", WATER_SLOTS);
    std::format_to(out, "#define WATER_DROPS {}\n", WATER_DROPS);
    std::format_to(out, "#define WATER_GRID {}\n", WATER_GRID);
    std::format_to(out, "#define WATER_CELL_DROPS {}\n", WATER_CELL_DROPS);
    std::format_to(out, "#define WATER_TRAIL {}\n", WATER_TRAIL);
    std::format_to(out, "#define WATER_MAP {}\n", WATER_MAP);
    std::format_to(out, "#define WATER_GROUP_SIZE {}\n", WATER_GROUP_SIZE);
    std::format_to(out, "#define WATER_SSBO_BINDING {}\n", WATER_SSBO_BINDING);
    std::format_to(out, "#define WATER_VECTORS_SSBO_BINDING {}\n", WATER_VECTORS_SSBO_BINDING);
    std::format_to(out, "#define RAIN_CELLS_SSBO_BINDING {}\n", RAIN_CELLS_SSBO_BINDING);
    std::format_to(out, "#define WATER_UBO_BINDING {}\n", WATER_UBO_BINDING);
    std::format_to(out, "#define WATER_MASK_TEX {}\n", WATER_MASK_TEX);
    std::format_to(out, "#define WATER_LAYER_TEXELS {}\n", WATER_LAYER_TEXELS);
    std::format_to(out, "#define WATER_LAYER_BANDS {}\n", WATER_LAYER_BANDS);
    std::format_to(out, "#define WATER_HEADER_VECTOR {}U\n", WATER_HEADER_VECTOR);
    std::format_to(out, "#define WATER_DROPS_VECTOR {}U\n", WATER_DROPS_VECTOR);
    std::format_to(out, "#define WATER_AXES_VECTOR {}U\n", WATER_AXES_VECTOR);
    std::format_to(out, "#define WATER_BLADES_VECTOR {}U\n", WATER_BLADES_VECTOR);
    std::format_to(out, "#define WATER_EXTRA_VECTOR {}U\n", WATER_EXTRA_VECTOR);
    std::format_to(out, "#define WATER_COUNTS_WORD {}U\n", WATER_COUNTS_WORD);
    std::format_to(out, "#define WATER_STATE_WORD {}U\n", WATER_STATE_WORD);
    std::format_to(out, "#define WATER_TARGET_WORD {}U\n", WATER_TARGET_WORD);
    std::format_to(out, "#define WATER_GATHER_WORD {}U\n", WATER_GATHER_WORD);
    std::format_to(out, "#define WATER_CELLS_WORD {}U\n", WATER_CELLS_WORD);
    std::format_to(out, "#define WATER_TRAIL_WORD {}U\n", WATER_TRAIL_WORD);
    std::format_to(out, "#define WATER_SNOW_WORD {}U\n", WATER_SNOW_WORD);
    std::format_to(out, "#define WATER_LAYER_INFO_WORD {}U\n", WATER_LAYER_INFO_WORD);
    std::format_to(out, "#define WATER_LAYER_WORD {}U\n", WATER_LAYER_WORD);
    std::format_to(out, "#define WATER_SNOW_ATLAS_TEX {}\n", WATER_SNOW_ATLAS_TEX);
    std::format_to(out, "#define WATER_SNOW_NORMAL_TEX {}\n", WATER_SNOW_NORMAL_TEX);
    std::format_to(out, "#define INSTANCE_COUNTER_HEADER {}\n", INSTANCE_COUNTER_HEADER);
    std::format_to(out, "#define INSTANCE_JOB_SLEEPERS {}U\n", static_cast<GLuint>(instance_cull_job_flags::INSTANCE_JOB_SLEEPERS));
    std::format_to(out, "#define LIGHT_SSBO_BINDING {}\n", LIGHT_SSBO_BINDING);
    std::format_to(out, "#define LIGHT_HEADER_UBO_BINDING {}\n", LIGHT_HEADER_UBO_BINDING);
    std::format_to(out, "#define CLUSTER_GRID_X {}\n", CLUSTER_GRID_X);
    std::format_to(out, "#define CLUSTER_GRID_Y {}\n", CLUSTER_GRID_Y);
    std::format_to(out, "#define CLUSTER_GRID_Z {}\n", CLUSTER_GRID_Z);
    std::format_to(out, "#define CLUSTER_COUNT {}\n", CLUSTER_COUNT);
    std::format_to(out, "#define MAX_LIGHTS_PER_CLUSTER {}\n", MAX_LIGHTS_PER_CLUSTER);
    std::format_to(out, "#define CLUSTER_BUILD_GROUP_SIZE {}\n", CLUSTER_BUILD_GROUP_SIZE);
    std::format_to(out, "#define CLUSTER_CULL_GROUP_SIZE {}\n", CLUSTER_CULL_GROUP_SIZE);
    std::format_to(out, "#define CLUSTER_UBO_BINDING {}\n", CLUSTER_UBO_BINDING);
    std::format_to(out, "#define CLUSTER_AABB_SSBO_BINDING {}\n", CLUSTER_AABB_SSBO_BINDING);
    std::format_to(out, "#define CLUSTER_RANGE_SSBO_BINDING {}\n", CLUSTER_RANGE_SSBO_BINDING);
    std::format_to(out, "#define CLUSTER_INDEX_SSBO_BINDING {}\n", CLUSTER_INDEX_SSBO_BINDING);
    std::format_to(out, "#define CLUSTER_COUNTER_SSBO_BINDING {}\n", CLUSTER_COUNTER_SSBO_BINDING);
    std::format_to(out, "#define ENVMAP_GGX_LEVELS {}\n", ENVMAP_GGX_LEVELS);
    std::format_to(out, "#define ENVMAP_GGX_ROUGHNESS_MIN {:f}\n", ENVMAP_GGX_ROUGHNESS_MIN);
    std::format_to(out, "#define ENVMAP_GGX_GROUP_SIZE {}\n", ENVMAP_GGX_GROUP_SIZE);
    std::format_to(out, "#define SKY_UBO_BINDING {}\n", SKY_UBO_BINDING);
    std::format_to(out, "#define EXPOSURE_SSBO_BINDING {}\n", EXPOSURE_SSBO_BINDING);
    std::format_to(out, "#define EXPOSURE_HISTOGRAM_BINS {}\n", EXPOSURE_HISTOGRAM_BINS);
    std::format_to(out, "#define EXPOSURE_HISTOGRAM_GROUP_SIZE {}\n", EXPOSURE_HISTOGRAM_GROUP_SIZE);
    std::format_to(out, "#define ATMOSPHERE_UBO_BINDING {}\n", ATMOSPHERE_UBO_BINDING);
    std::format_to(out, "#define ATMOSPHERE_RESULT_SSBO_BINDING {}\n", ATMOSPHERE_RESULT_SSBO_BINDING);
    std::format_to(out, "#define ATMOSPHERE_TRANSMITTANCE_WIDTH {}\n", ATMOSPHERE_TRANSMITTANCE_WIDTH);
    std::format_to(out, "#define ATMOSPHERE_TRANSMITTANCE_HEIGHT {}\n", ATMOSPHERE_TRANSMITTANCE_HEIGHT);
    std::format_to(out, "#define ATMOSPHERE_MULTISCATTERING_SIZE {}\n", ATMOSPHERE_MULTISCATTERING_SIZE);
    std::format_to(out, "#define ATMOSPHERE_SKYVIEW_WIDTH {}\n", ATMOSPHERE_SKYVIEW_WIDTH);
    std::format_to(out, "#define ATMOSPHERE_SKYVIEW_HEIGHT {}\n", ATMOSPHERE_SKYVIEW_HEIGHT);
    std::format_to(out, "#define ATMOSPHERE_AMBIENT_GROUP_SIZE {}\n", ATMOSPHERE_AMBIENT_GROUP_SIZE);
    std::format_to(out, "#define ATMOSPHERE_TRANSMITTANCE_UNIT {}\n", ATMOSPHERE_TRANSMITTANCE_UNIT);
    std::format_to(out, "#define ATMOSPHERE_MULTISCATTERING_UNIT {}\n", ATMOSPHERE_MULTISCATTERING_UNIT);
    std::format_to(out, "#define ATMOSPHERE_SKYVIEW_UNIT {}\n", ATMOSPHERE_SKYVIEW_UNIT);
    std::format_to(out, "#define SKY_VIEW_TEX {}\n", SKY_VIEW_TEX);
    std::format_to(out, "#define LOCAL_SHADOW_TEX {}\n", LOCAL_SHADOW_TEX);
    std::format_to(out, "#define LOCAL_SHADOW_LAMPS_TEX {}\n", LOCAL_SHADOW_LAMPS_TEX);
    std::format_to(out, "#define HEADLIGHT_SHADOW_TEX {}\n", HEADLIGHT_SHADOW_TEX);
    std::format_to(out, "#define MAX_HEADLIGHT_SHADOWS {}U\n", MAX_HEADLIGHT_SHADOWS);
    std::format_to(out, "#define MAX_CAB_PROBE_LAMPS {}U\n", MAX_CAB_PROBE_LAMPS);
    std::format_to(out, "#define WIPER_PASS_BUCKETS {}\n", WIPER_PASS_BUCKETS);
    std::format_to(out, "#define FOG_VOLUME_TEX {}\n", FOG_VOLUME_TEX);
    std::format_to(out, "#define CLOUD_SHADOW_TEX {}\n", CLOUD_SHADOW_TEX);
    std::format_to(out, "#define CLOUD_TEX {}\n", CLOUD_TEX);
    std::format_to(out, "#define CLOUD_SHAPE_TEX {}\n", CLOUD_SHAPE_TEX);
    std::format_to(out, "#define CLOUD_DETAIL_TEX {}\n", CLOUD_DETAIL_TEX);
    std::format_to(out, "#define CLOUD_COVERAGE_TEX {}\n", CLOUD_COVERAGE_TEX);
    std::format_to(out, "#define CLOUD_HISTORY_TEX {}\n", CLOUD_HISTORY_TEX);
    std::format_to(out, "#define SCENE_DEPTH_TEX {}\n", SCENE_DEPTH_TEX);
    std::format_to(out, "#define SSR_HISTORY_TEX {}\n", SSR_HISTORY_TEX);
    std::format_to(out, "#define SCENE_AO_TEX {}\n", SCENE_AO_TEX);
    std::format_to(out, "#define CAB_PROBE_TEX {}\n", CAB_PROBE_TEX);
    std::format_to(out, "#define CAB_PROBE_ALBEDO_TEX {}\n", CAB_PROBE_ALBEDO_TEX);
    std::format_to(out, "#define CAB_PROBE_MASK_TEX {}\n", CAB_PROBE_MASK_TEX);
    std::format_to(out, "#define SKY_OCCLUSION_HEIGHT_TEX {}\n", SKY_OCCLUSION_HEIGHT_TEX);
    std::format_to(out, "#define SKY_OCCLUSION_TEX {}\n", SKY_OCCLUSION_TEX);
    std::format_to(out, "#define SNOW_WAKE_TEX {}\n", SNOW_WAKE_TEX);
    std::format_to(out, "#define SNOW_CELLS_TEX {}\n", SNOW_CELLS_TEX);
    std::format_to(out, "#define CAB_PROBE_UBO_BINDING {}\n", CAB_PROBE_UBO_BINDING);
    std::format_to(out, "#define CAB_PROBE_SSBO_BINDING {}\n", CAB_PROBE_SSBO_BINDING);
    std::format_to(out, "#define SNOW_GROUP_SIZE {}\n", SNOW_GROUP_SIZE);
    std::format_to(out, "#define CAB_PROBE_SH_SIZE {}\n", CAB_PROBE_SH_SIZE);
    std::format_to(out, "#define CAB_PROBE_SH_GROUP_SIZE {}\n", CAB_PROBE_SH_GROUP_SIZE);
    std::format_to(out, "#define WEATHER_UBO_BINDING {}\n", WEATHER_UBO_BINDING);
    std::format_to(out, "#define WEATHER_SCRATCH_SSBO_BINDING {}\n", WEATHER_SCRATCH_SSBO_BINDING);
    std::format_to(out, "#define MAX_CLOUD_LAYERS {}\n", MAX_CLOUD_LAYERS);
    std::format_to(out, "#define FOG_HORIZON_SAMPLES {}\n", FOG_HORIZON_SAMPLES);
    std::format_to(out, "#define WEATHER_GROUP_SIZE {}\n", WEATHER_GROUP_SIZE);
    std::format_to(out, "#define FOG_VOLUME_BIAS {:f}\n", FOG_VOLUME_BIAS);
}

std::string gl::glsl_settings_defines()
{
    auto const value = [](bool const Value) { return std::string(Value ? "true" : "false"); };
    return
        "#define SHADOWMAP_ENABLED_VALUE " + value(Global.gfx_shadowmap_enabled) + "\n"
        "#define ENVMAP_ENABLED_VALUE " + value(Global.gfx_envmap_enabled) + "\n"
        "#define MOTIONBLUR_ENABLED_VALUE " + value(Global.gfx_motion_vectors()) + "\n"
        "#define POSTFX_ENABLED_VALUE " + value(!Global.gfx_skippipeline) + "\n"
        "#define EXTRAEFFECTS_ENABLED_VALUE " + value(Global.gfx_extraeffects) + "\n"
        "#define OUTPUT_GAMMA_VALUE " + value(Global.gfx_shadergamma) + "\n"
        "#define SIMPLE_SHADING_VALUE " + value(Global.gfxSimpleShading) + "\n";
}

std::array<GLuint, 7> gl::glsl_settings_values()
{
    // in the order of gl::shader_setting
    return {
        static_cast<GLuint>(Global.gfx_shadowmap_enabled),
        static_cast<GLuint>(Global.gfx_envmap_enabled),
        static_cast<GLuint>(Global.gfx_motion_vectors()),
        static_cast<GLuint>(!Global.gfx_skippipeline),
        static_cast<GLuint>(Global.gfx_extraeffects),
        static_cast<GLuint>(Global.gfx_shadergamma),
        static_cast<GLuint>(Global.gfxSimpleShading) };
}

bool gl::glsl_common_matches(std::string const &Basedir, std::vector<std::string> &Differences)
{
    return gfx::shader_constants_match(gfx::shader_api::opengl46, "common.glsl", glsl_common(), Basedir, Differences);
}
