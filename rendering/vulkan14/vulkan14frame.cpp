/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the scene of the vulkan renderer, part two (the stages D3-D7 of the plan): the frame and its passes, in the order of
// opengl46_renderer::Render_pass(): the cascades of the sun shadows, the faces of the environment map, the light clusters, the
// colour of the scene (the sky, the opaque scene with the cab, the translucent parts, the particles, the precipitation, the cab),
// the post-processing (the motion blur, the tonemapping, the chromatic aberration), the output to the windows with the user
// interface; the picking, the position of the cursor of the editor, the screenshots, the previews of the models

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "world/worldgeometry.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/screenshot.h"
#include "rendering/editoroverlay.h"
#include "rendering/common/wiperrubber.h"
#include "rendering/common/castersides.h"
#include "rendering/common/cursordepths.h"
#include "rendering/common/exposure.h"
#include "rendering/common/particlecap.h"
#include "rendering/common/vrview.h"
#include "application/application.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationtime.h"
#include "vehicle/Train.h"
#include "vehicle/DynObj.h"
#include "model/Model3d.h"
#include "model/AnimModel.h"
#include "world/catenary_dust.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <cmath>
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "world/trees/treeexport.h"
#include "utilities/utilities.h"
#include "rendering/common/fieldinsects.h"
#include <format>
#include <span>
#include <string_view>
#include <utility>
#include "utilities/color.h"
#include "rendering/common/skincache.h"
#include "rendering/common/snowwakeview.h"

#include <chrono>

namespace
{

// the size of the (square) images of the picking passes
int constexpr pick_buffer_size{1024};

// the projections of the opengl renderer (opengl46_renderer::perspective_projection() and the others): reverse z with the
// range 1..0, an infinite far plane for the perspective ones
glm::mat4 perspective_projection(viewport_proj_config const &c, float n, float f, glm::mat4 &frustum)
{
	glm::vec3 vr;
	glm::vec3 vu;
	glm::vec3 vn;
	vr = glm::normalize(c.pb - c.pa);
	vu = glm::normalize(c.pc - c.pa);
	vn = glm::normalize(glm::cross(vr, vu));

	glm::mat4 M;
	M[0] = glm::vec4(vr, 0.0f);
	M[1] = glm::vec4(vu, 0.0f);
	M[2] = glm::vec4(vn, 0.0f);
	M = glm::transpose(M);

	glm::vec3 va;
	glm::vec3 vb;
	glm::vec3 vc;
	va = c.pa - c.pe;
	vb = c.pb - c.pe;
	vc = c.pc - c.pe;

	float l;
	float r;
	float b;
	float t;
	float d;
	d = -glm::dot(va, vn);

	l = glm::dot(vr, va) * n / d;
	r = glm::dot(vr, vb) * n / d;
	b = glm::dot(vu, va) * n / d;
	t = glm::dot(vu, vc) * n / d;

	frustum = glm::frustum(l, r, b, t, n, f);
	glm::mat4 R = frustum;
	frustum = glm::translate(frustum * M, -c.pe);

	R[2][2] = -1.0f;
	R[3][2] = -2.0f * n;
	R = glm::mat4(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f) * R;

	return glm::translate(R * M, -c.pe);
}

glm::mat4 perspective_projection_raw(float fovy, float aspect, float znear, float)
{
	const float f = 1.0f / std::tan(fovy / 2.0f);
	return glm::mat4(f / aspect, 0.0f, 0.0f, 0.0f, 0.0f, f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, znear, 0.0f);
}

glm::mat4 ortho_projection(float l, float r, float b, float t, float znear, float zfar)
{
	glm::mat4 proj = glm::ortho(l, r, b, t, znear, zfar);
	return glm::mat4(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f) * proj;
}

glm::mat4 ortho_frustumtest_projection(float l, float r, float b, float t, float znear, float zfar)
{
	return glm::ortho(l, r, b, t, znear, zfar);
}

// transform 1..-1 NDC xy coordinates to 1..0 (the z is 1..0 already)
glm::mat4 const coordmove{0.5, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.5, 0.0, 1.0};

// the vertices of a particle of the smoke (opengl46_particles)
using vk14::particle_vertex;

std::vector<std::pair<glm::vec3, glm::vec2>> const billboard_vertices{
    {{-0.5f, -0.5f, 0.f}, {0.f, 0.f}}, {{0.5f, -0.5f, 0.f}, {1.f, 0.f}}, {{0.5f, 0.5f, 0.f}, {1.f, 1.f}}, {{-0.5f, -0.5f, 0.f}, {0.f, 0.f}}, {{0.5f, 0.5f, 0.f}, {1.f, 1.f}}, {{-0.5f, 0.5f, 0.f}, {0.f, 1.f}},
};

// the cone of the precipitation around the camera (opengl46_precipitation::create())
struct precipitation_mesh
{
	std::vector<glm::vec3> vertices;
	std::vector<glm::vec2> uvs;
	std::vector<std::uint16_t> indices;

	void create(int const Tesselation)
	{
		std::uint16_t index = 0;
		std::vector radii{25.f, 10.f, 5.f, 1.f};
		for (auto radius : radii)
		{
			addShell(radius, Tesselation, index);
		}
	}

  private:
	// a layer of the cone, Index the vertex added next
	void addShell(float const Radius, int const Longitudes, std::uint16_t &Index)
	{
		auto const heightfactor{10.f};
		auto const verticaltexturestretchfactor{1.5f};
		auto const latitudes{3};
		auto const longitudehalfstep{0.5f * static_cast<float>(2.0 * std::numbers::pi * 1.f / Longitudes)};
		for (int i = 0; i <= latitudes; ++i)
		{
			auto const latitude{static_cast<float>(std::numbers::pi * (-0.5f + (float)(i) / latitudes))};
			auto const z{std::sin(latitude)};
			auto const zr{std::cos(latitude)};
			for (int j = 0; j <= Longitudes; ++j)
			{
				auto const longitude{static_cast<float>(2.0 * std::numbers::pi * (float)(j) / Longitudes)};
				auto const x{std::cos(longitude)};
				auto const y{std::sin(longitude)};
				vertices.emplace_back(glm::vec3(-x * zr, -z * heightfactor, -y * zr) * Radius);
				auto const nearlast{i == latitudes ? longitude - longitudehalfstep : longitude};
				auto u = (i == 0 ? longitude + longitudehalfstep : nearlast);
				uvs.emplace_back(u / (2.0 * std::numbers::pi) * Radius, 1.f - (float)(i) / latitudes * Radius * heightfactor * 0.5f / verticaltexturestretchfactor);
				if ((i != 0) && (j != 0))
				{
					addTriangles(Index, Longitudes, i < latitudes, i > 1);
				}
				++Index;
			}
		}
	}

	// the triangles between the vertex Index and the ones before it, of its latitude and of the one before
	void addTriangles(std::uint16_t const Index, int const Longitudes, bool const Lower, bool const Upper)
	{
		if (Lower)
		{
			indices.emplace_back(Index - 1 - (Longitudes + 1));
			indices.emplace_back(Index - 1);
			indices.emplace_back(Index);
		}
		if (Upper)
		{
			indices.emplace_back(Index);
			indices.emplace_back(Index - (Longitudes + 1));
			indices.emplace_back(Index - 1 - (Longitudes + 1));
		}
	}
};

precipitation_mesh &precipitation()
{
	static precipitation_mesh mesh;
	if (mesh.vertices.empty())
	{
		mesh.create(18);
	}
	return mesh;
}

VkPipelineStageFlags2 const colour_stage{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT};
VkAccessFlags2 const colour_access{VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT};
VkPipelineStageFlags2 const depth_stage{VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT};
VkAccessFlags2 const depth_access{VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT};
// a depth resolved by a rendering: written in the stage of the colour output
VkPipelineStageFlags2 const resolve_depth_stage{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT};
VkAccessFlags2 const resolve_depth_access{VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT};
// the compute passes of the weather and of the ambient occlusion read the images too (the shadow map in the fog volume)
VkPipelineStageFlags2 const sampled_stage{VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT};
VkAccessFlags2 const sampled_access{VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};

// the copies to the buffers the cpu reads back, made seen by the host once the gpu is done with the frame
void host_read_barrier(vk14::command_stream *Commands)
{
	VkMemoryBarrier2 barrier{};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
	barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
	barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
	barrier.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
	barrier.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.memoryBarrierCount = 1;
	dependency.pMemoryBarriers = &barrier;
	Commands->pipeline_barrier2(&dependency);
}

// the images the colour of a viewport is drawn to, as its rendering uses them
std::vector<vk14::image_use> colour_target_uses(vk14::viewport_targets const &targets)
{
	auto const msaa{targets.samples != VK_SAMPLE_COUNT_1_BIT};
	std::vector<vk14::image_use> uses;
	auto &colourimage{msaa ? *targets.msaa_colour : *targets.colour};
	auto &depthimage{msaa ? *targets.msaa_depth : *targets.depth};
	uses.push_back(vk14::use_of(colourimage, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access));
	uses.push_back(vk14::use_of(depthimage, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access));
	if (msaa)
	{
		uses.push_back(vk14::use_of(*targets.colour, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access));
		uses.push_back(vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, resolve_depth_stage, resolve_depth_access));
	}
	if (targets.motion)
	{
		uses.push_back(vk14::use_of(msaa ? *targets.msaa_motion : *targets.motion_image, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access));
		if (msaa)
		{
			uses.push_back(vk14::use_of(*targets.motion_image, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access));
		}
	}
	return uses;
}

VkRenderingAttachmentInfo attachment_info(VkImageView View, VkImageLayout Layout, bool const Clear, VkClearValue const &Value)
{
	VkRenderingAttachmentInfo info{};
	info.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	info.imageView = View;
	info.imageLayout = Layout;
	info.loadOp = (Clear ? VK_ATTACHMENT_LOAD_OP_CLEAR : VK_ATTACHMENT_LOAD_OP_LOAD);
	info.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	info.clearValue = Value;
	return info;
}

// an image of the frame generation, already a transfer source, sent to one of the window of the same Extent, by a blit or by a copy
void sendToWindow(vk14::command_stream *Commands, vk14::image const &Source, VkImage const Destination, VkExtent2D const Extent, bool const Blit)
{
	if (Blit)
	{
		VkImageBlit2 region{};
		region.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
		region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
		region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
		region.srcOffsets[1] = {static_cast<std::int32_t>(Extent.width), static_cast<std::int32_t>(Extent.height), 1};
		region.dstOffsets[1] = region.srcOffsets[1];
		VkBlitImageInfo2 blit{};
		blit.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
		blit.srcImage = Source.handle();
		blit.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
		blit.dstImage = Destination;
		blit.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
		blit.regionCount = 1;
		blit.pRegions = &region;
		blit.filter = VK_FILTER_NEAREST;
		Commands->blit_image2(&blit);
		return;
	}
	VkImageCopy2 region{};
	region.sType = VK_STRUCTURE_TYPE_IMAGE_COPY_2;
	region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
	region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
	region.extent = {Extent.width, Extent.height, 1};
	VkCopyImageInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_INFO_2;
	copy.srcImage = Source.handle();
	copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	copy.dstImage = Destination;
	copy.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	copy.regionCount = 1;
	copy.pRegions = &region;
	Commands->copy_image2(&copy);
}

// the image, already a transfer source, copied into a buffer the cpu reads once the gpu is done with the frame value
void copyScreenshot(vk14::command_stream *commands, vk14::allocator const &memory, vk14::scene_state &scene, VkImage const image, VkExtent2D const extent,
                    std::uint64_t const value)
{
	scene.screenshot = std::make_shared<vk14::buffer>();
	if (false == scene.screenshot->create(memory, static_cast<VkDeviceSize>(extent.width) * extent.height * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT, vk14::memory_kind::readback, "screenshot"))
		return;
	VkBufferImageCopy2 region{};
	region.sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
	region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
	region.imageExtent = {extent.width, extent.height, 1};
	VkCopyImageToBufferInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_TO_BUFFER_INFO_2;
	copy.srcImage = image;
	copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	copy.dstBuffer = scene.screenshot->handle();
	copy.regionCount = 1;
	copy.pRegions = &region;
	commands->copy_image_to_buffer2(&copy);
	host_read_barrier(commands);
	scene.screenshot_pending = true;
	scene.screenshot_value = value;
	scene.screenshot_extent = extent;
}

} // namespace

// the data of the frames, prepared once the renderer is there

void vulkan14_renderer::init_frame_data()
{
	auto const &ctx{*m_context};
	// rgb value for 5780 kelvin
	Global.DayLight.diffuse[0] = 1.0f;
	Global.DayLight.diffuse[1] = 0.9490196f;
	Global.DayLight.diffuse[2] = 0.9058824f;
	Global.DayLight.is_directional = true;

	auto const texturesize{static_cast<int>(ctx.device.caps().limits.maxImageDimension2D)};
	Global.iMaxTextureSize = std::min(Global.iMaxTextureSize, texturesize);
	Global.iMaxCabTextureSize = std::min(Global.iMaxCabTextureSize, texturesize);
	Global.CurrentMaxTextureSize = Global.iMaxTextureSize;
	WriteLog(std::format("texture sizes capped at {}p ({}p for cab textures)", Global.iMaxTextureSize, Global.iMaxCabTextureSize));
	if (Global.iMultisampling)
	{
		WriteLog(std::format("using multisampling x{}", 1 << Global.iMultisampling));
	}
	// the image of the main window: a part of the window (gfx.buffer.percent) stretched to it, or with dlss the size it planned,
	// upscaled to the window
	sizedByWindow = true;
	if (m_dlssrender.x > 0)
	{
		Global.gfx_framebuffer_width = m_dlssrender.x;
		Global.gfx_framebuffer_height = m_dlssrender.y;
	}
	else if ((Global.gfx_framebuffer_width == -1) || (Global.gfx_framebuffer_height == -1))
	{
		auto const size{Global.gfx_buffer_size()};
		Global.gfx_framebuffer_width = size.x;
		Global.gfx_framebuffer_height = size.y;
	}
	else
	{
		sizedByWindow = false;
	}
	followedWindow = Global.fb_size;
	// the upscaler the size was planned for, if any
	char const *upscaler{""};
	if ((m_dlssrender.x > 0) && Global.GfxMetalfx())
	{
		upscaler = " for metalfx";
	}
	else if ((m_dlssrender.x > 0) && Global.GfxFsr())
	{
		upscaler = " for fsr";
	}
	else if (m_dlssrender.x > 0)
	{
		upscaler = " for dlss";
	}
	WriteLog(std::format("main window size: {}x{}, drawn at {}x{}{}", Global.fb_size.x, Global.fb_size.y, Global.gfx_framebuffer_width, Global.gfx_framebuffer_height, upscaler));

	m_viewports.clear();
	auto &main{m_viewports.emplace_back()};
	main.width = Global.gfx_framebuffer_width;
	main.height = Global.gfx_framebuffer_height;
	main.output_width = (m_dlssrender.x > 0 ? m_dlssoutput.x : 0);
	main.output_height = (m_dlssrender.x > 0 ? m_dlssoutput.y : 0);
	main.main = true;
	main.shadow = true;
	main.window = 0;
	main.draw_range = 1.0f;
	setupVrViewports();

	// preload some common textures
	WriteLog("Loading common gfx data...");
	m_glaretexture = Fetch_Texture("fx/lightglare");
	m_suntexture = Fetch_Texture("fx/sun");
	m_moontexture = Fetch_Texture("fx/moon");
	m_smoketexture = Fetch_Texture("fx/smoke");
	m_headlightstexture = Fetch_Texture("fx/headlights:st");
	WriteLog("...gfx data pre-loading done");

	// prepare basic geometry chunks
	float const size = 2.5f / 2.0f;
	auto const geometrybank = Create_Bank();
	gfx::vertex_array billboard_array{
	    {{-size, size, 0.f}, glm::vec3(), {1.f, 1.f}}, {{size, size, 0.f}, glm::vec3(), {0.f, 1.f}}, {{-size, -size, 0.f}, glm::vec3(), {1.f, 0.f}}, {{size, -size, 0.f}, glm::vec3(), {0.f, 0.f}}};
	gfx::userdata_array userdata{};
	m_billboardgeometry = m_geometry.create_chunk(billboard_array, userdata, geometrybank, GL_TRIANGLE_STRIP);

	m_invalid_material = Fetch_Material("invalid");
	m_fogrange = 2000.f;
}

// the images of a viewport for its size and the settings
namespace
{

// the format of the colour of the scene, of its velocity and of its depth, and what the colour images are used for
constexpr VkFormat hdrFormat{VK_FORMAT_R16G16B16A16_SFLOAT};
constexpr VkFormat velocityFormat{VK_FORMAT_R16G16_SFLOAT};
constexpr VkFormat depthFormat{VK_FORMAT_D32_SFLOAT};
constexpr VkImageUsageFlags sampledColour{VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT};

VkFormat outputFormat(bool const Srgb)
{
	return Srgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;
}

// as many samples as asked for, as far as the device has them for the colour and the depth; one for dlss
VkSampleCountFlagBits sampleCount(VkSampleCountFlags const Samplecounts, bool const Dlss)
{
	auto samples{static_cast<VkSampleCountFlagBits>(Dlss ? 1 : std::clamp(1 << Global.iMultisampling, 1, 8))};
	while ((samples > VK_SAMPLE_COUNT_1_BIT) && (0 == (Samplecounts & samples)))
	{
		samples = static_cast<VkSampleCountFlagBits>(samples >> 1);
	}
	return samples;
}

// what the images of a viewport are made for
struct target_settings
{
	VkExtent2D extent;
	VkExtent2D output_extent;
	VkSampleCountFlagBits samples;
	bool motion;
	bool taa;
	bool dlss;
	bool aberration;
	bool srgb;
	bool reflections;
};

bool madeFor(vk14::viewport_targets const &Targets, target_settings const &Settings)
{
	return (Targets.extent.width == Settings.extent.width) && (Targets.extent.height == Settings.extent.height) && (Targets.output_extent.width == Settings.output_extent.width) &&
	       (Targets.output_extent.height == Settings.output_extent.height) && (Targets.samples == Settings.samples) && (Targets.motion == Settings.motion) && (Targets.taa == Settings.taa) &&
	       (Targets.dlss == Settings.dlss) && (Targets.aberration == Settings.aberration) && (Targets.srgb == Settings.srgb) && (Targets.reflections == Settings.reflections);
}

void noteSettings(vk14::viewport_targets &Targets, target_settings const &Settings)
{
	Targets.extent = Settings.extent;
	Targets.output_extent = Settings.output_extent;
	Targets.dlss = Settings.dlss;
	Targets.samples = Settings.samples;
	Targets.motion = Settings.motion;
	Targets.taa = Settings.taa;
	Targets.aberration = Settings.aberration;
	Targets.srgb = Settings.srgb;
	Targets.reflections = Settings.reflections;
}

// makes the images of a viewport, those of its settings
struct target_maker
{
	vk14::allocator const &memory;
	vk14::viewport_targets &targets; // with its settings
	bool metal; // the images of scaled are made for metalfx
	std::array<std::shared_ptr<vk14::image> *, 6> scaled;

	// all of them, in this order, up to the first one the viewport can't be drawn without which can't be made (false then)
	bool makeAll(VkFormat const Bloomformat, VkFormat const Historyformat, bool const Occlusion) const;

  private:
	bool make(std::shared_ptr<vk14::image> &Image, VkFormat const Format, VkImageUsageFlags const Usage, VkSampleCountFlagBits const Samples, char const *Name, VkExtent2D const Size = VkExtent2D{0, 0}) const;
	bool makeMultisampled() const;
	bool makeScene() const;
	void makeReflectionHistory(VkFormat const Historyformat) const;
	bool makeOutput() const;
	bool makeHalf(std::shared_ptr<vk14::image> &Image, char const *Name) const;
	void makeOcclusion() const;
	bool makeLevel(std::vector<std::shared_ptr<vk14::image>> &Levels, glm::ivec2 const &Size, VkFormat const Format, char const *Name) const;
	void makeBloom(VkFormat const Bloomformat) const;
	// the images of the scene the history of the screen space reflections is copied from (blits) are a source of transfers as well
	VkImageUsageFlags historySource() const
	{
		return targets.reflections ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0u;
	}
};

bool target_maker::makeAll(VkFormat const Bloomformat, VkFormat const Historyformat, bool const Occlusion) const
{
	if ((targets.samples != VK_SAMPLE_COUNT_1_BIT) && (false == makeMultisampled()))
	{
		return false;
	}
	if (false == makeScene())
	{
		return false;
	}
	if (targets.reflections)
	{
		makeReflectionHistory(Historyformat);
	}
	if (false == makeOutput())
	{
		return false;
	}
	// the ambient occlusion, half the size, when it's on
	if ((Global.gfx_postfx_ao != 0) || Occlusion)
	{
		makeOcclusion();
	}
	makeBloom(Bloomformat);
	return true;
}

bool target_maker::make(std::shared_ptr<vk14::image> &Image, VkFormat const Format, VkImageUsageFlags const Usage, VkSampleCountFlagBits const Samples, char const *Name, VkExtent2D const Size) const
{
	vk14::image_desc desc;
	desc.format = Format;
	desc.extent = {Size.width > 0 ? Size.width : targets.extent.width, Size.height > 0 ? Size.height : targets.extent.height, 1};
	desc.samples = Samples;
	desc.usage = Usage;
	desc.metal = metal && (std::ranges::find(scaled, &Image) != scaled.end());
	Image = std::make_shared<vk14::image>();
	if (false == Image->create(memory, desc, Name))
	{
		Image.reset();
		return false;
	}
	return true;
}

bool target_maker::makeMultisampled() const
{
	if ((false == make(targets.msaa_colour, hdrFormat, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, targets.samples, "msaa colour")) ||
	    (false == make(targets.msaa_depth, depthFormat, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, targets.samples, "msaa depth")))
	{
		return false;
	}
	return (false == targets.motion) || make(targets.msaa_motion, velocityFormat, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, targets.samples, "msaa velocity");
}

// the images the scene is drawn or resolved to and those of the motion blur and the temporal anti-aliasing
bool target_maker::makeScene() const
{
	auto const historysource{historySource()};
	if ((false == make(targets.colour, hdrFormat, sampledColour | historysource, VK_SAMPLE_COUNT_1_BIT, "scene colour")) ||
	    (false == make(targets.depth, depthFormat, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT, VK_SAMPLE_COUNT_1_BIT, "scene depth")))
	{
		return false;
	}
	// the pass of the motion blur runs also without the motion blur: the windscreens ask it for their drops and haze (see render_post())
	if (targets.motion && ((false == make(targets.motion_image, velocityFormat, sampledColour, VK_SAMPLE_COUNT_1_BIT, "scene velocity")) ||
	                       (false == make(targets.blurred, hdrFormat, sampledColour, VK_SAMPLE_COUNT_1_BIT, "motion blurred", targets.output_extent))))
	{
		return false;
	}
	return (false == targets.taa) || (make(targets.taa_history[0], hdrFormat, sampledColour | historysource, VK_SAMPLE_COUNT_1_BIT, "taa history") &&
	                                  make(targets.taa_history[1], hdrFormat, sampledColour | historysource, VK_SAMPLE_COUNT_1_BIT, "taa history"));
}

// the history of the screen space reflections, with its mipmaps made by blits; without it they're off
void target_maker::makeReflectionHistory(VkFormat const Historyformat) const
{
	auto const &extent{targets.extent};
	vk14::image_desc desc;
	desc.format = Historyformat;
	desc.extent = {extent.width, extent.height, 1};
	desc.mips = static_cast<std::uint32_t>(std::floor(std::log2(static_cast<float>(std::max(extent.width, extent.height))))) + 1;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	targets.ssr_history = std::make_shared<vk14::image>();
	if (false == targets.ssr_history->create(memory, desc, "reflection history"))
	{
		ErrorLog("reflection history setup failed, no screen space reflections");
		targets.ssr_history.reset();
	}
}

// the images after the tonemapping and those of dlss
bool target_maker::makeOutput() const
{
	auto const output{outputFormat(targets.srgb)};
	if (targets.aberration && (false == make(targets.tonemapped, output, sampledColour, VK_SAMPLE_COUNT_1_BIT, "tonemapped", targets.output_extent)))
	{
		return false;
	}
	if (false == make(targets.output, output, sampledColour | VK_IMAGE_USAGE_TRANSFER_SRC_BIT, VK_SAMPLE_COUNT_1_BIT, "output", targets.output_extent))
	{
		return false;
	}
	if (false == targets.dlss)
	{
		return true;
	}
	// what dlss takes besides the scene, and its output, which the post-processing reads (and the history of the reflections is
	// copied from)
	return make(targets.dlss_motion, velocityFormat, sampledColour, VK_SAMPLE_COUNT_1_BIT, "dlss velocity") &&
	       make(targets.dlss_exposure, metal ? VK_FORMAT_R16_SFLOAT : VK_FORMAT_R32_SFLOAT, sampledColour, VK_SAMPLE_COUNT_1_BIT, "dlss exposure", VkExtent2D{1, 1}) &&
	       make(targets.dlss_output, hdrFormat, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | historySource(), VK_SAMPLE_COUNT_1_BIT, "dlss output", targets.output_extent);
}

bool target_maker::makeHalf(std::shared_ptr<vk14::image> &Image, char const *Name) const
{
	vk14::image_desc desc;
	desc.format = VK_FORMAT_R8_UNORM;
	desc.extent = {std::max(targets.extent.width / 2, 1u), std::max(targets.extent.height / 2, 1u), 1};
	desc.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
	Image = std::make_shared<vk14::image>();
	if (false == Image->create(memory, desc, Name))
	{
		Image.reset();
		return false;
	}
	return true;
}

void target_maker::makeOcclusion() const
{
	if ((false == makeHalf(targets.ssao, "ambient occlusion")) || (false == makeHalf(targets.ssao_blur, "ambient occlusion smoothed")))
	{
		ErrorLog("ambient occlusion framebuffer setup failed");
		targets.ssao.reset();
		targets.ssao_blur.reset();
	}
}

bool target_maker::makeLevel(std::vector<std::shared_ptr<vk14::image>> &Levels, glm::ivec2 const &Size, VkFormat const Format, char const *Name) const
{
	vk14::image_desc desc;
	desc.format = Format;
	desc.extent = {static_cast<std::uint32_t>(Size.x), static_cast<std::uint32_t>(Size.y), 1};
	desc.usage = sampledColour;
	auto level{std::make_shared<vk14::image>()};
	if (false == level->create(memory, desc, Name))
	{
		return false;
	}
	Levels.push_back(level);
	return true;
}

// the bloom chain, made whether the bloom is on or not: it can be switched on in the debug window
void target_maker::makeBloom(VkFormat const Bloomformat) const
{
	auto const sizes{gfx::exposure_settings::bloom_sizes(static_cast<int>(targets.output_extent.width), static_cast<int>(targets.output_extent.height))};
	auto bloomok{true};
	// after a level which can't be made no other is
	for (std::size_t level = 0; level < sizes.size(); ++level)
	{
		bloomok = bloomok && makeLevel(targets.bloom_down, sizes[level], Bloomformat, "bloom down");
	}
	for (std::size_t level = 0; level + 1 < sizes.size(); ++level)
	{
		bloomok = bloomok && makeLevel(targets.bloom_up, sizes[level], Bloomformat, "bloom up");
	}
	if (bloomok)
	{
		targets.bloom_sizes = sizes;
	}
	else
	{
		targets.bloom_down.clear();
		targets.bloom_up.clear();
		ErrorLog("bloom framebuffer setup failed, no bloom");
	}
}

// the pipelines are made for the number of the formats: the same formats keep theirs
std::uint32_t formatsId(vk14::target_formats const &Old, vk14::target_formats const &New, std::uint32_t &Formatscount)
{
	auto const same{(Old.colour == New.colour) && (Old.colours == New.colours) && (Old.depth == New.depth) && (Old.samples == New.samples)};
	return ((Old.id != 0) && same) ? Old.id : ++Formatscount;
}

bool make_targets(vk14::allocator const &Memory, vk14::deletion_queue &Deletions, std::uint64_t const Value, std::uint32_t &Formatscount, VkSampleCountFlags const Samplecounts, VkFormat const Bloomformat, VkFormat const Historyformat,
                  vk14::viewport_targets &Targets, int const Width, int const Height, int const OutputWidth, int const OutputHeight, bool const Srgb, bool const Taa, bool const Reflections, bool const Dlss)
{
	VkExtent2D const extent{static_cast<std::uint32_t>(std::max(Width, 1)), static_cast<std::uint32_t>(std::max(Height, 1))};
	// the images after the upscaling of dlss have the size of the window, the others that of the scene
	VkExtent2D const outputextent{Dlss ? VkExtent2D{static_cast<std::uint32_t>(std::max(OutputWidth, 1)), static_cast<std::uint32_t>(std::max(OutputHeight, 1))} : extent};
	target_settings const settings{.extent = extent,
	                               .output_extent = outputextent,
	                               .samples = sampleCount(Samplecounts, Dlss),
	                               .motion = Global.gfx_motion_vectors(),
	                               .taa = Taa,
	                               .dlss = Dlss,
	                               .aberration = Global.gfx_postfx_chromaticaberration_enabled,
	                               .srgb = Srgb,
	                               .reflections = Reflections};
	auto const unchanged{madeFor(Targets, settings)};
	if (unchanged && Targets.output)
	{
		return true;
	}
	// the same images couldn't be made a moment ago (no memory for them): tried again after a while, not with every frame
	auto const now{std::chrono::steady_clock::now()};
	auto const failedbefore{unchanged && Targets.failed};
	if (failedbefore && (now - Targets.failed_at < std::chrono::seconds{1}))
	{
		return false;
	}
	auto const oldformats{Targets.formats};
	auto const oldoutput{Targets.output_formats};
	auto const oldpost{Targets.post_formats};
	auto const olddepth{Targets.depth_formats};
	// the ambient occlusion made once stays with the images made anew for another reason: it can be switched on again in the debug
	// window only where its images are
	auto const hadocclusion{bool(Targets.ssao)};
	Deletions.push(Value, [old = std::move(Targets)]() { /* the captured objects are released here */ });
	Targets = vk14::viewport_targets{};
	noteSettings(Targets, settings);

	// metalfx takes the metal textures of the images it reads and writes, which are made for it; its frame interpolation the output
	auto const metal{Dlss && Global.GfxMetalfx()};
	target_maker const maker{
	    .memory = Memory,
	    .targets = Targets,
	    .metal = metal,
	    .scaled = {&Targets.colour, &Targets.depth, &Targets.dlss_motion, &Targets.dlss_exposure, &Targets.dlss_output, (Global.gfx_framegeneration > 1) ? &Targets.output : nullptr}};
	if (false == maker.makeAll(Bloomformat, Historyformat, hadocclusion))
	{
		if (false == failedbefore)
		{
			vk14::log_error(std::format("the images of a viewport of {}x{} can't be made, trying again every second", extent.width, extent.height));
		}
		// what was made of them goes: the viewport isn't drawn without all of them
		Deletions.push(Value, [partial = std::move(Targets)]() { /* the captured objects are released here */ });
		Targets = vk14::viewport_targets{};
		noteSettings(Targets, settings);
		Targets.formats = oldformats;
		Targets.output_formats = oldoutput;
		Targets.post_formats = oldpost;
		Targets.depth_formats = olddepth;
		Targets.failed = true;
		Targets.failed_at = now;
		return false;
	}
	Targets.formats.colour = {hdrFormat, settings.motion ? velocityFormat : VK_FORMAT_UNDEFINED};
	Targets.formats.colours = (settings.motion ? 2 : 1);
	Targets.formats.depth = depthFormat;
	Targets.formats.samples = settings.samples;
	Targets.output_formats.colour = {outputFormat(Srgb), VK_FORMAT_UNDEFINED};
	Targets.output_formats.colours = 1;
	Targets.post_formats.colour = {hdrFormat, VK_FORMAT_UNDEFINED};
	Targets.post_formats.colours = 1;
	Targets.depth_formats.depth = depthFormat;
	Targets.depth_formats.samples = settings.samples;
	Targets.formats.id = formatsId(oldformats, Targets.formats, Formatscount);
	Targets.output_formats.id = formatsId(oldoutput, Targets.output_formats, Formatscount);
	Targets.post_formats.id = formatsId(oldpost, Targets.post_formats, Formatscount);
	Targets.depth_formats.id = formatsId(olddepth, Targets.depth_formats, Formatscount);
	return true;
}

// the sky and the weather take the sun in the local axes of the body at the camera; its light shades the world, whose axes those are
// only on the plane: on a curved body the direction is turned to the world
glm::vec3 sunlight_in_world(glm::vec3 const &Direction, glm::dvec3 const &Camera)
{
	auto const &body{world_geometry::current_body()};
	if (false == body.curved())
		return Direction;
	return glm::vec3{glm::transpose(world_geometry::local_frame(body, Camera)) * glm::dvec3{Direction}};
}

// the sun, the moon and the stars are in the local axes of the body at the camera: on a curved body the view of the world is turned
// to them
glm::mat4 view_in_local_axes(glm::mat4 const &Modelview, glm::dvec3 const &Camera)
{
	auto const &body{world_geometry::current_body()};
	if (false == body.curved())
		return Modelview;
	return Modelview * glm::mat4{glm::mat3{glm::transpose(world_geometry::local_frame(body, Camera))}};
}

// the white balance the lit script screens divide out; none when the pipeline is skipped
glm::vec4 screen_white_balance()
{
	if (Global.gfx_skippipeline)
		return glm::vec4{0.f};
	return glm::vec4{gfx::exposure_settings::white_balance(), 0.f};
}

// the semaphores of the images of the windows, those of the frames generated included
void add_window_semaphores(std::span<vk14::swapchain *const> const windows, std::uint32_t const slot, std::vector<VkSemaphoreSubmitInfo> &waits, std::vector<VkSemaphoreSubmitInfo> &signals)
{
	for (auto const *window : windows)
	{
		VkSemaphoreSubmitInfo wait{};
		wait.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
		wait.semaphore = window->acquire_semaphore(slot);
		wait.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
		waits.push_back(wait);

		VkSemaphoreSubmitInfo signal{};
		signal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
		signal.semaphore = window->present_semaphore();
		signal.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
		signals.push_back(signal);
		// the images of the frames generated, shown before it
		for (std::uint32_t i = 0; i < window->generated_count(); ++i)
		{
			wait.semaphore = window->generated_acquire_semaphore(slot, i);
			waits.push_back(wait);
			signal.semaphore = window->generated_present_semaphore(i);
			signals.push_back(signal);
		}
	}
}

} // namespace

// the frame

// what the replay left to dlss, metalfx and fsr: a failure goes to the log, and the scene is stretched to the window without them
void vulkan14_renderer::sync_upscalers()
{
	auto &ctx{*m_context};
	// what the replay left to dlss; failed: off from now on, the scene of the main window stretched to it without anti-aliasing (the
	// frame generation alone: the frames it was to make are the frame drawn, then it's off)
	if (auto const error{ctx.dlss.sync()}; false == error.empty())
	{
		vk14::log_error(error + (ctx.dlss.failed() ? "; dlss is off, the scene is stretched to the window without anti-aliasing" : "; the frame generation is off"));
	}
#ifdef __APPLE__
	if (auto const error{ctx.metalfx.Sync()}; false == error.empty())
	{
		vk14::log_error(ctx.metalfx.Failed() ? std::format("{}; metalfx is off, the scene is stretched to the window without anti-aliasing", error) : std::format("{}; the frame generation is off", error));
	}
#endif
	if (auto const error{ctx.fsr.Sync()}; false == error.empty())
	{
		vk14::log_error(std::format("{}; fsr is off, the scene is stretched to the window without anti-aliasing", error));
	}

}

// the frame which used the slot before is done: its command pools are empty again. false: the device is lost
bool vulkan14_renderer::reuse_frame(std::uint32_t const slot)
{
	auto &ctx{*m_context};
	auto &frame{ctx.frames[slot]};
	auto const device{ctx.device.handle()};
	// the gpu has to be done with the frame which used the slot before
	if (frame.done > 0)
	{
		if (false == ctx.wait(frame.done))
		{
			report_device_lost("waiting for a frame");
			return false;
		}
		ctx.passes.collect(slot);
	}
	// what the frames done used last goes
	ctx.deletions.collect(std::max(ctx.completed(), frame.done));
	VK14_VERIFY(vkResetCommandPool(device, frame.pool, 0));
	if (frame.compute_pool != VK_NULL_HANDLE)
	{
		VK14_VERIFY(vkResetCommandPool(device, frame.compute_pool, 0));
	}
	for (auto &worker : frame.workers)
	{
		VK14_VERIFY(vkResetCommandPool(device, worker.pool, 0));
		worker.used = 0;
	}
	return true;
}

// the results of the occlusion queries of the lamps the slot made the last time
void vulkan14_renderer::collect_lamp_queries(std::uint32_t const slot)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	scene.glare_frame = m_framestamp;
	if (auto &submodels{scene.occlusion_submodels[slot]}; false == submodels.empty())
	{
		if (std::vector<std::uint32_t> results(submodels.size(), 1); vkGetQueryPoolResults(device, scene.occlusion_pools[slot], 0, static_cast<std::uint32_t>(submodels.size()), results.size() * sizeof(std::uint32_t), results.data(), sizeof(std::uint32_t), 0) == VK_SUCCESS)
		{
			read_glare_results(submodels, results);
		}
		vkResetQueryPool(device, scene.occlusion_pools[slot], 0, static_cast<std::uint32_t>(submodels.size()));
		submodels.clear();
	}
	settle_glares();
}

// the content other threads gave the textures (python), and the textures the background threads made: in the table before the
// walks of the frame, their copies with the uploads of the frame
void vulkan14_renderer::take_ready_textures()
{
	auto &ctx{*m_context};
	std::vector<vk14::vulkan14_texture *> pending;
	std::vector<vk14::vulkan14_texture *> made;
	{
		std::scoped_lock lock(ctx.pending.mutex);
		pending.swap(ctx.pending.textures);
		made.swap(ctx.pending.made);
	}
	for (auto *texture : pending)
	{
		texture->apply_pending();
	}
	// the copies of the textures made are spread over the frames when many come at once: those the frame has no budget left for
	// wait for the next one, before the ones made meanwhile
	ctx.pending.upload_budget = vk14::pending_textures::upload_budget_frame;
	std::vector<vk14::vulkan14_texture *> waiting;
	for (auto *texture : made)
	{
		texture->publish();
		if (texture->made_waiting())
		{
			waiting.push_back(texture);
		}
	}
	if (false == waiting.empty())
	{
		std::scoped_lock const lock{ctx.pending.mutex};
		ctx.pending.made.insert(ctx.pending.made.begin(), waiting.begin(), waiting.end());
	}
}

// the images of the windows the frame goes to, and of the frames generated between it and the last one. false: the device is lost
bool vulkan14_renderer::acquire_windows(std::uint32_t const slot, bool const generating)
{
	auto &ctx{*m_context};
	ctx.acquired.clear();
	for (auto const &window : ctx.windows)
	{
		switch (window->acquire(slot, ((window == ctx.windows.front()) && generating) ? m_generated : 0))
		{
		case vk14::swapchain::acquire_result::ready:
			ctx.acquired.push_back(window.get());
			break;
		case vk14::swapchain::acquire_result::skipped:
			break;
		default:
			if (window != ctx.windows.front())
			{
				// a window of an extra viewport which can't be shown doesn't stop the others
				break;
			}
			ctx.acquired.clear();
			report_device_lost("acquiring an image");
			return false;
		}
	}
	m_generatedframe = 0;
	if (generating && (false == ctx.acquired.empty()) && (ctx.acquired.front() == ctx.windows.front().get()) && (ctx.windows.front()->generated_count() > 0) && prepare_generation(0))
	{
		m_generatedframe = ctx.windows.front()->generated_count();
	}
	return true;
}

// the stand-ins put in place the first time: the empty maps cleared
void vulkan14_renderer::clear_standins()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if (scene.images_ready)
	{
		return;
	}
	scene.images_ready = true;
	std::vector const standins{scene.shadow_empty.get(),           scene.env_empty.get(),   scene.volume_empty.get(),   scene.cube_shadow_empty.get(),
	                                          scene.headlight_shadow_empty.get(), scene.depth_empty.get(), scene.cabprobe_empty.get(), scene.skyocclusion_heights_empty.get(),
	                                          scene.skyocclusion_empty.get(),     scene.snowwake_empty.get(),  scene.snowCellsEmpty.get()};
	std::vector<vk14::image_use> clears;
	for (auto *image : standins)
	{
		clears.push_back(vk14::use_of(*image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT));
	}
	ctx.passes.begin_pass("frame setup", clears);
	// the empty shadow maps hold the farthest depth, the empty images black, the empty cells of the snow a cell of nothing
	// (no surface of the snow, no ceiling: snow.glsl)
	VkClearDepthStencilValue const farthest{0.f, 0};
	VkClearColorValue const black{{0.f, 0.f, 0.f, 0.f}};
	VkClearColorValue const nocell{{-1.0e4f, 0.f, 1.0e4f, 0.f}};
	std::vector<vk14::image_use> uses;
	for (auto *image : standins)
	{
		VkImageSubresourceRange const subresourceRange{image->aspect(), 0, image->desc().mips, 0, image->desc().layers};
		if (image->aspect() == VK_IMAGE_ASPECT_DEPTH_BIT)
		{
			m_commands->clear_depth_stencil_image(image->handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &farthest, 1, &subresourceRange);
		}
		else
		{
			m_commands->clear_color_image(image->handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, (image == scene.snowCellsEmpty.get()) ? &nocell : &black, 1, &subresourceRange);
		}
		uses.push_back(vk14::use_of(*image, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access));
	}
	// the maps which aren't drawn yet are read before they are (the pass sets hold them)
	if (scene.shadow_map)
	{
		uses.push_back(vk14::use_of(*scene.shadow_map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access));
	}
	if (scene.env_map)
	{
		uses.push_back(vk14::use_of(*scene.env_map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access));
	}
	vk14::barriers(m_commands, uses);
	// no light is assigned to any cluster until the culling pass runs
	m_commands->fill_buffer(scene.clusters.ranges.handle(), 0, VK_WHOLE_SIZE, 0);
	// nor does the cab light itself until its probe is drawn
	m_commands->fill_buffer(scene.cabprobe_bounce.handle(), 0, VK_WHOLE_SIZE, 0);
	VkMemoryBarrier2 barrier{};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
	barrier.srcStageMask = VK_PIPELINE_STAGE_2_CLEAR_BIT;
	barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
	barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
	barrier.dstAccessMask = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.memoryBarrierCount = 1;
	dependency.pMemoryBarriers = &barrier;
	m_commands->pipeline_barrier2(&dependency);
	// the light of the sky and the exposure from their first state
	clear_sky_images();
	ctx.passes.end_pass();
}

// the sun, the sky, the weather and the lamps of the simulation, for the passes of the frame
void vulkan14_renderer::take_simulation(std::uint32_t const slot)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	static_cast<basic_light &>(m_sunlight) = Global.DayLight;
	// quantize sun angle to reduce shadow crawl
	auto const quantizationstep{0.004f};
	m_sunlight.direction = glm::normalize(quantizationstep * glm::roundEven(m_sunlight.direction * (1.f / quantizationstep)));
	m_fogcolor = Global.FogColor;
	// the light of the sky for the render: colours of the sun, ambient light and fog from the atmosphere where it is used, the
	// directional part of the ambient light. the volumetric clouds of the previous frame tell the sky whether to look overcast
	// and dim the sun itself
	m_skylight.set_clouds(m_weatherstate.clouds_drawn(), m_weatherstate.cloud_shadows());
	if (m_asyncframe)
	{
		m_commands = &ctx.frames[slot].compute_stream;
		ctx.passes.begin_async(m_commands);
	}
	update_sky();
	// fog, clouds and stars of the weather, in the light of the sky worked out above
	if (false == Global.gfx_skiprendering)
	{
		// the haze of the snow the vehicles throw up around the camera, for the fog volume of the frame (the fog along the ray
		// alone, gfx.fog 0, has no volume to take it). laid out before the weather block goes up, as the block says where its
		// map lies: the fog volume reads this frame's map from this frame's place. the copy to the map is recorded below
		// only what the main view can show of it: within the sight the fog leaves, over the ground the view takes in, and not
		// inside the vehicle the camera is in. the vehicles stir the haze by the same sight
		auto const wakelevel{Global.gfx_fog == 1 ? SnowWakeLevel() : 0};
		auto const wakeview{gfx::SnowWakeViewOf(wakelevel, m_weatherstate.fog_range(), vrBackend != nullptr)};
		simulation::Particles.snow_sight(wakeview.sight.range);
		scene.snowwake.Update(simulation::Particles.snow_haze(), Global.pCamera.Pos, wakelevel, wakeview.sight);
		m_weatherstate.snow_wake(scene.snowwake.Origin(Global.pCamera.Pos), scene.snowwake.Params(), wakeview.clearBox);
		update_weather();
	}
	if (m_asyncframe)
	{
		ctx.passes.end_async();
		m_commands = ctx.commands;
	}
	// the sky and the weather above take the sun in the local axes of the body at the camera
	m_sunlight.direction = sunlight_in_world(m_sunlight.direction, Global.pCamera.Pos);
	// lamps of models and vehicles around the camera and the cab lamp, for the views of the frame to take into their light buffers
	if ((false == Global.gfx_skiprendering) && (simulation::Region != nullptr))
	{
		m_locallights.gather(Global.pCamera.Pos, *simulation::Region, m_geometry, m_framestamp);
	}
	// the occlusion of the sky by the scenery around the camera: the tiles which came in, what the background worked out
	if (false == Global.gfx_skiprendering)
	{
		scene.skyocclusion.update(simulation::Region, Global.pCamera.Pos, -m_sunlight.direction);
	}
}

// a scenery is being loaded
void vulkan14_renderer::forget_scenery()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	// a scenery is being loaded: the cells, instances and models the lights were taken from may be gone
	m_locallights.reset();
	// what the insects knew of the materials, the models and the shapes, and the atlas looked up again
	insectPlaces.Reset();
	butterflyAtlasTried = false;
	scene.skyocclusion.clear();
	scene.snowwake.Clear();
	m_weatherstate.snow_wake(glm::vec4{0.f}, glm::vec4{0.f}, glm::mat4{0.f});
	scene.lamps.reset_lamps();
	scene.lamps.reset_headlights();
	// and so may the tracks the sleeper records were made for, and the models drawn on their own
	Clear_Indirect_Records();
	std::ranges::for_each(m_walkers, [](auto const &Walker) { Walker->Clear_Indirect_Records(); });
	scene.glare_visible.clear();
	scene.glare_unasked.clear();
	// and the geometry the structures of the ray tracing were built from
	if (scene.raytracing)
	{
		scene.raytracing->clear(ctx.uploads.current_value());
	}
}

// what the pointer is over, the controls of the cab and the scenery, where it was asked for
void vulkan14_renderer::pick_scene()
{
	auto &ctx{*m_context};
	// nothing is picked in a main window which is minimized: its scene wasn't drawn. the controls are, along the pointer of a headset
	auto const picking{(false == ctx.windows.empty()) && (false == ctx.windows.front()->minimized())};
	if ((picking || headsetRuns()) && m_pickcontrolswanted && simulation::Train)
	{
		render_picking(rendermode::pickcontrols);
	}
	if (picking && m_picknodewanted)
	{
		render_picking(rendermode::pickscenery);
	}
}

// the viewport shown in the window, or their number when there is none
std::size_t vulkan14_renderer::viewport_of(vk14::swapchain const &Window) const
{
	auto const &windows{m_context->windows};
	// the right eye of a vr headset has no window
	auto const viewport{std::ranges::find_if(m_viewports, [&](viewport_config const &Viewport) { return (Viewport.window < windows.size()) && (windows[Viewport.window].get() == &Window); })};
	return static_cast<std::size_t>(viewport - m_viewports.begin());
}

// the image of the window: its viewport, or the texture it shows, with the user interface over the main one
void vulkan14_renderer::render_window(vk14::swapchain &Window, std::size_t const viewport, bool const drawscene, std::uint64_t const value)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const ismain{&Window == ctx.windows.front().get()};
	ctx.passes.begin_pass(ismain ? "ui" : "other viewports", {Window.use(VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access)});
	VkClearValue clear{};
	clear.color = {{0.f, 0.f, 0.f, 1.f}};
	auto attachment{attachment_info(Window.view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, clear)};
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, Window.extent()};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	m_commands->begin_rendering(&rendering);
	if (drawscene && (viewport < scene.targets.size()) && scene.targets[viewport].output)
	{
		present_viewport(viewport);
	}
	if (auto const textureWindow{std::ranges::find(textureWindows, &Window, &TextureWindow::swapchain)}; textureWindow != textureWindows.end())
	{
		presentTextureWindow(*textureWindow);
	}
	if (ismain)
	{
		ctx.imgui.record(m_commands, Window.extent(), Window.format(), Window.srgb());
	}
	m_commands->end_rendering();
	ctx.passes.end_pass();
#ifdef __APPLE__
	if (ismain && drawscene && (viewport < m_viewports.size()))
	{
		// a frame without a generated one (no image for it) still keeps its output for the frame interpolation of the next one
		keepMetalfxOutput(viewport);
	}
#endif
	// the window as shown, the user interface included; where it can't be read (frames generated, a surface that
	// doesn't allow it) the output of the main viewport below stands in
	if (ismain && scene.screenshot_wanted && scene.screenshotInterface && Window.Readable() && (false == scene.screenshot_pending))
	{
		scene.screenshot_wanted = false;
		vk14::barriers(m_commands, {Window.use(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT)});
		scene.screenshotOfWindow = true;
		scene.screenshotBgra = (Window.format() == VK_FORMAT_B8G8R8A8_UNORM) || (Window.format() == VK_FORMAT_B8G8R8A8_SRGB);
		copyScreenshot(m_commands, ctx.memory, scene, Window.image(), Window.extent(), value);
	}
	vk14::barriers(m_commands, {Window.use(VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE)});
}

// the screenshot asked for: the output of the main viewport, read back once the gpu is done with the frame
void vulkan14_renderer::copy_viewport_screenshot(std::uint64_t const value)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if ((false == scene.screenshot_wanted) || scene.targets.empty() || (nullptr == scene.targets.front().output) || scene.screenshot_pending)
	{
		return;
	}
	scene.screenshot_wanted = false;
	auto &output{*scene.targets.front().output};
	vk14::barriers(m_commands, {vk14::use_of(output, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT)});
	scene.screenshotOfWindow = false;
	scene.screenshotBgra = false;
	copyScreenshot(m_commands, ctx.memory, scene, output.handle(), {output.desc().extent.width, output.desc().extent.height}, value);
}

// the images of the windows acquired, and the user interface of the frame
void vulkan14_renderer::render_windows(bool const drawscene, std::uint64_t const value)
{
	auto &ctx{*m_context};
	bool uidrawn{false};
	for (auto *window : ctx.acquired)
	{
		auto const viewport{viewport_of(*window)};
		auto const ismain{window == ctx.windows.front().get()};
		if (ismain && (window->generated_count() > 0) && (viewport < m_viewports.size()))
		{
			// with the frames generated by dlss (or the frame drawn again in their images, where they can't be made)
			render_generation(viewport);
			uidrawn = true;
			continue;
		}
		render_window(*window, viewport, drawscene, value);
		uidrawn = uidrawn || ismain;
	}
	if (false == uidrawn)
	{
		// the main window is minimized: the frame of imgui has nowhere to go
		ctx.imgui.skip();
	}
}

// the frame recorded goes to the render thread, or to the queue at once. false: the device is lost
bool vulkan14_renderer::submit_frame(std::uint32_t const slot, std::uint64_t const value)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &frame{ctx.frames[slot]};
	vulkan14_renderer::context::render_job job;
	job.target = &frame;
	job.uploaded = ctx.uploads.end_frame();
	job.value = value;
	job.async = m_asyncframe;
#ifdef __APPLE__
	job.metal = std::exchange(metalfxFrame, false);
	job.metalfx = metalfxInputs;
	job.interpolate = std::exchange(metalfxInterpolationFrame, false);
	job.interpolation = metalfxInterpolation;
#endif
	// the stream of the frame is the render thread's now: nothing records into it any more
	ctx.commands = nullptr;
	m_commands = nullptr;
	m_draw->commands = nullptr;
	scene.lamps.end_frame();
	if (scene.terrain)
	{
		scene.terrain->end_frame();
	}
	ctx.ring.flush();
	scene.draws.ring.flush();
	scene.instances.ring.flush();

	add_window_semaphores(ctx.acquired, slot, job.waits, job.signals);
	job.present_id = ctx.framecount + 1;
	VkSemaphoreSubmitInfo timelinesignal{};
	timelinesignal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
	timelinesignal.semaphore = ctx.timeline;
	timelinesignal.value = value;
	timelinesignal.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
	job.signals.push_back(timelinesignal);

	if (ctx.render_threaded())
	{
		// the render thread records, submits and presents the frame while the simulation goes on; the value of the frame is
		// known now, the gpu reaches it once the thread submitted it
		job.windows.swap(ctx.acquired);
		ctx.timelinevalue = value;
		frame.done = value;
		ctx.hand_over(std::move(job));
	}
	else
	{
		if (char const *failure{nullptr}; false == ctx.execute(job, failure))
		{
			report_device_lost(failure);
			return false;
		}
		if (job.skipped)
		{
			// the frame was left out: its images aren't presented (SwapBuffers())
			for (auto *window : ctx.acquired)
			{
				window->drop_images();
			}
			ctx.acquired.clear();
		}
		ctx.timelinevalue = value;
		frame.done = value;
	}

	return true;
}

// the records of the instances and the tracks, the maps of the sky, the snow and the shadows of the lamps, as the scene is now
void vulkan14_renderer::update_scene_records()
{
	auto &scene{m_context->scene};
	if (EditorModeFlag || (m_nodestateversion != scene::node_state_version))
	{
		// the editor moves and resizes model instances in place, events show and hide them: the instance records are out of date
		++m_instancerecordsversion;
		m_nodestateversion = scene::node_state_version;
	}
	// the skinned submodels worked out by the walks of the last frame go to the geometry, before the walks of this one
	gfx::skin_cache::instance().flush(m_framestamp);
	// what the maps of the occlusion of the sky were given, copied to them
	scene.skyocclusion.flush(m_commands);
	// and the map of the haze of the snow, laid out with the weather block of the frame (update_weather())
	scene.snowwake.Flush(m_commands);
	// the drifts of the snow, from the maps as they are now and the weather block of the frame
	if (simulation::is_ready && (false == Global.gfx_skiprendering))
	{
		updateSnow();
	}
	// the sleeper records of tracks out of sight for a while, and the records of the models drawn on their own
	Expire_Indirect_Records();
	// scenery lamps which get shadows in this frame. their maps hold the scenery as of the version of the instance records
	if (simulation::is_ready && (false == Global.gfx_skiprendering))
	{
		scene.lamps.update_lamps(m_locallights.lights(), Global.pCamera.Pos, m_instancerecordsversion, m_framestamp);
	}
}

// the parts of the scene which keep something of every frame begin a new one
void vulkan14_renderer::begin_scene_frame(std::uint32_t const slot, std::uint64_t const value)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if (scene.cull.ready)
	{
		// the cullings share what they need of the frame
		scene.cull.main.begin_frame(slot, value, ctx.completed());
	}
	scene.lamps.begin_frame(m_commands, value);
	scene.cabprobe.begin_frame(value);
	scene.skyocclusion.begin_frame(value);
	scene.snowwake.BeginFrame(value, slot);
	scene.snowCells.BeginFrame(value);
	if (scene.terrain)
	{
		// textures of new heightmap terrain layers go to the arrays the terrain shader reads them from
		scene.terrain->begin_frame(m_commands, value);
		scene.terrain->update();
	}
}

bool vulkan14_renderer::Render()
{
	if (!m_context || m_context->devicelost)
	{
		return false;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const slot{static_cast<std::uint32_t>(ctx.framecount % ctx.frames.size())};
	auto &frame{ctx.frames[slot]};
	// the walkers of a frame which didn't get to its end
	join_walks();
	drop_ray_scene();

	Timer::subsystem.gfx_total.start();

	// the render thread is done with the frame before: the queue, the swapchains and the frames are the main thread's again. with
	// the frame generation it may still be presenting it, the queue and the swapchains are waited for before the windows are acquired
	auto const latepresent{m_generated > 0};
	if (latepresent)
	{
		ctx.wait_submitted();
	}
	else if (auto const *failure{ctx.drain()})
	{
		report_device_lost(failure);
		return false;
	}
	// reflex: the simulation of the frame is over, the frame is made
	if (false == ctx.windows.empty())
	{
		ctx.windows.front()->latency_marker(ctx.framecount + 1, VK_LATENCY_MARKER_SIMULATION_END_NV);
	}
	sync_upscalers();
	if (ctx.frameSkipped.exchange(false) && scene.raytracing)
	{
		// the structures of a frame left out were never built, and mustn't be taken for built ones (or updated)
		scene.raytracing->clear(ctx.timelinevalue);
	}

	if (false == reuse_frame(slot))
	{
		return false;
	}
	ctx.ring.begin_frame(slot);
	// a ring a frame before had no room in is larger from now on; its descriptors are written again
	auto const drawsGrown{scene.draws.ring.Grow(ctx.memory, ctx.deletions, ctx.timelinevalue)};
	auto const instancesGrown{scene.instances.ring.Grow(ctx.memory, ctx.deletions, ctx.timelinevalue)};
	scene.pass_sets_stale = scene.pass_sets_stale || drawsGrown || instancesGrown;
	scene.draws.ring.begin_frame(slot);
	scene.instances.ring.begin_frame(slot);
	// the parts of the rings the main renderer places its draws in, and their windows, anew
	m_draw->draws_cache.reset(&scene.draws.ring, vk14::draw_ring_part);
	m_draw->instances_cache.reset(&scene.instances.ring, vk14::instance_ring_part);
	m_draw->draws_window = {};
	m_draw->instances_window = {};
	m_draw->instances_lost = false;
	// the draws which aren't instanced read the identity at the start of the window from the first draw of the frame on
	open_instance_window();
	collect_lamp_queries(slot);

	// the calls of the frame are kept, recorded into the command buffers once the frame is done
	frame.upload_stream.clear();
	frame.commands.clear();
	frame.compute_stream.clear();
	auto const value{ctx.timelinevalue + 1};
	ctx.uploads.begin_frame(&frame.upload_stream, value);
	ctx.slot = slot;
	ctx.commands = &frame.commands;
	m_commands = ctx.commands;
	begin_scene_frame(slot, value);
	// the copies of the light buffer were in the part of the ring of another frame
	m_lightheaders.clear();
	take_ready_textures();

	// the frame generation of dlss: the images of the main window for the frames it makes, where the scene is drawn with dlss. the
	// frames it can make are known once the windows are acquired; till then the frame is made for all of them
	auto const generating{(m_generated > 0) && simulation::is_ready && (false == Global.gfx_skiprendering) && generationActive() && (false == m_viewports.empty()) &&
	                      (m_viewports.front().window == 0) && (m_viewports.front().output_width > 0) && (ctx.scene.generation.unusable == VK_FORMAT_UNDEFINED)};
	m_generatedframe = (generating ? std::min(m_generated, ctx.windows.front()->generated_room()) : 0);
	m_generationinputs = false;
	// with the frame generation the render thread may still be presenting the frame before, spaced over the time of a frame: the
	// windows are acquired once the scene is recorded, after it's done
	if ((false == latepresent) && (false == acquire_windows(slot, generating)))
	{
		return false;
	}

	frame.number = ctx.framecount;
	ctx.passes.begin_frame(m_commands, slot, ctx.framecount);
	// the passes of the sky and the weather go to the compute queue once the images of the scene are in their layouts (cleared by the
	// graphics queue below the first time) and the noises of the clouds are made (their mipmaps are blitted, which the compute queue
	// can't do)
#ifdef __APPLE__
	metalfxFrame = false;
	metalfxInterpolationFrame = false;
#endif
	m_asyncframe = ctx.async_compute && scene.images_ready && scene.weather.noise_made && simulation::is_ready && (false == Global.gfx_skiprendering);

	clear_standins();
	// the set of the ray tracing of the frame has a structure to read from its first frame on
	if (scene.raytracing)
	{
		scene.raytracing->begin_frame(m_commands, slot, value);
	}
	// the block of the weather and the scene for the compute passes before the first pass of the scene
	m_draw->scene_offset = 0;
	m_draw->light_offset = 0;
	m_draw->cluster_offset = 0;
	upload_scene_block();
	upload_weather_block();

	// fetch simulation data
	if (simulation::is_ready)
	{
		take_simulation(slot);
	}
	else
	{
		forget_scenery();
	}
	update_scene_records();
	m_renderpass.draw_mode = rendermode::none;
	// the vehicles which moved in the last frame (motion blur)
	m_vehiclesmoved = m_vehiclesmoving;
	m_vehiclesmoving = false;
	m_renderpass.draw_stats = debug_stats();
	m_draw->draws = 0;

	if (vrBackend)
	{
		// the poses of the headset and of the controllers the frame is drawn for (it waits for the compositor)
		vrBackend->begin_frame();
	}
	auto const drawscene{simulation::is_ready && (false == Global.gfx_skiprendering)};
	if (drawscene)
	{
		followWindowSize();
		render_scene();
		pick_scene();
	}
	m_pickcontrolswanted = false;
	m_picknodewanted = false;

	// the user interface after the scene, as in the opengl renderer: imgui makes its frame, the images it asks for are uploaded in
	// this frame
	Timer::subsystem.gfx_gui.start();
	draw_debug_ui();
	Application.render_ui();
	Timer::subsystem.gfx_gui.stop();

	if (latepresent)
	{
		if (auto const *failure{ctx.drain()})
		{
			report_device_lost(failure);
			return false;
		}
		if (false == acquire_windows(slot, generating))
		{
			return false;
		}
	}

	// the windows: the image of their viewport, the user interface over the main one. what's left of the frame waits for the compute
	// queue, where the scene wasn't drawn
	split_frame();
	render_windows(drawscene, value);
	if (drawscene)
	{
		copy_viewport_screenshot(value);
		copyVrImages();
	}
	// nothing is left to the walkers when the frame is handed over
	join_walks();
	ctx.passes.end_frame();
	if (false == submit_frame(slot, value))
	{
		return false;
	}

	m_laststats = m_colorpass.draw_stats;
	++m_framestamp;
	Timer::subsystem.gfx_total.stop();
	return true;
}

bool vulkan14_renderer::make_viewport_targets(std::size_t const Index)
{
	if (m_context == nullptr)
	{
		return false;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if (scene.targets.size() < m_viewports.size())
	{
		scene.targets.resize(m_viewports.size());
	}
	auto const &viewport{m_viewports[Index]};
	auto &targets{scene.targets[Index]};
	auto const srgb{false == Global.gfx_shadergamma};
	auto const *history{targets.taa_history[0].get()};
	auto const *upscaled{targets.dlss_output.get()};
	auto const *reflections{targets.ssr_history.get()};
	if (auto const dlss{viewport.main && upscalerActive() && (viewport.output_width > 0) && (viewport.output_height > 0)}; false == make_targets(ctx.memory, ctx.deletions, ctx.uploads.current_value(), scene.formats_count, ctx.device.caps().limits.framebufferColorSampleCounts & ctx.device.caps().limits.framebufferDepthSampleCounts, scene.bloom_format,
	                          scene.history_format, targets, viewport.width, viewport.height, viewport.output_width, viewport.output_height, srgb, viewport.main && Global.gfx_taa(),
	                          screenEffectsView(viewport) && (false == Global.gfx_skippipeline) && ((Global.gfx_ssr > 0) || (m_raytracingon && scene.raytracing)), dlss))
	{
		return false;
	}
	if (viewport.main && ((targets.taa_history[0].get() != history) || (targets.dlss_output.get() != upscaled)))
	{
		// new images of the history, nothing in them yet
		m_taa.reset();
		m_dlssreset = true;
	}
	if (targets.ssr_history.get() != reflections)
	{
		m_ssr.reset();
	}
	return true;
}

bool vulkan14_renderer::planUpscaler(glm::ivec2 const &Output, glm::ivec2 &Render)
{
	auto &ctx{*m_context};
	if (ctx.fsr.Available())
	{
		return ctx.fsr.Plan(Output, Global.gfxFsrNative ? 1.f : Global.gfx_buffer_scale, Render, &ctx.deletions, ctx.uploads.current_value());
	}
#ifdef __APPLE__
	if (ctx.metalfx.Available())
	{
		return ctx.metalfx.Plan(Output, Global.gfx_buffer_scale, Render);
	}
#endif
	return ctx.dlss.plan(Output, Global.gfx_dlss_native ? 1.f : Global.gfx_buffer_scale, Render);
}

bool vulkan14_renderer::upscalerUsable() const
{
	auto const &ctx{*m_context};
#ifdef __APPLE__
	if (ctx.metalfx.Available())
	{
		return false == ctx.metalfx.Failed();
	}
#endif
	if (ctx.fsr.Available())
	{
		return false == ctx.fsr.Failed();
	}
	return ctx.dlss.available() && (false == ctx.dlss.failed());
}

void vulkan14_renderer::followWindowSize()
{
	// the eyes of the headset have the size it asks for, a main window with a projection of its own the one of its settings
	if ((false == sizedByWindow) || m_viewports.empty() || (m_viewports.front().proj_type != viewport_config::vp_type::normal))
	{
		return;
	}
	// a minimized window has no size
	auto const window{((Global.fb_size.x > 0) && (Global.fb_size.y > 0)) ? Global.fb_size : glm::ivec2{0}};
	if (false == windowSize.Settled(window, followedWindow, std::chrono::steady_clock::now()))
	{
		return;
	}
	followedWindow = window;
	auto &main{m_viewports.front()};
	auto const before{main};
	auto const upscaled{main.output_width > 0};
	auto render{Global.gfx_buffer_size()};
	// an upscaler which failed stays off, the scene is stretched to the window
	auto const planned{upscaled && upscalerUsable()};
	if (planned && (false == planUpscaler(window, render)))
	{
		vk14::log_info(std::format("the upscaler can't take the window of {}x{}, the scene stays at {}x{}", window.x, window.y, main.width, main.height));
		return;
	}
	main.width = render.x;
	main.height = render.y;
	main.output_width = (upscaled ? window.x : 0);
	main.output_height = (upscaled ? window.y : 0);
	if (false == make_viewport_targets(0))
	{
		// no memory for them: as it was, until the window has another size
		main = before;
		if (planned)
		{
			planUpscaler({before.output_width, before.output_height}, render);
		}
		return;
	}
	if (upscaled)
	{
		m_dlssrender = render;
		m_dlssoutput = window;
	}
	Global.gfx_framebuffer_width = main.width;
	Global.gfx_framebuffer_height = main.height;
	WriteLog(std::format("main window size: {}x{}, drawn at {}x{}", window.x, window.y, main.width, main.height));
}

void vulkan14_renderer::render_scene()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	// the water on the windscreens of the cab: a step of its simulation once a frame, before the passes which draw the glasses
	scene.water.update(Timer::GetDeltaTime());
	// the drops and the rivulets of the glasses with rain, for the time the block of the scene gets (scene_ubs.time)
	// (the drops a cell may hold: as many as the glass is wet, a little more, since it's the wetness of the frame before)
	// (none for a cab without a glass of the rain)
	scene.water.update_rain_cells(static_cast<float>(Timer::GetTime()), ((m_glasswet > 0.001) && scene.water.wants_rain_cells()) ? static_cast<float>(std::min(m_glasswet + 0.01, 1.0)) : 0.f);
	if (scene.targets.size() < m_viewports.size())
	{
		scene.targets.resize(m_viewports.size());
	}
	for (std::size_t i = 0; i < m_viewports.size(); ++i)
	{
		if (auto const &viewport{m_viewports[i]}; (false == viewport.eye()) && (viewport.window < ctx.windows.size()) && ctx.windows[viewport.window]->minimized())
		{
			// nothing of it is shown, and a window without a size has no projection to draw with
			continue;
		}
		if (false == make_viewport_targets(i))
		{
			continue;
		}
		if (auto &targets{scene.targets[i]}; targets.ssr_history && (false == targets.ssr_cleared))
		{
			// the pass sets hold the history from now on, it's read (by none of the pixels) before the first frame goes to it
			targets.ssr_cleared = true;
			auto &image{*targets.ssr_history};
			ctx.passes.begin_pass("reflection history", {vk14::use_of(image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT)});
			VkClearColorValue const black{{0.f, 0.f, 0.f, 0.f}};
			VkImageSubresourceRange const subresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, image.desc().mips, 0, 1};
			m_commands->clear_color_image(image.handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &black, 1, &subresourceRange);
			vk14::barriers(m_commands, {vk14::use_of(image, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
			ctx.passes.end_pass();
		}
		render_viewport(i);
	}
	// the passes given to the walkers are done before the frame goes on (they were walked at the same time as the viewports)
	join_walks();
	// the build of the walker goes to the gpu with the frame
	m_rtbuild = nullptr;
	m_helpedgroups = ctx.helped.exchange(0);
	m_current_viewport = (m_viewports.empty() ? nullptr : &m_viewports.front());
}

// the passes of the walk

void vulkan14_renderer::start_draws(vk14::target_formats const &Targets, int const Width, int const Height, vk14::pass_set_kind const Set, bool const Shadows)
{
	auto &draw{*m_draw};
	draw.commands = m_commands;
	draw.targets = &Targets;
	draw.extent = {static_cast<std::uint32_t>(Width), static_cast<std::uint32_t>(Height)};
	draw.set = Set;
	draw.shadows = Shadows;
	draw.rendering = true;
	draw.set_dirty = true;
	draw.textures_dirty = true;
	draw.pipeline = VK_NULL_HANDLE;
	draw.vertices = VK_NULL_HANDLE;
	draw.userdata = VK_NULL_HANDLE;
	draw.indices = VK_NULL_HANDLE;
	draw.topology = VK_PRIMITIVE_TOPOLOGY_MAX_ENUM;
	draw.cull = VK_CULL_MODE_FLAG_BITS_MAX_ENUM;
	draw.depthtest = -1;
	draw.depthwrite = -1;
	draw.depthBias = -1;
	draw.decal = false;
	draw.biasHeld = false;
	draw.pushed_draw = ~0u;
	draw.block = ~0u;
	draw.cullface = true;
	draw.twosided = false;
	draw.glare = false;
	draw.additive = false;
	draw.depthmask_off = false;
	vk14::set_draw_state(draw.commands, draw.extent);
	// the faces counter-clockwise in the window of opengl are clockwise in the framebuffer of vulkan, which counts its rows the
	// other way (with the same memory of the images, decision K8)
	draw.commands->set_front_face(VK_FRONT_FACE_CLOCKWISE);
}

void vulkan14_renderer::end_draws()
{
	auto &draw{*m_draw};
	draw.rendering = false;
	draw.program = nullptr;
	draw.resume.valid = false;
	draw.cull_sets = nullptr;
}

void vulkan14_renderer::upload_scene_block()
{
	auto &ctx{*m_context};
	auto const slice{ctx.ring.allocate(sizeof(gl::scene_ubs), ctx.device.caps().limits.minUniformBufferOffsetAlignment)};
	if (false == bool(slice))
	{
		return;
	}
	std::memcpy(slice.data, &scene_ubs, sizeof(gl::scene_ubs));
	m_draw->scene_offset = static_cast<std::uint32_t>(slice.offset);
	m_draw->set_dirty = true;
}

void vulkan14_renderer::upload_light_header()
{
	// the header with the lights in use: what changes between the draws (the sun in tunnels, the ambient light of the cab) goes
	// with a copy of the lights, the shaders read the buffer whole
	auto &ctx{*m_context};
	// the lights stay the same between the calls of update_lights(): a header with the sun given already goes again
	void const *header{&light_data};
	for (auto const &[copy, offset] : m_lightheaders)
	{
		if (0 == std::memcmp(copy.data(), header, copy.size()))
		{
			if (m_draw && (m_draw->light_offset != offset))
			{
				m_draw->light_offset = offset;
				m_draw->set_dirty = true;
			}
			return;
		}
	}
	auto const size{offsetof(gl::light_data, lights) + sizeof(gl::light_element) * std::max<std::uint32_t>(m_lightcount, 1)};
	auto const slice{ctx.ring.allocate(size, ctx.device.caps().limits.minStorageBufferOffsetAlignment)};
	if (false == bool(slice))
	{
		return;
	}
	std::memcpy(slice.data, &light_data, size);
	if (m_lightheaders.size() < 32)
	{
		auto &[copy, offset]{m_lightheaders.emplace_back()};
		std::memcpy(copy.data(), header, copy.size());
		offset = static_cast<std::uint32_t>(slice.offset);
	}
	if (m_draw)
	{
		m_draw->light_offset = static_cast<std::uint32_t>(slice.offset);
		m_draw->set_dirty = true;
	}
}

void vulkan14_renderer::setup_matrices()
{
	OpenGLMatrices.mode(GL_PROJECTION);
	OpenGLMatrices.load_matrix(m_renderpass.pass_camera.projection());
	// trim modelview matrix just to rotation, since rendering is done in camera-centric world space
	OpenGLMatrices.mode(GL_MODELVIEW);
	OpenGLMatrices.load_matrix(glm::mat4{glm::mat3{m_renderpass.pass_camera.modelview()}});
}

void vulkan14_renderer::setup_shadow_matrices()
{
	if (false == Global.gfx_shadowmap_enabled)
	{
		return;
	}
	for (std::size_t idx = 0; idx < m_shadowpass.size(); ++idx)
	{
		glm::mat4 depthproj = m_shadowpass[idx].pass_camera.projection();
		// NOTE: we strip transformations from camera projections to remove jitter that occurs
		// with large (and unneded as we only need the offset) transformations back and forth
		auto const depthcam{glm::mat3{m_shadowpass[idx].pass_camera.modelview()}};
		auto const worldcam{glm::mat3{m_renderpass.pass_camera.modelview()}};
		scene_ubs.lightview[idx] = coordmove * depthproj * glm::translate(glm::mat4{depthcam}, glm::vec3{m_renderpass.pass_camera.position() - m_shadowpass[idx].pass_camera.position()}) * glm::mat4{glm::inverse(worldcam)};
	}
}

// how far a pass draws the scene, for the share of the range of its viewport. it's in metres with the distance factor in it, not to be
// multiplied by it again
float vulkan14_renderer::passRange(rendermode const Mode, float const Viewrange)
{
	using enum rendermode;
	switch (Mode)
	{
	case color:
		return Global.BaseDrawRange * Global.fDistanceFactor * Viewrange;
	case shadows:
		return Global.shadowtune.range;
	case reflections:
		return Global.BaseDrawRange * Global.fDistanceFactor * Viewrange;
	case pickcontrols:
		return 50.f;
	case pickscenery:
		return Global.BaseDrawRange * Global.fDistanceFactor * Viewrange * 0.5f;
	default:
		return 0.f;
	}
}

// the view of a pass being set up
struct vulkan14_renderer::pass_view
{
	glm::dmat4 matrix{1.0};
	glm::mat4 frustumtest;
	// the sides of a cascade of the sun shadows (cFrustum::sides())
	std::vector<glm::vec4> castersides;
};

// the main viewport of the editor in the orthographic view replaces the perspective projection
void vulkan14_renderer::orthoProjection(viewport_config const &Viewport, float const Zfar, glm::mat4 &Projection, glm::mat4 &Frustum)
{
	if (false == (EditorModeFlag && Global.EditorOrtho && Viewport.main))
	{
		return;
	}
	auto const height{Global.EditorOrthoExtent};
	auto const width{height * Global.window_size.x / std::max(1.f, static_cast<float>(Global.window_size.y))};
	Projection = ortho_projection(-width, width, -height, height, -Zfar, Zfar);
	Frustum = ortho_frustumtest_projection(-width, width, -height, height, -Zfar, Zfar);
}

// the camera of a colour pass: the view of the viewport, its range and its projection
void vulkan14_renderer::setupColourView(viewport_config &Viewport, renderpass_config &Config, pass_view &View, float const Znear, float const Zfar, bool const Ignoredebug) const
{
	auto &camera = Config.pass_camera;
	if (((Viewport.proj_type == viewport_config::vp_type::normal) && Viewport.main) || (Viewport.eye() && (false == headsetRuns())))
	{
		float const fovy = glm::radians(Global.FieldOfView / Global.ZoomFactor);
		// setup virtual screen
		// a minimized window has no size: its projection would be made of nothing but NaN
		glm::vec2 screen_h = glm::vec2(glm::max(Global.window_size, glm::ivec2{1})) / 2.0f;
		float const dist = screen_h.y / glm::tan(fovy / 2.0f);
		Viewport.projection.pa = glm::vec3(-screen_h.x, -screen_h.y, -dist);
		Viewport.projection.pb = glm::vec3(screen_h.x, -screen_h.y, -dist);
		Viewport.projection.pc = glm::vec3(-screen_h.x, screen_h.y, -dist);
		Viewport.projection.pe = glm::vec3(0.0f, 0.0f, 0.0f);
	}
	setupVrEye(Viewport);
	if (Global.headtrack_conf.magic_window)
	{
		Viewport.projection.pe = Global.viewport_move;
	}
	TCamera const *cam = ((false == DebugCameraFlag) || (true == Ignoredebug)) ? &Global.pCamera : &Global.pDebugCamera;
	camera.position() = cam->Pos;
	cam->SetMatrix(View.matrix);
	if (!Global.headtrack_conf.magic_window || vrBackend)
	{
		camera.position() += Global.viewport_move * glm::mat3(View.matrix);
		View.matrix = glm::dmat4(glm::inverse(Global.viewport_rotate)) * View.matrix;
	}
	// optimization: don't bother drawing things completely blended with the background
	// but ensure at least 2 km range to account for signals and lights
	Config.draw_range = std::min(Config.draw_range, m_fogrange * 2);
	Config.draw_range = std::max(2000.f, Config.draw_range);
	auto zfar = (Zfar > 1.f ? Zfar : Config.draw_range * Zfar);
	auto const znearpart = (Znear > 0.f ? Znear * zfar : 0.1f * Global.ZoomFactor);
	auto const znear = (Znear > 1.f ? Znear : znearpart);
	if (EditorModeFlag && Viewport.main)
	{
		zfar = editor_track_view_range(zfar, true);
	}
	Config.znear = znear;
	Config.zfar = zfar;
	camera.projection() = perspective_projection(Viewport.projection, znear, zfar, View.frustumtest);
	orthoProjection(Viewport, zfar, camera.projection(), View.frustumtest);
}

// the light of the sun over the slices of the views of the viewports with shadows
void vulkan14_renderer::setupShadowView(renderpass_config &Config, pass_view &View, float const Znear, float const Zfar)
{
	auto &camera = Config.pass_camera;
	auto const zfar = (Zfar > 1.f ? Zfar : Zfar * Global.shadowtune.range * std::max(Zfar, Global.ZoomFactor * 0.5f));
	std::size_t bounding_viewports_count = 0;
	std::vector<glm::vec4> frustumchunkshapepoints;
	std::vector<glm::vec4> receivers;
	glm::dvec3 pass_camera{0.0};
	for (auto &conf : m_viewports)
	{
		if (!conf.shadow)
		{
			continue;
		}
		renderpass_config worldview;
		setup_pass(conf, worldview, rendermode::color, Znear, zfar, true);
		auto &points = worldview.pass_camera.frustum_points();
		frustumchunkshapepoints.insert(frustumchunkshapepoints.end(), points.begin(), points.end());
		// the view from the camera to the far end of the cascade, with the metres past it its map is read for (cascade_end)
		renderpass_config receiverview;
		setup_pass(conf, receiverview, rendermode::color, 0.f, zfar + static_cast<float>(gl::MAX_CASCADES), true);
		auto &receiverpoints = receiverview.pass_camera.frustum_points();
		receivers.insert(receivers.end(), receiverpoints.begin(), receiverpoints.end());
		pass_camera += worldview.pass_camera.position();
		bounding_viewports_count++;
	}
	pass_camera /= std::max<std::size_t>(bounding_viewports_count, 1);
	// ...a cascade fitted to the depth of the view (gfx.shadow.sdsm) covers the area of the pixels it takes, within the slice of the
	// view...
	auto quantizationstep{gfx::shadow_fit::fit_slice(frustumchunkshapepoints, m_shadowfitarea, gfx::shadow_fit::light_rotation(m_sunlight.direction), m_shadowslicesize)};
	// the slice the cascade is to hold, for the map of an earlier frame (gfx::shadow_fit::keep_cascade())
	m_shadowslice = frustumchunkshapepoints;
	m_shadowslicecamera = pass_camera;
	// ...modelview matrix: determine the centre of frustum chunk in world space...
	glm::vec3 frustumchunkmin;
	glm::vec3 frustumchunkmax;
	bounding_box(frustumchunkmin, frustumchunkmax, std::begin(frustumchunkshapepoints), std::end(frustumchunkshapepoints));
	auto const frustumchunkcentre = (frustumchunkmin + frustumchunkmax) * 0.5f;
	// ...cap the vertical angle to keep shadows from getting too long...
	auto const lightvector{gfx::shadow_fit::light_vector(m_sunlight.direction)};
	// ...place the light source at the calculated centre and setup world space light view matrix...
	camera.position() = pass_camera + glm::dvec3{frustumchunkcentre};
	View.matrix *= glm::lookAt(camera.position(), camera.position() + glm::dvec3{lightvector}, glm::dvec3{gfx::shadow_fit::light_up()});
	// ...projection matrix: calculate boundaries of the frustum chunk in light space...
	auto const lightviewmatrix = glm::translate(glm::mat4{glm::mat3{View.matrix}}, -frustumchunkcentre);
	for (auto &point : frustumchunkshapepoints)
	{
		point = lightviewmatrix * point;
	}
	bounding_box(frustumchunkmin, frustumchunkmax, std::begin(frustumchunkshapepoints), std::end(frustumchunkshapepoints));
	// quantize the frustum points and add some padding, to reduce shadow shimmer on scale changes
	auto const frustumchunkdepth{zfar - (Znear > 1.f ? Znear : 0.f)};
	if (quantizationstep <= 0.f)
	{
		quantizationstep = std::min(frustumchunkdepth, 50.f);
	}
	frustumchunkmin = quantizationstep * glm::floor(frustumchunkmin * (1.f / quantizationstep));
	frustumchunkmax = quantizationstep * glm::ceil(frustumchunkmax * (1.f / quantizationstep));
	m_shadowdrawnsize = std::max(frustumchunkmax.x - frustumchunkmin.x, frustumchunkmax.y - frustumchunkmin.y);
	// ...use the dimensions to set up light projection boundaries...
	camera.projection() = ortho_projection(frustumchunkmin.x, frustumchunkmax.x, frustumchunkmin.y, frustumchunkmax.y, frustumchunkmin.z - 500.f, frustumchunkmax.z + 500.f);
	View.frustumtest = ortho_frustumtest_projection(frustumchunkmin.x, frustumchunkmax.x, frustumchunkmin.y, frustumchunkmax.y, frustumchunkmin.z - 500.f, frustumchunkmax.z + 500.f);
	// ... and adjust the projection to sample complete shadow map texels
	auto const shadowbuffersize{static_cast<float>(m_context->scene.shadow_size)};
	auto shadowmaptexel = glm::vec2{camera.projection() * glm::mat4{View.matrix} * glm::vec4{0.f, 0.f, 0.f, 1.f}};
	shadowmaptexel *= shadowbuffersize * 0.5f;
	auto shadowmapadjustment = glm::round(shadowmaptexel) - shadowmaptexel;
	shadowmapadjustment /= shadowbuffersize * 0.5f;
	camera.projection() = glm::translate(glm::mat4{1.f}, glm::vec3{shadowmapadjustment, 0.f}) * camera.projection();
	// the casters whose shadows can't fall on that view are left out, with the map of an earlier frame kept only while they hold it
	m_shadowreceivers = std::move(receivers);
	m_shadowsidemargin = gfx::CasterMargin(m_shadowdrawnsize, shadowbuffersize);
	View.castersides = gfx::CasterSides(m_shadowreceivers, pass_camera, gfx::shadow_fit::light_rotation(m_sunlight.direction), m_shadowsidemargin, cFrustum::max_sides);
}

// the view of the picking: of the camera, or along the pointer of the controller of the headset
void vulkan14_renderer::setupPickView(viewport_config const &Viewport, renderpass_config &Config, pass_view &View, rendermode const Mode) const
{
	auto &camera = Config.pass_camera;
	camera.position() = Global.pCamera.Pos;
	Global.pCamera.SetMatrix(View.matrix);
	viewport_proj_config proj = Viewport.projection;
	float znear = 0.1f * Global.ZoomFactor;
	float zfar = Config.draw_range;
	if (EditorModeFlag && Viewport.main && Mode == rendermode::pickscenery)
	{
		zfar = editor_track_view_range(zfar, true);
	}
	if (headsetRuns())
	{
		// along the pointer of the controller
		auto const pick{gfx::VrPickView(vrBackend->get_pick_transform(), camera.position(), View.matrix)};
		znear = pick.znear;
		zfar = pick.zfar;
		proj = pick.projection;
	}
	camera.projection() = perspective_projection(proj, znear, zfar, View.frustumtest);
	orthoProjection(Viewport, zfar, camera.projection(), View.frustumtest);
}

// the view of a face of the environment map, or of the scenery gathered for the ray traced reflections
void vulkan14_renderer::setupReflectionView(renderpass_config &Config, pass_view &View) const
{
	auto &camera = Config.pass_camera;
	if (m_rtgather)
	{
		// the scenery for the ray traced reflections: around the camera of the colour pass in the axes of the world, the draws
		// going to the world around the camera; a box of the range of the rays stands for the frustum
		auto const raytracingRange{Global.gfx_raytracing_range};
		camera.position() = m_colorpass.pass_camera.position();
		// the frustum is tested in the world, the draws keep only the rotation of the view (none here)
		View.matrix = glm::translate(View.matrix, -camera.position());
		camera.projection() = ortho_projection(-raytracingRange, raytracingRange, -raytracingRange, raytracingRange, -raytracingRange, raytracingRange);
		View.frustumtest = ortho_frustumtest_projection(-raytracingRange, raytracingRange, -raytracingRange, raytracingRange, -raytracingRange, raytracingRange);
		Config.draw_range = raytracingRange;
		return;
	}
	// the faces of the map are drawn over a few frames. each is drawn from the place the camera was at
	// when the update began, so they fit together along the edges when the camera moves in the meantime
	camera.position() = m_environmentupdatelocation;
	std::array<glm::dvec3, 6> const cubefacetargetvectors{{{1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}}};
	std::array<glm::dvec3, 6> const cubefaceupvectors{{{0.0, -1.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, {0.0, -1.0, 0.0}, {0.0, -1.0, 0.0}}};
	auto const cubefaceindex = static_cast<std::size_t>(m_environmentcubetextureface);
	View.matrix *= glm::lookAt(camera.position(), camera.position() + cubefacetargetvectors[cubefaceindex], cubefaceupvectors[cubefaceindex]);
	float znear = 0.1f * Global.ZoomFactor;
	float zfar = Config.draw_range;
	viewport_proj_config proj({{-0.5f, -0.5f, -0.5f}, {0.5f, -0.5f, -0.5f}, {-0.5f, 0.5f, -0.5f}, {0.0f, 0.0f, 0.0f}});
	camera.projection() = perspective_projection(proj, znear, zfar, View.frustumtest);
}

// the camera of the pass, as opengl46_renderer::setup_pass() sets it up (without the vr and the cascades fitted to the depth)
void vulkan14_renderer::setup_pass(viewport_config &Viewport, renderpass_config &Config, rendermode const Mode, float const Znear, float const Zfar, bool const Ignoredebug)
{
	Config.draw_mode = Mode;

	if (false == simulation::is_ready)
	{
		return;
	}
	Config.draw_range = passRange(Mode, Viewport.draw_range);

	pass_view view;
	Config.viewport_camera.position() = Global.pCamera.Pos;

	switch (Mode)
	{
	case rendermode::color:
		setupColourView(Viewport, Config, view, Znear, Zfar, Ignoredebug);
		break;
	case rendermode::shadows:
		setupShadowView(Config, view, Znear, Zfar);
		break;
	case rendermode::pickcontrols:
	case rendermode::pickscenery:
		setupPickView(Viewport, Config, view, Mode);
		break;
	case rendermode::reflections:
		setupReflectionView(Config, view);
		break;
	default:
		break;
	}
	auto &camera = Config.pass_camera;
	camera.modelview() = view.matrix;
	camera.update_frustum(view.frustumtest, view.matrix);
	camera.set_frustum_sides(view.castersides);
}

// the colour pass of a viewport (opengl46_renderer::Render_pass(), rendermode::color)
// the frame goes to the queue in two submits from here on, the second waiting for the passes of the sky and the weather on the compute
// queue (the async compute); the first split counts
void vulkan14_renderer::split_frame()
{
	if (m_asyncframe && (m_main == nullptr) && (m_commands != nullptr))
	{
		m_commands->split();
	}
}

// the projection of the frame moved by a part of a pixel, for the temporal anti-aliasing or dlss
void vulkan14_renderer::begin_temporal(viewport_config const &vp, bool const dlss)
{
	// the frame generation takes the camera without the offset of the frame
	m_generationcamera.projection = m_renderpass.pass_camera.projection();
	m_generationcamera.view = glm::mat3{glm::dmat3{m_renderpass.pass_camera.modelview()}};
	m_generationcamera.position = glm::vec3{m_renderpass.pass_camera.position()};
	m_taa.set_phases(dlss ? upscalerJitterPhases() : 8);
	auto const *cab{((false == FreeFlyModeFlag) && Global.render_cab && (simulation::Train != nullptr)) ? simulation::Train->Dynamic() : nullptr};
	m_renderpass.pass_camera.projection() = m_taa.begin_frame(
	    m_renderpass.pass_camera.projection(), glm::dmat3{m_renderpass.pass_camera.modelview()}, m_renderpass.pass_camera.position(), cab, glm::ivec2{vp.width, vp.height});
	m_cabfuture = m_taa.cab_future();
}

// the time and the wind the trees and the plants of the scenery sway with, now and in the last frame
void vulkan14_renderer::set_scene_wind(viewport_config const &vp, bool const taa)
{
	scene_ubs.time = static_cast<float>(Timer::GetTime());
	// the wind swaying the trees of TreeGenX, the same in every pass of the frame (tree_sway.glsl), as
	// opengl46_renderer::setup_tree_wind() sets it: the time of the simulation wrapped where the sway begins anew
	// the wind of the simulation is in the local axes of the body, the trees sway in the world's
	scene_ubs.tree_wind = glm::vec4{Global.treegenx_wind ? glm::vec3{world_geometry::from_local(Global.pCamera.Pos, glm::dvec3{simulation::Environment.wind()})} : glm::vec3{0.f},
	                                static_cast<float>(std::fmod(Timer::GetTime(), static_cast<double>(trees::sway_period)))};
	// the velocities point to the last frame with the temporal anti-aliasing (temporalaa.h), where the trees swayed as its wind
	// took them; without it, or without a last frame, the sway gives no velocity
	scene_ubs.tree_wind_past = (taa && m_taa.history_valid()) ? m_treewindlast : scene_ubs.tree_wind;
	// the plants of the scenery in shades by their place (plant_shade.glsl)
	scene_ubs.vegetation = glm::vec4{Global.gfx_grass_light ? 1.f : 0.f, 0.f, 0.f, 0.f};
	scene_ubs.wind_gust = gl::WindGustPast(gl::WindGust(Global.gfxWindGusts, simulation::Environment.GustScroll()), (taa && m_taa.history_valid()) ? windGustLast : glm::vec4{-1.f});
	if (vp.main)
	{
		m_treewindlast = scene_ubs.tree_wind;
		windGustLast = scene_ubs.wind_gust;
	}
}

// the rain, the snow and the insects on the glasses of the vehicle, and what its wipers left of them
void vulkan14_renderer::set_glass_weather()
{
	auto &scene{m_context->scene};
	auto percipitation_intensity = static_cast<float>(glm::saturate(Global.Overcast - 1.));
	scene_ubs.rain_params.x = percipitation_intensity;
	scene_ubs.rain_params.y = static_cast<float>(glm::mix(15., 1., percipitation_intensity));
	scene_ubs.rain_params.z = (Global.Weather == "snow:" ? 1.f : 0.f); // flakes on the glass in place of the drops
	scene_ubs.rain_params.w = Global.AirTemperature; // how fast the flakes melt
	{
		// the air the drops on the glass are blown with: the wind as the particles drift with it, less the velocity of the
		// vehicle (V is along the front of the vehicle)
		glm::dvec3 air{world_geometry::from_local(Global.pCamera.Pos, glm::dvec3{simulation::Environment.wind()} * 0.5)};
		if (TDynamicObject const *owner = Global.pCamera.m_owner)
			air -= owner->VectorFront() * owner->Speed();
		scene_ubs.rain_wind = glm::vec4{glm::vec3{air}, 0.f};
	}
	// the wipers of the vehicle the camera is in, or of the train driven when the camera is outside it: the moments the blades
	// were at the ends of their sweep (the drops on the glass come back from then) are kept while the camera is away, so the glass
	// looks as the blades left it when it's back in the cab. they're forgotten only for another vehicle. the views from outside
	// (freefly, the views of the consist) put the camera at any vehicle of the train, one with an active cab of its own too: they
	// follow the train driven, so going round them doesn't wipe the insects and the memory of the blades
	TDynamicObject const *owner = FreeFlyModeFlag ? nullptr : Global.pCamera.m_owner;
	if ((owner == nullptr) || (owner->ActiveCab() == 0))
		owner = (simulation::Train != nullptr) ? simulation::Train->Dynamic() : nullptr;
	if (owner != m_wipervehicle)
	{
		m_wipervehicle = owner;
		m_glassinsects.Forget(scene_ubs);
	}
	// the insects the vehicle meets (mat_bugs_windscreen): none below 20 km/h, above it the more the faster, counted in seconds of
	// driving at 100 km/h. none in winter, and the rain or the snow washes them off: once it stops (and out of winter) the glass
	// gets them anew from none, and what the blades left of them before is forgotten
	// the glass meets the insects and the rain once a frame, not once a view (the views of a frame have its time)
	auto const glassstep{(scene_ubs.time != m_glasssteptime) ? Timer::GetDeltaTime() : 0.0};
	m_glasssteptime = scene_ubs.time;
	auto const insects{(Global.Season != "winter:") && (Global.Weather != "rain:") && (Global.Weather != "snow:")};
	m_glassinsects.Frame(scene_ubs, insects, (owner != nullptr) ? owner->Speed() : 0.0, (owner != nullptr) ? owner->VectorFront() : glm::dvec3{0.0}, glassstep);
	// the rain the glass meets (mat_rain_windscreen): counted in seconds of the heaviest rain standing still, more at speed (the
	// glass runs into it). the glass fills with it up to as many drops as it gets (a lighter rain only fills it more slowly) while
	// it rains, and is clear at once when it doesn't (the rain stopped, or the glass holds snow)
	{
		constexpr double fill_rate{0.3};      // per second of the heaviest rain: 95% full in 10 s (20 s at cloud cover 1.5)
		constexpr double fill_speed{1.5};     // at 100 km/h and more the glass meets x (1 + fill_speed) as much rain
		auto const dt{glassstep};
		auto const speed{(owner != nullptr) ? std::min(std::abs(owner->Speed()) * 3.6 / 100.0, 1.0) : 0.0};
		auto const meet{static_cast<double>(percipitation_intensity) * (1.0 + fill_speed * speed)};
		m_wiperrain += dt * meet;
		if ((percipitation_intensity > 0.f) && (Global.Weather == "rain:"))
			m_glasswet += (1.0 - m_glasswet) * (1.0 - std::exp(-fill_rate * dt * meet));
		else
			m_glasswet = 0.0;
		// w: the cells of the rain worked out in this frame (render_scene(), before the viewports), the glasses read them only then
		scene_ubs.rain_state = glm::vec4{static_cast<float>(m_wiperrain), static_cast<float>(m_glasswet), static_cast<float>(fill_rate), scene.water.rain_cells_valid() ? 1.f : 0.f};
	}
	// the masks of the wipers of the glasses of the cab of the train from the rubbers of the blades, seen from the place of the
	// driver (worked out again when the driver moves in the cab)
	if (m_wipermasks.Update(((false == FreeFlyModeFlag) && Global.render_cab && (simulation::Train != nullptr)) ? simulation::Train->Dynamic() : nullptr))
	{
		// the water of the glasses bakes the masks the materials read now
		scene.water.masks_changed();
	}
	if (owner != nullptr)
	{
		// the blades for the glasses: the rain where they went, their places, the moments they left their ends
		// the blades seen from the cab the crew is in, or the activated one when nobody is in the vehicle (as the insects take it)
		auto const maskcab{gfx::GlassInsects::Cab(owner->ActiveCab(), owner->OccupiedCab())};
		m_glassinsects.Blades(scene_ubs, owner->dWiperPos, owner->wiperDirection, maskcab, owner->WiperMaskChannels(maskcab != 0 ? maskcab : 1), static_cast<float>(m_wiperrain));
	}
	else
	{
		scene_ubs.wiper_pos = glm::vec4{0.};
	}
}

// the maps the colour pass of the view reads: the shadows of the sun and of the lamps, the reflections and the probe of the cab
void vulkan14_renderer::render_view_maps(viewport_config &vp)
{
	auto const &scene{m_context->scene};
	if (vp.main)
	{
		// the shadow maps of the lamps made since the last frame, before the passes read them
		ready_lamp_maps();
	}
	if (Global.gfx_shadowmap_enabled && vp.main && scene.shadow_map)
	{
		Timer::subsystem.gfx_shadows.start();
		m_renderpass.draw_stats = {};
		render_shadows(vp);
		m_renderpass = m_colorpass;
		Timer::subsystem.gfx_shadows.stop();
	}
	// the sun shadows went on at the same time as the passes of the sky and the weather on the compute queue; the passes from here on
	// read what they made (the reflections draw the sky)
	split_frame();
	if (Global.gfx_envmap_enabled && vp.main && scene.env_map)
	{
		m_renderpass.draw_stats = {};
		Timer::subsystem.gfx_reflections.start();
		if (render_reflections(vp))
		{
			m_renderpass = m_colorpass;
		}
		// the prefiltered map is made with every update of the environment map, or once the switch is turned on
		if (Global.gfx_envmap_ggx && m_environmentready && (false == scene.sky.ggx_ready))
		{
			prefilter_environment();
		}
		Timer::subsystem.gfx_reflections.stop();
	}
	// rough reflections read the prefiltered map with the environment map of the main view; the other views keep to the mipmaps
	m_envmap_bound = (sceneView(vp) && Global.gfx_envmap_enabled && scene.env_map && scene.sky.ggx_ready);
	if (vp.main)
	{
		// the shadow maps of the cab lamp, the scenery lamps and the headlights
		render_local_shadows();
		render_lamp_shadows();
		render_headlight_shadows();
		ready_lamp_maps();
		// the probe of the cab, which reads the map of the cab lamp
		render_cab_probe();
	}
}

// where the world is in the last frame, or by the movement of the camera, for the velocities of what is drawn
glm::mat4 vulkan14_renderer::world_future(bool const taa, glm::vec3 const &freecameramovement) const
{
	if (taa)
	{
		return m_taa.world_future();
	}
	if (auto const *vehicle{Global.pCamera.m_owner}; vehicle != nullptr)
	{
		glm::mat4 const mv{OpenGLMatrices.data(GL_MODELVIEW)};
		return glm::translate(mv, -glm::vec3(vehicle->get_future_movement())) * glm::inverse(mv);
	}
	if (freecameramovement != glm::vec3{0.f})
	{
		// with the temporal anti-aliasing the velocities to the last frame hold the movement of the camera already
		glm::mat4 const mv{OpenGLMatrices.data(GL_MODELVIEW)};
		return glm::translate(mv, -freecameramovement) * glm::inverse(mv);
	}
	return {};
}

// the clouds of the view and the fog volume, which take the lights of the clusters and the shadow map of the pass
void vulkan14_renderer::render_view_weather(viewport_config const &vp, bool const clustered)
{
	auto const &scene{m_context->scene};
	auto const fogtarget{glm::ivec2{vp.width, vp.height}};
	// the occlusion of the sky by the scenery, seen from the camera of the view
	scene.skyocclusion.setup_scene(scene_ubs, m_colorpass.pass_camera.position());
	// the dust on the poles and the fittings of the catenary, its noise placed by the camera of the view
	catenary_dust::setup_scene(scene_ubs, m_colorpass.pass_camera.position());
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	scene_ubs.inv_view = glm::inverse(glm::mat4{glm::mat3{m_colorpass.pass_camera.modelview()}});
	gl::set_camera_place(scene_ubs, m_colorpass.pass_camera.position());
	setup_shadow_matrices();
	upload_scene_block();
	if (clustered)
	{
		m_draw->cluster_offset = static_cast<std::uint32_t>(scene.clusters.params_offset);
	}
	if (screenEffectsView(vp))
	{
		render_weather_view(OpenGLMatrices.data(GL_PROJECTION), glm::mat4{m_colorpass.pass_camera.modelview()}, m_colorpass.pass_camera.position(), fogtarget, (m_cablamplit && clustered) ? m_cablamps : 0);
	}
	m_weatherstate.setup_pass(screenEffectsView(vp), fogtarget);
	upload_weather_block();
}

// the depth of the opaque scene before its colour, and what is made of it. true: the colour pass keeps it
bool vulkan14_renderer::prepare_scene_depth(std::size_t const Index, glm::mat4 const &future, bool const taa, bool const raytracing)
{
	auto const &vp{m_viewports[Index]};
	// the depth of the whole opaque scene before its colour, which the contact shadows need
	m_indirectcolourpending = false;
	sceneRecorded = false;
	m_aolighting = false;
	auto const contactshadows{contact_shadows_wanted(vp)};
	auto const reflections{m_ssrframe && (false == Global.bWireFrame)};
	// and the ambient occlusion in the light of the surfaces
	auto const aolighting{ao_lighting_wanted(vp)};
	auto const scenedepth{(Global.gfx_depthprepass_scene || contactshadows || reflections || aolighting) && vp.main && (false == Global.bWireFrame)};
	if (scenedepth)
	{
		render_scene_depth(Index, future);
		if (contactshadows)
		{
			setup_contact_shadows(Index);
		}
		if (reflections)
		{
			setup_screen_reflections(Index, taa, raytracing);
		}
		if (m_aolighting)
		{
			setup_ao_lighting();
		}
	}
	return scenedepth && m_keepprepassdepth && (false == m_prepassincomplete);
}

// the opaque parts of the cab, drawn before the scenery when no rain or snow falls
void vulkan14_renderer::render_early_cab()
{
	if (FreeFlyModeFlag || (Global.Overcast > 1.0f) || (false == Global.render_cab) || (simulation::Train == nullptr))
	{
		return;
	}
	model_ubs.future = m_cabfuture;
	auto const *vehicle{simulation::Train->Dynamic()};
	// the lamp lighting the shadows of the sun, unless it is a light of its own
	if ((vehicle->InteriorLightLevel > 0.f) && (false == m_cablamplit))
	{
		setup_shadow_color(glm::min(colors::white, m_shadowcolor + glm::vec4(vehicle->InteriorLight * vehicle->InteriorLightLevel, 1.f)));
	}
	Render_cab(vehicle, vehicle->InteriorLightLevel, false);
}

// the cab over the scenery and the weather
void vulkan14_renderer::render_cab_last(bool const taa)
{
	if (FreeFlyModeFlag || (false == Global.render_cab) || (simulation::Train == nullptr))
	{
		return;
	}
	model_ubs.future = m_cabfuture;
	auto *vehicle{simulation::Train->Dynamic()};
	if ((vehicle->InteriorLightLevel > 0.f) && (false == m_cablamplit))
	{
		setup_shadow_color(glm::min(colors::white, m_shadowcolor + glm::vec4(vehicle->InteriorLight * vehicle->InteriorLightLevel, 1.f)));
	}
	if (Global.Overcast > 1.0f)
	{
		// with active precipitation draw the opaque cab parts here to mask rain/snow placed 'inside' the cab
		walk_blending(false);
		Render_cab(vehicle, vehicle->InteriorLightLevel, false);
		Render_interior(false);
		walk_blending(true);
		Render_interior(true);
	}
	Render_cab(vehicle, vehicle->InteriorLightLevel, true);
	setup_shadow_color(m_shadowcolor);
	if (Global.Overcast > 1.0f)
	{
		// with the cab in place we can (finally) safely draw translucent part of the occupied vehicle
		if (taa)
		{
			// the vehicle adds its own motion to the view of the world (the cab future has it already)
			model_ubs.future = m_taa.world_future();
		}
		Render_Alpha(vehicle);
	}
}

// what stands and flies over the ground drawn, and the controllers of the headset
void vulkan14_renderer::render_ground_cover(viewport_config const &vp, glm::mat4 const &future)
{
	auto &ctx{*m_context};
	// the grass of the terrain, opaque, over the ground drawn
	if (sceneView(vp) && (false == Global.bWireFrame))
	{
		ctx.passes.begin_pass("grass");
		render_grass(future);
		ctx.passes.begin_pass("snow");
		renderSnow(future);
		renderInsectPlaces(future);
	}
	// the moths at the lamps, in every view which draws the scenery (as the swarms were models of it)
	renderMoths(future);
	// the controllers of the vr headset
	if (vrBackend)
	{
		Render_vr_models(vrBackend->get_render_models());
	}

}

// the depth the shading read is of the view drawn only
void vulkan14_renderer::forget_view_depth()
{
	if (m_contactshadows || m_ssractive || m_aolighting || m_cabprobelit)
	{
		// the depth they read is of this view only, and so is the probe of the cab
		m_contactshadows = false;
		m_ssractive = false;
		m_cabprobelit = false;
		scene_ubs.contact_shadow_params = glm::vec4{0.f};
		scene_ubs.contact_shadow_lamps = glm::vec4{0.f};
		scene_ubs.ao_params = glm::vec4{0.f};
		gfx::screen_reflections::clear(scene_ubs);
		gfx::cab_probe::clear_scene(scene_ubs);
	}
}

// the sky of the view, then the matrices and the probe of the cab for what is drawn over it
void vulkan14_renderer::render_view_sky(viewport_config const &vp)
{
	auto const &scene{m_context->scene};
	walk_blending(true);
	if (vp.eye())
	{
		scene_ubs.projection = gfx::ProjectionFromEye(OpenGLMatrices.data(GL_PROJECTION));
	}
	else
	{
		scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	}
	scene_ubs.inv_view = glm::inverse(glm::mat4{glm::mat3{m_colorpass.pass_camera.modelview()}});
	gl::set_camera_place(scene_ubs, m_colorpass.pass_camera.position());
	upload_scene_block();
	render_environment(&simulation::Environment);

	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	setup_shadow_matrices();
	upload_scene_block();

	// the probe of the cab, which the parts of the cab drawn in the colour pass of the main view read
	if (sceneView(vp))
	{
		scene.cabprobe.setup_scene(scene_ubs, cab_probe_vehicle(), m_colorpass.pass_camera.position(), glm::mat3{m_colorpass.pass_camera.modelview()});
		m_cabprobelit = (scene_ubs.cab_probe_box.w > 0.f);
		if (m_cabprobelit)
		{
			upload_scene_block();
		}
	}
}

// the screen space reflections: where the points the rays hit were in the image of the history. the ray traced ones fill in what
// they don't find, or go on their own without them
void vulkan14_renderer::begin_reflections(std::size_t const Index)
{
	auto const &vp{m_viewports[Index]};
	auto const &targets{m_context->scene.targets[Index]};
	m_ssrframe = (ssr_wanted(vp) || raytracing_wanted(vp)) && targets.ssr_history;
	if (m_ssrframe)
	{
		auto const *cab{((false == FreeFlyModeFlag) && Global.render_cab && (simulation::Train != nullptr)) ? simulation::Train->Dynamic() : nullptr};
		m_ssr.begin_frame(m_renderpass.pass_camera.projection(), glm::dmat3{m_renderpass.pass_camera.modelview()}, m_renderpass.pass_camera.position(), cab, glm::ivec2{vp.width, vp.height},
		                  static_cast<int>(targets.ssr_history->desc().mips));
	}
}

void vulkan14_renderer::render_viewport(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &vp{m_viewports[Index]};
	auto const &targets{scene.targets[Index]};
	auto const commands{m_commands};
	m_current_viewport = &vp;
	if (false == vp.main)
	{
		// the views other than the main one have no sun shadows to draw before what reads the sky and the weather
		split_frame();
	}

	setup_pass(vp, m_renderpass, rendermode::color);
	// the temporal anti-aliasing or dlss: the projection of the frame moved by a part of a pixel, the velocities pointed to the last
	// frame. dlss goes through more offsets the smaller the scene is drawn
	auto const dlss{vp.main && targets.dlss && targets.dlss_output && upscalerActive()};
	auto const taa{(vp.main && targets.taa && Global.gfx_taa()) || dlss};
	m_motionhistory = taa;
	m_cabfuture = glm::mat4{1.f};
	if (taa)
	{
		begin_temporal(vp, dlss);
	}
	begin_reflections(Index);
	m_colorpass = m_renderpass;

	set_scene_wind(vp, taa);
	set_glass_weather();
	// the stages after D: no contact shadows, no cascades fitted to the depth, no shadow maps of headlights
	scene_ubs.contact_shadow_params = glm::vec4{0.f};
	scene_ubs.contact_shadow_lamps = glm::vec4{0.f};
	scene_ubs.shadow_fit = glm::vec4{0.f};
	// the reflections: the ground below the horizon of the environment map, and the screen space ones set up for the colour pass of
	// the main view only. and how the water of the scenery is drawn (gfx.water.realistic, water_surface.glsl)
	scene_ubs.env_params = glm::vec4{Global.gfx_ambient_groundalbedo, (m_rtfoliage ? 0.f : 1.f), Global.gfx_interior_bounce, (Global.gfx_water_realistic ? 1.f : 0.f)};
	// what the tonemapping makes of the image, which the script screens drawn as displays undo
	scene_ubs.screen_display = gfx::exposure_settings::screen_display();
	scene_ubs.screen_white_balance = screen_white_balance();
	gfx::screen_reflections::clear(scene_ubs);

	render_view_maps(vp);
	// the scenery around the camera the reflections are traced through, before the passes which trace them. whether they are is
	// told once: the structures may be built by a walker from here on
	auto const raytracing{raytracing_wanted(vp)};
	if (raytracing)
	{
		render_ray_scene(vp);
	}

	// the camera with no vehicle of its own (freefly, the editor) blurs the world with its own movement, as a vehicle does with its
	// (rendering/common/freecameramotion.h)
	if (vp.main && (Global.pCamera.m_owner != nullptr))
		m_freecamera.reset();
	if (vp.main)
		freeCameraMovement = (Global.pCamera.m_owner == nullptr) ? m_freecamera.next_frame(Global.pCamera.Pos) : glm::vec3{0.f};
	// the right eye of a headset, drawn after the main viewport, takes the movement worked out for the left one
	auto const freecameramovement{sceneView(vp) ? freeCameraMovement : glm::vec3{0.f}};
	// the motion blurred only when something in the view moves (see opengl46_renderer::Render_pass()); the pass runs also for the
	// glasses which ask it (render_post())
	auto const motionblur{Global.gfx_postfx_motionblur_enabled && targets.motion &&
	                      (m_vehiclesmoved || (freecameramovement != glm::vec3{0.f}) ||
	                       ((Global.pCamera.m_owner != nullptr) && (Global.pCamera.m_owner->get_future_movement() != glm::dvec3{0.0})))};

	setup_matrices();
	m_renderpass.draw_stats = {};
	model_ubs.future = glm::mat4();
	auto const future{world_future(taa, freecameramovement)};

	// the light clusters of the viewport (the buffers of the grid are taken by each viewport in turn), and the lights of the pass
	auto const clusters{Global.gfx_lights_clustered || Global.gfx_lights_clusterheatmap};
	ctx.passes.begin_pass("clear, clusters, lights");
	if (clusters)
	{
		update_clusters(glm::ivec2{vp.width, vp.height});
	}
	auto const clustered{clusters && Global.gfx_lights_clustered && (scene.clusters.params.valid != 0)};
	update_lights(simulation::Lights, true, clustered);
	if (false == clustered)
	{
		// the lights of the view for the kernels of its clouds and its fog, which run before its rendering begins: without the clusters
		// update_lights() leaves the header to the first draw, and the kernels would read the one of an earlier pass
		upload_light_header();
	}
	ctx.passes.end_pass();

	render_view_weather(vp, clustered);

	// the ambient occlusion the shading may read (SCENE_AO_TEX) is in the layout it's read in from the first frame on
	if (targets.ssao_blur && (targets.ssao_blur->state.layout == VK_IMAGE_LAYOUT_UNDEFINED))
	{
		vk14::barriers(commands, {vk14::use_of(*targets.ssao_blur, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
	}
	// the colour of the scene: drawn to the images with the samples, resolved to the single ones
	auto const uses{colour_target_uses(targets)};
	ctx.passes.begin_pass("sky", uses);
	begin_colour_rendering(Index, true);
	// as in the opengl renderer, the shadow map and the environment map are those of the main view (and of both eyes of a vr headset)
	start_draws(targets.formats, static_cast<int>(targets.extent.width), static_cast<int>(targets.extent.height), sceneView(vp) ? vk14::pass_set_kind::set_colour : vk14::pass_set_kind::set_plain, false);
	upload_light_header();
	if (clustered)
	{
		m_draw->cluster_offset = static_cast<std::uint32_t>(scene.clusters.params_offset);
	}
	// what the headset doesn't show of an eye, before anything is drawn there
	renderVrMask(vp);

	render_view_sky(vp);

	auto const keepPrepassDepth{prepare_scene_depth(Index, future, taa, raytracing)};

	// opaque parts... what the prepass drew with the alpha test keeps its depth (draw_state::keepdepth)
	ctx.passes.begin_pass("colour, opaque");
	walk_blending(false);
	// without rain/snow we can render the cab early to limit the overdraw. the cab writes all of its depth, as in the rain and in the
	// opengl renderer: drawn first with the depth of the prepass kept, its alpha tested parts (the screens, the stickers, the lamps of
	// the desk) left no depth of their own, and the simplified desk of the outer model a few centimetres behind them came through
	m_draw->keepdepth = false;
	render_early_cab();
	setup_shadow_color(m_shadowcolor);
	model_ubs.future = future;
	m_draw->keepdepth = keepPrepassDepth;
	if (sceneRecorded)
	{
		// the walk its depth pass made and recorded
		replayScene();
	}
	else
	{
		walk_region(simulation::Region, false);
	}
	m_indirectcolourpending = false;
	m_draw->keepdepth = false;
	m_draw->prepassed = false;

	render_ground_cover(vp, future);

	// ...translucent parts
	ctx.passes.begin_pass("colour, translucent and cab");
	walk_blending(true);
	walk_region(simulation::Region, true);
	render_editor_overlay();
	// the depth drawn so far, which the particles of the gpu fade in front of
	m_particlesoft = (Global.gfx_particles_soft > 0.f) && ((Global.Smoke && Global.gfx_smoke_gpu && (false == simulation::Particles.sequence().empty())) || (Global.gfx_precipitation_gpu && (Global.Overcast > 1.f))) &&
	                 setup_particles_depth(Index);
	// particles
	render_particles();
	// precipitation; done at end, only before cab render
	render_precipitation();
	// cab render
	render_cab_last(taa);
	commands->end_rendering();
	end_draws();
	resolve_colour(Index);
	forget_view_depth();
	// the images resolved and drawn are read by the post-processing
	m_colorpass.draw_stats = m_renderpass.draw_stats;
	// the depth of the finished view, which the cascades of the sun shadows of the next frames are fitted to (gfx.shadow.sdsm)
	measure_shadow_fit(Index);

	render_post(Index, motionblur);
}

// the depth pyramid by which the clouds and the fog of the next frame leave out what the scenery hid (gfx.weather.occlusion), made of
// the depth of the scene of the main view, without the gpu culling: with it the occlusion test of the instances makes the pyramid
void vulkan14_renderer::build_weather_pyramid(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const &targets{scene.targets[Index]};
	if ((false == Global.gfx_weather_occlusion) || (Global.gfx_gpucull != 0) || (false == screenEffectsView(m_viewports[Index])) || (false == bool(targets.scene_depth)))
	{
		return;
	}
	auto &hiz{scene.cull.hiz};
	if ((false == hiz.ready()) && (false == m_weatherpyramidtried))
	{
		m_weatherpyramidtried = true;
		if (false == hiz.init(ctx.device.handle(), ctx.pipelines, ctx.shaders, scene.pass_layout))
		{
			ErrorLog("vulkan: the clouds and the fog are worked out behind the scenery too, its depth pyramid can't be made (gfx.weather.occlusion)");
		}
	}
	auto const &extent{targets.scene_depth->desc().extent};
	if (hiz.build(m_commands, ctx.device.handle(), ctx.memory, ctx.deletions, ctx.uploads.current_value(), targets.scene_depth->view(), ctx.sampling.clamp_nearest, static_cast<int>(extent.width), static_cast<int>(extent.height)))
	{
		hiz.made_in(ctx.framecount, OpenGLMatrices.data(GL_PROJECTION) * glm::mat4{glm::mat3{OpenGLMatrices.data(GL_MODELVIEW)}});
	}
	else
	{
		hiz.made_in(vk14::hiz_pyramid::no_frame, glm::mat4{1.f});
	}
}

// the depth of the whole opaque scene of the colour pass, before its colour (opengl46_renderer::Render_Scene_Depth()): the same walk
// as the colour pass makes (the cab drawn early, then the region; the walk of the region recorded for the colour pass with
// gfx.depthprepass.replay, replayScene()) with the programs of the depth prepass, the depth a little farther than the surface, so the colour pass which tests and writes
// its depth as usual passes where it's the same surface. the rendering of the colour is ended for it and begun again after it;
// the depth is resolved or copied for the contact shadows
void vulkan14_renderer::render_scene_depth(std::size_t const Index, glm::mat4 const &Future)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &targets{scene.targets[Index]};
	auto &draw{*m_draw};
	auto const commands{m_commands};
	auto const msaa{targets.samples != VK_SAMPLE_COUNT_1_BIT};
	// the depth copied apart from the one the colour pass goes on with, for the contact shadows, the screen space reflections and the
	// ambient occlusion in the light of the surfaces
	auto const aolighting{ao_lighting_wanted(m_viewports[Index])};
	auto const contact{contact_shadows_wanted(m_viewports[Index]) || m_ssrframe || aolighting};
	commands->end_rendering();
	// what the draws go on with
	auto const set{draw.set};
	auto const offsets{std::array<std::uint32_t, 4>{draw.scene_offset, draw.light_offset, draw.cluster_offset, draw.weather_offset}};
	end_draws();

	if (contact && ((false == bool(targets.scene_depth)) || (targets.scene_depth->desc().extent.width != targets.extent.width) || (targets.scene_depth->desc().extent.height != targets.extent.height)))
	{
		// the depth is resolved apart from the one the colour pass draws to, which it tests and writes
		vk14::image_desc desc;
		desc.format = VK_FORMAT_D32_SFLOAT;
		desc.extent = {targets.extent.width, targets.extent.height, 1};
		desc.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
		if (targets.scene_depth)
		{
			ctx.deletions.push(ctx.uploads.current_value(), [old = std::move(targets.scene_depth)]() { /* the captured objects are released here */ });
		}
		targets.scene_depth = std::make_shared<vk14::image>();
		if (false == targets.scene_depth->create(ctx.memory, desc, "scene depth"))
		{
			targets.scene_depth.reset();
		}
	}
	auto &depthimage{msaa ? *targets.msaa_depth : *targets.depth};
	std::vector uses{vk14::use_of(depthimage, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)};
	// the first sample resolved to the depth of one sample, as the colour pass resolves it: the contact shadows copy it, the depth
	// pyramid of the gpu culling is made from it
	if (msaa)
	{
		uses.push_back(vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, resolve_depth_stage, resolve_depth_access));
	}
	ctx.passes.begin_pass("scene depth", uses);
	VkClearValue clear{};
	auto depth{attachment_info(depthimage.view(), VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, false, clear)};
	if (msaa)
	{
		depth.resolveMode = VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;
		depth.resolveImageView = targets.depth->view();
		depth.resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
	}
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, targets.extent};
	rendering.layerCount = 1;
	rendering.pDepthAttachment = &depth;
	commands->begin_rendering(&rendering);
	remember_rendering(rendering, uses);
	start_draws(targets.depth_formats, static_cast<int>(targets.extent.width), static_cast<int>(targets.extent.height), set, false);
	draw.scene_offset = offsets[0];
	draw.light_offset = offsets[1];
	draw.cluster_offset = offsets[2];
	draw.weather_offset = offsets[3];
	draw.depthpass = true;
	draw.depthskip = true;
	// what the prepass of this frame leaves out (keepdepth)
	m_prepassincomplete = false;
	m_prepassunready.clear();
	commands->set_depth_bias_enable(VK_TRUE);
	commands->set_depth_bias(-1.f, 0.f, -1.f);
	auto const colourstats{m_renderpass.draw_stats};
	m_renderpass.draw_stats = {};
	walk_blending(false);
	// the cab first, also in the rain: the colour pass draws it after the rain then (the rain inside it hidden), but with its depth here
	// nothing the cab hides is shaded by the opaque pass (in a station seen from the cab: about a third of the time of the opaque pass)
	if ((false == FreeFlyModeFlag) && Global.render_cab && simulation::Train)
	{
		// in the rain the colour pass draws the cab after the scene (render_viewport()): the walk recorded for it begins in the light
		// of before the cab, not in the one the cab leaves (walk_sunlight(), walk_ambient_restore())
		decltype(m_lightheaders)::value_type::first_type lightHeader;
		std::memcpy(lightHeader.data(), &light_data, lightHeader.size());
		auto const sunlight{m_sunlight};
		auto const cabAmbient{m_cabambient};
		model_ubs.future = m_cabfuture;
		auto const *vehicle{simulation::Train->Dynamic()};
		Render_cab(vehicle, vehicle->InteriorLightLevel, false);
		if (Global.Overcast > 1.0f)
		{
			std::memcpy(&light_data, lightHeader.data(), lightHeader.size());
			m_sunlight = sunlight;
			m_cabambient = cabAmbient;
			upload_light_header();
		}
	}
	model_ubs.future = Future;
	// the walk of the colour pass, recorded for it (replayScene())
	if (sceneReplay)
	{
		beginRecording();
	}
	walk_region(simulation::Region, false);
	if (sceneRecording)
	{
		endRecording();
	}
	m_renderpass.draw_stats = colourstats;
	commands->set_depth_bias_enable(VK_FALSE);
	draw.depthpass = false;
	draw.depthskip = true;
	commands->end_rendering();
	end_draws();
	if (contact && targets.scene_depth)
	{
		// the depth of one sample (resolved with more of them) copied apart from the one the colour pass goes on with
		vk14::barriers(commands, {vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT),
		                          vk14::use_of(*targets.scene_depth, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT)});
		VkImageCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_IMAGE_COPY_2;
		region.srcSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
		region.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
		region.extent = {targets.extent.width, targets.extent.height, 1};
		VkCopyImageInfo2 copy{};
		copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_INFO_2;
		copy.srcImage = targets.depth->handle();
		copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
		copy.dstImage = targets.scene_depth->handle();
		copy.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
		copy.regionCount = 1;
		copy.pRegions = &region;
		commands->copy_image2(&copy);
		vk14::barriers(commands, {vk14::use_of(*targets.scene_depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
		// the ambient occlusion of the depth, between the renderings (compute)
		if (aolighting)
		{
			m_aolighting = compute_ao_lighting(Index);
		}
		build_weather_pyramid(Index);
	}
	// the colour pass goes on where the sky left it
	vk14::barriers(commands, colour_target_uses(targets));
	begin_colour_rendering(Index, false);
	start_draws(targets.formats, static_cast<int>(targets.extent.width), static_cast<int>(targets.extent.height), set, false);
	draw.scene_offset = offsets[0];
	draw.light_offset = offsets[1];
	draw.cluster_offset = offsets[2];
	draw.weather_offset = offsets[3];
}

// the contact shadows read the depth of the scene drawn before the colour, which the main view has, and work out the distance
// of a surface from its depth the way a perspective projection with the far plane at infinity gives it (depth = near / w): not
// in the orthographic view of the editor (opengl46_renderer::Contact_Shadows_Wanted())
bool vulkan14_renderer::contact_shadows_wanted(viewport_config const &Viewport) const
{
	if ((Global.gfx_contactshadows <= 0) || (false == screenEffectsView(Viewport)) || Global.bWireFrame || Global.gfx_skippipeline)
	{
		return false;
	}
	auto const &projection{scene_ubs.projection};
	return (projection[2][3] != 0.f) && (projection[2][2] == 0.f) && (projection[3][2] > 0.f);
}

void vulkan14_renderer::setup_contact_shadows(std::size_t const Index)
{
	if (auto const &targets{m_context->scene.targets[Index]}; false == bool(targets.scene_depth))
	{
		return;
	}
	// steps of the ray towards the sun, of the rays towards lamps and headlights, and how many of those a pixel traces
	struct contact_level
	{
		float sunsteps;
		float lampsteps;
		float lamps;
	};
	static constexpr std::array<contact_level, 3> levels{{{8.f, 0.f, 0.f}, {12.f, 8.f, 2.f}, {16.f, 12.f, 4.f}}};
	auto const &level{levels[static_cast<std::size_t>(std::clamp(Global.gfx_contactshadows, 1, 3) - 1)]};
	scene_ubs.contact_shadow_params = glm::vec4{Global.gfx_contactshadows_length, Global.gfx_contactshadows_range, level.sunsteps, level.lampsteps};
	scene_ubs.contact_shadow_lamps = glm::vec4{level.lamps, 0.f, 0.f, 0.f};
	upload_scene_block();
	m_contactshadows = true;
}

// the screen space reflections of the main view trace the depth of the scene drawn before the colour and work out the distance of a
// surface from its depth as the contact shadows do: not in the orthographic view of the editor (opengl46_renderer::Ssr_View())
bool vulkan14_renderer::ssr_wanted(viewport_config const &Viewport) const
{
	if ((Global.gfx_ssr <= 0) || (false == screenEffectsView(Viewport)) || Global.bWireFrame || Global.gfx_skippipeline)
	{
		return false;
	}
	auto const &projection{m_renderpass.pass_camera.projection()};
	return (projection[2][3] != 0.f) && (projection[2][2] == 0.f) && (projection[3][2] > 0.f);
}

void vulkan14_renderer::setup_screen_reflections(std::size_t const Index, bool const Temporal, bool const Raytracing)
{
	if (auto const &targets{m_context->scene.targets[Index]}; (false == bool(targets.scene_depth)) || (false == bool(targets.ssr_history)))
	{
		return;
	}
	m_ssr.setup(scene_ubs, gfx::screen_reflections::steps(Global.gfx_ssr), Raytracing, Global.gfx_raytracing_range, Temporal);
	upload_scene_block();
	m_ssractive = true;
}

// the ray traced reflections, of the main view only (as the screen space ones, which they fill in)
bool vulkan14_renderer::raytracing_wanted(viewport_config const &Viewport) const
{
	// not while the set of the frame has no structure to trace through (ray_tracing::begin_frame() without memory for it)
	if ((false == m_raytracingon) || (false == bool(m_context->scene.raytracing)) || (false == m_context->scene.raytracing->traceable(m_context->slot)) || (false == screenEffectsView(Viewport)) || Global.bWireFrame ||
	    Global.gfx_skippipeline)
	{
		return false;
	}
	auto const &projection{m_renderpass.pass_camera.projection()};
	return (projection[2][3] != 0.f) && (projection[2][2] == 0.f) && (projection[3][2] > 0.f);
}

// the scenery around the camera for the ray traced reflections: the walk of the scene in its reflection mode (the sections, the models
// and the vehicles in their ranges, gfx.reflections.*) around the camera of the colour pass, noting the draws instead of making them,
// built into the acceleration structures of the frame. the vehicle of the cab is left out: from the inside of the cab it would be its
// own shell that the rays hit
void vulkan14_renderer::render_ray_scene(viewport_config &Viewport)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const skipvehicle{m_shadowskipvehicle};
	auto const cabvehicle{((false == FreeFlyModeFlag) && Global.render_cab && (simulation::Train != nullptr)) ? simulation::Train->Dynamic() : skipvehicle};
	auto const colourpass{m_renderpass};
	// the chunks of the heightmap terrain are told by their programs (mat_terrain.frag, mat_terrain_holes.frag)
	auto const program_of = [&scene](char const *Name) -> vk14::scene_program const * {
		auto const lookup{scene.materials.find(Name)};
		return (lookup != scene.materials.end() ? lookup->second.get() : nullptr);
	};
	m_rtterrain = {program_of("terrain"), program_of("terrain_holes")};
	m_rtgather = true;
	setup_pass(Viewport, m_renderpass, rendermode::reflections);
	setup_matrices();
	m_rtgather = false;
	auto const value{ctx.uploads.current_value()};
	auto const walker{walks_wanted()};
	if (walker)
	{
		// the walk and the build go to a walker, the build recorded to a stream spliced here
		if (m_rtbuildstreams.size() < ctx.frames.size())
		{
			m_rtbuildstreams.resize(ctx.frames.size());
		}
		auto &stream{m_rtbuildstreams[ctx.slot]};
		if (false == bool(stream))
		{
			stream = std::make_unique<vk14::command_stream>();
		}
		// the stream of the frame which used it last was recorded into its command buffers before the slot of the frame came back
		stream->clear();
		fork_walk(
		    [terrain = m_rtterrain, cabvehicle, build = stream.get(), value](vulkan14_renderer &Walker) {
			    Walker.m_rtterrain = terrain;
			    Walker.m_shadowskipvehicle = cabvehicle;
			    Walker.walk_ray_scene();
			    Walker.build_ray_scene(*build, value);
			    build->finish();
		    },
		    walk_kind::raytracing);
		ctx.passes.begin_pass("ray tracing scene");
		m_commands->splice(*stream);
		ctx.passes.end_pass();
		m_rtbuild = stream.get();
		m_rtbuildvalue = value;
	}
	else
	{
		m_shadowskipvehicle = cabvehicle;
		walk_ray_scene();
	}
	m_shadowskipvehicle = skipvehicle;
	m_renderpass = colourpass;
	setup_matrices();
	if (false == walker)
	{
		ctx.passes.begin_pass("ray tracing scene");
		build_ray_scene(*m_commands, value);
		ctx.passes.end_pass();
		m_rtwalkms += (m_rtwalklast - m_rtwalkms) * 0.05;
		m_rtbuildms += (m_rtbuildlast - m_rtbuildms) * 0.05;
	}
}

// the walk binds materials and notes the draws; nothing is recorded
void vulkan14_renderer::walk_ray_scene()
{
	auto const walkstart{std::chrono::steady_clock::now()};
	m_rtdraws.clear();
	m_rtinstances.clear();
	m_rtgather = true;
	auto &draw{*m_draw};
	auto const rendering{draw.rendering};
	draw.rendering = false;
	draw.blending = false;
	Render(simulation::Region);
	draw.rendering = rendering;
	m_rtgather = false;
	m_rtwalklast = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - walkstart).count();
}

// the structures of the draws noted. the ray tracing is used by one thread at a time: the main one, or the walker given its walk while
// the main thread doesn't touch it
void vulkan14_renderer::build_ray_scene(vk14::command_stream &Commands, std::uint64_t const Value)
{
	auto &ctx{*m_context};
	auto const buildstart{std::chrono::steady_clock::now()};
	ctx.scene.raytracing->build(&Commands, ctx.slot, Value, m_framestamp, m_rtdraws, ctx.images);
	m_rtbuildlast = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - buildstart).count();
}

// the build of a walker which failed, or of a frame which didn't get to its end, never reaches the gpu: the stream is emptied, and the
// bottom level structures go, as one made for it would be taken for a built one by the next frames
void vulkan14_renderer::drop_ray_scene()
{
	if (m_rtbuild == nullptr)
	{
		return;
	}
	m_rtbuild->clear();
	m_rtbuild->finish();
	m_rtbuild = nullptr;
	m_context->scene.raytracing->clear(m_rtbuildvalue);
}

namespace
{

bool rayTriangles(VkPrimitiveTopology const Topology)
{
	return (Topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST) || (Topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP) || (Topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN);
}

} // namespace

// the id of a texture of the material in the image table, 0: none (yet)
std::uint64_t vulkan14_renderer::rayImage(texture_handle const Texture)
{
	if (Texture == null_handle)
	{
		return 0;
	}
	// made by the background threads as the ones of the draws are (gfx.vulkan.asyncresources; made now without them): what the rays
	// hit goes without its texture till it's there, the frame doesn't wait for the files of everything within their range
	auto &texture{static_cast<vk14::vulkan14_texture &>(used_texture(Texture))};
	return ((texture.request_background() && (m_context->images.find(texture.get_id()) != nullptr)) ? texture.get_id() : 0);
}

void vulkan14_renderer::setRayTextures(vk14::ray_draw &Ray)
{
	auto const &draw{*m_draw};
	if ((draw.program != nullptr) && ((draw.program == m_rtterrain[0]) || (draw.program == m_rtterrain[1])))
	{
		// a chunk of the heightmap terrain: its layers blended by its weights (mat_terrain.glsl: weights0 1, weights1 2, the array of the
		// diffuse maps of the layers 3, the table 6, the placement param[2])
		Ray.terrain_weights[0] = rayImage(draw.textures[1]);
		Ray.terrain_weights[1] = rayImage(draw.textures[2]);
		Ray.terrain_layers = rayImage(draw.textures[3]);
		Ray.terrain_table = rayImage(draw.textures[6]);
		Ray.placement = model_ubs.param[2];
	}
	else if (auto const texture{rayImage(draw.textures[0])}; texture != 0)
	{
		// the diffuse texture of the material, and its alpha test when it has an alpha channel
		Ray.texture = texture;
		Ray.cutoff = (used_texture(draw.textures[0]).get_has_alpha() ? std::max(model_ubs.opacity, 0.f) : 0.f);
	}
}

// a draw of the walk noted for the ray tracing: the chunk with its data on the gpu, the transform, the texture and the colour of the
// material, for each instance of an instanced draw
void vulkan14_renderer::gather_ray_draw(gfx::geometry_handle const &Geometry)
{
	if (auto const &draw{*m_draw}; (Geometry == null_handle) || (draw.program == nullptr) || (draw.program->vertices != vk14::vertex_kind::scene) || draw.blending || draw.glare || draw.additive)
	{
		return;
	}
	if ((m_current_instance_count > 0) && (model_ubs.light_part != 0.f))
	{
		// a part of a light of the instanced models with lights (gfx.instancedlights): which instances show it the shaders tell, the
		// rays can't, so the reflections leave the small parts of the lights out
		return;
	}
	if ((Geometry.bank == 0) || (Geometry.bank > m_banks.size()) || (m_banks[Geometry.bank - 1] == nullptr))
	{
		return;
	}
	vk14::chunk_source chunk;
	if (false == chunk_of(Geometry, chunk))
	{
		return;
	}
	if ((false == rayTriangles(chunk.topology)) || (chunk.vertex_address == 0))
	{
		return;
	}
	vk14::ray_draw ray;
	ray.key = static_cast<std::uint64_t>(Geometry);
	ray.source = chunk;
	// the diffuse colour of the material as material_diffuse() of the shaders makes it
	if (glm::vec3 const diffuse{model_ubs.param[0]}; diffuse != m_rtcolourof)
	{
		m_rtcolourof = diffuse;
		m_rtcolour = glm::pow(glm::max(diffuse, glm::vec3{0.f}), glm::vec3{2.2f});
	}
	auto const colour{m_rtcolour};
	auto const value{std::max({model_ubs.param[0].r, model_ubs.param[0].g, model_ubs.param[0].b})};
	ray.colour = (value > 0.f ? colour * (model_ubs.param[1].x / value) : glm::vec3{0.f});
	// a script screen drawn as a display gives its light as a negative emission (gl::model_ubs::emission)
	ray.glow = std::abs(model_ubs.emission);
	setRayTextures(ray);
	glm::mat4 const modelview{model_ubs.modelview};
	if (m_current_instance_count > 0)
	{
		for (std::size_t instance = 0; instance < m_current_instance_count; ++instance)
		{
			auto const index{static_cast<std::size_t>(m_current_instance_base) + instance};
			if (index >= m_rtinstances.size())
			{
				break;
			}
			ray.transform = m_rtinstances[index] * modelview;
			m_rtdraws.push_back(ray);
		}
	}
	else
	{
		ray.transform = modelview;
		m_rtdraws.push_back(ray);
	}
}

// the finished image of the frame (before the motion blur) copied to the history the reflections of the next frame take their colour
// from, with its mipmaps for the rough surfaces, each level blitted from the one before it
void vulkan14_renderer::store_ssr_history(std::size_t const Index, vk14::image &Source)
{
	auto &ctx{*m_context};
	auto const &targets{ctx.scene.targets[Index]};
	if (false == bool(targets.ssr_history))
	{
		return;
	}
	auto const commands{m_commands};
	auto &image{*targets.ssr_history};
	auto const mips{image.desc().mips};
	auto const width{static_cast<std::int32_t>(image.desc().extent.width)};
	auto const height{static_cast<std::int32_t>(image.desc().extent.height)};
	ctx.passes.begin_pass("reflections, image of the frame", {vk14::use_of(Source, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT),
	                                                          vk14::use_of(image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT)});
	auto blit = [&](VkImage From, std::uint32_t FromLevel, VkImageLayout FromLayout, std::uint32_t ToLevel, glm::ivec2 const &FromSize, glm::ivec2 const &ToSize) {
		VkImageBlit2 region{};
		region.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
		region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, FromLevel, 0, 1};
		region.srcOffsets[1] = {FromSize.x, FromSize.y, 1};
		region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, ToLevel, 0, 1};
		region.dstOffsets[1] = {ToSize.x, ToSize.y, 1};
		VkBlitImageInfo2 info{};
		info.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
		info.srcImage = From;
		info.srcImageLayout = FromLayout;
		info.dstImage = image.handle();
		info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
		info.regionCount = 1;
		info.pRegions = &region;
		info.filter = VK_FILTER_LINEAR;
		commands->blit_image2(&info);
	};
	auto barrier = [&](std::uint32_t Level, VkImageLayout From, VkImageLayout To, VkPipelineStageFlags2 SrcStage, VkAccessFlags2 SrcAccess, VkPipelineStageFlags2 DstStage, VkAccessFlags2 DstAccess) {
		VkImageMemoryBarrier2 entry{};
		entry.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
		entry.srcStageMask = SrcStage;
		entry.srcAccessMask = SrcAccess;
		entry.dstStageMask = DstStage;
		entry.dstAccessMask = DstAccess;
		entry.oldLayout = From;
		entry.newLayout = To;
		entry.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
		entry.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
		entry.image = image.handle();
		entry.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, Level, 1, 0, 1};
		VkDependencyInfo dependency{};
		dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
		dependency.imageMemoryBarrierCount = 1;
		dependency.pImageMemoryBarriers = &entry;
		commands->pipeline_barrier2(&dependency);
	};
	glm::ivec2 const sourcesize{static_cast<std::int32_t>(Source.desc().extent.width), static_cast<std::int32_t>(Source.desc().extent.height)};
	blit(Source.handle(), 0, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, 0, sourcesize, {width, height});
	for (std::uint32_t level = 1; level < mips; ++level)
	{
		barrier(level - 1, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
		blit(image.handle(), level - 1, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, level, {std::max(width >> (level - 1), 1), std::max(height >> (level - 1), 1)}, {std::max(width >> level, 1), std::max(height >> level, 1)});
	}
	// the levels read from are in the layout of the sources, the last one in that of the destination: all of them read by the shaders
	for (std::uint32_t level = 0; level < mips; ++level)
	{
		auto const from{(level + 1 < mips) ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL : VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL};
		barrier(level, from, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, sampled_stage, sampled_access);
	}
	image.state = vk14::image_state{VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access};
	ctx.passes.end_pass();
	m_ssr.end_frame();
}

// the colour and the velocity of a viewport drawn with more than one sample resolved to the images the post-processing reads, once
// its colour pass is over: a rendering of them with nothing drawn, which resolves them when it ends
void vulkan14_renderer::resolve_colour(std::size_t const Index)
{
	auto const &targets{m_context->scene.targets[Index]};
	if (targets.samples == VK_SAMPLE_COUNT_1_BIT)
	{
		return;
	}
	VkClearValue const noClear{};
	std::array<VkRenderingAttachmentInfo, 2> colours{};
	colours[0] = attachment_info(targets.msaa_colour->view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, false, noClear);
	colours[0].resolveMode = VK_RESOLVE_MODE_AVERAGE_BIT;
	colours[0].resolveImageView = targets.colour->view();
	colours[0].resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	if (targets.motion)
	{
		colours[1] = attachment_info(targets.msaa_motion->view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, false, noClear);
		colours[1].resolveMode = VK_RESOLVE_MODE_AVERAGE_BIT;
		colours[1].resolveImageView = targets.motion_image->view();
		colours[1].resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	}
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, targets.extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = targets.formats.colours;
	rendering.pColorAttachments = colours.data();
	// the images are in the layouts the colour pass left them in (colour_target_uses())
	m_commands->begin_rendering(&rendering);
	m_commands->end_rendering();
}

// the rendering of the colour of a viewport: begun with the images cleared, or again after the depth under the cursor was read
void vulkan14_renderer::begin_colour_rendering(std::size_t const Index, bool const Clear)
{
	auto &ctx{*m_context};
	auto const &targets{ctx.scene.targets[Index]};
	auto const msaa{targets.samples != VK_SAMPLE_COUNT_1_BIT};
	VkClearValue colourclear{};
	colourclear.color = {{0.f, 0.f, 0.f, 0.f}};
	VkClearValue depthclear{};
	depthclear.depthStencil = {0.f, 0};
	std::array<VkRenderingAttachmentInfo, 2> colours{};
	// with more than one sample the colour and the velocity are resolved once, when the pass is over (resolve_colour()): the
	// rendering is ended and begun again several times in a pass (the depth of the scene, the culling, the particles), and nothing
	// reads the resolved images till it's over
	colours[0] = attachment_info((msaa ? targets.msaa_colour : targets.colour)->view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, Clear, colourclear);
	if (targets.motion)
	{
		colours[1] = attachment_info((msaa ? targets.msaa_motion : targets.motion_image)->view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, Clear, colourclear);
	}
	auto depth{attachment_info((msaa ? targets.msaa_depth : targets.depth)->view(), VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, Clear, depthclear)};
	if (msaa)
	{
		// the depth of the first sample, for the motion blur and the cursor of the editor; resolved each time the rendering ends, what
		// reads it in the middle of the pass (the depth pyramid of the culling, the particles) takes it from there
		depth.resolveMode = VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;
		depth.resolveImageView = targets.depth->view();
		depth.resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
	}
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, targets.extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = targets.formats.colours;
	rendering.pColorAttachments = colours.data();
	rendering.pDepthAttachment = &depth;
	m_commands->begin_rendering(&rendering);
	remember_rendering(rendering, colour_target_uses(targets));
}

// the depth of the ground under the cursor of the editor: the rendering is ended (which resolves the depth), the depths around the
// cursor copied, and the rendering it was in begun again where it was. it's the colour pass, or the depth pass of the scene drawn
// before the colour (render_scene_depth()), whichever walks the ground first; the depth read before is taken first, once the gpu is
// done with it (opengl46_renderer::walk_editor_cursor())
void vulkan14_renderer::walk_editor_cursor()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const &draw{*m_draw};
	if ((m_main != nullptr) || (m_current_viewport == nullptr) || (false == m_current_viewport->main) || (false == draw.rendering) || scene.targets.empty())
	{
		return;
	}
	Update_Mouse_Position();
	if (scene.cursor.pending || (false == draw.resume.valid))
	{
		return;
	}
	auto const &targets{scene.targets.front()};
	auto const commands{m_commands};
	glm::vec2 mousepos = Global.cursor_pos;
	// cursor coordinates are flipped compared to opengl, whose rows the images keep
	mousepos.y = static_cast<float>(Global.window_size.y) - mousepos.y;
	glm::ivec2 const extent{static_cast<int>(targets.extent.width), static_cast<int>(targets.extent.height)};
	auto bufferpos{glm::ivec2(mousepos * glm::vec2(extent) / glm::max(glm::vec2(Global.window_size), glm::vec2(1.f)))};
	bufferpos = glm::clamp(bufferpos, glm::ivec2(0, 0), extent - 1);
	// the pixels around the one under the cursor too, for the slope of the depth there (Update_Mouse_Position())
	auto const blocksize{glm::min(glm::ivec2(3), extent)};
	auto const blockcorner{glm::clamp(bufferpos - 1, glm::ivec2(0), extent - blocksize)};

	auto readback{std::make_shared<vk14::buffer>()};
	if (false == readback->create(ctx.memory, sizeof(float) * blocksize.x * blocksize.y, VK_BUFFER_USAGE_TRANSFER_DST_BIT, vk14::memory_kind::readback, "cursor depth"))
	{
		return;
	}
	suspend_rendering();
	vk14::barriers(commands, {vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT)});
	VkBufferImageCopy2 region{};
	region.sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
	region.imageSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
	region.imageOffset = {blockcorner.x, blockcorner.y, 0};
	region.imageExtent = {static_cast<std::uint32_t>(blocksize.x), static_cast<std::uint32_t>(blocksize.y), 1};
	VkCopyImageToBufferInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_TO_BUFFER_INFO_2;
	copy.srcImage = targets.depth->handle();
	copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	copy.dstBuffer = readback->handle();
	copy.regionCount = 1;
	copy.pRegions = &region;
	commands->copy_image_to_buffer2(&copy);
	host_read_barrier(commands);
	scene.cursor.data = readback;
	scene.cursor.value = ctx.timelinevalue + 1;
	scene.cursor.pending = true;
	scene.cursor.position = bufferpos;
	m_cursorblockcorner = blockcorner;
	m_cursorblocksize = blocksize;
	m_cursorbiased = draw.depthpass;
	auto const &camera{m_colorpass.pass_camera};
	cursorView = {.view = glm::mat4(glm::mat3(camera.modelview())), .projection = camera.projection(), .viewport = glm::vec4(0, 0, extent.x, extent.y), .camera = camera.position()};
	// the rendering the walk was in (the colour or the depth of the scene) goes on, its images brought back from the copy
	resume_rendering();
}

// the cascades of the sun shadows
void vulkan14_renderer::render_shadows(viewport_config &Viewport)
{
	auto &ctx{*m_context};
	auto const &scene{ctx.scene};
	auto const commands{m_commands};
	setup_pass(Viewport, m_renderpass, rendermode::shadows);
	auto csmstageboundaries{gfx::shadow_fit::fixed_splits()};
	// the cascades fitted to the depth of the view (gfx.shadow.sdsm) go between the distances of its pixels, each map covering the
	// area of the pixels its cascade takes
	gfx::shadow_fit::areas fitareas;
	auto const fitted{shadow_fit(Viewport, csmstageboundaries, fitareas)};
	scene_ubs.shadow_fit = glm::vec4{fitted ? 1.f : 0.f, 0.f, Global.gfx_shadow_blend, 0.f};
	m_shadowfitstate.splits = csmstageboundaries;
	m_shadowfitstate.kept.fill(false);
	// the cascades walked by the walkers (gfx.vulkan.parallelpasses), each with a culling of its own made beforehand
	auto const walkers{walks_wanted()};
	if (walkers)
	{
		ensure_cull();
	}
	static constexpr std::array<char const *, 3> parts{"sun shadows 1", "sun shadows 2", "sun shadows 3"};
	// the camera of the view, given back to the scene block after the cascades (walk_cascade() puts the one of each in it)
	auto const colorinvview{scene_ubs.inv_view};
	auto const colorcamerahi{scene_ubs.camera_hi};
	auto const colorcameralo{scene_ubs.camera_lo};
	auto const colorworldframe{scene_ubs.world_frame};
	for (std::size_t idx = 0; idx < m_shadowpass.size(); ++idx)
	{
		m_shadowfitarea = (fitareas[idx] ? &(*fitareas[idx]) : nullptr);
		// the map holds the end of the cascade before it too, which goes over into this one (gfx.shadow.blend)
		auto const blended{idx > 0 ? Global.gfx_shadow_blend : 0.f};
		setup_pass(Viewport, m_renderpass, rendermode::shadows, csmstageboundaries[idx] * (1.f - blended), csmstageboundaries[idx + 1]);
		m_shadowfitarea = nullptr;
		auto const csmstagezfar{(csmstageboundaries[idx + 1]) + (m_shadowpass.size() - idx)};
		scene_ubs.cascade_end[static_cast<glm::vec3::length_type>(idx)] = csmstagezfar * csmstagezfar;
		// a far cascade keeps the map of an earlier frame while it holds the slice of the view (gfx.shadow.cascade.interval): its
		// pass stays the one it was drawn with, which setup_shadow_matrices() makes the matrix of its map of
		if ((false == fitted) && gfx::shadow_fit::keep_cascade(idx, m_framestamp, m_shadowcascadeframes[idx], m_shadowpass[idx].pass_camera, m_shadowslice, m_shadowslicecamera, shadowCascadeCameras[idx]) &&
		    gfx::SidesHold(m_shadowpass[idx].pass_camera.frustum().sides(), m_shadowreceivers, m_shadowslicecamera, 0.5f * m_shadowsidemargin))
		{
			m_renderpass = m_shadowpass[idx];
			m_shadowfitstate.kept[idx] = true;
			continue;
		}
		ctx.passes.begin_pass(parts[idx], {vk14::use_of(*scene.shadow_map, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)});
		m_shadowpass[idx] = m_renderpass;
		m_shadowfitstate.slice[idx] = m_shadowslicesize;
		m_shadowfitstate.drawn[idx] = m_shadowdrawnsize;
		// a map of no shadows (the shadow colour white) isn't kept: the next frame with shadows draws it
		m_shadowcascadeframes[idx] = (m_shadowcolor != colors::white ? std::optional<unsigned int>{m_framestamp} : std::nullopt);
		shadowCascadeCameras[idx] = m_shadowslicecamera;
		setup_matrices();
		scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
		if (walkers)
		{
			fork_walk([idx](vulkan14_renderer &Walker) { Walker.walk_cascade(idx); });
		}
		else
		{
			walk_cascade(idx);
		}
		ctx.passes.end_pass();
	}
	scene_ubs.inv_view = colorinvview;
	scene_ubs.camera_hi = colorcamerahi;
	scene_ubs.camera_lo = colorcameralo;
	scene_ubs.world_frame = colorworldframe;
	vk14::barriers(commands, {vk14::use_of(*scene.shadow_map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
}

// the walk of a cascade of the sun shadows set up by render_shadows(): by the main renderer, or by a walker given the state of the frame
void vulkan14_renderer::walk_cascade(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const commands{m_commands};
	// the matrices of the camera of the cascade (the walker's own, made from the pass it was given)
	setup_matrices();
	VkClearValue clear{};
	clear.depthStencil = {0.f, 0};
	auto depth{attachment_info(scene.shadow_layers[Index], VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, clear)};
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, {scene.shadow_size, scene.shadow_size}};
	rendering.layerCount = 1;
	rendering.pDepthAttachment = &depth;
	commands->begin_rendering(&rendering);
	remember_rendering(rendering, {vk14::use_of(*scene.shadow_map, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)});
	start_draws(scene.shadow_formats, static_cast<int>(scene.shadow_size), static_cast<int>(scene.shadow_size), vk14::pass_set_kind::set_plain, true);
	m_shadowcascade = static_cast<int>(Index);
	walk_blending(false);
	// the rotation and the place of the camera of the cascade (the sun's): the shaders which put the model in the world (mat_vat.vert,
	// the moment of the animation of every one of the animals and people from its place and turn) see the same as in the colour pass
	scene_ubs.inv_view = glm::inverse(glm::mat4{glm::mat3{m_renderpass.pass_camera.modelview()}});
	gl::set_camera_place(scene_ubs, m_renderpass.pass_camera.position());
	upload_scene_block();
	if (m_shadowcolor != colors::white)
	{
		walk_region(simulation::Region, false);
		// render cab only in the closest csm stage
		if ((Index == 0) && !FreeFlyModeFlag && Global.render_cab && simulation::Train)
		{
			Render_cab(simulation::Train->Dynamic(), 0.0f, false);
			Render_cab(simulation::Train->Dynamic(), 0.0f, true);
		}
	}
	m_shadowcascade = -1;
	commands->end_rendering();
	end_draws();
}

// the environment map (the sky and the clouds around the camera), a face of it per frame (opengl46_renderer::Render_reflections())
bool vulkan14_renderer::render_reflections(viewport_config &Viewport)
{
	auto &ctx{*m_context};
	auto const &scene{ctx.scene};
	if (Global.reflectiontune.update_interval == 0)
	{
		return false;
	}
	// the top view of the editor shows nothing the reflections would be seen on: the cube map stays as it was
	if (EditorModeFlag && Global.EditorOrtho)
	{
		return false;
	}
	if (m_environmentupdateface >= 6)
	{
		// no update in progress, check whether it's time for another one
		auto const timestamp{Timer::GetRenderTime()};
		// the first one doesn't wait: the map holds nothing till then
		if (m_environmentready && (timestamp - m_environmentupdatetime < Global.reflectiontune.update_interval) &&
		    (glm::length2(m_renderpass.pass_camera.position() - m_environmentupdatelocation) < sq(1000.0)))
		{
			return false;
		}
		m_environmentupdatetime = timestamp;
		m_environmentupdatelocation = m_renderpass.pass_camera.position();
		m_environmentupdateface = 0;
	}
	// the first update is done in one go, as there's nothing to show in the meantime
	auto const lastface{m_environmentready ? m_environmentupdateface : 5};
	ctx.passes.begin_pass("reflections", {vk14::use_of(*scene.env_map, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access),
	                                      vk14::use_of(*scene.env_depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)});
	for (; m_environmentupdateface <= lastface; ++m_environmentupdateface)
	{
		// the depth of the faces is the same image: the clear of a face waits for the draws of the one before
		vk14::barriers(m_commands, {vk14::use_of(*scene.env_depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)});
		m_environmentcubetextureface = m_environmentupdateface;
		render_reflection_face(Viewport);
	}
	if (m_environmentupdateface >= 6)
	{
		// the mipmaps, each level from the one before it
		auto const commands{m_commands};
		auto &image{*scene.env_map};
		auto const mips{image.desc().mips};
		auto const size{static_cast<std::int32_t>(image.desc().extent.width)};
		auto barrier = [&](std::uint32_t Level, std::uint32_t Count, VkImageLayout From, VkImageLayout To, VkPipelineStageFlags2 SrcStage, VkAccessFlags2 SrcAccess, VkPipelineStageFlags2 DstStage, VkAccessFlags2 DstAccess) {
			VkImageMemoryBarrier2 entry{};
			entry.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
			entry.srcStageMask = SrcStage;
			entry.srcAccessMask = SrcAccess;
			entry.dstStageMask = DstStage;
			entry.dstAccessMask = DstAccess;
			entry.oldLayout = From;
			entry.newLayout = To;
			entry.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
			entry.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
			entry.image = image.handle();
			entry.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, Level, Count, 0, 6};
			VkDependencyInfo dependency{};
			dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
			dependency.imageMemoryBarrierCount = 1;
			dependency.pImageMemoryBarriers = &entry;
			commands->pipeline_barrier2(&dependency);
		};
		// the first level was drawn, the others are undefined
		barrier(0, 1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, colour_stage, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
		if (mips > 1)
		{
			barrier(1, mips - 1, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
		}
		for (std::uint32_t level = 1; level < mips; ++level)
		{
			VkImageBlit2 blit{};
			blit.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
			blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level - 1, 0, 6};
			blit.srcOffsets[1] = {std::max(size >> (level - 1), 1), std::max(size >> (level - 1), 1), 1};
			blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level, 0, 6};
			blit.dstOffsets[1] = {std::max(size >> level, 1), std::max(size >> level, 1), 1};
			VkBlitImageInfo2 info{};
			info.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
			info.srcImage = image.handle();
			info.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
			info.dstImage = image.handle();
			info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
			info.regionCount = 1;
			info.pRegions = &blit;
			info.filter = VK_FILTER_LINEAR;
			commands->blit_image2(&info);
			barrier(level, 1, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
		}
		barrier(0, mips, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT, sampled_stage, sampled_access);
		image.state = vk14::image_state{VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access};
		m_environmentready = true;
		ctx.passes.end_pass();
		if (Global.gfx_envmap_ggx)
		{
			prefilter_environment();
		}
		return true;
	}
	else
	{
		vk14::barriers(m_commands, {vk14::use_of(*scene.env_map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
	}
	return true;
}

void vulkan14_renderer::render_reflection_face(viewport_config &Viewport)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const commands{m_commands};
	auto const size{scene.env_map->desc().extent.width};
	setup_pass(Viewport, m_renderpass, rendermode::reflections);

	VkClearValue colourclear{};
	colourclear.color = {{0.f, 0.f, 0.f, 1.f}};
	VkClearValue depthclear{};
	depthclear.depthStencil = {0.f, 0};
	auto colour{attachment_info(scene.env_faces[m_environmentcubetextureface], VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, colourclear)};
	auto depth{attachment_info(scene.env_depth->view(), VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, depthclear)};
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, {size, size}};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &colour;
	rendering.pDepthAttachment = &depth;
	commands->begin_rendering(&rendering);
	remember_rendering(rendering, {vk14::use_of(*scene.env_map, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access),
	                               vk14::use_of(*scene.env_depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)});
	start_draws(scene.reflection_formats, static_cast<int>(size), static_cast<int>(size), vk14::pass_set_kind::set_reflections, false);

	setup_matrices();
	// the fog volume is the one of the main view
	m_weatherstate.setup_pass(false, glm::ivec2{static_cast<int>(gl::ENVMAP_SIZE)});
	upload_weather_block();
	// the light buffer holds what the last color pass left in it; the lights go in anew, without the headlights
	auto const envmapbound{m_envmap_bound};
	m_envmap_bound = false;
	update_lights(simulation::Lights, false);
	m_envmap_bound = envmapbound;
	upload_light_header();
	// environment...
	walk_blending(true);
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	scene_ubs.inv_view = glm::inverse(glm::mat4{glm::mat3{m_renderpass.pass_camera.modelview()}});
	gl::set_camera_place(scene_ubs, m_renderpass.pass_camera.position());
	upload_scene_block();
	// the sky and the clouds alone: the scenery is reflected by the screen space reflections (gfx.ssr) and the ray tracing, the
	// environment map gives what they don't find
	render_environment(&simulation::Environment);

	commands->end_rendering();
	end_draws();
}

// the textures and the pass set the next draw reads, when they changed. after push_draw_block(), which may have opened a new window of
// the blocks the pass set is bound with
void vulkan14_renderer::bindDrawState()
{
	auto &draw{*m_draw};
	if (draw.set_dirty)
	{
		bind_pass_set();
	}
	if (draw.textures_dirty)
	{
		push_textures();
	}
}

// the dome in the colours of the sky, or lit by the atmosphere
void vulkan14_renderer::drawSkydome(CSkyDome const &skydome, vk14::scene_program &Program)
{
	auto &ctx{*m_context};
	auto &draw{*m_draw};
	auto const &vertices{skydome.vertices()};
	auto const &colours{skydome.colors()};
	auto const &indices{skydome.indices()};
	auto const vertexslice{ctx.ring.allocate(vertices.size() * sizeof(glm::vec3), 16)};
	auto const colourslice{ctx.ring.allocate(colours.size() * sizeof(glm::vec3), 16)};
	auto const indexslice{ctx.ring.allocate(indices.size() * sizeof(std::uint16_t), 16)};
	if ((false == (vertexslice && colourslice && indexslice)) || (false == bind_scene_pipeline(Program, *draw.targets, draw.blending ? vk14::blend_mode::scene_alpha : vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)))
	{
		return;
	}
	std::memcpy(vertexslice.data, vertices.data(), vertexslice.size);
	std::memcpy(colourslice.data, colours.data(), colourslice.size);
	std::memcpy(indexslice.data, indices.data(), indexslice.size);
	apply_draw_state();
	draw.block = push_draw_block();
	if (draw.block == ~0u)
	{
		return;
	}
	bindDrawState();
	vk14::draw_constants constants;
	constants.draw = draw.block;
	push_constants(&constants);
	std::array<VkBuffer, 2> const buffers{vertexslice.buffer, colourslice.buffer};
	std::array<VkDeviceSize, 2> const offsets{vertexslice.offset, colourslice.offset};
	draw.commands->bind_vertex_buffers(0, 2, buffers.data(), offsets.data());
	draw.commands->bind_index_buffer(indexslice.buffer, indexslice.offset, VK_INDEX_TYPE_UINT16);
	draw.commands->draw_indexed(static_cast<std::uint32_t>(indices.size()), 1, 0, 0, 0);
	draw.vertices = VK_NULL_HANDLE;
	draw.userdata = VK_NULL_HANDLE;
	draw.indices = VK_NULL_HANDLE;
}

namespace
{
// the refraction of the air at the height over the horizon in degrees
float refraction(float const Height)
{
	auto const height{std::max(Height, -2.f)};
	return 1.f / std::tan(glm::radians(height + 7.31f / (height + 4.4f)));
}

// how much the refraction flattens the disc of Radius (radians) at the elevation (degrees)
float discFlattening(float const Elevation, float const Radius)
{
	auto const radius{glm::degrees(Radius)};
	return std::clamp(1.f - (refraction(Elevation - radius) - refraction(Elevation + radius)) / (2.f * radius * 60.f), 0.5f, 1.f);
}
} // namespace

// what the draws of the sun and the moon share
struct vulkan14_renderer::body_view
{
	glm::mat4 modelview;
	glm::vec2 zenith;
	float overcast; // how much of the bodies the overcast leaves
	bool mainview;
};

void vulkan14_renderer::drawBody(std::array<glm::vec4, 3> const &Body)
{
	auto &draw{*m_draw};
	if (false == bind_scene_pipeline(*m_context->scene.celestial, *draw.targets, vk14::blend_mode::premultiplied, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP))
	{
		return;
	}
	apply_draw_state();
	draw.block = push_draw_block();
	if (draw.block == ~0u)
	{
		return;
	}
	bindDrawState();
	vk14::draw_constants constants;
	constants.draw = draw.block;
	for (std::size_t i = 0; i < Body.size(); ++i)
	{
		constants.data[i] = Body[i];
	}
	push_constants(&constants);
	draw.commands->draw(4, 1, 0, 0);
}

void vulkan14_renderer::renderSun(cSun const &Sun, body_view const &View, glm::vec3 const &Suncolour, std::array<glm::vec4, 3> &Body)
{
	float const sunradius{glm::radians(0.2666f)};
	float const quadmargin{1.25f};
	glm::vec3 const limbdarkening{0.50f, 0.60f, 0.75f};
	float const limbpeak{1.f / (1.f - 0.75f / 3.f)};
	float const radiancemax{60000.f};
	auto const sunvector = Sun.getDirection();
	glm::vec3 radiance{Suncolour * View.overcast};
	if (View.mainview)
	{
		auto const solidangle{2.f * glm::pi<float>() * (1.f - std::cos(sunradius))};
		auto const hidden{m_weatherstate.clouds_drawn() ? 0.f : glm::smoothstep(0.5f, 1.f, Global.Overcast)};
		auto const physical{glm::vec3{m_sunlight.diffuse} * (1.5f * glm::pi<float>() / solidangle * Global.gfx_sun_disc)};
		radiance = glm::mix(physical, radiance, hidden);
		auto const peak{std::max({radiance.r, radiance.g, radiance.b}) * limbpeak};
		if (peak > radiancemax)
		{
			radiance *= radiancemax / peak;
		}
	}
	Body[0] = glm::vec4{View.zenith, discFlattening(Sun.getAngle(), sunradius), 1.f / quadmargin};
	Body[1] = glm::vec4{0.f};
	Body[2] = glm::vec4{limbdarkening, 0.f};
	model_ubs.param[0] = glm::vec4{radiance, 1.f};
	model_ubs.param[1] = glm::vec4(glm::vec3(View.modelview * glm::vec4(sunvector, 1.0f)), std::tan(sunradius) * quadmargin);
	model_ubs.param[2] = glm::vec4(0.f, 0.f, 0.f, 1.f);
	drawBody(Body);
}

// the moon with its photographed or its lit disc. the photographed one goes with the Body the sun left
void vulkan14_renderer::renderMoon(cSun const &Sun, cMoon const &Moon, body_view const &View, std::array<glm::vec4, 3> &Body)
{
	glm::vec2 const discposition{0.5f, 0.5f};
	float const discradius{0.1635f};
	float const quadmargin{1.1f};
	float const earthshine{0.005f};
	glm::vec3 const extinction{0.10f, 0.17f, 0.30f};
	walk_texture(0, m_moontexture);
	glm::vec3 mooncolor(1.0f, 0.9490196f, 0.9058824f);
	float visibility = std::max<float>(0.f, static_cast<float>(1.0 - 0.5 * Global.fLuminance - 0.65 * std::max(0.f, glm::dot(Sun.getDirection(), Moon.getDirection())))) * View.overcast;
	if (View.mainview)
	{
		visibility = 1.4f * View.overcast;
	}
	auto const moonvector = Moon.getDirection();
	auto const moonradius{Moon.getAngularRadius()};
	auto const moonelevation{Moon.getAngle()};
	auto const moonview{glm::vec3(View.modelview * glm::vec4(moonvector, 1.0f))};
	if (Moon.getPhase() == 50)
	{
		model_ubs.param[0] = glm::vec4(mooncolor, visibility);
		model_ubs.param[1] = glm::vec4(moonview, std::tan(moonradius) * (0.1665f / discradius));
		model_ubs.param[2] = glm::vec4(0.66f, 1.0f - 0.667f, 0.333f, 0.f);
	}
	else
	{
		auto const zenithangle{90.f - std::max(moonelevation, -1.f)};
		auto const airmass{1.f / (std::cos(glm::radians(zenithangle)) + 0.50572f * std::pow(std::max(96.07995f - zenithangle, 0.1f), -1.6364f))};
		auto const transmittance{glm::exp(-extinction * (airmass - 1.f))};
		auto const night{1.f - glm::smoothstep(-15.f, -9.f, Sun.getAngle())};
		auto const earthphase{0.5f * (1.f - std::cos(glm::radians(Moon.getPhaseAngle())))};
		Body[0] = glm::vec4{View.zenith, discFlattening(moonelevation, moonradius), 1.f / quadmargin};
		Body[1] = glm::vec4{glm::normalize(glm::mat3{View.modelview} * Sun.getDirection()), earthshine * earthphase};
		Body[2] = glm::vec4{0.f};
		model_ubs.param[0] = glm::vec4(mooncolor * transmittance * (visibility * Global.gfx_moon_disc), night * View.overcast);
		model_ubs.param[1] = glm::vec4(moonview, std::tan(moonradius) * quadmargin);
		model_ubs.param[2] = glm::vec4(discposition, discradius, 2.f);
	}
	drawBody(Body);
}

// calculates shadow tone, based on positions of celestial bodies
void vulkan14_renderer::setupShadowTone(cSun const &Sun, cMoon const &Moon)
{
	m_shadowcolor = glm::mix(glm::vec4{colors::shadow}, glm::vec4{colors::white}, std::clamp(-Sun.getAngle(), 0.f, 6.f) / 6.f);
	if ((Sun.getAngle() < -18.f) && (Moon.getAngle() > 0.f))
	{
		// turn on moon shadows after astronomical twilight, if the moon is actually up
		auto const moonshadow{std::clamp(4.f * Moon.getBrightness() * Global.gfx_moonlight, 0.f, 1.f) * std::clamp((-18.f - Sun.getAngle()) / 2.f, 0.f, 1.f) * std::clamp(Moon.getAngle() / 5.f, 0.f, 1.f)};
		m_shadowcolor = glm::mix(glm::vec4{colors::white}, glm::vec4{colors::shadow}, moonshadow);
	}
	// soften shadows depending on sky overcast factor, unless the shadows of the clouds hold back the sun where they fall
	if (false == m_weatherstate.cloud_shadows())
	{
		m_shadowcolor = glm::min(colors::white, m_shadowcolor + ((colors::white - colors::shadow) * Global.Overcast));
	}
	setup_shadow_color(m_shadowcolor);
}

// the sky dome (with the atmosphere), the stars, the sun and the moon, the clouds and the fog over the sky
// (opengl46_renderer::Render(world_environment *))
void vulkan14_renderer::render_environment(world_environment const *Environment)
{
	auto const &scene{m_context->scene};
	m_shadowcolor = colors::white; // prevent shadow from affecting sky
	setup_shadow_color(m_shadowcolor);
	if (Global.bWireFrame)
	{
		return;
	}
	walk_material(null_handle);
	::glPushMatrix();
	auto const fogdensity{model_ubs.fog_density};
	model_ubs.fog_density = 0.f;

	// skydome, drawn with 500m radius to blend in if the fog range is low
	auto &skydome{simulation::Environment.skydome()};
	skydome.is_dirty() = false;
	if (false == skydome.indices().empty())
	{
		::glPushMatrix();
		::glScalef(500.0f, 500.0f, 500.0f);
		model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
		auto const atmosphere{m_skylight.atmosphere_weight() > 0.f};
		if (atmosphere)
		{
			m_skylight.sky_params(model_ubs.param[0], model_ubs.param[1]);
		}
		drawSkydome(skydome, atmosphere ? *scene.sky.atmosphere_dome : *scene.skydome);
		::glPopMatrix();
	}

	// the sun, the moon and the stars are in the local axes of the body at the camera
	glm::mat4 const modelview{view_in_local_axes(OpenGLMatrices.data(GL_MODELVIEW), m_renderpass.pass_camera.position())};
	// stars of the catalogue, turned by the sidereal time; the fog and the clouds go over them
	render_stars(modelview);
	// the bodies give their colour premultiplied, and as alpha how much of the sky behind them they hide (celestial.frag)
	auto const &sun{Environment->sun()};
	auto const &moon{Environment->moon()};
	// the fog and the clouds laid over the sky hide the sun and the moon; without the clouds the overcast fades them
	auto const overcastfactor{m_weatherstate.clouds_drawn() ? 1.f : std::clamp(1.5f - Global.Overcast, 0.f, 1.f)};
	float const duskfactor = 1.0f - std::clamp(std::abs(sun.getAngle()), 0.0f, 12.0f) / 12.0f;
	glm::vec3 suncolor = glm::mix(glm::vec3(1.0f, 242.0f / 255.0f, 231.0f / 255.0f), glm::vec3(235.0f / 255.0f, 140.0f / 255.0f, 36.0f / 255.0f), duskfactor);
	suncolor = m_skylight.sun_disc_color(suncolor);
	glm::vec2 zenith{glm::mat3{modelview} * glm::vec3{0.f, 1.f, 0.f}};
	zenith = (glm::length(zenith) > 1e-3f ? glm::normalize(zenith) : glm::vec2{0.f, 1.f});
	body_view const view{.modelview = modelview, .zenith = zenith, .overcast = overcastfactor, .mainview = (m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && sceneView(*m_current_viewport)};
	std::array<glm::vec4, 3> body{};
	renderSun(sun, view, suncolor, body);
	renderMoon(sun, moon, view, body);
	// clouds of the weather and the fog over the sky: of the main view in its colour pass, of the panorama around the camera in the
	// other views and in the faces of the environment map
	render_sky_weather(scene_ubs.projection, view.mainview && screenEffectsView(*m_current_viewport));
	::glPopMatrix();
	model_ubs.fog_density = fogdensity;
	m_sunlight.factor = 1.f;

	setupShadowTone(sun, moon);
}

void vulkan14_renderer::push_constants(void const *Constants)
{
	auto &draw{*m_draw};
	VkPushConstantsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PUSH_CONSTANTS_INFO;
	info.layout = m_context->scene.scene_layout;
	info.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	info.offset = 0;
	info.size = sizeof(vk14::draw_constants);
	info.pValues = Constants;
	draw.commands->push_constants2(&info);
	draw.pushed_draw = ~0u;
}

namespace
{

// the textures pushed for the grass: those of its chunk at their units, White at the others
std::array<VkDescriptorImageInfo, gl::MAX_TEXTURES> grassTextures(vk14::grass_field::chunk_images const &Images, VkDescriptorImageInfo const &White)
{
	std::array<VkDescriptorImageInfo, gl::MAX_TEXTURES> descriptors;
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		descriptors[unit] = (unit < Images.images.size()) ? VkDescriptorImageInfo{Images.samplers[unit], Images.images[unit]->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL} : White;
	}
	return descriptors;
}

} // namespace

// the program of the grass, made the first time; nullptr when it can't be
vk14::scene_program *vulkan14_renderer::grassProgram()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if ((scene.grass_program == nullptr) && (false == scene.grass_tried))
	{
		scene.grass_tried = true;
		try
		{
			auto program{std::make_shared<vk14::scene_program>()};
			program->vertex = ctx.shaders.get("grass.vert");
			// gfx.grass.light: the blades lit as the pbr materials
			std::string const fragment{Global.gfx_grass_light ? "grass_pbr.frag" : "grass.frag"};
			program->fragment = ctx.shaders.get(fragment);
			program->fragment_name = fragment;
			program->vertex_name = "grass.vert";
			program->vertices = vk14::vertex_kind::none;
			program->name = "grass.vert + " + fragment;
			scene.grass_program = program;
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog("heightmap terrain: can't use the grass shader: " + std::string(e.what()));
		}
	}
	return scene.grass_program.get();
}

// the grass of the heightmap terrain (opengl46_renderer::Render_grass(), opengl46_grass::render()): a draw of the instances of a
// blade for each tile seen, the textures of its chunk pushed in place of those of a material
void vulkan14_renderer::render_grass(glm::mat4 const &Future)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	auto &grass{scene.grass};
	if ((false == Global.gfx_grass) || grass.empty())
	{
		return;
	}
	if (auto const &camera{m_renderpass.pass_camera}; false == grass.prepare(camera.position(), [&camera](scene::bounding_area const &Area) { return camera.visible(Area); }))
	{
		return;
	}
	auto *program{grassProgram()};
	if ((program == nullptr) || grass.chunk_draws().empty())
	{
		return;
	}
	// the blades bring their colour, the lights do the rest
	model_ubs.future = Future;
	model_ubs.param[0] = glm::vec4(1.f);
	model_ubs.param[1] = glm::vec4(1.f, 1.f, 0.f, 1.f); // diffuse, specular, reflection, glossiness
	model_ubs.param[2] = glm::vec4(0.f);
	model_ubs.emission = 0.f;
	model_ubs.alpha_mult = 1.f;
	model_ubs.opacity = 0.5f;
	if (false == bind_scene_pipeline(*program, *draw.targets, vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP))
	{
		return;
	}
	auto const cullface{draw.cullface};
	draw.cullface = false;
	apply_draw_state();
	glm::mat4 const view{OpenGLMatrices.data(GL_MODELVIEW)};
	auto const &frame{grass.frame()};
	auto const &tiles{grass.tile_draws()};
	for (auto const &chunk : grass.chunk_draws())
	{
		auto const *images{grass.images(chunk)};
		if (images == nullptr)
		{
			continue;
		}
		// the chunk is drawn relative to its corner, the heights as they are
		model_ubs.set_modelview(chunk.modelview(view));
		auto const block{push_draw_block()};
		if (block == ~0u)
		{
			break;
		}
		// the block may have opened a new window of the blocks, which the pass set is bound with: without binding it again the
		// chunk (and those after it) would read the blocks of other draws, and the grass would flicker
		if (draw.set_dirty)
		{
			bind_pass_set();
		}
		auto const descriptors{grassTextures(*images, VkDescriptorImageInfo{ctx.sampling.repeat_aniso, scene.white->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL})};
		scene.material_set.push(draw.commands, scene.scene_layout, descriptors.data());
		vk14::draw_constants constants;
		constants.draw = block;
		constants.data[2] = chunk.camera;
		constants.data[3] = frame.lod;
		constants.data[4] = frame.wind;
		constants.data[5] = frame.season;
		for (auto i = chunk.first; i < chunk.first + chunk.count; ++i)
		{
			auto const &tile{tiles[i]};
			constants.data[0] = tile.tile;
			constants.data[1] = tile.part;
			push_constants(&constants);
			draw.commands->draw(static_cast<std::uint32_t>(tile.vertices), static_cast<std::uint32_t>(tile.count), 0, 0);
			++draw.draws;
		}
	}
	m_renderpass.draw_stats.triangles += static_cast<int>(grass.triangles());
	// the butterflies and the flies over the grass drawn
	if (auto const insects{gfx::FieldInsects::Now()}; insects.Any())
	{
		renderInsects(insects);
	}
	// the textures of the next material go in place of the ones of the grass
	draw.textures_dirty = true;
	draw.cullface = cullface;
	apply_draw_state();
}

namespace
{

// the textures pushed for the insects: Images (those of a chunk of the grass, or none) at their units, the atlas at unit 4, White
// at the others
std::array<VkDescriptorImageInfo, gl::MAX_TEXTURES> insectTextures(VkDescriptorImageInfo const &atlas, VkDescriptorImageInfo const &white, vk14::grass_field::chunk_images const *images)
{
	std::array<VkDescriptorImageInfo, gl::MAX_TEXTURES> descriptors;
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		if ((images != nullptr) && (unit < images->images.size()))
		{
			descriptors[unit] = VkDescriptorImageInfo{images->samplers[unit], images->images[unit]->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
		}
		else if (unit == 4)
		{
			descriptors[unit] = atlas;
		}
		else
		{
			descriptors[unit] = white;
		}
	}
	return descriptors;
}

} // namespace

// a program of the scene drawing without vertex buffers (Vertex, insects.frag), made the first time; nullptr when it can't be
vk14::scene_program *vulkan14_renderer::insectProgram(std::shared_ptr<vk14::scene_program> &program, bool &tried, std::string_view const vertex)
{
	auto &ctx{*m_context};
	if ((program == nullptr) && (false == tried))
	{
		tried = true;
		try
		{
			auto made{std::make_shared<vk14::scene_program>()};
			made->vertex = ctx.shaders.get(std::string{vertex});
			made->fragment = ctx.shaders.get("insects.frag");
			made->fragment_name = "insects.frag";
			made->vertex_name = std::string{vertex};
			made->vertices = vk14::vertex_kind::none;
			made->name = std::format("{} + insects.frag", vertex);
			program = made;
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog(std::format("can't use the shader {}: {}", vertex, e.what()));
		}
	}
	return program.get();
}

// the atlas of the butterflies and the moths, fetched the first time (looked up quietly: without it only the flies are drawn): Atlas
// its image once it's made, white till then. returns: whether it's made
bool vulkan14_renderer::butterflyAtlas(VkDescriptorImageInfo &atlas)
{
	auto &ctx{*m_context};
	auto const &scene{ctx.scene};
	if (false == butterflyAtlasTried)
	{
		butterflyAtlasTried = true;
		butterflyAtlasHandle = gfx::ButterflyAtlasThere() ? Fetch_Texture("fx/butterflies") : null_handle;
	}
	atlas = VkDescriptorImageInfo{ctx.sampling.repeat_aniso, scene.white->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
	if ((butterflyAtlasHandle == null_handle) || (false == bool(ctx.textures)))
	{
		return false;
	}
	auto &source{used_texture(butterflyAtlasHandle)};
	if (false == texture_ready(source))
	{
		return false;
	}
	auto const *entry{ctx.images.find(source.get_id())};
	if (entry == nullptr)
	{
		return false;
	}
	atlas = VkDescriptorImageInfo{entry->sampler, entry->target->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
	return true;
}

// the draws of the insects of a chunk of the grass which follow: drawn by Modelview, the textures Descriptors pushed, the camera
// relative to the chunk and the constants of the frame in Constants. returns: false when no draw is left
bool vulkan14_renderer::bindInsectChunk(glm::mat4 const &modelview, glm::vec4 const &camera, VkDescriptorImageInfo const *descriptors, vk14::draw_constants &constants)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	model_ubs.set_modelview(modelview);
	auto const block{push_draw_block()};
	if (block == ~0u)
	{
		return false;
	}
	if (draw.set_dirty)
	{
		bind_pass_set();
	}
	scene.material_set.push(draw.commands, scene.scene_layout, descriptors);
	auto const &frame{scene.grass.frame()};
	constants.draw = block;
	constants.data[2] = camera;
	constants.data[3] = frame.lod;
	constants.data[4] = frame.wind;
	constants.data[5] = frame.season;
	return true;
}

// the butterflies and the flies over the grass of the tiles near the camera (insects.vert, opengl46_grass::RenderInsects()): a
// draw of their instances for each tile the grass drew, the textures of its chunk and the atlas of the butterflies pushed in place
// of those of a material. the state of the draws (the model block, no culling) is the one render_grass() set
void vulkan14_renderer::renderInsects(gfx::FieldInsects const &insects)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	auto &grass{scene.grass};
	auto *program{insectProgram(scene.insectsProgram, scene.insectsTried, "insects.vert")};
	if (program == nullptr)
	{
		return;
	}
	VkDescriptorImageInfo atlas;
	auto const atlasReady{butterflyAtlas(atlas)};
	if (false == bind_scene_pipeline(*program, *draw.targets, vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST))
	{
		return;
	}
	glm::mat4 const view{OpenGLMatrices.data(GL_MODELVIEW)};
	VkDescriptorImageInfo const white{ctx.sampling.repeat_aniso, scene.white->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
	auto const &tiles{grass.tile_draws()};
	auto const reach{static_cast<std::uint32_t>(insects.reach * 100.f)};
	for (auto const &chunk : grass.chunk_draws())
	{
		auto const *images{grass.images(chunk)};
		if (images == nullptr)
		{
			continue;
		}
		auto bound{false};
		vk14::draw_constants constants;
		for (auto i = chunk.first; i < chunk.first + chunk.count; ++i)
		{
			auto const &tile{tiles[i]};
			if (tile.distance > insects.reach)
			{
				continue;
			}
			auto const butterflies{atlasReady ? insects.ButterfliesOf(tile.tile.z, tile.part.z, tile.part.w) : 0};
			auto const flies{insects.FliesOf(tile.tile.z, tile.part.z, tile.part.w)};
			if (butterflies + flies == 0)
			{
				continue;
			}
			// the chunk is drawn relative to its corner, the heights as they are
			if ((false == bound) && (false == bindInsectChunk(glm::translate(view, glm::vec3{chunk.offset}), chunk.camera, insectTextures(atlas, white, images).data(), constants)))
			{
				return;
			}
			bound = true;
			constants.flags = static_cast<std::uint32_t>(butterflies);
			constants.pad0 = 0; // a tile
			constants.pad1 = reach;
			constants.data[0] = tile.tile;
			constants.data[1] = tile.part;
			push_constants(&constants);
			// two quads, the wings of a butterfly (a fly takes the first one)
			draw.commands->draw(12, static_cast<std::uint32_t>(butterflies + flies), 0, 0);
			++draw.draws;
			m_renderpass.draw_stats.triangles += butterflies * 4 + flies * 2;
		}
	}
}

// the butterflies and the flies at the places of the classic terrain painted with grass or water near the camera
// (gfx::InsectPlaces, opengl46_renderer::renderInsectPlaces()): a draw of the instances of each place, relative to the camera
void vulkan14_renderer::renderInsectPlaces(glm::mat4 const &future)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	auto const insects{gfx::FieldInsects::Now()};
	if (false == insects.Any())
	{
		return;
	}
	auto *program{insectProgram(scene.insectsProgram, scene.insectsTried, "insects.vert")};
	if (program == nullptr)
	{
		return;
	}
	VkDescriptorImageInfo atlas;
	auto const atlasReady{butterflyAtlas(atlas)};
	auto const &places{insectPlaces.Gather(m_renderpass.pass_camera.position(), insects, atlasReady)};
	if (places.empty())
	{
		return;
	}
	// as the grass: they bring their colour, the lights do the rest
	model_ubs.future = future;
	model_ubs.param[0] = glm::vec4(1.f);
	model_ubs.param[1] = glm::vec4(1.f, 1.f, 0.f, 1.f); // diffuse, specular, reflection, glossiness
	model_ubs.param[2] = glm::vec4(0.f);
	model_ubs.emission = 0.f;
	model_ubs.alpha_mult = 1.f;
	model_ubs.opacity = 0.5f;
	if (false == bind_scene_pipeline(*program, *draw.targets, vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST))
	{
		return;
	}
	auto const cullface{draw.cullface};
	draw.cullface = false;
	apply_draw_state();
	// the places are relative to the camera, at the origin of the view, in the local axes of the body there (InsectPlaces::Gather())
	model_ubs.set_modelview(gfx::LocalAxesView(glm::mat4{OpenGLMatrices.data(GL_MODELVIEW)}, m_renderpass.pass_camera.position()));
	if (auto const block{push_draw_block()}; block != ~0u)
	{
		if (draw.set_dirty)
		{
			bind_pass_set();
		}
		auto const descriptors{insectTextures(atlas, VkDescriptorImageInfo{ctx.sampling.repeat_aniso, scene.white->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}, nullptr)};
		scene.material_set.push(draw.commands, scene.scene_layout, descriptors.data());
		vk14::draw_constants constants;
		constants.draw = block;
		constants.pad0 = 1; // a place
		constants.pad1 = static_cast<std::uint32_t>(insects.reach * 100.f);
		constants.data[2] = glm::vec4{0.f};
		constants.data[3] = glm::vec4{0.f};
		constants.data[4] = glm::vec4{0.f, 0.f, 0.f, gfx::InsectPlaces::Time()};
		constants.data[5] = glm::vec4{0.f};
		for (auto const &place : places)
		{
			constants.flags = static_cast<std::uint32_t>(place.butterflies);
			constants.data[0] = place.point;
			constants.data[1] = place.ground;
			push_constants(&constants);
			draw.commands->draw(12, static_cast<std::uint32_t>(place.butterflies + place.flies), 0, 0);
			++draw.draws;
			m_renderpass.draw_stats.triangles += place.butterflies * 4 + place.flies * 2;
		}
	}
	// the textures of the next material go in place of these
	draw.textures_dirty = true;
	draw.cullface = cullface;
	apply_draw_state();
}

// the swarms of moths at the lit lamps (gfx::moths, opengl46_renderer::renderMoths()): a draw of ten moths (120 vertices made of
// their numbers, moths.vert) for each swarm, the atlas of the butterflies (its tiles of the moths) pushed at unit 4 (insects.frag)
void vulkan14_renderer::renderMoths(glm::mat4 const &future)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	auto const &swarms{gfx::Moths.Swarms()};
	if (swarms.empty() || (false == bool(ctx.textures)))
	{
		return;
	}
	auto *program{insectProgram(scene.mothsProgram, scene.mothsTried, "moths.vert")};
	if (program == nullptr)
	{
		return;
	}
	// the atlas made, or no swarm yet
	VkDescriptorImageInfo atlas;
	if (false == butterflyAtlas(atlas))
	{
		return;
	}
	auto const descriptors{insectTextures(atlas, VkDescriptorImageInfo{ctx.sampling.repeat_aniso, scene.white->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}, nullptr)};
	// as a model of a plain material (Diffuse 255, Specular 0)
	model_ubs.future = future;
	model_ubs.param[0] = glm::vec4(1.f);
	model_ubs.param[1] = glm::vec4(1.f, 0.f, 0.f, 1.f);
	model_ubs.param[2] = glm::vec4(0.f);
	model_ubs.emission = 0.f;
	model_ubs.alpha_mult = 1.f;
	model_ubs.opacity = 0.5f;
	if (false == bind_scene_pipeline(*program, *draw.targets, vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST))
	{
		return;
	}
	// the wings are single quads seen from both sides
	auto const cullface{draw.cullface};
	draw.cullface = false;
	apply_draw_state();
	glm::mat4 const view{OpenGLMatrices.data(GL_MODELVIEW)};
	auto const camera{m_renderpass.pass_camera.position()};
	for (auto const &swarm : swarms)
	{
		// the moths fly in the local axes of the body at the lamp
		model_ubs.set_modelview(gfx::LocalAxesView(glm::translate(view, glm::vec3{swarm.position - camera}), swarm.position));
		auto const block{push_draw_block()};
		if (block == ~0u)
		{
			break;
		}
		if (draw.set_dirty)
		{
			bind_pass_set();
		}
		scene.material_set.push(draw.commands, scene.scene_layout, descriptors.data());
		vk14::draw_constants constants;
		constants.draw = block;
		constants.flags = swarm.seed;
		// the clock of the insects, from 0 again every hour (moths.vert)
		constants.data[0] = glm::vec4{gfx::InsectPlaces::Time(), 0.f, 0.f, 0.f};
		constants.pad0 = 0;
		constants.pad1 = 0;
		push_constants(&constants);
		draw.commands->draw(120, 1, 0, 0);
		++draw.draws;
		m_renderpass.draw_stats.triangles += 40;
	}
	// the textures of the next material go in place of these
	draw.textures_dirty = true;
	draw.cullface = cullface;
	apply_draw_state();
}

// what the particles of the gpu are drawn with in the colour pass under way (opengl46_renderer::Particles_View())
gfx::gpu_particles::view vulkan14_renderer::particles_view() const
{
	gfx::gpu_particles::view view;
	view.modelview = OpenGLMatrices.data(GL_MODELVIEW);
	view.projection = OpenGLMatrices.data(GL_PROJECTION);
	view.camera = m_renderpass.pass_camera.position();
	view.height = static_cast<int>(m_draw->extent.height);
	view.soft = m_particlesoft;
	return view;
}

// the depth of the scene drawn so far copied for the particles of the gpu, which fade in front of it (opengl46_renderer::
// Setup_Particles_Depth()): the rendering is ended (which resolves the depth of many samples), the depth copied to the depth of
// the scene the pass sets read (the one of the contact shadows, as in the opengl renderer), and the rendering begun again
bool vulkan14_renderer::setup_particles_depth(std::size_t const Index)
{
	// the fading works out the distance from the depth as the contact shadows do (contact_shadows_wanted())
	auto &ctx{*m_context};
	auto &targets{ctx.scene.targets[Index]};
	if (auto const &draw{*m_draw}; Global.gfx_skippipeline || Global.bWireFrame || (false == draw.rendering) || (false == draw.resume.valid))
	{
		return false;
	}
	if (auto const &projection{scene_ubs.projection}; (projection[2][3] == 0.f) || (projection[2][2] != 0.f) || (projection[3][2] <= 0.f))
	{
		return false;
	}
	if ((false == bool(targets.scene_depth)) || (targets.scene_depth->desc().extent.width != targets.extent.width) || (targets.scene_depth->desc().extent.height != targets.extent.height))
	{
		vk14::image_desc desc;
		desc.format = VK_FORMAT_D32_SFLOAT;
		desc.extent = {targets.extent.width, targets.extent.height, 1};
		desc.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
		if (targets.scene_depth)
		{
			ctx.deletions.push(ctx.uploads.current_value(), [old = std::move(targets.scene_depth)]() { /* the captured objects are released here */ });
		}
		targets.scene_depth = std::make_shared<vk14::image>();
		if (false == targets.scene_depth->create(ctx.memory, desc, "scene depth"))
		{
			targets.scene_depth.reset();
			return false;
		}
	}
	auto const commands{m_commands};
	suspend_rendering();
	vk14::barriers(commands, {vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT),
	                          vk14::use_of(*targets.scene_depth, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT)});
	VkImageCopy2 region{};
	region.sType = VK_STRUCTURE_TYPE_IMAGE_COPY_2;
	region.srcSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
	region.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
	region.extent = {targets.extent.width, targets.extent.height, 1};
	VkCopyImageInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_INFO_2;
	copy.srcImage = targets.depth->handle();
	copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	copy.dstImage = targets.scene_depth->handle();
	copy.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	copy.regionCount = 1;
	copy.pRegions = &region;
	commands->copy_image2(&copy);
	vk14::barriers(commands, {vk14::use_of(*targets.scene_depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
	resume_rendering();
	return true;
}

// the smoke of the cpu (opengl46_particles)
void vulkan14_renderer::render_particles()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	walk_texture(0, m_smoketexture);
	// the smoke of the gpu, when its programs could be made; otherwise the particle manager simulates it on the cpu. a switch
	// takes effect from the next update of the manager
	auto const gpu{Global.gfx_smoke_gpu && scene.particles.smoke_available()};
	simulation::Particles.gpu(gpu);
	if (gpu)
	{
		if (Global.Smoke)
		{
			scene.particles.simulate_smoke(simulation::Particles, m_renderpass.pass_camera.position());
			m_renderpass.draw_stats.particles = static_cast<int>(scene.particles.render_smoke(particles_view()));
			// the compute passes ended the rendering, which a draw may not have begun again
			resume_rendering();
		}
		return;
	}
	if (false == Global.Smoke)
	{
		return;
	}
	auto const &camera{m_renderpass.pass_camera};
	std::multimap<float, smoke_source const &> sources;
	for (auto const &source : simulation::Particles.sequence())
	{
		if (false == camera.visible(source.area()))
		{
			continue;
		}
		sources.emplace(static_cast<float>(glm::length(camera.position() - source.area().center) - source.area().radius), source);
	}
	if (sources.empty())
	{
		return;
	}
	std::vector<particle_vertex> vertices;
	auto const camerarotation{glm::mat3(camera.modelview())};
	auto const shares{particle_cap::NearestFirst(sources, particle_cap::MOST_PARTICLES)};
	vertices.reserve(particle_cap::Total(shares) * billboard_vertices.size());
	particle_vertex vertex;
	for (auto const &[source, count] : shares)
	{
		auto const &sourcedata{*source};
		auto const particlecolor{glm::clamp(sourcedata.color() * (glm::vec3{Global.DayLight.ambient} + 0.35f * glm::vec3{Global.DayLight.diffuse}) * simulation::Environment.light_intensity(), glm::vec3{0.f}, glm::vec3{1.f})};
		for (auto const &particle : std::span{sourcedata.sequence()}.first(count))
		{
			vertex.color[0] = particlecolor.r;
			vertex.color[1] = particlecolor.g;
			vertex.color[2] = particlecolor.b;
			vertex.color.a = std::clamp(particle.opacity, 0.0f, 1.0f) * sourcedata.fade_in(particle.age);
			auto const offset{glm::vec3{particle.position - camera.position()}};
			auto const rotation{glm::angleAxis(particle.rotation, glm::vec3{0.f, 0.f, 1.f})};
			for (auto const &[billboardoffset, billboardtexture] : billboard_vertices)
			{
				vertex.position = offset + (rotation * billboardoffset * particle.size) * camerarotation;
				vertex.texture = billboardtexture;
				vertices.emplace_back(vertex);
			}
		}
	}
	m_renderpass.draw_stats.particles = static_cast<int>(vertices.size() / 6);
	auto const slice{ctx.ring.allocate(vertices.size() * sizeof(particle_vertex), 16)};
	if ((false == bool(slice)) || (false == bind_scene_pipeline(*scene.smoke, *draw.targets, vk14::blend_mode::scene_alpha, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)))
	{
		return;
	}
	std::memcpy(slice.data, vertices.data(), slice.size);
	apply_draw_state();
	draw.block = push_draw_block();
	if (draw.block == ~0u)
	{
		return;
	}
	if (draw.set_dirty)
	{
		bind_pass_set();
	}
	if (draw.textures_dirty)
	{
		push_textures();
	}
	vk14::draw_constants constants;
	constants.draw = draw.block;
	push_constants(&constants);
	VkDeviceSize const offset{slice.offset};
	draw.commands->bind_vertex_buffers(0, 1, &slice.buffer, &offset);
	draw.commands->draw(static_cast<std::uint32_t>(vertices.size()), 1, 0, 0);
	draw.vertices = VK_NULL_HANDLE;
	draw.userdata = VK_NULL_HANDLE;
}

void vulkan14_renderer::fetchPrecipitationTexture()
{
	if (auto const texture{m_precipitationchoice.changed(Global.Overcast, Global.Weather)}; texture.has_value())
		m_precipitationtexture = Fetch_Texture(*texture);
}

void vulkan14_renderer::turnPrecipitation()
{
	// the cone falls along the vertical: on a curved body it is drawn in the local axes of the body at the camera, the vectors of the
	// world taken into them
	if (auto const &body{world_geometry::current_body()}; body.curved())
		::glMultMatrixd(glm::value_ptr(glm::dmat4{glm::transpose(world_geometry::local_frame(body, Global.pCamera.Pos))}));
	// tilt the precipitation cone against the velocity vector for crude motion blur, include current wind vector while at it
	if (auto const velocity{world_geometry::to_local(Global.pCamera.Pos, simulation::Environment.precipitation().m_cameramove * -1.0) + glm::dvec3{simulation::Environment.wind()} * 0.5}; glm::length2(velocity) > 0.0)
	{
		auto const forward{glm::normalize(velocity)};
		auto left{glm::cross(forward, {0.0, 1.0, 0.0})};
		auto const rotationangle{std::min(45.0, ((FreeFlyModeFlag || simulation::Train == nullptr) ? 5 * glm::length(velocity) : simulation::Train->Dynamic()->GetVelocity() * 0.2))};
		::glRotated(rotationangle, left.x, 0.0, left.z);
	}
	if ((false == FreeFlyModeFlag) && (simulation::Train != nullptr))
	{
		// counter potential vehicle roll
		auto const roll{0.5 * glm::degrees(simulation::Train->Dynamic()->Roll())};
		if (roll != 0.0)
		{
			auto const forward{world_geometry::to_local(Global.pCamera.Pos, simulation::Train->Dynamic()->VectorFront())};
			::glRotated(roll, forward.x, 0.0, forward.z);
		}
	}
	if (!Global.iPause)
	{
		// oddly enough random streaks produce more natural looking rain than ones the eye can follow
		m_precipitationrotation = (Global.Weather == "rain:" ? LocalRandom() * 360 : 0.0);
	}
	::glRotated(m_precipitationrotation, 0.0, 1.0, 0.0);
}

void vulkan14_renderer::drawPrecipitation()
{
	auto &ctx{*m_context};
	auto const &scene{ctx.scene};
	auto &draw{*m_draw};
	auto const &mesh{precipitation()};
	auto const vertexslice{ctx.ring.allocate(mesh.vertices.size() * sizeof(glm::vec3), 16)};
	auto const uvslice{ctx.ring.allocate(mesh.uvs.size() * sizeof(glm::vec2), 16)};
	if (auto const indexslice{ctx.ring.allocate(mesh.indices.size() * sizeof(std::uint16_t), 16)}; vertexslice && uvslice && indexslice && bind_scene_pipeline(*scene.precipitation, *draw.targets, draw.blending ? vk14::blend_mode::scene_alpha : vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST))
	{
		std::memcpy(vertexslice.data, mesh.vertices.data(), vertexslice.size);
		std::memcpy(uvslice.data, mesh.uvs.data(), uvslice.size);
		std::memcpy(indexslice.data, mesh.indices.data(), indexslice.size);
		apply_draw_state();
		draw.block = push_draw_block();
		if (draw.block != ~0u)
		{
			if (draw.set_dirty)
			{
				bind_pass_set();
			}
			if (draw.textures_dirty)
			{
				push_textures();
			}
			vk14::draw_constants constants;
			constants.draw = draw.block;
			push_constants(&constants);
			std::array<VkBuffer, 2> const buffers{vertexslice.buffer, uvslice.buffer};
			std::array<VkDeviceSize, 2> const offsets{vertexslice.offset, uvslice.offset};
			draw.commands->bind_vertex_buffers(0, 2, buffers.data(), offsets.data());
			draw.commands->bind_index_buffer(indexslice.buffer, indexslice.offset, VK_INDEX_TYPE_UINT16);
			draw.commands->draw_indexed(static_cast<std::uint32_t>(mesh.indices.size()), 1, 0, 0, 0);
			draw.vertices = VK_NULL_HANDLE;
			draw.userdata = VK_NULL_HANDLE;
			draw.indices = VK_NULL_HANDLE;
		}
	}
}

// the rain and the snow of the cpu (opengl46_renderer::Render_precipitation(), opengl46_precipitation)
void vulkan14_renderer::render_precipitation()
{
	if (Global.Overcast <= 1.f)
	{
		return;
	}
	if (auto &scene{m_context->scene}; Global.gfx_precipitation_gpu && scene.particles.precipitation_available())
	{
		// the particles of the gpu: the overcast above 1 is how heavy the rain or snow is
		model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
		scene.particles.render_precipitation(particles_view(), Global.Weather == "snow:", std::clamp(Global.Overcast - 1.f, 0.f, 1.f), m_framestamp);
		resume_rendering();
		return;
	}
	fetchPrecipitationTexture();
	::glPushMatrix();
	turnPrecipitation();
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	model_ubs.param[0] = glm::mix(0.5f * (Global.DayLight.diffuse + Global.DayLight.ambient), colors::white, 0.5f * std::clamp((float)Global.fLuminance, 0.f, 1.f));
	model_ubs.param[1].x = simulation::Environment.precipitation().get_textureoffset();
	walk_texture(0, m_precipitationtexture);

	drawPrecipitation();
	::glPopMatrix();
}

// the lines the editor draws over the scene (opengl46_renderer::Render_editor_overlay())
void vulkan14_renderer::render_editor_overlay()
{
	if (false == EditorModeFlag || EditorOverlay.batches.empty())
	{
		return;
	}
	if (m_editor_overlay_revision != EditorOverlay.revision)
	{
		m_editor_overlay_revision = EditorOverlay.revision;
		if (m_editor_overlay_bank == null_handle)
		{
			m_editor_overlay_bank = Create_Bank();
		}
		auto const &batches{EditorOverlay.batches};
		for (std::size_t i = 0; i < batches.size(); ++i)
		{
			gfx::vertex_array vertices;
			vertices.reserve(batches[i].points.size());
			for (auto const &point : batches[i].points)
			{
				vertices.emplace_back(point, glm::vec3(0.f, 1.f, 0.f), glm::vec2());
			}
			gfx::userdata_array userdata;
			if (i >= m_editor_overlay_geometry.size())
			{
				m_editor_overlay_geometry.emplace_back();
			}
			auto &geometry{m_editor_overlay_geometry[i]};
			if (geometry != null_handle)
			{
				m_geometry.replace(vertices, userdata, geometry);
			}
			else if (false == vertices.empty())
			{
				geometry = m_geometry.create_chunk(vertices, userdata, m_editor_overlay_bank, batches[i].type);
			}
		}
	}
	auto &draw{*m_draw};
	::glPushMatrix();
	auto const origin{EditorOverlay.origin - m_renderpass.pass_camera.position()};
	::glTranslated(origin.x, origin.y, origin.z);
	draw.cullface = false;
	draw.depthmask_off = true;
	walk_program(walk_shader::line);
	// the program of the wires reads the sway and the ice from param[1] and param[2]: none for the lines of the overlay
	model_ubs.param[1] = glm::vec4(0.f);
	model_ubs.param[2] = glm::vec4(0.f);
	auto const &batches{EditorOverlay.batches};
	for (std::size_t i = 0; i < batches.size() && i < m_editor_overlay_geometry.size(); ++i)
	{
		if (batches[i].points.empty() || m_editor_overlay_geometry[i] == null_handle)
		{
			continue;
		}
		model_ubs.param[0] = batches[i].color;
		walk_draw(m_editor_overlay_geometry[i]);
		++m_renderpass.draw_stats.drawcalls;
	}
	draw.depthmask_off = false;
	draw.cullface = true;
	::glPopMatrix();
}

// a pass of the post-processing: the fragment shader over the whole of the target, reading the images and the exposure
void vulkan14_renderer::post_pass(char const *Fragment, vk14::image &Target, std::vector<vk14::image *> const &Inputs, vk14::draw_constants const &Constants, char const *Pass, unsigned const Repeated)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const commands{m_commands};
	VkExtent2D const extent{Target.desc().extent.width, Target.desc().extent.height};
	std::vector uses{vk14::use_of(Target, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access)};
	for (auto *input : Inputs)
	{
		uses.push_back(vk14::use_of(*input, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, sampled_access));
	}
	if (Pass != nullptr)
	{
		ctx.passes.begin_pass(Pass, uses);
	}
	else
	{
		vk14::barriers(commands, uses);
	}
	auto const pipeline{post_pipeline(Fragment, static_cast<int>(Target.desc().format))};
	if (pipeline == nullptr)
	{
		return;
	}
	VkClearValue clear{};
	auto attachment{attachment_info(Target.view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, false, clear)};
	attachment.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	commands->begin_rendering(&rendering);
	vk14::set_draw_state(commands, extent);
	commands->bind_pipeline(VK_PIPELINE_BIND_POINT_GRAPHICS, reinterpret_cast<VkPipeline>(pipeline));
	commands->set_primitive_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP);
	std::array<vk14::descriptor, vk14::bindings::POST_TEXTURES + 1> descriptors;
	for (std::size_t i = 0; i < vk14::bindings::POST_TEXTURES; ++i)
	{
		auto const *input{i < Inputs.size() ? Inputs[i] : Inputs.front()};
		// a depth as the opengl renderer reads its depth targets (filtered where the device can, the farthest depth past the edges)
		auto const depth{input->desc().format == VK_FORMAT_D32_SFLOAT};
		auto const repeated{(i < Inputs.size()) && ((Repeated & (1u << i)) != 0)};
		auto sampler{ctx.sampling.clamp_linear};
		if (repeated)
		{
			sampler = ctx.sampling.repeat_nearest;
		}
		else if (depth)
		{
			sampler = ctx.sampling.depth;
		}
		descriptors[i] = vk14::image_descriptor(sampler, input->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
	}
	descriptors[vk14::bindings::POST_EXPOSURE_SSBO] = vk14::buffer_descriptor(scene.exposure.data.handle(), 0, sizeof(gl::exposure_data));
	scene.post_set.push(commands, scene.post_layout, descriptors.data());
	VkPushConstantsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PUSH_CONSTANTS_INFO;
	info.layout = scene.post_layout;
	info.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	info.size = sizeof(Constants);
	info.pValues = &Constants;
	commands->push_constants2(&info);
	commands->draw(4, 1, 0, 0);
	commands->end_rendering();
}

// the inputs of dlss, metalfx or fsr of the main viewport: the velocities of the sky, which has none drawn, from the motion of the camera;
// the exposure of the tonemapping in a texel, where it's asked for
vk14::image *vulkan14_renderer::renderUpscalerInputs(std::size_t const index, bool const exposure)
{
	auto const &targets{m_context->scene.targets[index]};
	vk14::draw_constants motion;
	auto const &reprojection{m_taa.reprojection()};
	for (int column = 0; column < 4; ++column)
	{
		motion.data[2 + column] = reprojection[column];
	}
	post_pass("postfx_dlss_motion.frag", *targets.dlss_motion, {targets.motion_image.get(), targets.depth.get()}, motion, "dlss inputs");
	if (false == exposure)
	{
		return nullptr;
	}
	vk14::draw_constants constants;
	constants.data[0] = gfx::exposure_settings::tonemap_params(0);
	post_pass("postfx_dlss_exposure.frag", *targets.dlss_exposure, {targets.colour.get()}, constants);
	return targets.dlss_exposure.get();
}

// the inputs read and the output written by the passes of the library of an upscaler, whichever stages they are
void vulkan14_renderer::beginUpscalerPass(char const *name, std::size_t const index, vk14::image *const exposure)
{
	auto &ctx{*m_context};
	auto const &targets{ctx.scene.targets[index]};
	auto const stage{VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT};
	std::vector uses{vk14::use_of(*targets.colour, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, VK_ACCESS_2_SHADER_READ_BIT),
	                 vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, VK_ACCESS_2_SHADER_READ_BIT),
	                 vk14::use_of(*targets.dlss_motion, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, VK_ACCESS_2_SHADER_READ_BIT),
	                 vk14::use_of(*targets.dlss_output, VK_IMAGE_LAYOUT_GENERAL, stage, VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT)};
	if (exposure != nullptr)
	{
		uses.push_back(vk14::use_of(*exposure, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, VK_ACCESS_2_SHADER_READ_BIT));
	}
	ctx.passes.begin_pass(name, uses);
}

// dlss of the main viewport (gfx.antialiasing dlss): its inputs made, then its evaluation into the output of the size of the window
void vulkan14_renderer::render_dlss(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto const &targets{ctx.scene.targets[Index]};
	auto *const exposure{renderUpscalerInputs(Index, false == Global.gfx_dlss_autoexposure)};
	beginUpscalerPass("dlss", Index, exposure);
	vk14::dlss::frame_inputs inputs;
	inputs.colour = targets.colour.get();
	inputs.depth = targets.depth.get();
	inputs.motion = targets.dlss_motion.get();
	inputs.exposure = exposure;
	inputs.output = targets.dlss_output.get();
	inputs.jitter = m_taa.jitter();
	inputs.reset = m_dlssreset || (false == m_taa.history_valid());
	inputs.frame_time = static_cast<float>(Timer::GetDeltaRenderTime() * 1000.0);
	ctx.dlss.evaluate(*m_commands, inputs, ctx.deletions, ctx.uploads.current_value());
	m_dlssreset = false;
	ctx.passes.end_pass();
}

bool vulkan14_renderer::dlss_active() const
{
	return (m_dlssrender.x > 0) && Global.gfx_dlss() && m_context && m_context->dlss.available() && (false == m_context->dlss.failed());
}

#ifdef __APPLE__
// metalfx of the main viewport (gfx.antialiasing metalfx): its inputs made and put in the states it reads and writes them in, then the
// frame split: the scaler runs on the metal queue between the two submits (vulkan14metalfx.h)
void vulkan14_renderer::renderMetalfx(std::size_t const index)
{
	auto &ctx{*m_context};
	auto const &targets{ctx.scene.targets[index]};
	auto *const exposure{renderUpscalerInputs(index, true)};
	beginUpscalerPass("metalfx", index, exposure);
	ctx.passes.end_pass();
	m_commands->split();
	metalfxInputs.colour = targets.colour->handle();
	metalfxInputs.depth = targets.depth->handle();
	metalfxInputs.motion = targets.dlss_motion->handle();
	metalfxInputs.exposure = exposure->handle();
	metalfxInputs.output = targets.dlss_output->handle();
	metalfxInputs.jitter = m_taa.jitter();
	metalfxInputs.reset = m_dlssreset || (false == m_taa.history_valid());
	metalfxFrame = true;
	m_dlssreset = false;
}
#endif

// fsr of the main viewport (gfx.antialiasing fsr): its inputs made, then its dispatch into the output of the size of the window
void vulkan14_renderer::renderFsr(std::size_t const index)
{
	auto &ctx{*m_context};
	auto const &targets{ctx.scene.targets[index]};
	auto *const exposure{renderUpscalerInputs(index, true)};
	beginUpscalerPass("fsr", index, exposure);
	vk14::Fsr::FrameInputs inputs;
	inputs.colour = targets.colour.get();
	inputs.depth = targets.depth.get();
	inputs.motion = targets.dlss_motion.get();
	inputs.exposure = exposure;
	inputs.output = targets.dlss_output.get();
	inputs.jitter = m_taa.jitter();
	inputs.reset = m_dlssreset || (false == m_taa.history_valid());
	inputs.frameTime = static_cast<float>(Timer::GetDeltaRenderTime() * 1000.0);
	inputs.znear = m_colorpass.znear;
	inputs.zfar = m_colorpass.zfar;
	auto const yscale{m_generationcamera.projection[1][1]};
	inputs.fov = (yscale > 0.f ? 2.f * std::atan(1.f / yscale) : glm::radians(45.f));
	ctx.fsr.Evaluate(*m_commands, inputs, ctx.deletions, ctx.uploads.current_value());
	m_dlssreset = false;
	ctx.passes.end_pass();
}

bool vulkan14_renderer::fsrActive() const
{
	return (m_dlssrender.x > 0) && Global.GfxFsr() && m_context && m_context->fsr.Available() && (false == m_context->fsr.Failed());
}

std::uint32_t vulkan14_renderer::upscalerJitterPhases() const
{
	if (fsrActive())
	{
		return m_context->fsr.JitterPhases();
	}
#ifdef __APPLE__
	if (metalfxActive())
	{
		return m_context->metalfx.JitterPhases();
	}
#endif
	return m_context->dlss.jitter_phases();
}

bool vulkan14_renderer::generationActive() const
{
#ifdef __APPLE__
	if (metalfxActive())
	{
		return m_context->metalfx.Interpolating();
	}
#endif
	return dlss_active() && (false == m_context->dlss.generation_failed());
}

bool vulkan14_renderer::metalfxActive() const
{
#ifdef __APPLE__
	return (m_dlssrender.x > 0) && Global.GfxMetalfx() && m_context && m_context->metalfx.Available() && (false == m_context->metalfx.Failed());
#else
	return false;
#endif
}

namespace
{

// the unorm format with the bits of a format of a window (a storage image can't be srgb)
VkFormat unorm_format(VkFormat const Format)
{
	switch (Format)
	{
	case VK_FORMAT_B8G8R8A8_SRGB:
		return VK_FORMAT_B8G8R8A8_UNORM;
	case VK_FORMAT_R8G8B8A8_SRGB:
		return VK_FORMAT_R8G8B8A8_UNORM;
	case VK_FORMAT_A8B8G8R8_SRGB_PACK32:
		return VK_FORMAT_A8B8G8R8_UNORM_PACK32;
	default:
		return Format;
	}
}

} // namespace

// the images of the frame generation for the size and the format of the main window; false: they can't be had
bool vulkan14_renderer::prepare_generation(std::size_t const Index)
{
#ifdef __APPLE__
	if (metalfxActive())
	{
		return prepareMetalfxGeneration(Index);
	}
#endif
	auto &ctx{*m_context};
	auto &generation{ctx.scene.generation};
	auto const &window{*ctx.windows[m_viewports[Index].window]};
	auto const extent{window.extent()};
	auto const windowformat{window.format()};
	if (generation.backbuffer && (generation.extent.width == extent.width) && (generation.extent.height == extent.height) && (generation.window_format == windowformat))
	{
		return true;
	}
	if (generation.unusable == windowformat)
	{
		return false;
	}
	auto const features = [&](VkFormat const Format) {
		VkFormatProperties properties{};
		vkGetPhysicalDeviceFormatProperties(ctx.device.physical(), Format, &properties);
		return properties.optimalTilingFeatures;
	};
	VkFormatFeatureFlags const needed{VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT | VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_TRANSFER_SRC_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT};
	// the bits of the format of the window, copied to it; or else rgba, blitted to it
	auto format{unorm_format(windowformat)};
	auto blit{false};
	if ((features(format) & needed) != needed)
	{
		format = VK_FORMAT_R8G8B8A8_UNORM;
		blit = true;
		// a blit to an srgb window would encode the colour encoded already
		if (((features(format) & (needed | VK_FORMAT_FEATURE_BLIT_SRC_BIT)) != (needed | VK_FORMAT_FEATURE_BLIT_SRC_BIT)) || ((features(windowformat) & VK_FORMAT_FEATURE_BLIT_DST_BIT) == 0) || window.srgb())
		{
			generation.unusable = windowformat;
			vk14::log_info(std::format("gfx.framegeneration: the format {} of the main window can't be given the frames, they aren't generated", static_cast<int>(windowformat)));
			return false;
		}
	}
	vk14::generation_targets fresh;
	fresh.extent = extent;
	fresh.window_format = windowformat;
	fresh.format = format;
	fresh.blit = blit;
	auto make = [&](std::shared_ptr<vk14::image> &Image, VkImageUsageFlags const Usage, char const *Name) {
		vk14::image_desc desc;
		desc.format = format;
		desc.extent = {extent.width, extent.height, 1};
		desc.usage = Usage | VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
		Image = std::make_shared<vk14::image>();
		if (false == Image->create(ctx.memory, desc, Name))
		{
			Image.reset();
			return false;
		}
		return true;
	};
	auto ok{make(fresh.backbuffer, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, "frame generation backbuffer") && make(fresh.hudless, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, "frame generation hudless")};
	for (std::uint32_t i = 0; ok && (i < m_generated); ++i)
	{
		ok = make(fresh.outputs[i], VK_IMAGE_USAGE_TRANSFER_DST_BIT, "frame generated");
	}
	// what was made for the window before goes once the frames which use it are done
	ctx.deletions.push(ctx.uploads.current_value(), [old = std::move(generation)]() { /* the captured objects are released here */ });
	if (false == ok)
	{
		generation = vk14::generation_targets{};
		generation.unusable = windowformat;
		vk14::log_error(std::format("gfx.framegeneration: the images for the window of {}x{} can't be made, the frames aren't generated", extent.width, extent.height));
		return false;
	}
	generation = std::move(fresh);
	return true;
}

// the depth and the velocities of the main view turned the way up of the window, for the frame generation (after dlss, which made
// the velocities of the sky)
void vulkan14_renderer::flip_generation_inputs(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto &generation{ctx.scene.generation};
	auto const &targets{ctx.scene.targets[Index]};
	if ((false == static_cast<bool>(targets.dlss_motion)) || (false == static_cast<bool>(targets.depth)))
	{
		return;
	}
	if (auto const render{targets.extent}; (false == static_cast<bool>(generation.depth)) || (generation.render.width != render.width) || (generation.render.height != render.height))
	{
		auto make = [&](std::shared_ptr<vk14::image> &Image, VkFormat const Format, char const *Name) {
			vk14::image_desc desc;
			desc.format = Format;
			desc.extent = {render.width, render.height, 1};
			desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
			Image = std::make_shared<vk14::image>();
			if (false == Image->create(ctx.memory, desc, Name))
			{
				Image.reset();
				return false;
			}
			return true;
		};
		ctx.deletions.push(ctx.uploads.current_value(), [depth = std::move(generation.depth), motion = std::move(generation.motion)]() { /* the captured objects are released here */ });
		generation.depth.reset();
		generation.motion.reset();
		generation.render = {0, 0};
		if ((false == make(generation.depth, VK_FORMAT_R32_SFLOAT, "frame generation depth")) || (false == make(generation.motion, VK_FORMAT_R16G16_SFLOAT, "frame generation velocity")))
		{
			generation.depth.reset();
			generation.motion.reset();
			return;
		}
		generation.render = render;
	}
	post_pass("postfx_fg_flip.frag", *generation.depth, {targets.depth.get()}, vk14::draw_constants{}, "frame generation inputs");
	post_pass("postfx_fg_flip.frag", *generation.motion, {targets.dlss_motion.get()}, vk14::draw_constants{});
	m_generationinputs = true;
}

// the main window with the frames generated by dlss: the frame without the user interface and with it, the frames generated from it
// and the last one, all of them copied to the images of the window acquired for them. without what the frame generation needs (its
// images, the inputs of the frame) every image of the window gets the frame drawn
void vulkan14_renderer::render_generation(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &generation{scene.generation};
	auto &window{*ctx.windows[m_viewports[Index].window]};
	auto const count{std::min<std::uint32_t>(window.generated_count(), m_generated)};
	auto const extent{window.extent()};
	auto const drawn{(Index < scene.targets.size()) && scene.targets[Index].output};
	VkClearValue clear{};
	clear.color = {{0.f, 0.f, 0.f, 1.f}};
	auto metal{false};
#ifdef __APPLE__
	metal = metalfxActive();
#endif
	if (auto const ready{drawn && m_generationinputs && (metal || (generation.backbuffer && generation.depth && (generation.extent.width == extent.width) && (generation.extent.height == extent.height)))}; false == ready)
	{
		for (std::uint32_t i = 0; i <= window.generated_count(); ++i)
		{
			drawGenerationImage(Index, i, drawn ? scene.targets[Index].output.get() : nullptr);
		}
#ifdef __APPLE__
		if (drawn && metal)
		{
			keepMetalfxOutput(Index);
		}
#endif
		presentGenerationImages(Index);
		return;
	}
#ifdef __APPLE__
	if (metal)
	{
		renderMetalfxGeneration(Index);
		return;
	}
#endif

	// the frame without the user interface, and with it
	auto drawto = [&](vk14::image &Target, bool const Ui, char const *Pass) {
		ctx.passes.begin_pass(Pass, {vk14::use_of(Target, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access)});
		auto attachment{attachment_info(Target.view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, clear)};
		VkRenderingInfo rendering{};
		rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
		rendering.renderArea = {{0, 0}, extent};
		rendering.layerCount = 1;
		rendering.colorAttachmentCount = 1;
		rendering.pColorAttachments = &attachment;
		m_commands->begin_rendering(&rendering);
		present_viewport(Index, &Target);
		if (Ui)
		{
			ctx.imgui.record(m_commands, extent, Target.desc().format, false);
		}
		m_commands->end_rendering();
		ctx.passes.end_pass();
	};
	drawto(*generation.hudless, false, "frame generation hudless");
	drawto(*generation.backbuffer, true, "ui");

	// the frames between the last one and this one, by the passes of the library, whichever stages they are
	auto const stage{VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT};
	auto const read{VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT};
	std::vector uses{vk14::use_of(*generation.backbuffer, VK_IMAGE_LAYOUT_GENERAL, stage, read), vk14::use_of(*generation.hudless, VK_IMAGE_LAYOUT_GENERAL, stage, read),
	                                  vk14::use_of(*generation.depth, VK_IMAGE_LAYOUT_GENERAL, stage, read), vk14::use_of(*generation.motion, VK_IMAGE_LAYOUT_GENERAL, stage, read)};
	vk14::dlss::generation_inputs inputs;
	inputs.backbuffer = generation.backbuffer.get();
	inputs.hudless = generation.hudless.get();
	inputs.depth = generation.depth.get();
	inputs.motion = generation.motion.get();
	for (std::uint32_t i = 0; i < count; ++i)
	{
		uses.push_back(vk14::use_of(*generation.outputs[i], VK_IMAGE_LAYOUT_GENERAL, stage, read | VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT));
		inputs.outputs.push_back(generation.outputs[i].get());
	}
	ctx.passes.begin_pass("frame generation", uses);
	auto const &camera{m_generationcamera};
	inputs.view_to_clip = camera.projection;
	inputs.clip_to_previous_clip = m_taa.reprojection_without_offset();
	inputs.position = camera.position;
	// the axes of the view in the world: the rows of the rotation of the world to the view (the view looks along its -z)
	inputs.right = glm::vec3{camera.view[0][0], camera.view[1][0], camera.view[2][0]};
	inputs.up = glm::vec3{camera.view[0][1], camera.view[1][1], camera.view[2][1]};
	inputs.forward = -glm::vec3{camera.view[0][2], camera.view[1][2], camera.view[2][2]};
	inputs.znear = m_colorpass.znear;
	inputs.zfar = m_colorpass.zfar;
	auto const yscale{camera.projection[1][1]};
	inputs.fov = (yscale > 0.f ? 2.f * std::atan(1.f / yscale) : glm::radians(45.f));
	inputs.aspect = ((camera.projection[0][0] > 0.f) ? yscale / camera.projection[0][0] : 1.f);
	inputs.jitter = m_taa.jitter();
	// its history is of no use after a frame without it (minimized, not drawn, without the images)
	inputs.reset = (false == m_taa.history_valid()) || (m_generationframe + 1 != ctx.framecount);
	m_generationframe = ctx.framecount;
	ctx.dlss.generate(*m_commands, inputs, ctx.deletions, ctx.uploads.current_value());
	ctx.passes.end_pass();

	// the frames to the images of the window: the ones generated first, in the order they are shown, then the one drawn
	auto const transfer{VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT};
	std::vector copies{vk14::use_of(*generation.backbuffer, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, transfer, VK_ACCESS_2_TRANSFER_READ_BIT),
	                                    window.use(VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, transfer, VK_ACCESS_2_TRANSFER_WRITE_BIT)};
	for (std::uint32_t i = 0; i < window.generated_count(); ++i)
	{
		auto &source{*generation.outputs[std::min(i, count - 1)]};
		copies.push_back(vk14::use_of(source, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, transfer, VK_ACCESS_2_TRANSFER_READ_BIT));
		copies.push_back(window.generated_use(i, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, transfer, VK_ACCESS_2_TRANSFER_WRITE_BIT));
	}
	ctx.passes.begin_pass("frame generation to the window", copies);
	for (std::uint32_t i = 0; i < window.generated_count(); ++i)
	{
		sendToWindow(m_commands, *generation.outputs[std::min(i, count - 1)], window.generated_image(i), extent, generation.blit);
	}
	sendToWindow(m_commands, *generation.backbuffer, window.image(), extent, generation.blit);
	ctx.passes.end_pass();
	presentGenerationImages(Index);
}

void vulkan14_renderer::drawGenerationImage(std::size_t const Index, std::uint32_t const Image, vk14::image const *Source)
{
	auto &ctx{*m_context};
	auto &window{*ctx.windows[m_viewports[Index].window]};
	auto const extent{window.extent()};
	auto const last{Image == window.generated_count()};
	VkClearValue clear{};
	clear.color = {{0.f, 0.f, 0.f, 1.f}};
	ctx.passes.begin_pass(last ? "ui" : "frame generation: the frame again",
	                      {last ? window.use(VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access) : window.generated_use(Image, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access)});
	auto attachment{attachment_info(last ? window.view() : window.generated_view(Image), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, clear)};
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	m_commands->begin_rendering(&rendering);
	if (Source != nullptr)
	{
		present_viewport(Index, nullptr, Source);
	}
	// the user interface in each of them (kept for the next one but the last)
	ctx.imgui.record(m_commands, extent, window.format(), window.srgb(), false == last);
	m_commands->end_rendering();
	ctx.passes.end_pass();
}

void vulkan14_renderer::presentGenerationImages(std::size_t const Index)
{
	auto &window{*m_context->windows[m_viewports[Index].window]};
	std::vector presents{window.use(VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE)};
	for (std::uint32_t i = 0; i < window.generated_count(); ++i)
	{
		presents.push_back(window.generated_use(i, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE));
	}
	vk14::barriers(m_commands, presents);
}

#ifdef __APPLE__
// the images of the frame interpolation of metalfx for the output of the main viewport: the output of the frame before and the frame
// interpolated, in its format and size; false: they can't be had
bool vulkan14_renderer::prepareMetalfxGeneration(std::size_t const index)
{
	auto &ctx{*m_context};
	auto &generation{ctx.scene.generation};
	if ((index >= ctx.scene.targets.size()) || (false == static_cast<bool>(ctx.scene.targets[index].output)))
	{
		return false;
	}
	auto const &output{*ctx.scene.targets[index].output};
	auto const extent{VkExtent2D{output.desc().extent.width, output.desc().extent.height}};
	if (generation.previous && generation.outputs[0] && (generation.extent.width == extent.width) && (generation.extent.height == extent.height) && (generation.format == output.desc().format))
	{
		return true;
	}
	if (generation.unusable == output.desc().format)
	{
		return false;
	}
	vk14::generation_targets fresh;
	fresh.extent = extent;
	fresh.format = output.desc().format;
	auto make = [&ctx, &fresh](std::shared_ptr<vk14::image> &image, VkImageUsageFlags const usage, char const *name) {
		vk14::image_desc desc;
		desc.format = fresh.format;
		desc.extent = {fresh.extent.width, fresh.extent.height, 1};
		desc.usage = usage | VK_IMAGE_USAGE_SAMPLED_BIT;
		desc.metal = true;
		image = std::make_shared<vk14::image>();
		if (false == image->create(ctx.memory, desc, name))
		{
			image.reset();
			return false;
		}
		return true;
	};
	auto const ok{make(fresh.previous, VK_IMAGE_USAGE_TRANSFER_DST_BIT, "frame interpolation previous") && make(fresh.outputs[0], VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, "frame interpolated")};
	ctx.deletions.push(ctx.uploads.current_value(), [old = std::move(generation)]() {});
	if (false == ok)
	{
		generation = vk14::generation_targets{};
		generation.unusable = fresh.format;
		vk14::log_error(std::format("gfx.framegeneration: the images of metalfx for {}x{} can't be made, the frames aren't generated", extent.width, extent.height));
		return false;
	}
	generation = std::move(fresh);
	return true;
}

// the frame between the frame before and this one, on the metal queue between the second and the third submit of the frame, then the
// frames to the images of the window, each with the user interface: the one interpolated first, then the one drawn. the output of this
// one is kept for the next frame
void vulkan14_renderer::renderMetalfxGeneration(std::size_t const index)
{
	auto &ctx{*m_context};
	auto &generation{ctx.scene.generation};
	auto const &targets{ctx.scene.targets[index]};
	auto const &window{*ctx.windows[m_viewports[index].window]};
	auto const stage{VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT};
	auto const read{VK_ACCESS_2_SHADER_READ_BIT};
	ctx.passes.begin_pass("metalfx frame interpolation",
	                      {vk14::use_of(*targets.output, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, read), vk14::use_of(*generation.previous, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, read),
	                       vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, read), vk14::use_of(*targets.dlss_motion, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, stage, read),
	                       vk14::use_of(*generation.outputs[0], VK_IMAGE_LAYOUT_GENERAL, stage, read | VK_ACCESS_2_SHADER_WRITE_BIT)});
	ctx.passes.end_pass();
	m_commands->splitAgain();
	auto &inputs{metalfxInterpolation};
	inputs.colour = targets.output->handle();
	inputs.previous = generation.previous->handle();
	inputs.depth = targets.depth->handle();
	inputs.motion = targets.dlss_motion->handle();
	inputs.output = generation.outputs[0]->handle();
	inputs.jitter = m_taa.jitter();
	inputs.deltaTime = static_cast<float>(Timer::GetDeltaRenderTime());
	auto const &projection{m_generationcamera.projection};
	inputs.fieldOfView = (projection[1][1] > 0.f ? glm::degrees(2.f * std::atan(1.f / projection[1][1])) : 45.f);
	inputs.aspect = ((projection[0][0] > 0.f) ? projection[1][1] / projection[0][0] : 1.f);
	inputs.znear = m_colorpass.znear;
	inputs.zfar = m_colorpass.zfar;
	// the output kept is of no use after a frame without it (minimized, not drawn, the images made anew)
	inputs.reset = (false == generation.previous_valid) || (false == m_taa.history_valid()) || (m_generationframe + 1 != ctx.framecount);
	m_generationframe = ctx.framecount;
	metalfxInterpolationFrame = true;

	// the frame interpolated, written on the metal queue, read as the output of the viewport is (present_viewport()); in the third submit
	ctx.passes.begin_pass("metalfx frame interpolated", {vk14::use_of(*generation.outputs[0], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, read)});
	ctx.passes.end_pass();
	for (std::uint32_t i = 0; i < window.generated_count(); ++i)
	{
		drawGenerationImage(index, i, generation.outputs[0].get());
	}
	drawGenerationImage(index, window.generated_count(), targets.output.get());
	keepMetalfxOutput(index);
	presentGenerationImages(index);
}

void vulkan14_renderer::keepMetalfxOutput(std::size_t const index)
{
	auto &ctx{*m_context};
	auto &generation{ctx.scene.generation};
	if ((m_generated == 0) || (false == metalfxActive()) || (false == generationActive()) || (false == prepareMetalfxGeneration(index)))
	{
		return;
	}
	auto const &targets{ctx.scene.targets[index]};
	ctx.passes.begin_pass("frame interpolation: the output kept", {vk14::use_of(*targets.output, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT),
	                                                               vk14::use_of(*generation.previous, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT)});
	VkImageCopy2 region{};
	region.sType = VK_STRUCTURE_TYPE_IMAGE_COPY_2;
	region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
	region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
	region.extent = {generation.extent.width, generation.extent.height, 1};
	VkCopyImageInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_INFO_2;
	copy.srcImage = targets.output->handle();
	copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	copy.dstImage = generation.previous->handle();
	copy.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	copy.regionCount = 1;
	copy.pRegions = &region;
	m_commands->copy_image2(&copy);
	ctx.passes.end_pass();
	generation.previous_valid = true;
	m_generationframe = ctx.framecount;
}
#endif

vk14::image *vulkan14_renderer::renderUpscaled(std::size_t const Index)
{
	auto const &targets{m_context->scene.targets[Index]};
#ifdef __APPLE__
	if (metalfxActive())
	{
		renderMetalfx(Index);
	}
	else
#endif
	if (fsrActive())
	{
		renderFsr(Index);
	}
	else
	{
		render_dlss(Index);
	}
	auto *output{targets.dlss_output.get()};
	if ((m_generatedframe > 0) && m_viewports[Index].main)
	{
#ifdef __APPLE__
		// metalfx takes the output with the depth and the velocities the scaler took, the way they are
		m_generationinputs = metalfxActive();
		if (false == m_generationinputs)
#endif
		{
			flip_generation_inputs(Index);
		}
	}
	return output;
}

vk14::image *vulkan14_renderer::blendTemporal(std::size_t const Index)
{
	auto const &targets{m_context->scene.targets[Index]};
	auto const target{m_taa.target()};
	vk14::draw_constants constants;
	// the near plane gives the distance of the pixels from their depth
	constants.data[0] = glm::vec4{m_taa.history_valid() ? 1.f : 0.f, m_colorpass.znear, 0.f, 0.f};
	auto const &reprojection{m_taa.reprojection()};
	for (int column = 0; column < 4; ++column)
	{
		constants.data[2 + column] = reprojection[column];
	}
	post_pass("postfx_taa.frag", *targets.taa_history[target], {targets.colour.get(), targets.motion_image.get(), targets.depth.get(), targets.taa_history[1 - target].get()}, constants, "temporal anti-aliasing");
	return targets.taa_history[target].get();
}

vk14::image *vulkan14_renderer::blurMotion(std::size_t const Index, vk14::image &Source, bool const Motionblur)
{
	auto const &targets{m_context->scene.targets[Index]};
	vk14::draw_constants constants;
	constants.data[0].x = static_cast<float>(Motionblur ? m_framerate / (1.0 / Global.gfx_postfx_motionblur_shutter) : 0.0);
	// with the frames generated by dlss each frame drawn is shown for a part of its time: the blur as much shorter (the guide of
	// the frame generation)
	if (m_generationinputs && m_viewports[Index].main)
	{
		constants.data[0].x /= static_cast<float>(1 + m_generatedframe);
	}
	post_pass("postfx_motionblur.frag", *targets.blurred, {&Source, targets.motion_image.get(), targets.depth.get()}, constants, "resolve, ambient occlusion, motion blur");
	return targets.blurred.get();
}

void vulkan14_renderer::tonemapViewport(std::size_t const Index, vk14::image *Hdr, vk14::image *Bloom)
{
	auto const &targets{m_context->scene.targets[Index]};
	vk14::draw_constants tonemap;
	tonemap.data[0] = gfx::exposure_settings::tonemap_params(Bloom != nullptr ? targets.bloom_sizes.size() : 0);
	// the dither goes to the last pass before the window: the chromatic aberration, when it follows
	tonemap.data[1] = glm::vec4{targets.aberration ? 0.f : 1.f, gfx::exposure_settings::white_balance()};
	std::vector const tonemapinput{Hdr, (Bloom != nullptr ? Bloom : Hdr)};
	if (targets.aberration && targets.tonemapped)
	{
		post_pass("postfx_tonemapping.frag", *targets.tonemapped, tonemapinput, tonemap, "tonemapping, output");
		post_pass("postfx_chromaticaberration.frag", *targets.output, {targets.tonemapped.get()}, vk14::draw_constants{});
	}
	else
	{
		post_pass("postfx_tonemapping.frag", *targets.output, tonemapinput, tonemap, "tonemapping, output");
	}
}

// the post-processing of a viewport: from the colour of the scene to its output, which the window shows (the part of
// opengl46_renderer::Render_pass() after the colour pass)
void vulkan14_renderer::render_post(std::size_t const Index, bool const Motionblur)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &targets{scene.targets[Index]};
	auto const commands{m_commands};

	// the occlusion goes into the image before the blur, which smears both alike. the targets are there only when it was on as they
	// were made. in the light of the surfaces it's in the image already
	auto const aomode{((targets.ssao != nullptr) && (false == m_aolighting)) ? Global.gfx_postfx_ao : 0};
	m_aolighting = false;
	if (aomode != 0)
	{
		ctx.passes.begin_pass("ambient occlusion");
		render_ao(Index, aomode);
	}
	auto *hdr{targets.colour.get()};
	// dlss, metalfx or fsr: the scene anti-aliased and upscaled to the window, into the images the rest of the post-processing reads
	if (m_motionhistory && targets.dlss && targets.dlss_output && targets.dlss_motion && targets.motion_image && upscalerActive())
	{
		hdr = renderUpscaled(Index);
	}
	// the temporal anti-aliasing: the scene blended into its history (the motion blur takes the result)
	if (m_motionhistory && targets.taa && targets.taa_history[0] && targets.taa_history[1] && targets.motion_image)
	{
		hdr = blendTemporal(Index);
	}
	// the image before the blur is the one the reflections of the next frame take
	if (m_ssrframe && m_viewports[Index].main)
	{
		store_ssr_history(Index, *hdr);
	}
	m_ssrframe = false;
	// the pass of the motion blur: with Motionblur, and also when a glass in the view may ask it in the velocity target for the
	// picture in its drops and its haze (mat_rain_windscreen, mat_bugs_windscreen, mat_snow_windscreen), standing still, with the
	// motion blur off and with any anti-aliasing. the motion is blurred only with Motionblur (by 0 otherwise)
	if (targets.blurred && targets.motion_image && (Motionblur || ctx.scene.water.wants_glass_requests()))
	{
		hdr = blurMotion(Index, *hdr, Motionblur);
	}
	ctx.passes.begin_pass("exposure, bloom");
	// the exposure follows the main view; the other viewports use it too
	if (Global.gfx_postfx_autoexposure && m_viewports[Index].main)
	{
		measure_exposure(*hdr);
	}
	vk14::image *bloom{nullptr};
	if (Global.gfx_postfx_bloom)
	{
		bloom = render_bloom(Index, *hdr);
	}
	tonemapViewport(Index, hdr, bloom);
	// the lights of the clusters of the pixels over the image, for the debugging of the lights (the clusters are those of the size the
	// scene is drawn at, which dlss upscales)
	if (Global.gfx_lights_clusterheatmap && (false == targets.dlss))
	{
		render_cluster_heatmap(Index);
	}
	vk14::barriers(commands, {vk14::use_of(*targets.output, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, sampled_access)});
}

namespace
{

// the full screen quad of the post-processing (quad.vert) with Pipeline into the rendering begun, of the size Extent: Image at every
// texture binding of the post set, the parameters in Constants
void drawPostQuad(vk14::command_stream *Commands, vk14::scene_state const &Scene, void *Pipeline, VkExtent2D const &Extent, vk14::descriptor const &Image, vk14::draw_constants const &Constants)
{
	vk14::set_draw_state(Commands, Extent);
	Commands->bind_pipeline(VK_PIPELINE_BIND_POINT_GRAPHICS, reinterpret_cast<VkPipeline>(Pipeline));
	Commands->set_primitive_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP);
	std::array<vk14::descriptor, vk14::bindings::POST_TEXTURES + 1> descriptors;
	descriptors.fill(Image);
	descriptors[vk14::bindings::POST_EXPOSURE_SSBO] = vk14::buffer_descriptor(Scene.exposure.data.handle(), 0, sizeof(gl::exposure_data));
	Scene.post_set.push(Commands, Scene.post_layout, descriptors.data());
	VkPushConstantsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PUSH_CONSTANTS_INFO;
	info.layout = Scene.post_layout;
	info.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	info.size = sizeof(Constants);
	info.pValues = &Constants;
	Commands->push_constants2(&info);
	Commands->draw(4, 1, 0, 0);
}

} // namespace

// the output of a viewport drawn to its window turned upside down (decision K8), inside the rendering of the window; or to Target,
// an image of the size of the window in the place of it (the frame generation, unorm)
void vulkan14_renderer::present_viewport(std::size_t const Index, vk14::image const *Target, vk14::image const *Source)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const &targets{scene.targets[Index]};
	auto const &window{*ctx.windows[m_viewports[Index].window]};
	auto const format{Target != nullptr ? Target->desc().format : window.format()};
	auto const srgb{Target != nullptr ? false : window.srgb()};
	VkExtent2D const extent{Target != nullptr ? VkExtent2D{Target->desc().extent.width, Target->desc().extent.height} : window.extent()};
	// the output encoded already goes as it is; an srgb output to a window which isn't (no srgb format of the surface) is encoded
	// an eye of a vr headset: the view of the window in it, not the whole of it stretched
	vk14::draw_constants constants;
	auto const eye{vrWindowView(m_viewports[Index], extent, constants)};
	auto const pipeline{post_pipeline(eye ? "vrwindow.frag" : "present.frag", static_cast<int>(format), (targets.srgb && (false == srgb)) ? 1 : 0)};
	if (pipeline == nullptr)
	{
		return;
	}
	drawPostQuad(m_commands, scene, pipeline, extent, vk14::image_descriptor(ctx.sampling.clamp_linear, (Source != nullptr ? Source : targets.output.get())->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL), constants);
}

// the texture of a window of python.displaywindows (texturewindow.frag), inside the rendering of the window: the part of it set by
// python.viewport, turned upside down as the output of a viewport is
void vulkan14_renderer::presentTextureWindow(TextureWindow const &Window)
{
	auto &ctx{*m_context};
	// the window stays black till the texture has an image
	auto const *entry{Window.texture != nullptr ? ctx.images.find(Window.texture->get_id()) : nullptr};
	if (entry == nullptr)
	{
		return;
	}
	auto const &swapchain{*Window.swapchain};
	// the colour encoded once on its way to the window, as the opengl renderer does it (GL_FRAMEBUFFER_SRGB, or FBOUT with
	// gfx.shadergamma)
	auto const pipeline{post_pipeline("texturewindow.frag", static_cast<int>(swapchain.format()), swapchain.srgb() ? 0 : 1)};
	if (pipeline == nullptr)
	{
		return;
	}
	vk14::draw_constants constants;
	constants.data[0] = glm::vec4(Window.offset, Window.scale);
	drawPostQuad(m_commands, ctx.scene, pipeline, swapchain.extent(),
	             vk14::image_descriptor(entry->sampler != VK_NULL_HANDLE ? entry->sampler : ctx.sampling.clamp_linear, entry->target->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL), constants);
}

// a pipeline of the post-processing: quad.vert with the fragment shader, to an image of the format. the copy to a window has the
// colour encoded already (the output of the viewport is srgb, or encoded by the tonemapping with gfx.shadergamma)
void *vulkan14_renderer::post_pipeline(char const *Fragment, int const Format, int const Encode)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const lookup{scene.post_fragments.find(Fragment)};
	if (lookup == scene.post_fragments.end())
	{
		return nullptr;
	}
	vk14::pipeline_desc desc;
	desc.stages = {scene.quad, lookup->second};
	desc.layout = scene.post_layout;
	desc.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
	desc.colour_formats = {static_cast<VkFormat>(Format)};
	auto const gamma{Encode >= 0 ? (Encode > 0) : Global.gfx_shadergamma};
	desc.specialization = {gamma ? 1u : 0u, Global.gfx_shadowmap_enabled ? 1u : 0u, Global.gfx_envmap_enabled ? 1u : 0u, Global.gfx_postfx_motionblur_enabled ? 1u : 0u, 1u, Global.gfx_extraeffects ? 1u : 0u};
	desc.name = Fragment;
	return reinterpret_cast<void *>(ctx.pipelines.get(desc));
}

// the lamps of the occupied cab, with their shadow maps
void vulkan14_renderer::add_cab_lamps(std::size_t &light_i, glm::dvec3 const &camera, glm::mat4 const &mv)
{
	auto const *vehicle{m_locallights.cab_lamp_vehicle()};
	auto const &lamps{m_context->scene.lamps};
	for (auto const &cablight : m_locallights.cab_lights())
	{
		if (light_i >= gl::MAX_LIGHTS)
		{
			break;
		}
		auto &light{light_data.lights[light_i++]};
		write_local_light(light, cablight.source, camera, mv);
		++m_cablamps;
		if (auto const slot{lamps.cab_slot_of(vehicle, cablight)}; slot >= 0)
		{
			// view space to the space of the map: the space of the cab model, with the light at the origin. the vehicle is where it
			// is now, the map stays right as it moves
			auto const toworld{glm::dmat4{glm::transpose(glm::mat3{mv})}};
			auto const tomap{glm::translate(glm::dmat4{1.0}, -glm::dvec3{lamps.cab(static_cast<std::size_t>(slot)).lamp}) * glm::inverse(vehicle->mMatrix) *
			                 glm::translate(glm::dmat4{1.0}, camera - vehicle->GetPosition()) * toworld};
			light.headlight_projection = glm::mat4{tomap};
			light.headlight_weights = lamps.weights(static_cast<std::size_t>(slot));
		}
	}
	m_cablamplit = (m_cablamps > 0);
}

// the headlights of the vehicles, from the closest one
void vulkan14_renderer::add_headlights(light_array const &Lights, std::size_t &light_i, glm::dvec3 const &camera, glm::mat4 const &mv)
{
	sun_light renderlight;
	renderlight.is_directional = false;
	for (auto const &scenelight : Lights.data)
	{
		if (scenelight.intensity == 0.f)
		{
			break;
		}
		auto const lightoffset = glm::vec3{scenelight.position - camera};
		if (glm::length2(lightoffset) > sq(1000.f))
		{
			continue;
		}
		if (light_i >= gl::MAX_LIGHTS)
		{
			++m_lights_dropped;
			continue;
		}
		renderlight.position = lightoffset;
		renderlight.direction = scenelight.direction;
		auto const luminance = static_cast<float>(Global.fLuminance) * gfx::vehicle_light_level(scenelight.owner);
		renderlight.diffuse = glm::vec4{glm::max(glm::vec3{colors::none}, scenelight.color - glm::vec3{luminance}), renderlight.diffuse[3]};
		renderlight.ambient = glm::vec4{glm::max(glm::vec3{colors::none}, scenelight.color * glm::vec3{scenelight.intensity} - glm::vec3{luminance}), renderlight.ambient[3]};
		renderlight.factor = static_cast<float>((scenelight.count * 0.5) * (scenelight.owner->DimHeadlights ? 0.5 : 1.0));

		// as the debug window sets them (opengl46_renderer::headlight_config)
		gl::light_element *light = &light_data.lights[light_i];
		light->pos = mv * glm::vec4(renderlight.position, 1.0f);
		light->dir = mv * glm::vec4(renderlight.direction, 0.0f);
		light->type = gl::light_element::type_e::HEADLIGHTS;
		light->in_cutoff = m_headlightconfig.in_cutoff;
		light->out_cutoff = m_headlightconfig.out_cutoff;
		light->color = renderlight.diffuse * renderlight.factor;
		light->linear = m_headlightconfig.falloff_linear / 10.0f;
		light->quadratic = m_headlightconfig.falloff_quadratic / 100.0f;
		light->ambient = m_headlightconfig.ambient;
		light->intensity = m_headlightconfig.intensity;
		auto const worldcam{glm::mat3{m_renderpass.pass_camera.modelview()}};
		{
			glm::dvec3 projector;
			glm::mat3 lightcam;
			glm::mat4 depthproj;
			float nearplane;
			float fieldofview;
			headlight_projector(scenelight, projector, lightcam, depthproj, nearplane, fieldofview);
			light->headlight_projection = coordmove * depthproj * glm::translate(glm::mat4{lightcam}, glm::vec3{m_renderpass.pass_camera.position() - projector}) * glm::mat4{glm::inverse(worldcam)};
		}
		// headlights weights
		light->headlight_weights = {scenelight.state, 0.f};
		// the shadow map of the headlights, if they have one: the same projection, from where the projector was when it was drawn
		auto const &lamps{m_context->scene.lamps};
		if (auto const shadowmap{lamps.headlight_map(scenelight.owner, scenelight.index)}; shadowmap >= 0)
		{
			auto const &slot{lamps.headlight(static_cast<std::size_t>(shadowmap))};
			scene_ubs.headlight_shadow[shadowmap] = coordmove * slot.projection * glm::translate(glm::mat4{slot.rotation}, glm::vec3{m_renderpass.pass_camera.position() - slot.projector}) * glm::mat4{glm::inverse(worldcam)};
			scene_ubs.headlight_shadow_params[shadowmap] = lamps.headlight_params(static_cast<std::size_t>(shadowmap));
			light->headlight_weights.w = static_cast<float>(shadowmap + 1);
		}
		++light_i;
	}
}

// the lamps of models and vehicles, the most important first, with their shadow maps
void vulkan14_renderer::add_local_lights(std::size_t &light_i, glm::dvec3 const &camera, glm::mat4 const &mv)
{
	auto const toworld{glm::dmat4{glm::transpose(glm::mat3{mv})}};
	auto const &lamps{m_context->scene.lamps};
	uint32_t placed{0};
	uint32_t dropped{0};
	for (auto const &local : m_locallights.lights())
	{
		if (false == m_renderpass.pass_camera.visible(scene::bounding_area{local.position, local.range}))
		{
			continue;
		}
		if (light_i >= gl::MAX_LIGHTS)
		{
			++dropped;
			continue;
		}
		auto &light{light_data.lights[light_i++]};
		write_local_light(light, local, camera, mv);
		std::size_t slot;
		if (auto const *lamp{lamps.lamp(local, slot)})
		{
			// view space to the space of the map: world axes with the lamp at the origin
			light.headlight_projection = glm::mat4{glm::translate(glm::dmat4{1.0}, camera - lamp->position) * toworld};
			light.headlight_weights = lamps.lamp_weights(slot);
			// the map is in the array of the scenery lamps
			light.linear = 1.0f;
		}
		++placed;
	}
	m_locallights.placed(placed, dropped);
}

// the lights of the pass put into the lists of the clusters they reach
void vulkan14_renderer::cull_lights()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &clusters{scene.clusters};
	auto const commands{m_commands};
	auto const lightsize{offsetof(gl::light_data, lights) + sizeof(gl::light_element) * m_lightcount};
	auto const lights{ctx.ring.allocate(sizeof(gl::light_data), ctx.device.caps().limits.minStorageBufferOffsetAlignment)};
	if (false == bool(lights))
	{
		return;
	}
	std::memcpy(lights.data, &light_data, lightsize);
	m_draw->light_offset = static_cast<std::uint32_t>(lights.offset);
	commands->fill_buffer(clusters.counters.handle(), 0, VK_WHOLE_SIZE, 0);
	VkMemoryBarrier2 barrier{};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
	barrier.srcStageMask = VK_PIPELINE_STAGE_2_CLEAR_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
	barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
	barrier.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
	barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.memoryBarrierCount = 1;
	dependency.pMemoryBarriers = &barrier;
	commands->pipeline_barrier2(&dependency);
	std::array<VkDescriptorBufferInfo, 6> buffers{{{ctx.ring.handle(), clusters.params_offset, sizeof(gl::cluster_ubs)},
	                                               {clusters.aabbs.handle(), 0, VK_WHOLE_SIZE},
	                                               {clusters.ranges.handle(), 0, VK_WHOLE_SIZE},
	                                               {clusters.indices.handle(), 0, VK_WHOLE_SIZE},
	                                               {clusters.counters.handle(), 0, VK_WHOLE_SIZE},
	                                               {lights.buffer, lights.offset, sizeof(gl::light_data)}}};
	commands->bind_pipeline(VK_PIPELINE_BIND_POINT_COMPUTE, scene.cluster_cull);
	scene.cluster_set.push(commands, scene.cluster_layout, buffers.data());
	commands->dispatch((gl::CLUSTER_COUNT + gl::CLUSTER_CULL_GROUP_SIZE - 1) / gl::CLUSTER_CULL_GROUP_SIZE, 1, 1);
	barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
	barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
	barrier.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_CLEAR_BIT;
	barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT;
	commands->pipeline_barrier2(&dependency);
	clusters.lights_total = light_data.lights_total;
	// the counters of the culling for the debug panel, read once the gpu is done with the frame
	clusters.counters_readback.push(commands, ctx.slot, ctx.timelinevalue + 1, clusters.counters.handle(), 0, sizeof(gl::cluster_counters));
}

// the lights of the pass (opengl46_renderer::Update_Lights())
void vulkan14_renderer::update_lights(light_array &Lights, bool const Headlights, bool const Clustered)
{
	// arrange the light array from closest to farthest from current position of the camera
	auto const camera = m_colorpass.pass_camera.position();
	if (Headlights)
	{
		std::ranges::sort(Lights.data, [&camera](light_array::light_record const &Left, light_array::light_record const &Right) {
			if (Left.intensity == 0.f)
			{
				return false;
			}
			if (Right.intensity == 0.f)
			{
				return true;
			}
			return (glm::length2(camera - Left.position) / Left.intensity) < (glm::length2(camera - Right.position) / Right.intensity);
		});
	}
	glm::mat4 mv = OpenGLMatrices.data(GL_MODELVIEW);
	std::size_t light_i = 1;
	m_lights_dropped = 0;

	// the lights other than the headlights are only taken from the lists of the clusters. the lights of the occupied cab go first
	auto const locallights{Headlights && Clustered};
	m_cablamplit = false;
	m_cablamps = 0;
	if (locallights)
	{
		add_cab_lamps(light_i, camera, mv);
	}
	auto const headlightsstart{light_i};
	if (Headlights && Global.gfx_lights_headlights)
	{
		add_headlights(Lights, light_i, camera, mv);
	}
	m_lights_lit = static_cast<uint32_t>(light_i - headlightsstart);
	// lamps of models and vehicles, the most important first, those which may be seen lighting something in this view
	if (locallights)
	{
		add_local_lights(light_i, camera, mv);
	}
	light_data.lights_total = static_cast<uint32_t>(light_i);
	light_data.lights_count = 1 + std::min<uint32_t>(m_lights_lit, static_cast<uint32_t>(std::max(Global.DynamicLightCount, 0)));
	light_data.lights_clustered = Clustered ? 1 : 0;
	light_data.env_ggx = (Global.gfx_envmap_ggx && m_envmap_bound) ? 1 : 0;
	// fill sunlight data
	light_data.ambient = m_sunlight.ambient * m_sunlight.factor;
	light_data.sky_ambient_factor = (Global.gfx_ambient_sh ? m_sunlight.factor : 0.f);
	light_data.lights[0].type = gl::light_element::type_e::DIR;
	light_data.lights[0].dir = mv * glm::vec4(m_sunlight.direction, 0.0f);
	light_data.lights[0].color = m_sunlight.diffuse * m_sunlight.factor * simulation::Environment.light_intensity();
	light_data.lights[0].ambient = 0.0f;
	light_data.lights[0].intensity = 1.0f;
	// fill fog data
	light_data.fog_color = m_fogcolor;
	if (Global.fFogEnd > 0)
	{
		// the fog of the weather; the regular density is a reference the shading scales the fog of a draw with
		m_fogrange = m_weatherstate.fog_range();
		model_ubs.fog_density = m_weatherstate.fog_density();
	}
	else
	{
		model_ubs.fog_density = 0.0f;
	}
	m_lightcount = static_cast<std::uint32_t>(light_i);
	m_lightheaders.clear();
	if (m_draw && m_draw->rendering)
	{
		upload_light_header();
	}

	// the lights of the clusters: the culling into the lists, for the colour pass which follows
	if (Clustered)
	{
		cull_lights();
	}
}

void vulkan14_renderer::write_local_light(gl::light_element &Light, gfx::local_lights::light const &Source, glm::dvec3 const &Camera, glm::mat4 const &View) const
{
	// a cone wider than a half of the space is no limit for the culling, but the shading still fades the light out of it
	Light.type = gl::light_element::type_e::SPOT;
	Light.pos = View * glm::vec4(glm::vec3{Source.position - Camera}, 1.0f);
	Light.dir = glm::normalize(glm::vec3{View * glm::vec4(Source.direction, 0.0f)});
	Light.in_cutoff = Source.cos_inner;
	Light.out_cutoff = Source.cos_outer;
	if (Source.cos_outer <= -1.f)
	{
		Light.type = gl::light_element::type_e::POINT;
	}
	Light.color = Source.color;
	Light.intensity = 1.0f;
	// the sphere the light shines from, see gl::light_element
	Light.ambient = (Source.soft_falloff ? -Source.radius : Source.radius);
	// the shading takes the light to end at 1 / sqrt(quadratic)
	Light.linear = 0.0f;
	Light.quadratic = 1.0f / sq(std::max(Source.range, 0.01f));
	Light.headlight_projection = glm::mat4{1.0f};
	// no shadow map; a light which casts no shadows has no contact shadows either
	Light.headlight_weights = glm::vec4{-1.0f, (Source.cast_shadows ? 0.0f : 1.0f), 0.0f, 0.0f};
}

void vulkan14_renderer::headlight_projector(light_array::light_record const &Light, glm::dvec3 &Position, glm::mat3 &Rotation, glm::mat4 &Projection, float &Near, float &Fieldofview) const
{
	auto const &ownerdimensions{Light.owner->Dimensions()};
	auto const up{Light.owner->VectorUp()};
	auto const size{static_cast<float>(std::max(ownerdimensions.W, ownerdimensions.H) * 1.0)};
	auto const cone{5.f};
	auto const offset{75.f * (5.f / cone)};
	Position = Light.owner->GetPosition() - glm::dvec3(Light.direction * offset) + up * (size * 0.5);
	Near = static_cast<float>(ownerdimensions.L * 0.5 + offset - 0.25);
	Fieldofview = glm::radians(cone);
	Projection = perspective_projection_raw(Fieldofview, 1.0, Near, 1000.0f);
	glm::dmat4 viewmatrix{1.0};
	// the roll of the map by the vertical of the body there: the y of the world is nearly along the beam on a curved body
	viewmatrix *= glm::lookAt(Position, Position - up * 1.0 + glm::dvec3{Light.direction * 1000.f}, world_geometry::from_local(Position, glm::dvec3{0.0, 1.0, 0.0}));
	Rotation = glm::mat3{glm::mat4{viewmatrix}};
}

// the light cluster grid of a viewport for the projection of its colour pass (gl::cluster_grid::update() and build()); the
// viewports take the buffers of the grid in turn, its boxes are made anew when the projection changes
void vulkan14_renderer::update_clusters(glm::ivec2 const &Targetsize)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &clusters{scene.clusters};
	auto const commands{m_commands};
	auto const &projection{OpenGLMatrices.data(GL_PROJECTION)};
	auto const znear{m_renderpass.znear};
	auto const zfar{m_renderpass.zfar};
	auto params{clusters.params};
	params.viewport_width = static_cast<float>(Targetsize.x);
	params.viewport_height = static_cast<float>(Targetsize.y);
	// clip space w is a function of the position in a perspective projection, and a constant in an orthographic one
	bool const perspective{glm::length(glm::vec3{projection[0][3], projection[1][3], projection[2][3]}) > 1e-4f};
	bool const usable{perspective && znear > 0.f && zfar > znear};
	params.valid = usable ? 1 : 0;
	if (usable && (projection != clusters.params.projection || znear != clusters.params.znear || zfar != clusters.params.zfar))
	{
		params.projection = projection;
		params.znear = znear;
		params.zfar = zfar;
		params.slice_scale = static_cast<float>(gl::CLUSTER_GRID_Z) / std::log(zfar / znear);
		params.slice_bias = -std::log(znear) * params.slice_scale;
		clusters.stale = true;
	}
	clusters.params = params;
	auto const block{ctx.ring.allocate(sizeof(gl::cluster_ubs), ctx.device.caps().limits.minUniformBufferOffsetAlignment)};
	if (false == bool(block))
	{
		clusters.params.valid = 0;
		return;
	}
	std::memcpy(block.data, &clusters.params, sizeof(gl::cluster_ubs));
	clusters.params_offset = block.offset;
	if (usable && clusters.stale)
	{
		// the boxes of the clusters depend only on the projection and the depth range
		std::array<VkDescriptorBufferInfo, 6> buffers{{{block.buffer, block.offset, sizeof(gl::cluster_ubs)},
		                                               {clusters.aabbs.handle(), 0, VK_WHOLE_SIZE},
		                                               {clusters.ranges.handle(), 0, VK_WHOLE_SIZE},
		                                               {clusters.indices.handle(), 0, VK_WHOLE_SIZE},
		                                               {clusters.counters.handle(), 0, VK_WHOLE_SIZE},
		                                               {ctx.ring.handle(), 0, sizeof(gl::light_data)}}};
		VkMemoryBarrier2 barrier{};
		barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
		barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
		barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
		barrier.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
		barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
		VkDependencyInfo dependency{};
		dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
		dependency.memoryBarrierCount = 1;
		dependency.pMemoryBarriers = &barrier;
		commands->pipeline_barrier2(&dependency);
		commands->bind_pipeline(VK_PIPELINE_BIND_POINT_COMPUTE, scene.cluster_build);
		scene.cluster_set.push(commands, scene.cluster_layout, buffers.data());
		commands->dispatch((gl::CLUSTER_COUNT + gl::CLUSTER_BUILD_GROUP_SIZE - 1) / gl::CLUSTER_BUILD_GROUP_SIZE, 1, 1);
		barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
		barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
		commands->pipeline_barrier2(&dependency);
		clusters.stale = false;
	}
}

// picking: the colours of the controls of the cab or of the nodes of the scenery, and the one under the cursor read back

void vulkan14_renderer::render_picking(rendermode const Mode)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const commands{m_commands};
	auto &readback{Mode == rendermode::pickcontrols ? scene.pick_controls : scene.pick_scenery};
	if (readback.pending || m_viewports.empty())
	{
		return;
	}
	auto &vp{m_viewports.front()};
	setup_pass(vp, m_renderpass, Mode);
	ctx.passes.begin_pass(Mode == rendermode::pickcontrols ? "pick controls" : "pick scenery", {vk14::use_of(*scene.pick_colour, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, colour_stage, colour_access),
	                                                                                             vk14::use_of(*scene.pick_depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, depth_stage, depth_access)});
	VkClearValue colourclear{};
	colourclear.color = {{0.f, 0.f, 0.f, 0.f}};
	VkClearValue depthclear{};
	depthclear.depthStencil = {0.f, 0};
	auto colour{attachment_info(scene.pick_colour->view(), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, colourclear)};
	auto depth{attachment_info(scene.pick_depth->view(), VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, depthclear)};
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, {static_cast<std::uint32_t>(pick_buffer_size), static_cast<std::uint32_t>(pick_buffer_size)}};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &colour;
	rendering.pDepthAttachment = &depth;
	commands->begin_rendering(&rendering);
	start_draws(scene.pick_formats, pick_buffer_size, pick_buffer_size, vk14::pass_set_kind::set_plain, false);
	setup_matrices();
	walk_blending(false);
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	upload_scene_block();
	upload_light_header();
	if (Mode == rendermode::pickcontrols)
	{
		m_picksurfaceitems.clear();
		m_pickcontrolsitems.clear();
		Render_cab(simulation::Train->Dynamic(), 0.0f);
		Render(simulation::Train->Dynamic());
	}
	else
	{
		m_picksceneryitems.clear();
		Render(simulation::Region);
	}
	commands->end_rendering();
	end_draws();

	if (auto buffer{std::make_shared<vk14::buffer>()}; buffer->create(ctx.memory, 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT, vk14::memory_kind::readback, "pick colour"))
	{
		vk14::barriers(commands, {vk14::use_of(*scene.pick_colour, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT)});
		VkBufferImageCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
		region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
		region.imageOffset = {m_pickposition.x, m_pickposition.y, 0};
		region.imageExtent = {1, 1, 1};
		VkCopyImageToBufferInfo2 copy{};
		copy.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_TO_BUFFER_INFO_2;
		copy.srcImage = scene.pick_colour->handle();
		copy.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
		copy.dstBuffer = buffer->handle();
		copy.regionCount = 1;
		copy.pRegions = &region;
		commands->copy_image_to_buffer2(&copy);
		host_read_barrier(commands);
		readback.data = buffer;
		readback.value = ctx.timelinevalue + 1;
		readback.pending = true;
		if (Mode == rendermode::pickcontrols)
		{
			m_control_pick_answering = std::move(m_control_pick_requests);
			m_control_pick_requests.clear();
			m_pickhoverwanted = false;
			m_pickhoverposition = m_pickposition;
			m_pickhoversince = 0.0;
		}
	}
	ctx.passes.end_pass();
	m_renderpass = m_colorpass;
}

namespace
{
// the place in the image of the picking under the cursor, in the rows of opengl
glm::ivec2 pick_position()
{
	glm::vec2 mousepos = Global.cursor_pos;
	mousepos.y = static_cast<float>(Global.window_size.y) - mousepos.y;
	auto pickbufferpos{glm::ivec2(mousepos * glm::vec2(pick_buffer_size) / glm::max(glm::vec2(Global.window_size), glm::vec2(1.f)))};
	return glm::clamp(pickbufferpos, glm::ivec2(0, 0), glm::ivec2(pick_buffer_size - 1, pick_buffer_size - 1));
}
} // namespace

void vulkan14_renderer::Update_Pick_Control()
{
	if (!m_context)
	{
		return;
	}
	auto &ctx{*m_context};
	if (auto &readback{ctx.scene.pick_controls}; readback.pending)
	{
		if (ctx.completed() < readback.value)
		{
			return;
		}
		readback.pending = false;
		readback.data->invalidate(0, 4);
		auto const *data{readback.data->mapped()};
		auto const controlindex = pick_index(glm::ivec3{data[0], data[1], data[2]});
		TSubModel const *control{nullptr};
		glm::vec2 position(0.0f);
		if ((controlindex > 0) && (controlindex <= m_pickcontrolsitems.size()))
		{
			control = m_pickcontrolsitems[controlindex - 1];
		}
		else if (255 - data[0] < m_picksurfaceitems.size())
		{
			control = m_picksurfaceitems[255 - data[0]];
			position.x = data[1] / 255.0f;
			position.y = data[2] / 255.0f;
		}
		m_pickcontrolitem = control;
		for (auto const &callback : m_control_pick_answering)
		{
			callback(m_pickcontrolitem, position);
		}
		m_control_pick_answering.clear();
		readback.data.reset();
	}
	if ((false == m_control_pick_requests.empty()) || m_pickhoverwanted)
	{
		// with a vr headset the middle of the view along the pointer of the controller (gfx::VrPickView())
		m_pickposition = headsetRuns() ? glm::ivec2(pick_buffer_size / 2 + 1) : pick_position();
		m_pickcontrolswanted = true;
	}
}

// the control under the cursor, for the tooltip of the cab: once the cursor moved, at most every 0.1 s, and once a second anyway, as
// the opengl renderer asks, since the view of the cab moves under a cursor at rest too. each pick draws the cab and its vehicle again
void vulkan14_renderer::want_hover_pick(double const Deltatime)
{
	m_pickhoversince += Deltatime;
	if ((false == Global.ControlPicking) || FreeFlyModeFlag || (false == Global.render_cab) || (simulation::Train == nullptr))
	{
		m_pickhoverwanted = false;
		return;
	}
	auto const moved{pick_position() != m_pickhoverposition};
	if (m_pickhoversince >= (moved ? 0.1 : 1.0))
		m_pickhoverwanted = true;
}

void vulkan14_renderer::Update_Pick_Node()
{
	if (!m_context)
	{
		return;
	}
	auto &ctx{*m_context};
	if (auto &readback{ctx.scene.pick_scenery}; readback.pending)
	{
		if (ctx.completed() < readback.value)
		{
			return;
		}
		readback.pending = false;
		readback.data->invalidate(0, 4);
		auto const *data{readback.data->mapped()};
		auto const nodeindex = pick_index(glm::ivec3{data[0], data[1], data[2]});
		scene::basic_node *node{nullptr};
		if ((nodeindex > 0) && (nodeindex <= m_picksceneryitems.size()))
		{
			node = m_picksceneryitems[nodeindex - 1];
		}
		m_picksceneryitem = node;
		// taken out first: a request made by a callback goes to the next pick
		auto const requests{std::exchange(m_node_pick_requests, {})};
		for (auto const &callback : requests)
		{
			callback(m_picksceneryitem);
		}
		readback.data.reset();
	}
	if (false == m_node_pick_requests.empty())
	{
		m_pickposition = pick_position();
		m_picknodewanted = true;
	}
}

void vulkan14_renderer::Pick_Control_Callback(std::function<void(TSubModel const *, glm::vec2 const)> const &Callback)
{
	if (!Global.render_cab)
	{
		Callback(nullptr, glm::vec2());
		return;
	}
	m_control_pick_requests.push_back(Callback);
}

void vulkan14_renderer::Pick_Node_Callback(std::function<void(scene::basic_node *)> const &Callback)
{
	m_node_pick_requests.push_back(Callback);
}

TSubModel const *vulkan14_renderer::Pick_Control() const
{
	return m_pickcontrolitem;
}

scene::basic_node const *vulkan14_renderer::Pick_Node() const
{
	return m_picksceneryitem;
}

void vulkan14_renderer::Forget_Node(scene::basic_node const *Node)
{
	m_locallights.forget(Node);
	Forget_Indirect_Records(Node);
	// the walkers keep records of their own
	std::ranges::for_each(m_walkers, [Node](auto const &Walker) { Walker->Forget_Indirect_Records(Node); });
	if (m_picksceneryitem == Node)
	{
		m_picksceneryitem = nullptr;
	}
	std::ranges::replace_if(m_picksceneryitems, [Node](scene::basic_node const *Item) { return Item == Node; }, nullptr);
}

glm::dvec3 vulkan14_renderer::Mouse_Position() const
{
	return m_mouseknown ? m_worldmouseposition - m_colorpass.pass_camera.position() : glm::dvec3{0.0};
}

bool vulkan14_renderer::Mouse_Hit() const
{
	return m_mousehit;
}

glm::mat4 vulkan14_renderer::Camera_View_Matrix() const
{
	return glm::mat4(glm::mat3(m_colorpass.pass_camera.modelview()));
}

glm::mat4 vulkan14_renderer::Camera_Projection_Matrix() const
{
	return m_colorpass.pass_camera.projection();
}

glm::dvec3 vulkan14_renderer::Camera_Position() const
{
	return m_colorpass.pass_camera.position();
}

void vulkan14_renderer::readCursorDepths()
{
	auto &ctx{*m_context};
	auto &cursor{ctx.scene.cursor};
	if ((false == cursor.pending) || (ctx.completed() < cursor.value))
	{
		return;
	}
	cursor.pending = false;
	gfx::CursorDepths block{{}, m_cursorblocksize};
	auto const count{static_cast<std::size_t>(std::clamp(m_cursorblocksize.x * m_cursorblocksize.y, 0, static_cast<int>(block.depths.size())))};
	cursor.data->invalidate(0, sizeof(float) * count);
	std::memcpy(block.depths.data(), cursor.data->mapped(), sizeof(float) * count);
	cursor.data.reset();
	auto const centre{cursor.position - m_cursorblockcorner};
	float pointdepth{block.at(centre)};
	if (m_cursorbiased && (pointdepth > 0.f))
	{
		// the depth pass of the scene draws everything a little farther than it lies (depth bias -1, slope -1), so the colour
		// pass passes on the same surface. the slope of the depth grows towards the horizon, and the ground seen at a grazing
		// angle came out much farther than it lies, or not at all. the slope is taken back: the pixels next to it on the same
		// triangle are moved by the same bias, so their difference is the slope; of the two sides the smaller, which is less
		// likely to lie on another surface. the larger slope of the two axes, the one implementations use for m
		pointdepth += std::max(block.slope(centre, pointdepth, {1, 0}), block.slope(centre, pointdepth, {0, 1})) + std::ldexp(1.f, std::ilogb(pointdepth) - 23);
	}
	m_mousehit = pointdepth > 0.0f;
	if (m_mousehit)
	{
		auto const offset{glm::unProjectZO(glm::vec3(cursor.position, pointdepth), cursorView.view, cursorView.projection, cursorView.viewport)};
		m_worldmouseposition = cursorView.camera + glm::dvec3{offset};
		m_mouseknown = true;
	}
}

// the position of the cursor of the editor in the scene: the depth under it read back from an earlier frame, worked out in the view
// that frame was drawn in, and kept in world space
glm::dvec3 vulkan14_renderer::Update_Mouse_Position()
{
	if (m_context)
	{
		readCursorDepths();
	}
	return m_colorpass.pass_camera.position() + Mouse_Position();
}

// screenshots: the output of the main viewport copied with the frame, saved once the gpu is done with it
void vulkan14_renderer::MakeScreenshot()
{
	if (m_context)
	{
		m_context->scene.screenshot_wanted = true;
		m_context->scene.screenshotInterface = false;
	}
}

void vulkan14_renderer::MakeInterfaceScreenshot()
{
	if (m_context)
	{
		m_context->scene.screenshot_wanted = true;
		m_context->scene.screenshotInterface = true;
	}
}

void vulkan14_renderer::update_screenshot()
{
	if (!m_context)
	{
		return;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if ((false == scene.screenshot_pending) || (ctx.completed() < scene.screenshot_value))
	{
		return;
	}
	scene.screenshot_pending = false;
	auto const width{static_cast<int>(scene.screenshot_extent.width)};
	auto const height{static_cast<int>(scene.screenshot_extent.height)};
	scene.screenshot->invalidate(0, VK_WHOLE_SIZE);
	auto const *rgba{scene.screenshot->mapped()};
	// rgb rows as glReadPixels() of the opengl renderer gives them: the rows of the images are those of opengl (decision K8),
	// while those of the window, flipped into it, start at the top
	auto image = std::make_unique<char[]>(static_cast<std::size_t>(width) * height * 3);
	std::size_t const red{scene.screenshotBgra ? 2u : 0u};
	std::size_t const blue{2u - red};
	for (std::size_t row = 0; row < static_cast<std::size_t>(height); ++row)
	{
		auto const source{scene.screenshotOfWindow ? static_cast<std::size_t>(height) - 1 - row : row};
		for (std::size_t column = 0; column < static_cast<std::size_t>(width); ++column)
		{
			auto const from{(source * width + column) * 4};
			auto const to{(row * width + column) * 3};
			image[to + 0] = static_cast<char>(rgba[from + red]);
			image[to + 1] = static_cast<char>(rgba[from + 1]);
			image[to + 2] = static_cast<char>(rgba[from + blue]);
		}
	}
	scene.screenshot.reset();
	screenshot_manager::save(std::move(image), width, height);
}

void vulkan14_renderer::markModelTextures(TModel3d *Model, bool const Needed)
{
	auto &textures{*m_context->textures};
	if (Model == nullptr)
	{
		return;
	}
	for (auto const texture : Model_Textures(Model))
	{
		textures.mark_as_needed(texture, Needed);
	}
}

void vulkan14_renderer::markSkinTextures(material_handle const Skin, bool const Needed)
{
	auto &textures{*m_context->textures};
	auto const &material{m_materials.material(Skin)};
	for (auto const texture : material.textures)
	{
		textures.mark_as_needed(texture, Needed);
	}
	for (auto const &variant : material.texture_variants)
	{
		for (auto const texture : variant)
		{
			textures.mark_as_needed(texture, Needed);
		}
	}
}

// textures used only by vehicles farther than gfx.textures.releasedistance times the draw range give their images back
// (opengl46_renderer::Update_Texture_Release())
void vulkan14_renderer::update_texture_release()
{
	if (!m_context || !m_context->textures || (m_colorpass.draw_range <= 0.f))
	{
		return;
	}
	auto &textures{*m_context->textures};
	auto const releaseRange{static_cast<double>(Global.gfx_texture_releasedistance) * m_colorpass.draw_range};
	auto const camera{m_colorpass.pass_camera.position()};
	textures.begin_release_scan();
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if (vehicle == nullptr)
		{
			continue;
		}
		bool const isnear{glm::length(vehicle->vPosition - camera) - vehicle->radius() <= releaseRange};
		markModelTextures(vehicle->mdModel, isnear);
		markModelTextures(vehicle->mdLowPolyInt, isnear);
		markModelTextures(vehicle->mdLoad, isnear);
		for (auto *attachment : vehicle->mdAttachments)
		{
			markModelTextures(attachment, isnear);
		}
		for (auto const skin : vehicle->Material()->replacable_skins)
		{
			if (skin <= 0)
			{
				continue;
			}
			markSkinTextures(skin, isnear);
		}
	}
	textures.release_unneeded();
}

// the streaming of the textures (gfx.textures.streaming): the data of the textures of the models read ahead of their drawing by the
// workers of the textures, as the opengl renderer has it read (Update_Texture_Prefetch()), and let go of when it isn't drawn
bool vulkan14_renderer::Prefetches_Textures() const
{
	return Global.gfx_texture_streaming && m_context && m_context->textures;
}

void vulkan14_renderer::Prefetch_Textures(TModel3d *Model, material_data const *Skins, glm::dvec3 const &Origin)
{
	if (false == Prefetches_Textures())
	{
		return;
	}
	auto &textures{*m_context->textures};
	if (Model != nullptr)
	{
		for (auto const texture : Model_Textures(Model))
		{
			textures.prefetch(texture, Origin);
			if (m_collectstart)
			{
				m_starttextures.push_back(texture);
			}
		}
	}
	if (Skins == nullptr)
	{
		return;
	}
	for (auto const skin : Skins->replacable_skins)
	{
		Prefetch_Material(skin, Origin);
	}
}

namespace
{
// a texture of a material read ahead, and kept among those around the start while they are collected
void prefetch_texture(texture_bank &Textures, texture_handle const Texture, glm::dvec3 const &Origin, bool const Collect,
	std::vector<texture_handle> &Collected)
{
	Textures.prefetch(Texture, Origin);
	if (Collect && (Texture > 0))
	{
		Collected.push_back(Texture);
	}
}
} // namespace

void vulkan14_renderer::Prefetch_Material(material_handle const Material, glm::dvec3 const &Origin)
{
	if ((Material <= 0) || (static_cast<std::size_t>(Material) >= m_materials.size()) || (false == Prefetches_Textures()))
	{
		return;
	}
	auto *const bank{m_context->textures.get()};
	if (bank == nullptr)
	{
		return;
	}
	auto const &material{m_materials.material(Material)};
	for (auto const texture : material.textures)
	{
		prefetch_texture(*bank, texture, Origin, m_collectstart, m_starttextures);
	}
	for (auto const &variant : material.texture_variants)
	{
		for (auto const texture : variant)
		{
			prefetch_texture(*bank, texture, Origin, m_collectstart, m_starttextures);
		}
	}
}

void vulkan14_renderer::Collect_Start_Textures(bool const Collect)
{
	m_collectstart = Collect && Prefetches_Textures();
	if (m_collectstart)
	{
		m_starttextures.clear();
	}
	else
	{
		// each once
		std::ranges::sort(m_starttextures);
		auto const [first, last]{std::ranges::unique(m_starttextures)};
		m_starttextures.erase(first, last);
	}
}

std::size_t vulkan14_renderer::Make_Start_Textures()
{
	if (m_starttextures.empty() || (false == Prefetches_Textures()))
	{
		return 0;
	}
	std::size_t left{0};
	for (auto const handle : m_starttextures)
	{
		auto &texture{static_cast<vk14::vulkan14_texture &>(m_context->textures->texture(handle))};
		if (texture.made())
		{
			continue;
		}
		++left;
		texture.request_background(false);
	}
	if (left == 0)
	{
		m_starttextures.clear();
	}
	return left;
}

std::size_t vulkan14_renderer::Textures_Being_Read() const
{
	return Prefetches_Textures() ? static_cast<std::size_t>(m_context->textures->memory().reading) : 0;
}

namespace
{

void addTextures(opengl_material::texture_set const &Set, std::vector<texture_handle> &Textures)
{
	for (auto const texture : Set)
	{
		if (texture > 0)
		{
			Textures.emplace_back(texture);
		}
	}
}

} // namespace

std::vector<texture_handle> const &vulkan14_renderer::Model_Textures(TModel3d *Model)
{
	if (auto const lookup{m_modeltextures.find(Model)}; lookup != m_modeltextures.end())
	{
		return lookup->second;
	}
	auto &textures{m_modeltextures[Model]};
	std::vector<TSubModel *> submodels;
	if (Model->GetSMRoot() != nullptr)
	{
		submodels.emplace_back(Model->GetSMRoot());
	}
	while (false == submodels.empty())
	{
		auto *submodel{submodels.back()};
		submodels.pop_back();
		if (submodel->NextGet() != nullptr)
		{
			submodels.emplace_back(submodel->NextGet());
		}
		if (submodel->ChildGet() != nullptr)
		{
			submodels.emplace_back(submodel->ChildGet());
		}
		// negative material is one of replaceable skins of the vehicle, these are handled with the vehicle
		if (submodel->GetMaterial() <= 0)
		{
			continue;
		}
		auto const &material{m_materials.material(submodel->GetMaterial())};
		addTextures(material.textures, textures);
		for (auto const &variant : material.texture_variants)
		{
			addTextures(variant, textures);
		}
	}
	std::ranges::sort(textures);
	textures.erase(std::ranges::unique(textures).begin(), textures.end());
	return textures;
}

// a preview of a model (opengl46_renderer::Render_Preview()) isn't made by the vulkan renderer yet: the caller falls back to no
// preview
bool vulkan14_renderer::Render_Preview(TAnimModel *Instance, int const Size, int const Margin, bool const Shadows, std::vector<std::uint8_t> &Image)
{
	return false;
}
