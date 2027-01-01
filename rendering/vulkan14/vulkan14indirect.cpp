/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the instances drawn from the gpu culling in the vulkan renderer (the stage P5 of the plan; opengl46_renderer::Render_Instances_Indirect()
// and the rest): the cullings of the passes picked as the opengl renderer picks them, the rendering of the pass ended for the compute
// passes and begun again where it was, the walks of the culled groups shared with the opengl renderer (gfx::scene_walk), and the indirect
// draws of the recorded draws, with multi draws where they follow one another with the same state

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14drawhelpers.h"
#include "rendering/common/walksync.h"
#include "rendering/common/shadersource.h"
#include "rendering/common/depthbias.h"
#include "rendering/common/texturealpha.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <format>

namespace
{

VkPipelineStageFlags2 const compute_stage{VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT};

// the primitives the prepass draws
template <class Primitive> bool isTrianglePrimitive(Primitive const Type)
{
	return (Type == GL_TRIANGLES) || (Type == GL_TRIANGLE_STRIP) || (Type == GL_TRIANGLE_FAN);
}

// draw_indirect(): a draw left out marks the prepass as incomplete, the colour pass writes the depth of what it leaves out
template <class State> bool leaveOut(bool &Incomplete, State const &Draw)
{
	Incomplete = (Incomplete || Draw.depthpass);
	return false;
}

// draw_indirect(): whether the draws can be made at all
bool indirectDrawable(bool const Rendering, std::uint32_t const Count, vk14::scene_program const &Program, vk14::instance_cull const &Cull)
{
	return !((false == Rendering) || (Count == 0) || (Program.vertices != vk14::vertex_kind::scene) || (Cull.command_buffer() == VK_NULL_HANDLE));
}

// draw_indirect(): the blocks of Count recorded draws one after another in the window of the blocks; the multi draw picks them by the
// number of the draw. ~0u: there is no room for them
template <class State, class Recorded> std::uint32_t reserveDrawBlocks(State &Draw, vk14::window_ring const &Draws, Recorded const &Entries, std::size_t const First, std::uint32_t const Count)
{
	auto &window{Draw.draws_window};
	auto const size{static_cast<VkDeviceSize>(Count) * Draws.stride};
	auto slice{(window.open && (size <= Draws.window)) ? Draw.draws_cache.allocate_before(size, Draws.stride, window.base, window.base + Draws.window) : vk14::ring_slice{}};
	if ((false == bool(slice)) && (size <= Draws.window))
	{
		// further on in the ring; the window stays where it is while the blocks lie within it (push_draw_block())
		slice = (window.open ? Draw.draws_cache.allocate_after(size, Draws.stride, window.base) : Draw.draws_cache.allocate(size, Draws.stride));
		if (slice && ((false == window.open) || (slice.offset + slice.size > window.base + Draws.window)))
		{
			window.base = slice.offset;
			window.open = true;
			Draw.set_dirty = true;
		}
	}
	if (false == bool(slice))
	{
		return ~0u;
	}
	for (std::uint32_t i = 0; i < Count; ++i)
	{
		std::memcpy(slice.data + i * Draws.stride, &Entries[First + i].ubs, sizeof(gl::model_ubs));
	}
	return static_cast<std::uint32_t>((slice.offset - window.base) / Draws.stride);
}

// draw_indirect(): the indirect command, with the index buffer of the chunk bound unless it is
template <class State> void issueIndirectCommand(State &Draw, vk14::chunk_source const &Chunk, vk14::instance_cull const &Cull, VkDeviceSize const Offset, std::uint32_t const Count)
{
	auto const commands{Draw.commands};
	if (Chunk.indices == VK_NULL_HANDLE)
	{
		commands->draw_indirect(Cull.command_buffer(), Offset, Count, sizeof(gl::instance_draw_command));
		return;
	}
	if (Chunk.indices != Draw.indices)
	{
		commands->bind_index_buffer(Chunk.indices, 0, VK_INDEX_TYPE_UINT32);
		Draw.indices = Chunk.indices;
	}
	commands->draw_indexed_indirect(Cull.command_buffer(), Offset, Count, sizeof(gl::instance_draw_command));
}

// the end of the run of the draws which follow the one at First with the same state (Mergeable(Other)), at most Longest of them
template <class Mergeable> std::size_t runEnd(std::size_t const First, std::size_t const Count, std::size_t const Longest, Mergeable const &mergeable)
{
	auto last{First + 1};
	while ((last < Count) && (last - First < Longest) && mergeable(last))
	{
		++last;
	}
	return last;
}

// the draws of a run, and the call which made them
template <class Counts> void countRun(Counts &Total, bool const Drawn, std::uint32_t const Drawcount)
{
	if (Drawn)
	{
		Total.draws += Drawcount;
	}
	++Total.calls;
}

// the program of the draws of a run: the multi draw variant when there is one
template <class Program> Program &runProgram(Program *Multidraw, Program &Single)
{
	return (Multidraw != nullptr) ? *Multidraw : Single;
}

// the recorded draws at First and Other can go in one multi draw: the same bank, primitive, faces and kind of command
template <class Recorded, class Commands> bool sameDrawKind(Recorded const &Entries, Commands const &Cmds, std::size_t const First, std::size_t const Other)
{
	return (Entries[Other].group == Entries[First].group) && (Entries[Other].type == Entries[First].type) && (Entries[Other].twosided == Entries[First].twosided) &&
	       (Cmds[Other].indexed == Cmds[First].indexed);
}

// draw_indirect_depth(): the draws of one class of the prepass: how many there are, the longest run of them, whether the runs go
// in one multi draw, and whether the class has the alpha test (class 2)
struct prepass_class_draws
{
	std::size_t count;
	std::size_t longest;
	bool merge;
	bool alpha;
};

// draw_indirect_depth(): what the draws of a class of the prepass are made with. textureOf(index, texture): the prepass draws it,
// with the texture of the alpha test (class 2); sameKind(index, other): the two can go in one multi draw; walk(texture): the
// texture put in its unit; draw(index, drawcount): the run drawn, false when it was left out
template <class TextureOf, class SameKind, class Walk, class Draw> struct prepass_class_calls
{
	TextureOf const &textureOf;
	SameKind const &sameKind;
	Walk const &walk;
	Draw const &draw;
};

// draw_indirect_depth(): the draws of one class of the prepass, one run after another
template <class Counts, class Callables> void drawPrepassClass(Counts &Total, prepass_class_draws const &Draws, Callables const &Calls)
{
	auto const &textureOf{Calls.textureOf};
	auto const &sameKind{Calls.sameKind};
	for (std::size_t index = 0; index < Draws.count;)
	{
		texture_handle texture;
		if (false == textureOf(index, texture))
		{
			++index;
			continue;
		}
		if (Draws.alpha)
		{
			Calls.walk(texture);
		}
		auto last{index + 1};
		if (Draws.merge)
		{
			// the draws which follow in the same bank and of the same primitive, with the same texture for the alpha test. the
			// material doesn't matter to the depth
			texture_handle othertexture;
			last = runEnd(index, Draws.count, Draws.longest, [&sameKind, &textureOf, &othertexture, &texture, index](std::size_t const Other) { return sameKind(index, Other) && textureOf(Other, othertexture) && (othertexture == texture); });
		}
		auto const drawcount{static_cast<std::uint32_t>(last - index)};
		countRun(Total, Calls.draw(index, drawcount), drawcount);
		index = last;
	}
}

// the depth of the colour pass goes a little farther than the surface while the prepass of the instances draws it
template <class Commands, class State> void holdDepthBias(Commands &commands, State &Draw)
{
	commands->set_depth_bias_enable(VK_TRUE);
	commands->set_depth_bias(gfx::prepassBias.constant, 0.f, gfx::prepassBias.slope);
	Draw.biasHeld = true;
}

// the draws of the colour pass set the bias again (apply_draw_state())
template <class Commands, class State> void releaseDepthBias(Commands &commands, State &Draw)
{
	commands->set_depth_bias_enable(VK_FALSE);
	Draw.biasHeld = false;
	Draw.depthBias = -1;
}

// draw_indirect_shadow(): the program the draws of a material are made with in the pass of the shadows
template <class Scene, class Program> Program &shadowProgramOf(Scene const &State, Program *Own, bool const Cube, bool const Alpha)
{
	if (Own != nullptr)
	{
		return *Own;
	}
	if (Cube)
	{
		return Alpha ? *State.cube_alpha_shadow : *State.cube_shadow;
	}
	return Alpha ? *State.alpha_shadow : *State.shadow;
}

// draw_indirect_shadow(): every texture of the material put in its unit
template <class Textures, class Walk> void walkMaterialTextures(Textures const &Units, Walk const &walk)
{
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		if (Units[unit] != null_handle)
		{
			walk(unit, Units[unit]);
		}
	}
}

// render_instances_indirect(): the occlusion test is possible: the targets of the view have the depth
template <class Targets> bool occlusionAvailable(Targets const *Views)
{
	return Global.gfx_gpucull_occlusion && (false == Global.gfx_skippipeline) && (Views != nullptr) && Views->depth;
}

// render_instances_indirect(): the depth pyramid of what the pass drew so far, and the occlusion test made from it
template <class Context, class Commands, class Targets, class Matrix>
void buildOcclusion(Context &ctx, Commands const &commands, Targets const &Views, vk14::cull_occlusion &Occlusion, Matrix const &Projection, Matrix const &Modelview, bool const Mainview)
{
	auto &scene{ctx.scene};
	vk14::barriers(commands, {vk14::use_of(*Views.depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, compute_stage, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT)});
	if (scene.cull.hiz.build(commands, ctx.device.handle(), ctx.memory, ctx.deletions, ctx.uploads.current_value(),
	                         {Views.depth->view(), ctx.sampling.clamp_nearest, glm::ivec2{Views.extent.width, Views.extent.height}}))
	{
		Occlusion = scene.cull.hiz.occlusion(ctx.sampling.clamp_nearest, Projection);
		scene.cull.hiz.made_in(Mainview ? ctx.framecount : vk14::hiz_pyramid::no_frame, Projection * glm::mat4{glm::mat3{Modelview}});
	}
	else
	{
		scene.cull.hiz.made_in(vk14::hiz_pyramid::no_frame, glm::mat4{1.f});
	}
}

// render_instances_indirect(): the occlusion test made from the pyramid, none when it wasn't made
template <class Occlusion> Occlusion const *occlusionIfBuilt(Occlusion const &Test)
{
	return (Test.pyramid != VK_NULL_HANDLE) ? &Test : nullptr;
}

// render_instances_indirect(): the instances seen in the previous frame are drawn first (not in wireframe, which doesn't draw surfaces)
inline bool occlusionInstancesFirst()
{
	return Global.gfx_gpucull_occlusion_instances && (false == Global.bWireFrame);
}

template <class Set> Set pickSet(bool const Condition, Set const Yes, Set const No)
{
	return Condition ? Yes : No;
}
} // namespace

// the cullings

bool vulkan14_renderer::init_cull()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &cull{scene.cull};
	auto const device{ctx.device.handle()};
	vk14::cull_environment environment;
	environment.memory = &ctx.memory;
	environment.uploads = &ctx.uploads;
	environment.deletions = &ctx.deletions;
	environment.ring = &ctx.ring;
	environment.uniform_alignment = ctx.device.caps().limits.minUniformBufferOffsetAlignment;
	environment.storage_alignment = ctx.device.caps().limits.minStorageBufferOffsetAlignment;
	environment.frames = static_cast<std::uint32_t>(ctx.frames.size());
	environment.no_pyramid = vk14::image_descriptor(ctx.sampling.clamp_nearest, scene.depth_empty->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
	if (false == cull.main.init(environment, device, ctx.pipelines, ctx.shaders, scene.pass_layout))
	{
		return false;
	}
	for (auto &cascade : cull.cascades)
	{
		if (false == cascade.init(environment, device, ctx.pipelines, ctx.shaders, scene.pass_layout, &cull.main))
		{
			return false;
		}
	}
	// the kernel of the pyramid may be there already, made for the clouds and the fog without the culling (build_weather_pyramid())
	if ((false == cull.hiz.ready()) && (false == cull.hiz.init(device, ctx.pipelines, ctx.shaders, scene.pass_layout)))
	{
		return false;
	}
	cull.main.begin_frame(ctx.slot, ctx.timelinevalue + 1, ctx.completed());
	cull.ready = true;
	return true;
}

void vulkan14_renderer::destroy_cull()
{
	if (!m_context)
	{
		return;
	}
	auto &cull{m_context->scene.cull};
	auto const device{m_context->device.handle()};
	// the ones which share the kernels of the main view first
	for (auto &cascade : cull.cascades)
	{
		cascade.destroy(device);
	}
	for (auto *culls : {&cull.headlights, &cull.lamps})
	{
		for (auto const &culling : *culls)
		{
			if (culling)
			{
				culling->destroy(device);
			}
		}
		culls->clear();
	}
	cull.main.destroy(device);
	cull.hiz.destroy(device);
	// the clouds and the fog may make it again for themselves
	m_weatherpyramidtried = false;
	cull.shadowfit.destroy(device);
	cull.ready = false;
}

vk14::instance_cull &vulkan14_renderer::pass_cull()
{
	return static_cast<vk14::instance_cull &>(*m_passcull);
}

// the gpu culling runs along the first color pass of the main viewport of a frame, and the passes of the cascades of the sun
// shadows and of the faces of the environment map drawn for it, each with a culling of its own (opengl46_renderer::walk_region_begin())
// the cullings made the first time they're wanted, by the main renderer (before it gives the passes to the walkers)
void vulkan14_renderer::ensure_cull()
{
	auto &cull{m_context->scene.cull};
	if ((m_main == nullptr) && (Global.gfx_gpucull != 0) && (false == cull.ready) && (false == cull.tried))
	{
		cull.tried = true;
		if (false == init_cull())
		{
			ErrorLog("vulkan: the gpu culling of the instances can't be used, the cpu culls them (gfx.gpucull)");
			destroy_cull();
		}
	}
}

void vulkan14_renderer::walk_region_begin()
{
	vk14::instance_cull *passcull{nullptr};
	auto &cull{m_context->scene.cull};
	if ((Global.gfx_gpucull != 0) && (m_current_viewport != nullptr) && (m_current_viewport->main) && m_draw->rendering)
	{
		ensure_cull();
		if (cull.ready)
		{
			if ((m_renderpass.draw_mode == rendermode::color) && (m_instancecullframe != m_framestamp))
			{
				m_instancecullframe = m_framestamp;
				passcull = &cull.main;
			}
			else if ((m_renderpass.draw_mode == rendermode::shadows) && (m_lightshadowcull != nullptr))
			{
				// the map of a set of headlights or the scenery part of the map of a lamp, which picked its culling
				passcull = m_lightshadowcull;
				m_shadowcasters.clear();
			}
			else if ((m_renderpass.draw_mode == rendermode::shadows) && Global.gfx_gpucull_shadows && (m_shadowcascade >= 0) && (m_shadowcascade < static_cast<int>(cull.cascades.size())) &&
			         (false == m_cubeshadows))
			{
				// the cascades of the sun
				passcull = &cull.cascades[m_shadowcascade];
				m_shadowcasters.clear();
			}
		}
	}
	Begin_Pass_Cull(passcull, (passcull == &cull.main));
}

bool vulkan14_renderer::walk_instances_begin()
{
	if (m_indirectcolourpending)
	{
		// the instances culled and recorded by the depth pass of the whole scene, the buckets weren't queued for the cpu
		render_instances_indirect_pending();
	}
	if (m_instancecullpass)
	{
		if (m_passcull->drawing())
		{
			// the buckets of the pass weren't queued for the cpu, which leaves the loop of the walk empty
			if (m_passcull == &m_context->scene.cull.main)
			{
				render_instances_indirect();
			}
			else
			{
				render_instances_indirect_pass();
			}
		}
		else
		{
			// the view of the pass is in place here, the one Render_Instanced() takes
			suspend_rendering();
			pass_cull().dispatch(m_commands, OpenGLMatrices.data(GL_MODELVIEW));
			resume_rendering();
			// what the cpu drew of the sleepers and the models drawn on their own
			Compare_Pass_Cull();
		}
	}
	return m_instancecullpass;
}

void vulkan14_renderer::walk_instances_end()
{
	End_Pass_Cull();
}

// the rendering ended and begun again around the compute passes

void vulkan14_renderer::remember_rendering(VkRenderingInfo const &Info, std::vector<vk14::image_use> const &Uses)
{
	auto &resume{m_draw->resume};
	resume.info = Info;
	resume.info.pNext = nullptr;
	resume.info.flags = 0;
	auto const colours{std::min<std::uint32_t>(Info.colorAttachmentCount, static_cast<std::uint32_t>(resume.colours.size()))};
	for (std::uint32_t i = 0; i < colours; ++i)
	{
		resume.colours[i] = Info.pColorAttachments[i];
		// what was drawn is drawn over
		resume.colours[i].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
	}
	resume.info.colorAttachmentCount = colours;
	resume.info.pColorAttachments = (colours > 0 ? resume.colours.data() : nullptr);
	resume.has_depth = (Info.pDepthAttachment != nullptr);
	if (resume.has_depth)
	{
		resume.depth = *Info.pDepthAttachment;
		resume.depth.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
	}
	resume.info.pDepthAttachment = (resume.has_depth ? &resume.depth : nullptr);
	resume.info.pStencilAttachment = nullptr;
	resume.uses = Uses;
	resume.valid = true;
}

void vulkan14_renderer::suspend_rendering()
{
	auto &draw{*m_draw};
	if (false == draw.rendering)
	{
		return;
	}
	m_commands->end_rendering();
	draw.rendering = false;
}

void vulkan14_renderer::resume_rendering()
{
	auto &draw{*m_draw};
	auto const &resume{draw.resume};
	if (draw.rendering || (false == resume.valid) || (draw.targets == nullptr))
	{
		return;
	}
	auto const commands{m_commands};
	// what the rendering stored before is loaded again. a walker leaves the states of the images the main thread tracks as they were:
	// the rendering left them as it found them
	if (m_main != nullptr)
	{
		vk14::barriers_again(commands, resume.uses);
	}
	else
	{
		vk14::barriers(commands, resume.uses);
	}
	commands->begin_rendering(&resume.info);
	// the dynamic state starts anew with the rendering, the state of the walk goes on
	auto const set{draw.set};
	auto const shadows{draw.shadows};
	auto const blending{draw.blending};
	auto const cullface{draw.cullface};
	auto const twosided{draw.twosided};
	auto const glare{draw.glare};
	auto const additive{draw.additive};
	auto const depthmask_off{draw.depthmask_off};
	auto const decal{draw.decal};
	auto const biasHeld{draw.biasHeld};
	auto *program{draw.program};
	auto const textures{draw.textures};
	start_draws(*draw.targets, static_cast<int>(draw.extent.width), static_cast<int>(draw.extent.height), set, shadows);
	draw.blending = blending;
	draw.cullface = cullface;
	draw.twosided = twosided;
	draw.glare = glare;
	draw.additive = additive;
	draw.depthmask_off = depthmask_off;
	draw.decal = decal;
	draw.biasHeld = biasHeld;
	draw.program = program;
	draw.textures = textures;
	if (draw.depthpass || draw.biasHeld)
	{
		// the bias of the depth pass of the scene (render_scene_depth()) and of the depth drawn inside the colour pass
		// (draw_indirect_depth())
		commands->set_depth_bias_enable(VK_TRUE);
		commands->set_depth_bias(gfx::prepassBias.constant, 0.f, gfx::prepassBias.slope);
	}
}

// the draws

namespace
{

// a variant of a program of the scene, made of its shaders with a definition more: the multi draws (MODEL_DRAWS, of the same
// vertices), or the chunks of the compact layout (COMPACT_VERTEX, vertex_kind::scene_compact). null when its shaders can't be made.
// any thread
struct variant_kind
{
	char const *define;
	char const *label;
	bool compact;
	std::shared_ptr<vk14::scene_program> vk14::scene_program::*slot;
	bool vk14::scene_program::*tried;
	bool vk14::scene_program::*pending;
};

variant_kind const multidraw_kind{"#define MODEL_DRAWS\n", " (multi draws)", false, &vk14::scene_program::multidraw, &vk14::scene_program::multidraw_tried, &vk14::scene_program::multidraw_pending};
variant_kind const compact_kind{"#define COMPACT_VERTEX\n", " (compact)", true, &vk14::scene_program::compact, &vk14::scene_program::compact_tried, &vk14::scene_program::compact_pending};

// the locations vk14::vertex_kind::scene_compact gives (layout_of()): the position, the texture coordinates, the user data, the
// tangent frame as a quaternion
constexpr std::array<std::uint32_t, 4> compact_locations{0, 2, 4, 5};

// whether the vertex shader reads only what the compact layout gives. the COMPACT_VERTEX variant of a vertex.vert older than the
// layout (a game folder whose shaders/vk14 predates it) compiles all the same and reads the normal and the tangent of basic_vertex,
// which aren't there: the geometry would be drawn black
bool reads_compact_layout(vk14::shader_code const &Vertex)
{
	return std::ranges::all_of(gfx::SpirvInputLocations(Vertex.spirv), [](std::uint32_t const Location) { return std::ranges::find(compact_locations, Location) != compact_locations.end(); });
}

std::shared_ptr<vk14::scene_program> make_variant(vk14::shader_library &Shaders, std::string const &Defines, std::string const &Vertex, std::string const &Fragment, std::string const &Name,
                                                  vk14::vertex_kind const Vertices, variant_kind const &Kind)
{
	try
	{
		auto variant{std::make_shared<vk14::scene_program>()};
		variant->defines = Defines + Kind.define;
		variant->vertex = Shaders.get(Vertex, variant->defines);
		if (Kind.compact && (false == reads_compact_layout(*variant->vertex)))
		{
			vk14::compact_layout_failed(Name, std::format("can't be had: its vertex shader {} has no COMPACT_VERTEX path, it reads the normal or the tangent of basic_vertex, which the compact layout doesn't give", Vertex));
			return nullptr;
		}
		variant->fragment = Shaders.get(Fragment, variant->defines);
		variant->vertex_name = Vertex;
		variant->fragment_name = Fragment;
		variant->vertices = Kind.compact ? vk14::vertex_kind::scene_compact : Vertices;
		variant->name = Name + Kind.label;
		// a variant has no variant of its own kind. the one of the multi draws makes a compact one of its own (both definitions), which
		// the multi draws of the chunks of the compact layout take; the compact one makes none more
		(*variant).*Kind.tried = true;
		if (Kind.compact)
		{
			variant->multidraw_tried = true;
		}
		return variant;
	}
	catch (gfx::shader_exception const &Exception)
	{
		vk14::log_error(Exception.what());
		if (Kind.compact)
		{
			// without the variant the chunks of the compact layout would be left out for good: their banks go back to basic_vertex
			vk14::compact_layout_failed(Name, "didn't compile");
		}
	}
	return nullptr;
}

} // namespace

vk14::scene_program *vulkan14_renderer::program_variant(vk14::scene_program &Program, bool &Pending, bool const Compact)
{
	auto const &kind{Compact ? compact_kind : multidraw_kind};
	// made by one of the threads walking the passes (M2)
	std::scoped_lock lock(Program.mutex);
	Pending = false;
	if (Program.*kind.tried)
	{
		Pending = Program.*kind.pending;
		return (Program.*kind.slot).get();
	}
	Program.*kind.tried = true;
	if (auto const scene{(Program.vertices == vk14::vertex_kind::scene) || ((false == Compact) && (Program.vertices == vk14::vertex_kind::scene_compact))}; Program.vertex_name.empty() || Program.fragment_name.empty() || (false == scene))
	{
		return nullptr;
	}
	auto &ctx{*m_context};
	if (Global.gfx_vulkan_asyncresources && ctx.background.running())
	{
		// its shaders are compiled by the background threads (gfx.vulkan.asyncresources), the draws left out till they are, as the
		// ones without their pipeline are: the walk doesn't wait for the compiler, nor do the other threads binding the program for
		// its lock. the program outlives the threads (stopped first when the scene goes)
		Program.*kind.pending = true;
		Pending = true;
		ctx.background.add([&shaders = ctx.shaders, program = &Program, defines = Program.defines, vertex = Program.vertex_name, fragment = Program.fragment_name, name = Program.name,
		                    vertices = Program.vertices, &kind]() {
			auto variant{make_variant(shaders, defines, vertex, fragment, name, vertices, kind)};
			std::scoped_lock const made{program->mutex};
			(*program).*kind.slot = std::move(variant);
			(*program).*kind.pending = false;
		});
		return nullptr;
	}
	Program.*kind.slot = make_variant(ctx.shaders, Program.defines, Program.vertex_name, Program.fragment_name, Program.name, Program.vertices, kind);
	return (Program.*kind.slot).get();
}

vk14::scene_program *vulkan14_renderer::multidraw_program(vk14::scene_program &Program, bool &Pending)
{
	return program_variant(Program, Pending, false);
}

vk14::scene_program *vulkan14_renderer::compact_program(vk14::scene_program &Program, bool &Pending)
{
	return program_variant(Program, Pending, true);
}

bool vulkan14_renderer::draw_indirect(vk14::instance_cull const &Cull, command_set const Set, std::size_t const First, std::uint32_t const Count, vk14::scene_program &Program, vk14::blend_mode const Blend)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	auto const &first{m_indirectdraws[First]};
	if (false == indirectDrawable(draw.rendering, Count, Program, Cull))
	{
		return false;
	}
	auto const &geometry{first.geometry};
	if (vk14::draw_helpers::bankMissing(m_banks, geometry.bank))
	{
		return false;
	}
	// the buffers of the bank of the chunks, with their data on the gpu (the chunks of a multi draw are of one bank). what the prepass
	// of the scene leaves out has its depth written by the colour pass (keepdepth)
	vk14::chunk_source chunk;
	if (false == chunk_of(geometry, chunk))
	{
		return leaveOut(m_prepassincomplete, draw);
	}
	if (auto *program{program_for(Program, chunk)}; (program == nullptr) || (false == bind_scene_pipeline(*program, *draw.targets, Blend, static_cast<int>(chunk.topology))))
	{
		return leaveOut(m_prepassincomplete, draw);
	}
	// the prepass draws the triangles of the draws (draw_indirect_depth())
	auto const triangles{isTrianglePrimitive(first.type)};
	// the faces culled as the walk had them for the draws; the walk goes on with its own
	auto const twosided{draw.twosided};
	draw.twosided = first.twosided;
	apply_draw_state(triangles);
	draw.twosided = twosided;
	// the blocks of the draws, one after another in the window of the blocks: the multi draw picks them by the number of the draw
	std::uint32_t block{~0u};
	if (Count == 1)
	{
		// the block of the recorded draw; the walk goes on with its own model block. what a recorded draw leaves in it (the
		// emission of a lit lamp) would light the tracks and the shapes the walk draws next
		auto const walkubs{model_ubs};
		model_ubs = first.ubs;
		block = push_draw_block();
		model_ubs = walkubs;
	}
	else
	{
		block = reserveDrawBlocks(draw, scene.draws, m_indirectdraws, First, Count);
	}
	// the next draw of the walk pushes a block of its own
	draw.block = ~0u;
	if (block == ~0u)
	{
		return leaveOut(m_prepassincomplete, draw);
	}
	if (draw.set_dirty)
	{
		bind_pass_set();
	}
	if (draw.textures_dirty)
	{
		push_textures();
	}
	vk14::draw_helpers::pushDrawNumber(draw, scene.scene_layout, block);
	bind_chunk_buffers(chunk);
	issueIndirectCommand(draw, chunk, Cull, static_cast<VkDeviceSize>(Cull.draw_command_offset(Set, First)), Count);
	draw.draws += Count;
	return true;
}

vulkan14_renderer::indirect_counts vulkan14_renderer::draw_indirect_colour(vk14::instance_cull const &Cull, command_set const Set)
{
	auto &draw{*m_draw};
	auto const &scene{m_context->scene};
	// the draws were recorded with the seed of scenery models and sleepers, 0 (TAnimModel::RaPrepare()); vehicles drawn since
	// leave their own, which would pick other texture variants than those the draws were recorded and ordered with
	TSubModel::iVariantSeed = 0;
	indirect_counts counts;
	auto const count{m_indirectdraws.size()};
	auto const longest{static_cast<std::size_t>(scene.draws.window / scene.draws.stride)};
	draw.replaying = true;
	for (std::size_t index = 0; index < count;)
	{
		auto const blending{m_indirectdraws[index].blending};
		if (blending)
		{
			walk_blending(true);
		}
		walk_material(m_indirectdraws[index].material, m_indirectdraws[index].submodel);
		auto *program{draw.program};
		auto pending{false};
		auto *multidraw{(m_indirectmultidraw && (program != nullptr)) ? multidraw_program(*program, pending) : nullptr};
		auto last{index + 1};
		if (multidraw != nullptr)
		{
			// the draws which follow with the same state, in one call
			last = runEnd(index, count, longest, [this, index](std::size_t const Other) { return Indirect_Mergeable(index, Other); });
		}
		if ((program != nullptr) && (false == pending))
		{
			auto const drawcount{static_cast<std::uint32_t>(last - index)};
			countRun(counts, draw_indirect(Cull, Set, index, drawcount, runProgram(multidraw, *program), (draw.blending ? vk14::blend_mode::scene_alpha : vk14::blend_mode::none)), drawcount);
		}
		index = last;
		if (blending)
		{
			walk_blending(false);
		}
	}
	draw.replaying = false;
	if (count > 0)
	{
		// the model block the draws made one by one leave behind
		model_ubs = m_indirectdraws.back().ubs;
	}
	model_ubs.emission = 0.0f;
	return counts;
}

vulkan14_renderer::indirect_counts vulkan14_renderer::draw_indirect_depth(vk14::instance_cull const &Cull, command_set const Set)
{
	auto &draw{*m_draw};
	auto const &scene{m_context->scene};
	auto const commands{m_commands};
	// as in draw_indirect_colour(): the seed the draws were recorded with
	TSubModel::iVariantSeed = 0;
	indirect_counts counts;
	auto const count{m_indirectdraws.size()};
	auto const longest{static_cast<std::size_t>(scene.draws.window / scene.draws.stride)};
	// whether the prepass of the class draws the draw, and with which diffuse texture (class 2)
	auto const prepass_texture = [this](std::size_t const Index, int const Prepassclass, texture_handle &Texture) {
		return prepass_draw_class(m_indirectdraws[Index], Texture) == Prepassclass;
	};
	// inside the colour pass the depth goes a little farther than the surface, without the colour (the depth pass of the scene has
	// its own state)
	auto const insidecolour{false == draw.depthpass};
	if (insidecolour)
	{
		holdDepthBias(commands, draw);
	}
	walk_blending(false);
	auto const blend{insidecolour ? vk14::blend_mode::no_colour : vk14::blend_mode::none};
	// the draws without the alpha test first, then the ones with it, one program each
	for (auto prepassclass = 1; prepassclass <= 2; ++prepassclass)
	{
		auto &program{prepassclass == 1 ? *scene.prepass : *scene.prepass_alpha};
		auto pending{false};
		auto *multidraw{m_indirectmultidraw ? multidraw_program(program, pending) : nullptr};
		if (pending)
		{
			// the shaders of its multi draws are being compiled: its draws are left out, the colour pass writes their depth
			leaveOut(m_prepassincomplete, draw);
			continue;
		}
		auto const textureOf = [&prepass_texture, prepassclass](std::size_t const Index, texture_handle &Texture) { return prepass_texture(Index, prepassclass, Texture); };
		auto const sameKind = [this](std::size_t const Index, std::size_t const Other) { return sameDrawKind(m_indirectdraws, m_indirectcommands, Index, Other); };
		// the texture of the alpha test of the prepass, which the record of the walk for the colour pass doesn't take (bindTexture())
		auto const walk = [this](texture_handle const Texture) { bindTexture(0, Texture); };
		auto const drawRun = [this, &Cull, Set, multidraw, &program, blend](std::size_t const Index, std::uint32_t const Drawcount) { return draw_indirect(Cull, Set, Index, Drawcount, runProgram(multidraw, program), blend); };
		prepass_class_calls<decltype(textureOf), decltype(sameKind), decltype(walk), decltype(drawRun)> const calls{textureOf, sameKind, walk, drawRun};
		drawPrepassClass(counts, prepass_class_draws{count, longest, multidraw != nullptr, prepassclass == 2}, calls);
	}
	if (insidecolour)
	{
		releaseDepthBias(commands, draw);
	}
	return counts;
}

// the program of the depth prepass which draws a recorded draw (prepass_class()), 0 for none, with the diffuse texture of the alpha
// test for class 2. a texture every texel of which passes the test goes to the program without it (texture_passes_alpha_test()), where
// the opacity of the material doesn't test above what that keeps (gfx::PrepassKeepsKeptAlpha())
int vulkan14_renderer::prepass_draw_class(indirect_draw const &Entry, texture_handle &Texture)
{
	Texture = null_handle;
	if ((Entry.blending) || (Entry.ubs.opacity < 0.f))
	{
		return 0;
	}
	if (false == isTrianglePrimitive(Entry.type))
	{
		return 0;
	}
	if (auto const prepassclass{prepass_class(Entry.material)}; prepassclass != 2)
	{
		return prepassclass;
	}
	// the diffuse texture of the colour pass, the same choice as walk_material() makes
	auto const &material{m_materials.material(Entry.material)};
	auto const &textures{material.texture_variants.empty() ? material.textures : material.GetTextures(TSubModel::VariantId(Entry.submodel))};
	if (textures[0] == null_handle)
	{
		return 0;
	}
	if (texture_passes_alpha_test(textures[0]) && gfx::PrepassKeepsKeptAlpha(Entry.ubs.opacity))
	{
		return 1;
	}
	Texture = textures[0];
	return 2;
}

vulkan14_renderer::indirect_counts vulkan14_renderer::draw_indirect_shadow(vk14::instance_cull const &Cull, command_set const Set)
{
	auto const &scene{m_context->scene};
	indirect_counts counts;
	auto const count{m_indirectdraws.size()};
	auto const longest{static_cast<std::size_t>(scene.draws.window / scene.draws.stride)};
	auto const walk = [this](std::size_t const Unit, texture_handle const Texture) { walk_texture(Unit, Texture); };
	for (std::size_t index = 0; index < count;)
	{
		auto const &entry{m_indirectdraws[index]};
		auto const texture{Indirect_Shadow_Texture(entry.material)};
		// a material which moves its vertices itself: its own program, with its textures; the draws of it alone go together
		auto *own{own_shadow_program(entry.material)};
		auto &program{shadowProgramOf(scene, own, m_cubeshadows, texture != null_handle)};
		auto pending{false};
		auto *multidraw{m_indirectmultidraw ? multidraw_program(program, pending) : nullptr};
		if (pending)
		{
			// the shaders of its multi draws are being compiled: the draw is left out till they're there
			++index;
			continue;
		}
		auto last{index + 1};
		if (multidraw != nullptr)
		{
			// the draws which follow in the same bank and of the same primitive, with the same texture for the alpha test
			last = runEnd(index, count, longest, [this, &entry, texture, own, index](std::size_t const Other) {
				return sameDrawKind(m_indirectdraws, m_indirectcommands, index, Other) && (Indirect_Shadow_Texture(m_indirectdraws[Other].material) == texture) &&
				       (own_shadow_program(m_indirectdraws[Other].material) == own) && ((own == nullptr) || (m_indirectdraws[Other].material == entry.material));
			});
		}
		if (own != nullptr)
		{
			walkMaterialTextures(m_materials.material(entry.material).textures, walk);
		}
		else if (texture != null_handle)
		{
			walk_texture(0, texture);
		}
		auto const drawcount{static_cast<std::uint32_t>(last - index)};
		countRun(counts, draw_indirect(Cull, Set, index, drawcount, runProgram(multidraw, program), vk14::blend_mode::none), drawcount);
		index = last;
	}
	return counts;
}

void vulkan14_renderer::record_indirect_draws(vk14::instance_cull &Cull, bool const Cascade)
{
	m_indirectcull = &Cull;
	Walk_Indirect_Draws(Cull, Cascade);
	if (false == Cull.dispatched())
	{
		// the culling didn't run (its buffers or its data of the frame couldn't be had): there are no results to draw its instances
		// from, and the commands of an earlier frame aren't theirs
		m_indirectdraws.clear();
		m_indirectcommands.clear();
	}
	auto const orderstart{std::chrono::steady_clock::now()};
	// with multi draws the draws with the same state follow one another; the order goes into the commands, so it comes first
	m_indirectmultidraw = Global.gfx_gpucull_multidraw;
	if (m_indirectmultidraw && (false == m_indirectdraws.empty()))
	{
		Order_Indirect_Draws();
	}
	Cull.fill_commands(m_commands, m_indirectcommands);
	m_walkcounts.ordertime += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - orderstart).count();
}

// the instances of the main view: the depth pyramid of what the pass drew so far, the culling, the walks, the depth first (the
// depth pass of the scene, gfx.depthprepass), the colour; in two phases the instances seen in the previous frame first
void vulkan14_renderer::render_instances_indirect()
{
	auto const cpustart{std::chrono::steady_clock::now()};
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &cull{scene.cull.main};
	auto const &draw{*m_draw};
	auto const commands{m_commands};
	auto const viewport{static_cast<std::size_t>(m_current_viewport - m_viewports.data())};
	auto const *targets{viewport < scene.targets.size() ? &scene.targets[viewport] : nullptr};
	auto const projection{OpenGLMatrices.data(GL_PROJECTION)};

	suspend_rendering();
	// the occlusion test against the depth drawn so far in the pass: cab, terrain, shapes, tracks, vehicles, other models
	vk14::cull_occlusion occlusion;
	auto const build = [this, &ctx, commands, targets, &occlusion, &projection]() {
		// the weather of the next frame asks it what the scenery hid, of the main view
		auto const mainview{(m_current_viewport != nullptr) && m_current_viewport->main && (m_renderpass.draw_mode == rendermode::color)};
		buildOcclusion(ctx, commands, *targets, occlusion, projection, OpenGLMatrices.data(GL_MODELVIEW), mainview);
	};
	auto const useocclusion{occlusionAvailable(targets)};
	if (useocclusion)
	{
		build();
	}
	// in two phases the instances seen in the previous frame are drawn first, and the others are tested against a pyramid made
	// again with their depth in it (not in wireframe, which doesn't draw surfaces)
	cull.dispatch(commands, OpenGLMatrices.data(GL_MODELVIEW), occlusionIfBuilt(occlusion), occlusionInstancesFirst());
	// the draws, recorded while the gpu culls
	record_indirect_draws(cull, false);

	// two phases only with the occlusion test, which needs the targets
	auto const twophase{useocclusion && cull.two_phase()};
	auto const draws{false == m_indirectdraws.empty()};
	// the depth comes first in the depth pass of the whole scene, which leaves the colour to the colour pass, and with the depth
	// prepass of the instances
	auto const depthfirst{draw.depthpass || (Global.gfx_depthprepass && (false == Global.bWireFrame))};
	indirect_counts prepasscounts;
	indirect_counts colourcounts;
	auto colourset{command_set::first};
	// the draws of the culling with the set of its commands: the depth, the colour
	auto const drawPhase = [this, &cull, &prepasscounts, &colourcounts](bool const Depth, bool const Colour, command_set const Depthset, command_set const Colourset) {
		use_cull_pass_sets(&cull);
		if (Depth)
		{
			prepasscounts += draw_indirect_depth(cull, Depthset);
		}
		if (Colour)
		{
			colourcounts += draw_indirect_colour(cull, Colourset);
		}
		use_cull_pass_sets(nullptr);
	};
	resume_rendering();
	if (twophase)
	{
		if (draws)
		{
			// the instances seen in the previous frame, then the pyramid again, with them in it
			drawPhase(depthfirst, false == depthfirst, command_set::first, command_set::first);
		}
		suspend_rendering();
		if (draws)
		{
			build();
		}
		// the others are tested against it; with no draws the instances are only marked for the next frame
		cull.dispatch_second(commands, occlusion);
		resume_rendering();
		colourset = pickSet(depthfirst, command_set::all, command_set::second);
	}
	if (draws)
	{
		drawPhase(depthfirst, false == draw.depthpass, pickSet(twophase, command_set::second, command_set::first), colourset);
	}
	if (draw.depthpass)
	{
		// the colour pass takes the draws from here, and counts them
		m_indirectcolourpending = true;
		m_indirectcolourset = colourset;
		m_indirectcoloursleepers = m_sleeperspass;
		m_indirectcolourmodels = m_modelspass;
		if (sceneRecording)
		{
			// where the colour pass drawing the record draws them, in the light the walk had here. what the walk counts is counted by
			// the colour pass as its own, without the depth
			recordInstances();
		}
		else
		{
			m_renderpass.draw_stats.drawcalls += static_cast<int>(prepasscounts.calls);
		}
		colourcounts.draws = static_cast<std::uint32_t>(m_indirectdraws.size());
	}
	else
	{
		m_renderpass.draw_stats.instanced_drawcalls += static_cast<int>(colourcounts.calls);
		m_renderpass.draw_stats.drawcalls += static_cast<int>(prepasscounts.calls);
		// the count of the frame the gpu reported last
		m_renderpass.draw_stats.instances += static_cast<int>(cull.last_count());
		m_renderpass.draw_stats.models += static_cast<int>(cull.last_count());
	}
	cull.draw_result(colourcounts.draws, prepasscounts.draws, colourcounts.calls, prepasscounts.calls, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cpustart).count());
}

// the instances of a pass other than the main view: the culling of the pass with its own camera, no occlusion test, the draws
// recorded the same way, then drawn once with the programs the pass draws with on the cpu
void vulkan14_renderer::render_instances_indirect_pass()
{
	auto const cpustart{std::chrono::steady_clock::now()};
	auto &cull{pass_cull()};
	auto &cascades{m_context->scene.cull.cascades};
	suspend_rendering();
	cull.dispatch(m_commands, OpenGLMatrices.data(GL_MODELVIEW));
	record_indirect_draws(cull, (&cull >= cascades.data()) && (&cull < cascades.data() + cascades.size()));
	resume_rendering();

	indirect_counts counts;
	if (false == m_indirectdraws.empty())
	{
		use_cull_pass_sets(&cull);
		counts = (m_renderpass.draw_mode == rendermode::shadows ? draw_indirect_shadow(cull, command_set::first) : draw_indirect_colour(cull, command_set::first));
		use_cull_pass_sets(nullptr);
	}
	m_renderpass.draw_stats.instanced_drawcalls += static_cast<int>(counts.calls);
	// the count of the frame the gpu reported last
	m_renderpass.draw_stats.instances += static_cast<int>(cull.last_count());
	m_renderpass.draw_stats.models += static_cast<int>(cull.last_count());
	cull.draw_result(counts.draws, 0, counts.calls, 0, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cpustart).count());
}

// the colour of the instances culled and recorded by the depth pass of the whole scene
void vulkan14_renderer::render_instances_indirect_pending()
{
	m_indirectcolourpending = false;
	auto &cull{m_context->scene.cull.main};
	indirect_counts colourcounts;
	if (false == m_indirectdraws.empty())
	{
		auto const cpustart{std::chrono::steady_clock::now()};
		use_cull_pass_sets(&cull);
		colourcounts = draw_indirect_colour(cull, m_indirectcolourset);
		use_cull_pass_sets(nullptr);
		cull.draw_result(colourcounts.draws, cull.prepass_draws(), colourcounts.calls, cull.prepass_calls(), cull.cpu_time() + std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cpustart).count());
	}
	m_renderpass.draw_stats.instanced_drawcalls += static_cast<int>(colourcounts.calls);
	m_renderpass.draw_stats.instances += static_cast<int>(cull.last_count());
	m_renderpass.draw_stats.models += static_cast<int>(cull.last_count());
}

// the cascades of the sun shadows fitted to the depth of the main view (opengl46_renderer::Shadow_Fit())

char const *vulkan14_renderer::shadow_fit_unavailable(viewport_config const &Viewport) const
{
	auto const shadowviews{std::ranges::count_if(m_viewports, [](viewport_config const &View) { return View.shadow; })};
	return gfx::shadow_fit::unavailable(false == Global.gfx_skippipeline, Viewport.shadow, static_cast<std::size_t>(shadowviews));
}

bool vulkan14_renderer::shadow_fit(viewport_config const &Viewport, std::array<float, gl::MAX_CASCADES + 1> &Splits, gfx::shadow_fit::areas &Areas)
{
	auto &ctx{*m_context};
	auto &cull{ctx.scene.cull};
	auto const *unavailable{Global.gfx_shadow_sdsm ? shadow_fit_unavailable(Viewport) : nullptr};
	if (Global.gfx_shadow_sdsm && (unavailable == nullptr))
	{
		if (cull.shadowfit)
		{
			// takes in what came back
			cull.shadowfit.take_newest(ctx.completed());
		}
		else
		{
			unavailable = "no compute passes";
		}
	}
	return cull.shadowfit.fit(m_framestamp, m_colorpass.pass_camera, unavailable, Splits, Areas, sunCascades.State());
}

void vulkan14_renderer::measure_shadow_fit(std::size_t const Viewport)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &cull{scene.cull};
	if (auto const &vp{m_viewports[Viewport]}; (false == screenEffectsView(vp)) || (false == Global.gfx_shadow_sdsm) || (shadow_fit_unavailable(vp) != nullptr) || (Viewport >= scene.targets.size()) || (false == bool(scene.targets[Viewport].depth)))
	{
		return;
	}
	if ((false == bool(cull.shadowfit)) && (false == cull.shadowfit_tried))
	{
		cull.shadowfit_tried = true;
		if (false == cull.shadowfit.init(ctx.device.handle(), ctx.pipelines, ctx.shaders, scene.pass_layout, ctx.memory, static_cast<std::uint32_t>(ctx.frames.size())))
		{
			ErrorLog("vulkan: the cascades of the sun shadows can't be fitted to the depth of the view (gfx.shadow.sdsm)");
			cull.shadowfit.destroy(ctx.device.handle());
		}
	}
	if (false == bool(cull.shadowfit))
	{
		return;
	}
	auto const &targets{scene.targets[Viewport]};
	auto const commands{m_commands};
	vk14::barriers(commands, {vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, compute_stage, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT)});
	gfx::shadow_fit::view const view{m_colorpass.pass_camera.position(), m_colorpass.pass_camera.projection(), glm::mat3{m_colorpass.pass_camera.modelview()},
	                                 gfx::shadow_fit::light_rotation(m_sunlight.direction), gfx::shadow_fit::fixed_splits().back()};
	ctx.passes.begin_pass("sun shadows fitted to the depth");
	cull.shadowfit.measure(commands, {targets.depth->view(), ctx.sampling.clamp_nearest, glm::ivec2{targets.extent.width, targets.extent.height}}, view, m_framestamp, ctx.slot, ctx.timelinevalue + 1);
	ctx.passes.end_pass();
}
