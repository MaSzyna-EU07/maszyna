/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the walk of the opaque region made once (render_scene_depth()): the depth pass of the scene draws the depth of the draws of its walk
// and records the colour draws the same walk makes in the colour pass, which then draws the record in the order of the walk instead of
// walking the scene again. a draw goes with what the walk set for it: the program and the textures of the colour pass (the depth pass
// binds those of the prepass), the model block, the chunks, the instances it placed, the header of the lights, the faces and the
// blending. the instances culled on the gpu are drawn where the walk had them (render_instances_indirect_pending())

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14context.h"

#include <algorithm>
#include <utility>

void vulkan14_renderer::recordMaterial(material_handle const Material, std::array<texture_handle, gl::MAX_TEXTURES> const &Textures, vk14::scene_program *const Program)
{
	recordState.program = Program;
	recordState.textures = Textures;
	// what prepassed_alpha() asks of the walk; whether the prepass found the texture loaded is asked when the colour pass draws it
	recordState.prepassable = (false == m_draw->blending) && (model_ubs.opacity >= 0.f) && (Textures[0] != null_handle) && (prepass_class(Material) == 2);
	recordState.prepassTexture = Textures[0];
	recordState.known |= RecordedState::knownProgram | RecordedState::knownMaterial;
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		recordState.known |= (RecordedState::knownTextures << unit);
	}
	recordStateDirty = true;
}

void vulkan14_renderer::recordDraw(gfx::geometry_handle const *const First, std::size_t const Count)
{
	if (recordStateDirty)
	{
		recordStates.push_back(recordState);
		recordStateDirty = false;
	}
	auto const &draw{*m_draw};
	auto &entry{recordDraws.emplace_back()};
	entry.ubs = model_ubs;
	entry.state = static_cast<std::uint32_t>(recordStates.size() - 1);
	entry.chunkFirst = static_cast<std::uint32_t>(recordChunks.size());
	entry.chunkCount = static_cast<std::uint32_t>(Count);
	recordChunks.insert(recordChunks.end(), First, First + Count);
	entry.instanceCount = m_current_instance_count;
	entry.instanceBase = m_current_instance_base;
	entry.instanceWindow = draw.instances_window.base;
	entry.instanceWindowOpen = draw.instances_window.open;
	entry.lightOffset = draw.light_offset;
	entry.blending = draw.blending;
	entry.cullface = draw.cullface;
	entry.twosided = draw.twosided;
	entry.glare = draw.glare;
	entry.additive = draw.additive;
}

void vulkan14_renderer::recordInstances()
{
	auto &entry{recordDraws.emplace_back()};
	entry.chunkCount = 0;
	entry.lightOffset = m_draw->light_offset;
}

void vulkan14_renderer::beginRecording()
{
	recordStates.clear();
	recordDraws.clear();
	recordChunks.clear();
	recordState = RecordedState{};
	recordStateDirty = true;
	recordStats = m_renderpass.draw_stats;
	m_renderpass.draw_stats = {};
	sceneRecording = true;
}

void vulkan14_renderer::endRecording()
{
	sceneRecording = false;
	sceneRecorded = true;
	// the state the walk left: the colour pass goes on with it after the record (replayScene())
	auto const &draw{*m_draw};
	recordEndUbs = model_ubs;
	recordEnd = RecordedDraw{};
	recordEnd.instanceCount = m_current_instance_count;
	recordEnd.instanceBase = m_current_instance_base;
	recordEnd.lightOffset = draw.light_offset;
	recordEnd.blending = draw.blending;
	recordEnd.cullface = draw.cullface;
	recordEnd.twosided = draw.twosided;
	recordEnd.glare = draw.glare;
	recordEnd.additive = draw.additive;
	// what the walk counted, which the colour pass counts as its own; the depth pass goes on with what it counted before
	std::swap(recordStats, m_renderpass.draw_stats);
	m_renderpass.draw_stats += recordStats;
}

void vulkan14_renderer::replayLight(std::uint32_t const Offset)
{
	auto &draw{*m_draw};
	if (draw.light_offset != Offset)
	{
		draw.light_offset = Offset;
		draw.set_dirty = true;
	}
}

void vulkan14_renderer::replayState(RecordedState const &State)
{
	auto &draw{*m_draw};
	if ((State.known & RecordedState::knownProgram) != 0)
	{
		draw.program = State.program;
	}
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		if (((State.known & (RecordedState::knownTextures << unit)) != 0) && (draw.textures[unit] != State.textures[unit]))
		{
			draw.textures[unit] = State.textures[unit];
			draw.textures_dirty = true;
		}
	}
	if ((State.known & RecordedState::knownMaterial) != 0)
	{
		// as walk_material() sets it in the colour pass
		draw.prepassed = draw.keepdepth && State.prepassable && (std::ranges::find(m_prepassunready, State.prepassTexture) == m_prepassunready.end());
	}
	if ((State.known & RecordedState::knownDecal) != 0)
	{
		draw.decal = State.decal;
	}
}

void vulkan14_renderer::replayFaces(RecordedDraw const &Entry)
{
	auto &draw{*m_draw};
	draw.blending = Entry.blending;
	draw.cullface = Entry.cullface;
	draw.twosided = Entry.twosided;
	draw.glare = Entry.glare;
	draw.additive = Entry.additive;
	m_current_instance_count = Entry.instanceCount;
	m_current_instance_base = Entry.instanceBase;
}

void vulkan14_renderer::replayDraw(RecordedDraw const &Entry, float const ShadowTone)
{
	auto &draw{*m_draw};
	replayFaces(Entry);
	model_ubs = Entry.ubs;
	// the tone of the shadows is the one of the colour pass (setup_shadow_color()), which the walk doesn't change
	model_ubs.shadow_tone = ShadowTone;
	if ((draw.instances_window.base != Entry.instanceWindow) || (draw.instances_window.open != Entry.instanceWindowOpen))
	{
		// the matrices of the instances the walk placed in the window of the ring it had then
		draw.instances_window.base = Entry.instanceWindow;
		draw.instances_window.open = Entry.instanceWindowOpen;
		draw.set_dirty = true;
	}
	for (std::uint32_t chunk = 0; chunk < Entry.chunkCount; ++chunk)
	{
		// the chunks drawn together share the block of the draw (walk_draw())
		draw_chunk(recordChunks[Entry.chunkFirst + chunk], chunk == 0);
	}
}

void vulkan14_renderer::replayScene()
{
	sceneRecorded = false;
	auto &draw{*m_draw};
	auto const window{draw.instances_window};
	auto const shadowTone{model_ubs.shadow_tone};
	std::uint32_t state{~0u};
	for (auto const &entry : recordDraws)
	{
		replayLight(entry.lightOffset);
		if (entry.chunkCount == 0)
		{
			// which binds the programs and the textures of its draws: the draw after it binds its own
			render_instances_indirect_pending();
			state = ~0u;
			continue;
		}
		if (entry.state != state)
		{
			state = entry.state;
			replayState(recordStates[state]);
		}
		replayDraw(entry, shadowTone);
	}
	// the state the walk left, and the window of the instances the colour pass places its own in
	replayState(recordState);
	replayFaces(recordEnd);
	model_ubs = recordEndUbs;
	model_ubs.shadow_tone = shadowTone;
	replayLight(recordEnd.lightOffset);
	if ((draw.instances_window.base != window.base) || (draw.instances_window.open != window.open))
	{
		draw.instances_window = window;
		draw.set_dirty = true;
	}
	m_renderpass.draw_stats += recordStats;
}
