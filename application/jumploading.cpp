/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/jumploading.h"

#include <algorithm>
#include <format>
#include <utility>

#include <glm/geometric.hpp>

#include "rendering/common/modelprefetch.h"
#include "rendering/geometrystreamer.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

namespace
{

constexpr double jumpDistance{500.0}; // m in a frame: no vehicle goes that far
// fewer things missing are made by the first frame drawn: the screen would only flash (63 of them took 80 ms)
constexpr std::size_t worthWaiting{100};
// the rest comes as it's drawn
constexpr std::chrono::seconds longest{30};

} // namespace

jump_loading &jump_loading::instance()
{
	static jump_loading loading;
	return loading;
}

void jump_loading::Update(glm::dvec3 const &Camera)
{
	auto const before{std::exchange(m_camera, Camera)};
	if ((false == simulation::is_ready) || Global.test.enabled)
	{
		return;
	}
	if (before.has_value() && (glm::distance(*before, Camera) > jumpDistance) && (m_active || (false == Global.gfx_skiprendering)))
	{
		begin(Camera);
	}
	else if (m_active)
	{
		load(Camera);
	}
}

void jump_loading::Stop()
{
	m_camera.reset();
	if (m_active)
	{
		m_active = false;
		Global.gfx_skiprendering = false;
	}
}

float jump_loading::Progress() const
{
	return m_total > 0 ? static_cast<float>(m_total - std::min(m_left, m_total)) / static_cast<float>(m_total) : 1.f;
}

void jump_loading::begin(glm::dvec3 const &Camera)
{
	m_start = std::chrono::steady_clock::now();
	m_total = 0;
	GfxRenderer->Collect_Start_Textures(true);
	if (GfxRenderer->Streams_Geometry() || GfxRenderer->Prefetches_Textures())
	{
		gfx::model_prefetch::instance().update(Camera, true);
	}
	GfxRenderer->Prefetch_Surroundings(Camera);
	GfxRenderer->Collect_Start_Textures(false);
	load(Camera);
	if (m_active && (m_left < worthWaiting))
	{
		m_active = false;
		Global.gfx_skiprendering = false;
	}
}

void jump_loading::load(glm::dvec3 const &Camera)
{
	constexpr std::chrono::milliseconds share{10}; // of a frame, for each of the kinds
	m_left = GfxRenderer->Make_Start_Textures();
	if (GfxRenderer->Streams_Geometry() || scene::basic_section::StreamsShapes())
	{
		m_left += gfx::geometry_streamer::instance().finish(share);
	}
	if (scene::basic_section::StreamsShapes())
	{
		simulation::Region->PrefetchShapes(Camera, {}, share);
	}
	m_total = std::max(m_total, m_left);
	auto const time{std::chrono::steady_clock::now() - m_start};
	auto const active{(m_left > 0) && (time < longest)};
	if (m_active && (false == active))
	{
		WriteLog(std::format("Camera jump: {} of {} textures and meshes of the place loaded in {} ms", m_total - m_left, m_total, std::chrono::duration_cast<std::chrono::milliseconds>(time).count()));
	}
	m_active = active;
	Global.gfx_skiprendering = active;
}
