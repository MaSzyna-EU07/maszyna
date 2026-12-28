/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/smokebillboards.h"

#include "rendering/common/particlecap.h"
#include "rendering/openglcamera.h"
#include "rendering/particles.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <map>
#include <span>
#include <utility>

namespace
{

std::array<std::pair<glm::vec3, glm::vec2>, gfx::smokeVerticesPerParticle> const billboard{{
    {{-0.5f, -0.5f, 0.f}, {0.f, 0.f}}, {{0.5f, -0.5f, 0.f}, {1.f, 0.f}}, {{0.5f, 0.5f, 0.f}, {1.f, 1.f}}, {{-0.5f, -0.5f, 0.f}, {0.f, 0.f}}, {{0.5f, 0.5f, 0.f}, {1.f, 1.f}}, {{-0.5f, 0.5f, 0.f}, {0.f, 1.f}},
}};

} // namespace

void gfx::SmokeBillboards(opengl_camera const &Camera, std::vector<SmokeVertex> &Vertices)
{
	Vertices.clear();
	if (false == Global.Smoke)
	{
		return;
	}
	// the visible smoke sources, arranged by distance to camera. it is negative when the camera is inside the source's bounding area
	std::multimap<float, smoke_source const &> sources;
	for (auto const &source : simulation::particles().sequence())
	{
		if (false == Camera.visible(source.area()))
		{
			continue;
		}
		sources.emplace(static_cast<float>(glm::length(Camera.position() - source.area().center) - source.area().radius), source);
	}
	if (sources.empty())
	{
		return;
	}
	auto const camerarotation{glm::mat3(Camera.modelview())};
	auto const shares{particle_cap::NearestFirst(sources, particle_cap::MOST_PARTICLES)};
	Vertices.reserve(particle_cap::Total(shares) * billboard.size());
	SmokeVertex vertex;
	for (auto const &[source, count] : shares)
	{
		auto const colour{glm::clamp(source->color() * (glm::vec3{Global.DayLight.ambient} + 0.35f * glm::vec3{Global.DayLight.diffuse}) * simulation::Environment.light_intensity(), glm::vec3{0.f}, glm::vec3{1.f})};
		for (auto const &particle : std::span{source->sequence()}.first(count))
		{
			vertex.color = glm::vec4{colour, std::clamp(particle.opacity, 0.0f, 1.0f) * source->fade_in(particle.age)};
			auto const offset{glm::vec3{particle.position - Camera.position()}};
			auto const rotation{glm::angleAxis(particle.rotation, glm::vec3{0.f, 0.f, 1.f})};
			for (auto const &[corner, texture] : billboard)
			{
				vertex.position = offset + (rotation * corner * particle.size) * camerarotation;
				vertex.texture = texture;
				Vertices.emplace_back(vertex);
			}
		}
	}
}
