/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the release of the textures of far vehicles, and the read ahead of the textures around the camera (gfx.textures.streaming)

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"

#include <chrono>
#include <cmath>
#include <vector>

// Renders the per-track sleeper instances (TTrack::m_sleeper_local_transforms) using the
// existing GPU-instanced submodel pipeline. The track owns a vector of pre-baked
// local-space matrices; we compose each with `view * translate(track_origin - camera)`
// to get a camera-space modelview, then issue glDrawElementsInstancedBaseVertexBaseInstance
// calls -- one per LOD band of the sleepers.
//
// Skipped entirely when:
//   - Global.SleeperDistance == 0 (sleeper rendering globally disabled)
//   - the track has no sleepermodel
//   - the track is farther than Global.SleeperDistance meters from the camera
// releases gl textures used only by vehicles farther than gfx.textures.releasedistance times the draw range
void opengl46_renderer::Update_Texture_Release()
{
	if (m_colorpass.draw_range <= 0.f)
	{
		return;
	}
	modelTextures.ReleaseFar(m_textures, m_materials, m_colorpass.pass_camera.position(), m_colorpass.draw_range);
}

// with gfx.textures.streaming the data of a texture is read when it's going to be drawn, not with the scenery: the textures of the
// whole scenery don't fit in memory. the cells of the region within the draw range and a margin around the camera are gone through
// a few in a frame, and the textures of what they hold which will be seen from there are read ahead, as are the ones of the vehicles
// nearby. what is drawn without that waits for its data to be read
void opengl46_renderer::Update_Texture_Prefetch()
{
	if (m_colorpass.draw_range <= 0.f)
	{
		return;
	}
	double const margin{500.0}; // m: the way the data has to arrive
	std::size_t const cellsperframe{32};
	auto const camera{m_colorpass.pass_camera.position()};
	auto const cullRange{static_cast<double>(m_colorpass.draw_range) + margin};

	// the sections around the camera, the same way Render(scene::basic_region *) picks them
	int constexpr cellspersection{(scene::EU07_SECTIONSIZE / scene::EU07_CELLSIZE) * (scene::EU07_SECTIONSIZE / scene::EU07_CELLSIZE)};
	auto const *region{simulation::Region};
	if (scene::sections_on_tiles())
	{
		// on a curved body the sections are keyed by the tiles of the cube, which have no rows and columns across the edges of its
		// faces: the cursor goes through the cells of the sections within the range
		std::vector<scene::basic_section *> sections;
		region->sections(camera, static_cast<float>(cullRange), sections);
		auto const tilecellcount{sections.size() * cellspersection};
		auto const tilesteps{m_prefetchcursor == 0 ? tilecellcount : cellsperframe};
		for (std::size_t step = 0; (step < tilesteps) && (tilecellcount > 0); ++step, ++m_prefetchcursor)
		{
			auto const index{m_prefetchcursor % tilecellcount};
			Prefetch_Cell(*sections[index / cellspersection], index % cellspersection, camera, cullRange, margin);
		}
	}
	else
	{
		auto const camerax{static_cast<int>(std::floor(camera.x / scene::EU07_SECTIONSIZE + scene::EU07_REGIONSIDESECTIONCOUNT / 2))};
		auto const cameraz{static_cast<int>(std::floor(camera.z / scene::EU07_SECTIONSIZE + scene::EU07_REGIONSIDESECTIONCOUNT / 2))};
		int const segmentcount{2 * static_cast<int>(std::ceil(cullRange / scene::EU07_SECTIONSIZE))};
		int const side{segmentcount + 1};
		int const originx{camerax - segmentcount / 2};
		int const originz{cameraz - segmentcount / 2};
		auto const cellcount{static_cast<std::size_t>(side) * side * cellspersection};

		// the first time the whole range at once: the textures around the start are read by the workers, not one by one by the first frame
		auto const steps{m_prefetchcursor == 0 ? cellcount : cellsperframe};
		for (std::size_t step = 0; step < steps; ++step, ++m_prefetchcursor)
		{
			auto const index{m_prefetchcursor % cellcount};
			auto const sectionindex{static_cast<int>(index / cellspersection)};
			auto const row{originz + sectionindex / side};
			auto const column{originx + sectionindex % side};
			if (false == scene::section_in_region(row, column))
			{
				continue;
			}
			if (auto *section{region->find_section(row, column)}; section != nullptr)
			{
				Prefetch_Cell(*section, index % cellspersection, camera, cullRange, margin);
			}
		}
	}

	auto const now{std::chrono::steady_clock::now()};
	if (now - m_prefetchvehicletime >= std::chrono::seconds(1))
	{
		m_prefetchvehicletime = now;
		Prefetch_Vehicles(camera, cullRange);
	}
	// the data read for what wasn't drawn after all goes: when the camera went away from where it was read for (the instances which
	// wanted it are out of reach then), or after a while (the details of models seen only from close, a turn not taken)
	if (now - m_prefetchdroptime >= std::chrono::seconds(2))
	{
		m_prefetchdroptime = now;
		m_textures.drop_read_ahead(std::chrono::minutes(5), camera, 2.0 * cullRange);
	}
}

// reads ahead the textures of the material, its variants included
void opengl46_renderer::Prefetch_Material(material_handle const Material, glm::dvec3 const &Camera)
{
	if (Material <= 0)
	{
		return;
	}
	auto const &material{m_materials.material(Material)};
	for (auto const texture : material.textures)
	{
		m_textures.prefetch(texture, Camera);
	}
	for (auto const &variant : material.texture_variants)
	{
		for (auto const texture : variant)
		{
			m_textures.prefetch(texture, Camera);
		}
	}
}

// reads ahead the textures of the model
void opengl46_renderer::Prefetch_Model(TModel3d *Model, glm::dvec3 const &Camera)
{
	if (Model == nullptr)
	{
		return;
	}
	for (auto const texture : modelTextures.Of(Model, m_materials))
	{
		m_textures.prefetch(texture, Camera);
	}
}

// reads ahead the textures of what the cell of the section holds, and of the shapes of the section along with its first cell
void opengl46_renderer::Prefetch_Cell(scene::basic_section &Section, std::size_t const Cellindex, glm::dvec3 const &Camera, double const Range, double const Margin)
{
	if ((Cellindex == 0) && (glm::length(Section.m_area.center - Camera) - Section.m_area.radius <= Range))
	{
		for (auto const &shape : Section.m_shapes)
		{
			Prefetch_Material(shape.data().material, Camera);
		}
	}
	auto const &cell{Section.m_cells[Cellindex]};
	if ((false == cell.m_active) || (glm::length(cell.m_area.center - Camera) - cell.m_area.radius > Range))
	{
		return;
	}
	for (auto const &shape : cell.m_shapesopaque)
	{
		Prefetch_Material(shape.data().material, Camera);
	}
	for (auto const &shape : cell.m_shapestranslucent)
	{
		Prefetch_Material(shape.data().material, Camera);
	}
	for (auto const *track : cell.m_paths)
	{
		Prefetch_Material(track->m_material1, Camera);
		Prefetch_Material(track->m_material2, Camera);
		Prefetch_Material(track->m_sleeper_skin, Camera);
		if (track->SwitchExtension != nullptr)
		{
			Prefetch_Material(track->SwitchExtension->m_material3, Camera);
		}
	}
	Prefetch_Instances(cell.m_instancesopaque, Camera, Margin);
	Prefetch_Instances(cell.m_instancetranslucent, Camera, Margin);
}

// the instances which will be seen from within the margin. the ones asked for once aren't gone through again until they're out of
// reach, it's when their data could have been dropped
void opengl46_renderer::Prefetch_Instances(scene::basic_cell::instance_sequence const &Instances, glm::dvec3 const &Camera, double const Margin)
{
	for (auto *instance : Instances)
	{
		auto const distance{glm::length(instance->location() - Camera)};
		if (auto const reach{std::sqrt(instance->m_rangesquaredmax * Global.fDistanceFactor) + Margin}; (distance > reach) || (false == instance->visible()))
		{
			if (distance > reach + Margin)
			{
				instance->m_texturesprefetched = false;
			}
			continue;
		}
		if (true == instance->m_texturesprefetched)
		{
			continue;
		}
		instance->m_texturesprefetched = true;
		Prefetch_Model(instance->Model(), Camera);
		for (auto const skin : instance->Material()->replacable_skins)
		{
			Prefetch_Material(skin, Camera);
		}
	}
}

// reads ahead the textures of the vehicles within the range
void opengl46_renderer::Prefetch_Vehicles(glm::dvec3 const &Camera, double const Range)
{
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if ((vehicle == nullptr) || (glm::length(vehicle->vPosition - Camera) - vehicle->radius() > Range))
		{
			continue;
		}
		Prefetch_Model(vehicle->mdModel, Camera);
		Prefetch_Model(vehicle->mdLowPolyInt, Camera);
		Prefetch_Model(vehicle->mdLoad, Camera);
		for (auto *attachment : vehicle->mdAttachments)
		{
			Prefetch_Model(attachment, Camera);
		}
		for (auto const skin : vehicle->m_materialdata.replacable_skins)
		{
			Prefetch_Material(skin, Camera);
		}
	}
}
