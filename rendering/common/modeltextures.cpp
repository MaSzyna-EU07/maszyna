/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/modeltextures.h"

#include "model/AnimModel.h"
#include "model/material.h"
#include "model/Model3d.h"
#include "model/Texture.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>

namespace
{

// the textures of a set of a material added to the list, the empty places of the set left out
void addTextures(opengl_material::texture_set const &Set, std::vector<texture_handle> &Textures)
{
	std::ranges::copy_if(Set, std::back_inserter(Textures), [](texture_handle const Texture) { return Texture > 0; });
}

// a replaceable skin of a vehicle, with its variants
void keepSkin(texture_bank &Textures, opengl_material const &Skin, glm::dvec3 const &Camera)
{
	for (auto const texture : Skin.textures)
	{
		Textures.mark_as_needed(texture, Camera);
	}
	for (auto const &variant : Skin.texture_variants)
	{
		for (auto const texture : variant)
		{
			Textures.mark_as_needed(texture, Camera);
		}
	}
}

} // namespace

bool gfx::textures_due(TAnimModel &Instance)
{
	auto const now{static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now().time_since_epoch()).count())};
	if (auto const last{Instance.textures_prefetched()}; (last != 0) && (now - last < static_cast<std::uint32_t>(texture_bank::needed_interval.count())))
	{
		return false;
	}
	Instance.textures_prefetched(now);
	return true;
}

std::vector<texture_handle> const &gfx::ModelTextures::Of(TModel3d *Model, material_manager const &Materials)
{
	if (auto const lookup{found.find(Model)}; lookup != found.end())
	{
		return lookup->second;
	}
	auto &textures{found[Model]};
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
		auto const &material{Materials.material(submodel->GetMaterial())};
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

void gfx::ModelTextures::keepModel(texture_bank &Textures, TModel3d *Model, material_manager const &Materials, glm::dvec3 const &Camera)
{
	if (Model == nullptr)
	{
		return;
	}
	for (auto const texture : Of(Model, Materials))
	{
		Textures.mark_as_needed(texture, Camera);
	}
}

void gfx::ModelTextures::KeepVehicles(texture_bank &Textures, material_manager const &Materials, glm::dvec3 const &Camera, double const Range)
{
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if (vehicle == nullptr)
		{
			continue;
		}
		// the cab the player comes back to from the view outside, however far that went
		keepModel(Textures, vehicle->mdKabina, Materials, Camera);
		if ((vehicle->mdKabina == nullptr) && (glm::length(vehicle->vPosition - Camera) - vehicle->radius() > Range))
		{
			continue;
		}
		keepModel(Textures, vehicle->mdModel, Materials, Camera);
		keepModel(Textures, vehicle->mdLowPolyInt, Materials, Camera);
		keepModel(Textures, vehicle->mdLoad, Materials, Camera);
		for (auto *attachment : vehicle->mdAttachments)
		{
			keepModel(Textures, attachment, Materials, Camera);
		}
		for (auto const skin : vehicle->Material()->replacable_skins)
		{
			if (skin > 0)
			{
				keepSkin(Textures, Materials.material(skin), Camera);
			}
		}
	}
}
