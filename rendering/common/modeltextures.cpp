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

#include "model/material.h"
#include "model/Model3d.h"
#include "model/Texture.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"

#include <algorithm>
#include <iterator>

namespace
{

// the textures of a set of a material added to the list, the empty places of the set left out
void addTextures(opengl_material::texture_set const &Set, std::vector<texture_handle> &Textures)
{
	std::ranges::copy_if(Set, std::back_inserter(Textures), [](texture_handle const Texture) { return Texture > 0; });
}

// a replaceable skin of a vehicle, with its variants
void markSkin(texture_bank &Textures, opengl_material const &Skin, bool const Needed)
{
	for (auto const texture : Skin.textures)
	{
		Textures.mark_as_needed(texture, Needed);
	}
	for (auto const &variant : Skin.texture_variants)
	{
		for (auto const texture : variant)
		{
			Textures.mark_as_needed(texture, Needed);
		}
	}
}

} // namespace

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

void gfx::ModelTextures::markModel(texture_bank &Textures, TModel3d *Model, material_manager const &Materials, bool const Needed)
{
	if (Model == nullptr)
	{
		return;
	}
	for (auto const texture : Of(Model, Materials))
	{
		Textures.mark_as_needed(texture, Needed);
	}
}

void gfx::ModelTextures::ReleaseFar(texture_bank &Textures, material_manager const &Materials, glm::dvec3 const &Camera, float const Range)
{
	auto const releaserange{static_cast<double>(Global.gfx_texture_releasedistance) * Range};
	Textures.begin_release_scan();
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if (vehicle == nullptr)
		{
			continue;
		}
		bool const isnear{glm::length(vehicle->vPosition - Camera) - vehicle->radius() <= releaserange};
		markModel(Textures, vehicle->mdModel, Materials, isnear);
		markModel(Textures, vehicle->mdLowPolyInt, Materials, isnear);
		markModel(Textures, vehicle->mdLoad, Materials, isnear);
		for (auto *attachment : vehicle->mdAttachments)
		{
			markModel(Textures, attachment, Materials, isnear);
		}
		for (auto const skin : vehicle->Material()->replacable_skins)
		{
			if (skin > 0)
			{
				markSkin(Textures, Materials.material(skin), isnear);
			}
		}
	}
	Textures.release_unneeded();
}
