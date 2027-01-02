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
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "model/Texture.h"
#include "rendering/geometrybank.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"
#include "world/TrackSleepers.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>
#include <utility>

#include <glm/gtc/type_ptr.hpp>

namespace
{

// the textures of a set of a material added to the list, the empty places of the set left out
void addTextures(opengl_material::texture_set const &Set, std::vector<texture_handle> &Textures)
{
	std::ranges::copy_if(Set, std::back_inserter(Textures), [](texture_handle const Texture) { return Texture > 0; });
}

// tells how much of the textures of a material is needed (texture_bank::mark_levels())
void markLevels(texture_bank &Textures, opengl_material const &Material, std::optional<gfx::TextureSpan> const &Span)
{
	for (auto const texture : Material.textures)
	{
		Textures.mark_levels(texture, Span);
	}
	for (auto const &variant : Material.texture_variants)
	{
		for (auto const texture : variant)
		{
			Textures.mark_levels(texture, Span);
		}
	}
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

// one over the distance something is seen from (m), which isn't less than half a metre
float closenessOf(double const Distance)
{
	return static_cast<float>(1.0 / std::max(Distance, 0.5));
}

// how much a transform stretches what it's put to, along the axis it does the most
float stretchOf(glm::mat4 const &Transform)
{
	return std::max({glm::length(glm::vec3{Transform[0]}), glm::length(glm::vec3{Transform[1]}), glm::length(glm::vec3{Transform[2]})});
}

// a submodel of a model with the transform of the one above it, which an event or a clip may move
struct PlacedSubmodel
{
	TSubModel *submodel{nullptr};
	glm::mat4 above{1.f};
	bool moves{false};
};

} // namespace

void gfx::MarkWhole(texture_bank &Textures, opengl_material const &Material)
{
	markLevels(Textures, Material, std::nullopt);
}

bool gfx::textures_due(TAnimModel &Instance, std::chrono::seconds const Interval)
{
	auto const now{static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now().time_since_epoch()).count())};
	if (auto const last{Instance.textures_prefetched()}; (last != 0) && (now - last < static_cast<std::uint32_t>(Interval.count())))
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

std::vector<gfx::ModelTextures::MaterialSpan> const *gfx::ModelTextures::spansOf(TModel3d *Model, geometrybank_manager const &Geometry)
{
	if (auto const lookup{spans.find(Model)}; lookup != spans.end())
	{
		return &lookup->second;
	}
	// a few milliseconds of each while, as the larger models which aren't streamed take one each
	if (auto const now{std::chrono::steady_clock::now()}; now - worked > std::chrono::milliseconds{20})
	{
		worked = now;
	}
	else if (now - worked > std::chrono::milliseconds{3})
	{
		return nullptr;
	}
	auto result{gatherSpans(*Model, Geometry)};
	return (result.has_value() ? &spans.try_emplace(Model, std::move(*result)).first->second : nullptr);
}

void gfx::ModelTextures::MaterialSpan::Add(MeshSpan const &Mesh, glm::mat4 const &Transform, bool const Moves)
{
	span.Widen(Mesh.texture, stretchOf(Transform));
	moves = moves || Moves;
	for (auto corner{0}; corner < 8; ++corner)
	{
		auto const place{glm::vec3{Transform * glm::vec4{(corner & 1) != 0 ? Mesh.high.x : Mesh.low.x, (corner & 2) != 0 ? Mesh.high.y : Mesh.low.y, (corner & 4) != 0 ? Mesh.high.z : Mesh.low.z, 1.f}}};
		low = glm::min(low, place);
		high = glm::max(high, place);
	}
}

std::optional<std::vector<gfx::ModelTextures::MaterialSpan>> gfx::ModelTextures::gatherSpans(TModel3d &Model, geometrybank_manager const &Geometry)
{
	std::vector<MaterialSpan> result;
	std::vector submodels{PlacedSubmodel{.submodel = Model.GetSMRoot(), .moves = (false == Model.clips().empty()) || (false == Model.channels().empty())}};
	while (false == submodels.empty())
	{
		auto const [submodel, above, moved]{submodels.back()};
		submodels.pop_back();
		if (submodel == nullptr)
		{
			continue;
		}
		auto transform{above};
		if (((submodel->iFlags & 0xC000) != 0) && (submodel->GetMatrix() != nullptr))
		{
			transform *= glm::make_mat4(submodel->GetMatrix()->readArray());
		}
		auto const moves{moved || submodel->Animated()};
		submodels.emplace_back(submodel->NextGet(), above, moved);
		submodels.emplace_back(submodel->ChildGet(), transform, moves);
		auto const &handle{submodel->m_geometry.handle};
		if ((submodel->GetMaterial() == null_handle) || (handle.chunk == 0))
		{
			continue;
		}
		auto const span{Geometry.span(handle)};
		if (false == span.has_value())
		{
			return std::nullopt;
		}
		auto entry{std::ranges::find(result, submodel->GetMaterial(), &MaterialSpan::material)};
		if (entry == result.end())
		{
			entry = result.insert(result.end(), MaterialSpan{.material = submodel->GetMaterial()});
		}
		entry->Add(*span, transform, moves);
	}
	return result;
}

bool gfx::ModelTextures::MarkLevels(texture_bank &Textures, TAnimModel &Instance, material_manager const &Materials, geometrybank_manager const &Geometry, glm::dvec3 const &Camera, double const Approach)
{
	auto const &scale{Instance.Scale()};
	auto const offset{Camera - Instance.location()};
	auto const radius{static_cast<double>(Instance.radius())};
	ModelView view{.distance = static_cast<float>(glm::length(offset) - radius), .approach = static_cast<float>(Approach), .scale = std::max({std::abs(scale.x), std::abs(scale.y), std::abs(scale.z)})};
	if ((view.distance < 2.0 * radius) && (std::min({std::abs(scale.x), std::abs(scale.y), std::abs(scale.z)}) > 0.f))
	{
		// near enough for the sphere around a long model to be much nearer than the model is
		view.boxes = true;
		view.placement = glm::mat3{Instance.rotation_scale()};
		view.camera = glm::inverse(view.placement) * glm::vec3{offset};
	}
	return markModel(Textures, Instance.Model(), *Instance.Material(), Materials, Geometry, view);
}

bool gfx::ModelTextures::markModel(texture_bank &Textures, TModel3d *Model, material_data const &Skins, material_manager const &Materials, geometrybank_manager const &Geometry, ModelView const &View)
{
	if (Model == nullptr)
	{
		return true;
	}
	auto const *materials{spansOf(Model, Geometry)};
	if (materials == nullptr)
	{
		return false;
	}
	auto const &skins{Skins.replacable_skins};
	for (auto const &[material, span, low, high, moves] : *materials)
	{
		auto used{material};
		if (auto const skin{static_cast<std::size_t>(std::abs(material))}; material < 0)
		{
			used = (skin < std::size(skins) ? skins[skin] : null_handle);
		}
		if (used > 0)
		{
			// a metre of the box is left for what sways
			auto const distance{View.boxes && (false == moves) ? std::max(View.distance, DistanceToBox(View.camera, low, high, View.placement) - 1.f) : View.distance};
			markLevels(Textures, Materials.material(used), span.Scaled(View.scale * closenessOf(distance - View.approach)));
		}
	}
	return true;
}

void gfx::ModelTextures::MarkOthers(texture_bank &Textures, material_manager const &Materials)
{
	for (auto *model : TModelsManager::DrawnElsewhere())
	{
		for (auto const texture : Of(model, Materials))
		{
			Textures.mark_levels(texture, std::nullopt);
		}
	}
	for (auto const skin : track_sleepers::BeamSkins())
	{
		markLevels(Textures, Materials.material(skin), std::nullopt);
	}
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

void gfx::ModelTextures::MarkVehicles(texture_bank &Textures, material_manager const &Materials, geometrybank_manager const &Geometry, glm::dvec3 const &Camera, double const Range)
{
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if (vehicle == nullptr)
		{
			continue;
		}
		if (vehicle->mdKabina != nullptr)
		{
			for (auto const texture : Of(vehicle->mdKabina, Materials))
			{
				Textures.mark_levels(texture, std::nullopt);
			}
		}
		auto const distance{glm::length(vehicle->vPosition - Camera) - vehicle->radius()};
		if (distance > Range)
		{
			continue;
		}
		// it may come towards the camera as fast as the camera goes towards it, until it's asked about again and its textures are read
		ModelView const view{.distance = static_cast<float>(distance), .approach = static_cast<float>(3.0 * std::abs(vehicle->GetVelocity()) / 3.6 + 3.0 * 45.0)};
		auto const &skins{*vehicle->Material()};
		auto known{markModel(Textures, vehicle->mdModel, skins, Materials, Geometry, view)};
		known = markModel(Textures, vehicle->mdLowPolyInt, skins, Materials, Geometry, view) && known;
		known = markModel(Textures, vehicle->mdLoad, skins, Materials, Geometry, view) && known;
		for (auto *attachment : vehicle->mdAttachments)
		{
			known = markModel(Textures, attachment, skins, Materials, Geometry, view) && known;
		}
		if (known)
		{
			continue;
		}
		for (auto const skin : skins.replacable_skins)
		{
			if (skin > 0)
			{
				markLevels(Textures, Materials.material(skin), std::nullopt);
			}
		}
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
