#include "stdafx.h"
#include "rendering/common/wiperrubber.h"

#include "model/material.h"
#include "utilities/Logs.h"
#include "model/Model3d.h"
#include "rendering/common/glassinsects.h"
#include "rendering/common/uvtriangles.h"
#include "rendering/renderer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "simulation/simulation.h"
#include "utilities/utilities.h"

#include <cmath>
#include <format>

namespace gfx::wiper_rubber
{

Shape Of(TDynamicObject const &vehicle, int const wiper)
{
	if ((wiper < 0) || (wiper >= static_cast<int>(vehicle.wiperRubbers.size())) || (vehicle.wipers == nullptr) || (wiper >= static_cast<int>(vehicle.dWiperPos.size())))
		return {};
	auto const *rubber{vehicle.wiperRubbers[wiper]};
	auto const *arm{(vehicle.wipers[wiper].smElement != nullptr) ? vehicle.wipers[wiper].smElement[0] : nullptr};
	if ((rubber == nullptr) || (arm == nullptr))
		return {};
	auto const &vertices{SubmodelVertices(rubber)};
	auto const transform{glm::dmat4{SubmodelTransform(rubber)}};
	std::vector<glm::dvec3> points;
	points.reserve(vertices.size());
	for (auto const &vertex : vertices)
		points.emplace_back(transform * glm::dvec4{glm::dvec3{vertex.position}, 1.0});
	auto const degrees{vehicle.WiperAngle(wiper)};
	// a rubber of the blade <prefix>N_p3, which the model turns back by the turn of the arm: kept parallel, it hangs where the
	// blade does, and goes round the axis of the arm the blade hangs on (_p1, or _p2 with an axis of its own)
	auto const *blade{vehicle.wipers[wiper].smElement[2]};
	bool onblade{false};
	for (auto const *parent{rubber->Parent}; (parent != nullptr) && (blade != nullptr) && (false == onblade); parent = parent->Parent)
		onblade = (parent == blade);
	if (false == onblade)
		return Measure(points, glm::dmat4{SubmodelTransform(arm)}, degrees);
	auto const mount{glm::dvec3{glm::dmat4{SubmodelTransform(blade)} * glm::dvec4{0.0, 0.0, 0.0, 1.0}}};
	auto const *hanger{(blade->Parent != nullptr) ? blade->Parent : arm};
	return Measure(points, glm::dmat4{SubmodelTransform(hanger)}, degrees, &mount);
}

bool DriverEye(TDynamicObject const &vehicle, glm::dvec3 &eye)
{
	if (FreeFlyModeFlag || (simulation::Train == nullptr) || (simulation::Train->Dynamic() != &vehicle))
		return false;
	eye = simulation::Train->pMechOffset;
	return true;
}

namespace
{

// one triangle of a glass laid into the places of the texels of a mask (size x size, model space; w 1 inside a triangle, 0.5 a
// texel past its edge)
void layTriangle(std::array<glm::vec3, 3> const &position, std::array<glm::vec2, 3> uv, std::vector<glm::vec4> &places, std::vector<glm::vec3> &normals)
{
	constexpr auto size{Masks::size};
	glm::mat2 const uvedges{uv[1] - uv[0], uv[2] - uv[0]};
	if (std::abs(glm::determinant(uvedges)) < 1e-12f)
		return;
	auto const inverse{glm::inverse(uvedges)};
	// a triangle laid on a repeat of the texture is taken to the first one (the mask repeats with it)
	auto const shift{glm::floor((uv[0] + uv[1] + uv[2]) / 3.f)};
	for (auto &corner : uv)
		corner -= shift;
	auto const lower{glm::max(glm::ivec2{glm::floor(glm::min(glm::min(uv[0], uv[1]), uv[2]) * static_cast<float>(size))} - 1, glm::ivec2{0})};
	auto const upper{glm::min(glm::ivec2{glm::ceil(glm::max(glm::max(uv[0], uv[1]), uv[2]) * static_cast<float>(size))} + 1, glm::ivec2{size - 1})};
	auto const e1{position[1] - position[0]};
	auto const e2{position[2] - position[0]};
	auto const across{glm::cross(e1, e2)};
	if (glm::length(across) < 1e-12f)
		return;
	auto const normal{glm::normalize(across)};
	// the texels a little past the edges too (a texel out), so the filtering near them takes the glass along
	auto const margin{1.5f / static_cast<float>(size) / std::max(std::min(glm::length(uv[1] - uv[0]), glm::length(uv[2] - uv[0])), 1e-6f)};
	for (int y = lower.y; y <= upper.y; ++y)
	{
		for (int x = lower.x; x <= upper.x; ++x)
		{
			auto const point{(glm::vec2{static_cast<float>(x), static_cast<float>(y)} + 0.5f) / static_cast<float>(size)};
			auto const weights{inverse * (point - uv[0])};
			if ((weights.x < -margin) || (weights.y < -margin) || (weights.x + weights.y > 1.f + margin))
				continue;
			auto const index{static_cast<std::size_t>(y) * size + x};
			auto &place{places[index]};
			auto const inside{(weights.x >= 0.f) && (weights.y >= 0.f) && (weights.x + weights.y <= 1.f)};
			// a texel inside the triangle wins over one past the edge of another
			if ((place.w >= 1.f) && (false == inside))
				continue;
			place = glm::vec4{position[0] + e1 * weights.x + e2 * weights.y, inside ? 1.f : 0.5f};
			normals[index] = normal;
		}
	}
}

// the triangles of the glass of material in the model under root (on the main thread: the geometry is the renderer's)
std::vector<Masks::Triangle> glassTriangles(TSubModel *root, std::size_t const material)
{
	std::vector<Masks::Triangle> triangles;
	VisitSubmodels(root, [material, &triangles](TSubModel const *submodel) {
		ForEachUvTriangle(submodel, static_cast<material_handle>(material), [&triangles](std::array<glm::vec3, 3> const &positions, std::array<glm::vec2, 3> const &uvs) {
			triangles.push_back(Masks::Triangle{positions, uvs});
		});
	});
	return triangles;
}

// the texels of a mask the triangles of a glass cover, and the places they show: only the texels on the glass, not the whole map
std::vector<Masks::Place> layPlaces(std::vector<Masks::Triangle> const &triangles)
{
	std::vector laid(static_cast<std::size_t>(Masks::size) * Masks::size, glm::vec4{0.f});
	std::vector normals(laid.size(), glm::vec3{0.f});
	for (auto const &triangle : triangles)
		layTriangle(triangle.positions, triangle.uvs, laid, normals);
	std::vector<Masks::Place> places;
	for (std::size_t texel = 0; texel < laid.size(); ++texel)
	{
		if (laid[texel].w > 0.f)
			places.push_back(Masks::Place{static_cast<std::uint32_t>(texel), glm::vec3{laid[texel]}, normals[texel], laid[texel].w >= 1.f});
	}
	places.shrink_to_fit();
	return places;
}

// the encoding of the textures of the masks (sRGB): the mask read by the shaders is linear
std::uint8_t encoded(double const value)
{
	if (value <= 0.0)
		return 0;
	auto const clamped{std::clamp(value, 0.0, 1.0)};
	auto const srgb{(clamped <= 0.0031308) ? clamped * 12.92 : 1.055 * std::pow(clamped, 1.0 / 2.4) - 0.055};
	return static_cast<std::uint8_t>(std::clamp(std::lround(srgb * 255.0), 1L, 255L));
}

// the masks of the rubbers for the texels of a glass, seen from eye (or across the planes of the sweeps when not seen)
std::vector<std::uint8_t> maskPixels(std::vector<Masks::Place> const &places, std::array<Shape, 4> const &rubbers, glm::dvec3 const &eye, bool const seen)
{
	std::vector<std::uint8_t> pixels(static_cast<std::size_t>(Masks::size) * Masks::size * 4, 0);
	// each rubber wipes the glass it falls on, not the side glasses nor the glasses of the other end
	std::array<Claim, 4> claimed{};
	for (std::size_t channel = 0; channel < rubbers.size(); ++channel)
		claimed[channel] = ClaimOf(rubbers[channel], places);
	for (auto const &place : places)
	{
		glm::dvec3 const point{place.point};
		glm::dvec3 const normal{place.normal};
		for (std::size_t channel = 0; channel < rubbers.size(); ++channel)
		{
			auto const &rubber{rubbers[channel]};
			if ((false == rubber.valid) || (false == Claims(claimed[channel], rubber, point, normal)))
				continue;
			auto const towards{seen ? point - eye : rubber.axis};
			if (glm::length(towards) < 1e-6)
				continue;
			pixels[static_cast<std::size_t>(place.texel) * 4 + channel] = encoded(Mask(rubber, point, glm::normalize(towards), seen));
		}
	}
	return pixels;
}

// what the thread of a mask gets of a glass: its places, or, before they are laid, its triangles
struct JobGlass
{
	std::vector<Masks::Place> const *places{nullptr};
	std::vector<Masks::Triangle> triangles;
};

// the work of the thread: the places of the glasses which have none laid, and the masks of all of them
Masks::Work workMasks(std::vector<JobGlass> const &glasses, std::array<Shape, 4> const &rubbers, glm::dvec3 const &eye, bool const seen)
{
	Masks::Work result;
	result.places.resize(glasses.size());
	for (std::size_t index = 0; index < glasses.size(); ++index)
	{
		auto const &glass{glasses[index]};
		if (false == glass.places->empty())
		{
			result.pixels.push_back(maskPixels(*glass.places, rubbers, eye, seen));
			continue;
		}
		result.places[index] = layPlaces(glass.triangles);
		result.pixels.push_back(maskPixels(result.places[index], rubbers, eye, seen));
	}
	return result;
}

// the channels of the masks of the vehicle: those of the cab the blades are seen from (the occupied cab, or the activated one when
// nobody is in the vehicle; the front one with neither), as the renderers place the blades
std::array<int, 4> channelsOf(TDynamicObject const &vehicle)
{
	auto const cab{GlassInsects::Cab(vehicle.ActiveCab(), vehicle.OccupiedCab())};
	return vehicle.WiperMaskChannels(cab != 0 ? cab : 1);
}

// the root of the model of the cab of vehicle, null without one
TSubModel *cabRoot(TDynamicObject const &vehicle)
{
	return (vehicle.mdKabina != nullptr) ? vehicle.mdKabina->GetSMRoot() : nullptr;
}

} // namespace

std::vector<MaterialLook> LookAt(TSubModel *root, MaterialAccess const &access)
{
	std::vector<MaterialLook> looks;
	if (false == bool(access))
		return looks;
	VisitSubmodels(root, [&looks, &access](TSubModel const *submodel) {
		if ((submodel->m_material == null_handle) || (submodel->m_material <= 0) || (submodel->eType != GL_TRIANGLES))
			return;
		auto const material{static_cast<std::size_t>(submodel->m_material)};
		if (std::ranges::any_of(looks, [material](MaterialLook const &known) { return known.material == material; }))
			return;
		auto const *opengl{access(material)};
		looks.emplace_back(submodel, material, (opengl != nullptr) ? opengl->shader.get() : nullptr);
	});
	return looks;
}

bool LooksChanged(std::vector<MaterialLook> const &looks, MaterialAccess const &access)
{
	return bool(access) && std::ranges::any_of(looks, [&access](MaterialLook const &look) {
		auto const material{static_cast<std::size_t>(look.submodel->m_material)};
		if (material != look.material)
			return true;
		auto const *opengl{access(material)};
		return ((opengl != nullptr) ? opengl->shader.get() : nullptr) != look.shader;
	});
}

Masks::~Masks()
{
	Release();
}

bool Masks::show(CabMasks &cab) const
{
	if (false == cab.ready)
		return false;
	bool changed{false};
	for (auto &glass : cab.glasses)
	{
		if (auto *material{materialAccess(glass.material)}; (material != nullptr) && (material->textures[glass.unit] != static_cast<texture_handle>(glass.texture)))
		{
			glass.original = static_cast<std::size_t>(material->textures[glass.unit]);
			material->textures[glass.unit] = static_cast<texture_handle>(glass.texture);
			changed = true;
		}
	}
	cab.shown = true;
	return changed;
}

bool Masks::hide(CabMasks &cab) const
{
	bool changed{false};
	if (cab.shown)
	{
		for (auto const &glass : cab.glasses)
		{
			if (auto *material{materialAccess(glass.material)}; (material != nullptr) && (material->textures[glass.unit] == static_cast<texture_handle>(glass.texture)))
			{
				material->textures[glass.unit] = static_cast<texture_handle>(glass.original);
				changed = true;
			}
		}
	}
	cab.shown = false;
	return changed;
}

bool Masks::collect(CabMasks &cab)
{
	if ((false == cab.job.valid()) || (cab.job.wait_for(std::chrono::seconds(0)) != std::future_status::ready))
		return false;
	auto result{cab.job.get()};
	for (std::size_t index = 0; (index < cab.glasses.size()) && (index < result.pixels.size()); ++index)
	{
		auto &glass{cab.glasses[index]};
		if (false == result.places[index].empty())
		{
			glass.places = std::move(result.places[index]);
			glass.triangles = {};
		}
		GfxRenderer->Texture(static_cast<texture_handle>(glass.texture)).update_from_memory(size, size, result.pixels[index].data());
	}
	cab.ready = true;
	return true;
}

void Masks::forget(CabMasks &cab) const
{
	if (cab.job.valid())
		cab.job.wait();
	cab.job = {};
	if (materialAccess)
		hide(cab);
	cab.glasses.clear();
	cab.ready = false;
}

void Masks::Release()
{
	for (auto &held : cabs)
		forget(*held);
	cabs.clear();
	seenCab = nullptr;
}

void Masks::build(CabMasks &cab, TDynamicObject const &vehicle) const
{
	auto *root{cabRoot(vehicle)};
	if ((root == nullptr) || (false == bool(materialAccess)))
		return;
	std::vector<std::size_t> materials;
	for (auto const &look : cab.looks)
	{
		if (auto const *opengl{materialAccess(look.material)}; (opengl != nullptr) && (opengl->shader != nullptr) && opengl->shader->texture_conf.contains("wipermask"))
			materials.push_back(look.material);
	}
	for (auto const material : materials)
	{
		Glass item;
		item.material = material;
		auto const *opengl{materialAccess(material)};
		item.unit = static_cast<std::size_t>(opengl->shader->texture_conf.at("wipermask").id);
		item.original = static_cast<std::size_t>(opengl->textures[item.unit]);
		// the places of the texels are laid on the thread of the first mask
		item.triangles = glassTriangles(root, material);
		// the textures are named by the slot of the kept cab, not by the vehicle: a cab taken in place of another one fills the
		// same textures again, so there are never more of them than the kept cabs need
		item.texture = static_cast<std::size_t>(GfxRenderer->Fetch_Texture(std::format("internal_src:wiper_rubbers_{}_{}", cab.slot, cab.glasses.size()), true));
		if (item.texture == static_cast<std::size_t>(null_handle))
			continue;
		cab.glasses.push_back(std::move(item));
	}
	if (false == cab.glasses.empty())
		WriteLog(std::format("wiper masks: the masks of {} glasses of the cab from the rubbers of the blades", cab.glasses.size()));
}

void Masks::start(CabMasks &cab, TDynamicObject const &vehicle) const
{
	glm::dvec3 eye{0.0};
	auto const seen{DriverEye(vehicle, eye)};
	cab.eye = eye;
	cab.eyeseen = seen;
	cab.pending = false;
	cab.started = std::chrono::steady_clock::now();
	// for the thread: the places of the glasses stay as they are while the job runs (collect() fills the empty ones after it),
	// the triangles of the glasses still without places and the rubbers go with it
	std::vector<JobGlass> glasses;
	for (auto &glass : cab.glasses)
	{
		auto &input{glasses.emplace_back()};
		input.places = &glass.places;
		if (glass.places.empty())
			input.triangles = glass.triangles;
	}
	cab.job = std::async(std::launch::async, [glasses = std::move(glasses), rubbers = cab.rubbers, eye, seen]() { return workMasks(glasses, rubbers, eye, seen); });
}

bool Masks::prepare(CabMasks &cab, TDynamicObject const &vehicle, std::array<int, 4> const &channels) const
{
	cab.channels = channels;
	cab.rubbers = {};
	bool any{false};
	bool all{true};
	for (std::size_t channel = 0; channel < channels.size(); ++channel)
	{
		if (channels[channel] < 0)
			continue;
		cab.rubbers[channel] = Of(vehicle, channels[channel]);
		any = any || cab.rubbers[channel].valid;
		all = all && cab.rubbers[channel].valid;
	}
	if ((false == any) || (false == all))
	{
		// a channel which follows a wiper without a rubber: the glasses read the textures of their masks
		auto const hidden{cab.shown && hide(cab)};
		forget(cab);
		return hidden;
	}
	if (false == cab.glasses.empty())
	{
		// the same glasses, the masks of other rubbers
		cab.pending = true;
		return false;
	}
	build(cab, vehicle);
	if (false == cab.glasses.empty())
		start(cab, vehicle);
	return false;
}

bool Masks::rebuild(CabMasks &cab, TDynamicObject const &vehicle) const
{
	auto const shown{cab.shown};
	forget(cab);
	cab.looks = LookAt(cabRoot(vehicle), materialAccess);
	return prepare(cab, vehicle, channelsOf(vehicle)) || shown;
}

Masks::CabMasks &Masks::add(TDynamicObject const &vehicle, void const *model)
{
	while (cabs.size() >= keptCabs)
	{
		forget(*cabs.front());
		cabs.erase(cabs.begin());
	}
	// the slot no other kept cab has
	std::size_t slot{0};
	while (std::ranges::any_of(cabs, [slot](auto const &other) { return other->slot == slot; }))
		++slot;
	auto &added{*cabs.emplace_back(std::make_unique<CabMasks>())};
	added.vehicle = &vehicle;
	added.model = model;
	added.slot = slot;
	added.looks = LookAt(cabRoot(vehicle), materialAccess);
	prepare(added, vehicle, channelsOf(vehicle));
	return added;
}

bool Masks::Update(TDynamicObject const *vehicle)
{
	if (false == bool(materialAccess))
		return false;
	auto const *model{(vehicle != nullptr) ? static_cast<void const *>(vehicle->mdKabina) : nullptr};
	bool changed{false};
	// the masks worked out meanwhile go into their textures, of the cabs not seen too
	for (auto &held : cabs)
	{
		if (collect(*held) && (held.get() == seenCab))
			changed = true;
	}
	if ((vehicle == nullptr) || (model == nullptr))
	{
		// the cab not seen (the outside view): its masks stay worked out, the materials have their textures back
		if (seenCab != nullptr)
			changed = hide(*seenCab) || changed;
		seenCab = nullptr;
		return changed;
	}
	if ((seenCab == nullptr) || (seenCab->vehicle != vehicle) || (seenCab->model != model))
	{
		if (seenCab != nullptr)
			changed = hide(*seenCab) || changed;
		seenCab = nullptr;
		// the masks of another vehicle forgotten
		std::erase_if(cabs, [this, vehicle](std::unique_ptr<CabMasks> const &held) {
			if (held->vehicle == vehicle)
				return false;
			forget(*held);
			return true;
		});
		auto const found{std::ranges::find_if(cabs, [vehicle, model](auto const &held) { return (held->vehicle == vehicle) && (held->model == model); })};
		if (found == cabs.end())
		{
			seenCab = &add(*vehicle, model);
			return changed;
		}
		// a kept cab, the last seen at the end
		std::rotate(found, found + 1, cabs.end());
		seenCab = cabs.back().get();
	}
	auto &seen{*seenCab};
	// the weather changed the materials of the cab or their shaders (a glass with a mask of the wipers only in the rain, one in
	// another unit): the glasses found again, of a cab with the rubbers of its blades
	if (std::ranges::any_of(seen.rubbers, [](Shape const &rubber) { return rubber.valid; }) && LooksChanged(seen.looks, materialAccess))
		changed = rebuild(seen, *vehicle) || changed;
	// the channels follow other wipers (another cab taken, or one activated): the rubbers of those, or the textures of the masks
	if (auto const channels{channelsOf(*vehicle)}; channels != seen.channels)
		changed = prepare(seen, *vehicle, channels) || changed;
	if (seen.glasses.empty())
		return changed;
	// the mask worked out given to the glasses, following the materials the cab has now
	changed = show(seen) || changed;
	// the driver moved in the cab by a centimetre or more: worked out again
	glm::dvec3 eye{0.0};
	auto const eyeseen{DriverEye(*vehicle, eye)};
	if ((eyeseen != seen.eyeseen) || (eyeseen && (glm::distance(eye, seen.eye) >= 0.01)))
		seen.pending = true;
	// at most four times a second while the driver moves: each mask worked out is uploaded and the water bakes it again
	if (seen.pending && (false == seen.job.valid()) && (std::chrono::steady_clock::now() - seen.started >= std::chrono::duration<double>(restartAfter)))
		start(seen, *vehicle);
	return changed;
}

} // namespace gfx::wiper_rubber
