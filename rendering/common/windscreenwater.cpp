/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/windscreenwater.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <format>

#include "model/Model3d.h"
#include "model/material.h"
#include "rendering/common/glassinsects.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/worldgeometry.h"

namespace gfx
{

namespace
{

// the param of mat_rain_windscreen the slot of a glass goes to (water_slot: param[2].z) and the one of the size of its drops
// (rain_scale: param[2].y)
std::size_t constexpr SLOT_PARAM{2};
// how fast the rain and the snow fall, m/s (as the particles of the rain and the snow, gfx::gpu_particles)
float constexpr RAIN_FALL{7.f};
float constexpr SNOW_FALL{1.1f};
// the share of the wind the rain drifts with (as the particles of the rain and the snow)
double constexpr WIND_SHARE{0.5};
// the smallest raindrop landing as a drop of its own, mm: the smaller ones are the mist of the wet glass
float constexpr LEAST_DROP{0.5f};
// the water a flake of snow brings, mm3 on average (water_spawn.comp: 0.3 .. 2.5)
float constexpr FLAKE_WATER{1.4f};
// how much warmer than the air a glass of the cab is, degrees: the cab is heated (the blowing on the glass isn't simulated),
// less so at speed, when the air cools the glass from the outside (water_snow.comp)
float constexpr GLASS_WARMTH{3.f};
// the most landings tried on a glass in a step
std::uint32_t constexpr MOST_TRIES{1024};
// the longest step, seconds: a longer frame slows the water down rather than let it jump
double constexpr LONGEST_STEP{0.05};

// whether the material is a glass of the water: one of mat_rain_windscreen, with a mask of the wipers
bool is_water_glass(opengl_material const *Material)
{
	return (Material != nullptr) && (Material->shader != nullptr) && Material->shader->texture_conf.contains("wipermask") && Material->shader->param_conf.contains("water_slot");
}

// whether the material is a glass of the snow: one of mat_snow_windscreen, with a mask of the wipers (its param snow_slot is in
// the place of water_slot)
bool is_snow_glass(opengl_material const *Material)
{
	return (Material != nullptr) && (Material->shader != nullptr) && Material->shader->texture_conf.contains("wipermask") && Material->shader->param_conf.contains("snow_slot");
}

// whether the material is a glass, of the water or of the snow
bool is_glass(opengl_material const *Material)
{
	return is_water_glass(Material) || is_snow_glass(Material);
}

// what a material of the cab with a mask of the wipers is now: 0 no glass, 1 a glass of the water, 2 a glass of the snow (its
// shader goes with the weather)
int glass_kind(opengl_material const *Material)
{
	if (is_snow_glass(Material))
		return 2;
	return is_water_glass(Material) ? 1 : 0;
}

// calls Visit for every submodel of the branch, its children and its siblings
template <typename Visit> void visit_submodels(TSubModel *Submodel, Visit &&Visitor)
{
	while (Submodel != nullptr)
	{
		Visitor(Submodel);
		visit_submodels(Submodel->ChildGet(), Visitor);
		Submodel = Submodel->NextGet();
	}
}

// the vertices of a submodel, wherever they are kept
gfx::vertex_array const &submodel_vertices(TSubModel const *Submodel)
{
	return (Submodel->m_geometry.handle != null_handle ? GfxRenderer->Vertices(Submodel->m_geometry.handle) : Submodel->Vertices);
}

// the transformation of a submodel to the space of the model
glm::mat4 submodel_transform(TSubModel const *Submodel)
{
	float4x4 matrix;
	Submodel->ParentMatrix(&matrix);
	return glm::make_mat4(matrix.readArray());
}

} // namespace

bool windscreen_water::available()
{
	if (m_state == 0)
	{
		m_state = (gpu_init() ? 1 : -1);
		if (m_state < 0)
		{
			WriteLog("windscreen water: the simulation can't be used, the windscreens make their water up");
		}
	}
	return m_state > 0;
}

void windscreen_water::release()
{
	assign(false);
	m_glasses = {};
	m_glasscount = 0;
	m_layerslot = -1;
	m_logged.fill(-1);
	m_layerlogged = -1;
	m_kinds.clear();
	m_cabmaterials.clear();
	m_vehicle = nullptr;
	m_cab = nullptr;
}

void windscreen_water::reset()
{
	release();
	m_state = 0;
}

void windscreen_water::assign(bool const Assigned)
{
	if (false == bool(m_host.material))
	{
		return;
	}
	for (std::size_t slot = 0; slot < m_glasscount; ++slot)
	{
		auto &glass{m_glasses[slot]};
		// the material of the glass as the cab has it now: the renderer may give the glass a fresh copy of its material (after the
		// weather changed), which takes the slot then
		if (Assigned && (glass.submodel != nullptr) && (glass.submodel->m_material != glass.material) && is_glass(m_host.material(glass.submodel->m_material)))
		{
			glass.material = glass.submodel->m_material;
		}
		if (auto *material{m_host.material(glass.material)}; is_glass(material))
		{
			material->params[SLOT_PARAM].z = (Assigned && glass.baked ? static_cast<float>(slot + 1) : 0.f);
		}
	}
}

void windscreen_water::rasterize(TSubModel const *Submodel, material_handle const Material, glm::vec3 const &Inside, std::vector<glm::vec4> &Axes) const
{
	if ((Submodel->m_material != Material) || (Submodel->eType != GL_TRIANGLES))
	{
		return;
	}
	auto const &vertices{submodel_vertices(Submodel)};
	if (vertices.size() < 3)
	{
		return;
	}
	auto const transform{submodel_transform(Submodel)};
	gfx::index_array const *indices{nullptr};
	if ((Submodel->m_geometry.handle != null_handle) && (Submodel->m_geometry.index_count > 0))
	{
		indices = &GfxRenderer->Indices(Submodel->m_geometry.handle);
	}
	else if (false == Submodel->Indices.empty())
	{
		indices = &Submodel->Indices;
	}
	auto const count{indices != nullptr ? indices->size() : vertices.size()};
	auto const size{static_cast<int>(gl::WATER_MAP)};
	for (std::size_t first = 0; first + 2 < count; first += 3)
	{
		std::array<glm::vec3, 3> position;
		std::array<glm::vec2, 3> uv;
		bool valid{true};
		for (std::size_t corner = 0; corner < 3; ++corner)
		{
			auto const index{indices != nullptr ? static_cast<std::size_t>((*indices)[first + corner]) : first + corner};
			if (index >= vertices.size())
			{
				valid = false;
				break;
			}
			position[corner] = glm::vec3{transform * glm::vec4{vertices[index].position, 1.f}};
			uv[corner] = vertices[index].texture;
		}
		if (false == valid)
		{
			continue;
		}
		// the steps along the glass for the steps of u and v: the edges of the triangle in both spaces
		glm::mat2 const uvedges{uv[1] - uv[0], uv[2] - uv[0]};
		if (auto const det{glm::determinant(uvedges)}; std::abs(det) < 1e-12f)
		{
			continue;
		}
		auto const inverse{glm::inverse(uvedges)};
		auto const e1{position[1] - position[0]};
		auto const e2{position[2] - position[0]};
		// [tu tv] = [e1 e2] * inverse
		auto const tu{e1 * inverse[0][0] + e2 * inverse[0][1]};
		auto const tv{e1 * inverse[1][0] + e2 * inverse[1][1]};
		auto const centre{(position[0] + position[1] + position[2]) / 3.f};
		auto const out{glm::dot(glm::cross(tu, tv), centre - Inside) >= 0.f ? 1.f : -1.f};
		// a triangle laid on a repeat of the texture is taken to the first one (the mask of the wipers repeats with it)
		auto const shift{glm::floor((uv[0] + uv[1] + uv[2]) / 3.f)};
		for (auto &corner : uv)
		{
			corner -= shift;
		}
		auto const lower{glm::max(glm::ivec2{glm::floor(glm::min(glm::min(uv[0], uv[1]), uv[2]) * static_cast<float>(size))}, glm::ivec2{0})};
		auto const upper{glm::min(glm::ivec2{glm::ceil(glm::max(glm::max(uv[0], uv[1]), uv[2]) * static_cast<float>(size))}, glm::ivec2{size - 1})};
		for (int y = lower.y; y <= upper.y; ++y)
		{
			for (int x = lower.x; x <= upper.x; ++x)
			{
				// the middle of the texel inside the triangle (barycentric)
				auto const point{(glm::vec2{static_cast<float>(x), static_cast<float>(y)} + 0.5f) / static_cast<float>(size)};
				if (auto const weights{inverse * (point - uv[0])}; (weights.x < -1e-4f) || (weights.y < -1e-4f) || (weights.x + weights.y > 1.f + 1e-4f))
				{
					continue;
				}
				auto const texel{static_cast<std::size_t>(y) * gl::WATER_MAP + static_cast<std::size_t>(x)};
				Axes[texel * 2] = glm::vec4{tu, 1.f};
				Axes[texel * 2 + 1] = glm::vec4{tv, out};
			}
		}
	}
}

void windscreen_water::build(TModel3d &Cab)
{
	auto *root{Cab.GetSMRoot()};
	if ((root == nullptr) || (false == bool(m_host.material)))
	{
		return;
	}
	// the materials of the glasses, in the order they come in the model; and a point inside the cab, the middle of the box
	// around the whole model (the glasses are around it)
	std::vector<material_handle> materials;
	glm::vec3 lower{std::numeric_limits<float>::max()};
	glm::vec3 upper{std::numeric_limits<float>::lowest()};
	visit_submodels(root, [this, &lower, &upper, &materials](TSubModel const *Submodel) {
		if (auto const &vertices{submodel_vertices(Submodel)}; false == vertices.empty())
		{
			auto const transform{submodel_transform(Submodel)};
			for (auto const &vertex : vertices)
			{
				auto const vertexPlace{glm::vec3{transform * glm::vec4{vertex.position, 1.f}}};
				lower = glm::min(lower, vertexPlace);
				upper = glm::max(upper, vertexPlace);
			}
		}
		auto const material{Submodel->m_material};
		if ((material != null_handle) && (material > 0) && (Submodel->eType == GL_TRIANGLES) && (std::find(m_cabmaterials.begin(), m_cabmaterials.end(), material) == m_cabmaterials.end()))
			m_cabmaterials.push_back(material);
		if ((material != null_handle) && (material > 0) && (Submodel->eType == GL_TRIANGLES) && std::ranges::none_of(m_kinds, [material](auto const &Kind) { return Kind.first == material; }))
		{
			// every material with a mask of the wipers, what it is kept: it's a glass of another kind when the weather changes
			if (auto const *opengl{m_host.material(material)}; (opengl != nullptr) && (opengl->shader != nullptr) && opengl->shader->texture_conf.contains("wipermask"))
				m_kinds.emplace_back(material, glass_kind(opengl));
		}
		if ((material != null_handle) && (material > 0) && (Submodel->eType == GL_TRIANGLES) && (std::find(materials.begin(), materials.end(), material) == materials.end()) && is_glass(m_host.material(material)))
		{
			materials.push_back(material);
		}
	});
	if (materials.empty())
	{
		return;
	}
	if (materials.size() > gl::WATER_SLOTS)
	{
		WriteLog(std::format("windscreen water: the cab has {} glasses, the water of the first {} is simulated", materials.size(), gl::WATER_SLOTS));
		materials.resize(gl::WATER_SLOTS);
	}
	auto const inside{(lower + upper) * 0.5f};
	auto const texels{static_cast<std::size_t>(gl::WATER_MAP) * gl::WATER_MAP};
	auto const size{static_cast<int>(gl::WATER_MAP)};
	for (auto const material : materials)
	{
		std::vector axes(texels * 2, glm::vec4{0.f});
		visit_submodels(root, [this, material, &inside, &axes](TSubModel *Submodel) { rasterize(Submodel, material, inside, axes); });
		auto &glass{m_glasses[m_glasscount]};
		glass = windscreen_water::glass{};
		glass.material = material;
		visit_submodels(root, [&glass, material](TSubModel *Submodel) {
			if ((glass.submodel == nullptr) && (Submodel->m_material == material) && (Submodel->eType == GL_TRIANGLES))
				glass.submodel = Submodel;
		});
		auto const *opengl{m_host.material(material)};
		glass.snow = is_snow_glass(opengl);
		glass.mask = opengl->textures[opengl->shader->texture_conf.at("wipermask").id];
		for (std::size_t texel = 0; texel < texels; ++texel)
		{
			if (axes[texel * 2].w > 0.f)
			{
				auto const density{glm::length(glm::cross(glm::vec3{axes[texel * 2]}, glm::vec3{axes[texel * 2 + 1]}))};
				glass.densest = std::max(glass.densest, density);
				glass.area += density / static_cast<float>(texels);
			}
		}
		if (glass.densest <= 0.f)
		{
			continue;
		}
		// the edges spread out by two texels, so the filtering of the map near them takes the glass along
		for (int pass = 0; pass < 2; ++pass)
		{
			auto const source{axes};
			for (int y = 0; y < size; ++y)
			{
				for (int x = 0; x < size; ++x)
				{
					auto const texel{static_cast<std::size_t>(y * size + x)};
					if (source[texel * 2].w > 0.f)
					{
						continue;
					}
					for (int k = 0; k < 8; ++k)
					{
						static constexpr std::array<int, 8> dx{1, -1, 0, 0, 1, 1, -1, -1};
						static constexpr std::array<int, 8> dy{0, 0, 1, -1, 1, -1, 1, -1};
						auto const nx{x + dx[static_cast<std::size_t>(k)]};
						auto const ny{y + dy[static_cast<std::size_t>(k)]};
						if ((nx < 0) || (ny < 0) || (nx >= size) || (ny >= size))
						{
							continue;
						}
						auto const neighbour{static_cast<std::size_t>(ny * size + nx)};
						if (source[neighbour * 2].w > 0.f)
						{
							axes[texel * 2] = glm::vec4{glm::vec3{source[neighbour * 2]}, 0.5f};
							axes[texel * 2 + 1] = source[neighbour * 2 + 1];
							break;
						}
					}
				}
			}
		}
		gpu_setup(m_glasscount, axes);
		WriteLog(std::format("windscreen water: glass {} of the cab, material {}, {:f} m2", m_glasscount + 1, opengl->GetName(), glass.area));
		++m_glasscount;
	}
}

bool windscreen_water::wants_rain_cells()
{
	// without the simulation the cab isn't looked at: the cells as before, whenever it rains
	if (m_state <= 0)
		return true;
	// a glass of the cab with drops, as it is in this weather: a material with an atlas of drops (raindropsatlas: the rain, or the
	// insects, which don't come with rain), but not one of the snow (snow_slot)
	return std::ranges::any_of(m_cabmaterials, [this](material_handle const Material) {
		auto const *opengl{m_host.material(Material)};
		return (opengl != nullptr) && (opengl->shader != nullptr) && opengl->shader->texture_conf.contains("raindropsatlas") &&
		       !opengl->shader->param_conf.contains("snow_slot");
	});
}

bool windscreen_water::wants_glass_requests()
{
	if ((m_state <= 0) || (false == bool(m_host.material)) || FreeFlyModeFlag || (false == Global.render_cab) || (simulation::Train == nullptr))
		return true;
	// the glasses of the rain, of the insects and of the snow all have the atlas of the drops
	return std::ranges::any_of(m_cabmaterials, [this](material_handle const Material) {
		auto const *opengl{m_host.material(Material)};
		return (opengl != nullptr) && (opengl->shader != nullptr) && opengl->shader->texture_conf.contains("raindropsatlas");
	});
}

void windscreen_water::update(double const Seconds)
{
	if (false == available())
	{
		return;
	}
	auto const *vehicle{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	auto *cab{vehicle != nullptr ? vehicle->mdKabina : nullptr};
	// a material of the glasses of another kind: the weather changed, the materials have the shaders of the other weather (the
	// snow comes with the shader of the snow and goes with it)
	if (auto const changed{std::ranges::any_of(m_kinds, [this](auto const &Kind) { return glass_kind(m_host.material(Kind.first)) != Kind.second; })}; (vehicle != m_vehicle) || (cab != m_cab) || changed)
	{
		// another cab: its glasses dry
		release();
		m_vehicle = vehicle;
		m_cab = cab;
		m_bladesbefore = glm::vec4{-1.f};
		if (cab != nullptr)
		{
			build(*cab);
		}
	}
	if ((vehicle == nullptr) || (m_glasscount == 0))
	{
		// no glasses without a cab, which comes with the vehicle
		return;
	}

	gl::water_ubs block{};
	// the blades of the wipers of the vehicle, as the glasses read them: the channels of the mask follow the wipers of the cab
	// the glasses are seen from, the one the crew is in, else the one it's driven from (TDynamicObject::WiperMaskChannels()), as
	// both renderers place the blades and as the mask baked here is read
	glm::vec4 blades{-1.f};
	auto const bladecab{GlassInsects::Cab(vehicle->ActiveCab(), vehicle->OccupiedCab())};
	auto const channels{vehicle->WiperMaskChannels(bladecab != 0 ? bladecab : 1)};
	for (int i = 0; i < 4; ++i)
	{
		if (channels[i] >= 0)
		{
			blades[i] = static_cast<float>(std::clamp(vehicle->dWiperPos[channels[i]], 0.0, 1.0));
		}
	}
	// the space of the model of the cab, drawn with the matrix of the vehicle
	auto const toworld{glm::dmat3{vehicle->mMatrix}};
	auto const tomodel{glm::inverse(toworld)};
	// the vertical and the wind are in the local axes of the body at the vehicle (the identity on the plane)
	auto const place{vehicle->GetPosition()};
	auto const up{glm::normalize(glm::vec3{tomodel * world_geometry::from_local(place, glm::dvec3{0.0, 1.0, 0.0})})};
	auto const air{glm::vec3{tomodel * (world_geometry::from_local(place, glm::dvec3{simulation::Environment.wind()} * WIND_SHARE) - vehicle->VectorFront() * vehicle->Speed())}};
	auto const heavy{std::clamp(Global.Overcast - 1.f, 0.f, 1.f)};
	auto const snow{Global.Weather == "snow:"};
	auto const fall{snow ? SNOW_FALL : RAIN_FALL};

	// the masks of the wipers baked into the maps once the textures are there
	for (std::size_t slot = 0; slot < m_glasscount; ++slot)
	{
		auto &glass{m_glasses[slot]};
		if (false == glass.baked)
		{
			block.counts = glm::uvec4{0u, 0u, static_cast<std::uint32_t>(slot), 0u};
			glass.baked = gpu_bake(slot, glass.mask, block);
		}
	}
	assign(true);

	auto const seconds{std::clamp(Seconds, 0.0, LONGEST_STEP)};
	if (seconds <= 0.0)
	{
		return;
	}
	m_time += seconds;
	++m_step;

	// the drops landing: as many raindrops a second come to a square metre of the ground as the rain gives water (from light rain at
	// 1 mm/h to a downpour at 30 mm/h) in the drops of the Marshall-Palmer distribution above the least landing as a drop of its own
	// (exponential, the mean diameter falling with the rain); a glass gets them in the share it faces the rain coming at it
	// against the cab (water_spawn.comp)
	float perground{0.f}; // the drops coming to a square metre of the ground in a second
	auto const rate{1.f + 29.f * std::pow(heavy, 1.5f)}; // mm/h
	auto const lambda{4.1f * std::pow(rate, -0.21f)}; // 1 / mm
	if (heavy > 0.f)
	{
		auto const water{rate / 3600.f * 1e6f}; // mm3 a second on a square metre
		if (snow)
		{
			perground = water * 0.25f / FLAKE_WATER;
		}
		else
		{
			// the share of the water in the drops above the least one, and their mean volume
			auto const x{lambda * LEAST_DROP};
			auto const share{std::exp(-x) * (1.f + x + x * x / 2.f + x * x * x / 6.f)};
			auto const d0{LEAST_DROP};
			auto const mean{std::numbers::pi_v<float> / 6.f * (d0 * d0 * d0 + 3.f * d0 * d0 / lambda + 6.f * d0 / (lambda * lambda) + 6.f / (lambda * lambda * lambda))};
			perground = water * share / mean;
		}
	}
	// the landings tried on a glass: as if the whole of its uv held the glass at its densest, the ones at the less dense places and
	// facing the rain less are left out. the share of a landing left over goes to the next step
	auto const coming{glm::length(air - up * fall)};
	std::uint32_t most{0};
	m_tries = 0;
	bool anysnow{false};
	for (std::size_t slot = 0; slot < m_glasscount; ++slot)
	{
		auto &glass{m_glasses[slot]};
		auto const *material{m_host.material(glass.material)};
		auto const snowed{glass.baked && glass.snow && is_snow_glass(material)};
		block.snow_slots[static_cast<glm::length_t>(slot)] = (snowed ? 1.f : 0.f);
		// the state of the glass in the log once it changes: why a glass stays without its water or snow
		if (auto const state{(glass.baked ? 1 : 0) | (glass.snow ? 2 : 0) | (glass_kind(material) << 2) | (snowed ? 16 : 0)}; state != m_logged[slot])
		{
			m_logged[slot] = state;
			WriteLog("windscreen water: glass " + std::to_string(slot + 1) + (glass.baked ? " baked" : " not baked yet (the mask of the wipers not loaded)") +
			         (glass.snow ? ", built as a glass of the snow" : ", built as a glass of the water") + ", its material now " +
			         std::to_string(glass_kind(material)) + " (0 none, 1 water, 2 snow)" + (snowed ? ", its snow simulated" : ""));
		}
		anysnow = anysnow || snowed;
		auto const simulated{glass.baked && (false == glass.snow) && is_water_glass(material)};
		glass.landings += static_cast<double>(perground / fall * coming * glass.densest) * seconds;
		auto const whole{std::floor(glass.landings)};
		glass.landings -= whole;
		auto const tries{simulated ? static_cast<std::uint32_t>(std::min<double>(whole, MOST_TRIES)) : 0u};
		most = std::max(most, tries);
		m_tries += tries;
		auto const scale{(material != nullptr) && std::isfinite(material->params[SLOT_PARAM].y) ? std::max(material->params[SLOT_PARAM].y, 0.05f) : 1.f};
		block.slots[slot] = glm::vec4{static_cast<float>(tries), 1.f / glass.densest, simulated ? 1.f : 0.f, scale};
	}

	block.step = glm::vec4{static_cast<float>(seconds), static_cast<float>(m_time), heavy, snow ? 1.f : 0.f};
	block.up = glm::vec4{up, Global.AirTemperature};
	block.air = glm::vec4{air, fall};
	block.blades = blades;
	block.blades_before = glm::vec4{
	    m_bladesbefore.x < 0.f ? blades.x : m_bladesbefore.x, m_bladesbefore.y < 0.f ? blades.y : m_bladesbefore.y, m_bladesbefore.z < 0.f ? blades.z : m_bladesbefore.z, m_bladesbefore.w < 0.f ? blades.w : m_bladesbefore.w};
	block.rain = glm::vec4{LEAST_DROP, lambda, 1.f, 0.f};
	block.counts = glm::uvec4{m_step * 2654435761u, most, 0u, 0u};
	block.snow = glm::vec4{snow ? perground : 0.f, GLASS_WARMTH, static_cast<float>(std::abs(vehicle->Speed())), static_cast<float>(m_snowmap)};
	m_bladesbefore = blades;
	gpu_step(block, most);
	if (anysnow)
	{
		lay_snow(block);
		// the step wrote the other map of the snow
		m_snowmap = 1 - m_snowmap;
	}
}

namespace
{

// a texture of the material by its name in the shader, none when the shader has no such texture
texture_handle material_texture(opengl_material const &Material, std::string const &Name)
{
	if ((Material.shader == nullptr) || !Material.shader->texture_conf.contains(Name))
	{
		return null_handle;
	}
	return Material.textures[Material.shader->texture_conf.at(Name).id];
}

} // namespace

std::array<std::uint32_t, 8> windscreen_water::layer_info(std::size_t const Slot, std::vector<glm::vec4> const &Axes)
{
	std::array<std::uint32_t, 8> info{};
	if ((Slot >= m_glasses.size()) || (false == m_glasses[Slot].snow) || ((m_layerslot >= 0) && (m_layerslot != static_cast<int>(Slot))))
	{
		return info;
	}
	auto const size{static_cast<int>(gl::WATER_MAP)};
	glm::ivec2 least{size};
	glm::ivec2 most{-1};
	glm::dvec2 span{0.0};
	auto on{0};
	for (int y = 0; y < size; ++y)
	{
		for (int x = 0; x < size; ++x)
		{
			auto const texel{static_cast<std::size_t>(y * size + x)};
			if ((texel * 2 + 1 >= Axes.size()) || (Axes[texel * 2].w <= 0.f))
			{
				continue;
			}
			least = glm::min(least, glm::ivec2{x, y});
			most = glm::max(most, glm::ivec2{x, y});
			if (Axes[texel * 2].w >= 1.f)
			{
				// metres of the glass in a unit of its uv, across and down
				span += glm::dvec2{glm::length(glm::vec3{Axes[texel * 2]}), glm::length(glm::vec3{Axes[texel * 2 + 1]})};
				++on;
			}
		}
	}
	if ((on == 0) || (most.x < least.x) || (most.y < least.y))
	{
		return info;
	}
	m_layerslot = static_cast<int>(Slot);
	span /= static_cast<double>(on);
	auto const corner{glm::vec2{least} / static_cast<float>(size)};
	auto const extent{glm::vec2{most - least + 1} / static_cast<float>(size)};
	// the texels across and down as the glass is wide and high (the same size in metres both ways)
	auto const wide{std::max(static_cast<double>(extent.x) * span.x, 1e-3)};
	auto const high{std::max(static_cast<double>(extent.y) * span.y, 1e-3)};
	auto const texels{static_cast<double>(gl::WATER_LAYER_TEXELS)};
	auto const across{static_cast<std::uint32_t>(std::clamp(std::round(std::sqrt(texels * wide / high)), 16.0, texels / 16.0))};
	auto const down{static_cast<std::uint32_t>(gl::WATER_LAYER_TEXELS / across)};
	info = {std::bit_cast<std::uint32_t>(corner.x), std::bit_cast<std::uint32_t>(corner.y), std::bit_cast<std::uint32_t>(extent.x), std::bit_cast<std::uint32_t>(extent.y), across, down, 0u, 0u};
	return info;
}

void windscreen_water::lay_snow(gl::water_ubs const &Block)
{
	// the one glass with the layer
	if ((m_layerslot < 0) || (static_cast<std::size_t>(m_layerslot) >= m_glasscount))
	{
		return;
	}
	auto const slot{static_cast<std::size_t>(m_layerslot)};
	if (Block.snow_slots[static_cast<glm::length_t>(slot)] >= 0.5f)
	{
		auto const *material{m_host.material(m_glasses[slot].material)};
		auto const atlas{(material != nullptr) ? material_texture(*material, "raindropsatlas") : null_handle};
		auto const normalMap{(material != nullptr) ? material_texture(*material, "normalmap") : null_handle};
		if ((atlas != null_handle) && (normalMap != null_handle))
		{
			auto layer{Block};
			layer.counts.z = static_cast<std::uint32_t>(slot);
			layer.counts.w = m_step;
			auto const laid{gpu_snow_layer(slot, atlas, normalMap, layer)};
			if (int const state{laid ? 1 : 0}; state != m_layerlogged)
			{
				m_layerlogged = state;
				WriteLog(std::format("windscreen water: the layer of the snow of glass {}{}", slot + 1, laid ? " laid" : " not laid (the atlas of the snow not loaded)"));
			}
		}
	}
}

std::string windscreen_water::info() const
{
	if ((m_state <= 0) || (m_glasscount == 0))
	{
		return {};
	}
	return std::format("windscreen water: {} glasses, {} drops landing tried in the frame\n", m_glasscount, m_tries);
}

} // namespace gfx
