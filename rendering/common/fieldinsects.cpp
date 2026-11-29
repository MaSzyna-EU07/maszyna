/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/fieldinsects.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"

namespace gfx
{

namespace
{

float smooth(float const Edge0, float const Edge1, float const Value)
{
	auto const t{std::clamp((Value - Edge0) / (Edge1 - Edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

// at full: so many clusters of butterflies within the reach when all about is grass, however far it is (the farther, the sparser
// they are), a swarm of flies over every so many square metres of grass and of water (they're seen near only)
float constexpr CLUSTERS_IN_REACH{40.f};
float constexpr SWARM_AREA{400.f};
float constexpr WATER_SWARM_AREA{80.f};
// flies are seen to so many metres only (insects.vert)
double constexpr FLY_REACH{20.0};
// the most clusters and swarms of a tile, whatever its size
int constexpr MOST_CLUSTERS{6};
int constexpr MOST_SWARMS{10};
// a point picked on the classic terrain over every so many square metres, the most of a triangle and of a shape, the most swarms
// of a point of water, the most places drawn
float constexpr POINT_AREA{40.f};
int constexpr MOST_POINTS_OF_TRIANGLE{400};
std::size_t constexpr MOST_POINTS_OF_SHAPE{60000};
int constexpr MOST_WATER_SWARMS{3};
std::size_t constexpr MOST_PLACES{384};
// the most places looked at before the nearest are kept
std::size_t constexpr MOST_GATHERED{4096};
// the square metres of grass a model of grass stands for
float constexpr MODEL_AREA{6.f};
// the triangles nearly level only (the normal's height)
float constexpr LEVEL{0.8f};
// the points of a shape not nearby for so many gathers are let go, looked for every so many
std::uint32_t constexpr KEPT{600};
std::uint32_t constexpr SWEEP{256};

std::uint32_t mix(std::uint32_t x)
{
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	x ^= x >> 16;
	return x;
}

float unit(std::uint32_t const Value)
{
	return static_cast<float>(Value >> 8) * (1.f / 16777216.f);
}

// a number 0 .. 1 of a tile, the same in every frame
float tile_random(float const NumberX, float const NumberZ, std::uint32_t const Salt)
{
	return unit(mix(static_cast<std::uint32_t>(static_cast<std::int32_t>(NumberX)) * 0x9E3779B9u ^ static_cast<std::uint32_t>(static_cast<std::int32_t>(NumberZ)) * 0x85EBCA6Bu ^ Salt));
}

// a number of a point of the world, to the centimetre
std::uint32_t point_number(glm::dvec3 const &Point)
{
	auto const x{static_cast<std::uint32_t>(static_cast<std::int64_t>(std::floor(Point.x * 100.0)))};
	auto const y{static_cast<std::uint32_t>(static_cast<std::int64_t>(std::floor(Point.y * 100.0)))};
	auto const z{static_cast<std::uint32_t>(static_cast<std::int64_t>(std::floor(Point.z * 100.0)))};
	return mix(x * 0x9E3779B9u ^ mix(y * 0x85EBCA6Bu ^ mix(z + 0x27D4EB2Fu)));
}

bool has(std::string const &Name, char const *Part)
{
	return Name.find(Part) != std::string::npos;
}

} // namespace

field_insects field_insects::now()
{
	field_insects insects;
	if ((false == Global.insects) || (Global.insects_density <= 0.f) || (Global.Season == "winter:") || (Global.Weather == "rain:") || (Global.Weather == "snow:"))
	{
		return insects;
	}
	// daylight: the sun above the horizon (at night SunAngle can be the moon's, the light level tells them apart)
	auto const light{static_cast<float>(Global.fLuminance)};
	auto const day{smooth(0.f, 8.f, Global.SunAngle) * smooth(0.12f, 0.3f, light)};
	auto const dusk{smooth(-4.f, 4.f, Global.SunAngle) * smooth(0.05f, 0.2f, light)};
	// fewer under a heavy sky
	auto const sky{1.f - 0.4f * smooth(0.7f, 1.f, Global.Overcast)};
	auto const season{(Global.Season == "summer:") ? 1.f : (Global.Season == "spring:") ? 0.7f : 0.5f};
	auto const temperature{Global.AirTemperature};
	auto const butterflies{day * sky * season * smooth(9.f, 15.f, temperature)};
	auto const flies{dusk * smooth(6.f, 12.f, temperature) * (0.5f + 0.5f * season)};
	auto const reacharea{static_cast<float>(M_PI) * Global.insects_range * Global.insects_range};
	insects.butterflies = Global.insects_density * butterflies * CLUSTERS_IN_REACH / reacharea;
	insects.swarms = Global.insects_density * flies / SWARM_AREA;
	insects.water = Global.insects_density * flies / WATER_SWARM_AREA;
	insects.reach = Global.insects_range;
	return insects;
}

int field_insects::butterflies_of(float const Side, float const NumberX, float const NumberZ) const
{
	return std::clamp(static_cast<int>(std::floor(butterflies * Side * Side + tile_random(NumberX, NumberZ, 0x5BD1E995u))), 0, MOST_CLUSTERS) * BUTTERFLIES_PER_CLUSTER;
}

int field_insects::flies_of(float const Side, float const NumberX, float const NumberZ) const
{
	return std::clamp(static_cast<int>(std::floor(swarms * Side * Side + tile_random(NumberX, NumberZ, 0x27D4EB2Fu))), 0, MOST_SWARMS) * FLIES_PER_SWARM;
}

float insect_places::time()
{
	return static_cast<float>(std::fmod(Timer::GetTime(), 3600.0));
}

int insect_places::kind_of(material_handle const Material)
{
	auto const lookup{m_kinds.find(Material)};
	if (lookup != m_kinds.end())
		return lookup->second;
	auto kind{-1};
	if (auto const *material{(Material != null_handle) ? GfxRenderer->Material(Material) : nullptr})
	{
		auto name{material->GetName()};
		std::transform(name.begin(), name.end(), name.begin(), [](unsigned char const c) { return static_cast<char>(std::tolower(c)); });
		// the name of the file only
		auto const slash{name.find_last_of("/\\")};
		if (slash != std::string::npos)
			name.erase(0, slash + 1);
		// not the snow, nor the names which only have the words in them (nastawnia, przewody, driver, topola)
		if (has(name, "snow") || has(name, "snieg") || has(name, "zima") || has(name, "winter") || has(name, "nastaw") || has(name, "przewod") || has(name, "driver") || has(name, "topol"))
			kind = -1;
		else if (has(name, "water") || has(name, "woda") || has(name, "wody") || has(name, "rzek") || has(name, "river") || has(name, "staw") || has(name, "jezior") || has(name, "lake") ||
		         has(name, "pond") || has(name, "bagn") || has(name, "swamp"))
			kind = (has(name, "bank") || has(name, "brzeg")) ? 0 : 1;
		else if (has(name, "grass") || has(name, "traw") || has(name, "laka") || has(name, "meadow") || has(name, "field") || has(name, "pole"))
			kind = (has(name, "plowed") || has(name, "orane")) ? -1 : 0;
	}
	m_kinds.emplace(Material, kind);
	return kind;
}

int insect_places::kind_of(TModel3d const *Model)
{
	auto const lookup{m_modelkinds.find(Model)};
	if (lookup != m_modelkinds.end())
		return lookup->second;
	auto kind{-1};
	if (Model != nullptr)
	{
		auto name{Model->NameGet()};
		std::transform(name.begin(), name.end(), name.begin(), [](unsigned char const c) { return static_cast<char>(std::tolower(c)); });
		if (has(name, "snow") || has(name, "snieg") || has(name, "zima") || has(name, "winter"))
			kind = -1;
		else if (has(name, "sitow") || has(name, "trzcin") || has(name, "reed") || has(name, "palka"))
			kind = 1;
		else if (has(name, "grass") || has(name, "traw") || has(name, "turzyc") || has(name, "laka") || has(name, "meadow") || has(name, "chwast") || has(name, "zboz") ||
		         has(name, "kwiat") || has(name, "flower"))
			kind = 0;
	}
	m_modelkinds.emplace(Model, kind);
	return kind;
}

insect_places::shape_points const &insect_places::points_of(scene::shape_node const &Shape, bool const Water)
{
	auto &entry{m_shapes[&Shape]};
	entry.used = m_tick;
	auto const &data{Shape.data()};
	if ((entry.geometry == data.geometry) && (entry.origin == data.origin))
		return entry;
	entry.geometry = data.geometry;
	entry.origin = data.origin;
	entry.points.clear();
	entry.low = glm::vec3{std::numeric_limits<float>::max()};
	entry.high = glm::vec3{std::numeric_limits<float>::lowest()};
	auto const &vertices{GfxRenderer->Vertices(data.geometry)};
	auto const &indices{GfxRenderer->Indices(data.geometry)};
	auto const primitive{GfxRenderer->Primitive(data.geometry)};
	if ((primitive != GL_TRIANGLES) && (primitive != -1))
		return entry;
	auto const count{indices.empty() ? vertices.size() : indices.size()};
	for (std::size_t i = 0; (i + 2 < count) && (entry.points.size() < MOST_POINTS_OF_SHAPE); i += 3)
	{
		auto const ia{indices.empty() ? i : static_cast<std::size_t>(indices[i])};
		auto const ib{indices.empty() ? i + 1 : static_cast<std::size_t>(indices[i + 1])};
		auto const ic{indices.empty() ? i + 2 : static_cast<std::size_t>(indices[i + 2])};
		if ((ia >= vertices.size()) || (ib >= vertices.size()) || (ic >= vertices.size()))
			continue;
		auto const &a{vertices[ia].position};
		auto const &b{vertices[ib].position};
		auto const &c{vertices[ic].position};
		auto const cross{glm::cross(b - a, c - a)};
		auto const doubled{glm::length(cross)};
		if (doubled < 1e-4f)
			continue;
		auto normal{cross / doubled};
		if (normal.y < 0.f)
			normal = -normal;
		if (normal.y < LEVEL)
			continue;
		// as many points as the area has room for, the share of one rounded at random, the same each time
		auto state{point_number(data.origin + glm::dvec3{(a + b + c) / 3.f})};
		auto const share{0.5f * doubled / POINT_AREA};
		state = mix(state);
		auto const points{std::min(static_cast<int>(std::floor(share + unit(state))), MOST_POINTS_OF_TRIANGLE)};
		for (auto p = 0; p < points; ++p)
		{
			state = mix(state + 0x9E3779B9u);
			auto const r1{std::sqrt(unit(state))};
			state = mix(state);
			auto const r2{unit(state)};
			auto const position{a * (1.f - r1) + b * (r1 * (1.f - r2)) + c * (r1 * r2)};
			state = mix(state);
			entry.points.push_back(point{position, state, normal, Water});
			entry.low = glm::min(entry.low, position);
			entry.high = glm::max(entry.high, position);
		}
	}
	return entry;
}

std::vector<insect_place> const &insect_places::gather(glm::dvec3 const &Camera, field_insects const &Insects, bool const Butterflies)
{
	m_places.clear();
	++m_tick;
	if ((m_tick % SWEEP) == 0)
	{
		for (auto entry = m_shapes.begin(); entry != m_shapes.end();)
		{
			entry = (m_tick - entry->second.used > KEPT) ? m_shapes.erase(entry) : std::next(entry);
		}
	}
	if ((false == Insects.any()) || (simulation::Region == nullptr) || (GfxRenderer == nullptr))
		return m_places;
	auto const reach{static_cast<double>(Insects.reach)};
	// a cluster or a swarm flies a few metres about its place: those a little farther still come in sight
	auto const nearby{reach + 4.0};
	auto const flynearby{std::min(reach, FLY_REACH) + 4.0};
	auto const clusters{Butterflies ? Insects.butterflies * POINT_AREA : 0.f};
	auto const swarms{Insects.swarms * POINT_AREA};
	auto const water{Insects.water * POINT_AREA};
	auto const shape = [&](scene::shape_node const &Shape) {
		auto const &data{Shape.data()};
		if ((false == data.visible) || (data.geometry == gfx::geometry_handle{0, 0}))
			return;
		auto const kind{kind_of(data.material)};
		if (kind < 0)
			return;
		auto const iswater{kind == 1};
		if ((iswater ? water : std::max(clusters, swarms)) <= 0.f)
			return;
		auto const &points{points_of(Shape, iswater)};
		if (points.points.empty())
			return;
		// the camera against the bounds of the points
		glm::dvec3 const camera{Camera - points.origin};
		if ((camera.x < points.low.x - nearby) || (camera.x > points.high.x + nearby) || (camera.z < points.low.z - nearby) || (camera.z > points.high.z + nearby))
			return;
		for (auto const &point : points.points)
		{
			if (m_places.size() >= MOST_GATHERED)
				return;
			glm::dvec3 const offset{glm::dvec3{point.position} - camera};
			auto const distance2{offset.x * offset.x + offset.z * offset.z};
			if ((distance2 > nearby * nearby) || (std::abs(offset.y) > nearby))
				continue;
			auto const pick1{unit(mix(point.number ^ 0x5BD1E995u))};
			auto const pick2{unit(mix(point.number ^ 0x27D4EB2Fu))};
			auto const butterflies{(false == point.water) && (pick1 < clusters) ? BUTTERFLIES_PER_CLUSTER : 0};
			auto const flyable{distance2 <= flynearby * flynearby};
			auto const flies{(flyable ? (point.water ? std::clamp(static_cast<int>(std::floor(water + pick2)), 0, MOST_WATER_SWARMS) : ((pick2 < swarms) ? 1 : 0)) : 0) * FLIES_PER_SWARM};
			if (butterflies + flies == 0)
				continue;
			m_places.push_back(insect_place{glm::vec4{glm::vec3{offset}, static_cast<float>(point.number >> 8)}, glm::vec4{point.normal, point.water ? 1.f : 0.f}, butterflies, flies});
		}
	};
	// a model of grass: a place at its foot, the ground level there
	auto const model = [&](TAnimModel const *Instance) {
		if ((Instance == nullptr) || (false == Instance->visible()) || (m_places.size() >= MOST_GATHERED))
			return;
		auto const kind{kind_of(Instance->Model())};
		if (kind < 0)
			return;
		auto const &location{Instance->location()};
		glm::dvec3 const offset{location - Camera};
		auto const distance2{offset.x * offset.x + offset.z * offset.z};
		if ((distance2 > nearby * nearby) || (std::abs(offset.y) > nearby))
			return;
		auto const number{point_number(location)};
		auto const share{MODEL_AREA / POINT_AREA};
		auto const pick1{unit(mix(number ^ 0x5BD1E995u))};
		auto const pick2{unit(mix(number ^ 0x27D4EB2Fu))};
		auto const iswater{kind == 1};
		// reeds stand by water: flies over them as over water, butterflies as over grass
		auto const butterflies{(pick1 < clusters * share) ? BUTTERFLIES_PER_CLUSTER : 0};
		auto const flyable{distance2 <= flynearby * flynearby};
		auto const flies{((flyable && (pick2 < (iswater ? water : swarms) * share)) ? 1 : 0) * FLIES_PER_SWARM};
		if (butterflies + flies == 0)
			return;
		m_places.push_back(insect_place{glm::vec4{glm::vec3{offset}, static_cast<float>(number >> 8)}, glm::vec4{0.f, 1.f, 0.f, iswater ? 1.f : 0.f}, butterflies, flies});
	};
	std::vector<scene::basic_section *> sections;
	simulation::Region->sections(Camera, static_cast<float>(nearby), sections);
	for (auto *section : sections)
	{
		// only the sections drawn already, with their geometry made
		if (false == section->m_geometrycreated)
			continue;
		for (auto const &entry : section->m_shapes)
			shape(entry);
		for (auto const &cell : section->m_cells)
		{
			auto const &area{cell.area()};
			if (glm::length2(glm::dvec2{area.center.x - Camera.x, area.center.z - Camera.z}) > (area.radius + nearby) * (area.radius + nearby))
				continue;
			for (auto const &entry : cell.m_shapesopaque)
				shape(entry);
			for (auto const &entry : cell.m_shapestranslucent)
				shape(entry);
			for (auto const *instance : cell.m_instancesopaque)
				model(instance);
			for (auto const *instance : cell.m_instancetranslucent)
				model(instance);
		}
	}
	if (m_places.size() > MOST_PLACES)
	{
		// the nearest ones
		std::nth_element(m_places.begin(), m_places.begin() + MOST_PLACES, m_places.end(), [](insect_place const &Left, insect_place const &Right) {
			return Left.point.x * Left.point.x + Left.point.z * Left.point.z < Right.point.x * Right.point.x + Right.point.z * Right.point.z;
		});
		m_places.resize(MOST_PLACES);
	}
	return m_places;
}

} // namespace gfx
