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
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>
#include <string_view>

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "model/Texture.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/globalgraphics.h"
#include "utilities/Timer.h"
#include "world/worldgeometry.h"

namespace gfx
{

namespace
{

float smooth(float const edge0, float const edge1, float const value)
{
	auto const t{std::clamp((value - edge0) / (edge1 - edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

// at full: so many clusters of butterflies within the reach when all about is grass, however far it is (the farther, the sparser
// they are), a swarm of flies over every so many square metres of grass and of water (they're seen near only)
float constexpr clustersInReach{40.f};
float constexpr swarmArea{400.f};
float constexpr waterSwarmArea{80.f};
// flies are seen to so many metres only (insects.vert)
double constexpr flyReach{20.0};
// the most clusters and swarms of a tile, whatever its size
int constexpr mostClusters{6};
int constexpr mostSwarms{10};
// a point picked on the classic terrain over every so many square metres, the most of a triangle and of a shape, the most swarms
// of a point of water, the most places drawn
float constexpr pointArea{40.f};
int constexpr mostPointsOfTriangle{400};
std::size_t constexpr mostPointsOfShape{60000};
int constexpr mostWaterSwarms{3};
std::size_t constexpr mostPlaces{384};
// the most places looked at before the nearest are kept
std::size_t constexpr mostFound{4096};
// the square metres of grass a model of grass stands for
float constexpr modelArea{6.f};
// the triangles nearly level only (the normal's height)
float constexpr level{0.8f};
// the points of a shape not nearby for so many gathers are let go, looked for every so many
std::uint32_t constexpr kept{600};
std::uint32_t constexpr sweep{256};
// the places are looked for anew when the camera has moved so many metres, or after so many frames
double constexpr searchStep{2.0};
std::uint32_t constexpr searchFrames{60};
// the most points picked on the shapes met in a frame (the rest of them in the next frames)
std::size_t constexpr pointsAFrame{20000};
// the clock of the insects starts anew every so many seconds (insects.vert: CLOCK)
double constexpr clockPeriod{3600.0};

std::uint32_t mix(std::uint32_t x)
{
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	x ^= x >> 16;
	return x;
}

float unit(std::uint32_t const value)
{
	return static_cast<float>(value >> 8) * (1.f / 16777216.f);
}

// a number 0 .. 1 of a tile, the same in every frame
float tileRandom(float const numberX, float const numberZ, std::uint32_t const salt)
{
	return unit(mix(static_cast<std::uint32_t>(static_cast<std::int32_t>(numberX)) * 0x9E3779B9u ^ static_cast<std::uint32_t>(static_cast<std::int32_t>(numberZ)) * 0x85EBCA6Bu ^ salt));
}

// a number of a point of the world, to the centimetre
std::uint32_t pointNumber(glm::dvec3 const &point)
{
	auto const x{static_cast<std::uint32_t>(static_cast<std::int64_t>(std::floor(point.x * 100.0)))};
	auto const y{static_cast<std::uint32_t>(static_cast<std::int64_t>(std::floor(point.y * 100.0)))};
	auto const z{static_cast<std::uint32_t>(static_cast<std::int64_t>(std::floor(point.z * 100.0)))};
	return mix(x * 0x9E3779B9u ^ mix(y * 0x85EBCA6Bu ^ mix(z + 0x27D4EB2Fu)));
}

// the 0 .. 1 of a place of a number: a cluster of butterflies there when below their share, and a swarm of flies
float pickButterflies(std::uint32_t const number)
{
	return unit(mix(number ^ 0x5BD1E995u));
}

float pickFlies(std::uint32_t const number)
{
	return unit(mix(number ^ 0x27D4EB2Fu));
}

// a letter of a word of a name: the bytes of the letters beyond ascii (utf-8) are parts of the words too
bool letter(char const c)
{
	auto const byte{static_cast<unsigned char>(c)};
	return (byte >= 0x80) || (std::isalpha(byte) != 0);
}

// a part of the list anywhere in the name: the names which keep the insects away (an exclusion which matches too much costs nothing,
// one which matches too little puts insects on the snow)
template <std::size_t Count> bool containsAny(std::string_view const name, std::array<std::string_view, Count> const &parts)
{
	return std::ranges::any_of(parts, [name](std::string_view const part) { return name.find(part) != std::string_view::npos; });
}

// a part in a word of the name. a long part anywhere in it (grassdarkgreen, kostkagrass, waterlilies); a short one, the polish
// stems, at its start only (not podstawa, zastaw, przekaznik), and pole, staw, rzek and laka going on by at most a few letters, the
// endings (stawy, rzeki, polem), not into another word (polerowany)
bool partOf(std::string_view const word, std::string_view const part)
{
	constexpr std::size_t shortPart{4};
	constexpr std::size_t ending{4};
	std::array<std::string_view, 4> constexpr stems{"pole", "staw", "rzek", "laka"};
	if (part.size() > shortPart)
	{
		return word.find(part) != std::string_view::npos;
	}
	if (false == word.starts_with(part))
	{
		return false;
	}
	return (std::ranges::find(stems, part) == stems.end()) || (word.size() <= part.size() + ending);
}

// a part of the list in a word of the name (the words are what is between the characters which aren't letters: the slashes of
// the folders, _, -, ., the digits)
template <std::size_t Count> bool inAWord(std::string_view const name, std::array<std::string_view, Count> const &parts)
{
	std::size_t start{0};
	while (start < name.size())
	{
		while ((start < name.size()) && (false == letter(name[start])))
		{
			++start;
		}
		auto end{start};
		while ((end < name.size()) && letter(name[end]))
		{
			++end;
		}
		if (auto const word{name.substr(start, end - start)}; (false == word.empty()) && std::ranges::any_of(parts, [word](std::string_view const part) { return partOf(word, part); }))
		{
			return true;
		}
		start = end;
	}
	return false;
}

std::string lowered(std::string name)
{
	std::ranges::transform(name, name.begin(), [](unsigned char const c) { return static_cast<char>(std::tolower(c)); });
	return name;
}

// the kind of a material by the name of its file: -1 neither, 0 grass, 1 water. not the snow, nor the names which only have the
// words in them (nastawnia, przewody, driver, topola, watertower); the banks of the water are grass, the plowed fields nothing
int materialKind(std::string_view const name)
{
	std::array<std::string_view, 9> constexpr notInsects{"snow", "snieg", "zima", "winter", "nastaw", "przewod", "driver", "topol", "tower"};
	std::array<std::string_view, 11> constexpr water{"water", "woda", "wody", "rzek", "river", "staw", "jezior", "lake", "pond", "bagn", "swamp"};
	std::array<std::string_view, 2> constexpr banks{"bank", "brzeg"};
	std::array<std::string_view, 6> constexpr grass{"grass", "traw", "laka", "meadow", "field", "pole"};
	std::array<std::string_view, 2> constexpr plowed{"plowed", "orane"};
	if (containsAny(name, notInsects))
	{
		return -1;
	}
	if (inAWord(name, water))
	{
		return containsAny(name, banks) ? 0 : 1;
	}
	if (inAWord(name, grass))
	{
		return containsAny(name, plowed) ? -1 : 0;
	}
	return -1;
}

// the share of the insects in a season of the year
float seasonShare()
{
	if (Global.Season == "summer:")
	{
		return 1.f;
	}
	return (Global.Season == "spring:") ? 0.7f : 0.5f;
}

// the swarms of flies of a point: none past their reach, over water a few, over grass one or none
int swarmsOf(bool const flyable, bool const water, float const waterShare, float const grassShare, float const pick)
{
	if (false == flyable)
	{
		return 0;
	}
	if (water)
	{
		return std::clamp(static_cast<int>(std::floor(waterShare + pick)), 0, mostWaterSwarms);
	}
	return (pick < grassShare) ? 1 : 0;
}

} // namespace

int ModelKind(std::string_view const name)
{
	std::array<std::string_view, 4> constexpr winter{"snow", "snieg", "zima", "winter"};
	std::array<std::string_view, 4> constexpr reeds{"sitow", "trzcin", "reed", "palka"};
	std::array<std::string_view, 9> constexpr grass{"grass", "traw", "turzyc", "laka", "meadow", "chwast", "zboz", "kwiat", "flower"};
	if (containsAny(name, winter))
	{
		return -1;
	}
	if (inAWord(name, reeds))
	{
		return 1;
	}
	return inAWord(name, grass) ? 0 : -1;
}

FieldInsects FieldInsects::Now()
{
	FieldInsects insects;
	if ((false == Global.insects) || (Global.insectsDensity <= 0.f) || (Global.Season == "winter:") || (Global.Weather == "rain:") || (Global.Weather == "snow:"))
	{
		return insects;
	}
	// daylight: the sun above the horizon (at night SunAngle can be the moon's, the light level tells them apart)
	auto const light{static_cast<float>(Global.fLuminance)};
	auto const day{smooth(0.f, 8.f, Global.SunAngle) * smooth(0.12f, 0.3f, light)};
	auto const dusk{smooth(-4.f, 4.f, Global.SunAngle) * smooth(0.05f, 0.2f, light)};
	// fewer under a heavy sky
	auto const sky{1.f - 0.4f * smooth(0.7f, 1.f, Global.Overcast)};
	auto const season{seasonShare()};
	auto const temperature{Global.AirTemperature};
	auto const butterflies{day * sky * season * smooth(9.f, 15.f, temperature)};
	auto const flies{dusk * smooth(6.f, 12.f, temperature) * (0.5f + 0.5f * season)};
	auto const reachArea{std::numbers::pi_v<float> * Global.insectsRange * Global.insectsRange};
	insects.butterflies = Global.insectsDensity * butterflies * clustersInReach / reachArea;
	insects.swarms = Global.insectsDensity * flies / swarmArea;
	insects.water = Global.insectsDensity * flies / waterSwarmArea;
	insects.reach = Global.insectsRange;
	return insects;
}

int FieldInsects::ButterfliesOf(float const side, float const numberX, float const numberZ) const
{
	return std::clamp(static_cast<int>(std::floor(butterflies * side * side + tileRandom(numberX, numberZ, 0x5BD1E995u))), 0, mostClusters) * butterfliesPerCluster;
}

int FieldInsects::FliesOf(float const side, float const numberX, float const numberZ) const
{
	return std::clamp(static_cast<int>(std::floor(swarms * side * side + tileRandom(numberX, numberZ, 0x27D4EB2Fu))), 0, mostSwarms) * fliesPerSwarm;
}

bool ButterflyAtlasThere()
{
	return false == texture_bank::find_on_disk("fx/butterflies").first.empty();
}

float InsectPlaces::Time()
{
	return static_cast<float>(std::fmod(Timer::GetTime(), clockPeriod));
}

void InsectPlaces::Reset()
{
	kinds.clear();
	modelKinds.clear();
	shapes.clear();
	found.clear();
	places.clear();
	searchDone = false;
}

int InsectPlaces::kindOf(material_handle const material)
{
	if (auto const lookup{kinds.find(material)}; lookup != kinds.end())
	{
		return lookup->second;
	}
	auto kind{-1};
	if (auto const *source{(material != null_handle) ? GfxRenderer->Material(material) : nullptr})
	{
		auto name{lowered(source->GetName())};
		// the name of the file only
		if (auto const slash{name.find_last_of("/\\")}; slash != std::string::npos)
		{
			name.erase(0, slash + 1);
		}
		kind = materialKind(name);
	}
	kinds.emplace(material, kind);
	return kind;
}

int InsectPlaces::kindOf(TModel3d const *model)
{
	if (auto const lookup{modelKinds.find(model)}; lookup != modelKinds.end())
	{
		return lookup->second;
	}
	auto const kind{(model != nullptr) ? ModelKind(lowered(model->NameGet())) : -1};
	modelKinds.emplace(model, kind);
	return kind;
}

InsectPlaces::ShapePoints const *InsectPlaces::pointsOf(scene::shape_node const &shape, bool const water)
{
	auto const &data{shape.data()};
	if (auto const lookup{shapes.find(&shape)}; (lookup != shapes.end()) && (lookup->second.geometry == data.geometry) && (lookup->second.origin == data.origin))
	{
		lookup->second.used = tick;
		return &lookup->second;
	}
	if (pointRoom == 0)
	{
		// picked in one of the next frames
		searchDone = false;
		return nullptr;
	}
	auto &entry{shapes[&shape]};
	entry.used = tick;
	entry.geometry = data.geometry;
	entry.origin = data.origin;
	entry.points.clear();
	entry.low = glm::vec3{std::numeric_limits<float>::max()};
	entry.high = glm::vec3{std::numeric_limits<float>::lowest()};
	auto const &vertices{GfxRenderer->Vertices(data.geometry)};
	auto const &indices{GfxRenderer->Indices(data.geometry)};
	if (auto const primitive{GfxRenderer->Primitive(data.geometry)}; (primitive != GL_TRIANGLES) && (primitive != -1))
	{
		return &entry;
	}
	auto const count{indices.empty() ? vertices.size() : indices.size()};
	// level along the vertical of the body at the shape: (0, 1, 0) on the plane
	auto const up{glm::vec3{world_geometry::from_local(data.origin, glm::dvec3{0.0, 1.0, 0.0})}};
	for (std::size_t i = 0; (i + 2 < count) && (entry.points.size() < mostPointsOfShape); i += 3)
	{
		auto const ia{indices.empty() ? i : static_cast<std::size_t>(indices[i])};
		auto const ib{indices.empty() ? i + 1 : static_cast<std::size_t>(indices[i + 1])};
		auto const ic{indices.empty() ? i + 2 : static_cast<std::size_t>(indices[i + 2])};
		if ((ia >= vertices.size()) || (ib >= vertices.size()) || (ic >= vertices.size()))
		{
			continue;
		}
		auto const &a{vertices[ia].position};
		auto const &b{vertices[ib].position};
		auto const &c{vertices[ic].position};
		auto const cross{glm::cross(b - a, c - a)};
		auto const doubled{glm::length(cross)};
		if (doubled < 1e-4f)
		{
			continue;
		}
		auto triangleNormal{cross / doubled};
		if (glm::dot(triangleNormal, up) < 0.f)
		{
			triangleNormal = -triangleNormal;
		}
		if (glm::dot(triangleNormal, up) < level)
		{
			continue;
		}
		// as many points as the area has room for, the share of one rounded at random, the same each time
		auto state{pointNumber(data.origin + glm::dvec3{(a + b + c) / 3.f})};
		auto const share{0.5f * doubled / pointArea};
		state = mix(state);
		auto const points{std::min(static_cast<int>(std::floor(share + unit(state))), mostPointsOfTriangle)};
		for (auto p = 0; p < points; ++p)
		{
			state = mix(state + 0x9E3779B9u);
			auto const r1{std::sqrt(unit(state))};
			state = mix(state);
			auto const r2{unit(state)};
			auto const pointPosition{a * (1.f - r1) + b * (r1 * (1.f - r2)) + c * (r1 * r2)};
			state = mix(state);
			entry.points.emplace_back(pointPosition, state, triangleNormal, water, pickButterflies(state), pickFlies(state));
			entry.low = glm::min(entry.low, pointPosition);
			entry.high = glm::max(entry.high, pointPosition);
		}
	}
	pointRoom -= std::min(pointRoom, entry.points.size());
	return &entry;
}

void InsectPlaces::searchShape(Search const &with, scene::shape_node const &shape)
{
	auto const &data{shape.data()};
	if ((false == data.visible) || (data.geometry == gfx::geometry_handle{0, 0}))
	{
		return;
	}
	auto const kind{kindOf(data.material)};
	if (kind < 0)
	{
		return;
	}
	auto const isWater{kind == 1};
	if ((isWater ? with.water : std::max(with.clusters, with.swarms)) <= 0.f)
	{
		return;
	}
	auto const *points{pointsOf(shape, isWater)};
	if ((points == nullptr) || points->points.empty())
	{
		return;
	}
	// the camera against the bounds of the points
	glm::dvec3 const camera{with.camera - points->origin};
	auto const nearby{with.nearby};
	// the bounds are in the axes of the world: on a curved body a point near in the plan and in height is up to sqrt(2) times as far
	// along them
	if (auto const margin{world_geometry::current_body().curved() ? nearby * std::numbers::sqrt2 : nearby};
	    (camera.x < points->low.x - margin) || (camera.x > points->high.x + margin) || (camera.z < points->low.z - margin) || (camera.z > points->high.z + margin))
	{
		return;
	}
	for (auto const &point : points->points)
	{
		if (found.size() >= mostFound)
		{
			return;
		}
		auto const offset{world_geometry::to_local(with.camera, glm::dvec3{point.position} - camera)};
		auto const distance2{offset.x * offset.x + offset.z * offset.z};
		if ((distance2 > nearby * nearby) || (std::abs(offset.y) > nearby))
		{
			continue;
		}
		auto const butterflies{((false == point.water) && (point.pickButterflies < with.clusters)) ? butterfliesPerCluster : 0};
		auto const flyable{distance2 <= with.flyNearby * with.flyNearby};
		auto const flies{swarmsOf(flyable, point.water, with.water, with.swarms, point.pickFlies) * fliesPerSwarm};
		if (butterflies + flies == 0)
		{
			continue;
		}
		found.emplace_back(points->origin + glm::dvec3{point.position}, static_cast<float>(point.number >> 8), glm::vec4{point.normal, point.water ? 1.f : 0.f}, butterflies, flies);
	}
}

// a model of grass: a place at its foot, the ground level there
void InsectPlaces::searchModel(Search const &with, TAnimModel const *instance)
{
	if ((instance == nullptr) || (false == instance->visible()) || (found.size() >= mostFound))
	{
		return;
	}
	auto const kind{kindOf(instance->Model())};
	if (kind < 0)
	{
		return;
	}
	auto const &location{instance->location()};
	auto const offset{world_geometry::to_local(with.camera, location - with.camera)};
	auto const distance2{offset.x * offset.x + offset.z * offset.z};
	if ((distance2 > with.nearby * with.nearby) || (std::abs(offset.y) > with.nearby))
	{
		return;
	}
	auto const number{pointNumber(location)};
	auto const share{modelArea / pointArea};
	auto const isWater{kind == 1};
	// reeds stand by water: flies over them as over water, butterflies as over grass
	auto const butterflies{(pickButterflies(number) < with.clusters * share) ? butterfliesPerCluster : 0};
	auto const flyable{distance2 <= with.flyNearby * with.flyNearby};
	auto const swarmChance{isWater ? with.water : with.swarms};
	auto const flies{((flyable && (pickFlies(number) < swarmChance * share)) ? 1 : 0) * fliesPerSwarm};
	if (butterflies + flies == 0)
	{
		return;
	}
	found.emplace_back(location, static_cast<float>(number >> 8), glm::vec4{glm::vec3{world_geometry::from_local(location, glm::dvec3{0.0, 1.0, 0.0})}, isWater ? 1.f : 0.f}, butterflies, flies);
}

void InsectPlaces::forgetFarShapes()
{
	std::erase_if(shapes, [this](auto const &entry) { return tick - entry.second.used > kept; });
}

void InsectPlaces::search(Search const &with)
{
	found.clear();
	searchDone = true;
	pointRoom = pointsAFrame;
	std::vector<scene::basic_section *> sections;
	simulation::Region->sections(with.camera, static_cast<float>(with.nearby), sections);
	for (auto const *section : sections)
	{
		// only the sections drawn already, with their geometry made
		if (false == section->m_geometrycreated)
		{
			continue;
		}
		for (auto const &entry : section->m_shapes)
		{
			searchShape(with, entry);
		}
		for (auto const &cell : section->m_cells)
		{
			if (auto const &area{cell.area()}; glm::length2(glm::dvec2{area.center.x - with.camera.x, area.center.z - with.camera.z}) > (area.radius + with.nearby) * (area.radius + with.nearby))
			{
				continue;
			}
			for (auto const &entry : cell.m_shapesopaque)
			{
				searchShape(with, entry);
			}
			for (auto const &entry : cell.m_shapestranslucent)
			{
				searchShape(with, entry);
			}
			for (auto const *instance : cell.m_instancesopaque)
			{
				searchModel(with, instance);
			}
			for (auto const *instance : cell.m_instancetranslucent)
			{
				searchModel(with, instance);
			}
		}
	}
	if (found.size() > mostPlaces)
	{
		// the nearest ones
		auto const &camera{with.camera};
		std::ranges::nth_element(found, found.begin() + mostPlaces, [camera](Found const &left, Found const &right) {
			auto const l{world_geometry::to_local(camera, left.position - camera)};
			auto const r{world_geometry::to_local(camera, right.position - camera)};
			return l.x * l.x + l.z * l.z < r.x * r.x + r.z * r.z;
		});
		found.resize(mostPlaces);
	}
}

std::vector<InsectPlace> const &InsectPlaces::Gather(glm::dvec3 const &camera, FieldInsects const &insects, bool const butterflies)
{
	places.clear();
	++tick;
	if ((tick % sweep) == 0)
	{
		forgetFarShapes();
	}
	if ((false == insects.Any()) || (simulation::Region == nullptr) || (GfxRenderer == nullptr))
	{
		found.clear();
		searchDone = false;
		return places;
	}
	auto const moved{glm::length(camera - searchedFrom) > searchStep};
	if (auto const changed{(insects.reach != searchedFor.reach) || (butterflies != searchedButterflies)}; (false == searchDone) || moved || changed || (tick - searchedAt >= searchFrames))
	{
		auto const reach{static_cast<double>(insects.reach)};
		// a cluster or a swarm flies a few metres about its place: those a little farther still come in sight
		Search with;
		with.camera = camera;
		with.nearby = reach + 4.0;
		with.flyNearby = std::min(reach, flyReach) + 4.0;
		with.clusters = butterflies ? insects.butterflies * pointArea : 0.f;
		with.swarms = insects.swarms * pointArea;
		with.water = insects.water * pointArea;
		search(with);
		searchedAt = tick;
		searchedFrom = camera;
		searchedFor = insects;
		searchedButterflies = butterflies;
	}
	// relative to the camera now, in the local axes of the body there (the renderers draw them so, gfx::LocalAxesView())
	places.reserve(found.size());
	for (auto const &place : found)
	{
		auto const ground{glm::vec3{world_geometry::to_local(camera, glm::dvec3{place.ground})}};
		places.emplace_back(glm::vec4{glm::vec3{world_geometry::to_local(camera, place.position - camera)}, place.number}, glm::vec4{ground, place.ground.w}, place.butterflies, place.flies);
	}
	return places;
}

} // namespace gfx
