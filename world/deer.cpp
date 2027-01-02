/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/deer.h"
#include "world/animals.h"
#include "world/animalfences.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <format>
#include <iterator>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include "utilities/globalgraphics.h"
#include "utilities/utilities.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "model/MdlMngr.h"
#include "scene/scene.h"
#include "scene/scenenode.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "rendering/renderer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "world/worldimport.h"
#include "editor/editorTerrainStreamer.hpp"
#include "scene/heightmapterrain.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"

namespace
{

// the animations of the deer (textures of the vertices, shader vat with vat_random -1: the game picks the clip and the moment of every
// instance, see vat_turn()). made by jelen_anim2.py; the numbers below are the ones it bakes with
struct vat_clip
{
	std::string_view model; // models/ and the extension left out
	double fps; // frames a second
	double frames; // of one clip
	int clips;
	bool wildboar{false}; // of the boars: left out where the model isn't there
};
// grazing, 12 s: the head at the grass, raised about 4.5-9.3 s
constexpr vat_clip Grazing{"animals/jelen_je", 20.0, 240.0, 1};
// startled: from the moments k * Window of the grazing (clip k) to the alarm, in Startletime; two more frames hold the end
constexpr vat_clip Startle{"animals/jelen_zryw", 30.0, 15.0, 16};
// the flight from the alarm: looks at the train (clip k: the head turned by Looks[k] degrees, to the left when more than 0), bounds
// away and stops in the grazing pose of the moment Grazeafter, in Flighttime; two more frames hold the end
constexpr vat_clip Flight{"animals/jelen_skok", 30.0, 168.0, 6};
constexpr std::array<double, 6> Looks{50.0, 80.0, 110.0, -50.0, -80.0, -110.0};
constexpr double Window{0.75};
constexpr double Startletime{0.4};
constexpr double Flighttime{5.5};
constexpr double Grazeafter{5.6};
// the way it covers in the flight: the speed rises from 0 to Flightspeed in Flight0-Flight1 and falls back in Flight2-Flight3
// (smoothstep), as the animation moves its hooves
constexpr double Flightspeed{7.0};
constexpr double Flight0{0.80};
constexpr double Flight1{1.20};
constexpr double Flight2{3.95};
constexpr double Flight3{4.85};
// the frame an instance starts from at the moment of the change, a little after the frame proper: never the end of the one before
constexpr double Startframe{0.02};
// the ground under the way of the deer, at equal steps from its start to its end (deer_herd::Groundsamples, about 1.5 m apart)
constexpr std::size_t Groundsamples{17};
// the ground beside the track (a platform of the terrain) is looked for up to this much above the sleepers, metres
constexpr double Groundceiling{3.0};
// the way it runs: ground found all along it, no water. down the slope of an embankment or up the one of a cutting: the ground
// no farther than this below or above the sleepers, metres
constexpr double Waybelow{6.0};
constexpr double Wayabove{4.0};
// the ground of the way is looked for up to this much above the sleepers, metres (over the highest it may be)
constexpr double Wayceiling{Wayabove + 1.0};
// no steeper than this between the samples of the ground (a wall, a cliff, a ditch with steep sides), rise to run
constexpr double Wayslope{0.7};
// the body leans up and down the slope by the ground under its hooves, this far before and behind its middle, metres
constexpr double Halfbody{0.52};
// at most this much, degrees
constexpr double Maxpitch{30.0};
// and follows the slope this fast (a share of the difference a second), not jerking at the bends of the ground
constexpr double Pitchrate{8.0};
// where there's no such ground at the place, the next deer is looked for this much farther, metres
constexpr double Retrydistance{200.0};
// the track at the place: plain (no switch) from the train to this much past the place, metres
constexpr double Clearpast{100.0};
// no deer this near a platform (the reach of its model added): an instance of a model with peron in its path (peronowe/...), metres
constexpr double Platformrange{100.0};
// the platforms are looked for among the instances placed this near, metres (the longest platform model, 400 m, by its middle)
constexpr double Platformsearch{350.0};
// nor where the ground beside the track, this far from its axis, rises this much over the sleepers (a platform of the terrain)
constexpr std::array<double, 2> Platformside{2.5, 4.0};
constexpr double Platformrise{0.45};
// the train past the deer: it came this close, and is this much farther away now, metres
constexpr double Passedclose{300.0};
constexpr double Passedmargin{200.0};

double fraction(double const Value)
{
	return Value - std::floor(Value);
}

// the integral of smoothstep((T - A) / (B - A)) from minus infinity to T
double ramp_integral(double const T, double const A, double const B)
{
	if (T <= A)
	{
		return 0.0;
	}
	if (T >= B)
	{
		return (B - A) * 0.5 + (T - B);
	}
	auto const x{(T - A) / (B - A)};
	return (B - A) * (x * x * x - 0.5 * x * x * x * x);
}

// metres covered in the flight Time seconds after its start
double flight_way(double const Time)
{
	return Flightspeed * (ramp_integral(Time, Flight0, Flight1) - ramp_integral(Time, Flight2, Flight3));
}

// the height of the triangle at (X, Z), false when the point isn't in it
bool triangle_height(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, double const X, double const Z, double &Height)
{
	auto const d{(B.z - C.z) * (A.x - C.x) + (C.x - B.x) * (A.z - C.z)};
	if (std::abs(d) < 1e-9)
	{
		return false;
	}
	auto const a{((B.z - C.z) * (X - C.x) + (C.x - B.x) * (Z - C.z)) / d};
	auto const b{((C.z - A.z) * (X - C.x) + (A.x - C.x) * (Z - C.z)) / d};
	auto const c{1.0 - a - b};
	if ((a < 0.0) || (b < 0.0) || (c < 0.0))
	{
		return false;
	}
	Height = a * A.y + b * B.y + c * C.y;
	return true;
}

// a shape of water: its material named so (water, woda), or with the shader of water
bool is_water(scene::shape_node const &Shape)
{
	if (GfxRenderer == nullptr)
	{
		return false;
	}
	auto const *material{GfxRenderer->Material(Shape.data().material)};
	if (material == nullptr)
	{
		return false;
	}
	return scene::shape_blocks::WaterMaterial(material->GetName());
}

// what's looked for under a point: its place, the highest ground found so far
struct ground_probe
{
	glm::dvec3 point{0.0};
	double ceiling{0.0};
	bool found{false};
	double height{0.0};
	bool water{false}; // the highest surface found is water
	bool shape_water{false}; // of the shape looked through

	// a surface of the height (in the plan) under the point
	void surface(double const Height, bool const Water)
	{
		if ((Height <= ceiling) && ((false == found) || (Height > height)))
		{
			found = true;
			height = Height;
			water = Water;
		}
	}

	void triangle(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C)
	{
		if (double y{0.0}; triangle_height(A, B, C, point.x, point.z, y) && (y <= ceiling) && ((false == found) || (y > height)))
		{
			found = true;
			height = y;
			water = shape_water;
		}
	}

	void geometry(gfx::vertex_array const &Vertices, gfx::index_array const &Indices, glm::dvec3 const &Origin)
	{
		auto const vertex{[&Vertices, &Origin](std::size_t const Index) { return world_geometry::plan_point(Origin + glm::dvec3{Vertices[Index].position}); }};
		if (Indices.empty())
		{
			for (std::size_t index = 0; index + 2 < Vertices.size(); index += 3)
			{
				triangle(vertex(index), vertex(index + 1), vertex(index + 2));
			}
			return;
		}
		for (std::size_t index = 0; index + 2 < Indices.size(); index += 3)
		{
			triangle(vertex(Indices[index]), vertex(Indices[index + 1]), vertex(Indices[index + 2]));
		}
	}

	// a shape of the ground of the logic of a section (world.terrain), in the numbers of an uploaded shape whatever was drawn
	void storedShape(scene::shape_blocks::GroundShape const &Shape)
	{
		if (auto const centre{world_geometry::plan_point(Shape.origin + glm::dvec3{0.5f * (Shape.lowest + Shape.highest)})};
		    glm::length(glm::dvec2{centre.x - point.x, centre.z - point.z}) > 0.5 * glm::length(glm::dvec3{Shape.highest - Shape.lowest}) + 1.0)
		{
			return;
		}
		shape_water = Shape.water;
		auto const vertex{[&Shape](gfx::basic_index const Index) { return world_geometry::plan_point(Shape.Point(Index)); }};
		for (std::size_t index = 0; index + 2 < Shape.indices.size(); index += 3)
		{
			triangle(vertex(Shape.indices[index]), vertex(Shape.indices[index + 1]), vertex(Shape.indices[index + 2]));
		}
	}

	void shape(scene::shape_node const &Shape)
	{
		if (Shape.Restored())
		{
			// made of the cache of the shapes, whose ground of the logic stands for it (storedShape())
			return;
		}
		auto const &data{Shape.data()};
		if (auto const centre{world_geometry::plan_point(glm::dvec3{data.area.center})}; (data.area.radius >= 0.f) && (glm::length(glm::dvec2{centre.x - point.x, centre.z - point.z}) > data.area.radius))
		{
			return;
		}
		shape_water = is_water(Shape);
		if (false == data.vertices.empty())
		{
			auto const vertex{[&data](std::size_t const Index) { return world_geometry::plan_point(glm::dvec3{data.vertices[Index].position}); }};
			for (std::size_t index = 0; index + 2 < data.vertices.size(); index += 3)
			{
				triangle(vertex(index), vertex(index + 1), vertex(index + 2));
			}
			return;
		}
		// uploaded, the renderer keeps the geometry relative to the origin of the shape
		if ((GfxRenderer == nullptr) || ((data.geometry.bank == 0) && (data.geometry.chunk == 0)))
		{
			return;
		}
		geometry(GfxRenderer->Vertices(data.geometry), GfxRenderer->Indices(data.geometry), data.origin);
	}
};

// the point (X, Z) within the outline (x, z)
bool inside(std::vector<glm::dvec2> const &Outline, double const X, double const Z)
{
	auto result{false};
	auto const *previous{&Outline.back()};
	for (auto const &current : Outline)
	{
		if (((current.y > Z) != (previous->y > Z)) && (X < (previous->x - current.x) * (Z - current.y) / (previous->y - current.y) + current.x))
		{
			result = !result;
		}
		previous = &current;
	}
	return result;
}

// the heightmap terrain under the point of the plan, and its bodies of water, as the ground. the chunk there is read from its file
// if it isn't in memory yet: the deer are put far ahead of the camera, where the terrain isn't loaded for drawing. the terrain is
// kept in the axes of the scenery: on a scenery put onto a body the point is located in them, and the heights found there are
// taken back into the plan; on the plane the plan is the scenery
void heightmap_ground(glm::dvec3 const &Point, ground_probe &Probe)
{
	auto const *placement{world_geometry::current_scenery_placement()};
	auto const scenery{placement != nullptr ? placement->locate(world_geometry::plan_world_point(Point)) : Point};
	auto const plan_height{[placement, &scenery](double const Height) {
		return placement != nullptr ? world_geometry::plan_point(placement->place(glm::dvec3{scenery.x, Height, scenery.z})).y : Height;
	}};
	if ((false == EditorTerrain.active()) || (EditorTerrain.chunk(heightmap::chunk_at(scenery.x, scenery.z), true) == nullptr))
	{
		return;
	}
	if (double y{0.0}; EditorTerrain.height_at(scenery.x, scenery.z, y))
	{
		Probe.surface(plan_height(y), false);
	}
	for (auto const &water : EditorTerrain.manifest().water)
	{
		if ((water.outline.size() >= 3) && inside(water.outline, scenery.x, scenery.z))
		{
			Probe.surface(plan_height(water.level_near({scenery.x, scenery.z})), true);
		}
	}
}

// the ground of the scenery (its shapes and the heightmap terrain) under a point
struct ground
{
	bool found{false}; // none: the ground of terrain models, or none loaded
	double height{0.0};
	bool water{false};
};

// the ground under the point, not higher than Ceiling. the deer go about in the plan (world_geometry::plan_point): the world itself
// on the plane, the tangent plane at the zero of the scenery on a curved body; the point, the ceiling and the height are in it
ground ground_at(glm::dvec3 const &Point, double const Ceiling)
{
	ground result;
	if (simulation::Region == nullptr)
	{
		return result;
	}
	ground_probe probe;
	probe.point = Point;
	probe.ceiling = Ceiling;
	for (auto *section : simulation::Region->sections(world_geometry::plan_world_point(Point), 1.f))
	{
		// the geometry the region file keeps for the section, if it waits there, so the ground doesn't depend on what was drawn
		section->load_region_blocks();
		if (auto const *stored{section->StoredGround()}; stored != nullptr)
		{
			for (auto const &shape : *stored)
			{
				probe.storedShape(shape);
			}
		}
		for (auto const &shape : section->m_shapes)
		{
			probe.shape(shape);
		}
		for (auto const &cell : section->m_cells)
		{
			if (auto const centre{world_geometry::plan_point(glm::dvec3{cell.m_area.center})}; glm::length(glm::dvec2{centre.x - Point.x, centre.z - Point.z}) > cell.m_area.radius)
			{
				continue;
			}
			for (auto const &shape : cell.m_shapesopaque)
			{
				probe.shape(shape);
			}
			for (auto const &shape : cell.m_shapestranslucent)
			{
				probe.shape(shape);
			}
		}
	}
	heightmap_ground(Point, probe);
	result.found = probe.found;
	result.height = probe.height;
	result.water = probe.water;
	return result;
}

// a place on a path: the point of its axis and the way along it, level, of length 1; in the plan
struct path_place
{
	glm::dvec3 position{0.0};
	glm::dvec3 forward{0.0, 0.0, 1.0};
	TTrack const *track{nullptr}; // the path the place is on
};

// the place Distance from Track at Offset along it, going the way of Direction (1 towards its end, -1 towards its start), through the
// connected paths. false where the paths end earlier, or reach a crossing of roads or a switch (Switches: through the switches the
// way they're set, for what's there only for a moment)
bool path_ahead(TTrack const *Track, double Offset, double Direction, double Distance, path_place &Place, bool const Switches = false)
{
	auto const *track{Track};
	auto left{Distance};
	// as far as a train could go; a loop of paths ends it as well
	int step{0};
	while ((step < 10000) && (track != nullptr))
	{
		auto const length{track->Length()};
		if (auto const room{Direction > 0.0 ? length - Offset : Offset}; left > room)
		{
			left -= room;
			track = track->Connected(Direction > 0.0 ? 1 : -1, Direction);
			if ((track == nullptr) || ((track->eType != tt_Normal) && ((false == Switches) || (track->eType != tt_Switch))))
			{
				// the end, a crossing of roads, or a switch: the way may go elsewhere by the time the train gets there
				return false;
			}
			Offset = (Direction > 0.0 ? 0.0 : track->Length());
			++step;
			continue;
		}
		auto const segment{track->CurrentSegment()};
		if (segment == nullptr)
		{
			return false;
		}
		auto const at{std::clamp(Offset + Direction * left, 0.0, length)};
		glm::vec3 rotation;
		segment->RaPositionGet(at, Place.position, rotation);
		// the way of the path from two points about the place
		glm::dvec3 behind;
		glm::dvec3 ahead;
		segment->RaPositionGet(std::clamp(at - 0.5, 0.0, length), behind, rotation);
		segment->RaPositionGet(std::clamp(at + 0.5, 0.0, length), ahead, rotation);
		Place.position = world_geometry::plan_point(Place.position);
		auto way{world_geometry::plan_vector(ahead - behind) * Direction};
		way.y = 0.0;
		if (glm::length(way) < 1e-6)
		{
			return false;
		}
		Place.forward = glm::normalize(way);
		// on the sleepers, below the heads of the rails
		Place.position.y -= track->rail_height();
		Place.track = track;
		return true;
	}
	return false;
}

// the way ahead of the train to Distance and Clearpast past it plain track (straight or curved, no switch): Place the place
bool plain_way(TTrack const *Track, double const Offset, double const Direction, double const Distance, path_place &Place)
{
	if ((Track == nullptr) || (Track->eType != tt_Normal))
	{
		return false;
	}
	path_place past;
	return path_ahead(Track, Offset, Direction, Distance + Clearpast, past) && path_ahead(Track, Offset, Direction, Distance, Place);
}

// a model of a platform or of what stands on one: peron in the name of its file or of its folder (peronowe/)
bool platform_model(TAnimModel const &Instance)
{
	auto const *model{Instance.Model()};
	if (model == nullptr)
	{
		return false;
	}
	auto name{model->NameGet()};
	std::ranges::transform(name, name.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return name.find("peron") != std::string::npos;
}

// a platform model in the cell near the Position, what it is; empty for none
std::string platformInCell(scene::basic_cell const &Cell, glm::dvec3 const &Position)
{
	if (glm::length(Cell.m_area.center - Position) > Cell.m_area.radius + Platformsearch)
	{
		return {};
	}
	// a long platform (a model of 400 m) is placed by its middle: the reach of the model counts as well
	auto const nearby{[&Position](TAnimModel *Instance) {
		return (Instance != nullptr) && (glm::length(Instance->location() - Position) < Platformrange + Instance->radius()) &&
			   platform_model(*Instance);
	}};
	for (auto const *instances : {&Cell.m_instancesopaque, &Cell.m_instancetranslucent})
	{
		if (auto const found{std::ranges::find_if(*instances, nearby)}; found != instances->end())
		{
			return std::format("platform model {}", (*found)->Model()->NameGet());
		}
	}
	return {};
}

// a platform about the place: a model of one near it, or the ground beside the track raised to its height. what was found, empty for none
std::string near_platform(path_place const &Place)
{
	// the scenery is looked through in the world
	auto const position{world_geometry::plan_world_point(Place.position)};
	for (auto const *section : simulation::Region->sections(position, static_cast<float>(Platformsearch)))
	{
		for (auto const &cell : section->m_cells)
		{
			if (auto const found{platformInCell(cell, position)}; false == found.empty())
			{
				return found;
			}
		}
	}
	glm::dvec3 const across{Place.forward.z, 0.0, -Place.forward.x};
	for (auto const side : {-1.0, 1.0})
	{
		for (auto const distance : Platformside)
		{
			auto const here{ground_at(Place.position + across * (side * distance), Place.position.y + Groundceiling)};
			if (here.found && (here.height > Place.position.y + Platformrise))
			{
				return std::format("platform of the terrain {:.2f} m high {:.1f} m aside", here.height - Place.position.y, side * distance);
			}
		}
	}
	return {};
}

// the clip of the flight which looks the nearest to Towards (from the deer to the train) for a deer looking along Heading
int look_clip(glm::dvec3 const &Heading, glm::dvec3 const &Towards)
{
	// the left of a heading h is (h.z, 0, -h.x)
	auto const left{Towards.x * Heading.z - Towards.z * Heading.x};
	auto const ahead{Towards.x * Heading.x + Towards.z * Heading.z};
	auto const angle{std::atan2(left, ahead) * 180.0 / std::numbers::pi};
	auto const nearest{std::ranges::min_element(Looks, {}, [angle](double const Look) { return std::abs(Look - angle); })};
	return static_cast<int>(std::distance(Looks.begin(), nearest));
}

// the yaw of an instance whose model looks along -z, to look along Heading, degrees (-180, 180]
double model_yaw(glm::dvec3 const &Heading)
{
	return std::atan2(-Heading.x, -Heading.z) * 180.0 / std::numbers::pi;
}

// the turn about the vertical (degrees) for an instance looking along Heading, which plays clip Clip of Animation so that it's at
// frame Frame at the time Time. the whole tenths of a degree come from the heading, the fraction of the tenth tells the shader the
// clip and the moment
float vat_turn(glm::dvec3 const &Heading, vat_clip const &Animation, int const Clip, double const Frame, double const Time)
{
	auto const phase{fraction((Frame - Time * Animation.fps) / Animation.frames)};
	auto const spin{(static_cast<double>(Clip) + 0.25 + 0.5 * phase) / static_cast<double>(Animation.clips)};
	return static_cast<float>((std::floor(model_yaw(Heading) * 10.0) + spin) / 10.0);
}

// a deer put in the scenery, not a part of it. Moving: the game moves it, so it's drawn on its own. Position in the world; on a
// scenery put onto a body the model gets the axes of the scenery at its zero, the axes of the plan its heading is in
TAnimModel *make_deer(vat_clip const &Animation, glm::dvec3 const &Position, float const Turn, float const Pitch, bool const Moving)
{
	auto const rangeMax{static_cast<int>(std::ceil(Global.deer_distance + 500.0))};
	auto const definition{std::format("node {} 0 none model 0 0 0 0 {}.t3d none endmodel", rangeMax, Animation.model)};
	auto *model{simulation::State.create_model(definition, "none", Position)};
	if (model == nullptr)
	{
		return nullptr;
	}
	// not a part of the scenery: no layer of it, not saved, not edited
	scene::Layers.count(model->layer(), scene::layer_item::model, -1);
	model->layer(null_handle);
	model->m_dirty = false;
	model->m_generated = true;
	model->m_animal = true;
	simulation::Region->erase(model);
	// leaning about its side, which keeps the turn the shader reads the clip from (the side axis stays level)
	model->Angles(glm::vec3{Pitch, Turn, 0.f});
	if (Moving || (Pitch != 0.f))
	{
		// out of the groups of the instances of its model, which keep their places, level
		model->draw_alone();
	}
	simulation::Region->insert(model);
	++scene::node_state_version;
	return model;
}

// the deer moved to another place
void move_deer(TAnimModel &Model, glm::dvec3 const &Position, float const Pitch)
{
	auto angles{Model.Angles()};
	if ((glm::length(Model.location() - Position) < 1e-4) && (std::abs(angles.x - Pitch) < 1e-3f))
	{
		return;
	}
	simulation::Region->erase(&Model);
	Model.location(Position);
	angles.x = Pitch;
	Model.Angles(angles);
	simulation::Region->insert(&Model);
}

void remove_deer(TAnimModel *Model)
{
	if (Model != nullptr)
	{
		simulation::State.delete_unreferenced_model(Model);
		++scene::node_state_version;
	}
}

// the deer goes on with another animation, at frame Frame of clip Clip at the time Time; where the model can't be made, as it was
void change_deer(TAnimModel *&Model, glm::dvec3 const &Heading, vat_clip const &Animation, int const Clip, double const Frame, double const Time, bool const Moving)
{
	auto *model{make_deer(Animation, Model->location(), vat_turn(Heading, Animation, Clip, Frame, Time), Model->Angles().x, Moving)};
	if (model == nullptr)
	{
		return;
	}
	remove_deer(Model);
	Model = model;
}

// the way a deer would run away from Start along Heading: true where it can run over all of it (no water, no wall or cliff, down an
// embankment or up a cutting no farther than Waybelow / Wayabove, no fence), Ground then the heights of the ground at equal steps along it
// (the first one Start); Reason why not otherwise
bool run_way(glm::dvec3 const &Start, glm::dvec3 const &Heading, std::array<double, Groundsamples> &Ground, std::string &Reason)
{
	Ground.front() = Start.y;
	auto const length{flight_way(Flighttime)};
	auto const spacing{length / static_cast<double>(Groundsamples - 1)};
	for (std::size_t sample = 1; sample < Groundsamples; ++sample)
	{
		auto const point{Start + Heading * (spacing * static_cast<double>(sample))};
		auto const here{ground_at(point, Start.y + Wayceiling)};
		if (false == here.found)
		{
			Reason = std::format("no ground at {:.1f} m", glm::length(point - Start));
			return false;
		}
		if (here.water || (here.height < Start.y - Waybelow) || (here.height > Start.y + Wayabove))
		{
			Reason = std::format("{} at {:.1f} m, {:.2f} m from the sleepers", here.water ? "water" : "ground", glm::length(point - Start), here.height - Start.y);
			return false;
		}
		if (std::abs(here.height - Ground[sample - 1]) > Wayslope * spacing)
		{
			Reason = std::format("a step of {:.2f} m at {:.1f} m", here.height - Ground[sample - 1], glm::length(point - Start));
			return false;
		}
		Ground[sample] = here.height;
	}
	if (auto const fence{animal_fences::Find(std::array{Start, Start + Heading * length})}; false == fence.empty())
	{
		Reason = std::format("a fence {}", fence);
		return false;
	}
	return true;
}

// the height of the ground Way metres along the way of a deer (Ground, Length long), the ends held beyond it
double way_height(std::array<double, Groundsamples> const &Ground, double const Way, double const Length)
{
	auto const step{std::clamp(Way / Length, 0.0, 1.0) * static_cast<double>(Groundsamples - 1)};
	auto const sample{std::min(static_cast<std::size_t>(step), Groundsamples - 2)};
	return std::lerp(Ground[sample], Ground[sample + 1], step - static_cast<double>(sample));
}

// ---------------------------------------------------------------- the wild boars
// the animations (shader vat with vat_random -1, as the deer), made by dzik_anim.py; the numbers below are the ones it bakes with
// rooting, 8 s: the snout pushed into the ground and tossed, the head raised about 4.7-6.4 s
constexpr vat_clip Rooting{"animals/dzik_ryje", 20.0, 160.0, 1, true};
// startled: from the moments k * Boarwindow of the rooting (clip k) to the alarm, in Boarstartle; two more frames hold the end
constexpr vat_clip Boarstartle{"animals/dzik_zryw", 30.0, 15.0, 16, true};
// the start: looks at the train (clip k: the head turned by Boarlooks[k] degrees, to the left when more than 0), treads on the spot
// while the game turns the model along the track (Turn0-Turn1) and sets off at a gallop (Gallop0-Gallop1), in Starttime; ends in the
// phase 0 of the gallop. two more frames hold the end
constexpr vat_clip Boarstart{"animals/dzik_start", 30.0, 51.0, 6, true};
constexpr std::array<double, 6> Boarlooks{50.0, 80.0, 110.0, -50.0, -80.0, -110.0};
// the gallop, two strides of Stride seconds over and over, Boarspeed m/s
constexpr vat_clip Boargallop{"animals/dzik_galop", 30.0, 15.0, 1, true};
// slowing down from the phase 0 of the gallop (Brake0-Brake1), stops and roots from the moment Rootafter, in Stoptime
constexpr vat_clip Boarstop{"animals/dzik_stop", 30.0, 63.0, 1, true};
// a boar has a model of each of its animations, in the order of simulation::deer_herd::boar_clip
constexpr std::array<vat_clip const *, 5> Boarmodels{&Rooting, &Boarstartle, &Boarstart, &Boargallop, &Boarstop};
constexpr double Boarwindow{0.5};
constexpr double Boarstartletime{0.4};
constexpr double Starttime{1.6};
constexpr double Turn0{0.40};
constexpr double Turn1{0.85};
constexpr double Gallop0{0.85};
constexpr double Gallop1{1.30};
constexpr double Boarspeed{8.0};
constexpr double Stride{0.25};
constexpr double Brake0{0.05};
constexpr double Brake1{0.85};
constexpr double Stoptime{2.0};
constexpr double Rootafter{0.3};
// the reaction of each boar of the herd after the one of the herd, seconds at random
constexpr double Boardelay0{0.05};
constexpr double Boardelay1{0.35};
// they root in the middle of the track: along it from the place of the herd up to Herdlength metres, across up to Herdwidth from its
// axis, no nearer each other than Boargap
constexpr double Herdlength{7.0};
constexpr double Herdwidth{1.3};
constexpr double Boargap{1.1};
// each veers off the track when the front of the train is this many seconds of its speed over theirs behind it (Veermin metres at
// least), or after Runalong metres along the track
constexpr double Veertime{1.8};
constexpr double Veermin{14.0};
constexpr double Runalong{80.0};
// the veer: turns by Veerangle degrees in Veerturn seconds, gallops Afterveer seconds more and slows down from the next stride
constexpr double Veerangle{65.0};
constexpr double Veerturn{0.9};
constexpr double Afterveer{1.2};
// places of the way off the track, seconds apart, and the ground under them looked for every Veersample of them
constexpr double Veerstep{0.05};
constexpr int Veersample{6};
// with no way off the track the boar looks for one again this much later, seconds, and goes when the train is this near, metres
constexpr double Veerretry{0.3};
constexpr double Boarhit{6.0};
// the body leans with the ground under its hooves, this far before and behind its middle, metres
constexpr double Boarhalf{0.35};

double start_way(double const Time)
{
	return Boarspeed * ramp_integral(Time, Gallop0, Gallop1);
}

double stop_way(double const Time)
{
	return Boarspeed * (Time - ramp_integral(Time, Brake0, Brake1));
}

double stop_speed(double const Time)
{
	auto const x{std::clamp((Time - Brake0) / (Brake1 - Brake0), 0.0, 1.0)};
	return Boarspeed * (1.0 - x * x * (3.0 - 2.0 * x));
}

double smoothstep5(double const X)
{
	auto const x{std::clamp(X, 0.0, 1.0)};
	return x * x * x * (x * (6.0 * x - 15.0) + 10.0);
}

// the clip of Looks which looks the nearest to Towards for an animal looking along Heading
template <std::size_t N> int look_index(glm::dvec3 const &Heading, glm::dvec3 const &Towards, std::array<double, N> const &Clips)
{
	auto const left{Towards.x * Heading.z - Towards.z * Heading.x};
	auto const ahead{Towards.x * Heading.x + Towards.z * Heading.z};
	auto const angle{std::atan2(left, ahead) * 180.0 / std::numbers::pi};
	auto const nearest{std::ranges::min_element(Clips, {}, [angle](double const Look) { return std::abs(Look - angle); })};
	return static_cast<int>(std::distance(Clips.begin(), nearest));
}

// the left of a heading
glm::dvec3 left_of(glm::dvec3 const &Heading)
{
	return {Heading.z, 0.0, -Heading.x};
}

// Heading turned by Angle degrees about the vertical, to the left when more than 0
glm::dvec3 turned(glm::dvec3 const &Heading, double const Angle)
{
	auto const a{Angle * std::numbers::pi / 180.0};
	return glm::normalize(Heading * std::cos(a) + left_of(Heading) * std::sin(a));
}

// the angle from Heading to Other, degrees (-180, 180], more than 0 to the left
double angle_to(glm::dvec3 const &Heading, glm::dvec3 const &Other)
{
	return std::atan2(glm::dot(Other, left_of(Heading)), glm::dot(Other, Heading)) * 180.0 / std::numbers::pi;
}

// the boar moved and turned: at Position (in the plan), with the turn telling where it looks and what it plays (vat_turn())
void move_boar(TAnimModel &Model, glm::dvec3 const &Position, float const Turn, float const Pitch)
{
	auto const location{world_geometry::plan_world_point(Position)};
	auto angles{Model.Angles()};
	if ((glm::length(Model.location() - location) < 1e-4) && (std::abs(angles.x - Pitch) < 1e-3f) && (std::abs(angles.y - Turn) < 1e-5f))
	{
		return;
	}
	simulation::Region->erase(&Model);
	Model.location(location);
	angles.x = Pitch;
	angles.y = Turn;
	Model.Angles(angles);
	simulation::Region->insert(&Model);
}

// where a boar is, in the plan
glm::dvec3 boar_at(TAnimModel const &Model)
{
	return world_geometry::plan_point(Model.location());
}

// the place of a boar Along metres ahead of the place of the herd along its path, Aside metres to the left of it; false where the
// path doesn't reach that far (a switch, a crossing of roads, its end)
bool boar_place(TTrack const *Track, double const Offset, double const Direction, double const Along, double const Aside, path_place &Place)
{
	if (false == path_ahead(Track, Offset, Direction, std::max(0.0, Along), Place))
	{
		return false;
	}
	Place.position += left_of(Place.forward) * Aside;
	return true;
}

// the nearest coupler of the train of Vehicle to Point
glm::dvec3 train_front(TDynamicObject const &Vehicle, glm::dvec3 const &Point)
{
	// the vehicles coupled with it, either way, as the consist goes (Prev() and Next() follow the way each vehicle is turned); a
	// train standing near but not coupled isn't one of them. a consist closed in a loop ends where the walk comes back
	std::vector cars{&Vehicle};
	for (auto const *car{Vehicle.Prev()}; (car != nullptr) && (car != &Vehicle); car = car->Prev())
	{
		cars.emplace_back(car);
	}
	for (auto const *car{Vehicle.Next()}; (car != nullptr) && (car != &Vehicle); car = car->Next())
	{
		cars.emplace_back(car);
	}
	auto best{Vehicle.HeadPosition()};
	auto bestdistance{glm::length(best - Point)};
	for (auto const *car : cars)
	{
		for (auto const end : {VehicleEnd::front, VehicleEnd::rear})
		{
			auto const coupler{car->CouplerPosition(end)};
			if (auto const distance{glm::length(coupler - Point)}; distance < bestdistance)
			{
				best = coupler;
				bestdistance = distance;
			}
		}
	}
	return best;
}

// the height of the top of the bed of Track (its ballast) Distance metres from its axis, the top at Top: flat as far as the rails
// and the bed beside them, then down its slope; none farther out (the ground of the scenery there)
std::optional<double> bed_height(TTrack const &Track, double const Distance, double const Top)
{
	auto const flat{0.5 * std::abs(Track.fTrackWidth) + std::abs(Track.fTexWidth)};
	if (Distance <= flat)
	{
		return Top;
	}
	auto const slope{std::abs(Track.fTexSlope)};
	if ((Track.fTexHeight1 <= 0.f) || (slope <= 0.0) || (Distance > flat + slope))
	{
		return std::nullopt;
	}
	return Top - Track.fTexHeight1 * (Distance - flat) / slope;
}

// the height of the bed of Track under Point, on the way of a boar from Start (Aside metres to the left of the axis of the track
// there) with Across to its left; none off the bed
std::optional<double> bed_under(TTrack const &Track, double const Aside, glm::dvec3 const &Start, glm::dvec3 const &Across, glm::dvec3 const &Point)
{
	return bed_height(Track, std::abs(Aside + glm::dot(Point - Start, Across)), Start.y);
}

// the models of the animals, read before any is needed
constexpr std::array<vat_clip const *, 8> Animals{&Grazing, &Startle, &Flight, &Rooting, &Boarstartle, &Boarstart, &Boargallop, &Boarstop};

// walks Distance on along the connected paths from the place given by a path, an offset along it and a direction, like path_ahead()
// does; false where they end earlier
bool walk_on(TTrack *&Track, double &Offset, double &Direction, double const Distance)
{
	auto left{Distance};
	for (int step = 0; step < 10000; ++step)
	{
		if (Track == nullptr)
		{
			return true;
		}
		auto const room{Direction > 0.0 ? Track->Length() - Offset : Offset};
		if (left <= room)
		{
			Offset += Direction * left;
			return true;
		}
		left -= room;
		Track = Track->Connected(Direction > 0.0 ? 1 : -1, Direction);
		if (Track == nullptr)
		{
			return false;
		}
		Offset = (Direction > 0.0 ? 0.0 : Track->Length());
	}
	return true;
}

// the side (1 left, -1 right) with ground to run over across the track at the place, First tried first; none where there's no such,
// with the reasons told. Farther: other places along the track, the fences beside which count as well
std::optional<double> side_to_run(path_place const &Place, std::span<path_place const> const Farther, double const First, std::string &Reasons)
{
	auto const length{flight_way(Flighttime)};
	for (auto const side : {First, -First})
	{
		auto const heading{left_of(Place.forward) * side};
		std::array<double, Groundsamples> ground;
		std::string reason;
		if (run_way(Place.position, heading, ground, reason))
		{
			if (auto const fenced{[side, length](path_place const &There) {
				    return false == animal_fences::Find(std::array{There.position, There.position + left_of(There.forward) * (side * length)}).empty();
			    }};
			    std::ranges::none_of(Farther, fenced))
			{
				return side;
			}
			reason = "a fence farther along the track";
		}
		Reasons += (Reasons.empty() ? "" : "; ") + reason;
	}
	return std::nullopt;
}

// whether a fence stands in the way of a veer going through the Places
bool fence_in_veer(std::span<glm::dvec3 const> const Places)
{
	std::vector<glm::dvec3> path;
	for (std::size_t i = 0; i < Places.size(); i += Veersample)
	{
		path.emplace_back(Places[i]);
	}
	path.emplace_back(Places.back());
	return false == animal_fences::Find(path).empty();
}

} // namespace

simulation::deer_herd &simulation::Deer()
{
	static simulation::deer_herd instance;
	return instance;
}

bool animals::PathAhead(TTrack const *Track, double const Offset, double const Direction, double const Distance, Place &Result)
{
	path_place place;
	if (false == path_ahead(Track, Offset, Direction, Distance, place, true))
	{
		return false;
	}
	Result.position = place.position;
	Result.forward = place.forward;
	return true;
}

float animals::VatTurn(glm::dvec3 const &Heading, Clip const &Animation, int const Index, double const Frame, double const Time)
{
	return vat_turn(Heading, vat_clip{Animation.model, Animation.fps, Animation.frames, Animation.clips}, Index, Frame, Time);
}

TAnimModel *animals::MakeModel(Clip const &Animation, glm::dvec3 const &Position, float const Turn, float const Pitch, bool const Moving)
{
	return make_deer(vat_clip{Animation.model, Animation.fps, Animation.frames, Animation.clips}, Position, Turn, Pitch, Moving);
}

void simulation::deer_herd::remove_all()
{
	for (auto const &animal : m_deer)
	{
		remove_deer(animal.model);
	}
	for (auto &herd : m_herds)
	{
		for (auto &animal : herd.boars)
		{
			removeBoar(animal);
		}
	}
	m_deer.clear();
	m_herds.clear();
	m_travelled = 0.0;
}

void simulation::deer_herd::update(double const Deltatime)
{
	if (m_region != simulation::Region)
	{
		// another scenery: the animals went with the one they were put in
		m_deer.clear();
		m_herds.clear();
		m_travelled = 0.0;
		m_region = simulation::Region;
	}
	auto const *vehicle{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	if ((false == Global.deer) || (vehicle == nullptr) || (simulation::Region == nullptr))
	{
		remove_all();
		return;
	}
	if (false == m_preloaded)
	{
		preload();
	}
	auto const *mover{vehicle->physics};
	m_travelled += std::abs(mover->V()) * Deltatime;
	if ((Global.deer_interval > 0.0) && (m_travelled >= Global.deer_interval))
	{
		m_travelled = 0.0;
		if (LocalRandom(0.0, 1.0) < Global.deer_chance && false == spawn_any(*vehicle))
		{
			// no ground to run over, a switch or a platform there: soon again
			m_travelled = std::max(0.0, Global.deer_interval - Retrydistance);
		}
	}
	auto const train{vehicle->GetPosition()};
	auto const speed{std::abs(mover->V())};
	auto const horn{(mover->WarningSignal() & 7) != 0};
	auto const now{Timer::GetTime()};
	std::erase_if(m_deer, [this, &train, speed, horn, now](deer &Animal) { return tend(Animal, train, speed, horn, now); });
	std::erase_if(m_herds, [this, vehicle, speed, horn, now](boar_herd &Herd) {
		// the front of the train: its coupler nearest to the herd
		glm::dvec3 middle{0.0};
		std::size_t count{0};
		for (auto const &animal : Herd.boars)
		{
			if (animal.model != nullptr)
			{
				middle += animal.model->location();
				++count;
			}
		}
		if (count == 0)
		{
			return true;
		}
		// the boars go about in the plan
		return tend(Herd, world_geometry::plan_point(train_front(*vehicle, middle / static_cast<double>(count))), speed, horn, now);
	});
}

bool simulation::deer_herd::tend(deer &Animal, glm::dvec3 const &trainPosition, double const Speed, bool const Horn, double const Now) const
{
	auto const distance{glm::length(Animal.model->location() - trainPosition)};
	Animal.closest = std::min(Animal.closest, distance);
	if (((Animal.closest < Passedclose) && (distance > Animal.closest + Passedmargin)) || (distance > Global.deer_distance + 1500.0))
	{
		// the train is past it, or went another way
		remove_deer(Animal.model);
		return true;
	}
	using enum deer_state;
	switch (Animal.state)
	{
	case grazing:
		// the train the time to get away from it (deer.reactiontime) off, or the horn: the faster the train, the sooner
		if ((Horn && (distance < Global.deer_hornrange)) || (distance < std::max(static_cast<double>(Global.deer_reactiondistance), Speed * Global.deer_reactiontime)))
		{
			alarm(Animal, trainPosition, Now);
		}
		break;
	case alarmed:
		if (Now >= Animal.time)
		{
			change_deer(Animal.model, Animal.heading, Startle, Animal.clip, Startframe, Animal.time, false);
			Animal.state = startled;
		}
		break;
	case startled:
		if (Now >= Animal.time + Startletime)
		{
			Animal.time += Startletime;
			change_deer(Animal.model, Animal.heading, Flight, Animal.look, Startframe, Animal.time, true);
			flee(Animal);
		}
		break;
	case fleeing:
		if (run(Animal, Now))
		{
			// grazing again, where it stopped, from the moment of the grazing the flight ends in
			Animal.frame = Grazeafter * Grazing.fps + Startframe;
			Animal.time += Flighttime;
			change_deer(Animal.model, Animal.heading, Grazing, 0, Animal.frame, Animal.time, false);
			Animal.state = resting;
		}
		break;
	default:
		break;
	}
	return false;
}

bool simulation::deer_herd::spawn(TDynamicObject const &Vehicle)
{
	// the end of the train the way it goes, or the cab occupied when it stands
	auto const *mover{Vehicle.physics};
	auto front{mover->V() > 0.1};
	if (std::abs(mover->V()) <= 0.1)
	{
		front = (mover->CabOccupied() >= 0);
	}
	auto const &axle{front ? Vehicle.Axle0 : Vehicle.Axle1};
	auto const direction{front ? axle.GetDirection() : -axle.GetDirection()};
	path_place place;
	if (false == plain_way(axle.GetTrack(), axle.GetTranslation(), direction, Global.deer_distance, place))
	{
		WriteLog("Deer not put: a switch, a crossing of roads or the end of the track ahead");
		return false;
	}
	if (auto const platform{near_platform(place)}; false == platform.empty())
	{
		WriteLog(std::format("Deer not put at {:.1f} {:.1f} {:.1f}: {}", place.position.x, place.position.y, place.position.z, platform));
		return false;
	}
	// across the path, a little askew, to the side with ground it can run away over (one picked at random first)
	deer animal;
	animal.start = place.position;
	auto const askew{LocalRandom(-25.0, 25.0) * std::numbers::pi / 180.0};
	auto const first{LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0};
	auto found{false};
	std::string reasons;
	for (auto const side : {first, -first})
	{
		glm::dvec3 const across{place.forward.z * side, 0.0, -place.forward.x * side};
		animal.heading = glm::normalize(across * std::cos(askew) + place.forward * std::sin(askew));
		std::string reason;
		if (run_way(animal.start, animal.heading, animal.ground, reason))
		{
			found = true;
			break;
		}
		reasons += (reasons.empty() ? "" : "; ") + reason;
	}
	if (false == found)
	{
		WriteLog(std::format("Deer not put at {:.1f} {:.1f} {:.1f}: {}", place.position.x, place.position.y, place.position.z, reasons));
		return false;
	}
	// grazing from a moment of its own
	animal.frame = LocalRandom(0.0, Grazing.frames);
	animal.time = Timer::GetTime();
	animal.model = make_deer(Grazing, world_geometry::plan_world_point(place.position), vat_turn(animal.heading, Grazing, 0, animal.frame, animal.time), 0.f, false);
	if (animal.model == nullptr)
	{
		return false;
	}
	WriteLog(std::format("Deer put at {:.1f} {:.1f} {:.1f}", place.position.x, place.position.y, place.position.z));
	m_deer.emplace_back(animal);
	return true;
}

void simulation::deer_herd::alarm(deer &Animal, glm::dvec3 const &trainPosition, double const Now) const
{
	// it starts from the moment of the grazing nearest ahead whose start it has (every Window seconds)
	auto const grazed{fraction((Animal.frame + (Now - Animal.time) * Grazing.fps) / Grazing.frames) * Grazing.frames / Grazing.fps};
	auto const length{Grazing.frames / Grazing.fps};
	auto const windows{static_cast<int>(std::lround(length / Window))};
	auto window{static_cast<int>(std::ceil(grazed / Window - 1e-6))};
	auto wait{static_cast<double>(window) * Window - grazed};
	window %= windows;
	Animal.clip = window;
	Animal.time = Now + std::max(0.0, wait);
	// it looks at the train
	Animal.look = look_clip(Animal.heading, world_geometry::plan_vector(trainPosition - Animal.model->location()));
	Animal.state = deer_state::alarmed;
}

void simulation::deer_herd::flee(deer &Animal) const
{
	// the ground along its way was looked at when it was put there
	Animal.state = deer_state::fleeing;
	Animal.start = world_geometry::plan_point(Animal.model->location());
	Animal.moved = Animal.time;
}

bool simulation::deer_herd::run(deer &Animal, double const Now) const
{
	auto const elapsed{std::clamp(Now - Animal.time, 0.0, Flighttime)};
	auto const way{flight_way(elapsed)};
	auto const length{flight_way(Flighttime)};
	auto position{Animal.start + Animal.heading * way};
	position.y = way_height(Animal.ground, way, length);
	// leaning with the ground under its hooves, up the slope ahead (the body faces along the heading)
	auto const rise{way_height(Animal.ground, way + Halfbody, length) - way_height(Animal.ground, way - Halfbody, length)};
	auto const slope{std::clamp(std::atan2(rise, 2.0 * Halfbody) * 180.0 / std::numbers::pi, -Maxpitch, Maxpitch)};
	Animal.pitch = std::lerp(Animal.pitch, slope, std::clamp((Now - Animal.moved) * Pitchrate, 0.0, 1.0));
	Animal.moved = Now;
	move_deer(*Animal.model, world_geometry::plan_world_point(position), static_cast<float>(Animal.pitch));
	return (Now - Animal.time >= Flighttime);
}

void simulation::deer_herd::preload()
{
	m_preloaded = true;
	m_boarsfound = true;
	for (auto const *animal : Animals)
	{
		auto const name{std::string{animal->model}};
		// a missing model of the deer is reported as when a deer of it was put; the boars are left out without theirs, quietly
		if (TModelsManager::GetModel(name + ".t3d", false, false == animal->wildboar) == nullptr)
		{
			if (animal->wildboar)
			{
				m_boarsfound = false;
			}
			continue;
		}
		if (GfxRenderer == nullptr)
		{
			continue;
		}
		// the material of the model (the same the model got) and all its textures made now, kept when far away
		auto const material{GfxRenderer->Fetch_Material(name, true)};
		if (material == null_handle)
		{
			continue;
		}
		for (auto const texture : GfxRenderer->Material(material)->GetAllTextures())
		{
			if (texture != null_handle)
			{
				GfxRenderer->Texture(texture).create(true);
			}
		}
	}
	WriteLog(m_boarsfound ? "Deer: models and textures of the animals read" : "Deer: models and textures of the animals read, no wild boars (their models aren't there)");
}

bool simulation::deer_herd::put_boar(boar_herd const &Herd, boar &Animal, glm::dvec3 const &Position, glm::dvec3 const &Forward, std::vector<glm::dvec2> &Taken, double const Now)
{
	for (int attempt = 0; attempt < 60; ++attempt)
	{
		Animal.along = LocalRandom(0.0, Herdlength);
		Animal.aside = LocalRandom(-Herdwidth, Herdwidth);
		if (std::ranges::none_of(Taken, [&Animal](glm::dvec2 const &Other) { return glm::length(Other - glm::dvec2{Animal.along, Animal.aside}) < Boargap; }))
		{
			break;
		}
	}
	Taken.emplace_back(Animal.along, Animal.aside);
	path_place at;
	if (false == boar_place(Herd.track, Herd.offset, Herd.direction, Animal.along, Animal.aside, at))
	{
		at.position = Position;
		at.forward = Forward;
	}
	Animal.heading = turned(at.forward, LocalRandom(-180.0, 180.0));
	Animal.rooted = Animal.heading;
	Animal.frame = LocalRandom(0.0, Rooting.frames);
	Animal.time = Now;
	return makeBoar(Animal, world_geometry::plan_world_point(at.position));
}

bool simulation::deer_herd::spawn_any(TDynamicObject const &Vehicle)
{
	auto const boars{m_boarsfound && (LocalRandom(0.0, 1.0) < 0.5)};
	return boars ? spawn_boars(Vehicle) : spawn(Vehicle);
}

bool simulation::deer_herd::spawn_boars(TDynamicObject const &Vehicle)
{
	auto const *mover{Vehicle.physics};
	auto front{mover->V() > 0.1};
	if (std::abs(mover->V()) <= 0.1)
	{
		front = (mover->CabOccupied() >= 0);
	}
	auto const &axle{front ? Vehicle.Axle0 : Vehicle.Axle1};
	auto const direction{front ? axle.GetDirection() : -axle.GetDirection()};
	path_place place;
	// plain track to where they root, the way they run along it (Runalong) and Clearpast past that
	if (false == plain_way(axle.GetTrack(), axle.GetTranslation(), direction, Global.deer_distance + Runalong, place) ||
		(false == plain_way(axle.GetTrack(), axle.GetTranslation(), direction, Global.deer_distance, place)))
	{
		WriteLog("Wild boars not put: a switch, a crossing of roads or the end of the track ahead");
		return false;
	}
	if (auto const platform{near_platform(place)}; false == platform.empty())
	{
		WriteLog(std::format("Wild boars not put at {:.1f} {:.1f} {:.1f}: {}", place.position.x, place.position.y, place.position.z, platform));
		return false;
	}
	// the place of the herd as a path, an offset along it and a direction: walked from the train like path_ahead() does
	boar_herd herd;
	herd.track = axle.GetTrack();
	herd.offset = axle.GetTranslation();
	herd.direction = direction;
	if (false == walk_on(herd.track, herd.offset, herd.direction, static_cast<double>(Global.deer_distance)))
	{
		return false;
	}
	// the side with ground to run over, across the track (one picked at random first), as for the deer
	auto const first{LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0};
	std::string reasons;
	// and no fence beside the track they run along before they leave it
	std::vector<path_place> farther;
	for (auto const share : {0.25, 0.5, 0.75, 1.0})
	{
		if (path_place at; boar_place(herd.track, herd.offset, herd.direction, share * Runalong, 0.0, at))
		{
			farther.emplace_back(at);
		}
	}
	auto const side{side_to_run(place, farther, first, reasons)};
	if (false == side.has_value())
	{
		WriteLog(std::format("Wild boars not put at {:.1f} {:.1f} {:.1f}: {}", place.position.x, place.position.y, place.position.z, reasons));
		return false;
	}
	herd.side = *side;
	// each its own place (not too near another), turn and moment of the rooting
	auto const now{Timer::GetTime()};
	std::vector<glm::dvec2> taken;
	for (auto &animal : herd.boars)
	{
		if (false == put_boar(herd, animal, place.position, place.forward, taken, now))
		{
			for (auto &other : herd.boars)
			{
				removeBoar(other);
			}
			return false;
		}
	}
	WriteLog(std::format("Wild boars put at {:.1f} {:.1f} {:.1f}", place.position.x, place.position.y, place.position.z));
	m_herds.emplace_back(std::move(herd));
	return true;
}

// the models of a rooting boar at Position (in the world): the one of the rooting shown, those of the other animations made too and
// kept out of the scenery till the boar plays them. all drawn on their own, as they move and lean; false where one can't be made
bool simulation::deer_herd::makeBoar(boar &Animal, glm::dvec3 const &Position)
{
	static_assert(Boarmodels.size() == Boarclips);
	auto const turn{vat_turn(Animal.heading, Rooting, 0, Animal.frame, Animal.time)};
	for (std::size_t kind = 0; kind < Boarmodels.size(); ++kind)
	{
		Animal.models[kind] = make_deer(*Boarmodels[kind], Position, turn, 0.f, true);
		if (Animal.models[kind] == nullptr)
		{
			return false;
		}
		if (kind > 0)
		{
			simulation::Region->erase(Animal.models[kind]);
		}
	}
	Animal.model = Animal.models.front();
	return true;
}

// the boar goes on with clip Clip of its animation Kind, at frame Frame at the time Time: its model of that animation, made with the
// herd, takes the place of the one shown. no model is made or deleted, so the renderer keeps the records of the other instances
void simulation::deer_herd::showBoar(boar &Animal, boar_clip const Kind, int const Clip, double const Frame, double const Time)
{
	auto *next{Animal.models[static_cast<std::size_t>(Kind)]};
	if ((next == nullptr) || (next == Animal.model) || (Animal.model == nullptr))
	{
		return;
	}
	auto const *animation{Boarmodels[static_cast<std::size_t>(Kind)]};
	simulation::Region->erase(Animal.model);
	next->location(Animal.model->location());
	next->Angles(glm::vec3{Animal.model->Angles().x, vat_turn(Animal.heading, *animation, Clip, Frame, Time), 0.f});
	simulation::Region->insert(next);
	Animal.model = next;
}

// the boar taken away, all its models
void simulation::deer_herd::removeBoar(boar &Animal)
{
	for (auto *&model : Animal.models)
	{
		remove_deer(model);
		model = nullptr;
	}
	Animal.model = nullptr;
}

// the herd takes fright, each boar a little later than another
void simulation::deer_herd::alarm_herd(boar_herd &Herd, glm::dvec3 const &Front, double const Now)
{
	Herd.alarmed = true;
	for (auto &animal : Herd.boars)
	{
		if (animal.model == nullptr)
		{
			continue;
		}
		// it starts from the moment of the rooting nearest ahead whose start it has (every Boarwindow seconds)
		auto const react{Now + LocalRandom(Boardelay0, Boardelay1)};
		auto const rooted{fraction((animal.frame + (react - animal.time) * Rooting.fps) / Rooting.frames) * Rooting.frames / Rooting.fps};
		auto const windows{static_cast<int>(std::lround(Rooting.frames / Rooting.fps / Boarwindow))};
		auto window{static_cast<int>(std::ceil(rooted / Boarwindow - 1e-6))};
		auto const wait{static_cast<double>(window) * Boarwindow - rooted};
		animal.clip = window % windows;
		animal.time = react + std::max(0.0, wait);
		animal.look = look_index(animal.heading, Front - boar_at(*animal.model), Boarlooks);
		animal.state = boar_state::alarmed;
	}
}

bool simulation::deer_herd::tend(boar_herd &Herd, glm::dvec3 const &Front, double const Speed, bool const Horn, double const Now) const
{
	Herd.planned = false;
	if (false == Herd.alarmed)
	{
		// the nearest of them hears the horn or sees the train close: all of them take fright, each a little later than another
		auto nearest{1e9};
		for (auto const &animal : Herd.boars)
		{
			if (animal.model != nullptr)
			{
				nearest = std::min(nearest, glm::length(boar_at(*animal.model) - Front));
			}
		}
		if ((Horn && (nearest < Global.deer_hornrange)) || (nearest < std::max(static_cast<double>(Global.deer_reactiondistance), Speed * Global.deer_reactiontime)))
		{
			alarm_herd(Herd, Front, Now);
		}
	}
	auto gone{true};
	for (auto &animal : Herd.boars)
	{
		if (animal.model == nullptr)
		{
			continue;
		}
		if (tend(Herd, animal, Front, Speed, Now))
		{
			removeBoar(animal);
			continue;
		}
		gone = false;
	}
	return gone;
}

bool simulation::deer_herd::along_track(boar_herd const &Herd, boar const &Animal, double const Way, glm::dvec3 &Position, glm::dvec3 &Forward, double &Slope)
{
	path_place at;
	if (false == boar_place(Herd.track, Herd.offset, Herd.direction, Animal.along + Way, Animal.aside, at))
	{
		return false;
	}
	Position = at.position;
	Forward = at.forward;
	path_place ahead;
	path_place behind;
	Slope = 0.0;
	if (boar_place(Herd.track, Herd.offset, Herd.direction, Animal.along + Way + Boarhalf, Animal.aside, ahead) &&
		boar_place(Herd.track, Herd.offset, Herd.direction, Animal.along + Way - Boarhalf, Animal.aside, behind))
	{
		Slope = std::clamp(std::atan2(ahead.position.y - behind.position.y, 2.0 * Boarhalf) * 180.0 / std::numbers::pi, -Maxpitch, Maxpitch);
	}
	return true;
}

float simulation::deer_herd::lean(boar &Animal, double const Slope, double const Now)
{
	Animal.pitch = std::lerp(Animal.pitch, Slope, std::clamp((Now - Animal.moved) * Pitchrate, 0.0, 1.0));
	Animal.moved = Now;
	return static_cast<float>(Animal.pitch);
}

void simulation::deer_herd::set_off(boar_herd const &Herd, boar &Animal, double const Now)
{
	auto const elapsed{std::min(Now - Animal.time, Starttime)};
	glm::dvec3 position;
	glm::dvec3 forward;
	double slope;
	if (false == along_track(Herd, Animal, start_way(elapsed), position, forward, slope))
	{
		position = boar_at(*Animal.model);
		forward = Animal.heading;
		slope = 0.0;
	}
	// the game turns it along the track, the shorter way, while it treads on the spot
	auto const turn{angle_to(Animal.rooted, forward)};
	Animal.heading = turned(Animal.rooted, turn * smoothstep5((elapsed - Turn0) / (Turn1 - Turn0)));
	move_boar(*Animal.model, position, vat_turn(Animal.heading, Boarstart, Animal.look, Startframe, Animal.time), lean(Animal, slope, Now));
	if (Now - Animal.time >= Starttime)
	{
		Animal.time += Starttime;
		Animal.start = start_way(Starttime);
		showBoar(Animal, boar_clip::gallop, 0, Startframe, Animal.time);
		Animal.state = boar_state::running;
	}
}

bool simulation::deer_herd::gallop(boar_herd &Herd, boar &Animal, double const Distance, double const Speed, double const Now) const
{
	auto const galloped{Now - Animal.time};
	auto const way{Animal.start + Boarspeed * galloped};
	glm::dvec3 position;
	glm::dvec3 forward;
	double slope;
	auto const onpath{along_track(Herd, Animal, way, position, forward, slope)};
	if (onpath)
	{
		Animal.heading = forward;
		move_boar(*Animal.model, position, vat_turn(Animal.heading, Boargallop, 0, Startframe, Animal.time), lean(Animal, slope, Now));
	}
	// off the track: the train near (by its speed over theirs), far enough along, or the track not plain any farther
	// one boar of the herd a frame looks for its way off the track, the others the next frames
	if (auto const gap{std::max(Veermin, (Speed - Boarspeed) * Veertime)}; ((Distance < gap) || (way > Runalong) || (false == onpath)) && (Now >= Animal.retry) && (false == Herd.planned))
	{
		Herd.planned = true;
		// the bed of the track it runs along now, which may be another path than the one the herd was put at
		path_place here;
		auto const *track{Herd.track};
		if (boar_place(Herd.track, Herd.offset, Herd.direction, Animal.along + way, Animal.aside, here) && (here.track != nullptr))
		{
			track = here.track;
		}
		if ((track != nullptr) && (plan_veer(*track, Animal, Herd.side, galloped) || plan_veer(*track, Animal, -Herd.side, galloped)))
		{
			Animal.time = Now;
			Animal.state = boar_state::veering;
		}
		else if (Distance < Boarhit)
		{
			// nowhere to go: gone before the train runs it over
			return true;
		}
		else
		{
			Animal.retry = Now + Veerretry;
		}
	}
	return false;
}

void simulation::deer_herd::veer_off(boar &Animal, double const Now)
{
	auto const elapsed{Now - Animal.time};
	auto const last{static_cast<double>(Animal.veer.places.size() - 1)};
	auto const step{std::clamp(elapsed / Veerstep, 0.0, last)};
	auto const index{std::min(static_cast<std::size_t>(step), Animal.veer.places.size() - 2)};
	auto const part{step - static_cast<double>(index)};
	auto const position{glm::mix(Animal.veer.places[index], Animal.veer.places[index + 1], part)};
	Animal.heading = glm::normalize(glm::mix(Animal.veer.headings[index], Animal.veer.headings[index + 1], part));
	// the lean by the ground under its hooves, Boarhalf before and behind it along the way
	auto const way{glm::mix(Animal.veer.metres[index], Animal.veer.metres[index + 1], part)};
	auto const height{[&Animal](double const Way) {
		auto const found{std::ranges::upper_bound(Animal.veer.metres, Way)};
		if (found == Animal.veer.metres.begin())
		{
			return Animal.veer.places.front().y;
		}
		if (found == Animal.veer.metres.end())
		{
			return Animal.veer.places.back().y;
		}
		auto const i{static_cast<std::size_t>(std::distance(Animal.veer.metres.begin(), found))};
		auto const span{Animal.veer.metres[i] - Animal.veer.metres[i - 1]};
		return std::lerp(Animal.veer.places[i - 1].y, Animal.veer.places[i].y, span > 1e-6 ? (Way - Animal.veer.metres[i - 1]) / span : 0.0);
	}};
	auto const slope{std::clamp(std::atan2(height(way + Boarhalf) - height(way - Boarhalf), 2.0 * Boarhalf) * 180.0 / std::numbers::pi, -Maxpitch, Maxpitch)};
	auto const pitch{lean(Animal, slope, Now)};
	if ((false == Animal.stopping) && (elapsed >= Animal.brake))
	{
		// slows down from the phase 0 of a stride
		Animal.stopping = true;
		showBoar(Animal, boar_clip::stop, 0, Startframe, Animal.time + Animal.brake);
	}
	if (Animal.stopping)
	{
		move_boar(*Animal.model, position, vat_turn(Animal.heading, Boarstop, 0, Startframe, Animal.time + Animal.brake), pitch);
	}
	else
	{
		move_boar(*Animal.model, position, vat_turn(Animal.heading, Boargallop, 0, Animal.frame, Animal.time), pitch);
	}
	if (elapsed >= Animal.brake + Stoptime)
	{
		// rooting again, where it stopped, from the moment of the rooting the stop ends in
		Animal.frame = Rootafter * Rooting.fps + Startframe;
		Animal.time += Animal.brake + Stoptime;
		showBoar(Animal, boar_clip::rooting, 0, Animal.frame, Animal.time);
		Animal.state = boar_state::resting;
	}
}

bool simulation::deer_herd::tend(boar_herd &Herd, boar &Animal, glm::dvec3 const &Front, double const Speed, double const Now) const
{
	auto const distance{glm::length(boar_at(*Animal.model) - Front)};
	Animal.closest = std::min(Animal.closest, distance);
	if (((Animal.closest < Passedclose) && (distance > Animal.closest + Passedmargin)) || (distance > Global.deer_distance + 1500.0))
	{
		// the train is past it, or went another way
		return true;
	}
	using enum boar_state;
	switch (Animal.state)
	{
	case alarmed:
		if (Now >= Animal.time)
		{
			showBoar(Animal, boar_clip::startle, Animal.clip, Startframe, Animal.time);
			Animal.state = startled;
		}
		break;
	case startled:
		if (Now >= Animal.time + Boarstartletime)
		{
			Animal.time += Boarstartletime;
			Animal.look = look_index(Animal.heading, Front - boar_at(*Animal.model), Boarlooks);
			showBoar(Animal, boar_clip::start, Animal.look, Startframe, Animal.time);
			Animal.moved = Now;
			Animal.state = starting;
		}
		break;
	case starting:
		set_off(Herd, Animal, Now);
		break;
	case running:
		return gallop(Herd, Animal, distance, Speed, Now);
	case veering:
		veer_off(Animal, Now);
		break;
	default:
		break;
	}
	return false;
}

bool simulation::deer_herd::plan_veer(TTrack const &Track, boar &Animal, double const Side, double const Gallop) const
{
	// the gallop goes on (its frame now, at the time 0 of the veer, kept in frame), it slows down from the phase 0 of the stride
	// after Veerturn + Afterveer
	Animal.frame = Gallop * Boargallop.fps + Startframe;
	auto const strides{std::ceil((Gallop + Veerturn + Afterveer) / Stride - 1e-6)};
	Animal.brake = strides * Stride - Gallop;
	auto const length{Animal.brake + Stoptime};
	auto const count{static_cast<std::size_t>(std::ceil(length / Veerstep)) + 1};
	Animal.veer.places.resize(count);
	Animal.veer.headings.resize(count);
	Animal.veer.metres.resize(count);
	auto position{boar_at(*Animal.model)};
	auto const start{position};
	auto const forward{Animal.heading};
	auto way{0.0};
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const time{static_cast<double>(i) * Veerstep};
		auto const heading{turned(forward, Side * Veerangle * smoothstep5(time / Veerturn))};
		if (i > 0)
		{
			auto const before{time - Veerstep};
			auto const ds{(time <= Animal.brake ? Boarspeed * Veerstep : stop_way(time - Animal.brake) - stop_way(std::max(0.0, before - Animal.brake)))};
			position += heading * ds;
			way += ds;
		}
		Animal.veer.places[i] = position;
		Animal.veer.headings[i] = heading;
		Animal.veer.metres[i] = way;
	}
	// the ground under it, every Veersample places (the heights between them along the way), as run_way() looks at it; on the
	// track bed (its top and its slopes, which the ground of the scenery doesn't have) the bed, or the ground where it's higher
	auto const across{left_of(forward)};
	auto previous{start.y};
	auto previousway{0.0};
	std::size_t sampled{0};
	for (std::size_t i = Veersample; i < count + Veersample; i += Veersample)
	{
		auto const at{std::min(i, count - 1)};
		auto const here{ground_at(Animal.veer.places[at], start.y + Wayceiling)};
		auto height{here.height};
		if (auto const onbed{bed_under(Track, Animal.aside, start, across, Animal.veer.places[at])}; onbed.has_value())
		{
			height = (here.found && (false == here.water)) ? std::max(*onbed, here.height) : *onbed;
		}
		else if ((false == here.found) || here.water || (here.height < start.y - Waybelow) || (here.height > start.y + Wayabove) ||
			(std::abs(here.height - previous) > Wayslope * std::max(0.5, Animal.veer.metres[at] - previousway)))
		{
			return false;
		}
		for (auto j = sampled + 1; j <= at; ++j)
		{
			auto const span{Animal.veer.metres[at] - previousway};
			Animal.veer.places[j].y = std::lerp(previous, height, span > 1e-6 ? (Animal.veer.metres[j] - previousway) / span : 1.0);
		}
		previous = height;
		previousway = Animal.veer.metres[at];
		sampled = at;
		if (at == count - 1)
		{
			break;
		}
	}
	// between the samples: never under the bed
	for (auto &place : Animal.veer.places)
	{
		if (auto const onbed{bed_under(Track, Animal.aside, start, across, place)}; onbed.has_value())
		{
			place.y = std::max(place.y, *onbed);
		}
	}
	Animal.stopping = false;
	return false == fence_in_veer(Animal.veer.places);
}
