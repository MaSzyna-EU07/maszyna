/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/powerline_node.h"

#include "editor/editorTerrainStreamer.hpp"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/powerline_pole.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <sstream>

namespace
{

// a fixing of a pole farther than this from the point of a line naming it is told
double constexpr farFromWritten{5.0};

// the tube near the camera, round; far from it, a thin prism: a conductor of a few centimetres is a line there anyway
int constexpr nearSides{8};
int constexpr farSides{3};
double constexpr nearRange{200.0}; // metres
double constexpr farRange{1500.0};
// points of the catenary along a span
int constexpr nearSamples{24};
int constexpr farSamples{8};
// a span longer than this (one of a high voltage line) has as many points more as it's longer, and is drawn from as much
// farther from its middle, where the distance to it is counted from, as its ends are
double constexpr plainSpan{100.0};
// and no more points past this length: a line written with its poles kilometres apart
double constexpr longestDrawn{1000.0};
// time between two looks at the loaded chunks of the terrain
auto constexpr terrainLook{std::chrono::seconds{1}};

// where the tube of a span made in the axes of the scenery goes in the world: on a line put onto a body (world.planet) through the axes
// of the scenery at the middle of the span, a fraction of a millimetre off the body over a span; as it is otherwise
struct TubePlace
{
	glm::dvec3 local{0.0};
	glm::dvec3 world{0.0};
	glm::dmat3 frame{1.0};
	bool placed{false};
};

std::vector<world_vertex> worldVertices(std::vector<powerline::TubeVertex> const &Tube, TubePlace const &Place)
{
	std::vector<world_vertex> vertices;
	vertices.reserve(Tube.size());
	for (auto const &vertex : Tube)
	{
		if (false == Place.placed)
		{
			vertices.emplace_back( vertex.position, vertex.normal, vertex.uv );
			continue;
		}
		vertices.emplace_back( Place.world + Place.frame * (vertex.position - Place.local), glm::vec3{Place.frame * glm::dvec3{vertex.normal}}, vertex.uv );
	}
	return vertices;
}

scene::shape_node tubeShape(std::vector<powerline::TubeVertex> const &Tube, TubePlace const &Place, lighting_data const &Paint, double const Min, double const Max)
{
	scene::shape_node shape;
	shape.make_terrain(GfxRenderer->Fetch_Material("colored"), worldVertices(Tube, Place), glm::dvec3{0.0});
	shape.lighting(Paint);
	shape.range(Min, Max);
	return shape;
}

// the middle of a span, on the level, where the chunk of the terrain under it is looked for
glm::dvec3 middleOf(powerline::LinePoint const &Start, powerline::LinePoint const &End)
{
	return 0.5 * (Start.position + End.position);
}

bool groundLoaded(glm::dvec3 const &Point)
{
	return EditorTerrain.terrain_at(Point.x, Point.z) != nullptr;
}

} // namespace

powerline_node::powerline_node(scene::node_data const &Nodedata) : powerline_entry(Nodedata) {}

bool powerline_node::ImportFrom(cParser &Input, glm::dvec3 const &Offset)
{
	if (std::string error; false == powerline::ReadLine(Input, Offset, entry, error))
	{
		ErrorLog(std::format(R"(Bad scenario: power line "{}" in file "{}" (line {}): {})", m_name, Input.Name(), Input.Line(), error));
		return false;
	}
	if (auto const *placed{world_geometry::current_scenery_placement()}; placed != nullptr)
	{
		placement = *placed;
	}
	if (false == entry.points.empty())
	{
		location(world_geometry::scenery_point(entry.points.front().position));
	}
	hung = entry;
	spans.clear();
	spans.resize(entry.points.size() - 1);
	return true;
}

void powerline_node::Define(powerline::LineDefinition const &Line)
{
	Hide();
	entry = Line;
	hung = entry;
	spans.clear();
	spans.resize(entry.points.size() > 1 ? entry.points.size() - 1 : 0);
	if (false == entry.points.empty())
	{
		location(entry.points.front().position);
	}
}

void powerline_node::showSpan(std::size_t const Index, double const Stress)
{
	auto &span{spans[Index]};
	span.shapes.hide();
	auto const &start{hung.points[Index]};
	auto const &end{hung.points[Index + 1]};
	std::vector<scene::shape_node> shapes;
	lighting_data paint;
	paint.diffuse = glm::vec4{glm::vec3{entry.colour} / 255.f, 1.f};
	paint.ambient = paint.diffuse;
	TubePlace place;
	place.local = middleOf(start, end);
	place.world = place.local;
	if (placement.has_value())
	{
		place.world = placement->place(place.local);
		place.frame = placement->frame(place.local);
		place.placed = true;
	}
	auto const length{std::max(plainSpan, glm::distance(start.position, end.position))};
	auto const samples = [length](int const Plain) { return static_cast<int>(std::ceil(Plain * std::min(longestDrawn, length) / plainSpan)); };
	auto const reach{0.5 * (length - plainSpan)};
	if (auto const nearTube{powerline::SpanTube(entry.wire, start.position, end.position, Stress, nearSides, samples(nearSamples))}; false == nearTube.empty())
	{
		shapes.emplace_back(tubeShape(nearTube, place, paint, 0.0, nearRange + reach));
	}
	if (auto const farTube{powerline::SpanTube(entry.wire, start.position, end.position, Stress, farSides, samples(farSamples))}; false == farTube.empty())
	{
		shapes.emplace_back(tubeShape(farTube, place, paint, nearRange + reach, farRange + reach));
	}
	span.shapes.show(std::move(shapes), place.world);
}

void powerline_node::Show(double const Temperature)
{
	if (editorRemoved || simulation::Region == nullptr)
	{
		return;
	}
	hung = hungLine();
	auto const heightmap{EditorTerrain.active()};
	auto const stresses{powerline::SpanStresses(hung, Temperature)};
	for (std::size_t i = 0; i < spans.size(); ++i)
	{
		auto const ground{heightmap && groundLoaded(middleOf(hung.points[i], hung.points[i + 1]))};
		spans[i].ground = ground;
		if (heightmap && false == ground)
		{
			// made once the chunk under it is loaded
			continue;
		}
		showSpan(i, stresses[i]);
	}
}

void powerline_node::Hide()
{
	for (auto &span : spans)
	{
		span.shapes.hide();
		span.ground = false;
	}
}

void powerline_node::Update(double const Temperature)
{
	if (editorRemoved || false == EditorTerrain.active())
	{
		return;
	}
	// worked out only when a span is to be made: this runs at every look at the terrain
	std::vector<double> stresses;
	for (std::size_t i = 0; i < spans.size(); ++i)
	{
		auto const ground{groundLoaded(middleOf(hung.points[i], hung.points[i + 1]))};
		if (ground && false == spans[i].ground)
		{
			// the chunk has just been loaded: the span hangs as the air is now
			if (stresses.empty())
			{
				stresses = powerline::SpanStresses(hung, Temperature);
			}
			showSpan(i, stresses[i]);
		}
		spans[i].ground = ground;
	}
}

powerline::LineDefinition powerline_node::hungLine() const
{
	auto line{entry};
	for (auto &point : line.points)
	{
		if (point.pole.empty())
		{
			continue;
		}
		// on the fitting of the pole it names, the one nearest to where the point is
		auto const *pole{simulation::PowerPoles.find(point.pole)};
		if (pole == nullptr)
		{
			continue;
		}
		if (auto const fixing{pole->NearestFixing(point.position)}; fixing.has_value())
		{
			// far from where it was written: another pole named by mistake, or a pole moved without its lines
			if (auto const moved{glm::distance(point.position, *fixing)}; moved > farFromWritten)
			{
				ErrorLog(std::format(R"(Bad scenario: power line "{}" is drawn to pole "{}", {:.1f} m from the point written for it)", name(), point.pole, moved));
			}
			point.position = *fixing;
		}
	}
	return line;
}

float powerline_node::radius_() const
{
	auto reach{0.0};
	for (auto const &point : entry.points)
	{
		reach = std::max(reach, glm::length(point.position - location()));
	}
	return static_cast<float>(reach);
}

void powerline_node::serialize_(std::ostream & /*Output*/) const
{
	// the lines aren't kept in the binary terrain file: they're made anew on each load, as the roads are
}

void powerline_node::deserialize_(std::istream & /*Input*/)
{
	// see serialize_()
}

void powerline_node::export_as_text_(std::ostream &Output) const
{
	Output << powerline::LineText(entry, ExportOffset()) << "\n";
}

std::string powerline_entry::TextAt(glm::dvec3 const &Offset) const
{
	exportOffset = Offset;
	std::string text;
	export_as_text(text);
	exportOffset = glm::dvec3{0.0};
	text.erase(text.find_last_not_of(" \t\r\n") + 1);
	return text;
}

void powerline_table::CreateGeometry()
{
	geometry = true;
	for (auto *line : m_items)
	{
		if (line != nullptr)
		{
			line->Show(Global.AirTemperature);
		}
	}
}

void powerline_table::Update()
{
	if (false == geometry || m_items.empty())
	{
		return;
	}
	auto const now{std::chrono::steady_clock::now()};
	if (now < next)
	{
		return;
	}
	next = now + terrainLook;
	for (auto *line : m_items)
	{
		if (line != nullptr)
		{
			line->Update(Global.AirTemperature);
		}
	}
}
