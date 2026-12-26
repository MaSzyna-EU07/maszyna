/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/Sweep.h"
#include "world/CrossingPanels.h"
#include "editor/editorGauge.hpp"

#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include <array>
#include <format>
#include "world/Track.h"
#include "world/worldgeometry.h"

#include <glm/gtx/rotate_vector.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <string_view>

namespace
{

double const sample_spacing{0.5}; // m along the curve between the samples
std::size_t const vertex_limit{4000000}; // copies beyond this many vertices are left out
double const slice_width{1.0}; // m of the model, the faces of a bent copy are cut into
double const edge_band{0.3}; // m from the side facing the curve, where the top of the edge is looked for
double const outer_reach{30.0};
double const overhang_band{0.15};
double const overhang_depth{0.05};

struct cubic
{
	glm::dvec3 p0;
	glm::dvec3 p1;
	glm::dvec3 p2;
	glm::dvec3 p3;

	explicit cubic(segment_data const &Piece)
	{
		p0 = Piece.points[segment_data::point::start];
		p3 = Piece.points[segment_data::point::end];
		auto const &control1{Piece.points[segment_data::point::control1]};
		auto const &control2{Piece.points[segment_data::point::control2]};
		if (control1 == glm::dvec3{} && control2 == glm::dvec3{})
		{
			p1 = glm::mix(p0, p3, 1.0 / 3.0);
			p2 = glm::mix(p0, p3, 2.0 / 3.0);
		}
		else
		{
			p1 = p0 + control1;
			p2 = p3 + control2;
		}
	}
	glm::dvec3 point(double const T) const
	{
		auto const u{1.0 - T};
		return u * u * u * p0 + 3.0 * u * u * T * p1 + 3.0 * u * T * T * p2 + T * T * T * p3;
	}
	glm::dvec3 first(double const T) const
	{
		auto const u{1.0 - T};
		return 3.0 * u * u * (p1 - p0) + 6.0 * u * T * (p2 - p1) + 3.0 * T * T * (p3 - p2);
	}
};

double plan_distance(glm::dvec3 const &A, glm::dvec3 const &B)
{
	return glm::length(glm::dvec2{B.x - A.x, B.z - A.z});
}

// the gauge changes from 26 m ahead of a curve or of a cant ramp (PKP PLK ST-T2), so the tracks beyond the ends are looked at this far
double const lead_reach{26.0};

segment_data turned_piece(segment_data const &Path)
{
	segment_data result{Path};
	result.points[segment_data::point::start] = Path.points[segment_data::point::end];
	result.points[segment_data::point::end] = Path.points[segment_data::point::start];
	result.points[segment_data::point::control1] = Path.points[segment_data::point::control2];
	result.points[segment_data::point::control2] = Path.points[segment_data::point::control1];
	result.rolls = {-Path.rolls[1], -Path.rolls[0]};
	return result;
}

bool same_points(segment_data const &A, segment_data const &B)
{
	for (int i = 0; i < 4; ++i)
		if (glm::distance(A.points[i], B.points[i]) > 1e-3)
			return false;
	return true;
}

// a piece of a curve of the world as the view of this thread sees it (its control points are vectors); as it is without a view
segment_data viewed(segment_data Piece)
{
	Piece.transform([](glm::dvec3 const &Point) { return world_geometry::view_point(Point); }, [](glm::dvec3 const &Vector) { return world_geometry::view_vector(Vector); });
	return Piece;
}

// the vertices made in the view of this thread back in the world; as they are without a view
void toWorld(std::vector<world_vertex> &Vertices)
{
	if (world_geometry::current_view() == nullptr)
		return;
	for (auto &vertex : Vertices)
	{
		vertex.position = world_geometry::world_point(vertex.position);
		vertex.normal = glm::vec3{world_geometry::world_vector(glm::dvec3{vertex.normal})};
	}
}

glm::dvec3 plan_heading(segment_data const &Piece, double const T)
{
	auto const direction{cubic{Piece}.first(T)};
	glm::dvec3 const plan{direction.x, 0.0, direction.z};
	return glm::length(plan) > 1e-9 ? glm::normalize(plan) : glm::dvec3{0.0, 0.0, 1.0};
}

// the direction of the vector in the plan
glm::dvec3 plan_direction(glm::dvec3 const &Vector)
{
	glm::dvec3 const flat{Vector.x, 0.0, Vector.z};
	return glm::length(flat) > 1e-9 ? glm::normalize(flat) : glm::dvec3{0.0, 0.0, 1.0};
}

// whether the path is one of those, whichever way it goes
bool among(segment_data const &Path, std::vector<segment_data> const &Pieces)
{
	return std::ranges::any_of(Pieces, [&Path](segment_data const &Piece) { return same_points(Piece, Path) || same_points(turned_piece(Piece), Path); });
}

double straightness(segment_data const &Path)
{
	return glm::dot(plan_heading(Path, 0.0), plan_heading(Path, 1.0));
}

// takes the path into Next when it goes on from the end of Last and is straighter than the one there; not one of the pieces known
void take_straighter(segment_data const &Candidate, segment_data const &Last, std::vector<segment_data> const &Own, std::vector<segment_data> const &Found, std::optional<segment_data> &Next)
{
	if (glm::distance(Candidate.points[segment_data::point::start], Last.points[segment_data::point::end]) > 0.01 || glm::dot(plan_heading(Last, 1.0), plan_heading(Candidate, 0.0)) < 0.9)
		return;
	if (among(Candidate, Own) || among(Candidate, Found))
		return;
	if (Next.has_value() && straightness(Candidate) <= straightness(*Next))
		return;
	Next = Candidate;
}

// the straightest of the paths going on from the end of the last of the pieces
std::optional<segment_data> path_beyond(segment_data const &Last, std::vector<segment_data> const &Own, std::vector<segment_data> const &Found)
{
	std::optional<segment_data> next;
	auto const &at{Last.points[segment_data::point::end]};
	if (simulation::Region == nullptr || false == simulation::Region->point_inside(at))
		return next;
	for (auto const *track : simulation::Region->section(at).cell(at).m_directories.paths)
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0)
			continue;
		for (auto const &path : track->m_paths)
		{
			take_straighter(path, Last, Own, Found, next);
			take_straighter(turned_piece(path), Last, Own, Found, next);
		}
	}
	return next;
}

// paths going on from the end of the last of the pieces, each turned to lead away from it, up to the lead reach
std::vector<segment_data> paths_beyond(segment_data Last, std::vector<segment_data> const &Own)
{
	std::vector<segment_data> result;
	double length{0.0};
	while (length < lead_reach && result.size() < 16)
	{
		auto const next{path_beyond(Last, Own, result)};
		if (false == next.has_value())
			break;
		cubic const curve{*next};
		for (int k = 1; k <= 8; ++k)
			length += plan_distance(curve.point((k - 1) / 8.0), curve.point(k / 8.0));
		result.push_back(*next);
		Last = *next;
	}
	return result;
}

// the path of the tracks which goes on from the end of Previous and ends the nearest to Target
class nearest_path
{
  public:
	nearest_path(segment_data const &Previous, glm::dvec3 const &Target) : m_previous{Previous}, m_target{Target} {}

	void consider(segment_data const &Candidate)
	{
		if (glm::distance(Candidate.points[segment_data::point::start], m_previous.points[segment_data::point::end]) > 0.01 || same_points(Candidate, m_previous) || same_points(turned_piece(Candidate), m_previous))
			return;
		if (glm::dot(plan_heading(m_previous, 1.0), plan_heading(Candidate, 0.0)) < 0.5)
			return;
		if (auto const distance{glm::distance(Candidate.points[segment_data::point::end], m_target)}; distance < m_distance)
		{
			m_distance = distance;
			m_best = Candidate;
		}
	}
	std::optional<segment_data> const &best() const
	{
		return m_best;
	}

  private:
	segment_data m_previous;
	glm::dvec3 m_target;
	std::optional<segment_data> m_best;
	double m_distance{std::numeric_limits<double>::max()};
};

// paths of the tracks one after another from the end of the piece to the target; none when they don't get there
std::vector<segment_data> paths_between(segment_data const &Piece, glm::dvec3 const &Target)
{
	std::vector<segment_data> result;
	auto previous{Piece};
	for (int step = 0; step < 20; ++step)
	{
		nearest_path next{previous, Target};
		for (auto const *track : simulation::Paths.sequence())
		{
			if (track == nullptr || track->m_editorremoved)
				continue;
			for (auto const &path : track->m_paths)
			{
				next.consider(path);
				next.consider(turned_piece(path));
			}
		}
		if (false == next.best().has_value())
			return {};
		previous = *next.best();
		result.push_back(previous);
		if (glm::distance(previous.points[segment_data::point::end], Target) < 0.01)
			return result;
	}
	return {};
}

// triangles of the model which share the look, in the space of the model
struct model_part
{
	material_handle material{null_handle};
	lighting_data lighting;
	bool translucent{false};
	std::vector<world_vertex> vertices;
};

// the triangles of the submodel in the space of the model
std::vector<world_vertex> triangles_of(TSubModel const &Submodel, glm::dmat4 const &Transform)
{
	auto const normals{glm::transpose(glm::inverse(glm::dmat3(Transform)))};
	auto const &vertices{GfxRenderer->Vertices(Submodel.m_geometry.handle)};
	auto const &indices{GfxRenderer->Indices(Submodel.m_geometry.handle)};
	auto const indexed{false == indices.empty()};
	auto const count{indexed ? indices.size() : vertices.size()};
	std::vector<world_vertex> result;
	for (std::size_t i = 0; i < count - count % 3; ++i)
	{
		auto vertex{vertices[indexed ? indices[i] : i].to_world()};
		vertex.position = glm::dvec3(Transform * glm::dvec4(vertex.position, 1.0));
		auto const normal{normals * glm::dvec3(vertex.normal)};
		vertex.normal = glm::length(normal) > 1e-9 ? glm::vec3(glm::normalize(normal)) : vertex.normal;
		result.push_back(vertex);
	}
	return result;
}

model_part part_of(TSubModel const &Submodel, glm::dmat4 const &Transform, material_data const &Skins)
{
	auto material{Submodel.m_material};
	if (material < 0)
	{
		material = Skins.replacable_skins[std::clamp(-material, 1, 4)];
	}
	model_part part;
	part.material = material;
	part.lighting.ambient = Submodel.f4Ambient;
	part.lighting.diffuse = Submodel.f4Diffuse;
	part.lighting.specular = Submodel.f4Specular;
	part.translucent = material != null_handle && GfxRenderer->Material(material)->get_or_guess_opacity() == 0.0f;
	part.vertices = triangles_of(Submodel, Transform);
	return part;
}

// the nearest level of detail only, the others would be drawn over it
bool has_triangles(TSubModel const &Submodel)
{
	return Submodel.eType == GL_TRIANGLES && Submodel.fSquareMinDist <= 0.f && (Submodel.m_geometry.handle.bank != 0 || Submodel.m_geometry.handle.chunk != 0);
}

// without the parts lit at night (the glow, the pool of light on the ground), which the instances show only with the lights on
void gather_parts(TSubModel *Submodel, glm::dmat4 const &Transform, material_data const &Skins, std::array<TSubModel *, 8> const &Lit, std::vector<model_part> &Parts)
{
	for (auto *submodel = Submodel; submodel != nullptr; submodel = submodel->Next)
	{
		if (std::ranges::find(Lit, submodel) != Lit.end())
			continue;
		auto transform{Transform};
		if ((submodel->iFlags & 0xC000) != 0 && submodel->GetMatrix() != nullptr)
		{
			transform = Transform * glm::dmat4(glm::make_mat4(submodel->GetMatrix()->readArray()));
		}
		if (has_triangles(*submodel))
		{
			if (auto part{part_of(*submodel, transform, Skins)}; false == part.vertices.empty())
			{
				Parts.push_back(std::move(part));
			}
		}
		if (submodel->Child != nullptr)
		{
			gather_parts(submodel->Child, transform, Skins, Lit, Parts);
		}
	}
}

world_vertex blend(world_vertex const &A, world_vertex const &B, double const T)
{
	world_vertex result;
	result.position = glm::mix(A.position, B.position, T);
	auto const normal{glm::mix(A.normal, B.normal, static_cast<float>(T))};
	result.normal = glm::length(normal) > 1e-6f ? glm::normalize(normal) : A.normal;
	result.texture = glm::mix(A.texture, B.texture, static_cast<float>(T));
	return result;
}

// the part of the polygon on one side of the plane Along = Cut: Side 1 keeps what's beyond it, -1 what's before it
std::vector<world_vertex> clip(std::vector<world_vertex> const &Polygon, std::function<double(glm::dvec3 const &)> const &Along, double const Cut, double const Side)
{
	std::vector<world_vertex> result;
	for (std::size_t i = 0; i < Polygon.size(); ++i)
	{
		auto const &current{Polygon[i]};
		auto const &next{Polygon[(i + 1) % Polygon.size()]};
		auto const a{Side * (Along(current.position) - Cut)};
		auto const b{Side * (Along(next.position) - Cut)};
		if (a >= 0.0)
			result.push_back(current);
		if ((a >= 0.0) != (b >= 0.0))
			result.push_back(blend(current, next, a / (a - b)));
	}
	return result;
}

// triangles cut across the axis of the model into slices, so a long face bends with the curve instead of spanning it straight
std::vector<world_vertex> slices(std::vector<world_vertex> const &Vertices, std::function<double(glm::dvec3 const &)> const &Along, double const Low, double const Width)
{
	std::vector<world_vertex> result;
	result.reserve(Vertices.size());
	for (std::size_t i = 0; i + 2 < Vertices.size(); i += 3)
	{
		auto const a0{Along(Vertices[i].position)};
		auto const a1{Along(Vertices[i + 1].position)};
		auto const a2{Along(Vertices[i + 2].position)};
		auto const first{static_cast<int>(std::floor((std::min({a0, a1, a2}) - Low) / Width))};
		auto const last{static_cast<int>(std::ceil((std::max({a0, a1, a2}) - Low) / Width)) - 1};
		if (last <= first)
		{
			result.insert(result.end(), Vertices.begin() + i, Vertices.begin() + i + 3);
			continue;
		}
		std::vector<world_vertex> const triangle{Vertices[i], Vertices[i + 1], Vertices[i + 2]};
		for (int slice = first; slice <= last; ++slice)
		{
			auto const polygon{clip(clip(triangle, Along, Low + slice * Width, 1.0), Along, Low + (slice + 1) * Width, -1.0)};
			for (std::size_t k = 1; k + 1 < polygon.size(); ++k)
			{
				result.push_back(polygon[0]);
				result.push_back(polygon[k]);
				result.push_back(polygon[k + 1]);
			}
		}
	}
	return result;
}

struct laid_model
{
	std::vector<model_part> parts;
	glm::dvec3 origin{0.0};
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{-std::numeric_limits<double>::max()};
	bool bent{false};
};

struct layout
{
	std::vector<laid_model> models;
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{-std::numeric_limits<double>::max()};
	glm::dvec3 shift{0.0};
	bool edge_far{false};
};

// a crossing panel made of its drawings, named in the place of the model (world/CrossingPanels.h)
laid_model panel_model(crossing_panels::spec const &Panel, glm::dmat4 const &Scaling)
{
	model_part part;
	part.material = GfxRenderer->Fetch_Material(crossing_panels::texture);
	part.vertices = crossing_panels::geometry(Panel);
	for (auto &vertex : part.vertices)
		vertex.position = glm::dvec3(Scaling * glm::dvec4(vertex.position, 1.0));
	laid_model model;
	model.parts.push_back(std::move(part));
	return model;
}

// the models with anything to show, in the space of what's laid; or a crossing panel in their place
void gather_models(sweep_node const &Sweep, std::vector<laid_model> &Models)
{
	auto const scaling{glm::scale(glm::dmat4(1.0), Sweep.definition().scale)};
	if (crossing_panels::spec panel; crossing_panels::parse(Sweep.definition().model, panel))
	{
		Models.push_back(panel_model(panel, scaling));
		return;
	}
	for (auto const &entry : Sweep.items())
	{
		laid_model model;
		auto const transform{scaling * entry.transform};
		gather_parts(entry.model->Root, transform, entry.skins, entry.model->instance_parts().lights_on, model.parts);
		model.origin = glm::dvec3(transform[3]);
		if (false == model.parts.empty())
			Models.push_back(std::move(model));
	}
}

void measure(sweep_node const &Sweep, laid_model &Model)
{
	for (auto const &part : Model.parts)
		for (auto const &vertex : part.vertices)
		{
			auto const local{Sweep.axes(vertex.position)};
			Model.low = glm::min(Model.low, local);
			Model.high = glm::max(Model.high, local);
		}
}

// the bounds of what's laid: of the models which bend, the long ones; of all of them when none does
void bound(bool const Bend, layout &Layout)
{
	auto &low{Layout.low};
	auto &high{Layout.high};
	for (auto const &model : Layout.models)
	{
		low = glm::min(low, model.low);
		high = glm::max(high, model.high);
	}
	for (auto &model : Layout.models)
		model.bent = Bend && (Layout.models.size() == 1 || model.high.x - model.low.x >= 0.5 * (high.x - low.x));
	if (std::ranges::none_of(Layout.models, &laid_model::bent))
		return;
	low = glm::dvec3{std::numeric_limits<double>::max()};
	high = glm::dvec3{-std::numeric_limits<double>::max()};
	for (auto const &model : Layout.models)
		if (model.bent)
		{
			low = glm::min(low, model.low);
			high = glm::max(high, model.high);
		}
}

// the top of the edge at the side of the curve, and how low both sides reach
struct side_edges
{
	double nearside{0.0};
	double farside{0.0};
	double top{-std::numeric_limits<double>::max()};
	double nearbottom{std::numeric_limits<double>::max()};
	double farbottom{std::numeric_limits<double>::max()};

	void take(glm::dvec3 const &Local)
	{
		if (std::abs(Local.y - nearside) <= edge_band)
			top = std::max(top, Local.z);
		if (std::abs(Local.y - nearside) <= overhang_band)
			nearbottom = std::min(nearbottom, Local.z);
		if (std::abs(Local.y - farside) <= overhang_band)
			farbottom = std::min(farbottom, Local.z);
	}
};

side_edges edges_of(sweep_node const &Sweep, layout const &Layout)
{
	auto const &definition{Sweep.definition()};
	side_edges edges;
	edges.nearside = definition.lateral >= 0.0 ? Layout.low.y : Layout.high.y;
	edges.farside = definition.lateral >= 0.0 ? Layout.high.y : Layout.low.y;
	for (auto const &model : Layout.models)
	{
		if (false == model.bent && definition.bend)
			continue;
		for (auto const &part : model.parts)
			for (auto const &vertex : part.vertices)
				edges.take(Sweep.axes(vertex.position));
	}
	if (edges.top == -std::numeric_limits<double>::max())
		edges.top = Layout.high.z;
	return edges;
}

bool lay_out(sweep_node const &Sweep, layout &Layout)
{
	auto const &definition{Sweep.definition()};
	gather_models(Sweep, Layout.models);
	if (Layout.models.empty())
		return false;
	for (auto &model : Layout.models)
		measure(Sweep, model);
	bound(definition.bend, Layout);
	auto const &low{Layout.low};
	auto const &high{Layout.high};
	auto const edges{edges_of(Sweep, Layout)};
	Layout.edge_far = edges.farbottom > edges.nearbottom + overhang_depth;
	auto const point{Sweep.axes(definition.scale * definition.point)};
	std::array<double, 5> const sides {0.0, -edges.nearside, -edges.farside, -0.5 * (low.y + high.y), -point.y};
	std::array<double, 5> const heights {0.0, -low.z, -high.z, -edges.top, -point.z};
	Layout.shift = glm::dvec3{0.0, sides[std::clamp(definition.side_anchor, 0, 4)], heights[std::clamp(definition.height_anchor, 0, 4)]};
	return true;
}

// the models which bend with the curve cut into slices
void slice_bent(sweep_node const &Sweep, std::vector<laid_model> &Models, double const Low)
{
	auto const along = [&Sweep](glm::dvec3 const &Position) { return Sweep.axes(Position).x; };
	for (auto &model : Models)
		if (model.bent)
			for (auto &part : model.parts)
				part.vertices = slices(part.vertices, along, Low, slice_width);
}

// how the copies go along the curve, in the distances of the line they stand on
struct copy_run
{
	double first{0.0}; // where the first one starts
	double spacing{0.0};
	double scale{1.0}; // of the length of a copy
	std::size_t count{0};
};

// copies end to end fill the stretch exactly, each one squeezed or stretched a bit; repeated ones go at even steps
copy_run run_of_copies(sweep_node const &Sweep, std::vector<laid_model> const &Models, double const Own, double const First, double const Stretch)
{
	auto const &definition{Sweep.definition()};
	auto const copy_length{definition.step > 0.01 ? definition.step : Own};
	auto const copies{definition.bend ? std::max(1, static_cast<int>(std::round(Stretch / copy_length))) : static_cast<int>(std::floor(Stretch / copy_length + 1e-6)) + 1};
	auto const spacing{definition.bend ? Stretch / copies : copy_length};
	auto const scale{definition.bend ? spacing / Own : 1.0};
	std::size_t percopy{0};
	for (auto const &model : Models)
		for (auto const &part : model.parts)
			percopy += part.vertices.size();
	auto const limit{std::max<std::size_t>(1, vertex_limit / std::max<std::size_t>(1, percopy))};
	if (static_cast<std::size_t>(copies) > limit)
		ErrorLog(std::format(R"(Bad sweep: "{}" would make {} copies of "{}", only {} are made)", Sweep.name(), copies, definition.model, limit));
	return {First, spacing, scale, std::min<std::size_t>(copies, limit)};
}

// what the copies are made of put together by its look
struct shape_batch
{
	material_handle material;
	lighting_data lighting;
	bool translucent;
	std::vector<world_vertex> vertices;
};

std::vector<world_vertex> &batch_of(std::vector<shape_batch> &Batches, model_part const &Part)
{
	for (auto &entry : Batches)
		if (entry.material == Part.material && entry.lighting == Part.lighting && entry.translucent == Part.translucent)
			return entry.vertices;
	Batches.push_back({Part.material, Part.lighting, Part.translucent, {}});
	return Batches.back().vertices;
}

sweep_node::frame upright(sweep_node::frame At)
{
	glm::dvec3 forward{At.forward.x, 0.0, At.forward.z};
	forward = glm::length(forward) > 1e-9 ? glm::normalize(forward) : glm::dvec3{0.0, 0.0, 1.0};
	At.forward = forward;
	At.left = glm::dvec3{-forward.z, 0.0, forward.x};
	At.up = glm::dvec3{0.0, 1.0, 0.0};
	return At;
}

// where a model of a copy goes
struct copy_place
{
	bool bent{false};
	double base{0.0}; // where the copy starts
	double low{0.0}; // of the model, along it
	double scale{1.0};
	glm::dvec3 shift{0.0};
	double anchor{0.0}; // the origin of a model which doesn't bend, along it
	sweep_node::frame stand; // of a model which doesn't bend
};

// heights are given from the head of the rail on the side of the copies. the cant turns the track about its inner rail when the
// simulation raises it for the cant, about the axis otherwise; a copy which leans with the cant goes up with the axis
world_vertex placed_vertex(sweep_node const &Sweep, copy_place const &Place, world_vertex const &Vertex)
{
	auto const &definition{Sweep.definition()};
	glm::dvec3 const offset{0.0, definition.height, 0.0};
	auto const local{Sweep.axes(Vertex.position) + Place.shift};
	auto const direction{Sweep.axes(glm::dvec3(Vertex.normal))};
	world_vertex placed{Vertex};
	if (Place.bent)
	{
		auto const at{Sweep.frame_at(Sweep.station_at(Place.base + (local.x - Place.low) * Place.scale))};
		placed.position = at.position + at.left * (local.y + definition.lateral + Sweep.setback(at)) + at.up * local.z + offset + glm::dvec3{0.0, Sweep.rise(at), 0.0};
		placed.normal = glm::vec3(glm::normalize(at.forward * direction.x + at.left * direction.y + at.up * direction.z));
		return placed;
	}
	auto const &stand{Place.stand};
	auto const along{definition.bend ? local.x - Place.anchor : local.x};
	placed.position = stand.position + stand.forward * along + stand.left * (local.y + definition.lateral + Sweep.setback(stand)) + stand.up * local.z + offset + glm::dvec3{0.0, Sweep.rise(stand), 0.0};
	placed.normal = glm::vec3(glm::normalize(stand.forward * direction.x + stand.left * direction.y + stand.up * direction.z));
	return placed;
}

void place_copy(sweep_node const &Sweep, laid_model const &Model, copy_place const &Place, std::vector<shape_batch> &Batches)
{
	for (auto const &part : Model.parts)
	{
		auto &vertices{batch_of(Batches, part)};
		auto const first{vertices.size()};
		for (auto const &vertex : part.vertices)
			vertices.push_back(placed_vertex(Sweep, Place, vertex));
		if (Sweep.definition().mirror)
		{
			// a mirror image turns the triangles inside out
			for (auto i = first; i + 2 < vertices.size(); i += 3)
				std::swap(vertices[i + 1], vertices[i + 2]);
		}
	}
}

// the properties given by their names alone, in the order they're written, with the value they give
struct flag_property
{
	std::string_view name;
	bool sweep_node::state::*member;
	bool value;
};
constexpr std::array<flag_property, 6> flag_properties{{
    {"flip", &sweep_node::state::flip, true},
    {"mirror", &sweep_node::state::mirror, true},
    {"tilt", &sweep_node::state::tilt, true},
    {"noface", &sweep_node::state::face, false},
    {"widen", &sweep_node::state::widen, true},
    {"platform", &sweep_node::state::platform, true},
}};

// the names of the anchors, in the order of their numbers
constexpr std::array<std::string_view, 5> side_anchors{"origin", "near", "far", "centre", "point"};
constexpr std::array<std::string_view, 5> height_anchors{"origin", "bottom", "top", "edge", "point"};

// the number of the anchor, the origin for a name there isn't
int anchor_number(std::array<std::string_view, 5> const &Names, std::string_view const Name)
{
	auto const found{std::ranges::find(Names, Name)};
	return found != Names.end() ? static_cast<int>(found - Names.begin()) : 0;
}

// returns: whether the property is one of those given by their names alone
bool import_flag(std::string_view const Property, sweep_node::state &State)
{
	auto const found{std::ranges::find(flag_properties, Property, &flag_property::name)};
	if (found == flag_properties.end())
		return false;
	State.*(found->member) = found->value;
	return true;
}

void import_parameters(cParser &Input, std::vector<std::string> &Parameters)
{
	int count{0};
	Input.getTokens();
	Input >> count;
	Parameters.clear();
	for (int i = 0; i < count; ++i)
		Parameters.push_back(Input.getToken<std::string>(false));
}

// returns: whether the property is one of those of the model: how it's laid, turned and sized
bool import_model_property(cParser &Input, std::string_view const Property, sweep_node::state &State)
{
	if (Property == "mode")
	{
		State.bend = Input.getToken<std::string>() != "repeat";
	}
	else if (Property == "axis")
	{
		State.along_x = Input.getToken<std::string>() == "x";
	}
	else if (Property == "parameters")
	{
		import_parameters(Input, State.parameters);
	}
	else if (Property == "anchor")
	{
		State.side_anchor = anchor_number(side_anchors, Input.getToken<std::string>());
		State.height_anchor = anchor_number(height_anchors, Input.getToken<std::string>());
	}
	else if (Property == "point")
	{
		Input.getTokens(3);
		Input >> State.point.x >> State.point.y >> State.point.z;
	}
	else if (Property == "scale")
	{
		Input.getTokens(3);
		Input >> State.scale.x >> State.scale.y >> State.scale.z;
	}
	else
	{
		return false;
	}
	return true;
}

// returns: whether the property is one of those of the place of the copies: the curve and where along and by it they go
bool import_place_property(cParser &Input, std::string_view const Property, glm::dvec3 const &Offset, sweep_node::state &State)
{
	if (Property == "step")
	{
		Input.getTokens();
		Input >> State.step;
	}
	else if (Property == "range")
	{
		Input.getTokens(2);
		Input >> State.from >> State.to;
	}
	else if (Property == "offset")
	{
		Input.getTokens(2);
		Input >> State.lateral >> State.height;
	}
	else if (Property == "piece")
	{
		segment_data piece;
		piece.deserialize(Input, Offset);
		State.pieces.push_back(piece);
	}
	else
	{
		return false;
	}
	return true;
}

void export_place(std::ostream &Output, sweep_node::state const &State)
{
	if (State.step > 0.0)
	{
		Output << "step " << State.step << ' ';
	}
	if (State.from != 0.0 || State.to >= 0.0)
	{
		Output << "range " << State.from << ' ' << State.to << ' ';
	}
	if (State.lateral != 0.0 || State.height != 0.0)
	{
		Output << "offset " << State.lateral << ' ' << State.height << ' ';
	}
}

void export_anchors(std::ostream &Output, sweep_node::state const &State)
{
	if (State.side_anchor != 0 || State.height_anchor != 0)
	{
		Output << "anchor " << side_anchors[std::clamp(State.side_anchor, 0, 4)] << ' ' << height_anchors[std::clamp(State.height_anchor, 0, 4)] << ' ';
	}
	if (State.side_anchor == 4 || State.height_anchor == 4)
	{
		Output << "point " << State.point.x << ' ' << State.point.y << ' ' << State.point.z << ' ';
	}
}

// the statements of a template which place its models, with the origins and the turns they are in
class template_reader
{
  public:
	explicit template_reader(cParser &Input) : m_input{Input} {}

	void read(std::vector<sweep_node::item> &Items)
	{
		auto token{m_input.getToken<std::string>()};
		while (false == token.empty())
		{
			if (token == "origin")
			{
				glm::dvec3 offset;
				m_input.getTokens(3);
				m_input >> offset.x >> offset.y >> offset.z;
				m_offsets.push_back(m_offsets.back() + offset);
			}
			else if (token == "endorigin")
			{
				if (m_offsets.size() > 1)
					m_offsets.pop_back();
			}
			else if (token == "rotate")
			{
				m_input.getTokens(3);
				m_input >> m_rotation.x >> m_rotation.y >> m_rotation.z;
			}
			else if (token == "node")
			{
				read_node(Items);
			}
			token = m_input.getToken<std::string>();
		}
	}

  private:
	void read_node(std::vector<sweep_node::item> &Items)
	{
		double rangemax;
		double rangemin;
		std::string nodename;
		std::string type;
		m_input.getTokens(4);
		m_input >> rangemax >> rangemin >> nodename >> type;
		if (type == "model")
		{
			if (auto const entry{read_model()}; entry.model != nullptr && rangemin >= 0.0)
				Items.push_back(entry);
			return;
		}
		// whatever else the template defines isn't laid along the curve
		auto rest{m_input.getToken<std::string>()};
		while (false == rest.empty() && rest != "end" + type && rest != "end" && rest != "endtri" && rest != "endline")
			rest = m_input.getToken<std::string>();
	}

	sweep_node::item read_model()
	{
		glm::dvec3 location;
		double yaw;
		m_input.getTokens(4);
		m_input >> location.x >> location.y >> location.z >> yaw;
		auto const model{m_input.getToken<std::string>()};
		auto const skin{m_input.getToken<std::string>()};
		auto rest{m_input.getToken<std::string>()};
		while (false == rest.empty() && rest != "endmodel")
			rest = m_input.getToken<std::string>();
		sweep_node::item entry;
		entry.model = TModelsManager::GetModel(model, false, false);
		if (skin != "none" && false == skin.empty() && skin.front() != '*')
			entry.skins.assign(skin);
		// placed the way the scenery places a model in an origin turned by a rotate statement
		auto const place{glm::rotateY(location, glm::radians(m_rotation.y)) + m_offsets.back()};
		glm::dmat4 transform{glm::translate(glm::dmat4(1.0), place)};
		transform = glm::rotate(transform, glm::radians(m_rotation.y + yaw), glm::dvec3{0.0, 1.0, 0.0});
		transform = glm::rotate(transform, glm::radians(m_rotation.x), glm::dvec3{1.0, 0.0, 0.0});
		transform = glm::rotate(transform, glm::radians(m_rotation.z), glm::dvec3{0.0, 0.0, 1.0});
		entry.transform = transform;
		return entry;
	}

	cParser &m_input;
	std::vector<glm::dvec3> m_offsets{glm::dvec3{0.0}};
	glm::dvec3 m_rotation{0.0};
};

} // namespace

// height of the head of the rail on the side of the offset over the points of the track, less the height of the rail; 0 for no side
double sweep_node::rail_head(double const Roll, double const Lateral)
{
	auto const roll{glm::radians(Roll)};
	auto const raise{Global.bRollFix ? 0.75 * std::abs(std::sin(roll)) : 0.0};
	if (Lateral == 0.0)
		return raise;
	return raise - (Lateral > 0.0 ? 1.0 : -1.0) * 0.75 * std::sin(roll);
}

bool sweep_node::state::operator==(state const &Other) const
{
	if (model != Other.model || skin != Other.skin || bend != Other.bend || step != Other.step || from != Other.from || to != Other.to || lateral != Other.lateral || height != Other.height || along_x != Other.along_x ||
	    flip != Other.flip || mirror != Other.mirror || tilt != Other.tilt || face != Other.face || widen != Other.widen || platform != Other.platform || parameters != Other.parameters || side_anchor != Other.side_anchor || height_anchor != Other.height_anchor || point != Other.point || scale != Other.scale || pieces.size() != Other.pieces.size())
	{
		return false;
	}
	for (std::size_t i = 0; i < pieces.size(); ++i)
	{
		if (pieces[i].points != Other.pieces[i].points || pieces[i].rolls != Other.pieces[i].rolls)
		{
			return false;
		}
	}
	return true;
}

sweep_node::sweep_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}

void sweep_node::import_from(cParser &Input, glm::dvec3 const &Offset)
{
	m_state = state{};
	m_state.model = Input.getToken<std::string>();
	m_state.skin = Input.getToken<std::string>();
	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "endsweep")
	{
		if (false == import_flag(token, m_state) && false == import_model_property(Input, token, m_state) && false == import_place_property(Input, token, Offset, m_state))
		{
			ErrorLog("Bad sweep: unknown property \"" + token + "\" of \"" + m_name + "\" in file \"" + Input.Name() + "\"");
		}
		token = Input.getToken<std::string>();
	}
	rebuild_samples();
}

void sweep_node::define(state const &State)
{
	auto const shown{m_shapes.shown()};
	if (shown)
	{
		hide();
	}
	m_state = State;
	rebuild_samples();
	if (shown)
	{
		show();
	}
}

namespace
{

void sample_piece(segment_data const &Piece, std::vector<sweep_node::sample> &Samples, double &Station)
{
	cubic const curve{Piece};
	auto const count{std::clamp(static_cast<int>(plan_distance(curve.p0, curve.p3) / sample_spacing), 4, 4000)};
	for (int k = Samples.empty() ? 0 : 1; k <= count; ++k)
	{
		auto const t{static_cast<double>(k) / count};
		auto const position{curve.point(t)};
		if (false == Samples.empty())
		{
			Station += plan_distance(Samples.back().position, position);
		}
		auto tangent{curve.first(t)};
		tangent = glm::length(tangent) > 1e-9 ? glm::normalize(tangent) : glm::dvec3{0.0, 0.0, 1.0};
		Samples.push_back({Station, position, tangent, Piece.rolls[0] + (Piece.rolls[1] - Piece.rolls[0]) * t, {}, {}});
	}
}

// length of the piece in the plan, as the samples measure it
double piece_length(segment_data const &Piece)
{
	std::vector<sweep_node::sample> samples;
	double station{0.0};
	sample_piece(Piece, samples, station);
	return station;
}

// the structure gauge widens ahead of the curves and of the cant, the same way the gauge check of the editor has it
void gauge_along(std::vector<sweep_node::sample> &Samples)
{
	if (Samples.size() < 3)
		return;
	std::vector<double> chainage;
	std::vector<double> curvature;
	std::vector<double> cant;
	for (std::size_t i = 0; i < Samples.size(); ++i)
	{
		auto const &before{Samples[i == 0 ? 0 : i - 1]};
		auto const &after{Samples[std::min(i + 1, Samples.size() - 1)]};
		glm::dvec2 const a{before.tangent.x, before.tangent.z};
		glm::dvec2 const b{after.tangent.x, after.tangent.z};
		auto const span{after.station - before.station};
		auto const turn{glm::length(a) > 1e-9 && glm::length(b) > 1e-9 ? std::atan2(a.x * b.y - a.y * b.x, glm::dot(a, b)) : 0.0};
		chainage.push_back(Samples[i].station);
		curvature.push_back(span > 1e-9 ? turn / span : 0.0);
		cant.push_back(1.5 * std::abs(std::sin(glm::radians(Samples[i].roll))));
	}
	auto const sections{gauge::sections(gauge::kind::unified, chainage, curvature, cant)};
	for (std::size_t i = 0; i < Samples.size() && i < sections.size(); ++i)
	{
		Samples[i].widening = sections[i].lower;
		Samples[i].cant = sections[i].cant;
	}
}

std::optional<sweep_node::switch_place> place_switch(glm::dvec3 const &Point, std::vector<sweep_node::sample> const &Samples)
{
	std::size_t at{0};
	auto best{std::numeric_limits<double>::max()};
	for (std::size_t i = 0; i < Samples.size(); ++i)
		if (auto const distance{plan_distance(Samples[i].position, Point)}; distance < best)
		{
			best = distance;
			at = i;
		}
	if (best > sample_spacing)
		return std::nullopt;
	auto const &closest_sample{Samples[at]};
	auto const along{plan_direction(closest_sample.tangent)};
	glm::dvec3 const toward{Point.x - closest_sample.position.x, 0.0, Point.z - closest_sample.position.z};
	if (std::abs(glm::dot(toward, glm::dvec3{-along.z, 0.0, along.x})) > 0.05)
		return std::nullopt;
	return sweep_node::switch_place{Point, closest_sample.station + glm::dot(toward, along), along};
}

// the curve up to the switch and on along its path, or with the path leading against the curve, the path and the curve after it.
// Beyond: the paths going on from the end of the path
std::vector<sweep_node::sample> through_switch(sweep_node::switch_place const &Switch, segment_data const &Path, bool const Ahead, std::vector<segment_data> const &Beyond, std::vector<sweep_node::sample> const &Samples)
{
	std::vector<sweep_node::sample> chain;
	auto const s0{Switch.station};
	double station{0.0};
	if (Ahead)
	{
		for (auto const &sample : Samples)
			if (sample.station >= s0 - outer_reach && sample.station <= s0 + 1e-3)
			{
				station = sample.station;
				chain.push_back(sample);
			}
		sample_piece(Path, chain, station);
		for (auto const &piece : Beyond)
			sample_piece(piece, chain, station);
		return chain;
	}
	for (auto piece = Beyond.rbegin(); piece != Beyond.rend(); ++piece)
		sample_piece(turned_piece(*piece), chain, station);
	sample_piece(turned_piece(Path), chain, station);
	auto const shift{station - s0};
	for (auto const &sample : Samples)
		if (sample.station > s0 + 1e-3 && sample.station <= s0 + outer_reach)
		{
			chain.push_back(sample);
			chain.back().station += shift;
		}
	return chain;
}

// the point of the chain straight across from the sample, nullptr for none
sweep_node::sample const *across(sweep_node::sample const &Here, glm::dvec3 const &Forward, std::vector<sweep_node::sample> const &Chain)
{
	sweep_node::sample const *nearest{nullptr};
	auto closest{std::numeric_limits<double>::max()};
	for (auto const &point : Chain)
	{
		auto const gap{std::abs(glm::dot(glm::dvec3{point.position.x - Here.position.x, 0.0, point.position.z - Here.position.z}, Forward))};
		if (gap < closest)
		{
			closest = gap;
			nearest = &point;
		}
	}
	return closest > 1.5 * sample_spacing ? nullptr : nearest;
}

} // namespace

void sweep_node::clear_chain(std::vector<sample> const &Chain, switch_place const &Switch, std::vector<sample> &Samples) const
{
	auto const side{m_state.lateral >= 0.0 ? 1 : 0};
	auto const sign{m_state.lateral >= 0.0 ? 1.0 : -1.0};
	auto const edgeheight{std::max(0.0, m_state.height - gauge::rail_height)};
	auto const total = [side, edgeheight](sample const &Sample) { return Sample.widening[side] + std::max(0.0, Sample.cant[side]) * edgeheight / 1.5; };
	for (auto &here : Samples)
	{
		if (plan_distance(here.position, Switch.point) > outer_reach + 2.0 * lead_reach + 100.0)
			continue;
		auto const forward{plan_direction(here.tangent)};
		auto const *nearest{across(here, forward, Chain)};
		if (nearest == nullptr)
			continue;
		auto const offset{sign * glm::dot(glm::dvec3{nearest->position.x - here.position.x, 0.0, nearest->position.z - here.position.z}, glm::dvec3{-forward.z, 0.0, forward.x})};
		if (offset > 0.05)
			continue;
		auto const needed{offset + total(*nearest)};
		if (needed > total(here))
			here.widening[side] = needed - std::max(0.0, here.cant[side]) * edgeheight / 1.5;
	}
}

void sweep_node::beside_switches(std::vector<sample> &Samples) const
{
	if (Samples.size() < 3)
		return;
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{-std::numeric_limits<double>::max()};
	for (auto const &sample : Samples)
	{
		low = glm::min(low, sample.position);
		high = glm::max(high, sample.position);
	}
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType != tt_Switch || track->m_paths.size() < 2)
			continue;
		auto const points{world_geometry::view_point(track->m_paths.front().points[segment_data::point::start])};
		if (points.x < low.x - 1.0 || points.x > high.x + 1.0 || points.z < low.z - 1.0 || points.z > high.z + 1.0)
			continue;
		auto const place{place_switch(points, Samples)};
		if (false == place.has_value())
			continue;
		for (auto const &worldpath : track->m_paths)
		{
			auto const path{viewed(worldpath)};
			auto const heading{glm::dot(plan_heading(path, 0.0), place->along)};
			if (std::abs(heading) < 0.9)
				continue;
			auto beyond{paths_beyond(worldpath, {worldpath})};
			std::ranges::transform(beyond, beyond.begin(), viewed);
			auto chain{through_switch(*place, path, heading > 0.0, beyond, Samples)};
			gauge_along(chain);
			clear_chain(chain, *place, Samples);
		}
	}
}

bool sweep_node::bridge()
{
	auto state{m_state};
	auto changed{false};
	double station{0.0};
	std::size_t next{1};
	while (next < state.pieces.size())
	{
		auto const &piece{state.pieces[next - 1]};
		station += piece_length(piece);
		auto const at{piece.points[segment_data::point::end]};
		auto const target{state.pieces[next].points[segment_data::point::start]};
		std::vector<segment_data> fill;
		if (false == (glm::distance(at, target) < 0.01))
			fill = paths_between(piece, target);
		if (false == fill.empty())
		{
			double added{0.0};
			for (auto const &path : fill)
				added += piece_length(path);
			auto const shift{added - plan_distance(at, target)};
			if (state.from >= station)
				state.from += shift;
			if (state.to >= station)
				state.to += shift;
			state.pieces.insert(state.pieces.begin() + next, fill.begin(), fill.end());
			station += added;
			next += fill.size();
			changed = true;
		}
		++next;
	}
	if (changed)
	{
		WriteLog("Sweep \"" + m_name + "\": the gaps between its pieces filled with the paths which join them");
		define(state);
	}
	return changed;
}

void sweep_node::refresh()
{
	auto const current{m_state};
	define(current);
}

void sweep_node::rebuild_samples()
{
	m_boundsvalid = false;
	m_samples.clear();
	// on a curved body (world.planet) the curve is sampled in the local axes at its first point, where it lies as on the plane: the
	// pieces and the tracks by it are read in that view, and only the place of the sweep goes back into the world
	m_vieworigin = m_state.pieces.empty() ? glm::dvec3{0.0} : m_state.pieces.front().points[segment_data::point::start];
	world_geometry::view_scope const view{m_vieworigin};
	std::vector<segment_data> before;
	std::vector<segment_data> after;
	if ((m_state.widen || m_state.platform) && false == m_state.pieces.empty())
	{
		before = paths_beyond(turned_piece(m_state.pieces.front()), m_state.pieces);
		after = paths_beyond(m_state.pieces.back(), m_state.pieces);
		std::ranges::transform(before, before.begin(), viewed);
		std::ranges::transform(after, after.begin(), viewed);
	}
	double station{0.0};
	for (auto piece = before.rbegin(); piece != before.rend(); ++piece)
		sample_piece(turned_piece(*piece), m_samples, station);
	auto const head{station};
	auto const first{m_samples.empty() ? std::size_t{0} : m_samples.size() - 1};
	for (auto const &piece : m_state.pieces)
		sample_piece(viewed(piece), m_samples, station);
	auto const last{m_samples.size()};
	for (auto const &piece : after)
		sample_piece(piece, m_samples, station);
	gauge_along(m_samples);
	if (m_state.widen || m_state.platform)
		beside_switches(m_samples);
	// the paths beyond the ends only lead the gauge in, the copies stay on the pieces
	m_samples.erase(m_samples.begin() + last, m_samples.end());
	m_samples.erase(m_samples.begin(), m_samples.begin() + first);
	for (auto &sample : m_samples)
		sample.station -= head;
	m_distances.clear();
	glm::dvec3 previous{0.0};
	for (auto const &sample : m_samples)
	{
		frame at;
		at.widening = sample.widening;
		at.cant = sample.cant;
		glm::dvec3 left{-sample.tangent.z, 0.0, sample.tangent.x};
		left = glm::length(left) > 1e-9 ? glm::normalize(left) : glm::dvec3{-1.0, 0.0, 0.0};
		auto const point{sample.position + left * (m_state.lateral + setback(at))};
		m_distances.push_back(m_distances.empty() ? 0.0 : m_distances.back() + std::max(1e-6, plan_distance(previous, point)));
		previous = point;
	}
	if (false == m_samples.empty())
	{
		location(world_geometry::world_point(frame_at(0.5 * length()).position));
	}
	m_area.radius = -1.f;
}

double sweep_node::length() const
{
	return m_samples.empty() ? 0.0 : m_samples.back().station;
}

double sweep_node::start() const
{
	return m_state.from;
}

double sweep_node::end() const
{
	return m_state.to < 0.0 ? length() : std::max(m_state.to, start());
}

double sweep_node::distance_at(double const Station) const
{
	if (m_samples.size() < 2)
		return Station;
	if (Station <= m_samples.front().station)
		return m_distances.front() + Station - m_samples.front().station;
	if (Station >= m_samples.back().station)
		return m_distances.back() + Station - m_samples.back().station;
	auto const after{static_cast<std::size_t>(std::ranges::upper_bound(m_samples, Station, std::less<>{}, &sample::station) - m_samples.begin())};
	auto const before{after - 1};
	auto const span{m_samples[after].station - m_samples[before].station};
	auto const f{span > 1e-9 ? (Station - m_samples[before].station) / span : 0.0};
	return m_distances[before] + (m_distances[after] - m_distances[before]) * f;
}

double sweep_node::station_at(double const Distance) const
{
	if (m_samples.size() < 2)
		return Distance;
	if (Distance <= m_distances.front())
		return m_samples.front().station + Distance - m_distances.front();
	if (Distance >= m_distances.back())
		return m_samples.back().station + Distance - m_distances.back();
	auto const after{static_cast<std::size_t>(std::ranges::upper_bound(m_distances, Distance) - m_distances.begin())};
	auto const before{after - 1};
	auto const span{m_distances[after] - m_distances[before]};
	auto const f{span > 1e-12 ? (Distance - m_distances[before]) / span : 0.0};
	return m_samples[before].station + (m_samples[after].station - m_samples[before].station) * f;
}

double sweep_node::setback(frame const &At) const
{
	if (false == m_state.widen && false == m_state.platform)
		return 0.0;
	auto const side{m_state.lateral >= 0.0 ? 1 : 0};
	auto const edgeheight{std::max(0.0, m_state.height - gauge::rail_height)};
	auto const widening{At.widening[side] + std::max(0.0, At.cant[side]) * edgeheight / 1.5};
	return m_state.lateral >= 0.0 ? widening : -widening;
}

double sweep_node::rise(frame const &At) const
{
	if (m_state.tilt)
		return rail_head(At.roll, 0.0);
	if (false == m_state.platform)
		return rail_head(At.roll, m_state.lateral);
	// PKP PLK ST-T2 table 3: H = Hi + D/2 -+ D (XB + dbS) / 1500 over the lower rail, with the cant D of the gauge, which
	// changes from 20 m (inner side) and 26 m (outer side) ahead of the cant ramp, as the platform has to. taken as the
	// turn of the edge with the plane of the rail heads, as the table has it only to the first order, and on the outer
	// side, where the edge stays at XB + dbS instead of XB + dbS - dbD, the plane is higher by dbD D / 1500 there
	auto const side{m_state.lateral >= 0.0 ? 1 : 0};
	auto const cant{At.cant[side]};
	auto const lower{rail_head(At.roll, 0.0) - 0.75 * std::abs(std::sin(glm::radians(At.roll)))};
	auto const edgeheight{std::max(0.0, m_state.height - gauge::rail_height)};
	auto const slope{std::clamp(cant / 1.5, -0.5, 0.5)};
	auto const level{std::sqrt(1.0 - slope * slope)};
	auto const across{std::abs(m_state.lateral) + std::abs(setback(At))};
	return lower + 0.5 * std::abs(cant) - (across - edgeheight * slope) * slope / level + edgeheight * (level - 1.0);
}

glm::dvec3 sweep_node::axes(glm::dvec3 const &Vector) const
{
	auto const &definition{m_state};
	auto const needsflip{definition.along_x ? definition.lateral < 0.0 : definition.lateral > 0.0};
	auto const flip{definition.flip != (definition.face && needsflip)};
	glm::dvec3 result{definition.along_x ? Vector.x : Vector.z, definition.along_x ? Vector.z : -Vector.x, Vector.y};
	if (flip)
	{
		result.x = -result.x;
		result.y = -result.y;
	}
	if (definition.mirror)
	{
		result.y = -result.y;
	}
	return result;
}

bool sweep_node::bounds(glm::dvec3 &Low, glm::dvec3 &High, glm::dvec3 &Shift) const
{
	if (false == m_boundsvalid)
	{
		layout laid;
		m_boundsfound = lay_out(*this, laid);
		m_low = laid.low;
		m_high = laid.high;
		m_shift = laid.shift;
		m_edgefar = laid.edge_far;
		m_boundsvalid = true;
	}
	Low = m_low;
	High = m_high;
	Shift = m_shift;
	return m_boundsfound;
}

bool sweep_node::edge_far() const
{
	glm::dvec3 low;
	glm::dvec3 high;
	glm::dvec3 shift;
	return bounds(low, high, shift) && m_edgefar;
}

sweep_node::frame sweep_node::frame_at(double const Station) const
{
	frame result;
	if (m_samples.empty())
	{
		return result;
	}
	auto const found{std::ranges::upper_bound(m_samples, Station, std::less<>{}, &sample::station)};
	auto const after{found == m_samples.end() ? std::prev(found) : found};
	auto const before{after == m_samples.begin() ? after : std::prev(after)};
	auto const span{after->station - before->station};
	auto const f{span > 1e-9 ? std::clamp((Station - before->station) / span, 0.0, 1.0) : 0.0};
	result.position = glm::mix(before->position, after->position, f);
	// beyond the ends the curve goes on straight
	if (Station < m_samples.front().station)
	{
		result.position = m_samples.front().position + m_samples.front().tangent * (Station - m_samples.front().station);
	}
	else if (Station > m_samples.back().station)
	{
		result.position = m_samples.back().position + m_samples.back().tangent * (Station - m_samples.back().station);
	}
	auto forward{glm::mix(before->tangent, after->tangent, f)};
	forward = glm::length(forward) > 1e-9 ? glm::normalize(forward) : glm::dvec3{0.0, 0.0, 1.0};
	glm::dvec3 left{-forward.z, 0.0, forward.x};
	left = glm::length(left) > 1e-9 ? glm::normalize(left) : glm::dvec3{-1.0, 0.0, 0.0};
	glm::dvec3 up{glm::normalize(glm::cross(left, forward))};
	result.roll = before->roll + (after->roll - before->roll) * f;
	for (int side = 0; side < 2; ++side)
	{
		result.widening[side] = before->widening[side] + (after->widening[side] - before->widening[side]) * f;
		result.cant[side] = before->cant[side] + (after->cant[side] - before->cant[side]) * f;
	}
	if (m_state.tilt)
	{
		auto const roll{glm::radians(result.roll)};
		auto const turnedleft{left * std::cos(roll) - up * std::sin(roll)};
		up = up * std::cos(roll) + left * std::sin(roll);
		left = turnedleft;
	}
	result.forward = forward;
	result.left = left;
	result.up = up;
	return result;
}

// models a template is made of, with their placement in the space of the template
std::vector<sweep_node::item> sweep_node::items() const
{
	std::vector<item> result;
	auto const &definition{m_state};
	auto name{definition.model};
	std::ranges::transform(name, name.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	if (false == name.ends_with(".inc"))
	{
		item single;
		single.model = TModelsManager::GetModel(definition.model, false, false);
		if (false == definition.skin.empty() && definition.skin != "none")
			single.skins.assign(definition.skin);
		if (single.model != nullptr)
			result.push_back(single);
		return result;
	}
	cParser parser(definition.model, cParser::buffer_FILE, Global.asCurrentSceneryPath, Global.bLoadTraction, definition.parameters);
	template_reader{parser}.read(result);
	return result;
}

double sweep_node::project(glm::dvec3 const &Point, double &Lateral) const
{
	double best{std::numeric_limits<double>::max()};
	double station{0.0};
	Lateral = 0.0;
	glm::dvec2 const point{Point.x, Point.z};
	for (std::size_t i = 1; i < m_samples.size(); ++i)
	{
		glm::dvec2 const a{m_samples[i - 1].position.x, m_samples[i - 1].position.z};
		glm::dvec2 const b{m_samples[i].position.x, m_samples[i].position.z};
		auto const ab{b - a};
		auto const length2{glm::dot(ab, ab)};
		if (length2 < 1e-12)
			continue;
		auto const t{std::clamp(glm::dot(point - a, ab) / length2, 0.0, 1.0)};
		auto const distance{glm::length(point - (a + ab * t))};
		if (distance < best)
		{
			best = distance;
			station = m_samples[i - 1].station + (m_samples[i].station - m_samples[i - 1].station) * t;
			auto const side{ab.x * (point - a).y - ab.y * (point - a).x};
			Lateral = side >= 0.0 ? distance : -distance;
		}
	}
	return station;
}

double sweep_node::model_length() const
{
	std::vector<laid_model> models;
	gather_models(*this, models);
	double low{std::numeric_limits<double>::max()};
	double high{-std::numeric_limits<double>::max()};
	for (auto const &model : models)
		for (auto const &part : model.parts)
			for (auto const &vertex : part.vertices)
			{
				auto const along{m_state.along_x ? vertex.position.x : vertex.position.z};
				low = std::min(low, along);
				high = std::max(high, along);
			}
	return high > low ? high - low : 0.0;
}

std::vector<scene::shape_node> sweep_node::create_shapes() const
{
	std::vector<scene::shape_node> shapes;
	auto const &definition{m_state};
	if (m_samples.size() < 2)
		return shapes;
	// in the view the samples were taken in (rebuild_samples()), where the vertical is +y; the copies go back into the world at the end
	world_geometry::view_scope const view{m_vieworigin};
	layout laid;
	if (false == lay_out(*this, laid))
		return shapes;
	auto &pieces{laid.models};
	auto const &low{laid.low};
	auto const own{laid.high.x - low.x};
	auto const first{distance_at(start())};
	auto const stretch{distance_at(end()) - first};
	if (own < 1e-3 || stretch < 1e-3)
		return shapes;
	if (definition.bend)
		slice_bent(*this, pieces, low.x);
	auto const run{run_of_copies(*this, pieces, own, first, stretch)};
	std::vector<shape_batch> batches;
	for (std::size_t copy = 0; copy < run.count; ++copy)
	{
		auto const base{run.first + run.spacing * static_cast<double>(copy)};
		for (auto const &model : pieces)
		{
			// a model which doesn't bend stands upright at its point: the place of its origin along the curve
			auto const anchor{axes(model.origin) + laid.shift};
			auto const stand{upright(frame_at(station_at(definition.bend ? base + (anchor.x - low.x) * run.scale : base)))};
			place_copy(*this, model, {model.bent, base, low.x, run.scale, laid.shift, anchor.x, stand}, batches);
		}
	}
	for (auto &entry : batches)
	{
		if (entry.vertices.empty())
			continue;
		toWorld(entry.vertices);
		scene::shape_node shape;
		shape.make_terrain(entry.material, std::move(entry.vertices), glm::dvec3{0.0});
		shape.lighting(entry.lighting);
		shape.translucent(entry.translucent);
		shapes.emplace_back(std::move(shape));
	}
	return shapes;
}

void sweep_node::show()
{
	if (m_merged || m_shapes.shown() || m_editorremoved)
	{
		return;
	}
	m_shapes.show(create_shapes(), location());
}

void sweep_node::hide()
{
	m_shapes.hide();
}

float sweep_node::radius_() const
{
	return static_cast<float>(0.5 * length() + std::abs(m_state.lateral) + 25.0);
}

void sweep_node::serialize_(std::ostream &Output) const
{
	// TODO: implement
}

void sweep_node::deserialize_(std::istream &Input)
{
	// TODO: implement
}

void sweep_node::export_as_text_(std::ostream &Output) const
{
	auto const &sweep{m_state};
	Output << "sweep " << sweep.model << ' ' << (sweep.skin.empty() ? std::string{"none"} : sweep.skin) << ' ';
	Output << "mode " << (sweep.bend ? "bend" : "repeat") << ' ';
	export_place(Output, sweep);
	if (sweep.along_x)
	{
		Output << "axis x ";
	}
	for (auto const &property : flag_properties)
	{
		if (sweep.*(property.member) == property.value)
			Output << property.name << ' ';
	}
	if (false == sweep.parameters.empty())
	{
		Output << "parameters " << sweep.parameters.size() << ' ';
		for (auto const &parameter : sweep.parameters)
			Output << (parameter.empty() ? std::string{"none"} : parameter) << ' ';
	}
	export_anchors(Output, sweep);
	if (sweep.scale != glm::dvec3{1.0})
	{
		Output << "scale " << sweep.scale.x << ' ' << sweep.scale.y << ' ' << sweep.scale.z << ' ';
	}
	auto const precision{Output.precision(std::numeric_limits<double>::digits10)};
	for (auto const &piece : sweep.pieces)
	{
		auto const &start{piece.points[segment_data::point::start]};
		auto const &control1{piece.points[segment_data::point::control1]};
		auto const &control2{piece.points[segment_data::point::control2]};
		auto const &end{piece.points[segment_data::point::end]};
		Output << "\npiece " << start.x << ' ' << start.y << ' ' << start.z << ' ' << piece.rolls[0] << ' ' << control1.x << ' ' << control1.y << ' ' << control1.z << ' ' << control2.x << ' ' << control2.y << ' ' << control2.z << ' '
		       << end.x << ' ' << end.y << ' ' << end.z << ' ' << piece.rolls[1] << ' ' << piece.radius;
	}
	Output.precision(precision);
	Output << "\nendsweep\n";
}

void sweep_table::create_geometry(scene::scratch_data &Scratchpad) const
{
	if (simulation::Region == nullptr)
	{
		return;
	}
	for (auto *sweep : m_items)
	{
		if (sweep == nullptr)
		{
			continue;
		}
		if (sweep->bridge())
		{
			if (Global.editor_session)
				sweep->mark_dirty();
		}
		else if (sweep->definition().widen || sweep->definition().platform)
		{
			sweep->refresh();
		}
		if (Global.editor_session)
		{
			// scenery opened for editing: the copies are kept apart, so they can be changed later
			sweep->show();
			continue;
		}
		for (auto const &shape : sweep->create_shapes())
		{
			simulation::Region->insert(shape, Scratchpad, false);
		}
		sweep->merged(true);
	}
}
