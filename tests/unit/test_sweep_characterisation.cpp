#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"
#include "logcapture.h"
#include "scene_renderer.h"
#include "scenery_stubs.h"
#include "scratch.h"

#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "world/Sweep.h"
#include "world/worldgeometry.h"

#include <array>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the models laid along curves (world/Sweep.cpp): their definitions read and written back, the widening of the gauge along them with
// the tracks beyond their ends and the switches beside them, the gaps between their pieces filled with tracks, the models they are
// made of, and the copies. everything goes into texts whole, which are kept in data/sweep

namespace {

std::string text_of(glm::dvec3 const &Vector) { return test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z); }
std::string text_of(glm::vec3 const &Vector) { return test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z); }
std::string text_of(std::array<double, 2> const &Pair) { return test::number(Pair[0]) + " " + test::number(Pair[1]); }

std::string text_of(segment_data const &Piece) {
	std::string text{"piece"};
	for (auto const &point : Piece.points) {
		text += " (" + text_of(point) + " )";
	}
	return text + " rolls " + test::number(Piece.rolls[0]) + " " + test::number(Piece.rolls[1]) + " radius " + test::number(Piece.radius) + "\n";
}

std::string text_of(sweep_node::state const &State) {
	std::ostringstream text;
	text << "model [" << State.model << "] skin [" << State.skin << "] bend " << State.bend << " step " << test::number(State.step) << " range " << test::number(State.from) << " " << test::number(State.to)
	     << " offset " << test::number(State.lateral) << " " << test::number(State.height) << "\nalong_x " << State.along_x << " flip " << State.flip << " mirror " << State.mirror << " tilt " << State.tilt
	     << " face " << State.face << " widen " << State.widen << " platform " << State.platform << " anchors " << State.side_anchor << " " << State.height_anchor << " point " << text_of(State.point)
	     << " scale " << text_of(State.scale) << "\nparameters";
	for (auto const &parameter : State.parameters) {
		text << " [" << parameter << "]";
	}
	text << "\n";
	for (auto const &piece : State.pieces) {
		text << text_of(piece);
	}
	return text.str();
}

std::string logged(test::log_capture const &Log) {
	std::string text;
	for (auto const &line : Log.lines()) {
		text += "log " + line + "\n";
	}
	return text;
}

// a line put down piece after piece in the plan and in its height, as a track is built
class line {
  public:
	line(glm::dvec3 const &Start, double const Heading) : m_at{Start}, m_heading{Heading} {}

	// Radius: 0 straight, above 0 to the left of the line (+x at the heading 0), below to the right
	segment_data go(double const Length, double const Radius = 0.0, std::array<float, 2> const &Rolls = {}, double const Grade = 0.0) {
		segment_data piece;
		piece.rolls = Rolls;
		auto const angle{Radius == 0.0 ? 0.0 : Length / Radius};
		auto const middle{m_heading + 0.5 * angle};
		auto const chord{Radius == 0.0 ? Length : 2.0 * Radius * std::sin(0.5 * angle)};
		auto const control{Radius == 0.0 ? Length / 3.0 : 4.0 / 3.0 * std::tan(0.25 * angle) * Radius};
		auto const end{m_at + glm::dvec3{std::sin(middle) * chord, Grade * Length, std::cos(middle) * chord}};
		auto const next{m_heading + angle};
		piece.points = {m_at, control * glm::dvec3{std::sin(m_heading), Grade, std::cos(m_heading)}, -control * glm::dvec3{std::sin(next), Grade, std::cos(next)}, end};
		m_at = end;
		m_heading = next;
		return piece;
	}
	glm::dvec3 const &at() const { return m_at; }
	double heading() const { return m_heading; }

  private:
	glm::dvec3 m_at;
	double m_heading;
};

segment_data turned(segment_data const &Piece) {
	segment_data result{Piece};
	result.points = {Piece.points[segment_data::point::end], Piece.points[segment_data::point::control2], Piece.points[segment_data::point::control1], Piece.points[segment_data::point::start]};
	result.rolls = {-Piece.rolls[1], -Piece.rolls[0]};
	return result;
}

sweep_node::state platform_by(std::vector<segment_data> const &Pieces, double const Lateral = 1.725, double const Height = 0.55) {
	sweep_node::state state;
	state.model = "platform.t3d";
	state.widen = true;
	state.lateral = Lateral;
	state.height = Height;
	state.pieces = Pieces;
	return state;
}

// the curve of the sweep as it's laid out by: what it is every few metres, a little beyond its ends as well
std::string curve_of(sweep_node const &Sweep, double const Every = 4.7) {
	std::ostringstream text;
	text << "length " << test::number(Sweep.length()) << " location " << text_of(Sweep.location()) << " range " << test::number(Sweep.start()) << " " << test::number(Sweep.end()) << "\n";
	// added up rather than worked out from the number of the step, as the kept texts have the stations to the last digit
	auto station{-6.3};
	while (station < Sweep.length() + 7.0) {
		auto const frame{Sweep.frame_at(station)};
		text << "at " << test::number(station) << " widening " << text_of(frame.widening) << " cant " << text_of(frame.cant) << " setback " << test::number(Sweep.setback(frame)) << " rise "
		     << test::number(Sweep.rise(frame)) << " distance " << test::number(Sweep.distance_at(station)) << "\n";
		station += Every;
	}
	return text.str();
}

std::string curve_of(sweep_node::state const &State, double const Every = 4.7) {
	test::log_capture const log;
	sweep_node sweep{scene::node_data{}};
	sweep.define(State);
	return curve_of(sweep, Every) + logged(log);
}

// models put together of submodels, kept for the life of the object
class model_shop {
  public:
	explicit model_shop(test::scene_renderer_scope const &Renderer) : m_renderer{Renderer} {}
	~model_shop() { test::models().clear(); }
	model_shop(model_shop const &) = delete;
	model_shop &operator=(model_shop const &) = delete;

	TSubModel &submodel(std::string_view const Name, material_handle const Material, gfx::vertex_array const &Vertices = {}, gfx::index_array const &Indices = {}) {
		auto &made{*m_submodels.emplace_back(std::make_unique<TSubModel>())};
		made.pName = Name;
		made.m_material = Material;
		made.eType = GL_TRIANGLES;
		if (false == Vertices.empty()) {
			made.m_geometry.handle = m_renderer->keep(Vertices, Indices);
		}
		return made;
	}
	void place(TSubModel &Submodel, glm::mat4 const &Transform, bool const Flagged = true) {
		auto &matrix{*m_matrices.emplace_back(std::make_unique<float4x4>())};
		for (int i = 0; i < 16; ++i) {
			matrix.e[i] = Transform[i / 4][i % 4];
		}
		Submodel.fMatrix = &matrix;
		if (Flagged) {
			Submodel.iFlags |= 0x8000;
		}
	}
	void model(std::string const &Name, TSubModel &Root) {
		auto &made{*m_models.emplace_back(std::make_unique<TModel3d>())};
		made.Root = &Root;
		test::models()[Name] = &made;
	}

  private:
	test::scene_renderer_scope const &m_renderer;
	std::vector<std::unique_ptr<TSubModel>> m_submodels;
	std::vector<std::unique_ptr<float4x4>> m_matrices;
	std::vector<std::unique_ptr<TModel3d>> m_models;
};

gfx::basic_vertex vertex(glm::vec3 const &Position, glm::vec3 const &Normal = {0.f, 1.f, 0.f}) { return {Position, Normal, {Position.x * 0.25f, Position.z * 0.5f}}; }

std::string text_of(std::vector<scene::shape_node> const &Shapes) {
	std::ostringstream text;
	text << "shapes " << Shapes.size() << "\n";
	for (auto const &shape : Shapes) {
		auto const &data{shape.data()};
		text << "shape material " << data.material << " translucent " << data.translucent << " diffuse " << test::number(data.lighting.diffuse.x) << " ambient " << test::number(data.lighting.ambient.y) << " specular "
		     << test::number(data.lighting.specular.z) << " vertices " << data.vertices.size() << "\n";
		for (auto const &vertex : data.vertices) {
			text << text_of(vertex.position) << " / " << text_of(vertex.normal) << " / " << test::number(vertex.texture.x) << " " << test::number(vertex.texture.y) << "\n";
		}
	}
	return text.str();
}

} // namespace

// the definition -----------------------------------------------------------------------------------------------------------

TEST_CASE("sweep: a definition read and written back") {
	test::scenery_scope const scenery;
	std::string const piece{"piece 1 2 3 0.5 0 0 10 0 0 -10 4 2.5 33 -1.25 300 "};
	std::vector<std::string> const properties{
	    "",
	    "mode bend",
	    "mode repeat",
	    "mode other",
	    "step 2.5",
	    "step -1",
	    "range 1.5 20.25",
	    "range 0 0",
	    "range 0 -1",
	    "range 3 -1",
	    "offset 1.725 0.55",
	    "offset 0 0.3",
	    "offset -2 0",
	    "axis x",
	    "axis z",
	    "flip",
	    "mirror",
	    "tilt",
	    "widen",
	    "platform",
	    "noface",
	    "flip mirror tilt noface widen platform axis x mode repeat",
	    "parameters 3 One two none",
	    "parameters 0",
	    "parameters -2",
	    "parameters 2 a b parameters 1 c",
	    "anchor origin origin",
	    "anchor near bottom",
	    "anchor origin top",
	    "anchor far top",
	    "anchor centre edge",
	    "anchor point point",
	    "anchor bad worse",
	    "anchor point origin point 1 2 3",
	    "anchor near point point 1 2 3",
	    "point 0.1 0.2 0.3",
	    "scale 2 1 0.5",
	    "scale 1 1 1",
	    "unknown flip",
	    "step 2 unknown 7 offset 1 2",
	};
	std::string text;
	for (auto const &property : properties) {
		for (auto const &[pieces, end] : {std::pair{piece, "endsweep next words"}, std::pair{property.empty() ? std::string{} : piece + piece, ""}}) {
			auto const definition{"Model.t3d skin " + property + " " + pieces + end};
			test::log_capture const log;
			cParser parser{definition};
			sweep_node sweep{scene::node_data{.name = "of the test"}};
			sweep.import_from(parser, glm::dvec3{100.0, 0.0, -50.0});
			std::ostringstream exported;
			exported.precision(7);
			sweep.export_as_text(exported);
			exported << 1.0 / 3.0;
			text += "definition " + definition + "\n" + text_of(sweep.definition()) + "length " + test::number(sweep.length()) + " left";
			for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>()) {
				text += " [" + token + "]";
			}
			text += "\n" + logged(log) + "exported " + exported.str() + "\n\n";
		}
	}
	// what only the editor sets: no skin, an empty parameter, anchors out of their range
	sweep_node::state state;
	state.model = "model.inc";
	state.skin = "";
	state.parameters = {"", "p"};
	state.side_anchor = 7;
	state.height_anchor = -3;
	state.pieces = {line{glm::dvec3{1.0 / 3.0, 0.1, 1e6 / 7.0}, 0.0}.go(12.0)};
	sweep_node sweep{scene::node_data{}};
	sweep.define(state);
	std::ostringstream exported;
	sweep.export_as_text(exported);
	text += exported.str();
	test::check_golden_text("sweep/definition", text);
}

// the gauge along the curve ------------------------------------------------------------------------------------------------

TEST_CASE("sweep: the frames of the curve") {
	std::string text;
	line route{glm::dvec3{10.0, 5.0, -20.0}, 0.3};
	auto state{platform_by({route.go(20.0, 0.0, {0.f, 0.f}, 0.01), route.go(35.0, 250.0, {0.f, 4.f}), route.go(15.0, -190.0, {4.f, -2.f})})};
	for (int variant = 0; variant < 8; ++variant) {
		state.widen = variant % 2 == 0;
		state.platform = variant % 4 > 1;
		state.tilt = variant > 5;
		state.lateral = variant < 4 ? 1.725 : -1.725;
		state.height = variant % 3 == 0 ? 0.0 : 0.96;
		sweep_node sweep{scene::node_data{}};
		sweep.define(state);
		text += "variant " + std::to_string(variant) + "\n" + curve_of(sweep, 9.1);
		auto const frame{sweep.frame_at(41.0)};
		text += "frame " + text_of(frame.position) + " forward " + text_of(frame.forward) + " left " + text_of(frame.left) + " up " + text_of(frame.up) + " roll " + test::number(frame.roll) + "\n";
		double lateral{0.0};
		auto const station{sweep.project(frame.position + 3.0 * frame.left, lateral)};
		text += "projected " + test::number(station) + " " + test::number(lateral) + " station " + test::number(sweep.station_at(sweep.distance_at(33.3))) + "\n";
	}
	// a straight with no control points of its own
	segment_data straight;
	straight.points[segment_data::point::start] = {4.0, 1.0, 5.0};
	straight.points[segment_data::point::end] = {16.0, 2.0, 21.0};
	straight.rolls = {1.f, 3.f};
	text += "no control points\n" + curve_of(platform_by({straight}));
	text += "no pieces\n" + curve_of(platform_by({}));
	sweep_node const empty{scene::node_data{}};
	text += curve_of(empty);
	test::check_golden_text("sweep/frames", text);
}

TEST_CASE("sweep: the tracks beyond the ends lead the gauge in") {
	std::string text;
	line start{glm::dvec3{120.0, 0.0, 130.0}, 0.2};
	auto const own{start.go(30.0)};
	auto const state{platform_by({own})};
	auto const at{own.points[segment_data::point::end]};
	auto const heading{start.heading()};
	auto const described = [&text, &state](std::string const &Name) { text += "==== " + Name + "\n" + curve_of(state); };
	{
		test::scenery_scope const none{false};
		described("no region");
	}
	{
		test::scenery_scope scenery;
		described("no tracks");
		scenery.track({own});
		described("its own track");
	}
	{
		test::scenery_scope scenery;
		scenery.track({turned(own)});
		line beyond{at, heading};
		scenery.track({beyond.go(8.0, 300.0)});
		scenery.track({turned(beyond.go(9.0, 250.0, {0.f, 3.f}))});
		scenery.track({beyond.go(40.0, 190.0, {3.f, 3.f})});
		scenery.track({beyond.go(40.0, -150.0)});
		described("a curve in pieces after the end");
		line before{own.points[segment_data::point::start], heading + std::numbers::pi};
		scenery.track({before.go(50.0, -200.0, {2.f, 5.f})});
		described("and one before the start");
	}
	for (bool const straightfirst : {true, false}) {
		test::scenery_scope scenery;
		auto const straight{line{at, heading}.go(60.0)};
		auto const branch{line{at, heading}.go(30.0, -190.0)};
		scenery.track(straightfirst ? std::vector{straight, branch} : std::vector{branch, straight}, tt_Switch);
		described(straightfirst ? "a switch, its straight path first" : "a switch, its straight path second");
	}
	{
		test::scenery_scope scenery;
		scenery.no_track(at);
		auto const curve{line{at, heading}.go(60.0, 200.0)};
		scenery.track({curve}).m_editorremoved = true;
		scenery.track({curve}).iCategoryFlag = 2;
		described("a removed track and a road");
		scenery.track({line{at + glm::dvec3{0.0, 0.0, 0.02}, heading}.go(60.0, 200.0)});
		scenery.track({line{at, heading + 0.6}.go(60.0, 200.0)});
		scenery.track({line{at, heading + 3.0}.go(60.0, 200.0)});
		described("tracks which don't go on from the end");
		scenery.track({curve}).iCategoryFlag = 3;
		described("and one which does");
	}
	{
		test::scenery_scope scenery;
		line loop{at, heading};
		for (int i = 0; i < 4; ++i) {
			scenery.track({loop.go(6.0, 12.0 / std::numbers::pi)});
		}
		described("a loop");
	}
	{
		test::scenery_scope scenery;
		line ring{at, heading};
		std::vector<segment_data> pieces;
		for (int i = 0; i < 4; ++i) {
			pieces.push_back(ring.go(15.0, 30.0 / std::numbers::pi));
			scenery.track({i % 2 == 0 ? pieces.back() : turned(pieces.back())});
		}
		text += "==== a ring of its own pieces\n" + curve_of(platform_by(pieces));
	}
	{
		test::scenery_scope scenery;
		line chain{at, heading};
		for (int i = 0; i < 20; ++i) {
			scenery.track({chain.go(1.0, i < 12 ? 0.0 : 190.0)});
		}
		described("short tracks, more than are looked through");
	}
	{
		test::scenery_scope scenery;
		line edge{glm::dvec3{0.0, 0.0, 249980.0}, 0.0};
		auto const last{edge.go(30.0)};
		scenery.track({last});
		scenery.track({edge.go(30.0, 200.0)});
		text += "==== the end out of the region\n" + curve_of(platform_by({last}));
	}
	test::check_golden_text("sweep/beyond", text);
}

TEST_CASE("sweep: the switches beside the curve widen the gauge") {
	std::string text;
	glm::dvec3 const zero{40.0, 1.0, 60.0};
	auto const described = [&text](std::string const &Name, std::vector<segment_data> const &Pieces) {
		for (auto const &[lateral, height] : {std::pair{1.725, 0.96}, std::pair{-1.725, 0.96}, std::pair{1.6, 0.1}}) {
			auto state{platform_by(Pieces, lateral, height)};
			state.platform = height < 0.5;
			text += "==== " + Name + " lateral " + test::number(lateral) + " height " + test::number(height) + "\n" + curve_of(state, 6.1);
		}
	};
	// the switch starts on the line at Station, leads along the line or against it, and its second path leaves to one side
	auto const laid = [&zero](double const Station, double const Heading, bool const Along, double const Radius, double const Aside = 0.0) {
		glm::dvec3 const forward{std::sin(Heading), 0.0, std::cos(Heading)};
		glm::dvec3 const point{zero + Station * forward + Aside * glm::dvec3{-forward.z, 0.0, forward.x}};
		auto const heading{Along ? Heading : Heading + std::numbers::pi};
		return std::vector{line{point, heading}.go(27.0), line{point, heading}.go(27.0, Radius)};
	};
	auto const heading{0.4};
	std::vector const straight{line{zero, heading}.go(70.0)};
	for (bool const along : {true, false}) {
		for (double const radius : {190.0, -190.0}) {
			test::scenery_scope scenery;
			auto const paths{laid(32.3, heading, along, radius)};
			scenery.track(paths, tt_Switch);
			auto const name{std::string{along ? "along" : "against"} + (radius > 0.0 ? " to the left" : " to the right")};
			described("a switch " + name, straight);
			line branch{paths[1].points[segment_data::point::end], heading + (along ? 0.0 : std::numbers::pi) + 27.0 / radius};
			scenery.track({branch.go(12.0, radius, {0.f, 3.f})});
			scenery.track({turned(branch.go(40.0, -radius, {3.f, 0.f}))});
			described("a switch with a track beyond " + name, straight);
		}
	}
	{
		test::scenery_scope scenery;
		scenery.no_track(zero);
		scenery.track(laid(32.3, heading, true, 190.0), tt_Switch).m_editorremoved = true;
		scenery.track(laid(32.3, heading, true, 190.0), tt_Normal);
		scenery.track({line{zero, heading}.go(27.0, 190.0)}, tt_Switch);
		scenery.track(laid(-20.0, heading, true, 190.0), tt_Switch);
		scenery.track(laid(95.0, heading, false, 190.0), tt_Switch);
		scenery.track(laid(-20.0, heading, true, 190.0, -20.0), tt_Switch);
		scenery.track(laid(80.0, heading, false, 190.0, 20.0), tt_Switch);
		scenery.track(laid(32.3, heading, true, 190.0, 0.8), tt_Switch);
		scenery.track(laid(32.3, heading, true, 190.0, 0.2), tt_Switch);
		scenery.track(laid(32.3, heading + 0.0, true, 190.0, -0.2), tt_Switch);
		described("switches which don't count", straight);
		scenery.track(laid(32.3, heading, true, 190.0, 0.03), tt_Switch);
		described("and one a little aside", straight);
	}
	{
		test::scenery_scope scenery;
		auto paths{laid(20.0, heading, true, 190.0)};
		paths[0] = line{paths[0].points[segment_data::point::start], heading + 0.9}.go(27.0);
		scenery.track(paths, tt_Switch);
		described("a switch with a path across", straight);
	}
	{
		test::scenery_scope scenery;
		line route{zero, heading};
		std::vector const pieces{route.go(120.0, 0.0, {0.f, 2.f}), route.go(110.0, 600.0, {2.f, 5.f}), route.go(60.0, 600.0, {5.f, 0.f})};
		scenery.track(laid(40.0, heading, true, 190.0), tt_Switch);
		scenery.track(laid(75.0, heading, false, -300.0), tt_Switch);
		described("two switches by a long curve", pieces);
	}
	test::check_golden_text("sweep/switches", text);
}

TEST_CASE("sweep: on a curved body") {
	auto const plane{world_geometry::current_body()}; // NOSONAR(cpp:S6032) a reference would follow the body the test puts in its place
	test::scene_renderer_scope const renderer;
	model_shop shop{renderer};
	shop.model("platform.t3d", shop.submodel("root", 0, {vertex({0.f, 0.f, 0.f}), vertex({1.f, 0.f, 0.f}), vertex({0.f, 1.f, 1.f})}));
	std::string text;
	for (bool const curved : {false, true}) {
		glm::dvec3 origin{0.0};
		glm::dmat3 out{1.0};
		if (curved) {
			world_geometry::set_current_body(world_geometry::body::fictional_planet());
			auto const &body{world_geometry::current_body()};
			origin = body.surface_along(glm::dvec3{0.0, 1.0, 0.02});
			out = glm::transpose(world_geometry::local_frame(body, origin));
		}
		test::scenery_scope scenery;
		auto const placed = [&origin, &out](segment_data Piece) {
			Piece.transform([&origin, &out](glm::dvec3 const &Point) { return origin + out * Point; }, [&out](glm::dvec3 const &Vector) { return out * Vector; });
			return Piece;
		};
		line route{glm::dvec3{0.0}, 0.4};
		auto const own{route.go(50.0, 0.0)};
		scenery.track({placed(route.go(60.0, 200.0, {0.f, 3.f}))});
		scenery.track({placed(line{own.points[segment_data::point::start], 0.4}.go(27.0)), placed(line{own.points[segment_data::point::start], 0.4}.go(27.0, 190.0))}, tt_Switch);
		sweep_node sweep{scene::node_data{}};
		auto state{platform_by({placed(own)})};
		state.step = 9.0;
		sweep.define(state);
		text += std::string{curved ? "on the body" : "on the plane"} + "\n" + text_of(sweep.create_shapes());
		for (int step = 0; step * 5.0 < sweep.length() + 2.0; ++step) {
			auto const station{step * 5.0};
			auto const frame{sweep.frame_at(station)};
			text += "at " + test::number(station) + " place " + text_of(frame.position) + " widening " + text_of(frame.widening) + " cant " + text_of(frame.cant) + "\n";
		}
	}
	world_geometry::set_current_body(plane);
	test::check_golden_text("sweep/body", text);
}

// the gaps between the pieces ----------------------------------------------------------------------------------------------

TEST_CASE("sweep: the gaps between the pieces filled with the tracks which join them") {
	std::string text;
	line route{glm::dvec3{-30.0, 0.0, 15.0}, -0.5};
	auto const first{route.go(20.0)};
	auto const gap1{route.go(15.0, 300.0, {0.f, 2.f})};
	auto const gap2{route.go(18.0, 300.0, {2.f, 1.f})};
	auto const second{route.go(25.0)};
	auto const between{route.go(12.0, -250.0)};
	auto const third{route.go(10.0)};
	auto const described = [&text](std::string const &Name, std::vector<segment_data> const &Pieces, double const From = 0.0, double const To = -1.0) {
		test::log_capture const log;
		sweep_node sweep{scene::node_data{.name = Name}};
		auto state{platform_by(Pieces)};
		state.widen = false;
		state.from = From;
		state.to = To;
		sweep.define(state);
		auto const changed{sweep.bridge()};
		text += "==== " + Name + " range " + test::number(From) + " " + test::number(To) + "\nchanged " + std::to_string(static_cast<int>(changed)) + " length " + test::number(sweep.length()) + "\n" + text_of(sweep.definition()) + logged(log);
	};
	{
		test::scenery_scope const none;
		described("no gap", {first, gap1, gap2, second});
		described("no pieces", {});
		described("one piece", {first});
		described("no tracks", {first, second});
	}
	{
		test::scenery_scope scenery;
		scenery.no_track(gap1.points[segment_data::point::start]);
		scenery.track({first});
		scenery.track({gap1});
		scenery.track({turned(gap2)});
		scenery.track({second});
		described("two tracks in the gap", {first, second});
		described("two tracks in the gap", {first, second}, 5.0, 12.0);
		described("two tracks in the gap", {first, second}, 5.0, 60.0);
		described("two tracks in the gap", {first, second}, 54.0, 60.0);
		described("the second gap stays", {first, second, third}, 54.0, 75.0);
		scenery.track({between});
		described("two gaps", {first, second, third}, 54.0, 75.0);
		described("the first gap filled already", {first, gap1, gap2, second, third}, 54.0, 85.0);
	}
	{
		test::scenery_scope scenery;
		scenery.track({gap1}).m_editorremoved = true;
		scenery.track({gap2});
		described("a removed track in the gap", {first, second});
	}
	{
		test::scenery_scope scenery;
		auto const at{first.points[segment_data::point::end]};
		scenery.track({gap1, line{at, -0.5}.go(15.0, -190.0)}, tt_Switch);
		scenery.track({line{at, 1.2}.go(33.0)});
		scenery.track({gap2});
		described("a switch and a crossing in the gap", {first, second});
	}
	{
		test::scenery_scope scenery;
		scenery.track({first, turned(first)}, tt_Cross);
		scenery.track({gap1});
		described("a dead end", {first, second});
	}
	{
		test::scenery_scope scenery;
		line crumbs{first.points[segment_data::point::end], -0.5};
		scenery.track({crumbs.go(0.009)});
		scenery.track({crumbs.go(0.009)});
		scenery.track({crumbs.go(8.0)});
		described("crumbs of tracks in the gap", {first, line{crumbs}.go(10.0)});
	}
	{
		test::scenery_scope scenery;
		line chain{first.points[segment_data::point::end], -0.5};
		for (int i = 0; i < 24; ++i) {
			scenery.track({chain.go(1.0)});
			if (i == 18 || i == 19 || i == 20) {
				described(std::to_string(i + 1) + " tracks in the gap", {first, line{chain}.go(10.0)});
			}
		}
	}
	test::check_golden_text("sweep/bridge", text);
}

// the copies ---------------------------------------------------------------------------------------------------------------

namespace {

// two triangles across the sides of a piece of a platform, a low one under its far side
gfx::vertex_array slab(float const Length, float const Width, float const Height) {
	return {vertex({0.1f, Height, 0.2f}), vertex({0.1f, Height, Length + 0.2f}, {0.1f, 0.9f, 0.f}), vertex({Width + 0.1f, Height + 0.05f, 0.2f}, {0.f, 0.9f, 0.3f}),
	        vertex({Width + 0.1f, 0.3f, Length + 0.2f}, {1.f, 0.f, 0.f}), vertex({Width + 0.1f, Height, 0.7f}, {1.f, 0.f, 0.2f}), vertex({0.2f, 0.12f, 0.4f}, {0.f, 0.f, 0.f})};
}

std::string laid_of(sweep_node const &Sweep) {
	glm::dvec3 low;
	glm::dvec3 high;
	glm::dvec3 shift;
	auto const found{Sweep.bounds(low, high, shift)};
	return "bounds " + std::to_string(static_cast<int>(found)) + (found ? " " + text_of(low) + " / " + text_of(high) + " / " + text_of(shift) : std::string{}) + " far " + std::to_string(static_cast<int>(Sweep.edge_far())) + " length " +
	       test::number(Sweep.model_length()) + "\n";
}

std::string laid_of(sweep_node::state const &State, bool const Shapes = true) {
	test::log_capture const log;
	sweep_node sweep{scene::node_data{.name = "of the test"}};
	sweep.define(State);
	return laid_of(sweep) + (Shapes ? text_of(sweep.create_shapes()) : std::string{}) + logged(log);
}

std::string items_of(sweep_node::state const &State) {
	test::log_capture const log;
	sweep_node sweep{scene::node_data{}};
	sweep.define(State);
	std::ostringstream text;
	for (auto const &item : sweep.items()) {
		text << "item";
		for (auto const &[name, model] : test::models()) {
			text << (model == item.model ? " " + name : std::string{});
		}
		text << " skins";
		for (auto const skin : item.skins.replacable_skins) {
			text << " " << skin;
		}
		text << " transform";
		for (int i = 0; i < 16; ++i) {
			text << " " << test::number(item.transform[i / 4][i % 4]);
		}
		text << "\n";
	}
	return text.str() + logged(log);
}

struct scenery_path_guard {
	explicit scenery_path_guard(std::string_view const Path) { Global.asCurrentSceneryPath = Path; }
	~scenery_path_guard() { Global.asCurrentSceneryPath = before; }
	scenery_path_guard(scenery_path_guard const &) = delete;
	scenery_path_guard &operator=(scenery_path_guard const &) = delete;
	std::string before{Global.asCurrentSceneryPath};
};

} // namespace

TEST_CASE("sweep: the models of a template") {
	test::scenery_scope const scenery;
	test::scene_renderer_scope const renderer;
	model_shop shop{renderer};
	shop.model("one.t3d", shop.submodel("root", 0));
	shop.model("two.t3d", shop.submodel("root", 0));
	test::scratch_folder const folder{"sweep_templates"};
	folder.write("row.inc", "origin 1 2 3\n"
	                        "node -1 0 none model 4 0 0 30 one.t3d none 1 lights endmodel\n"
	                        "origin 10 0 0 rotate 5 40 15\n"
	                        "node -1 0 none model 4 0 1 30 two.t3d (p1) endmodel\n"
	                        "node -1 0 none model (p2) 0 1 0 one.t3d *2 endmodel\n"
	                        "endorigin rotate 0 0 0\n"
	                        "node -1 0 none triangles skin 0 0 0 0 1 0 0 0 1 1 1 0 1 0 0 1 endtri\n"
	                        "node -1 0 none lines 0 0 0 1 1 0 0 1 1 1 endline\n"
	                        "node -1 0 none sound 1 2 3 a.wav endsound\n"
	                        "node -1 0 none memcell 1 2 3 a 0 0 none endmemcell\n"
	                        "node -1 0 none track normal 1 2 3 end\n"
	                        "node -1 200 none model 0 0 0 0 one.t3d none endmodel\n"
	                        "node 500 -1 none model 0 0 0 0 one.t3d none endmodel\n"
	                        "node -1 0 none model 0 0 0 0 absent.t3d none endmodel\n"
	                        "endorigin endorigin endorigin\n"
	                        "node -1 0 none model 1 1 1 90 two.t3d skin endmodel\n"
	                        "word node -1 0 none model 7 7 7 0 one.t3d none\n");
	folder.write("empty.inc", "");
	folder.write("cut.inc", "node -1 0 none model 1 2 3 4 one.t3d");
	folder.write("unended.inc", "node -1 0 none triangles 1 2 3");
	folder.write("unended model.inc", "node -1 0 none model 1 2 3 4 one.t3d none 1 2");
	scenery_path_guard const path{folder.path()};
	std::string text;
	auto state{platform_by({line{glm::dvec3{0.0}, 0.0}.go(20.0)})};
	for (std::string const model : {"one.t3d", "absent.t3d", "ONE.T3D", "row.inc", "empty.inc", "cut.inc", "unended.inc", "unended model.inc", "inc"}) {
		for (std::string const skin : {"none", "", "paint"}) {
			state.model = model;
			state.skin = skin;
			state.parameters = {"brick", "2.5"};
			text += "==== " + model + " [" + skin + "]\n" + items_of(state);
		}
	}
	test::check_golden_text("sweep/templates", text);
}

TEST_CASE("sweep: the parts of the model and what is laid by") {
	test::scenery_scope const scenery;
	test::scene_renderer_scope const renderer;
	model_shop shop{renderer};
	auto const brick{renderer->Fetch_Material("brick", true)};
	auto const glass{renderer->Fetch_Material("glass", true)};
	std::string text;
	// a tree with everything there is to pass over or to take
	auto &root{shop.submodel("root", brick, slab(3.1f, 1.2f, 0.9f))};
	auto &lit{shop.submodel("Light_On00", brick, slab(9.f, 9.f, 9.f))};
	auto &hiddenbylight{shop.submodel("under a light", brick, slab(8.f, 8.f, 8.f))};
	auto &moved{shop.submodel("moved", glass, slab(1.f, 0.4f, 0.3f), {0, 1, 2, 3, 4, 5, 0, 3})};
	auto &unmoved{shop.submodel("a matrix not in use", -1, slab(0.7f, 0.3f, 0.2f))};
	auto &flagged{shop.submodel("no matrix though flagged", -4, slab(0.6f, 0.2f, 0.1f))};
	auto &beyond{shop.submodel("a skin out of the range", -7, slab(0.5f, 0.2f, 0.1f))};
	auto &distant{shop.submodel("a far level of detail", brick, slab(20.f, 20.f, 20.f))};
	auto &spot{shop.submodel("a light", brick, slab(30.f, 20.f, 20.f))};
	auto &empty{shop.submodel("no geometry", brick)};
	auto &few{shop.submodel("too few vertices", brick, {vertex({50.f, 50.f, 50.f}), vertex({60.f, 50.f, 50.f})})};
	auto &bare{shop.submodel("no material", 0, slab(0.4f, 0.4f, 0.4f))};
	auto &child{shop.submodel("child", brick, slab(0.3f, 0.3f, 0.3f))};
	shop.place(moved, glm::rotate(glm::translate(glm::mat4{1.f}, glm::vec3{0.5f, 0.25f, 1.f}), 0.3f, glm::vec3{0.f, 1.f, 0.f}));
	shop.place(unmoved, glm::translate(glm::mat4{1.f}, glm::vec3{100.f, 0.f, 0.f}), false);
	shop.place(child, glm::scale(glm::mat4{1.f}, glm::vec3{2.f, 1.f, 3.f}));
	flagged.iFlags |= 0x4000;
	distant.fSquareMinDist = 1.f;
	spot.eType = 257;
	lit.Child = &hiddenbylight;
	root.Child = &lit;
	lit.Next = &moved;
	moved.Child = &child;
	moved.Next = &unmoved;
	unmoved.Next = &flagged;
	flagged.Next = &beyond;
	beyond.Next = &distant;
	distant.Next = &spot;
	spot.Next = &empty;
	empty.Next = &few;
	few.Next = &bare;
	bare.f4Diffuse = {0.25f, 0.5f, 0.75f, 1.f};
	bare.f4Ambient = {0.1f, 0.3f, 0.2f, 1.f};
	bare.f4Specular = {0.f, 0.f, 0.6f, 1.f};
	shop.model("tree.t3d", root);
	bare.m_geometry.handle.bank = 0;
	auto &none{shop.submodel("no geometry", brick)};
	none.Child = &shop.submodel("nor here", glass);
	shop.model("nothing.t3d", none);
	auto state{platform_by({line{glm::dvec3{0.0}, 0.0}.go(6.4)}, 1.7, 0.2)};
	state.widen = false;
	state.skin = "paint";
	state.model = "tree.t3d";
	state.bend = false;
	state.step = 5.0;
	text += "==== the tree\n" + laid_of(state);
	state.model = "nothing.t3d";
	text += "==== nothing\n" + laid_of(state);
	state.model = "absent.t3d";
	text += "==== absent\n" + laid_of(state);

	// the anchors, by every side and height, for the ways the model can lie
	state.model = "tree.t3d";
	state.point = {0.3, 0.4, 0.5};
	state.scale = {1.5, 0.8, 1.25};
	for (int variant = 0; variant < 32; ++variant) {
		state.bend = variant % 2 == 0;
		state.along_x = (variant & 2) != 0;
		state.flip = (variant & 4) != 0;
		state.mirror = (variant & 8) != 0;
		state.face = (variant & 16) == 0;
		for (double const lateral : {2.0, -2.0, 0.0}) {
			state.lateral = lateral;
			state.side_anchor = variant % 7 - 1;
			state.height_anchor = variant % 6;
			text += "anchors " + std::to_string(variant) + " " + test::number(lateral) + " " + laid_of(state, false);
		}
	}

	// the edges of the models: the top near the curve, and a far side which stands lower or higher than the near one
	auto const box = [&shop, brick](std::string const &Name, float const Nearbottom, float const Farbottom, float const Neartop) {
		shop.model(Name, shop.submodel("root", brick,
		                               {vertex({0.f, Nearbottom, 0.f}), vertex({0.1f, Neartop, 2.f}), vertex({0.25f, Neartop + 0.1f, 1.f}), vertex({1.f, Neartop + 0.4f, 1.f}), vertex({1.9f, Farbottom, 0.f}), vertex({2.f, Farbottom + 0.2f, 2.f})}));
	};
	box("level.t3d", 0.1f, 0.12f, 0.8f);
	box("over.t3d", 0.1f, 0.5f, 0.8f);
	box("under.t3d", 0.5f, 0.1f, 0.8f);
	for (std::string const model : {"level.t3d", "over.t3d", "under.t3d"}) {
		state = platform_by({line{glm::dvec3{0.0}, 0.0}.go(6.4)});
		state.model = model;
		for (int anchor = 0; anchor < 5; ++anchor) {
			state.side_anchor = anchor;
			state.height_anchor = 4 - anchor;
			state.lateral = anchor % 2 == 0 ? 1.0 : -1.0;
			text += model + " " + std::to_string(anchor) + " " + laid_of(state, false);
		}
	}

	// templates: the long models bend, the others stand; with none long enough, or in a row which isn't bent, all of them count
	test::scratch_folder const folder{"sweep_parts"};
	folder.write("mixed.inc", "node -1 0 none model 0 0 0 0 level.t3d none endmodel node -1 0 none model 0.5 0 4 20 tree.t3d none endmodel node -1 0 none model -1 0 1 0 small.t3d none endmodel");
	folder.write("spread.inc", "node -1 0 none model 0 0 0 0 small.t3d none endmodel node -1 0 none model 0 0 9 0 small.t3d none endmodel node -1 0 none model 0 0 4 0 nothing.t3d none endmodel");
	shop.model("small.t3d", shop.submodel("root", glass, slab(0.5f, 0.5f, 1.5f)));
	scenery_path_guard const path{folder.path()};
	for (std::string const model : {"mixed.inc", "spread.inc"}) {
		for (bool const bend : {true, false}) {
			state = platform_by({line{glm::dvec3{0.0}, 0.0}.go(6.4)});
			state.model = model;
			state.bend = bend;
			state.side_anchor = 3;
			state.height_anchor = 3;
			text += "==== " + model + (bend ? " bent\n" : " repeated\n") + laid_of(state);
		}
	}
	test::check_golden_text("sweep/parts", text);
}

TEST_CASE("sweep: the copies along the curve") {
	test::scenery_scope const scenery;
	test::scene_renderer_scope const renderer;
	model_shop shop{renderer};
	auto const brick{renderer->Fetch_Material("brick", true)};
	auto &root{shop.submodel("root", brick, slab(3.1f, 1.2f, 0.9f))};
	auto &second{shop.submodel("second", brick, {vertex({0.f, 0.f, 0.3f}), vertex({0.4f, 0.2f, 0.9f}), vertex({0.2f, 0.4f, 0.6f})})};
	auto &tinted{shop.submodel("tinted", brick, {vertex({0.f, 0.f, 0.f}), vertex({0.f, 0.2f, 0.9f}), vertex({0.2f, 0.4f, 0.6f})})};
	tinted.f4Diffuse = {0.5f, 0.5f, 0.5f, 1.f};
	root.Child = &second;
	second.Next = &tinted;
	shop.model("piece.t3d", root);
	shop.model("post.t3d", shop.submodel("root", renderer->Fetch_Material("glass", true), {vertex({-0.1f, 0.f, 0.f}), vertex({0.1f, 0.f, 0.f}), vertex({0.f, 2.f, 0.1f}, {0.f, 0.f, 1.f})}));
	shop.model("flat.t3d", shop.submodel("root", brick, {vertex({0.f, 0.f, 0.f}), vertex({1.f, 0.f, 0.f}), vertex({0.f, 1.f, 0.f})}));
	test::scratch_folder const folder{"sweep_copies"};
	folder.write("both.inc", "node -1 0 none model 0 0 0 0 piece.t3d none endmodel node -1 0 none model 0.5 0 2.2 20 post.t3d none endmodel");
	scenery_path_guard const path{folder.path()};
	line route{glm::dvec3{10.0, 5.0, -20.0}, 0.3};
	std::vector const pieces{route.go(5.0, 0.0, {0.f, 1.f}, 0.01), route.go(5.2, 60.0, {1.f, 5.f})};
	std::string text;
	auto const described = [&text, &pieces](std::string const &Name, std::string_view const Model, auto const &Change) {
		auto state{platform_by(pieces)};
		state.model = Model;
		state.widen = false;
		Change(state);
		text += "==== " + Name + "\n" + laid_of(state);
	};
	described("bent", "piece.t3d", [](sweep_node::state &) { /* as it is */ });
	described("bent in steps", "piece.t3d", [](sweep_node::state &State) { State.step = 4.4; });
	described("bent, leaning with the cant", "piece.t3d", [](sweep_node::state &State) { State.tilt = true; State.step = 11.0; });
	described("bent, a platform on the other side", "piece.t3d", [](sweep_node::state &State) { State.platform = true; State.lateral = -1.725; State.step = 11.0; });
	described("bent and mirrored", "piece.t3d", [](sweep_node::state &State) { State.mirror = true; State.side_anchor = 1; State.height_anchor = 2; State.step = 11.0; });
	described("bent on a stretch", "piece.t3d", [](sweep_node::state &State) { State.from = 2.0; State.to = 6.0; State.flip = true; });
	described("repeated", "post.t3d", [](sweep_node::state &State) { State.bend = false; State.step = 3.3; });
	described("repeated, widened, leaning and mirrored", "post.t3d", [](sweep_node::state &State) { State.bend = false; State.step = 3.3; State.widen = true; State.tilt = true; State.mirror = true; });
	described("repeated with no step", "post.t3d", [](sweep_node::state &State) { State.bend = false; State.to = 0.31; });
	described("a template bent", "both.inc", [](sweep_node::state &State) { State.step = 5.0; });
	described("a template repeated", "both.inc", [](sweep_node::state &State) { State.bend = false; State.step = 7.0; State.along_x = true; });
	described("a model with no length", "flat.t3d", [](sweep_node::state &) { /* as it is */ });
	described("no stretch", "piece.t3d", [](sweep_node::state &State) { State.from = 3.0; State.to = 3.0; });
	described("no model", "absent.t3d", [](sweep_node::state &) { /* as it is */ });
	described("no curve", "piece.t3d", [](sweep_node::state &State) { State.pieces.clear(); });
	test::check_golden_text("sweep/copies", text);
}

TEST_CASE("sweep: no more copies than the vertices allow") {
	test::scenery_scope const scenery;
	test::scene_renderer_scope const renderer;
	model_shop shop{renderer};
	gfx::index_array indices(2'000'004, 0);
	for (std::size_t i = 0; i < indices.size(); ++i) {
		indices[i] = static_cast<gfx::basic_index>(i % 3);
	}
	shop.model("heavy.t3d", shop.submodel("root", 0, {vertex({0.f, 0.f, 0.f}), vertex({1.f, 0.f, 0.f}), vertex({0.f, 1.f, 1.f})}, indices));
	auto state{platform_by({line{glm::dvec3{0.0}, 0.0}.go(10.0)})};
	state.widen = false;
	state.model = "heavy.t3d";
	state.bend = false;
	state.step = 4.0;
	test::log_capture const log;
	sweep_node sweep{scene::node_data{.name = "of the test"}};
	sweep.define(state);
	auto const shapes{sweep.create_shapes()};
	REQUIRE(shapes.size() == 1);
	CHECK(shapes.front().data().vertices.size() == 2'000'004);
	CHECK(log.lines() == std::vector<std::string>{R"(Bad sweep: "of the test" would make 3 copies of "heavy.t3d", only 1 are made)"});
}
