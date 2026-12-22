#include "stdafx.h"
#include "doctest.h"

#include "model/t3dwriter.h"
#include "scratch.h"
#include "utilities/parser.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// the models the editor writes in the text format of the simulator (model/t3dwriter.h): read back with the parser of the
// game, token by token in the order TSubModel::Load takes them, so a model which reads here is one the game reads

namespace
{

struct ReadSubmodel
{
	std::string parent;
	std::string type;
	std::string name;
	std::string map;
	std::string selfIllum;
	std::map<std::string, double, std::less<>> light; // the parameters of a light point, by their names
	std::array<double, 16> transform{};
	std::vector<std::array<double, 8>> vertices; // x y z, normal, u v; in the axes of the models
};

std::string next(cParser &Parser, bool const ToLower = true)
{
	return Parser.getToken<std::string>(ToLower);
}

double number(cParser &Parser)
{
	return Parser.getToken<double>();
}

void readMeshColours(cParser &Parser, ReadSubmodel &Submodel)
{
	for (std::string_view const key : {"ambient:", "diffuse:", "specular:"})
	{
		REQUIRE(next(Parser) == key);
		for (int i = 0; i < 3; ++i)
		{
			number(Parser);
		}
	}
	REQUIRE(next(Parser) == "selfillum:");
	Submodel.selfIllum = next(Parser);
	REQUIRE(next(Parser) == "wire:");
	next(Parser);
	REQUIRE(next(Parser) == "wiresize:");
	number(Parser);
	REQUIRE(next(Parser) == "opacity:");
	number(Parser);
	REQUIRE(next(Parser) == "map:");
	Submodel.map = next(Parser, false);
}

void readLight(cParser &Parser, ReadSubmodel &Submodel)
{
	REQUIRE(next(Parser) == "diffuse:");
	for (int i = 0; i < 3; ++i)
	{
		number(Parser);
	}
	REQUIRE(next(Parser) == "selfillum:");
	Submodel.selfIllum = next(Parser);
	// the parameters, each a name and a value: the first seven in this order, as TSubModel::Load reads them, then the
	// optional ones it knows by their names
	for (std::string_view const key : {"nearattenstart:", "nearattenend:", "usenearatten:", "farattendecaytype:", "fardecayradius:", "falloffangle:", "hotspotangle:", "hotspotpower:", "lightonly:"})
	{
		REQUIRE(next(Parser) == key);
		auto const flag{key == "usenearatten:" || key == "lightonly:"};
		Submodel.light[std::string{key}] = flag ? static_cast<double>(next(Parser) == "true") : number(Parser);
	}
}

void readVertices(cParser &Parser, ReadSubmodel &Submodel)
{
	REQUIRE(next(Parser) == "numverts:");
	auto const count{static_cast<std::size_t>(number(Parser))};
	REQUIRE(count % 3 == 0);
	for (std::size_t i = 0; i < count; ++i)
	{
		if (i % 3 == 0)
		{
			REQUIRE(number(Parser) == doctest::Approx(-1.0));
		}
		std::array<double, 8> vertex{};
		for (auto &value : vertex)
		{
			value = number(Parser);
		}
		Submodel.vertices.push_back(vertex);
	}
}

std::vector<ReadSubmodel> readModel(std::string const &Text)
{
	std::vector<ReadSubmodel> submodels;
	cParser parser{Text};
	while (true)
	{
		auto const token{next(parser)};
		if (token.empty())
		{
			break;
		}
		REQUIRE(token == "parent:");
		auto &submodel{submodels.emplace_back()};
		submodel.parent = next(parser, false);
		REQUIRE(next(parser) == "type:");
		submodel.type = next(parser);
		REQUIRE(next(parser) == "name:");
		submodel.name = next(parser, false);
		REQUIRE(next(parser) == "anim:");
		REQUIRE(next(parser) == "false");
		if (submodel.type == "mesh")
		{
			readMeshColours(parser, submodel);
		}
		else
		{
			REQUIRE(submodel.type == "freespotlight");
			readLight(parser, submodel);
		}
		REQUIRE(next(parser) == "maxdistance:");
		number(parser);
		REQUIRE(next(parser) == "mindistance:");
		number(parser);
		REQUIRE(next(parser) == "transform:");
		for (auto &value : submodel.transform)
		{
			value = number(parser);
		}
		if (submodel.type == "mesh")
		{
			readVertices(parser, submodel);
		}
	}
	return submodels;
}

ReadSubmodel const &named(std::vector<ReadSubmodel> const &Submodels, std::string_view Name)
{
	auto const found{std::ranges::find(Submodels, Name, &ReadSubmodel::name)};
	REQUIRE(found != Submodels.end());
	return *found;
}

// a concrete pole 10 m high with a lamp on it, the way the power lines will make one
t3d::Model poleWithLamp()
{
	t3d::Model model;
	auto &pole{model.Mesh("pole", {}, "elektryczne/slup_beton")};
	t3d::Builder{pole, 2.0}.Frustum({.base = {0.0, 0.0, 0.0}, .axis = {0.0, 1.0, 0.0}, .length = 10.0, .baseRadius = 0.15, .topRadius = 0.08, .segments = 16, .uRepeat = 1.0, .caps = true});
	auto &body{model.Mesh("lamp_body", "pole", {}, {150, 150, 150})};
	t3d::Builder{body, 1.0}.Bar({0.0, 9.8, 0.0}, {0.0, 9.8, 0.6}, 0.25, 0.12);
	auto &on{model.Mesh(t3d::LightOnName, "lamp_body", {}, {255, 220, 160})};
	on.selfIllum = t3d::SelfIllumAlways;
	t3d::Builder{on, 1.0}.Quad({-0.1, 9.79, 0.4}, {0.1, 9.79, 0.4}, {0.1, 9.79, 0.6}, {-0.1, 9.79, 0.6}, {0.0, -1.0, 0.0});
	auto &off{model.Mesh(t3d::LightOffName, "lamp_body", {}, {200, 200, 200})};
	t3d::Builder{off, 1.0}.Quad({-0.1, 9.79, 0.4}, {0.1, 9.79, 0.4}, {0.1, 9.79, 0.6}, {-0.1, 9.79, 0.6}, {0.0, -1.0, 0.0});
	model.Light({.name = "lamp.star",
	             .parent = std::string{t3d::LightOnName},
	             .position = {0.0, 9.75, 0.5},
	             .direction = {0.0, -1.0, 0.0},
	             .colour = {255.0, 214.0, 170.0},
	             .falloffAngle = 140.0,
	             .hotspotAngle = 70.0,
	             .hotspotPower = 85.0,
	             .farDecayRadius = 40.0,
	             .maxDistance = 1500.0,
	             .minDistance = 0.0});
	return model;
}

} // namespace

TEST_CASE("t3d writer: a pole with a lamp reads back as the game reads models")
{
	auto const model{poleWithLamp()};
	auto const submodels{readModel(model.Text({0.0, 0.0, 0.0}))};
	REQUIRE(submodels.size() == 5);
	// the meshes first, each after its parent, then the light under the mesh the lights of an instance switch on
	CHECK(named(submodels, "pole").parent == "none");
	CHECK(named(submodels, "lamp_body").parent == "pole");
	CHECK(named(submodels, "Light_On00").parent == "lamp_body");
	CHECK(named(submodels, "Light_Off00").parent == "lamp_body");
	CHECK(named(submodels, "lamp.star").parent == "Light_On00");
	CHECK(named(submodels, "lamp.star").type == "freespotlight");
	CHECK(named(submodels, "pole").map == "elektryczne/slup_beton");
	CHECK(named(submodels, "lamp_body").map == "none");
	CHECK(named(submodels, "Light_On00").selfIllum == "true");
	CHECK(named(submodels, "Light_Off00").selfIllum == "false");
	// the parameters of the light, as the parser of the game takes them (the angles are of the whole cone)
	auto const &light{named(submodels, "lamp.star").light};
	CHECK(light.at("falloffangle:") == doctest::Approx(140.0));
	CHECK(light.at("hotspotangle:") == doctest::Approx(70.0));
	CHECK(light.at("hotspotpower:") == doctest::Approx(85.0));
	CHECK(light.at("fardecayradius:") == doctest::Approx(40.0));
	CHECK(light.at("lightonly:") == doctest::Approx(0.0));
}

TEST_CASE("t3d writer: the points go into the axes of the models")
{
	t3d::Model model;
	auto &part{model.Mesh("part")};
	t3d::Builder{part, 1.0}.Triangle({1.0, 2.0, 3.0}, {2.0, 2.0, 3.0}, {1.0, 2.0, 4.0}, {0.0, 1.0, 0.0});
	auto const submodels{readModel(model.Text({1.0, 0.0, 0.0}))};
	REQUIRE(submodels.size() == 1);
	auto const &vertices{submodels.front().vertices};
	REQUIRE(vertices.size() == 3);
	// x the other way, the height third; given from the origin
	CHECK(vertices[0][0] == doctest::Approx(0.0));
	CHECK(vertices[0][1] == doctest::Approx(3.0));
	CHECK(vertices[0][2] == doctest::Approx(2.0));
	// the face turned up in the scenery faces along +z of the model
	for (auto const &vertex : vertices)
	{
		CHECK(vertex[3] == doctest::Approx(0.0));
		CHECK(vertex[4] == doctest::Approx(0.0));
		CHECK(vertex[5] == doctest::Approx(1.0));
	}
}

namespace
{

// the light of a model shining that way (in the axes of the scenery) turns the -z of its transform there
void checkLightAxes(glm::dvec3 const &Direction)
{
	t3d::Model model;
	model.Mesh(t3d::LightOnName);
	model.Light({.name = "lamp.star", .parent = std::string{t3d::LightOnName}, .position = {2.0, 8.0, 1.0}, .direction = Direction});
	auto const submodels{readModel(model.Text({0.0, 0.0, 0.0}))};
	auto const &transform{named(submodels, "lamp.star").transform};
	// a row of the text is a column of the matrix: the third one the axis z, the fourth the place
	glm::dvec3 const xAxis{transform[0], transform[1], transform[2]};
	glm::dvec3 const yAxis{transform[4], transform[5], transform[6]};
	glm::dvec3 const zAxis{transform[8], transform[9], transform[10]};
	glm::dvec3 const shine{-Direction.x, Direction.z, Direction.y};
	CHECK(glm::dot(-zAxis, glm::normalize(shine)) == doctest::Approx(1.0).epsilon(1e-3));
	CHECK(glm::dot(xAxis, yAxis) == doctest::Approx(0.0).epsilon(1e-3));
	CHECK(glm::length(glm::cross(xAxis, yAxis) - zAxis) == doctest::Approx(0.0).epsilon(1e-3));
	CHECK(transform[12] == doctest::Approx(-2.0));
	CHECK(transform[13] == doctest::Approx(1.0));
	CHECK(transform[14] == doctest::Approx(8.0));
}

} // namespace

TEST_CASE("t3d writer: a light shines along -z of its transform")
{
	checkLightAxes({0.0, -1.0, 0.0});
	// a lamp tilted 15 degrees off the pole, as the catalogues give it
	checkLightAxes({0.0, -std::cos(std::numbers::pi / 12.0), std::sin(std::numbers::pi / 12.0)});
	checkLightAxes({1.0, 0.0, 0.0});
}

TEST_CASE("t3d writer: a straight down light has the transform of the lamps modelled by hand")
{
	t3d::Model model;
	model.Mesh(t3d::LightOnName);
	model.Light({.name = "lamp.star", .parent = std::string{t3d::LightOnName}, .position = {0.0, 0.5, 0.0}});
	// the submodels kept: a reference into the vector readModel() gives back would outlive it
	auto const submodels{readModel(model.Text({0.0, 0.0, 0.0}))};
	auto const &transform{named(submodels, "lamp.star").transform};
	std::array<double, 16> const expected{1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.5, 1.0};
	for (std::size_t i = 0; i < expected.size(); ++i)
	{
		CHECK(transform[i] == doctest::Approx(expected[i]));
	}
}

TEST_CASE("t3d writer: a cone is as wide as given at both ends, its normals out of the side")
{
	t3d::Model model;
	auto &part{model.Mesh("cone")};
	t3d::FrustumShape const shape{.base = {0.0, 0.0, 0.0}, .axis = {0.0, 1.0, 0.0}, .length = 12.0, .baseRadius = 0.25, .topRadius = 0.07, .segments = 12, .uRepeat = 1.0, .caps = false};
	t3d::Builder{part, 1.0}.Frustum(shape);
	CHECK(model.Triangles() == 24);
	for (std::size_t i = 0; i < part.points.size(); ++i)
	{
		auto const &point{part.points[i]};
		auto const radius{std::hypot(point.x, point.z)};
		CHECK(radius == doctest::Approx(std::lerp(shape.baseRadius, shape.topRadius, point.y / shape.length)).epsilon(1e-6));
		auto const &normal{part.normals[i]};
		CHECK(glm::length(normal) == doctest::Approx(1.0));
		CHECK(glm::dot(normal, glm::dvec3{point.x, 0.0, point.z}) > 0.0);
		// the side narrows to the top: its normals lean up
		CHECK(normal.y > 0.0);
	}
	// every triangle faces the way its normals do
	for (std::size_t i = 0; i < part.points.size(); i += 3)
	{
		auto const face{glm::cross(part.points[i + 1] - part.points[i], part.points[i + 2] - part.points[i])};
		CHECK(glm::dot(face, part.normals[i]) > 0.0);
	}
	auto withCaps{shape};
	withCaps.caps = true;
	t3d::Model closed;
	t3d::Builder{closed.Mesh("cone"), 1.0}.Frustum(withCaps);
	CHECK(closed.Triangles() == 48);
}

TEST_CASE("t3d writer: the same model gives the same text")
{
	CHECK(poleWithLamp().Text({0.0, 0.0, 0.0}) == poleWithLamp().Text({0.0, 0.0, 0.0}));
	// and no "-0.0000" for what rounds to nothing
	CHECK(poleWithLamp().Text({0.0, 0.0, 0.0}).find("-0.0000") == std::string::npos);
}

TEST_CASE("t3d writer: names and paths are single tokens of the text")
{
	t3d::Model model;
	auto &part{model.Mesh("part one;x", {}, "elektryczne\\slup beton")};
	CHECK(part.name == "part_one_x");
	CHECK(part.material == "elektryczne/slup_beton");
	// asked again by the name and the material it was given, the same part
	CHECK(&model.Mesh("part one;x", {}, "elektryczne\\slup beton") == &part);
}

TEST_CASE("t3d writer: parents are made before their children")
{
	t3d::Model model;
	CHECK_THROWS_AS(model.Mesh("child", "missing"), std::invalid_argument);
	CHECK_THROWS_AS(model.Mesh(""), std::invalid_argument);
	model.Mesh("root");
	CHECK_NOTHROW(model.Mesh("child", "root"));
	CHECK_THROWS_AS(model.Light({.name = "lamp.star", .parent = "missing"}), std::invalid_argument);
	CHECK_THROWS_AS(model.Light({.name = "", .parent = "root"}), std::invalid_argument);
}

TEST_CASE("t3d writer: an empty part is left out unless something is under it")
{
	t3d::Model model;
	auto &root{model.Mesh("root")};
	t3d::Builder{root, 1.0}.Bar({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.1, 0.1);
	model.Mesh("unused", "root");
	model.Mesh(t3d::LightOnName, "root");
	model.Light({.name = "lamp.star", .parent = std::string{t3d::LightOnName}});
	auto const submodels{readModel(model.Text({0.0, 0.0, 0.0}))};
	CHECK(std::ranges::find(submodels, "unused", &ReadSubmodel::name) == submodels.end());
	CHECK(named(submodels, "Light_On00").vertices.empty());
	// a second part without a parent is a root too, not a part of the first one
	t3d::Model loose;
	t3d::Builder{loose.Mesh("first"), 1.0}.Bar({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.1, 0.1);
	t3d::Builder{loose.Mesh("second"), 1.0}.Bar({0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}, 0.1, 0.1);
	CHECK(named(readModel(loose.Text({0.0, 0.0, 0.0})), "second").parent == "none");
}

TEST_CASE("t3d writer: every parent in the text is a part written before it, also when the first part is left out")
{
	// the loader takes a parent only from the parts it has read so far (TModel3d::LoadFromTextFile)
	auto const parentsWrittenBefore{[](std::vector<ReadSubmodel> const &Submodels) {
		std::vector<std::string> written;
		for (auto const &submodel : Submodels)
		{
			if (submodel.parent != "none" && std::ranges::find(written, submodel.parent) == written.end())
			{
				return false;
			}
			written.push_back(submodel.name);
		}
		return true;
	}};
	t3d::Model model;
	model.Mesh("empty");
	t3d::Builder{model.Mesh("body"), 1.0}.Bar({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.1, 0.1);
	auto const &group{model.Mesh("group")};
	t3d::Builder{model.Mesh("leaf", "group"), 1.0}.Bar({0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}, 0.1, 0.1);
	t3d::Builder{model.Mesh("twig", "leaf"), 1.0}.Bar({0.0, 2.0, 0.0}, {1.0, 2.0, 0.0}, 0.1, 0.1);
	model.Mesh(t3d::LightOnName, "group");
	model.Light({.name = "lamp.star", .parent = std::string{t3d::LightOnName}});
	auto const submodels{readModel(model.Text({0.0, 0.0, 0.0}))};
	CHECK(group.points.empty());
	CHECK(std::ranges::find(submodels, "empty", &ReadSubmodel::name) == submodels.end());
	CHECK(named(submodels, "body").parent == "none");
	CHECK(named(submodels, "group").parent == "none");
	CHECK(named(submodels, "leaf").parent == "group");
	CHECK(named(submodels, "twig").parent == "leaf");
	CHECK(named(submodels, "Light_On00").parent == "group");
	CHECK(parentsWrittenBefore(submodels));
}

TEST_CASE("t3d writer: the file is written into a folder made for it")
{
	test::scratch_folder const folder{"t3dwriter"};
	auto const path{folder.root() / "models" / "generated" / "pole.t3d"};
	auto const model{poleWithLamp()};
	REQUIRE(model.Write(path, {0.0, 0.0, 0.0}));
	std::ifstream file{path, std::ios::binary};
	std::stringstream content;
	content << file.rdbuf();
	CHECK(content.str() == model.Text({0.0, 0.0, 0.0}));
}

TEST_CASE("t3d writer: a file is replaced whole, nothing left beside it; a failed write leaves what was there")
{
	test::scratch_folder const folder{"t3dwriter_replace"};
	auto const path{folder.root() / "pole.t3d"};
	{
		std::ofstream old{path, std::ios::binary};
		old << "an older model";
	}
	auto const model{poleWithLamp()};
	REQUIRE(model.Write(path, {0.0, 0.0, 0.0}));
	std::ifstream file{path, std::ios::binary};
	std::stringstream content;
	content << file.rdbuf();
	CHECK(content.str() == model.Text({0.0, 0.0, 0.0}));
	// only the model in the folder: the temporary file is gone
	CHECK(std::distance(std::filesystem::directory_iterator{folder.root()}, std::filesystem::directory_iterator{}) == 1);
	// a folder in the way of the file: it can't be written, the folder stays, nothing is left beside it
	auto const blocked{folder.root() / "blocked.t3d"};
	std::filesystem::create_directories(blocked / "inside");
	CHECK_FALSE(model.Write(blocked, {0.0, 0.0, 0.0}));
	CHECK(std::filesystem::is_directory(blocked / "inside"));
	CHECK(std::distance(std::filesystem::directory_iterator{folder.root()}, std::filesystem::directory_iterator{}) == 2);
}

TEST_CASE("t3d writer: a mesh asked for again is the same one only with the same parent, material and colour")
{
	t3d::Model model;
	auto &body{model.Mesh("body", {}, "concrete", {168, 166, 160})};
	model.Mesh("group");
	// the same again: the same mesh, nothing new made
	CHECK(&model.Mesh("body", {}, "concrete", {168, 166, 160}) == &body);
	CHECK(model.Meshes().size() == 2);
	// anything else would come out of the text other than asked: refused, the mesh as it was
	CHECK_THROWS_AS(model.Mesh("body", "group", "concrete", {168, 166, 160}), std::invalid_argument);
	CHECK_THROWS_AS(model.Mesh("body", {}, "steel", {168, 166, 160}), std::invalid_argument);
	CHECK_THROWS_AS(model.Mesh("body", {}, "concrete", {255, 255, 255}), std::invalid_argument);
	CHECK(model.Meshes().size() == 2);
	CHECK(body.parent.empty());
	CHECK(body.material == "concrete");
	CHECK(body.colour == glm::ivec3{168, 166, 160});
}

TEST_CASE("t3d writer: a model moves whole")
{
	t3d::Model model;
	t3d::Builder{model.Mesh("body"), 1.0}.Bar({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.1, 0.1);
	auto const text{model.Text({0.0, 0.0, 0.0})};
	auto const moved{std::move(model)};
	CHECK(moved.Text({0.0, 0.0, 0.0}) == text);
}

namespace
{

// a light of the sample model's lamp, another one, with one value changed
template <typename Spoil> void spoiltLight(t3d::Model &Model, Spoil const &Change)
{
	t3d::SpotLight light{.name = "spoilt.star",
	                     .parent = std::string{t3d::LightOnName},
	                     .position = {0.0, 9.75, 0.5},
	                     .direction = {0.0, -1.0, 0.0},
	                     .colour = {255.0, 214.0, 170.0},
	                     .falloffAngle = 140.0,
	                     .hotspotAngle = 70.0,
	                     .hotspotPower = 85.0,
	                     .farDecayRadius = 40.0,
	                     .maxDistance = 1500.0,
	                     .minDistance = 0.0};
	Change(light);
	Model.Light(light);
}

} // namespace

TEST_CASE("t3d writer: a value that isn't finite is refused, naming its part, and no file is written")
{
	auto const nan{std::numeric_limits<double>::quiet_NaN()};
	auto const infinity{std::numeric_limits<double>::infinity()};
	// each value spoilt in turn, of a mesh and of a light
	std::vector<std::pair<std::string, std::function<void(t3d::Model &)>>> const spoilt{
	    {"pole", [nan](t3d::Model &Model) { Model.Mesh("pole", {}, "elektryczne/slup_beton").points.front().y = nan; }},
	    {"pole", [infinity](t3d::Model &Model) { Model.Mesh("pole", {}, "elektryczne/slup_beton").normals.front().x = infinity; }},
	    {"pole", [](t3d::Model &Model) { Model.Mesh("pole", {}, "elektryczne/slup_beton").uvs.front().x = std::numeric_limits<float>::quiet_NaN(); }},
	    {"pole", [infinity](t3d::Model &Model) { Model.Mesh("pole", {}, "elektryczne/slup_beton").maxDistance = infinity; }},
	    {"spoilt.star", [nan](t3d::Model &Model) { spoiltLight(Model, [nan](t3d::SpotLight &Light) { Light.position.z = nan; }); }},
	    {"spoilt.star", [nan](t3d::Model &Model) { spoiltLight(Model, [nan](t3d::SpotLight &Light) { Light.direction.y = nan; }); }},
	    {"spoilt.star", [infinity](t3d::Model &Model) { spoiltLight(Model, [infinity](t3d::SpotLight &Light) { Light.hotspotPower = infinity; }); }},
	    {"spoilt.star", [nan](t3d::Model &Model) { spoiltLight(Model, [nan](t3d::SpotLight &Light) { Light.falloffAngle = nan; }); }},
	    {"spoilt.star", [nan](t3d::Model &Model) { spoiltLight(Model, [nan](t3d::SpotLight &Light) { Light.colour.g = nan; }); }}};
	test::scratch_folder const folder{"t3dwriter_finite"};
	auto const path{folder.root() / "pole.t3d"};
	{
		std::ofstream old{path, std::ios::binary};
		old << "an older model";
	}
	for (auto const &[part, spoil] : spoilt)
	{
		auto model{poleWithLamp()};
		spoil(model);
		INFO(part);
		CHECK_THROWS_WITH_AS(model.Text({0.0, 0.0, 0.0}), doctest::Contains(part.c_str()), std::invalid_argument);
		CHECK_FALSE(model.Write(path, {0.0, 0.0, 0.0}));
	}
	// what was there stays, nothing beside it
	{
		// closed before the write below: Windows doesn't replace a file that is open
		std::ifstream file{path, std::ios::binary};
		std::stringstream content;
		content << file.rdbuf();
		CHECK(content.str() == "an older model");
	}
	CHECK(std::distance(std::filesystem::directory_iterator{folder.root()}, std::filesystem::directory_iterator{}) == 1);
	// a whole model writes as before
	CHECK(poleWithLamp().Write(path, {0.0, 0.0, 0.0}));
}

TEST_CASE("t3d writer: a bent tube is closed at its bends, its pieces meeting in one ring")
{
	t3d::Model model;
	auto &part{model.Mesh("arm")};
	int constexpr segments{12};
	double constexpr radius{0.025};
	// up, round a right angle in three pieces, then out along x
	std::vector<glm::dvec3> const axis{{0.0, 0.0, 0.0}, {0.0, 0.3, 0.0}, {0.05, 0.42, 0.0}, {0.17, 0.47, 0.0}, {0.5, 0.47, 0.0}};
	t3d::Builder{part, 1.0}.Tube(axis, radius, segments, 1.0, false);
	CHECK(model.Triangles() == 2 * segments * (axis.size() - 1));
	// at each inner point the side of the piece before and of the one after end on the same points: no gap
	for (std::size_t k = 1; k + 1 < axis.size(); ++k)
	{
		std::vector<glm::dvec3> joint; // "near" is a macro of windows.h
		for (auto const &point : part.points)
		{
			if (glm::distance(point, axis[k]) < 2.0 * radius
			    && std::ranges::none_of(joint, [&point](glm::dvec3 const &Other) { return glm::distance(Other, point) < 1e-9; }))
				joint.push_back(point);
		}
		CHECK(joint.size() == static_cast<std::size_t>(segments));
	}
	// straight pieces keep the radius; every triangle faces the way its normals do
	for (auto const &point : part.points)
	{
		if (point.y < 0.25)
			CHECK(std::hypot(point.x, point.z) == doctest::Approx(radius).epsilon(1e-9));
	}
	for (std::size_t i = 0; i < part.points.size(); i += 3)
	{
		auto const face{glm::cross(part.points[i + 1] - part.points[i], part.points[i + 2] - part.points[i])};
		CHECK(glm::dot(face, part.normals[i]) > 0.0);
	}
	t3d::Model closed;
	t3d::Builder{closed.Mesh("arm"), 1.0}.Tube(axis, radius, segments, 1.0, true);
	CHECK(closed.Triangles() == 2 * segments * (axis.size() - 1) + 2 * segments);
}

TEST_CASE("t3d writer: a model of the game is taken in under a placed part, a light may be under a part it brings")
{
	t3d::Model model;
	auto &mount{model.Mesh("mount")};
	// x along +z of the scenery, up along +y: in the axes of the models x is the scenery's z, z its height
	mount.frame = t3d::Frame{glm::dvec3{1.0, 2.0, 3.0}, glm::dvec3{0.0, 0.0, 1.0}, glm::dvec3{0.0, 1.0, 0.0}};
	CHECK_THROWS_AS(model.Light({.name = "early", .parent = "light_on01"}), std::invalid_argument);
	model.Include({"elektryczne/l/oprawa.t3d", "mount", {"1", "01"}, {"light_on01"}});
	model.Light({.name = "star", .parent = "light_on01"});
	CHECK_THROWS_AS(model.Include({"x.t3d", "nowhere", {}, {}}), std::invalid_argument);
	CHECK_THROWS_AS(model.Include({"x y.t3d", "mount", {}, {}}), std::invalid_argument);
	CHECK_THROWS_AS(model.Include({"x.t3d", "mount", {"end"}, {}}), std::invalid_argument);
	auto const text{model.Text(glm::dvec3{0.0})};
	// the placed part is written though it holds no points: a model is under it
	auto const placed{text.find("Name: mount")};
	REQUIRE(placed != std::string::npos);
	auto const transform{text.find("Transform:", placed)};
	REQUIRE(transform != std::string::npos);
	// its x is the scenery's z (the models' y), its y square to it, its z the height, at (-1, 3, 2)
	CHECK(text.substr(transform, 140).find("Transform:\n 0.0000 1.0000 0.0000 0.0000\n -1.0000 0.0000 0.0000 0.0000\n 0.0000 0.0000 1.0000 0.0000\n -1.0000 3.0000 2.0000 1.0000\n") == 0);
	auto const include{text.find("include elektryczne/l/oprawa.t3d mount 1 01 end")};
	REQUIRE(include != std::string::npos);
	CHECK(placed < include);
	CHECK(include < text.find("Name: star"));
	// points in a placed part are refused
	mount.points.emplace_back(0.0, 0.0, 0.0);
	CHECK_THROWS_AS((void)model.Text(glm::dvec3{0.0}), std::invalid_argument);
}

TEST_CASE("t3d writer: a light under a placed part is written in its frame")
{
	t3d::Model model;
	auto &mount{model.Mesh("mount")};
	t3d::Frame const frame{glm::dvec3{1.0, 2.0, 3.0}, glm::dvec3{0.0, 0.0, 1.0}, glm::dvec3{0.0, 1.0, 0.0}};
	mount.frame = frame;
	model.Include({"oprawa.t3d", "mount", {"1", "01"}, {"light_on01"}});
	// half a metre along the mount and 10 cm below it, shining down, given in the axes of the scenery
	model.Light({.name = "star", .parent = "light_on01", .position = glm::dvec3{1.0, 1.9, 3.5}, .direction = glm::dvec3{0.0, -1.0, 0.0}, .within = frame});
	auto const text{model.Text(glm::dvec3{0.0})};
	auto const transform{text.find("Transform:", text.find("Name: star"))};
	REQUIRE(transform != std::string::npos);
	// in the frame: x along it, z up; the light shines down its -z
	CHECK(text.substr(transform, 140).find("Transform:\n 0.0000 -1.0000 0.0000 0.0000\n 1.0000 0.0000 0.0000 0.0000\n 0.0000 0.0000 1.0000 0.0000\n 0.5000 0.0000 -0.1000 1.0000\n") == 0);
}
