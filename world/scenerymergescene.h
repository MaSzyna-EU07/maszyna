/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "utilities/functionref.h"
#include "world/budgetcategory.h"
#include "world/scenerymerge.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

// a scenery as a merge works on it (world/scenerymerge.h): its statements as records, each with the transformations it is read with
namespace scenery_merge {

using Parameters = std::vector<std::string>;

// a word and a number of a value, the parameters of the template in their slots
std::string WordOf(world_source_record::Scalar const &value, Parameters const *parameters);
double NumberOf(world_source_record::Scalar const &value, Parameters const *parameters);
// the place of the field in the form of the record, its size where it has none
std::size_t FieldAt(world_source_record::Record const &record, std::string_view name);
// a record of the placement (origin, rotate, scale and their ends) on a line of its own
world_source_record::Piece PlacementPiece(std::string_view form, std::span<double const> numbers = {});
bool IsPlacement(world_source_record::Record const &record, std::string_view form);

// the transformations a statement is read with, as the loader keeps them (scene::scratch_data::location_data)
struct Location {
	std::vector<glm::dvec3> origins;
	std::vector<glm::vec3> scales;
	glm::vec3 rotation{0.f};

	glm::dvec3 Offset() const { return origins.empty() ? glm::dvec3{0.0} : origins.back(); }
	glm::vec3 Scale() const { return scales.empty() ? glm::vec3{1.f} : scales.back(); }
	// a point of a statement in the scenery (scene::origin_transform())
	glm::dvec3 World(glm::dvec3 const &point) const;
	// a vertex of a shape or of lines, which the loader turns about all the axes and doesn't scale
	glm::dvec3 Vertex(glm::dvec3 const &point) const;
	// takes in a record of the placement; false for any other
	bool Take(world_source_record::Record const &record, Parameters const *parameters);
};

// a template of the instances: its body, and what its parameters are for
struct Template {
	struct Use {
		// in a name, as its first part or whole, and as a later part
		std::size_t leads{0};
		std::size_t names{0};
		std::size_t angles{0};
		std::size_t origins{0};
		std::size_t others{0};
	};
	world_source_prefab_records::Body body;
	std::map<std::string, std::uint64_t, std::less<>> nested;
	// by the number of the parameter, (p1) first
	std::vector<Use> uses;
	// something in it has a name
	bool names{false};
	// how an instance is turned about the vertical with the scenery: the parameters its angle is added to, and those holding x and z of
	// its place. not turnable: a rotate or an origin of numbers, or a parameter used for another thing too
	bool turnable{true};
	std::set<std::size_t> angles;
	std::set<std::pair<std::size_t, std::size_t>> places;
	bool leavesRotation{false};
};

class Templates {
public:
	explicit Templates(std::string sceneryFolder) : m_sceneryFolder{std::move(sceneryFolder)} {}
	// of an instance record, of an include directive kept as one (none: not there, or not one of a template)
	Template const *Of(world_source_prefab::Instance const &instance);
	Template const *Named(std::string_view file);
	Template const *Nested(Template const &outer, std::string_view file);

private:
	Template const *add(std::string const &key, world_source_prefab::Definition const &definition);
	void analyse(Template &made);
	void useScalars(Template &made, std::span<world_source_record::Field const> fields, std::vector<world_source_record::Value> const &values, bool top);
	void useNested(Template &made, world_source_record::Record const &include);
	static void turnPlacement(Template &made, world_source_record::Record const &record, bool &fixed);
	void turnNested(Template &made, world_source_record::Record const &include, bool &fixed);

	std::string m_sceneryFolder;
	std::map<std::string, std::unique_ptr<Template>, std::less<>> m_templates;
};

// calls Visit with each record the pieces make, those of the templates included, with where it is read; the records of the placement
// are taken into the location
using Visitor = function_ref<void(world_source_record::Record const &, Location const &, Parameters const *)>;
void Walk(Templates &templates, std::span<world_source_record::Piece const> pieces, Location &location, Parameters const *parameters, Template const *outer, Visitor visit, int depth = 0);

// the template of an instance record or of an include directive kept as a record, and its parameters
struct Included {
	Template const *made{nullptr};
	std::string file;
	Parameters parameters;
	// never left out by the budget of its category (world_source_prefab::Instance::keep)
	bool keep{false};
};
// the budget categories of the models, as a package holds them (world_source::package::categories)
using Categories = std::map<std::string, budget_category::Category, std::less<>>;
bool Includes(world_source_record::Piece const &piece);
Included IncludedBy(Templates &templates, world_source_record::Piece const &piece);
void SetParameters(world_source_record::Piece &piece, Parameters parameters);
// the statements of the template with the parameters put in, in place of its instance, kept as it was, the category of the template that
// of its models; none for a template which can't be read
std::vector<world_source_record::Piece> Expanded(Included const &included, Categories &categories);

// where the thing of the record is, in its own coordinates: its first point; none for one without a place
std::optional<glm::dvec3> PointOf(world_source_record::Record const &record, Parameters const *parameters);
// the paths of a track of the record in the scenery: the four points of each
using Path = std::array<glm::dvec3, 4>;
std::vector<Path> PathsOf(world_source_record::Record const &record, Location const &location, Parameters const *parameters);
bool IsRail(world_source_record::Record const &record);
glm::dvec3 PathPoint(Path const &path, double at);

// a statement, or a group of them, with the text ahead of it
struct Item {
	std::shared_ptr<std::vector<world_source_record::Piece> const> pieces;
	Location location;
	std::size_t layer{0};
	bool surroundings{false};
	// a statement of the loader the records don't tell
	bool opaque{false};
	bool rails{false};
	// a part of the logic without a place of its own that counts: its place gives the region alone
	bool logic{false};
	std::optional<glm::dvec3> anchor;
	// of an entry of the catenary: the file it was in, whose names are its own (Scene::catenarySources); noSource for any other
	static constexpr std::size_t noSource{static_cast<std::size_t>(-1)};
	std::size_t source{noSource};
};

// the scenario: its pieces in their order, and where its maps were
struct ScenarioPiece {
	world_source_record::Piece piece;
	// a map (a package) stood ahead of it
	bool mapAhead{false};
};

class Scene {
public:
	std::string sceneryFolder;
	std::string name;
	world_geometry::SceneryGeoreference georeference;
	// the files of the maps, relative to the folder of the sceneries; one included at two places is there twice
	std::vector<std::string> layers;
	std::vector<Item> items;
	std::vector<ScenarioPiece> scenario;
	bool mapAtEnd{false};
	std::vector<TrackLine> lines;
	std::vector<TrackEnd> ends;
	// the files the entries of the catenary come from, as the anchors name them: those the directives read (catenary <file>) and the
	// files of the map with entries straight in them
	std::vector<std::string> catenarySources;
	std::optional<std::vector<std::string>> stored;
	std::shared_ptr<Templates> templates;
	Categories categories;
	std::size_t opaque{0};
	// a package of it or its scenario holds a model of the tracks (world_source::package::model), which the new scenery doesn't get
	bool trackModel{false};
	// the file of the catenary read now, among catenarySources
	std::size_t sourceRead{Item::noSource};

	std::string Read(std::string const &folder, std::string const &scenarioName, Progress *progress);
	// the statements of the pieces as items of the layer, read from the location on
	void Add(std::vector<world_source_record::Piece> const &pieces, Location &location, std::size_t layer, bool surroundings);
	std::size_t CatenarySource(std::string_view file);
	// the scenery placed in the coordinates of another
	void Place(Placement const &placement, Scene &result) const;
	void FindEnds(std::vector<char> const *dropped = nullptr);
	// the item with other pieces in the place of its own
	static void SetPieces(Item &item, std::vector<world_source_record::Piece> pieces);

private:
	void addItem(std::vector<world_source_record::Piece> pieces, Location &location, std::size_t layer, bool surroundings, bool opaqueItem);
	std::string readPackage(std::string const &folder);
	void readScenario(std::string_view text, bool first, bool last, bool &mapAhead);
	void turnItem(Item const &item, double turn, Scene &result) const;
	// the same with the statements of its templates in place of their instances, one by one; uneven: its scale isn't that of a turn
	void turnStatements(Item const &item, double turn, bool uneven, Scene &result) const;
	// the statements of a file a directive names (the catenary, the terrain) in place of the directive; false where it can't be read
	bool addFile(world_source_record::Record const &record, Location const &location, std::size_t layer);
};

} // namespace scenery_merge
