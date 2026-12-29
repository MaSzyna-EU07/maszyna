/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editoruipanels.h"
#include "application/editortool.h"
#include "editor/editorGeoData.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorRoadData.hpp"
#include "scene/heightmapterrain.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

class screen_projection; // application/editorprojection.h

// GeoTools, Insert from the map: what the topographic database (BDOT10k) has in an area is laid in the scenery. The area is the
// chunk of the terrain under the camera, or a rectangle drawn on the ground, or, for the brave, the whole terrain; it has to have
// a heightmap under it. The roads are laid with their junctions, the forests and the bushes are filled with models of a set each,
// the tracks go to the tool which designs them by the norms
class MapImport final : public editor_tool
{
  public:
	// woods or bushes of one kind to be filled with the models of a set
	struct Greenery
	{
		std::string label;
		std::vector<glm::dvec2> outline; // x and z of the world
		std::vector<std::size_t> rows; // of lines planted along, the point of the outline each starts at; none: an area
		int atPoint{0}; // models at each point of the outline; 0: an area or lines
		model_set_ref models;
		float density{0.0f}; // to the hectare
		float spacing{0.0f};
		float clearance{0.0f}; // m from the axes of the tracks and the edges of the roads
	};
	// ponds or streams to be made bodies of water of the terrain
	struct Water
	{
		struct Shape
		{
			std::vector<glm::dvec2> line; // x and z of the world: the shore of a pond, the axis of a stream
			std::vector<std::vector<glm::dvec2>> islands; // of a pond, closed
			double width{0.0}; // of a stream; 0: a pond
			std::string name; // empty: it has none
		};
		std::vector<Shape> shapes;
		float depth{1.0f};
		float grid{0.0f}; // m, the coarsest ground left under the water; 0: as it is
	};
	// bridges to be put up
	struct Bridge
	{
		enum class Carries
		{
			unknown,
			road,
			tracks
		};
		struct Under // a road or a track of the map which crosses under it, laid already or not
		{
			std::vector<glm::dvec2> line;
			double width{0.0};
		};
		Carries carries{Carries::unknown}; // by the map
		std::vector<Under> under;
		std::vector<glm::dvec2> line; // x and z of the world, the axis from end to end
		double width{0.0};
		bool footbridge{false};
	};
	struct Bridges
	{
		std::vector<Bridge> bridges;
		float grid{0.0f}; // m, the coarsest ground left under them; 0: as it is
		float waterDepth{1.0f}; // of the beds dug on under them
	};
	struct BridgesMade
	{
		std::size_t made{0};
		std::size_t there{0}; // made before
		std::size_t left{0}; // too short, or with no ground at the ends
		std::size_t unkept{0}; // of the ones made: what's kept beside the model couldn't be written
	};
	// what the tool asks of the editor
	struct Host
	{
		std::function<glm::dvec3()> cameraPosition;
		std::function<void(glm::dvec3 const &Place)> lookAt;
		std::function<std::optional<glm::dvec2>()> cursor; // the place on the ground under it
		std::function<std::vector<heightmap::chunk_key>()> chunks; // all of the terrain
		std::function<bool(heightmap::chunk_key const &Key)> chunkThere;
		std::function<bool(glm::dvec2 const &Plan, bool Load, double &Height)> height; // of the heightmap; Load: from its file when it isn't in memory
		std::function<bool(glm::dvec2 const &Plan, double &Height)> groundUnder; // of the heightmap without the embankments led into it, read from its file too
		std::function<float()> roadOffset; // m over the ground the roads are laid at
		std::function<void(editor_road::record Record)> keepRoads; // as a step to take back
		std::function<bool(char const *Label, model_set_ref &Set)> chooseSet;
		std::function<std::size_t(model_set_ref const &Set)> modelsOf;
		std::function<void()> openSets;
		std::function<std::string(Greenery const &Order)> fill; // returns what was done
		std::function<std::size_t()> historySteps; // how many steps to take back are kept at most
		std::function<std::size_t(Water const &Order)> makeWater; // returns how many were made
		std::function<BridgesMade(Bridges const &Order)> makeBridges;
		std::function<void()> bridgeTextures; // the choice of them shown
		std::function<std::string(std::vector<geo_data::Feature> const &Tracks, geo_data::Box const &Within)> layTracks;
	};

	explicit MapImport(Host Editor) : m_editor{std::move(Editor)} {}
	~MapImport() override;
	MapImport(MapImport const &) = delete;
	MapImport &operator=(MapImport const &) = delete;

	void update() override;
	void render_windows() override;
	editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) override;

	void Show(bool Shown) { m_shown = Shown; } // what was read of the map is drawn over the ground
	void Render();
	// the left button at a place on the ground, pressed or let go
	void Click(glm::dvec2 const &Plan, bool Pressed);

  private:
	using Rectangle = std::pair<glm::dvec2, glm::dvec2>; // of the world, x and z, the low corner first
	using Features = std::vector<geo_data::Feature>;
	// the woods and the bushes by their kind, of each kind the ones of the area, or of each chunk of the whole terrain
	using GreeneryOf = std::map<std::string, std::vector<Features>, std::less<>>;
	enum class Scope
	{
		chunk,
		drawn,
		whole
	};
	enum class Stage
	{
		counties,
		fetching,
		converting,
		reading
	};
	struct MapRoad
	{
		road_data::Road about;
		std::vector<glm::dvec2> axis; // in the world
		std::size_t group{0};
		bool wanted{false};
		double length{0.0};
	};
	struct Group // the roads of one class, paved or not
	{
		std::string roadClass;
		bool paved{true};
		double length{0.0};
	};
	// what was read of the map in the background
	struct Reading
	{
		std::vector<geo_data::Feature> roadways;
		GreeneryOf greenery;
		std::vector<geo_data::Feature> tracks;
		std::vector<Features> ponds; // as the greenery, but whole
		std::vector<Features> streams;
		Features bridges; // whole
		std::string error;
	};
	enum class Form // what the map has of a kind, which is how it's planted
	{
		areas, // so many to the hectare
		lines, // the spacing apart
		points, // so many at each
		orchards // areas in rows: so far between the rows, the spacing apart in them
	};
	struct Pool // the models of a kind of greenery
	{
		char const *kind; // as the database names it, of the lines, the points and the orchards a name without the Polish letters
		char const *title;
		model_set_ref models;
		float density; // to the hectare, at a point, or m between the rows of an orchard
		float spacing;
		float clearance;
		Form form{Form::areas};
	};
	struct Remark
	{
		std::string text;
		glm::dvec2 at{0.0};
		bool crossing{false}; // of a road with the tracks
	};
	// the roads being laid, a chunk of the terrain a frame
	struct Laying
	{
		std::deque<Rectangle> waiting;
		std::size_t all{0};
		editor_road::record record;
		std::size_t pieces{0};
		std::size_t junctions{0};
		double length{0.0};
	};

	// an order carried out a chunk a frame
	struct Planting
	{
		Greenery order;
		std::deque<Features> waiting;
		std::size_t all{0};
		Form form{Form::areas};
	};

	std::optional<Rectangle> area() const;
	void choose(Scope Which);
	std::string trouble() const; // why nothing can be laid in the area, empty when it can
	bool landed(Rectangle const &Of) const;
	void startReading(Rectangle const &Of);
	void finishReading();
	void forget(); // what was read
	bool moved() const;
	// Chunks: the ones to read, of the whole terrain; none: all of the rectangle
	Reading read(glm::dvec2 const &Origin, Rectangle const &Of, std::vector<heightmap::chunk_key> const &Chunks);
	Reading readArea(glm::dvec2 const &Origin, Rectangle const &Of, std::vector<heightmap::chunk_key> const &Chunks);
	bool readCounty(std::string const &County, glm::dvec2 const &Origin, Rectangle const &Of, std::vector<heightmap::chunk_key> const &Chunks, Reading &Out);
	bool findCounties(std::vector<glm::dvec2> const &Places, std::vector<std::string> &Out, std::string &Error);
	bool fetchCounty(std::string const &Teryt, std::string &Error);
	bool readWaters(std::string const &County, std::vector<geo_data::Box> const &Boxes, Reading &Out) const;
	bool readBridges(std::string const &County, std::vector<geo_data::Box> const &Boxes, Reading &Out) const;
	void takeRoads(std::vector<geo_data::Feature> const &Roadways);

	void startLaying();
	void layNext();
	void layRoads(Rectangle const &Within);
	bool underBridge(glm::dvec2 const &Plan, std::vector<glm::dvec2> const &Road) const;
	// whether the bridge of a road is laid at the place, on the ground of this height; the streets under it don't count
	bool bridgeLaid(glm::dvec3 const &Place, std::vector<glm::dvec2> const &Bridge) const;
	void remark(std::string Text, glm::dvec2 const &At);
	void noteCrossings(std::span<road_node const *const> Roads);
	void finishLaying();
	std::deque<Features> cutByChunks(Features const &Of, geo_data::Shape Shape) const;
	void fillWith(Pool const &Of);
	void plantNext();
	Water::Shape waterOf(geo_data::Feature const &Of, bool Stream) const;
	void makeWaters(bool Streams);
	void makeNextWater();
	bool bridgeWanted(geo_data::Feature const &Bridge) const;
	Bridge bridgeOf(geo_data::Feature const &Of) const;
	void waysBy(Bridge &Of) const;
	void putBridges();
	bool streamWanted(geo_data::Feature const &Stream) const;
	Greenery orderFor(Features const &Parts) const; // of the planting on, for a part of it
	double sizeOfAll(Pool const &Of) const; // hectares, kilometres of lines or the number of points
	double modelsFor(Pool const &Of) const;

	void drawRoads(screen_projection const &Projection) const;
	void drawGreenery(screen_projection const &Projection) const;
	void drawWaters(screen_projection const &Projection) const;
	void drawBridges(screen_projection const &Projection) const;
	void drawLine(screen_projection const &Projection, std::vector<glm::dvec2> const &Points, unsigned int Colour, float Thickness) const;
	std::size_t roadAt(glm::dvec2 const &Plan) const;
	bool busy() const { return m_reading.valid() || working(); }
	bool working() const { return m_laying.has_value() || m_planting.has_value() || false == m_watering.empty(); }

	void renderArea();
	void renderReading();
	void renderRoadGroup(std::size_t Index);
	void renderRoads();
	void renderGreenery();
	void renderPool(Pool &Of);
	void renderWaters();
	void renderBridges();
	void renderTracks();
	void renderRemarks();
	void loadPools();
	void keepPools() const;
	void selftestArea(std::string_view What, std::istringstream &Words);
	void selftestPools(std::string_view What, std::istringstream &Words);
	void selftestLaying(std::string_view What, std::istringstream &Words);
	void selftestState() const;

	Host m_editor;
	bool m_shown{false};
	Scope m_scope{Scope::chunk};
	std::optional<glm::dvec2> m_corner; // of the rectangle being drawn
	bool m_drawing{false}; // the next drag draws the rectangle
	std::optional<Rectangle> m_drawn;
	std::vector<heightmap::chunk_key> m_chunks; // of the whole terrain, listed as it's chosen

	bool m_asked{false}; // the map was asked for once: it's read anew as the area changes
	std::future<Reading> m_reading;
	std::atomic<bool> m_stop{false};
	std::atomic<Stage> m_stage{Stage::counties};
	std::atomic<double> m_fetched{0.0};
	std::map<std::pair<int, int>, std::string> m_counties; // of the places asked, used by the reading alone
	Rectangle m_readFor{};
	bool m_ready{false};
	std::string m_error;

	glm::dvec2 m_origin{0.0}; // of the scenery: east and north
	std::vector<MapRoad> m_roads;
	std::vector<Group> m_groups;
	GreeneryOf m_greenery;
	std::vector<geo_data::Feature> m_tracks;
	std::vector<Features> m_ponds;
	std::vector<Features> m_streams;
	Features m_bridges;

	std::vector<Pool> m_pools;
	std::optional<Laying> m_laying;
	std::optional<Planting> m_planting;
	std::deque<Water> m_watering; // the waters being made, those of a chunk a frame
	std::size_t m_watersAll{0};
	std::size_t m_watered{0};
	float m_pondDepth{1.5f};
	float m_streamDepth{0.7f};
	float m_leastStream{2.0f}; // m, the narrower ones are left out
	bool m_finerGround{true};
	std::array<bool, 3> m_bridgeKinds{true, true, true}; // bridges, viaducts, footbridges
	std::vector<Remark> m_remarks;
	std::string m_status;
	std::jthread m_reader; // of m_reading; declared last, so it is joined before what it uses goes
};
