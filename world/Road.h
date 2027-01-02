/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>

#include <array>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "utilities/Classes.h"
#include "utilities/Names.h"
#include "scene/scenenode.h"
#include "world/Segment.h"
#include "world/RoadSurfaceType.h"
#include "world/RoadCrossing.h"
#include "world/EditorRemovable.h"
#include "world/JunctionSignals.h"
#include "world/RoadBarrier.h"
#include "world/NodeEntries.h"
#include "world/RoadBridge.h"
#include "world/RoadBusBay.h"
#include "world/RoadBusStop.h"

namespace scene
{
struct scratch_data;
class basic_section;
}
class road_order;
class TAnimModel;

// geometry a node puts in the scene as shapes of its own, apart from the shapes of the scenery, so it can take it back
class owned_shapes
{
  public:
	// puts provided shapes in the section of the scene holding specified point
	void show(std::vector<scene::shape_node> Shapes, glm::dvec3 const &Location);
	// takes the shapes back
	void hide();
	bool shown() const
	{
		return m_section != nullptr;
	}
	// true if specified geometry was put in the scene by any object of this class
	static bool owns(gfx::geometry_handle const &Geometry);

  private:
	gfx::geometrybank_handle m_bank{0, 0};
	std::vector<gfx::geometry_handle> m_geometry;
	scene::basic_section *m_section{nullptr};
};

// a piece of a road for wheeled traffic: an axis, and a cross-section which stays the same along it, save for getting
// evenly wider or narrower if it's told to.
// the node itself is neither driven on nor drawn. it produces the lanes, which are ordinary invisible one-way tracks,
// and the surface, the sides and the markings, which are ordinary shapes. this way the vehicles, the ai and the renderers
// deal with a road without knowing about it.
// scenery entry:
// node <max> <min> <name> road <axis, laid out like a path of a track> [<property> <values>]... endroad
// properties, past the ones of the lanes and the look: median <gap|painted|island> <width at the start> <width at the end> <material>,
// medianround <length of the rounded end of an island at the start> <at the end>,
// kerbs <left|right|both> <width> <material>, bank <left|right|both> <width at the start> <drop at the start> <width at the end> <drop at the end>,
// bankmaterial <material>, weight <value>, roundabout,
// surfacetype <paved|dirt>: what the road is made of, which sets how tight the road editor lets it be laid out; paved unless told otherwise,
// lanesto <along the axis> <against the axis>: lanes the piece has at the end of its axis, where these aren't the ones it starts with,
// texangle <degrees>: the image of the surface laid flat over the world and turned by that much, not along the road (left out: along the road),
// rough <metres up and down> <metres a wave>: an uneven road, such as a dirt one (left out: even),
// barrier <side>:<kind>:<offset>:<from>:<to>:<start>:<length>:<end>:<length>:<material>: a safety barrier, see world/RoadBarrier.h; can be repeated,
// busbay <side>:<at>:<start>:<length>:<end>:<depth>:<gap>:<shelter>[:nostop]: a bay for the buses, see world/RoadBusBay.h; can be repeated,
// bridge <from>:<to>:<kind>:<spans>:<depth>:<start>:<middle>:<end>:<railing>:<material>: a bridge the road goes over, see world/RoadBridge.h; can be repeated
// crossing: the piece was laid over a level crossing by the editor, so it's cut along the rails and under the crossing panels (left out:
// the road is drawn whole, as it always was)
class road_node : public scene::basic_node
{

  public:
	// types
	enum class side_type
	{
		none,
		shoulder, // level with the surface, closed with a bank
		sidewalk // raised on a kerb
	};
	enum class marking_colour
	{
		none,
		white,
		orange
	};
	// which of two neighbouring lanes can be left across the line they share; the lanes are taken left to right, facing along the axis
	static constexpr int change_none{0};
	static constexpr int change_toright{1}; // from the left lane to the right one
	static constexpr int change_toleft{2}; // from the right lane to the left one
	static constexpr int change_both{change_toright | change_toleft};
	struct lane_data
	{
		float width{3.5f};
		float velocity{-1.f}; // speed limit, none if negative
	};
	struct side_data
	{
		side_type type{side_type::none};
		float width{0.f};
		std::string material;
	};
	// what keeps the two directions of a road apart, where they're led away from each other
	enum class median_type
	{
		gap, // nothing: the ground shows between two roadways
		painted, // the surface carries on, marked as closed to the traffic
		island // raised on a kerb
	};
	struct median_data
	{
		median_type type{median_type::painted};
		std::array<float, 2> width{0.f, 0.f}; // at the start and at the end of the axis
		std::string material{"none"}; // what an island is covered with
		std::array<float, 2> round{0.f, 0.f}; // length of the rounded end of an island, at the start and at the end of the axis. 0: the island is cut straight
	};
	// slope leading from the edge of the road down, or up, to the ground
	struct bank_data
	{
		bool set{false}; // false: a shoulder gets the bank the road gives to all its shoulders, anything else gets none
		std::array<float, 2> width{0.f, 0.f}; // at the start and at the end of the axis
		std::array<float, 2> drop{0.f, 0.f}; // how far below the edge of the road it ends; negative if it rises

		bool operator==(bank_data const &Other) const = default;
	};
	// everything the scenery says about the road. the lanes go left to right when facing along the axis:
	// the ones going against it, outermost first, then the ones going along it
	struct state
	{
		segment_data axis;
		int forward{1}; // number of lanes going along the axis
		int backward{1}; // number of lanes going against the axis
		float lanewidth{3.5f}; // what a lane gets unless it's told otherwise
		float velocity{-1.f};
		std::vector<lane_data> lanes;
		std::vector<int> changes; // permissions to change the lane, one for each pair of neighbouring lanes
		std::array<float, 2> taper{1.f, 1.f}; // what the widths of the lanes are multiplied by at the start and at the end of the axis
		std::string surface{road_surface::default_material(road_surface_type::paved)};
		road_surface_type surfacetype{road_surface_type::paved}; // what the road is made of, as far as laying it out goes
		float texturelength{4.f};
		// texangle: the image of the surface laid flat over the world, turned by this many degrees, the same way at every piece
		// and junction so nothing shows where they meet; not set: the image goes along the road, as it always did
		std::optional<float> textureangle;
		std::array<side_data, 2> sides; // left, right
		float kerbheight{0.12f};
		glm::vec2 slope{1.f, 0.4f}; // width and drop of the bank which closes a shoulder
		marking_colour markings{marking_colour::white};
		float friction{0.85f};
		float sounddistance{25.f};
		int quality{15};
		std::string environment{"flat"};
		float weight{100.f}; // how willing the drivers are to take the road when leaving a junction, next to the other roads they can take there
		median_data median;
		std::array<bool, 2> kerbs{false, false}; // left, right: a kerb runs along the edge of the surface, as high as the kerb of a sidewalk
		float kerbwidth{0.15f};
		std::string kerbmaterial{"none"};
		std::array<bank_data, 2> banks; // left, right
		std::string bankmaterial{"none"}; // what a bank is covered with, other than one of a shoulder, which goes with the shoulder
		bool roundabout{false}; // the piece is a part of a roundabout: traffic on it goes ahead of the traffic joining it
		bool crossing{false}; // laid by the editor over a level crossing: only such a piece is cut at the rails and has its lanes on their heads
		// rough <m> <m>: what's seen of the piece rises and falls by up to this much (m) in waves about roughscale m long, the same
		// way at every piece over the same ground, so the pieces meet; the traffic goes by the axis. 0: even, as a road always was
		float rough{0.f};
		float roughscale{6.f};
		// lanes the piece is short of at an end of its axis: [end][0: the ones going along the axis, 1: the ones going against it].
		// these are the outermost lanes of the direction, which the road gains or loses along the piece;
		// forward and backward say how many lanes there are where the piece has the most of them
		std::array<std::array<int, 2>, 2> missing{};
		// safety barriers standing along the piece. each piece has its own; where the barriers of two pieces meet they're one barrier
		std::vector<road_barrier::entry> barriers;
		// bays for the buses whose middles are at this piece; they can reach over the pieces next to it
		std::vector<road_busbay::entry> busbays;
		// bridges the road goes over
		std::vector<road_bridge::entry> bridges;

		// brings the content to a usable form: values within their limits, an entry for each lane and for each pair of neighbours
		void normalize();
		// true if the piece has other lanes at its end than at its start
		bool changing() const;
		// sets the lanes the piece has at the start and at the end of its axis
		void lanes_between(int const Startforward, int const Startbackward, int const Endforward, int const Endbackward);
		// number of lanes at an end of the axis (0: the start, 1: the end): of the ones going along it, or of the ones going against it
		int lanes_at(int const End, bool const Along) const;
		// true if the piece has the lane at specified end of the axis
		bool lane_at(std::size_t const Lane, int const End) const;
		// the same road with the lanes it has at specified end of the axis all the way
		state section(int const End) const;
		// identifier of a lane: f1..fn go along the axis and b1..bn against it, both counted outwards from where the directions meet
		std::string lane_id(std::size_t const Lane) const;
		// number of a lane in the left to right order, -1 if there's no lane with such identifier
		int lane_index(std::string const &Id) const;
		// permission to change the lane a pair of neighbouring lanes gets if the scenery doesn't say otherwise
		int default_change(std::size_t const Boundary) const;
		// distance of the middle of a lane from the axis, positive to the left when facing along the axis
		double lane_offset(std::size_t const Lane) const;
		// the same at an end of the axis, where the road is centred on the axis with the lanes it has there.
		// a lane the road is short of at that end is where the lane it comes out of, or goes into, is
		double lane_offset(std::size_t const Lane, int const End) const;
		// distance of the middle of a lane from the axis at specified part of the length of the axis, with the taper and what's between the directions counted in
		double lane_position(std::size_t const Lane, double const Fraction) const;
		// combined width of the lanes, before the taper
		double width() const;
		// the same for the lanes the piece has at an end of the axis
		double width(int const End) const;
		// combined width of the lanes at specified part of the length of the axis, with the taper counted in
		double breadth(double const Fraction) const;
		// what the widths of the lanes are multiplied by at specified value of the curve parameter
		double scale(double const T) const;
		// true if the two directions of the road are kept apart anywhere along it
		bool divided() const;
		// how far apart the two directions are at specified value of the curve parameter
		double median_width(double const T) const;
		// distance from the axis of the line the two directions meet at, on a road which doesn't keep them apart
		double divide() const;
		// the same for the lanes the piece has at an end of the axis
		double divide(int const End) const;
		// the same at specified part of the length of the axis, with the taper counted in
		double middle(double const Fraction) const;
		// width of the whole roadway at specified value of the curve parameter: the lanes and what's between the directions
		double span(double const T) const;
		// shape of the middle of a lane, laid out in the direction of travel. Crossing: the surface of a level crossing the piece follows,
		// the lane set onto it at its ends (road_crossing::crossing_surface)
		segment_data lane_path(std::size_t const Lane, road_crossing::crossing_surface const *Crossing = nullptr) const;
		// shape of the way from the middle of a lane to the middle of another over a part of the axis, laid out in the direction of travel.
		// From, To: values of the curve parameter of the axis, in the order of the axis
		segment_data lane_path(std::size_t const Lane, std::size_t const Tolane, double const From, double const To) const;
		// part of the axis, as values of its curve parameter, over which a piece which gains or loses lanes leads the lanes it has
		// at one end to the lanes it has at the other. before it and past it there's a short path for each lane the piece has at that end
		std::array<double, 2> change_range() const;
		// the ways of the buses through the bays of the piece, see road_busbay::ways(); none on a piece which gains or loses lanes
		std::vector<road_busbay::way> bay_ways() const;
		// shape of a part of such a way, laid out in the direction of travel. Leg: 0 into the bay, 1 along it, 2 back to the lane
		segment_data bay_path(road_busbay::way const &Way, std::size_t const Leg) const;
		// true if the traffic beside the edge of specified side goes the way of the axis
		bool goes_along(bool const Onleft) const;
		// width of the kerb with the sidewalk or the shoulder on specified side
		double lining_width(bool const Onleft) const;
		// length of the axis
		double length() const;
		// position on the axis and direction of the axis, for specified value of the curve parameter
		glm::dvec3 point(double const T) const;
		glm::dvec3 tangent(double const T) const;
		// a place beside the road: Station metres along the axis and Offset metres to the left of it, in the plane of the roadway.
		// Outwards: receives the level direction across the road, to the left
		glm::dvec3 beside(double const Station, double const Offset, glm::dvec3 &Outwards) const;
	};
	// constructors
	explicit road_node(scene::node_data const &Nodedata);
	// the list of the roads with a bay for the buses knows the node by its place in the memory
	road_node(road_node const &) = delete;
	road_node(road_node &&) = delete;
	road_node &operator=(road_node const &) = delete;
	road_node &operator=(road_node &&) = delete;
	// methods
	// the road of its axis and its entries as they are read (track_reading::ReadPath(), node_entries::Read() of
	// node_entries::RoadProperties, the loader of the records), the ends of the axis moved by Offset; what is wrong with them goes to the log
	void import_from(track_reading::Path const &Axis, std::vector<node_entries::Entry> const &Entries, glm::dvec3 const &Offset);
	state const &definition() const
	{
		return m_state;
	}
	// replaces what the node knows about the road. the lanes and the geometry stay the way they were made,
	// it's up to the caller to take them down beforehand and make them again
	void define(state const &State);
	// creates paths of the lanes and hands them over to the simulation
	void create_lanes();
	// the lanes of a piece the editor laid over a level crossing set onto the surface of the crossing at their ends, as its geometry is
	// (road_crossing::warp): at a skew the piece can't follow that surface across all of its width, its lanes would go into the panels
	// or over them. To be called once the tracks are there: after the scenery is loaded, after the lanes are made in the editor
	void fit_lanes();
	// what the piece makes of the crossing it lies over, for the self-test: the tracks under it, the ones around it, whether it follows
	// the surface of the crossing, the tracks it cuts along
	std::string crossing_report() const;
	// makes the paths which lead the lanes the piece has at one end to the lanes it has at the other, where these differ.
	// to be called once the lanes are joined with the lanes of the neighbours. the ways through the bays for the buses are made too
	void create_links();
	// links lanes of opposite directions at an end of the road which leads nowhere, so the vehicles can turn back
	void close_ends();
	// gives up the paths of the lanes, or the ones made to close the loose ends. the paths belong to the path table,
	// the caller is expected to take them out of use
	std::vector<TTrack *> release_lanes();
	std::vector<TTrack *> release_turns();
	// paths of the lanes, and the ones made to close the loose ends. the former go in the order of the lanes;
	// on a piece which gains or loses lanes these are the short paths left of each such lane at the ends of the piece,
	// and a lane the buses leave for a bay is cut where they leave it and come back
	std::span<TTrack *const> tracks() const
	{
		return m_tracks;
	}
	// path of a lane at an end of the axis (0: the start, 1: the end); nullptr if the piece doesn't have the lane there
	TTrack *lane_track(std::size_t const Lane, int const End) const
	{
		return Lane < m_lanetracks[End].size() ? m_lanetracks[End][Lane] : nullptr;
	}
	// path of a lane which leads to a place on the axis, as a value of its curve parameter: the last one which starts before it, the
	// way the traffic goes. on a piece which gains or loses lanes it's the one the traffic gets on the piece by
	TTrack *lane_track_before(std::size_t const Lane, double const T) const;
	// the part of a bay the buses stand on and the way out of it, for the path of the lane Beside it; none for any other
	std::array<TTrack *, 2> bay_tracks(TTrack const *Beside) const;
	// shapes of the parts the lanes are cut into by the bays for the buses, but for the one the traffic gets on the piece by, with the number
	// of the lane; for display. ways() are the ways of the buses there
	std::vector<std::pair<std::size_t, segment_data>> lane_parts() const;
	// what the buses in the bays and the traffic beside them are told, to be called with each step of the simulation
	void update_busbays(double const Deltatime);
	// true if the vehicle may stand for the sake of a bus in a bay of the piece
	bool busstop_holds(TDynamicObject const &Vehicle) const;
	// the stops in the bays of the piece the buses can get to
	std::span<road_busstop::stop> busstops()
	{
		return m_busstops;
	}
	std::span<road_busstop::stop const> busstops() const
	{
		return m_busstops;
	}
	// paths leading from the lanes at one end to the lanes at the other, on a piece which gains or loses lanes, and the ones of the bays
	std::span<TTrack *const> links() const
	{
		return m_links;
	}
	// shapes of the ways these make, for display
	std::vector<segment_data> const &ways() const
	{
		return m_ways;
	}
	std::span<TTrack const *const> turns() const
	{
		return m_turns;
	}
	~road_node() override;
	// true if there's a vehicle on any path of the road
	bool occupied() const;
	// the bays for the buses along the piece: its own, and the ones of other pieces which reach over it
	// Without: a bay to leave out, of this piece or of another
	std::vector<road_busbay::span> bays(road_busbay::entry const *Without = nullptr) const;
	// true if specified bay of this piece would lie over another one, on this piece or on the ones it reaches over. Without: as in bays()
	bool bay_overlaps(road_busbay::entry const &Bay, road_busbay::entry const *Without = nullptr) const;
	// the other pieces the bays of this one reach over
	std::vector<road_node const *> bay_pieces() const;
	// where a bay of this piece lies along each piece it reaches over, this one first
	std::vector<std::pair<road_node const *, road_busbay::span>> bay_spans(road_busbay::entry const &Bay) const;
	// how much of specified bay of this piece lies where it can't be, before it and past it: past an end of the road, or closer to
	// a junction than road_busbay::junction_clearance
	std::array<double, 2> bay_excess(road_busbay::entry const &Bay) const;
	// distance from the axis to the end of all that's built along that side of the road at a place along it: the kerb, the sidewalk or
	// the shoulder and the barriers, with the bays for the buses; the bank isn't counted
	double reach_beside(double Station, bool Onleft) const;
	// the same with the bays() of the road given, for the one who asks about many places along it
	double reach_beside(double Station, bool Onleft, std::vector<road_busbay::span> const &Bays) const;
	// the bays keep their shelter when its model gets another name
	void rename_shelter(std::string_view From, std::string_view To);
	// generates geometry of the surface, the sides and the markings. the bays of other pieces shape it too, see bays(): after a change
	// of one of these, or of how they're joined, it's to be made anew
	std::vector<scene::shape_node> create_shapes();
	// puts geometry of the road in the scene as shapes of its own, which can be taken back
	void show();
	// takes back geometry put in the scene by show()
	void hide();
	// marks geometry of the road as mixed with other shapes of the scenery; such road can't be changed anymore
	void merged(bool const Merged)
	{
		m_merged = Merged;
	}
	bool merged() const
	{
		return m_merged;
	}
	// the gaps left out of the surface, the sides and the markings along the rails of a level crossing, when the geometry was made the
	// last time: where the surface lies in the plane of the heads of the rails of a track it crosses (world/RoadCrossing.h). Convex
	// outlines in the plan (x, z), and the tracks they're cut along. For the editor, on the plane: on a curved body the outlines and
	// the triangles of bridges() are kept as the view of the piece saw them (world_geometry::view_scope)
	std::vector<std::vector<glm::dvec2>> const &gaps() const
	{
		return m_gaps;
	}
	std::span<TTrack const *const> gap_tracks() const
	{
		return m_gaptracks;
	}
	// the outlines of the crossing panels the road lies under where it crosses the rails, when the geometry was made the last time: its
	// surface, its sides and its markings are left out under them (world/RoadCrossing.h)
	std::vector<std::vector<glm::dvec2>> const &covers() const
	{
		return m_covers;
	}
	// the surface over the gaps as it lay before they were cut, triangles in the world: for what asks for the height of the road where
	// a wheel or a foot goes, the grooves only seen. The vehicles don't ask: they go along the lanes, tracks made of the axis
	std::vector<world_vertex> const &bridges() const
	{
		return m_bridges;
	}
	// members
	static constexpr double joint{0.25}; // ends of two pieces this close are taken for joined
	bool m_editorremoved{false}; // removed in the editor; kept around so the removal can be undone

  private:
	// what's said about the lanes, kept until all the entries are read
	struct pending_data;
	// methods
	// keeps the road on the list of the ones with a bay for the buses, once it has one
	void note_busbays();
	// a property of the lanes, kept in Pending or set at once; of the sides, the kerbs, the banks and the median; of the surface; false
	// where the entry is none of these
	bool import_lane_property(node_entries::Entry const &Entry, pending_data &Pending);
	bool import_side_property(node_entries::Entry const &Entry, std::string const &Label);
	bool import_surface_property(node_entries::Entry const &Entry, std::string const &Label);
	// radius() subclass details, calculates node's bounding radius
	float radius_() const override;
	// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
	void export_as_text_(std::ostream &Output) const override;
	// creates a path for the vehicles and registers it with the simulation
	TTrack *create_track(std::string const &Name, segment_data const &Path, float const Width, float const Velocity);
	// the same for a path put together by the caller, the way the scenery defines one
	TTrack *create_track(std::string_view const Name, std::string const &Definition);
	// the parts of create_links()
	void create_links(int Direction, std::array<double, 2> const &Range);
	// the parts of a lane the buses leave for the bays, and the paths through one of these
	void create_bay_lane(std::size_t const Lane, std::string const &Name);
	void create_bay_links(std::size_t const Index);
	TTrack *create_fork(std::string const &Name, std::size_t Lane, std::vector<segment_data> const &Ways, TTrack *Head, std::vector<TTrack *> const &Tails);
	// the part of create_shapes() over a level crossing: cuts the triangles of the piece along the rails and under the panels, sets them
	// onto the surface of the crossing where the piece follows it, and gives what's added in the look of the surface
	std::vector<world_vertex> cut_crossing(std::vector<std::vector<world_vertex> *> const &Batches);
	// members
	state m_state;
	std::vector<TTrack *> m_tracks;
	std::array<std::vector<TTrack *>, 2> m_lanetracks; // path of each lane at the start and at the end of the axis
	std::vector<TTrack *> m_links;
	std::vector<segment_data> m_ways;
	// a way through a bay, with the paths of the lane before it, beside it and past it
	struct bay_lane
	{
		road_busbay::way way;
		std::string name;
		std::array<TTrack *, 3> tracks{};
		std::array<TTrack *, 2> bay{}; // the part the buses stand on, the way out
		TTrack *fork{nullptr};
	};
	std::vector<bay_lane> m_baylanes;
	std::vector<road_busstop::stop> m_busstops;
	std::vector<road_order *> m_busorders; // two for each stop; kept for good, as a driver may still hold on to one
	std::vector<TTrack *> m_turns;
	bool m_merged{false};
	owned_shapes m_shapes; // geometry put in the scene by show()
	std::vector<std::vector<glm::dvec2>> m_gaps; // see gaps()
	std::vector<TTrack const *> m_gaptracks;
	std::vector<world_vertex> m_bridges; // see bridges()
	std::vector<std::vector<glm::dvec2>> m_covers; // see covers()
};

// a place where roads meet. each arm of the junction is where a road ends: a point in the middle of that end, the way
// the road leaves, and the lanes it has there. the junction produces the surface between the arms, and paths leading
// the vehicles from each lane coming in to the lanes going out of the other arms. a lane with more than one way out
// gets a legacy crossroads path, which is what the vehicles and their drivers already know how to pick a way through.
// scenery entry:
// node <max> <min> <name> junction <centre> arm <position> <direction x z> <lanes in> <lanes out> <lane width> ... [<property> <values>]... endjunction
// properties: surface <material>, texlength <m>, texangle <degrees> (as on a road), markings <white|orange|none>, side <none|shoulder|sidewalk> <width> <material>, kerb <height>,
// slope <width> <drop>, stopline <number of an arm, counted from 1>, velocity <km/h>, friction <value>, environment <name>,
// priority <arm> <none|main|yield|stop>, turns <arm> <lane leading in, counted from the middle of the road> <letters out of l, s, r>,
// armmedian <arm> <width of what keeps the two directions of the road apart there>, kerbs <width> <material>,
// cornerbank <arm> <width> <drop> <width> <drop> (at that road, then at the next one), bankmaterial <material>,
// crosswalk <arm> <length>, median <gap|painted|island> <material>
// a junction of two roads is drawn as a stretch of road, on which the lanes of one are led to the lanes of the other.
// that's what a road which changed its lanes used to take; such a junction found in a scenery is loaded as a piece of road instead, see as_road()
// a lane whose turns are l has lights with an arrow, and a phase of its own when it would cross the traffic from the opposite side.
// signs: the signs of the right of way stand beside the roads, lights <green light [s]>: so do the traffic lights, which the vehicles go by;
// between 22 and 6 the yellow lights flash and the signs count. left out: neither, the junction is as the priorities say but has nothing standing beside it
// the arms don't have to be level with each other: the surface is spanned between their ends and the centre.
// the junction also tells the vehicles when to wait: the ones which have to give way wait for the ones with the right of way,
// and where neither has it, for the ones coming from their right, or from the opposite side when turning left across their way
class junction_node : public scene::basic_node, public editor_removable
{

  public:
	// types
	// what the vehicles coming by a road are to do about the ones coming by the other roads
	enum class right_of_way
	{
		none, // the rule of the right hand
		priority, // the others give way
		yield, // gives way
		stop // stops, then gives way
	};
	// what tells the drivers who goes first
	enum class traffic_control
	{
		none, // nothing to be seen
		signs, // the signs of the right of way
		lights // the traffic lights, and the signs for when they're out
	};
	// ways a lane can be left by
	static constexpr int turn_left{1};
	static constexpr int turn_straight{2};
	static constexpr int turn_right{4};
	struct arm_data
	{
		glm::dvec3 position{0.0}; // middle of the end of the road
		glm::dvec2 direction{0.0, 1.0}; // the way out of the junction, seen from above (x, z)
		int incoming{1}; // lanes leading into the junction
		int outgoing{1}; // lanes leading out of it
		float width{3.5f}; // width of a lane
		bool stopline{false}; // a line is painted across the lanes leading into the junction
		float median{0.f}; // how far apart the two directions of the road are there
		float crosswalk{0.f}; // length of the pedestrian crossing painted across the road where it meets the junction; 0: none
		// slope leading to the ground from the corner which starts at the left edge of this road, seen from the junction, and goes on
		// to the next road. it starts at this road and ends at the next one
		road_node::bank_data bank;
		right_of_way priority{right_of_way::none};
		// ways each lane leading into the junction can be left by, a sum of turn_left, turn_straight and turn_right; the lanes are counted from the middle of the road.
		// a lane with no entry, or with 0, gets what the junction works out: the inner lane takes the left turns, the outer one the right turns
		std::vector<int> turns;
	};
	// a way through the junction from a lane leading into it
	struct way_data
	{
		std::size_t exit{0}; // arm it leaves by
		int kind{turn_straight}; // turn_left, turn_straight or turn_right
		int code{0}; // what a driver calls it, once they picked it
		TTrack *track{nullptr}; // lane it leads to
		segment_data path;
		std::vector<std::pair<std::size_t, std::size_t>> conflicts; // ways it can't be taken along with: lane leading in, and a way from that lane
	};
	// how the vehicle nearest to the junction on a lane leading in comes to it
	struct arrival_data
	{
		double distance{0.0}; // from the end of the lane
		double speed{0.0};
		double halflength{0.0};
		unsigned taken{0}; // ways it may take, a bit for each
		bool active{false}; // it's near enough to matter
	};
	// a lane leading into the junction, with what its traffic is told
	struct gate_data
	{
		std::size_t arm{0};
		int lane{1};
		TTrack *entry{nullptr}; // the lane
		TTrack *link{nullptr}; // path, or crossroads of paths, leading on from it
		std::vector<way_data> ways;
		std::vector<TTrack *> approach; // lanes the vehicles heading for the junction are looked for on, nearest first
		// for each of these: the way a vehicle on it has to have picked to be heading for the junction; 0 if there's no choice there.
		// it's set for a path on which a road forks into more lanes
		std::vector<int> wishes;
		glm::dvec3 line{0.0}; // where the lane ends
		road_order *order{nullptr};
		// what's going on at the moment
		TDynamicObject *first{nullptr}; // vehicle nearest to the junction
		arrival_data arrival; // of that vehicle
		unsigned inside{0}; // ways with a vehicle on them
		bool blocked{false}; // it's told to wait
		bool committed{false}; // it was let through, the others wait for it
		bool stopped{false}; // it made its stop at the stop sign
		double waited{0.0}; // how long it's been standing there
		double idle{0.0}; // how long it's been standing there since it was let through
		bool leftonly{false}; // only the left turn can be made from the lane: it goes by the lights with the arrow
		int phase{-1}; // of the traffic lights it goes in by; -1: without them, or at night
		junction_signals::Watch light; // whether the traffic lights hold it
	};
	// a model standing beside a road of the junction
	struct furniture_data
	{
		TAnimModel *instance{nullptr};
		std::size_t arm{0};
		bool lights{false};
		bool left{false}; // the lights with the arrow, for the lanes only the left turn can be made from
	};
	// what the traffic lights of a road show
	struct arm_aspects
	{
		junction_signals::Aspect main{junction_signals::Aspect::red};
		junction_signals::Aspect left{junction_signals::Aspect::red}; // to the lanes only the left turn can be made from
		bool operator==(arm_aspects const &) const = default;
	};
	struct state
	{
		glm::dvec3 centre{0.0};
		std::vector<arm_data> arms;
		traffic_control control{traffic_control::none};
		float green{junction_signals::usualGreen}; // [s] how long each phase of the traffic lights lasts
		std::string surface{"asphaltdark1"};
		float texturelength{4.f};
		// texangle: the image of the surface laid flat over the world, turned by this many degrees, the same way at every piece
		// and junction so nothing shows where they meet; not set: the image goes along the road, as it always did
		std::optional<float> textureangle;
		road_node::marking_colour markings{road_node::marking_colour::white};
		road_node::side_data side; // what the corners between the roads are lined with, the way the sides of a road are
		bool kerbs{false}; // a kerb runs around the corners, the way it runs along the edges of a road
		float kerbwidth{0.15f};
		std::string kerbmaterial{"none"};
		float kerbheight{0.12f};
		glm::vec2 slope{1.f, 0.4f}; // width and drop of the bank which closes a shoulder
		std::string bankmaterial{"none"}; // what a bank of a corner is covered with, other than one of a shoulder
		// a junction of two roads, where a road changes its lanes: what's between the two directions where they're apart
		road_node::median_type median{road_node::median_type::painted};
		std::string medianmaterial{"none"}; // what an island is covered with
		float velocity{30.f}; // speed limit on the way through
		float friction{0.85f};
		float sounddistance{25.f};
		int quality{15};
		std::string environment{"flat"};

		// brings the content to a usable form
		void normalize();
		// width of the road at specified arm
		double arm_width(std::size_t const Arm) const;
		bool has_left_exit(std::size_t const Arm) const;
		bool left_only(std::size_t const Arm, int const Lane) const;
		// where a lane of an arm meets the junction; the lanes of each kind are counted from the middle of the road, starting with 1
		glm::dvec3 lane_point(std::size_t const Arm, bool const Incoming, int const Lane) const;
		// arms in the order they're met going around the junction
		std::vector<std::size_t> arm_order() const;
		// edge of the surface: ends of the arms joined with rounded corners, going around the junction.
		// Corners, if provided, receives the points of each corner apart
		std::vector<glm::dvec3> outline(std::vector<std::vector<glm::dvec3>> *Corners = nullptr) const;
	};
	// constructors
	explicit junction_node(scene::node_data const &Nodedata);
	// methods
	// the junction of its centre and its entries as they are read (node_entries::Read() of node_entries::JunctionProperties, the loader of
	// the records), moved by Offset; what is wrong with them goes to the log
	void import_from(glm::dvec3 const &Centre, std::vector<node_entries::Entry> const &Entries, glm::dvec3 const &Offset);
	state const &definition() const
	{
		return m_state;
	}
	void define(state const &State);
	// a junction of two roads is a stretch where a road changes its lanes, which a road can do by itself.
	// Road: receives the piece of road to take the place of the junction. returns: false if the junction isn't of that kind
	bool as_road(road_node::state &Road) const;
	// makes paths leading through the junction, between the lanes of the roads attached to it at the moment
	void create_links();
	// gives up the paths leading through the junction; the caller is expected to take them out of use
	std::vector<TTrack *> release_links();
	std::span<TTrack *const> links() const
	{
		return m_links;
	}
	// shapes of the ways through the junction, for display
	std::vector<segment_data> const &movements() const
	{
		return m_movements;
	}
	// true if there's a vehicle on any path of the junction
	bool occupied() const;
	// tells the vehicles heading for the junction whether they can drive on. to be called with each step of the simulation
	void update(double const Deltatime);
	// lanes leading into the junction, with what their traffic is told at the moment
	std::vector<gate_data> const &gates() const
	{
		return m_gates;
	}
	// what the junction goes by from one look at the traffic to the next, for a saved game: the time left to the next look [s], and what it
	// keeps of the lane of gates(). First: the first vehicle of the lane then, nullptr if there's none anymore
	double next_look() const
	{
		return m_scan;
	}
	junction_signals::LaneMemory lane_memory(std::size_t Gate) const;
	void restore_next_look(double Left);
	void restore_lane(std::size_t Gate, TDynamicObject *First, junction_signals::LaneMemory const &Memory);
	// generates geometry of the surface
	std::vector<scene::shape_node> create_shapes() const;
	// puts geometry of the junction in the scene as shapes of its own, or takes it back
	void show();
	void hide();
	void merged(bool const Merged)
	{
		m_merged = Merged;
	}
	bool merged() const
	{
		return m_merged;
	}
	// puts the lights and the signs in the scene; hide() takes them back
	void show_furniture();
	// true if the model is one of the lights and the signs of the junction
	bool owns(scene::basic_node const *Node) const;

  private:
	// what's said about the arms, kept until all the entries are read
	struct pending_data;
	// methods
	// a property of the arms, kept in Pending; of the surface and the corners, set at once; false where the entry is none of these
	bool import_arm_property(node_entries::Entry const &Entry, pending_data &Pending) const;
	bool import_surface_property(node_entries::Entry const &Entry, std::string const &Label);
	float radius_() const override;
	void export_as_text_(std::ostream &Output) const override;
	// shows what the traffic lights have come to
	void update_lights();
	// creates a path through the junction from provided definition and registers it with the simulation
	TTrack *create_track(std::string const &Definition, std::size_t const Index);
	// geometry of a junction of two roads
	std::vector<scene::shape_node> create_transition_shapes() const;
	// sets up what the traffic of each lane leading in is told, once the ways through are made
	void create_gates();
	// members
	state m_state;
	std::vector<TTrack *> m_links;
	std::vector<segment_data> m_movements;
	std::vector<gate_data> m_gates;
	std::vector<road_order *> m_orders; // orders for the drivers, used again each time the gates are made. never freed, as a driver can hold on to one
	double m_scan{0.0}; // time left to the next look at the traffic
	std::vector<arm_data> m_lightarms; // the arms as the lights leave them: none has the right of way over another
	junction_signals::Program m_program; // of the traffic lights
	std::vector<arm_aspects> m_aspects; // what the lights show, for each arm; empty when not known yet
	std::vector<furniture_data> m_furniture;
	bool m_quiet{false}; // there was no traffic the last time
	bool m_merged{false};
	owned_shapes m_shapes;
};

// a model of a crossing panel, by the name of its model (the folders of the crossings, przejazdy/, and the slabs, plyty), lying flat:
// its outline in the plan and its top. false for any other
bool crossing_panel(TAnimModel &Model, road_crossing::panel &Panel);
// the crossing panels lying within the rectangle of the plan (Low, High: x, z): the panels laid along the tracks as sweeps (the panels
// made of their drawings, world/CrossingPanels.h, and the models of the panels) as their copies lie, and the models of the panels
std::vector<road_crossing::panel> crossing_panels_near(glm::dvec2 const &Low, glm::dvec2 const &High);
// a piece of a road laid over a level crossing: its axis, in the view where there's one, and how far from it the piece reaches
struct crossing_road
{
	segment_data axis;
	double reach{0.0};
};
// those within Reach of the point, which is in the view too
std::vector<crossing_road> crossing_roads_near(glm::dvec3 const &Point, double const Reach);

// collection of roads present in the scene
class road_table : public basic_table<road_node>
{

  public:
	// legacy style initialization, to be performed when the tracks are already joined: ties up the lanes of the pieces
	// which gain or lose them. the junctions go by these, so it comes ahead of their initialization
	void InitLanes() const;
	// the same, to be performed once the junctions are done: closes the ends of the roads which lead nowhere
	void InitRoads() const;
	// to be called with each step of the simulation
	void update(double const Deltatime) const;
	// true if the vehicle may stand for the sake of a bus in a bay
	bool busstop_holds(TDynamicObject const &Vehicle) const;
	// generates geometry of the roads and puts it in the scene
	void create_geometry(scene::scratch_data &Scratchpad) const;
};

// collection of road junctions present in the scene
class junction_table : public basic_table<junction_node>
{

  public:
	// legacy style initialization, to be performed when the tracks are joined, ahead of the roads
	void InitJunctions() const;
	// to be called with each step of the simulation
	void update(double const Deltatime) const;
	// generates geometry of the junctions and puts it in the scene
	void create_geometry(scene::scratch_data &Scratchpad) const;
	// the junction the model stands at as one of its lights and signs, nullptr if there's none
	junction_node *of_model(scene::basic_node const *Node) const;
};

//---------------------------------------------------------------------------
