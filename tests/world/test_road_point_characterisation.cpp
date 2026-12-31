#include "stdafx.h"
#include "doctest.h"

#include "draw.h"
#include "drawing.h"
#include "engine.h"
#include "golden_text.h"
#include "scenery.h"
#include "tracks.h"
#include "vehicles.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "world/MemCell.h"
#include "world/RoadOrder.h"
#include "world/RoadPoint.h"

#include <algorithm>
#include <array>
#include <format>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

// what the points of the roads (world/RoadPoint.cpp) find under and around them: the lanes, the places to stop at ahead of a level
// crossing, the rails which close it; and the traffic of a spawn point, from making its vehicles to putting them on the road again.
// kept as it was before bind(), bind_crossing(), prepare() and update_spawn() were taken apart

namespace {

using test::number;
using test::straight_path;
using kind_type = roadpoint_node::kind_type;

std::string point(glm::dvec3 const &Point)
{
	return std::format("{} {} {}", number(Point.x), number(Point.y), number(Point.z));
}

roadpoint_node &put_point(std::string_view const Name, kind_type const Kind, glm::dvec3 const &Position, std::function<void(roadpoint_node::state &)> const &Define = {})
{
	scene::node_data data;
	data.name = Name;
	auto *node{std::make_unique<roadpoint_node>(data).release()}; // the table owns it
	roadpoint_node::state state;
	state.kind = Kind;
	state.position = Position;
	if (Define)
	{
		Define(state);
	}
	node->define(state);
	simulation::Roadpoints.insert(node);
	return *node;
}

std::string shapes_of(roadpoint_node const &Point)
{
	std::string text;
	for (auto const &shape : Point.create_shapes())
	{
		auto const &vertices{shape.data().vertices};
		text += std::format("  painted: {} vertices, from {} to {}\n", vertices.size(), point(vertices.front().position), point(vertices[vertices.size() - 2].position));
	}
	return text;
}

// what the point is tied to, as far as it tells itself
std::string ties_of(roadpoint_node const &Point)
{
	auto text{std::format("{} at {}, {}, {} rails, cell {}, lanes:", roadpoint_node::keyword(Point.definition().kind), point(Point.definition().position), Point.closed() ? "closed" : "open", Point.rails(),
	                      Point.memcell() != nullptr ? Point.memcell()->name() : "none")};
	for (auto const *lane : Point.lanes())
	{
		text += " " + lane->name();
	}
	text += "\n";
	for (auto const &stop : Point.stops())
	{
		text += std::format("  stop on {} at {} going {}, {} m wide\n", stop.track->name(), point(stop.position), point(stop.direction), number(stop.width));
	}
	text += shapes_of(Point);
	text += test::take_journal();
	return text;
}

// the orders left on the tracks for the drivers
std::string orders()
{
	std::string text;
	for (auto const *track : simulation::Paths.sequence())
	{
		for (auto const &[name, event] : track->m_events2)
		{
			text += std::format("  on {}: {}, velocity {} at {}\n", track->name(), name, number(event->input_value(0)), point(event->input_location()));
		}
	}
	return text;
}

// the lanes the vehicles held by the crossing wait on, and the rails it watches: told by what comes of a vehicle put there
std::string reach_of(roadpoint_node &Crossing)
{
	std::string queue{"  held on:"};
	std::string rails{"  closed from:"};
	auto *cell{Crossing.memcell()};
	if (cell == nullptr)
	{
		return {};
	}
	cell->UpdateValues("", 1.0, 0.0, basic_event::flags::value1);
	Crossing.update(0.0);
	for (auto *track : simulation::Paths.sequence())
	{
		test::Car car{"held"};
		car.object().MyTrack = track;
		if (Crossing.holds(car.object()))
		{
			queue += " " + track->name();
		}
	}
	cell->UpdateValues("", 0.0, 0.0, basic_event::flags::value1);
	Crossing.update(60.0);
	for (auto *track : simulation::Paths.sequence())
	{
		test::Car train{"train"};
		train.object().vPosition = Crossing.definition().position;
		track->Dynamics.push_back(&train.object());
		Crossing.update(1.0);
		if (Crossing.closed())
		{
			rails += " " + track->name();
		}
		track->Dynamics.clear();
		Crossing.update(60.0);
	}
	test::take_journal();
	return queue + "\n" + rails + "\n";
}

void two_lanes(road_node::state &Road)
{
	Road.forward = 1;
	Road.backward = 1;
}

// the traffic of the lanes goes from the piece Before on to the Road, and back
void join_lanes(road_node const &Before, road_node const &Road)
{
	for (std::size_t lane = 0; lane < Road.definition().lanes.size(); ++lane)
	{
		auto *near_end{Before.lane_track(lane, 1)};
		auto *far_end{Road.lane_track(lane, 0)};
		if (near_end == nullptr || far_end == nullptr)
		{
			continue;
		}
		auto const against{lane < static_cast<std::size_t>(Road.definition().backward)};
		test::join_paths(against ? *far_end : *near_end, against ? *near_end : *far_end);
	}
}

// a road along x of Pieces pieces, Length m each, from X on, with their lanes joined
std::vector<road_node *> lay_street(std::string const &Name, double const X, int const Pieces, double const Length, std::function<void(road_node::state &)> const &Define = two_lanes)
{
	std::vector<road_node *> street;
	for (auto idx = 0; idx < Pieces; ++idx)
	{
		auto &road{test::lay_road(std::format("{}{}", Name, idx), straight_path({X + idx * Length, 0.0, 0.0}, {X + (idx + 1) * Length, 0.0, 0.0}), Define)};
		if (false == street.empty())
		{
			join_lanes(*street.back(), road);
		}
		street.push_back(&road);
	}
	return street;
}

struct Rails
{
	TTrack *north{nullptr};
	TTrack *across{nullptr};
	TTrack *south{nullptr};
};

// rails along z over the place at X: a short track across the road, and longer ones on both its sides
Rails lay_rails(std::string const &Name, double const X, double const Height = 0.0)
{
	Rails rails;
	rails.north = &test::lay_path(Name + "-north", straight_path({X, Height, -500.0}, {X, Height, -20.0}), 1);
	rails.across = &test::lay_path(Name + "-across", straight_path({X, Height, -20.0}, {X, Height, 30.0}), 1);
	rails.south = &test::lay_path(Name + "-south", straight_path({X, Height, 30.0}, {X, Height, 900.0}), 1);
	test::join_paths(*rails.north, *rails.across);
	test::join_paths(*rails.across, *rails.south);
	return rails;
}

// a street with rails across it, and others: near and far, over it, removed, and what the ones across it lead to
void lay_rails_leading_on()
{
	lay_street("street", -100.0, 2, 100.0);
	auto const rails{lay_rails("rails", 0.0)};
	lay_rails("second", 5.0);
	lay_rails("aside", 50.0);
	lay_rails("bridge", 1.0, 6.0);
	lay_rails("removed", 2.0).across->m_editorremoved = true;
	// a switch at the end of the rails, and one the rails go through
	auto &points{test::lay_path("points", straight_path({0.0, 0.0, 900.0}, {0.0, 0.0, 930.0}), 1)};
	points.m_paths.push_back(straight_path({0.0, 0.0, 900.0}, {4.0, 0.0, 960.0}));
	points.eType = tt_Switch;
	points.SwitchExtension = std::make_shared<TSwitchExtension>(&points, 2);
	auto &main{test::lay_path("main", straight_path({0.0, 0.0, 930.0}, {0.0, 0.0, 990.0}), 1)};
	auto &loop{test::lay_path("loop", straight_path({4.0, 0.0, 960.0}, {4.0, 0.0, 1990.0}), 1)};
	auto &yard{test::lay_path("yard", straight_path({4.0, 0.0, 1990.0}, {4.0, 0.0, 2990.0}), 1)};
	points.SwitchExtension->pNexts = {&main, &loop};
	points.SwitchExtension->pPrevs = {rails.south, rails.south};
	test::join_paths(*rails.south, points);
	test::join_paths(loop, yard);
	// the path of a road the rails lead to, and rails which lead back to the crossing
	auto &tram{test::lay_path("tram", straight_path({0.0, 0.0, -540.0}, {0.0, 0.0, -500.0}), 2)};
	test::join_paths(tram, *rails.north);
	main.trNext = rails.across;
}

void reset()
{
	test::reset_engine();
	test::reset_scenery();
	test::start_drawing();
}

std::string crossing_report(std::string const &What, roadpoint_node &Crossing)
{
	Crossing.bind();
	// one after another: the first and the last of them take what is in the journal, and compilers go through the parts of one expression
	// each in its own order
	auto text{What + ": " + ties_of(Crossing)};
	text += orders();
	text += reach_of(Crossing);
	return text;
}

template <typename Lay_> std::string crossing_with(std::string const &What, double const Clearance, double const Warning, Lay_ const &Lay)
{
	reset();
	Lay();
	return crossing_report(What, put_point("crossing", kind_type::crossing, {3.0, 0.2, 1.0}, [Clearance, Warning](roadpoint_node::state &State) {
		State.clearance = static_cast<float>(Clearance);
		State.warning = static_cast<float>(Warning);
	}));
}

// the vehicles a spawn point draws from
std::vector<roadpoint_node::vehicle_data> vehicle_kinds(std::vector<std::string> const &Types)
{
	std::vector<roadpoint_node::vehicle_data> kinds;
	for (auto const &type : Types)
	{
		kinds.emplace_back("cars", type + "-skin", type, static_cast<int>(kinds.size()), kinds.size() % 2 == 0 ? "" : "sand");
	}
	return kinds;
}

std::string spawn_report(std::string const &What, roadpoint_node &Spawn)
{
	Spawn.prepare();
	return std::format("{}: {} vehicles, {} waiting, {}", What, Spawn.vehicles(), Spawn.waiting(), ties_of(Spawn));
}

std::string traffic_of(roadpoint_node const &Spawn, double const Time)
{
	auto text{std::format("{} s: {} waiting, {}", number(Time), Spawn.waiting(), TDynamicObject::bDynamicRemove ? "some to take off," : "")};
	for (auto const *vehicle : simulation::Vehicles.sequence())
	{
		text += std::format(" {}{}", vehicle->bEnabled ? "+" : "-", test::name_of(vehicle->MyTrack));
	}
	return text + "\n" + test::take_journal();
}

// what the simulation does with the vehicles of a spawn point meanwhile: they go on, get stuck, go back or leave the road
void stir_traffic(test::Draw &Draw, std::vector<TTrack *> const &Lanes)
{
	for (auto *vehicle : simulation::Vehicles.sequence())
	{
		if (vehicle->MyTrack == nullptr)
		{
			continue;
		}
		if (false == vehicle->bEnabled || Draw.one_in(20))
		{
			vehicle->bEnabled = false;
			vehicle->MyTrack->RemoveDynamicObject(vehicle);
			vehicle->MyTrack = nullptr;
			continue;
		}
		if (Draw.one_in(6))
		{
			static constexpr std::array<double, 7> speeds{0.0, 0.05, 10.0, 14.0, -0.3, -0.6, -8.0};
			vehicle->physics->SetV(speeds[static_cast<std::size_t>(Draw.below(static_cast<int>(speeds.size())))]);
		}
		if (Draw.one_in(3))
		{
			std::erase(vehicle->MyTrack->Dynamics, vehicle);
			vehicle->MyTrack = Lanes[static_cast<std::size_t>(Draw.below(static_cast<int>(Lanes.size())))];
			vehicle->MyTrack->Dynamics.push_back(vehicle);
			vehicle->vPosition.x += Draw.between(0.0, 40.0);
		}
	}
	TDynamicObject::bDynamicRemove = false;
	test::take_journal();
}

std::string traffic_run(int const Seed, int const Steps)
{
	reset();
	Global.random_seed = static_cast<std::uint32_t>(Seed);
	test::Draw draw{static_cast<std::uint32_t>(Seed)};
	auto const street{lay_street("street", -150.0, 3, 100.0)};
	lay_rails("rails", 100.0);
	std::vector<TTrack *> lanes;
	for (auto const *road : street)
	{
		std::ranges::copy(road->tracks(), std::back_inserter(lanes));
	}
	auto &crossing{put_point("crossing", kind_type::crossing, {100.0, 0.0, 0.0})};
	auto &spawn{put_point("spawn", kind_type::spawn, {draw.between(-140.0, 140.0), 0.0, draw.between(-3.0, 3.0)}, [&draw](roadpoint_node::state &State) {
		State.interval = static_cast<float>(draw.between(2.0, 12.0));
		State.variation = static_cast<float>(draw.between(0.0, 1.0));
		State.velocity = static_cast<float>(draw.between(20.0, 90.0));
		State.count = 1 + draw.below(5);
		State.vehicles = vehicle_kinds({"star", "smoky", "driverless", "broken", "missing"});
	})};
	auto text{std::format("run {}: {}", Seed, spawn_report("prepared", spawn))};
	for (auto step = 1; step <= Steps; ++step)
	{
		stir_traffic(draw, lanes);
		if (draw.one_in(15) && crossing.memcell() != nullptr)
		{
			crossing.memcell()->UpdateValues("", draw.below(3) - 1.0, 0.0, basic_event::flags::value1);
		}
		auto const step_time{draw.between(0.1, 3.0)};
		crossing.update(step_time);
		spawn.update(step_time);
		text += traffic_of(spawn, step_time);
	}
	return text;
}

// roads and rails laid anyhow, and a point of each kind among them
std::string bind_run(int const Seed)
{
	reset();
	test::Draw draw{static_cast<std::uint32_t>(Seed)};
	auto const anywhere = [&draw] { return glm::dvec3{draw.between(-60.0, 60.0), draw.between(-2.5, 2.5), draw.between(-60.0, 60.0)}; };
	auto const curved = [&draw, &anywhere] {
		// one after another, as the compilers go through the arguments of a call each in its own order
		auto const from{anywhere()};
		auto const to{anywhere()};
		auto path{straight_path(from, to)};
		if (draw.one_in(2))
		{
			path.points[segment_data::point::control1] = 0.4 * anywhere();
			path.points[segment_data::point::control2] = 0.4 * anywhere();
		}
		return path;
	};
	for (auto idx = 0; idx < 6; ++idx)
	{
		auto &road{test::lay_road(std::format("road{}", idx), curved(), [&draw](road_node::state &State) {
			State.forward = draw.below(3);
			State.backward = 1 + draw.below(2);
			State.lanewidth = static_cast<float>(draw.between(2.5, 4.0));
			State.missing[1][1] = draw.one_in(3) ? 1 : 0;
		})};
		road.m_editorremoved = draw.one_in(8);
	}
	std::vector<TTrack *> rails;
	for (auto idx = 0; idx < 8; ++idx)
	{
		auto const path{curved()};
		auto *track{&test::lay_path(std::format("rail{}", idx), path, draw.one_in(6) ? 2 : 1)};
		if (false == rails.empty() && false == draw.one_in(4))
		{
			test::join_paths(*rails[static_cast<std::size_t>(draw.below(static_cast<int>(rails.size())))], *track);
		}
		rails.push_back(track);
	}
	auto &lanes{simulation::Paths.sequence()};
	for (auto idx = 0; idx < 12; ++idx)
	{
		auto const from{static_cast<std::size_t>(draw.below(static_cast<int>(lanes.size())))};
		auto const to{static_cast<std::size_t>(draw.below(static_cast<int>(lanes.size())))};
		test::join_paths(*lanes[from], *lanes[to]);
	}
	auto text{std::format("run {}\n", Seed)};
	auto &crossing{put_point("crossing", kind_type::crossing, anywhere(), [&draw](roadpoint_node::state &State) {
		State.clearance = static_cast<float>(draw.between(3.0, 40.0));
		State.warning = static_cast<float>(draw.between(20.0, 300.0));
	})};
	text += crossing_report("crossing", crossing);
	auto &despawn{put_point("despawn", kind_type::despawn, anywhere(), [&draw](roadpoint_node::state &State) { State.radius = static_cast<float>(draw.between(1.0, 20.0)); })};
	for (auto *other : {&despawn, &put_point("spawn", kind_type::spawn, anywhere()), &put_point("crosswalk", kind_type::crosswalk, anywhere())})
	{
		other->bind();
		text += ties_of(*other);
	}
	return text;
}

} // namespace

TEST_CASE("road point: a level crossing finds its stops, near and far back along the lanes, and what the drivers are told there")
{
	std::string text;
	auto const pieces = [](int const Count, double const Length) {
		return [Count, Length] {
			lay_street("street", -0.5 * Count * Length, Count, Length);
			lay_rails("rails", 0.0);
		};
	};
	text += crossing_with("on the piece itself", 6.0, 800.0, pieces(3, 100.0));
	text += crossing_with("on the pieces before", 80.0, 800.0, pieces(5, 60.0));
	text += crossing_with("past the first piece", 400.0, 800.0, pieces(3, 60.0));
	text += crossing_with("too many pieces back", 90.0, 100.0, pieces(60, 5.0));
	text += crossing_with("pieces so short that the line of the vehicles ends early", 6.0, 100.0, pieces(150, 2.0));
	text += crossing_with("a road which leads back to itself", 6.0, 100.0, [] {
		auto const street{lay_street("street", -90.0, 3, 60.0)};
		test::join_paths(*street.back()->lane_track(1, 1), *street.front()->lane_track(1, 0));
		// and the ends of both its directions tied together
		test::join_paths(*street.front()->lane_track(1, 1), *street.back()->lane_track(0, 1));
	});
	text += crossing_with("lanes led on by a junction", 60.0, 100.0, [] {
		auto const street{lay_street("street", -20.0, 1, 40.0)};
		auto &way{test::lay_path("way", straight_path({-60.0, 0.0, 0.0}, {-20.0, 0.0, 0.0}), 2)};
		test::join_paths(way, *street.front()->lane_track(1, 0));
		// and one which leads elsewhere, although the lane comes from it
		auto const other{lay_street("other", 20.0, 1, 40.0)};
		// the recorded text would show it, had the street no such lane
		if (auto *lane{street.front()->lane_track(0, 1)}; lane != nullptr) {
			lane->trPrev = other.front()->lane_track(0, 0);
		}
	});
	text += crossing_with("lanes with nothing laid for them", 60.0, 100.0, [] {
		auto const street{lay_street("street", -60.0, 3, 40.0)};
		street[1]->lane_track(0, 0)->m_paths.clear();
		street[0]->lane_track(1, 0)->m_paths.clear();
	});
	text += crossing_with("a piece which gains and loses lanes", 6.0, 100.0, [] {
		lay_street("street", -100.0, 1, 200.0, [](road_node::state &Road) {
			Road.forward = 2;
			Road.backward = 2;
			Road.missing = {{{1, 0}, {0, 1}}};
		});
	});
	text += crossing_with("no road", 6.0, 100.0, [] { lay_rails("rails", 0.0); });
	text += crossing_with("the nearest of the roads", 6.0, 100.0, [] {
		test::lay_road("above", straight_path({-50.0, 6.0, 0.0}, {50.0, 6.0, 0.0}), &two_lanes);
		test::lay_road("aside", straight_path({-50.0, 0.0, 3.0}, {50.0, 0.0, 3.0}), &two_lanes);
		test::lay_road("nearest", straight_path({-50.0, 0.0, 1.5}, {50.0, 0.0, 1.5}), &two_lanes);
		test::lay_road("farther", straight_path({-50.0, 0.0, 4.0}, {50.0, 0.0, 4.0}), &two_lanes);
		test::lay_road("removed", straight_path({-50.0, 0.0, 1.0}, {50.0, 0.0, 1.0}), &two_lanes).m_editorremoved = true;
		simulation::Roads.sequence().push_back(nullptr);
	});
	test::check_golden_text("road_point_stops", text);
}

TEST_CASE("road point: a level crossing finds the rails which close it, along them up to the warning distance")
{
	std::string text;
	for (auto const warning : {5.0, 40.0, 490.0, 520.0, 2000.0})
	{
		text += crossing_with(std::format("warning {}", number(warning)), 8.0, warning, &lay_rails_leading_on);
	}
	test::check_golden_text("road_point_rails", text);
}

TEST_CASE("road point: the memory cell of a level crossing, and the crossing tied anew to other roads")
{
	std::string text;
	for (std::string const name : {"none", "", "gate"})
	{
		reset();
		lay_street("street", -100.0, 2, 100.0);
		text += crossing_report("named \"" + name + "\"", put_point(name, kind_type::crossing, {0.0, 0.0, 0.0}));
	}
	reset();
	auto const street{lay_street("street", -100.0, 2, 100.0)};
	auto const rails{lay_rails("rails", 0.0)};
	auto &crossing{put_point("crossing", kind_type::crossing, {0.0, 0.0, 0.0}, [](roadpoint_node::state &State) { State.memcell = "gate:block"; })};
	text += crossing_report("the first time", crossing);
	text += crossing_report("once more", crossing);
	crossing.memcell()->UpdateValues("", 1.0, 0.0, basic_event::flags::value1);
	crossing.update(0.1);
	text += "closed\n" + test::take_journal() + orders();
	crossing.bind();
	text += "tied while closed: " + ties_of(crossing) + orders();
	// the region of the cell goes away, and so does one of the rails
	text += std::format("let go: {}\n", crossing.let_go({rails.across}, {crossing.memcell()}));
	simulation::Memory.purge("gate:block");
	text += crossing_report("without its cell", crossing);
	for (auto *road : street)
	{
		road->m_editorremoved = true;
	}
	text += crossing_report("without its road", crossing);
	crossing.m_editorremoved = true;
	text += crossing_report("removed", crossing);
	test::check_golden_text("road_point_cells", text);
}

TEST_CASE("road point: where the vehicles appear, where they're taken away and where the pedestrians cross")
{
	std::string text;
	reset();
	lay_street("street", -100.0, 2, 100.0);
	test::lay_road("wide", straight_path({-50.0, 0.0, 40.0}, {50.0, 0.0, 60.0}), [](road_node::state &Road) {
		Road.forward = 3;
		Road.backward = 2;
		Road.taper = {1.f, 0.5f};
	});
	test::lay_road("changing", straight_path({-50.0, 0.0, -40.0}, {50.0, 0.0, -40.0}), [](road_node::state &Road) {
		Road.forward = 2;
		Road.backward = 2;
		Road.missing = {{{1, 1}, {0, 0}}};
	});
	test::lay_road("high", straight_path({-50.0, 7.0, -41.0}, {50.0, 7.0, -41.0}), &two_lanes);
	test::lay_road("removed", straight_path({-50.0, 0.0, -42.0}, {50.0, 0.0, -42.0}), &two_lanes).m_editorremoved = true;
	test::lay_road("unlaid", straight_path({-50.0, 0.0, -43.0}, {50.0, 0.0, -43.0}), &two_lanes).lane_track(0, 0)->m_paths.clear();
	simulation::Roads.sequence().push_back(nullptr);
	std::vector<glm::dvec3> const places{{-99.0, 0.0, 1.0}, {-60.0, 0.0, -1.0}, {2.0, 0.5, 0.3}, {98.0, 0.0, -2.0}, {0.0, 0.0, 48.0}, {45.0, 0.0, 57.0}, {-48.0, 0.0, -40.2}, {0.0, 0.0, -39.7}, {47.0, 0.0, -43.0}, {0.0, 0.0, 20.0}, {300.0, 0.0, 0.0}};
	for (auto const &place : places)
	{
		for (auto const kind : {kind_type::spawn, kind_type::despawn, kind_type::crosswalk})
		{
			auto &node{put_point("", kind, place, [](roadpoint_node::state &State) { State.radius = 5.f; })};
			node.bind();
			text += ties_of(node);
		}
	}
	auto &removed{put_point("", kind_type::spawn, places.front())};
	removed.m_editorremoved = true;
	removed.bind();
	text += ties_of(removed);
	test::check_golden_text("road_point_places", text);
}

TEST_CASE("road point: the vehicles of a spawn point made once, of the kinds listed, the ones which can't be told of")
{
	std::string text;
	auto const street = [] {
		reset();
		lay_street("street", -100.0, 2, 100.0);
	};
	auto const spawn = [](std::string const &Name, int const Count, std::vector<std::string> const &Types, double const Z = 1.0) -> roadpoint_node & {
		return put_point(Name, kind_type::spawn, {-40.0, 0.0, Z}, [Count, &Types](roadpoint_node::state &State) {
			State.count = Count;
			State.vehicles = vehicle_kinds(Types);
		});
	};
	street();
	text += spawn_report("each kind", spawn("spawn", 8, {"star", "smoky", "driverless"}));
	text += spawn_report("the name taken", spawn("spawn", 2, {"star"}));
	street();
	text += spawn_report("some which can't be made", spawn("spawn", 6, {"missing", "star", "broken"}));
	text += spawn_report("none which can be made", spawn("other", 3, {"missing", "broken"}));
	text += spawn_report("none listed", spawn("third", 3, {}));
	auto &none{spawn("fourth", 3, {"star"}, 30.0)};
	text += spawn_report("on no lane", none);
	text += spawn_report("on no lane, asked again", none);
	auto &once{spawn("fifth", 1, {"star"})};
	text += spawn_report("once", once);
	text += spawn_report("once, asked again", once);
	auto &removed{spawn("sixth", 1, {"star"})};
	removed.m_editorremoved = true;
	text += spawn_report("removed", removed);
	text += spawn_report("with no name", spawn("", 2, {"star"}));
	auto &other{put_point("seventh", kind_type::despawn, {-40.0, 0.0, 0.0})};
	text += spawn_report("not a spawn point", other);
	street();
	Global.test.enabled = true;
	Global.test.no_assets = true;
	text += spawn_report("left out", spawn("spawn", 3, {"star"}));
	Global.test = {};
	test::check_golden_text("road_point_vehicles", text);
}

TEST_CASE("road point: the traffic of a spawn point not made ready ahead, one with no vehicles and one with no lane")
{
	std::string text;
	reset();
	lay_street("street", -100.0, 2, 100.0);
	auto const define = [](std::vector<std::string> const &Types) {
		return [&Types](roadpoint_node::state &State) {
			State.count = 2;
			State.vehicles = vehicle_kinds(Types);
		};
	};
	std::vector<std::string> const some{"star"};
	std::vector<std::string> const none;
	auto &ready{put_point("ready", kind_type::spawn, {-40.0, 0.0, 1.0}, define(some))};
	auto &empty{put_point("empty", kind_type::spawn, {-40.0, 0.0, 1.0}, define(none))};
	auto &nowhere{put_point("nowhere", kind_type::spawn, {-40.0, 0.0, 30.0}, define(some))};
	for (auto step = 0; step < 3; ++step)
	{
		for (auto *node : {&ready, &empty, &nowhere})
		{
			node->update(30.0);
			text += traffic_of(*node, 30.0);
		}
	}
	// a vehicle told to go which is on no track
	auto *vehicle{simulation::Vehicles.sequence().front()};
	vehicle->bEnabled = true;
	vehicle->MyTrack = nullptr;
	ready.update(30.0);
	text += traffic_of(ready, 30.0);
	test::check_golden_text("road_point_unready", text);
}

TEST_CASE("road point: the vehicles of a spawn point are counted in the isolated section of their lane only while they're on the road")
{
	test::Railway railway; // owns the sections, longer than the lanes have them
	reset();
	std::vector<TTrack *> lanes;
	for (auto const *road : lay_street("street", -100.0, 2, 100.0))
	{
		std::ranges::copy(road->tracks(), std::back_inserter(lanes));
	}
	for (auto *lane : lanes)
	{
		railway.isolate(*lane, "section");
	}
	auto const axles = [&lanes] {
		auto count{0};
		for (auto const *lane : lanes)
		{
			count += lane->Isolated.front()->axles();
		}
		return count;
	};
	// what the table of the vehicles does with each one taken off, whenever any of them is
	auto const erase_disabled = [] {
		for (auto *vehicle : simulation::Vehicles.sequence())
		{
			if (false == vehicle->bEnabled)
			{
				vehicle->Axle0.CountOut();
				vehicle->Axle1.CountOut();
			}
		}
	};
	auto &spawn{put_point("spawn", kind_type::spawn, {-40.0, 0.0, 1.0}, [](roadpoint_node::state &State) {
		State.count = 3;
		State.vehicles = vehicle_kinds({"star"});
	})};
	spawn.prepare();
	CHECK(spawn.waiting() == 3);
	CHECK(axles() == 0);
	erase_disabled();
	CHECK(axles() == 0);
	spawn.update(30.0);
	CHECK(spawn.waiting() == 2);
	CHECK(axles() == 2);
	erase_disabled();
	CHECK(axles() == 2);
	test::reset_scenery();
	test::take_journal();
}

TEST_CASE("road point: a spawn point put back as it was sends the same vehicles at the same times as it did the first time")
{
	reset();
	auto const street{lay_street("street", -100.0, 2, 100.0)};
	auto &spawn{put_point("spawn", kind_type::spawn, {-40.0, 0.0, 1.0}, [](roadpoint_node::state &State) {
		State.interval = 5.0f;
		State.variation = 1.0f;
		State.count = 5;
		State.vehicles = vehicle_kinds({"star", "smoky"});
	})};
	spawn.prepare();
	// each vehicle is taken off the road a step after it was put there, so all of them wait each time the point is asked
	auto const run = [&spawn] {
		std::string sent;
		for (auto step = 1; step <= 200; ++step)
		{
			spawn.update(0.5);
			for (auto const &[vehicle, standing] : spawn.remembered_traffic().standing)
			{
				sent += std::format("{}: {}\n", step, vehicle->name());
				TakeOffTheRoad(*simulation::Vehicles.find(vehicle->name()));
			}
		}
		return sent;
	};
	run();
	auto const memory{spawn.remembered_traffic()};
	auto const first{run()};
	CHECK(std::ranges::count(first, '\n') > 10);
	CHECK(run() != first);
	spawn.restore(memory);
	CHECK(spawn.remembered_traffic().timer == memory.timer);
	CHECK(run() == first);

	// a vehicle on the road goes on standing for as long as it did
	auto *vehicle{simulation::Vehicles.sequence().front()};
	vehicle->bEnabled = true;
	vehicle->MyTrack = street.front()->tracks().front();
	spawn.restore({.timer = 100.0, .draws = 7, .standing = {{vehicle, 12.5}}});
	auto const standing{spawn.remembered_traffic()};
	CHECK(standing.timer == 100.0);
	CHECK(standing.draws == 7);
	REQUIRE(standing.standing.size() == 1);
	CHECK(standing.standing.begin()->second == 12.5);
	test::reset_scenery();
	test::take_journal();
}

TEST_CASE("road point: a run of the traffic of a spawn point, its vehicles stuck, gone back, held at a crossing and taken off the road")
{
	std::string text;
	for (auto seed = 1; seed <= test::runs(4, 3000); ++seed)
	{
		text += traffic_run(seed, test::runs(60, 200));
	}
	test::reset_scenery();
	test::check_golden_text("road_point_traffic", text);
}

TEST_CASE("road point: points among roads and rails laid at random")
{
	std::string text;
	for (auto seed = 1; seed <= test::runs(20, 5000); ++seed)
	{
		text += bind_run(seed);
	}
	test::reset_scenery();
	test::check_golden_text("road_point_random", text);
}
