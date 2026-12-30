#include "stdafx.h"
#include "doctest.h"

#include "draw.h"
#include "engine.h"
#include "golden_text.h"
#include "tracks.h"
#include "vehicles.h"
#include "vehicle/wheelsweep.h"
#include "world/TrkFoll.h"
#include "world/trackrunoff.h"

#include <cmath>
#include <cstdint>
#include <format>
#include <map>
#include <string>
#include <utility>
#include <vector>

// where an axle gets along the tracks, joints, switches and crossroads (world/TrkFoll.cpp), and what it asks of them on its way: the
// events, the counts of the sections, the switches it trails, the vehicle handed from a track to the next one. kept as it was before
// Move(), SetCurrentTrack() and CrossEntry() were taken apart

namespace {

using test::Car;
using test::number;
using test::PathEnd;
using test::Railway;

std::string point(glm::dvec3 const &Point)
{
	return std::format("{} {} {}", number(Point.x), number(Point.y), number(Point.z));
}

std::string state_of(TTrackFollower const &Axle)
{
	auto text{std::format("on {} at {} going {}, way {} path {}, flags {} {}", test::name_of(Axle.GetTrack()), number(Axle.GetTranslation()), number(Axle.GetDirection()), Axle.Path(), Axle.GetPath(),
	                      Axle.EventFlags(), Axle.EventallFlags())};
	// the heading as a sine and a cosine, half a turn has two signs
	text += std::format(", at {} turned {} {} {}/{}", point(Axle.pPosition), number(Axle.vAngles.x), number(Axle.vAngles.y), number(std::sin(Axle.vAngles.z)), number(std::cos(Axle.vAngles.z)));
	for (auto const &[track, path] : Axle.Paths().entries())
	{
		text += std::format(", ran over {} by {}", static_cast<TTrack const *>(track)->name(), path);
	}
	return text;
}

// moves the axle, and tells what came of it: the outcome, where it is, and the journal
std::string moved(TTrackFollower &Axle, double const Distance, bool const Primary)
{
	auto const outcome{Axle.Move(Distance, Primary)};
	auto text{std::format("move {}{}: {}, {}", number(Distance), Primary ? " leading" : "", outcome ? "done" : "failed", state_of(Axle))};
	if (auto const *entry{Axle.TakeFacingEntry()}; entry != nullptr)
	{
		text += ", onto the points of " + entry->name();
	}
	return text + "\n" + test::take_journal();
}

void put(TTrackFollower &Axle, Car &Vehicle, TTrack &Track, double const Distance, double const Direction)
{
	Axle.Init(&Track, &Vehicle.object(), Direction);
	Axle.Move(Distance * Direction, false);
	Track.Dynamics.push_back(&Vehicle.object());
	Vehicle.object().MyTrack = &Track;
	test::take_journal();
}

// a track with an event of each kind
void give_events(TTrack &Track)
{
	Track.m_events = true;
	auto const named = [&Track](std::string const &Kind) { return TTrack::event_sequence{{Track.name() + Kind, nullptr}}; };
	Track.m_events0 = named("0");
	Track.m_events0all = named("0all");
	Track.m_events1 = named("1");
	Track.m_events1all = named("1all");
	Track.m_events2 = named("2");
	Track.m_events2all = named("2all");
}

// three tracks in a line, 64 m each, the first and the last turned as asked
struct Line
{
	Line(bool const Firstturned, bool const Lastturned)
	{
		using enum test::PathEnd;
		first = &laid("first", 0.0, Firstturned);
		middle = &laid("middle", 64.0, false);
		last = &laid("last", 128.0, Lastturned);
		railway.join(*first, Firstturned ? start : end, *middle, start);
		railway.join(*middle, end, *last, Lastturned ? end : start);
		for (auto *track : {first, middle, last})
		{
			railway.isolate(*track, "section-" + track->name());
		}
	}
	TTrack &laid(std::string const &Name, double const From, bool const Turned)
	{
		glm::dvec3 const nearer{0.0, 1.0, From};
		glm::dvec3 const farther{0.0, 1.0, From + 64.0};
		return Turned ? railway.straight(Name, farther, nearer) : railway.straight(Name, nearer, farther);
	}

	Railway railway;
	TTrack *first{nullptr};
	TTrack *middle{nullptr};
	TTrack *last{nullptr};
};

// a switch between the approach and the two tracks behind it
struct Turnout
{
	Turnout()
	{
		using enum test::PathEnd;
		approach = &railway.straight("approach", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0});
		points = &railway.turnout("points", {0.0, 0.0, 64.0}, {0.0, 0.0, 96.0}, {3.0, 0.0, 96.0});
		straight = &railway.straight("straight", {0.0, 0.0, 96.0}, {0.0, 0.0, 160.0});
		// this one laid towards the switch
		siding = &railway.curve("siding", {{{9.0, 0.5, 160.0}, {8.0, 0.5, 140.0}, {5.0, 0.2, 118.0}, {3.0, 0.0, 96.0}}});
		railway.join(*approach, end, *points, start);
		railway.join(*points, end, *straight, start);
		railway.join(*points, diverging, *siding, end);
		railway.isolate(*points, "section");
	}

	Railway railway;
	TTrack *approach{nullptr};
	TTrack *points{nullptr};
	TTrack *straight{nullptr};
	TTrack *siding{nullptr};
};

// takes an axle of the Vehicle, or a probe, from the Start over the switch Set one way, back and forth
std::string switch_passed(Turnout const &Way, Car &Vehicle, TTrack &Start, int const Set, bool const Probe)
{
	std::vector<TTrackFollower::Passage> passages;
	TTrackFollower probing;
	auto &axle{Probe ? probing : Vehicle.object().Axle0};
	test::set_switch(*Way.points, Set);
	// towards the switch
	put(axle, Vehicle, Start, 20.0, &Start == Way.straight ? -1.0 : 1.0);
	if (Probe)
	{
		probing.MakeProbe(&Vehicle.object(), &passages);
	}
	auto text{std::format("set to {}, from {}{}\n", Set, Start.name(), Probe ? ", a probe" : "")};
	for (auto const distance : {50.0, 5.0, 45.0, -45.0, -70.0})
	{
		text += moved(axle, distance, true);
		// thrown when the axle is on it, and once more behind it
		test::set_switch(*Way.points, 1 - Way.points->GetSwitchState());
	}
	for (auto const &[track, from, to] : passages)
	{
		text += std::format("passed {} from {} to {}\n", track->name(), number(from), number(to));
	}
	for (auto *track : {Way.approach, Way.straight, Way.siding, Way.points})
	{
		track->Dynamics.clear();
	}
	return text;
}

// crossroads of three or four roads, 40 m each, every other one laid away from the crossing; Gap from the ends of its ways to the roads
struct Crossing
{
	explicit Crossing(int const Roads, double const Gap = 0.0)
	{
		std::vector<glm::dvec3> const ways{{0.0, 0.0, -1.0}, {0.2, 0.0, 1.0}, {-1.0, 0.0, 0.1}, {1.0, 0.0, 0.0}};
		std::vector<glm::dvec3> ends;
		for (auto end = 0; end < Roads; ++end)
		{
			ends.push_back(10.0 * glm::normalize(ways[end]));
		}
		crossing = &railway.crossroads("crossing", ends);
		for (auto end = 0; end < Roads; ++end)
		{
			auto const way{glm::normalize(ways[end])};
			auto const closeend{(10.0 + Gap) * way};
			auto const farend{(50.0 + Gap) * way};
			auto const name{std::format("road{}", end)};
			auto const outwards{end % 2 == 0};
			auto &road{outwards ? railway.straight(name, closeend, farend) : railway.straight(name, farend, closeend)};
			road.iCategoryFlag = 2;
			railway.join_road(road, outwards ? PathEnd::start : PathEnd::end, *crossing, end);
			roads.push_back(&road);
		}
	}
	// the axle on the road of the End, going to the crossing, 5 m from it
	void approach(TTrackFollower &Axle, Car &Vehicle, int const End) const
	{
		auto const outwards{End % 2 == 0};
		put(Axle, Vehicle, *roads[End], outwards ? 5.0 : 35.0, outwards ? -1.0 : 1.0);
	}

	Railway railway;
	TTrack *crossing{nullptr};
	std::vector<TTrack *> roads;
};

struct EventCase
{
	bool moving;
	bool primary;
	int driver; // none, one of the consist, another
	int leader; // none, going forwards, going backwards by its own vehicle, in a vehicle turned the other way
	bool turned; // the vehicle in the consist
	double direction;
	double distance;
};

std::string event_case(EventCase const &Case)
{
	test::reset_engine();
	Railway railway;
	auto &track{railway.straight("t", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
	give_events(track);
	Car car{"car", Case.primary ? 1 : 0};
	Car leader{"leader"};
	car.object().iDirection = Case.turned ? 0 : 1;
	car.runs(Case.moving ? 5.0 : 0.0);
	if (Case.driver > 0)
	{
		car.driven(Case.driver == 1);
	}
	car.object().ctOwner = nullptr;
	if (Case.leader > 0)
	{
		leader.driven(true, Case.leader == 2 ? -1 : 1);
		leader.object().iDirection = Case.leader == 3 ? 0 : 1;
		car.led_by(leader);
	}
	auto &axle{car.object().Axle0};
	put(axle, car, track, 32.0, Case.direction);
	auto text{std::format("{} {} driver{} leader{} {} {} {}:", Case.moving ? "moving" : "standing", Case.primary ? "leading" : "trailing", Case.driver, Case.leader, Case.turned ? "turned" : "straight",
	                      number(Case.direction), number(Case.distance))};
	for (auto step = 0; step < 2; ++step)
	{
		axle.Move(Case.distance, Case.primary);
		text += std::format(" | {} {}", axle.EventFlags(), axle.EventallFlags());
		for (auto const &entry : test::journal())
		{
			text += "; " + entry;
		}
		test::journal().clear();
	}
	return text + "\n";
}

// the axle goes over the crossing from the road of the End with the Way its driver wants, and on by the road it leads to
std::string crossed(Crossing const &Roads, TTrackFollower &Axle, Car &Vehicle, int const End, int const Way)
{
	test::wish_way(Vehicle, Way);
	Roads.approach(Axle, Vehicle, End);
	auto text{std::format("from {} by {}: ", End, Way)};
	auto const on{Axle.Move(8.0, true)};
	text += std::format("{} way {} going {} at {}", on ? "on" : "failed", Axle.Path(), number(Axle.GetDirection()), number(Axle.GetTranslation()));
	auto const off{Axle.Move(20.0, true)};
	text += std::format(", then {} {} going {} at {}\n", off ? "on" : "failed", test::name_of(Axle.GetTrack()), number(Axle.GetDirection()), number(Axle.GetTranslation()));
	return text + test::take_journal();
}

// a loop of tracks of all kinds, for long runs: a switch from its points, two tracks, a switch from its heel, a crossing, and back
struct Yard
{
	Yard()
	{
		auto &west{railway.straight("west", {0.0, 0.0, 0.0}, {0.0, 0.0, 60.0})};
		entry = &railway.turnout("entry", {0.0, 0.0, 60.0}, {0.0, 0.0, 90.0}, {-3.0, 0.0, 90.0});
		auto &main{railway.straight("main", {0.0, 0.0, 90.0}, {0.0, 0.3, 150.0})};
		auto &loop{railway.curve("loop", {{{-3.0, 0.0, 150.0}, {-5.0, 0.0, 130.0}, {-5.0, 0.0, 110.0}, {-3.0, 0.0, 90.0}}})};
		exit = &railway.turnout("exit", {0.0, 0.0, 180.0}, {0.0, 0.3, 150.0}, {-3.0, 0.0, 150.0});
		auto &east{railway.straight("east", {0.0, 0.0, 180.0}, {0.0, 0.0, 200.0})};
		crossing = &railway.crossroads("crossing", {{0.0, 0.0, 200.0}, {0.0, 0.0, 220.0}, {-10.0, 0.0, 210.0}, {10.0, 0.0, 210.0}});
		auto &back{railway.curve("back", {{{0.0, 0.0, 220.0}, {0.0, 0.0, 400.0}, {200.0, 0.0, -200.0}, {0.0, 0.0, 0.0}}})};
		auto &side{railway.curve("side", {{{-10.0, 0.0, 210.0}, {-60.0, 0.0, 210.0}, {60.0, 0.0, 240.0}, {10.0, 0.0, 210.0}}})};
		railway.join(west, PathEnd::end, *entry, PathEnd::start);
		railway.join(*entry, PathEnd::end, main, PathEnd::start);
		railway.join(*entry, PathEnd::diverging, loop, PathEnd::end);
		railway.join(main, PathEnd::end, *exit, PathEnd::end);
		railway.join(loop, PathEnd::start, *exit, PathEnd::diverging);
		railway.join(*exit, PathEnd::start, east, PathEnd::start);
		railway.join_road(east, PathEnd::end, *crossing, 0);
		railway.join_road(back, PathEnd::start, *crossing, 1);
		railway.join_road(side, PathEnd::start, *crossing, 2);
		railway.join_road(side, PathEnd::end, *crossing, 3);
		railway.join(back, PathEnd::end, west, PathEnd::start);
		for (auto const &track : railway.tracks())
		{
			railway.isolate(*track, "s-" + track->name());
		}
		give_events(main);
		give_events(*entry);
		give_events(back);
		start = &west;
	}

	Railway railway;
	TTrack *start{nullptr};
	TTrack *entry{nullptr};
	TTrack *exit{nullptr};
	TTrack *crossing{nullptr};
};

std::string yard_run(std::uint32_t const Seed, int const Steps)
{
	test::reset_engine();
	test::Draw draw{Seed};
	Yard yard;
	Car car{"car", 1};
	Car other{"other"};
	car.driven(true, draw.below(2) == 0 ? 1 : -1);
	other.led_by(car);
	test::couple(car, other);
	std::vector const axles{&car.object().Axle0, &car.object().Axle1, &other.object().Axle0, &other.object().Axle1};
	auto place{45.0};
	for (auto *axle : axles)
	{
		auto &vehicle{axle == axles[0] || axle == axles[1] ? car : other};
		axle->Init(yard.start, &vehicle.object(), 1.0);
		axle->Move(place, false);
		place -= 12.0;
	}
	yard.start->AddDynamicObject(&car.object());
	yard.start->AddDynamicObject(&other.object());
	test::take_journal();

	auto text{std::format("run {}\n", Seed)};
	for (auto step = 0; step < Steps; ++step)
	{
		if (draw.below(4) == 0)
		{
			auto &track{draw.below(2) == 0 ? *yard.entry : *yard.exit};
			test::set_switch(track, draw.below(2));
		}
		test::wish_way(car, draw.below(13) - 6);
		test::wish_way(other, draw.below(13) - 6);
		car.runs(draw.below(8) == 0 ? 0.0 : 10.0);
		auto const distance{draw.between(-40.0, 70.0)};
		for (std::size_t idx = 0; idx < axles.size(); ++idx)
		{
			text += std::format("{} {}", idx, moved(*axles[idx], distance, idx % 2 == 0));
		}
	}
	test::uncouple_all();
	return text;
}

} // namespace

TEST_CASE("axle: over the joints of a line, whichever way its tracks are laid, forwards, backwards and to the very ends of the tracks")
{
	std::string text;
	for (auto const turned : {0, 1, 2, 3})
	{
		for (auto const direction : {1.0, -1.0})
		{
			test::reset_engine();
			Line line{(turned & 1) != 0, (turned & 2) != 0};
			Car car{"car"};
			car.runs(10.0);
			auto &axle{car.object().Axle0};
			put(axle, car, *line.middle, 32.0, direction);
			text += std::format("line {} going {}: {}\n", turned, number(direction), state_of(axle));
			for (auto const distance : {0.0, 10.0, 22.0, 0.5, -0.5, 40.0, -90.0, 0.0, -45.25, 128.0})
			{
				text += moved(axle, distance, distance != 10.0);
			}
			// the other axle of the vehicle hands it to no track
			text += moved(axle, -60.0, false);
		}
	}
	test::check_golden_text("track_follower_line", text);
}

TEST_CASE("axle: the events of a track by who drives the vehicle, which way and whether it moves")
{
	std::string text;
	for (auto idx = 0; idx < 2 * 2 * 3 * 4 * 2 * 2 * 2; ++idx)
	{
		auto left{idx};
		auto const pick = [&left](int const Count) {
			auto const picked{left % Count};
			left /= Count;
			return picked;
		};
		EventCase scene{};
		scene.distance = pick(2) == 0 ? 3.0 : -3.0;
		scene.direction = pick(2) == 0 ? 1.0 : -1.0;
		scene.turned = pick(2) == 1;
		scene.leader = pick(4);
		scene.driver = pick(3);
		scene.primary = pick(2) == 1;
		scene.moving = pick(2) == 1;
		text += event_case(scene);
	}
	test::check_golden_text("track_follower_events", text);
}

TEST_CASE("axle: onto a switch from its points and from its heel, and the switch thrown under it")
{
	std::string text;
	for (auto const set : {0, 1})
	{
		for (auto const probe : {false, true})
		{
			test::reset_engine();
			Turnout turnout;
			Car car{"car"};
			car.runs(10.0);
			for (auto *start : {turnout.approach, turnout.straight, turnout.siding})
			{
				text += switch_passed(turnout, car, *start, set, probe);
			}
		}
	}
	test::check_golden_text("track_follower_switch", text);
}

TEST_CASE("axle: over the crossroads by the way its driver wants, where it starts at the road the axle comes by")
{
	std::string text;
	for (auto const roads : {3, 4})
	{
		for (auto const gap : {0.0, 0.8, 1.5})
		{
			test::reset_engine();
			Crossing crossing{roads, gap};
			Car car{"car"};
			car.runs(10.0);
			text += std::format("{} roads, {} m from the crossing\n", roads, number(gap));
			// the codes of its ways, either way along them, and none
			auto const ways{roads == 4 ? 6 : 3};
			auto const codes{2 * ways + 1};
			for (auto idx = 0; idx < roads * codes; ++idx)
			{
				text += crossed(crossing, car.object().Axle0, car, idx / codes, idx % codes - ways);
			}
		}
	}
	test::check_golden_text("track_follower_crossroads", text);
}

TEST_CASE("axle: over the crossroads after the other axle of the vehicle and the vehicles coupled to it, and a probe over it")
{
	test::reset_engine();
	std::string text;
	Crossing crossing{4};
	// one of the ways isn't laid
	crossing.crossing->SwitchExtension->Segments[4] = nullptr;
	Car first{"first"};
	Car second{"second"};
	Car third{"third"};
	test::couple(first, second);
	test::couple(second, third);
	for (auto idx = 0; idx < 4 * 6; ++idx)
	{
		auto const end{idx / 6};
		auto const way{idx % 6 + 1};
		// the one ahead of it on the crossing, by the way of the number, from either of its ends
		for (auto *ahead : {&second.object().Axle1, &first.object().Axle0, &third.object().Axle1})
		{
			ahead->Place(crossing.crossing, way, 4.0, 1.0, 0, 0);
			auto path{ahead->Path()}; // before the other axle moves
			text += std::format("another axle on {}, {}", path, crossed(crossing, second.object().Axle0, second, end, 1));
			ahead->Place(crossing.crossing, -way, 4.0, -1.0, 0, 0);
			path = ahead->Path();
			text += std::format("another axle on {}, {}", path, crossed(crossing, second.object().Axle0, second, end, -2));
			ahead->Detach();
		}
	}
	test::uncouple_all();
	for (auto idx = 0; idx < 2 * 4 * 13; ++idx)
	{
		if (idx == 4 * 13)
		{
			// two of the roads end at the crossing
			crossing.crossing->SwitchExtension->pNexts[0] = nullptr;
			crossing.crossing->SwitchExtension->pPrevs[1] = nullptr;
		}
		std::vector<TTrackFollower::Passage> passages;
		TTrackFollower probe;
		probe.MakeProbe(&second.object(), &passages);
		text += "probe " + crossed(crossing, probe, second, idx / 13 % 4, idx % 13 - 6);
		for (auto const &[track, from, to] : passages)
		{
			text += std::format("  passed {} from {} to {}\n", track->name(), number(from), number(to));
		}
	}
	test::check_golden_text("track_follower_crossroads_shared", text);
}

TEST_CASE("axle: going back in the middle of the crossroads it gets on the road it came by")
{
	for (auto const roads : {3, 4})
	{
		test::reset_engine();
		Crossing crossing{roads};
		Car car{"car"};
		car.runs(10.0);
		auto &axle{car.object().Axle0};
		auto const ways{roads == 4 ? 6 : 3};
		for (auto end = 0; end < roads; ++end)
		{
			for (auto way = -ways; way <= ways; ++way)
			{
				CAPTURE(roads);
				CAPTURE(end);
				CAPTURE(way);
				test::wish_way(car, way);
				axle.Reset(); // Init() keeps how far along its track the axle was
				crossing.approach(axle, car, end);
				auto const place{axle.pPosition};
				auto const direction{axle.GetDirection()};
				CHECK(axle.Move(8.0, true));
				CHECK(axle.GetTrack() == crossing.crossing);
				CHECK(axle.Move(-8.0, true));
				CHECK(axle.GetTrack() == crossing.roads[end]);
				CHECK(axle.GetDirection() == direction);
				CHECK(glm::distance(axle.pPosition, place) < 0.01);
				car.object().MyTrack->Dynamics.clear();
				test::take_journal();
			}
		}
	}
}

TEST_CASE("axle: past the end of the tracks, onto a track which takes the vehicles away, and with no track at all")
{
	std::string text;
	for (auto const direction : {1.0, -1.0})
	{
		test::reset_engine();
		Railway railway;
		auto &only{railway.straight("only", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
		railway.isolate(only, "section");
		Car car{"car"};
		car.runs(10.0);
		put(car.object().Axle0, car, only, 32.0, direction);
		text += moved(car.object().Axle0, 40.0, true);
		text += moved(car.object().Axle0, -90.0, true);
		// a probe stops at the end
		TTrackFollower probe;
		put(probe, car, only, 32.0, direction);
		probe.MakeProbe(&car.object(), nullptr);
		only.trNext = nullptr;
		only.trPrev = nullptr;
		text += moved(probe, 60.0, false);
	}
	{
		Line line{false, false};
		line.last->iCategoryFlag |= 0x100;
		line.first->iCategoryFlag |= 0x100;
		Car car{"car"};
		car.runs(10.0);
		put(car.object().Axle0, car, *line.middle, 32.0, 1.0);
		text += moved(car.object().Axle0, 40.0, true);
		put(car.object().Axle0, car, *line.middle, 32.0, 1.0);
		text += moved(car.object().Axle0, -40.0, true);
	}
	{
		Railway railway;
		auto &bare{railway.add("bare")};
		give_events(bare);
		Car car{"car"};
		car.driven(true);
		TTrackFollower axle;
		text += std::format("put on a track with no path: {}\n", axle.Init(&bare, &car.object(), 1.0));
		text += moved(axle, 1.0, true);
		axle.Detach();
		text += moved(axle, 1.0, true);
	}
	test::check_golden_text("track_follower_ends", text);
}

TEST_CASE("axle: a vehicle running away past the end of the tracks is taken off the scenery, with no more tracks made for it")
{
	for (auto const direction : {1.0, -1.0})
	{
		CAPTURE(direction);
		test::reset_engine();
		Railway railway;
		auto &only{railway.straight("only", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
		Car car{"car"};
		car.runs(1e6);
		put(car.object().Axle0, car, only, 32.0, direction);
		put(car.object().Axle1, car, only, 32.0, direction);
		only.Dynamics.pop_back(); // put there twice

		// as far as a derailed train gets, and further than all the tracks made in a row
		CHECK(car.object().Axle0.Move(5000.0, true));
		CHECK(car.object().MyTrack == car.object().Axle0.GetTrack());
		CHECK_FALSE(track_run_off::last(*car.object().Axle0.GetTrack()));
		CHECK_FALSE(car.object().Axle0.Move(1e9, true));
		CHECK(car.object().MyTrack == nullptr);
		// the other axle doesn't hand the vehicle over, and goes no further than the last one either
		CHECK_FALSE(car.object().Axle1.Move(1e9, false));
		REQUIRE(car.object().Axle1.GetTrack() != nullptr);
		CHECK(track_run_off::last(*car.object().Axle1.GetTrack()));

		auto made{0};
		auto const journal{test::take_journal()};
		for (auto at{journal.find("track made at the end")}; at != std::string::npos; at = journal.find("track made at the end", at + 1))
		{
			++made;
		}
		CHECK(made == track_run_off::limit);
	}
}

TEST_CASE("axle: a vehicle taken off the tracks counts its axle out of the sections once, and in again when it's put back")
{
	Railway railway;
	auto &track{railway.straight("track", {0.0, 0.0, 0.0}, {0.0, 0.0, 100.0})};
	railway.isolate(track, "section");
	Car car{"car"};
	auto &axle{car.object().Axle0};
	auto const *section{track.Isolated.front()};
	axle.Init(&track, &car.object(), 1.0);
	CHECK(section->axles() == 1);
	axle.CountOut();
	CHECK(section->axles() == 0);
	axle.CountOut();
	CHECK(section->axles() == 0);
	// a car of a road spawn point, and a vehicle a snapshot puts back
	axle.Init(&track, &car.object(), 1.0);
	CHECK(section->axles() == 1);
	axle.CountOut();
	CHECK(axle.Place(&track, 0, 10.0, 1.0, 0, 0));
	CHECK(section->axles() == 1);
	// already on the track and counted in
	CHECK(axle.Place(&track, 0, 20.0, 1.0, 0, 0));
	CHECK(section->axles() == 1);
	// let go of with its region
	axle.CountOut();
	axle.Detach();
	axle.CountOut();
	CHECK(section->axles() == 0);
	test::take_journal();
}

TEST_CASE("axle: long runs of two coupled vehicles through a yard, its switches thrown and the wishes of the drivers changed at random")
{
	std::string text;
	for (auto seed = 1; seed <= test::runs(3, 1000); ++seed)
	{
		text += yard_run(static_cast<std::uint32_t>(seed), test::runs(24, 200));
	}
	test::check_golden_text("track_follower_yard", text);
}

namespace {

// the least and the greatest place the wheels of a bogie went over on each track
std::map<std::string, std::pair<double, double>, std::less<>> swept(TTrackFollower const &Axle, Car &Vehicle, double const Reach, double const Distance)
{
	std::vector<TTrackFollower::Passage> passages;
	TTrackFollower probe;
	probe.MakeProbe(&Vehicle.object(), &passages);
	SweepWheels(Axle, probe, Reach, Distance);
	std::map<std::string, std::pair<double, double>, std::less<>> stretches;
	for (auto const &[track, from, to] : passages)
	{
		auto const [found, added]{stretches.try_emplace(track->name(), std::min(from, to), std::max(from, to))};
		if (false == added)
			found->second = {std::min({found->second.first, from, to}), std::max({found->second.second, from, to})};
	}
	return stretches;
}

void check_stretch(std::pair<double, double> const &Stretch, double const From, double const To)
{
	CHECK(Stretch.first == doctest::Approx(From));
	CHECK(Stretch.second == doctest::Approx(To));
}

} // namespace

TEST_CASE("wheels: the stretch a bogie went over, forwards and backwards, along the track and against it")
{
	test::reset_engine();
	Line line{false, false};
	Car car{"car"};
	car.runs(10.0);
	auto &axle{car.object().Axle0};
	put(axle, car, *line.middle, 32.0, 1.0);
	check_stretch(swept(axle, car, 1.5, 4.0).at("middle"), 26.5, 33.5);
	check_stretch(swept(axle, car, 1.5, -4.0).at("middle"), 30.5, 37.5);
	// a pair of wheels alone
	check_stretch(swept(axle, car, 0.0, 4.0).at("middle"), 28.0, 32.0);
	line.middle->Dynamics.clear();
	// the other bogie, turned against the track: Init() leaves an axle as far along the track as it was
	auto &turned{car.object().Axle1};
	put(turned, car, *line.middle, 32.0, -1.0);
	check_stretch(swept(turned, car, 1.5, 4.0).at("middle"), 30.5, 37.5);
	line.middle->Dynamics.clear();
}

TEST_CASE("wheels: over a joint up to the ends of both tracks, whichever way the next one is laid")
{
	for (auto const turned : {false, true})
	{
		CAPTURE(turned);
		test::reset_engine();
		Line line{false, turned};
		Car car{"car"};
		car.runs(10.0);
		auto &axle{car.object().Axle0};
		// the pivot before the joint, the first wheels past it
		put(axle, car, *line.middle, 63.0, 1.0);
		auto stretches{swept(axle, car, 1.5, 3.0)};
		check_stretch(stretches.at("middle"), 58.5, 64.0);
		check_stretch(stretches.at("last"), turned ? 63.5 : 0.0, turned ? 64.0 : 0.5);
		// the pivot 3 m past it after a long move: nothing left before the joint
		axle.Move(4.0, false);
		stretches = swept(axle, car, 1.5, 4.0);
		check_stretch(stretches.at("middle"), 61.5, 64.0);
		check_stretch(stretches.at("last"), turned ? 59.5 : 0.0, turned ? 64.0 : 4.5);
		line.middle->Dynamics.clear();
		line.last->Dynamics.clear();
		test::take_journal();
	}
}

TEST_CASE("wheels: through a switch the way it is set, which stays as it was")
{
	for (auto const set : {0, 1})
	{
		CAPTURE(set);
		test::reset_engine();
		Turnout const way;
		Car car{"car"};
		car.runs(10.0);
		auto &axle{car.object().Axle0};
		test::set_switch(*way.points, set);
		put(axle, car, *way.approach, 63.0, 1.0);
		auto const stretches{swept(axle, car, 1.5, 0.5)};
		check_stretch(stretches.at("approach"), 61.0, 64.0);
		check_stretch(stretches.at("points"), 0.0, 0.5);
		CHECK(way.points->GetSwitchState() == set);
		CHECK(test::take_journal().empty());
		way.approach->Dynamics.clear();
	}
}
