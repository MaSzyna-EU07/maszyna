#include "stdafx.h"
#include "doctest.h"
#include "scenario.h"
#include "vehicle.h"

#include "physics/vehicle.h"
#include "utilities/parser.h"
#include "world/TrackPointDefinition.h"

#include <string>
#include <vector>

// the train protection (ATP): the points along the track as the scenery gives them (trackpoint), what they tell a train, and
// the SHP of a vehicle set off by one

using test::definition;
using test::scenario;
using test::vehicle;
using namespace test::channels;

namespace {

// a point read from its scenery entry, which starts with the keyword of the node
TrackPointDefinition read_point(std::string const &Entry, std::vector<std::string> &Problems) {
	cParser parser(Entry, cParser::buffer_TEXT);
	REQUIRE(parser.getToken<std::string>() == "trackpoint");
	return ReadTrackPoint(parser, Problems);
}

} // namespace

TEST_CASE("atp: the systems named in the scenery files, in any case") {
	CHECK(physics::AtpSystemName(physics::AtpSystem::shp) == "shp");
	CHECK(physics::AtpSystemNamed("SHP") == physics::AtpSystem::shp);
	CHECK(physics::AtpSystemNamed("ETCS") == physics::AtpSystem::etcs);
	CHECK_FALSE(physics::AtpSystemNamed("lzb").has_value());
}

TEST_CASE("atp: a track point with the defaults, an SHP point both ways on the nearest track") {
	std::vector<std::string> problems;
	auto const point{read_point("trackpoint 10.5 2 -300.25 endtrackpoint", problems)};
	CHECK(problems.empty());
	CHECK(point.position == glm::dvec3{10.5, 2.0, -300.25});
	CHECK(point.track.empty());
	CHECK(point.facing == TrackPointFacing::both);
	CHECK(point.system == physics::AtpSystem::shp);
	CHECK(point.memcell.empty());
	CHECK(point.signal.empty());
	CHECK(point.data.empty());
	CHECK_FALSE(point.model.has_value());
}

TEST_CASE("atp: a track point with all its properties, written and read back the same") {
	std::vector<std::string> problems;
	auto const entry{
	    "trackpoint 1 2 3 track t_12 facing against system shp kind main memcell sem_a signal A_12 data nid_c 51 data Speed 40 data text \"Roboty na torze\" "
	    "event p_any eventalong p_along eventagainst p_against eventif read model pkp/rezonator.t3d none offset 0.1 0 0 rotation 0 180 0 scale 1 1.5 1 endmodel endtrackpoint"};
	auto const point{read_point(entry, problems)};
	CHECK(problems.empty());
	CHECK(point.track == "t_12");
	CHECK(point.facing == TrackPointFacing::against);
	CHECK(point.kind == "main");
	CHECK(point.memcell == "sem_a");
	CHECK(point.signal == "a_12");
	REQUIRE(point.data.size() == 3);
	// keys are read as the names of the scenery are, the values as they're written
	CHECK(point.data[1].first == "speed");
	CHECK(point.data[1].second == "40");
	CHECK(point.data[2].second == "Roboty na torze"); // a value with spaces, in quotes
	CHECK(point.event == "p_any");
	CHECK(point.eventAlong == "p_along");
	CHECK(point.eventAgainst == "p_against");
	CHECK(point.eventIfRead);
	REQUIRE(point.model.has_value());
	CHECK(point.model->file == "pkp/rezonator.t3d");
	CHECK(point.model->offset == glm::dvec3{0.1, 0.0, 0.0});
	CHECK(point.model->rotation == glm::dvec3{0.0, 180.0, 0.0});
	CHECK(point.model->scale == glm::dvec3{1.0, 1.5, 1.0});

	auto const again{read_point(TrackPointText(point), problems)};
	CHECK(problems.empty());
	CHECK(again == point);
	// written in the frame of a layer placed elsewhere
	auto const moved{read_point(TrackPointText(point, glm::dvec3{1.0, 1.0, 1.0}), problems)};
	CHECK(moved.position == glm::dvec3{0.0, 1.0, 2.0});
}

TEST_CASE("atp: a value with a semicolon or the start of a comment is read back whole, as is what stands after it") {
	TrackPointDefinition point;
	point.position = {1.0, 2.0, 3.0};
	point.data = {{"text", "Tor;zamkniety"}, {"more", "a; b"}, {"page", "https://a.b"}, {"mask", "tor/*"}, {"speed", "40"}};
	point.event = "p_any";
	std::vector<std::string> problems;
	auto const again{read_point(TrackPointText(point), problems)};
	CHECK(problems.empty());
	CHECK(again == point);
}

TEST_CASE("atp: a key or a value cleared in the editor, or a model without a file, isn't written: the entries after it read as they were") {
	TrackPointDefinition point;
	point.position = {1.0, 2.0, 3.0};
	point.memcell = "sem_a";
	point.data = {{"nid_c", "51"}, {"", "lost"}, {"text", ""}, {"speed", "40"}};
	point.event = "p_any";
	point.model = TrackPointModel{};
	point.model->file.clear();
	std::vector<std::string> problems;
	auto const again{read_point(TrackPointText(point), problems)};
	CHECK(problems.empty());
	REQUIRE(again.data.size() == 2);
	CHECK(again.data[0] == std::pair<std::string, std::string>{"nid_c", "51"});
	CHECK(again.data[1] == std::pair<std::string, std::string>{"speed", "40"});
	CHECK(again.event == "p_any");
	CHECK(again.memcell == "sem_a");
	CHECK_FALSE(again.model.has_value());
}

TEST_CASE("atp: what can't be read of a track point is told, the rest is read") {
	std::vector<std::string> problems;
	auto const point{read_point("trackpoint 0 0 0 facing sideways system lzb colour memcell none track none signal none endtrackpoint", problems)};
	CHECK(problems.size() == 3);
	CHECK(point.signal.empty());
	CHECK(point.facing == TrackPointFacing::both);
	CHECK(point.system == physics::AtpSystem::shp);
	CHECK(point.memcell.empty());
	CHECK(point.track.empty());
	problems.clear();
	// a model left open ends the entry with it
	auto const open{read_point("trackpoint 0 0 0 model a.t3d none scale 2 2 2 endtrackpoint", problems)};
	CHECK(problems.size() == 1);
	REQUIRE(open.model.has_value());
	CHECK(open.model->scale == glm::dvec3{2.0});
}

TEST_CASE("atp: the trains a track point is read by") {
	CHECK(TrackPointReadBy(TrackPointFacing::both, true));
	CHECK(TrackPointReadBy(TrackPointFacing::both, false));
	CHECK(TrackPointReadBy(TrackPointFacing::along, true));
	CHECK_FALSE(TrackPointReadBy(TrackPointFacing::along, false));
	CHECK_FALSE(TrackPointReadBy(TrackPointFacing::against, true));
	CHECK(TrackPointReadBy(TrackPointFacing::against, false));
}

TEST_CASE("atp: what a track point tells the train") {
	TrackPointDefinition point;
	point.kind = "distant";
	point.signal = "k1";
	point.data = {{"speed", "40"}, {"distance", "1000"}};
	auto const telegram{TrackPointTelegram(point, "p1", false)};
	CHECK(telegram.system == physics::AtpSystem::shp);
	CHECK(telegram.point == "p1");
	CHECK(telegram.kind == "distant");
	CHECK(telegram.signal == "k1");
	CHECK(telegram.data.at("distance") == "1000");
	CHECK_FALSE(telegram.along);
	CHECK_FALSE(telegram.switched);
}

TEST_CASE("atp: an SHP point sets off the cab signal of a vehicle with one, the others pass it") {
	scenario scenario{"atp/shp point", motion() + brakes()};
	scenario.add("4e_v1/4e", 1);
	REQUIRE(scenario.start_up());
	auto &eu07{scenario.cab()};
	REQUIRE(eu07.atp.Equipped());
	CHECK(eu07.atp.config.antennaLocation == doctest::Approx(eu07.SecuritySystem.MagnetLocation));
	eu07.SecuritySystemReset();
	scenario.train().run(1.0, scenario.line());
	REQUIRE_FALSE(eu07.SecuritySystem.is_cabsignal_blinking());

	physics::AtpTelegram shp;
	shp.system = physics::AtpSystem::shp;
	CHECK(eu07.AtpRead(shp));
	scenario.train().run(1.0, scenario.line());
	CHECK(eu07.SecuritySystem.is_cabsignal_blinking());
	// acknowledged as any cab signal
	eu07.SecuritySystem.cabsignal_reset();
	scenario.train().run(1.0, scenario.line());
	CHECK_FALSE(eu07.SecuritySystem.is_cabsignal_blinking());
	// nothing of the train protection brakes by itself
	CHECK_FALSE(eu07.atp.Demand().emergencyBrake);

	vehicle alerter{definition::fiz("4e_v1/4e").set("Security", "AwareSystem", "Active")};
	CHECK_FALSE(alerter->atp.Equipped());
	CHECK_FALSE(alerter->AtpRead(shp));
}

TEST_CASE("atp: the events a track point runs for a train running over it") {
	TrackPointDefinition point;
	CHECK(TrackPointEvents(point, true, true).empty());
	point.event = "any";
	point.eventAgainst = "back";
	CHECK(TrackPointEvents(point, true, false) == std::vector<std::string>{"any"});
	CHECK(TrackPointEvents(point, false, false) == std::vector<std::string>{"any", "back"});
	// only for a train which read the point
	point.eventIfRead = true;
	CHECK(TrackPointEvents(point, false, false).empty());
	CHECK(TrackPointEvents(point, false, true).size() == 2);
}

TEST_CASE("atp: a point switched off by the text of its cell isn't read") {
	CHECK(physics::Atp::SwitchedOff("off"));
	CHECK(physics::Atp::SwitchedOff("OFF"));
	CHECK_FALSE(physics::Atp::SwitchedOff("of"));
	CHECK_FALSE(physics::Atp::SwitchedOff("works"));
	vehicle eu07{definition::fiz("4e_v1/4e")};
	REQUIRE(eu07->atp.Equipped());
	physics::AtpTelegram shp;
	shp.system = physics::AtpSystem::shp;
	shp.switched = true;
	shp.cellText = "Off";
	CHECK_FALSE(eu07->AtpRead(shp));
	shp.cellText = "none";
	CHECK(eu07->AtpRead(shp));
}

TEST_CASE("atp: a point hidden by the text of its cell is switched off too") {
	CHECK(physics::Atp::Hidden("hide"));
	CHECK(physics::Atp::Hidden("HIDE"));
	CHECK_FALSE(physics::Atp::Hidden("off"));
	CHECK_FALSE(physics::Atp::Hidden("hidden"));
	CHECK(physics::Atp::SwitchedOff("Hide"));
	vehicle eu07{definition::fiz("4e_v1/4e")};
	physics::AtpTelegram shp;
	shp.system = physics::AtpSystem::shp;
	shp.switched = true;
	shp.cellText = "hide";
	CHECK_FALSE(eu07->AtpRead(shp));
}
