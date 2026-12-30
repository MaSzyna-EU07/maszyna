// the general cause of the derailment record of the black box (simulation/blackboxcause.h): one derailment has one cause in all the
// phases of it
#include "stdafx.h"
#include "doctest.h"

#include "simulation/blackboxcause.h"

namespace causes = blackbox::derailment_causes;
using derailment::outcome;
using derailment::reason;
using motion = derail_motion::cause;

TEST_CASE("black box: a derailment in a collision is told as one, whichever kind it was") {
	for (auto const why : {reason::collision, reason::overriding, reason::pushed_off, reason::flank_collision, reason::road_collision}) {
		CAPTURE(static_cast<int>(why));
		CHECK(blackbox::cause_of(why, outcome::off_rails) == causes::collision);
	}
	// as they leave the track and come to rest: hit from the side a vehicle moves as one pulled off
	CHECK(blackbox::cause_of(motion::pulled_off, reason::flank_collision) == causes::collision);
	CHECK(blackbox::cause_of(motion::road, reason::road_collision) == causes::collision);
	CHECK(blackbox::cause_of(motion::collision, reason::overriding) == causes::collision);
}

TEST_CASE("black box: the other causes of a derailment stay what they were") {
	CHECK(blackbox::cause_of(reason::flange_climb, outcome::off_rails) == causes::flange_climbed);
	CHECK(blackbox::cause_of(reason::overturned, outcome::overturned) == causes::overturned);
	CHECK(blackbox::cause_of(reason::buckle, outcome::off_rails) == causes::flange_climbed);
	CHECK(blackbox::cause_of(reason::buckle, outcome::overturned) == causes::overturned);
	CHECK(blackbox::cause_of(reason::end_of_track, outcome::off_rails) == causes::end_of_track);
	CHECK(blackbox::cause_of(reason::pulled_off, outcome::off_rails) == causes::pulled_off);
	CHECK(blackbox::cause_of(reason::trailed_switch, outcome::off_rails) == causes::flange_climbed);
	CHECK(blackbox::cause_of(reason::split_switch, outcome::off_rails) == causes::flange_climbed);
	CHECK(blackbox::cause_of(motion::off_rails, reason::flange_climb) == causes::flange_climbed);
	CHECK(blackbox::cause_of(motion::overturned, reason::overturned) == causes::overturned);
	CHECK(blackbox::cause_of(motion::end_of_track, reason::end_of_track) == causes::end_of_track);
	CHECK(blackbox::cause_of(motion::pulled_off, reason::pulled_off) == causes::pulled_off);
	CHECK(blackbox::cause_of(motion::pulled_off, reason::none) == causes::pulled_off);
}
