#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_suspension.h"

#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// the number of a support ("number <km> <sequence> [manual]", BN-69/9317-75): read and written the same way for suspensions,
// anchors and gantries, bad forms reported, an entry without it unchanged

namespace {

std::vector<std::string> tokensOf(std::string_view const text) {
	std::istringstream stream{std::string{text}};
	std::vector<std::string> tokens;
	std::string token;
	while (stream >> token) {
		tokens.push_back(token);
	}
	return tokens;
}

catenary::suspension_file parsed(std::string_view const text, std::vector<std::string> &errors) {
	catenary::suspension_file file;
	catenary::parse_suspensions(tokensOf(text), "test.scm", file, errors, false);
	return file;
}

} // namespace

TEST_CASE("pole number: suspension, read and written back") {
	std::vector<std::string> errors;
	auto const file{parsed("node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 number 328 6 endsuspension "
	                       "node 500 0 s2 suspension scheme 1130 3 at 1 2 3 pole 1611 4 5 6 number 12 3 manual lean 1 endsuspension",
	                       errors)};
	REQUIRE(errors.empty());
	REQUIRE(file.entries.size() == 2);
	CHECK(file.entries[0].number.km == 328);
	CHECK(file.entries[0].number.sequence == 6);
	CHECK_FALSE(file.entries[0].number.manual);
	CHECK(file.entries[1].number.manual);
	CHECK(file.entries[1].lean == doctest::Approx(1.0));
	CHECK(catenary::write_suspension(file.entries[0]).find(" number 328 6 ") != std::string::npos);
	CHECK(catenary::write_suspension(file.entries[1]).find(" number 12 3 manual") != std::string::npos);
}

TEST_CASE("pole number: anchor and gantry") {
	std::vector<std::string> errors;
	auto const file{parsed("node 800 5 g1 gantry beam 3017 mast 1611 1 2 3 mast 1612 4 5 6 number 5 22 manual endgantry "
	                       "node 800 5 g2 gantry beam 3017 number 7 1 mast 1611 1 2 3 mast 1612 4 5 6 endgantry "
	                       "node 1000 0 an1 anchor device 0461 pole 1611 1 2 3 toward 4 5 6 number 75 12 endanchor",
	                       errors)};
	REQUIRE(errors.empty());
	REQUIRE(file.gantries.size() == 2);
	REQUIRE(file.anchors.size() == 1);
	CHECK(file.gantries[0].number.km == 5);
	CHECK(file.gantries[0].number.sequence == 22);
	CHECK(file.gantries[0].number.manual);
	CHECK(file.gantries[1].number.sequence == 1);
	CHECK(file.gantries[1].masts[1] == "1612");
	CHECK(file.anchors[0].number.km == 75);
	CHECK(catenary::write_gantry(file.gantries[0]).find(" number 5 22 manual endgantry") != std::string::npos);
	CHECK(catenary::write_anchor(file.anchors[0]).find(" number 75 12") != std::string::npos);
}

TEST_CASE("pole number: bad forms are reported, no number is kept") {
	for (auto const *text : {"node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 number 328 endsuspension",
	                         "node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 number 328 0 endsuspension",
	                         "node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 number x 6 endsuspension",
	                         "node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 number 328 6 auto endsuspension",
	                         "node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 number 10000 6 endsuspension"}) {
		std::vector<std::string> errors;
		auto const file{parsed(text, errors)};
		CHECK_FALSE(errors.empty());
		for (auto const &entry : file.entries) {
			CHECK_FALSE(entry.number.set());
		}
	}
}

TEST_CASE("pole number: an entry without it is written as before") {
	std::vector<std::string> errors;
	auto const file{parsed("node 500 0 s1 suspension scheme 1130 3 at 1 2 3 pole 1611 1 2 3 endsuspension", errors)};
	REQUIRE(file.entries.size() == 1);
	CHECK_FALSE(file.entries[0].number.set());
	CHECK(catenary::write_suspension(file.entries[0]).find("number") == std::string::npos);
}

TEST_CASE("gantry: a beam turned by 180 degrees is read and written, without the entry as before") {
	std::vector<std::string> errors;
	auto const file{parsed("node 800 5 g1 gantry beam 3017 level low side 1 reversed mast 1611 1 2 3 mast 1612 4 5 6 endgantry "
	                       "node 800 5 g2 gantry beam 3017 level low side 1 mast 1611 4 5 6 mast 1612 7 8 9 endgantry",
	                       errors)};
	REQUIRE(errors.empty());
	REQUIRE(file.gantries.size() == 2);
	CHECK(file.gantries[0].reversed);
	CHECK_FALSE(file.gantries[1].reversed);
	CHECK(catenary::write_gantry(file.gantries[0]).find(" side 1 reversed mast 1611") != std::string::npos);
	CHECK(catenary::write_gantry(file.gantries[1]).find("reversed") == std::string::npos);
}

TEST_CASE("anchor: the mount shifted on the pole is read and written, without the entry as before") {
	std::vector<std::string> errors;
	auto const file{parsed("node 1000 0 an1 anchor device 0453 pole 1611 1 2 3 toward 4 5 6 shift -1.6 endanchor "
	                       "node 1000 0 an2 anchor device 0453 pole 1611 1 2 3 toward 4 5 6 endanchor",
	                       errors)};
	REQUIRE(errors.empty());
	REQUIRE(file.anchors.size() == 2);
	CHECK(file.anchors[0].shift == doctest::Approx(-1.6));
	CHECK(file.anchors[1].shift == 0.0);
	CHECK(catenary::write_anchor(file.anchors[0]).find(" shift -1.6") != std::string::npos);
	CHECK(catenary::write_anchor(file.anchors[1]).find("shift") == std::string::npos);
}

