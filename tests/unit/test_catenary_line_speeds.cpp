#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_layout.h"
#include "scratch.h"

// the typical speed of a network type on the lines of PKP PLK (data/traction_lines.txt): the one it hangs with on the most km of
// track, and the highest one; the spans without a speed don't count

TEST_CASE("catenary line tables: the speeds of a network type") {
	test::scratch_folder const folder{"catenary_line_speeds"};
	auto const path{folder.write("traction_lines.txt", "line 1 A - B\n"
	                                                    "span N 0 10 YC120-2C 160\n"
	                                                    "span P 0 10 YC120-2C 160\n"
	                                                    "span N 10 13 YC120-2C 200\n"
	                                                    "span N 13 20 C95-C 80\n"
	                                                    "line 2 C - D\n"
	                                                    "span N 0 5 YC120-2C 120\n"
	                                                    "span N 5 6 C95-C 0\n")};
	catenary::line_tables tables;
	std::vector<std::string> errors;
	REQUIRE(tables.load(path, errors));
	CHECK(errors.empty());
	auto const main{tables.speeds("YC120-2C")};
	CHECK(main.typical == 160);
	CHECK(main.highest == 200);
	CHECK(main.km == doctest::Approx(28.0));
	auto const old{tables.speeds("C95-C")};
	CHECK(old.typical == 80);
	CHECK(old.highest == 80);
	CHECK(old.km == doctest::Approx(7.0));
	CHECK(tables.speeds("2C120-2C").typical == 0);
}
