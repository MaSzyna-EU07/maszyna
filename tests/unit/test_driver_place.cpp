#include "stdafx.h"
#include "doctest.h"

#include "vehicle/driverplace.h"

#include <array>
#include <string>
#include <tuple>

// the place and the view of the driver out of the definition of a cab in the .mmd (TTrain::loadDriverPlace())

namespace {

struct reading {
	driver_place place;
	std::string next; // the token left behind the entries
};

reading read(std::string const &Entries, int const Cab = 1) {
	cParser parser{Entries, cParser::buffer_TEXT};
	reading result;
	parser.getTokens();
	parser >> result.next;
	result.place = read_driver_place(parser, result.next, Cab);
	return result;
}

std::string const angle{"driver1angle: 90 -45\n"};
std::string const position{"driver1pos: 1.5 -2 3.25\n"};
std::string const sitting{"driver1sitpos: 1 2.5 -3\n"};
std::string const model{"cab1model: cab.t3d\n"};

} // namespace

TEST_CASE("driver place: the entries are read in any order") {
	std::array<std::string, 6> const orders{angle + position + sitting, angle + sitting + position, position + angle + sitting,
	    position + sitting + angle, sitting + angle + position, sitting + position + angle};
	for (auto const &order : orders) {
		CAPTURE(order);
		auto const [place, next]{read(order + model)};
		REQUIRE(place.angle.has_value());
		CHECK(place.angle->x == doctest::Approx(glm::radians(-45.f)));
		CHECK(place.angle->y == doctest::Approx(glm::radians(90.f)));
		CHECK(place.position == glm::dvec3{1.5, -2.0, 3.25});
		CHECK(place.sitting == glm::dvec3{1.0, 2.5, -3.0});
		CHECK(next == "cab1model:");
	}
}

TEST_CASE("driver place: without the sitting one it's the position") {
	auto const [place, next]{read(position + model)};
	CHECK_FALSE(place.angle.has_value());
	CHECK(place.position == glm::dvec3{1.5, -2.0, 3.25});
	CHECK(place.sitting == place.position);
	CHECK(next == "cab1model:");
}

TEST_CASE("driver place: the sitting one alone leaves the position as it is") {
	auto const place{read(sitting + model).place};
	CHECK_FALSE(place.position.has_value());
	CHECK(place.sitting == glm::dvec3{1.0, 2.5, -3.0});
}

TEST_CASE("driver place: a cab without the entries, and those of another cab") {
	for (auto const &[entries, cab, left] : {std::tuple{model, 1, "cab1model:"}, std::tuple{position + model, 2, "driver1pos:"}}) {
		CAPTURE(entries);
		auto const [place, next]{read(entries, cab)};
		CHECK_FALSE(place.angle.has_value());
		CHECK_FALSE(place.position.has_value());
		CHECK_FALSE(place.sitting.has_value());
		CHECK(next == left);
	}
}

TEST_CASE("driver place: the entries at the end of the file") {
	auto const [place, next]{read(angle + position)};
	CHECK(place.angle.has_value());
	CHECK(place.position.has_value());
	CHECK(next.empty());
}
