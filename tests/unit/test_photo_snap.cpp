// the axis of a track seen on the photo (editor/editorPhotoSnap): the cursor of the laying snapped onto the middle between the rails
// of the track nearest to it, on photos drawn here as the aerial ones show the tracks: the rails two thin lines, the sleepers across
// them, the ballast, the noise of the camera and of the compression, the shadows of trees, at the standard 25 cm a pixel and at the
// 6 cm of the 4K photos
#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPhotoSnap.hpp"
#include "photo_noise.h"
#include "photo_read.h"
#include "utilities/stepped.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

namespace {

constexpr double pi{std::numbers::pi};

glm::dvec2 way_of(double const Degrees) { return {std::sin(Degrees * pi / 180.0), std::cos(Degrees * pi / 180.0)}; }
glm::dvec2 side_of(glm::dvec2 const &Way) { return {Way.y, -Way.x}; }

// a track as the photo shows it, its axis a straight or an arc: where a point of the world is from it, along and across
struct track_line {
	glm::dvec2 origin{0.0};
	glm::dvec2 way{0.0, 1.0};
	double radius{0.0}; // 0: straight; else the centre to the side (to the right of the way), the arc through the origin
	// the offset across and the distance along of the point
	std::pair<double, double> local(glm::dvec2 const &Point) const {
		if (radius == 0.0) {
			auto const offset{Point - origin};
			return {glm::dot(offset, side_of(way)), glm::dot(offset, way)};
		}
		auto const centre{origin + side_of(way) * radius};
		auto const from{Point - centre};
		auto const distance{glm::length(from)};
		auto const start{origin - centre};
		auto const angle{std::atan2(start.x * from.y - start.y * from.x, glm::dot(start, from))};
		return {radius - distance, std::abs(angle) * radius};
	}
	// the point of the axis nearest to one
	glm::dvec2 nearest(glm::dvec2 const &Point) const {
		if (radius == 0.0)
			return origin + way * glm::dot(Point - origin, way);
		auto const centre{origin + side_of(way) * radius};
		return centre + glm::normalize(Point - centre) * radius;
	}
};

struct look {
	double ballast{105.0};
	double bed{122.0};
	double sleeper{150.0};
	double rail{160.0}; // the head seen from above, light of the sky or of rust
	double shadow{45.0}; // the shadow of the rail beside it, on the side away from the sun, and its shaded side
};

// the grey of the world at a point: the tracks over a field
struct scene {
	std::vector<track_line> tracks;
	look style;
	// a road along beside the tracks, its middle and its way; width 0: none
	track_line road;
	double road_width{0.0};
	// the shadow of a tree, a circle darkening what's under it
	glm::dvec2 shade{0.0};
	double shade_radius{0.0};
	double grey(glm::dvec2 const &Point) const {
		// the field: slow changes of the grey, no lines
		auto value{100.0 + 12.0 * std::sin(Point.x * 0.31 + 0.4) * std::cos(Point.y * 0.23) + 6.0 * std::sin(Point.x * 1.7 + Point.y * 1.3)};
		if (road_width > 0.0 && std::abs(road.local(Point).first) < 0.5 * road_width)
			value = 175.0;
		for (auto const &track : tracks) {
			auto const [across, along] = track.local(Point);
			auto const off{std::abs(across)};
			if (off > 2.2)
				continue;
			value = style.ballast;
			if (off < 1.3)
				value = std::fmod(std::abs(along) + 100.0, 0.6) < 0.24 ? style.sleeper : style.bed;
			// the sun shines from the south, the world's z is the north: the shadow of each rail lies north of its head
			auto const north{side_of(track.way).y >= 0.0 ? 1.0 : -1.0};
			for (auto const rail : {-0.75, 0.75}) {
				auto const beyond{(across - rail) * north};
				if (std::abs(beyond) < 0.036)
					value = style.rail;
				else if (beyond > 0.036 && beyond < 0.2)
					value = style.shadow;
			}
		}
		if (shade_radius > 0.0 && glm::length(Point - shade) < shade_radius)
			value *= 0.45;
		return value;
	}
};

// the photo of the scene around a point, Pixel m a pixel, each pixel the average of the grey over it, the noise of the camera added
photo_snap::raster photographed(scene const &Scene, glm::dvec2 const &Around, double const Half, double const Pixel, double const Noise, unsigned const Seed) {
	photo_snap::raster photo;
	photo.step = Pixel;
	// the grid of the photo, aligned to whole pixels of the world as a tile is
	photo.origin = glm::floor((Around - glm::dvec2{Half}) / Pixel) * Pixel;
	photo.width = static_cast<int>(std::ceil(2.0 * Half / Pixel)) + 1;
	photo.height = photo.width;
	photo.values.resize(static_cast<std::size_t>(photo.width) * photo.height);
	photo_noise noise{Seed, Noise};
	auto const grey = [&Scene](glm::dvec2 const &Point) { return Scene.grey(Point); };
	// the grey of a jpeg: whole levels
	for (int row = 0; row < photo.height; ++row)
		for (int column = 0; column < photo.width; ++column)
			photo.at(column, row) = static_cast<float>(std::clamp(std::round(averaged(grey, photo.origin, column, row, Pixel, 4) + noise()), 0.0, 255.0));
	return photo;
}

double degrees_between(glm::dvec2 const &A, glm::dvec2 const &B) {
	return std::acos(std::clamp(std::abs(glm::dot(glm::normalize(A), glm::normalize(B))), 0.0, 1.0)) * 180.0 / pi;
}

// how far the snaps onto a track were off it, the worst ones
struct worst_snap {
	double off{0.0};
	double turn{0.0};
};

// the cursor so far beside a straight track running at the angle snaps onto its axis, whatever is told of the way
void check_snaps(photo_snap::raster const &Photo, track_line const &Track, double const Angle, double const Pixel, double const Across, worst_snap &Worst) {
	auto const cursor{Track.origin + Track.way * 1.7 + side_of(Track.way) * Across};
	for (auto const heading : {0, 1, 2}) {
		photo_snap::settings settings;
		// none, the way of the track, or 6 degrees off it as a click beside the track gives the way of the line
		if (heading == 1)
			settings.heading = Track.way;
		else if (heading == 2)
			settings.heading = way_of(Angle + 6.0);
		auto const found{photo_snap::find_axis(Photo, cursor, settings)};
		INFO(Pixel << " m/px, " << Angle << " deg, cursor " << Across << " m off, heading " << heading);
		REQUIRE(found.found);
		auto const error{glm::length(found.point - Track.nearest(found.point))};
		Worst.off = std::max(Worst.off, error);
		Worst.turn = std::max(Worst.turn, degrees_between(found.direction, Track.way));
		// at 25 cm a rail and its shadow are a fraction of a pixel: seen as one line, up to half a pixel off the head
		CHECK(error < (Pixel > 0.1 ? 0.17 : 0.03));
		CHECK(degrees_between(found.direction, Track.way) < 1.0);
		// the snap is square to the axis from the cursor
		CHECK(std::abs(glm::length(found.point - cursor) - std::abs(Across)) < (Pixel > 0.1 ? 0.17 : 0.08));
		// it's known as well as it's found
		CHECK(found.sigma >= 0.03);
		CHECK(error < 3.0 * found.sigma);
	}
}

// how many times the cursor snaps: with no way told, and with that one
int snaps_at(photo_snap::raster const &Photo, glm::dvec2 const &Cursor, glm::dvec2 const &Way) {
	photo_snap::settings along;
	along.heading = Way;
	return static_cast<int>(photo_snap::find_axis(Photo, Cursor, {}).found) + static_cast<int>(photo_snap::find_axis(Photo, Cursor, along).found);
}

// the time a cursor beside the track takes, the mean of several
double milliseconds_each(photo_snap::raster const &Photo, track_line const &Track, photo_snap::settings const &Settings) {
	auto const start{std::chrono::steady_clock::now()};
	constexpr int runs{10};
	for (int i = 0; i < runs; ++i)
		CHECK(photo_snap::find_axis(Photo, Track.origin + side_of(Track.way) * (0.1 * i), Settings).found);
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / runs;
}

// a track of the real photo as read by eye, and the t the reading is compared over
struct track_read {
	char const *name;
	photo_read::axis l;
	double from;
	double to;
};

// how far the points lie off a line fitted through them, one sigma
double about_line(photo_read::axis const &Points) {
	double st{0.0};
	double sl{0.0};
	double stt{0.0};
	double stl{0.0};
	for (auto const &[t, l] : Points) {
		st += t;
		sl += l;
		stt += t * t;
		stl += t * l;
	}
	auto const n{static_cast<double>(Points.size())};
	auto const slope{n > 1 ? (n * stl - st * sl) / (n * stt - st * st) : 0.0};
	auto const icept{n > 0 ? (sl - slope * st) / n : 0.0};
	double scatter{0.0};
	for (auto const &[t, l] : Points)
		scatter += std::pow(l - (icept + slope * t), 2.0);
	return n > 2 ? std::sqrt(scatter / (n - 2)) : 0.0;
}

// the cursor along a track of the real photo, a little to either side of it, against the axis read by eye
void compare_with_eye(photo_snap::raster const &Photo, track_read const &Track, bool const Heading) {
	photo_snap::settings settings;
	if (Heading)
		settings.heading = photo_read::way();
	int tried{0};
	int found{0};
	int wrong{0};
	double sum{0.0};
	double squares{0.0};
	double worst{0.0};
	double slowest{0.0};
	photo_read::axis snapped; // the axis found
	for (auto const t : stepped(Track.from, Track.to, 20.0))
		for (auto const off : {-0.8, -0.3, 0.4, 0.9}) {
			++tried;
			auto const truth{photo_read::between(Track.l, t)};
			auto const start{std::chrono::steady_clock::now()};
			auto const result{photo_snap::find_axis(Photo, photo_read::at(t, truth + off), settings)};
			slowest = std::max(slowest, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
			if (false == result.found)
				continue;
			auto const got{photo_read::read(result.point)};
			auto const error{got.y - truth};
			if (std::abs(error) > 1.0) {
				++wrong;
				MESSAGE("track " << Track.name << " t " << t << " cursor " << off << ": snapped " << error << " m off");
				continue;
			}
			++found;
			sum += error;
			squares += error * error;
			worst = std::max(worst, std::abs(error));
			snapped.emplace_back(got.x, got.y);
		}
	// about a line: how straight the axes found lie, apart from the reading by eye
	MESSAGE("track " << Track.name << (Heading ? ", heading given" : ", all round") << ": " << found << " of " << tried << " snapped, " << wrong << " onto another; against the eye mean "
	                 << (found ? sum / found * 100.0 : 0.0) << " cm, rms " << (found ? std::sqrt(squares / found) * 100.0 : 0.0) << " cm, worst " << worst * 100.0 << " cm; about a line "
	                 << about_line(snapped) * 100.0 << " cm; slowest " << slowest << " ms");
	CHECK(wrong == 0);
}

} // namespace

TEST_CASE("photo snap: a straight track at any angle, at 25 and 6 cm a pixel, the cursor beside it, snaps onto its axis") {
	for (auto const pixel : {0.25, 0.0625})
		for (auto const angle : {0.0, 17.0, 45.0, 73.0, 120.0, 161.0}) {
			scene world;
			track_line track;
			track.origin = {3.1, -2.4};
			track.way = way_of(angle);
			world.tracks.push_back(track);
			auto const photo{photographed(world, track.origin, 12.0, pixel, 4.0, static_cast<unsigned>(angle * 10.0 + pixel * 1000.0))};
			worst_snap worst;
			for (auto const across : {0.0, 0.55, -1.1, 1.8})
				check_snaps(photo, track, angle, pixel, across, worst);
			MESSAGE(pixel << " m/px, " << angle << " deg: the axis within " << worst.off * 100.0 << " cm, the way within " << worst.turn << " deg");
		}
}

TEST_CASE("photo snap: rails lighter than the sleepers, as where they shine, are found on the 4K photo") {
	scene world;
	world.style.rail = 205.0;
	world.style.shadow = 95.0;
	track_line track;
	track.way = way_of(32.0);
	world.tracks.push_back(track);
	auto const cursor{track.origin + side_of(track.way) * 0.9};
	{
		auto const photo{photographed(world, track.origin, 12.0, 0.0625, 4.0, 7)};
		auto const found{photo_snap::find_axis(photo, cursor, {})};
		REQUIRE(found.found);
		CHECK(glm::length(found.point - track.nearest(found.point)) < 0.03);
	}
}

TEST_CASE("photo snap: of two tracks 4.75 m apart the one the cursor is nearer to, never the other; between them none") {
	for (auto const pixel : {0.25, 0.0625}) {
		scene world;
		track_line a;
		a.way = way_of(64.0);
		track_line b{a};
		b.origin = a.origin + side_of(a.way) * 4.75;
		world.tracks = {a, b};
		auto const photo{photographed(world, a.origin, 14.0, pixel, 4.0, 11)};
		auto const side{side_of(a.way)};
		for (auto const across : {-1.4, -0.6, 0.0, 0.8, 1.6}) {
			INFO(pixel << " m/px, the cursor " << across << " m off the first");
			auto const found{photo_snap::find_axis(photo, a.origin + side * across, {})};
			REQUIRE(found.found);
			CHECK(glm::length(found.point - a.nearest(found.point)) < (pixel > 0.1 ? 0.12 : 0.05));
		}
		for (auto const across : {3.2, 4.75, 5.9}) {
			INFO(pixel << " m/px, the cursor " << across << " m off the first");
			auto const found{photo_snap::find_axis(photo, a.origin + side * across, {})};
			REQUIRE(found.found);
			CHECK(glm::length(found.point - b.nearest(found.point)) < (pixel > 0.1 ? 0.12 : 0.05));
		}
		// half way: either may be the one
		auto const between{photo_snap::find_axis(photo, a.origin + side * 2.375, {})};
		CHECK_FALSE(between.found);
		CHECK(between.why == photo_snap::result::miss::ambiguous);
	}
}

TEST_CASE("photo snap: a field, a road along it and the shadow of a tree have no track: nothing snaps") {
	for (auto const pixel : {0.25, 0.0625}) {
		scene world;
		world.road.way = way_of(20.0);
		world.road_width = 5.5;
		world.shade = {6.0, 3.0};
		world.shade_radius = 3.0;
		auto const photo{photographed(world, {0.0, 0.0}, 16.0, pixel, 4.0, 3)};
		int snapped{0};
		int tried{0};
		for (auto const x : stepped(-6.0, 6.0, 1.5))
			for (auto const z : stepped(-6.0, 6.0, 1.5)) {
				++tried;
				snapped += snaps_at(photo, {x, z}, way_of(20.0));
			}
		INFO(pixel << " m/px");
		CHECK(snapped == 0);
		MESSAGE(pixel << " m/px: " << snapped << " snapped of " << 2 * tried << " cursors over the field and the road");
	}
}

TEST_CASE("photo snap: a curve of R 300 m, the heading the way of the line, snaps onto its axis") {
	for (auto const pixel : {0.25, 0.0625}) {
		scene world;
		track_line track;
		track.way = way_of(10.0);
		track.radius = 300.0;
		world.tracks.push_back(track);
		auto const photo{photographed(world, track.origin, 12.0, pixel, 4.0, 5)};
		for (auto const across : {-0.8, 0.0, 1.2}) {
			auto const cursor{track.origin + side_of(track.way) * across};
			photo_snap::settings settings;
			settings.heading = track.way;
			auto const found{photo_snap::find_axis(photo, cursor, settings)};
			INFO(pixel << " m/px, the cursor " << across << " m off");
			REQUIRE(found.found);
			CHECK(glm::length(found.point - track.nearest(found.point)) < (pixel > 0.1 ? 0.12 : 0.05));
		}
	}
}

TEST_CASE("photo snap: a track half in the shadow of a tree is still found") {
	scene world;
	track_line track;
	track.way = way_of(140.0);
	world.tracks.push_back(track);
	world.shade = track.origin + track.way * 2.0 + side_of(track.way) * 1.5;
	world.shade_radius = 3.5;
	for (auto const pixel : {0.25, 0.0625}) {
		auto const photo{photographed(world, track.origin, 12.0, pixel, 4.0, 9)};
		auto const found{photo_snap::find_axis(photo, track.origin - side_of(track.way) * 0.7, {})};
		INFO(pixel << " m/px");
		REQUIRE(found.found);
		CHECK(glm::length(found.point - track.nearest(found.point)) < (pixel > 0.1 ? 0.13 : 0.06));
	}
}

TEST_CASE("photo snap: no photo under the cursor, no snap") {
	photo_snap::raster photo;
	photo.step = 0.25;
	photo.width = 8;
	photo.height = 8;
	photo.values.assign(64, std::numeric_limits<float>::quiet_NaN());
	auto const found{photo_snap::find_axis(photo, {0.5, 0.5}, {})};
	CHECK_FALSE(found.found);
	CHECK(found.why == photo_snap::result::miss::no_photo);
}

TEST_CASE("photo snap: a cursor moved is answered in a few milliseconds") {
	scene world;
	track_line track;
	track.way = way_of(27.0);
	world.tracks.push_back(track);
	for (auto const pixel : {0.25, 0.0625}) {
		auto const photo{photographed(world, track.origin, 12.0, pixel, 4.0, 13)};
		for (auto const heading : {false, true}) {
			photo_snap::settings settings;
			if (heading)
				settings.heading = track.way;
			// the fastest of a few rounds: the others tell how busy the machine is, with the tests running side by side on it
			auto each{std::numeric_limits<double>::max()};
			for (int round = 0; round < 5; ++round)
				each = std::min(each, milliseconds_each(photo, track, settings));
			MESSAGE(pixel << " m/px, " << (heading ? "along the line" : "all round") << ": " << each << " ms a cursor");
			// leniently: 8 to 25 ms alone, but some 60 with the tests of a build side by side on a few threads, and the build may be a debug one
			CHECK(each < 200.0);
		}
	}
}

// the real photo, by hand: Mostówka (line 29), the GUGiK photo of 25 cm a pixel around the station, a mosaic of grey bytes 3072 x 3072
// (the tiles 2029..2031 north by 2599..2601 east, the first row the south one) named by EU07_SNAP_MOSAIC. The axes of its three tracks
// as read off the photo by eye (to about 0.1 m): t along the main track from N 519143.0 E 665400.95, l across it, to the east-south-east
// eu07_unit_tests -tc="photo snap: the real photo*" --no-skip
TEST_CASE("photo snap: the real photo of Mostówka, by hand" * doctest::skip()) {
	char const *path{std::getenv("EU07_SNAP_MOSAIC")};
	REQUIRE(path != nullptr);
	FILE *file{std::fopen(path, "rb")};
	REQUIRE(file != nullptr);
	constexpr int side{3072};
	std::vector<unsigned char> bytes(static_cast<std::size_t>(side) * side);
	auto const read{std::fread(bytes.data(), 1, bytes.size(), file)};
	std::fclose(file);
	REQUIRE(read == bytes.size());
	photo_snap::raster photo;
	photo.step = 0.25;
	photo.origin = {665344.125, 519424.125}; // easting, northing: the plan of the photo itself
	photo.width = side;
	photo.height = side;
	photo.values.assign(bytes.begin(), bytes.end());
	std::vector<track_read> const tracks{{"main", {{-40.0, -0.67}, {1140.0, -0.15}}, 320.0, 1100.0},
	                                     {"2", {{220.0, -5.60}, {320.0, -5.55}, {420.0, -5.50}, {520.0, -5.52}, {620.0, -5.47}, {720.0, -5.45}, {820.0, -5.37}, {900.0, -5.45}}, 320.0, 890.0},
	                                     {"4", {{220.0, -10.55}, {420.0, -10.45}, {620.0, -10.32}, {820.0, -10.25}}, 320.0, 820.0}};
	for (auto const &track : tracks)
		for (auto const heading : {false, true})
			compare_with_eye(photo, track, heading);
}
