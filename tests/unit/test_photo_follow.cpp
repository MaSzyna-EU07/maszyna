// a track followed along the photo from one point of its axis (editor/editorPhotoFollow): on photos drawn here as the aerial ones show
// tracks, at 25 cm a pixel: a straight, a curve of R 500 m with its transitions, an S-curve, a gap under a tree, a track alongside, a
// turnout, a dead end; the points found handed to the tracer as the clicks of the line
#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPhotoAuto.hpp"
#include "editor/editorPhotoFollow.hpp"
#include "editor/editorPhotoLay.hpp"
#include "editor/editorTrace.hpp"
#include "photo_noise.h"
#include "utilities/stepped.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <vector>

namespace {

constexpr double pi{3.14159265358979323846};

// the axis of a track: points every quarter of a metre, the way it runs at each, the distance along it
struct axis_line {
	std::vector<glm::dvec2> points;
	std::vector<glm::dvec2> ways;
	std::vector<double> along;
};

// a piece of the axis: its length, the curvature at its start and at its end (1/m, positive to the left), changing evenly
struct piece {
	double length;
	double k0;
	double k1;
};

glm::dvec2 heading_of(double const Angle) { return {std::sin(Angle), std::cos(Angle)}; }

axis_line laid_out(glm::dvec2 const Start, double const Degrees, std::vector<piece> const &Pieces) {
	axis_line line;
	auto angle{Degrees * pi / 180.0};
	auto at{Start};
	double along{0.0};
	constexpr double ds{0.25};
	line.points.push_back(at);
	line.ways.push_back(heading_of(angle));
	line.along.push_back(0.0);
	for (auto const &p : Pieces)
		for (auto const s : stepped(ds, p.length + 1e-9, ds)) {
			auto const k{p.k0 + (p.k1 - p.k0) * (s - 0.5 * ds) / p.length};
			// positive curvature to the left of the way: the angle from north to the east grows to the right
			angle -= k * ds;
			at += heading_of(angle) * ds;
			along += ds;
			line.points.push_back(at);
			line.ways.push_back(heading_of(angle));
			line.along.push_back(along);
		}
	return line;
}

// where a point is off the nearest of the axes, and along it: a grid of cells of 2 m holding the points of the axes
struct nearest_index {
	std::vector<axis_line> const *lines{nullptr};
	std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> cells;
	explicit nearest_index(std::vector<axis_line> const &Lines) : lines{&Lines} {
		for (int l = 0; l < static_cast<int>(Lines.size()); ++l)
			for (int i = 0; i < static_cast<int>(Lines[l].points.size()); ++i)
				cells[key(Lines[l].points[i])].emplace_back(l, i);
	}
	static std::pair<int, int> key(glm::dvec2 const &P) { return {static_cast<int>(std::floor(P.x / 2.0)), static_cast<int>(std::floor(P.y / 2.0))}; }
	// the offset across (positive to the right of the way) and along, of the nearest axis within 3 m; false: none
	bool locate(glm::dvec2 const &P, double &Across, double &Along, double *North = nullptr) const {
		auto const k{key(P)};
		double best{9.0};
		bool found{false};
		for (int dx = -2; dx <= 2; ++dx)
			for (int dz = -2; dz <= 2; ++dz) {
				auto const it{cells.find({k.first + dx, k.second + dz})};
				if (it == cells.end())
					continue;
				for (auto const &[l, i] : it->second) {
					auto const &line{(*lines)[l]};
					auto const d{P - line.points[i]};
					auto const dd{glm::dot(d, d)};
					if (dd < best) {
						best = dd;
						glm::dvec2 const right{line.ways[i].y, -line.ways[i].x};
						Across = glm::dot(d, right);
						Along = line.along[i] + glm::dot(d, line.ways[i]);
						if (North != nullptr)
							*North = right.y >= 0.0 ? 1.0 : -1.0;
						found = true;
					}
				}
			}
		return found;
	}
};

struct world {
	std::vector<axis_line> tracks;
	// a tree over the tracks: its crown hides what's under it
	glm::dvec2 tree{0.0};
	double crown{0.0};
	// a train standing on the first track, from a distance along it to another
	double train_from{0.0};
	double train_to{0.0};
};

// the photo of the world over a rectangle, 25 cm a pixel, each pixel the average of the grey over it, the noise of the camera added
photo_snap::raster photographed(world const &World, glm::dvec2 const Low, glm::dvec2 const High, unsigned const Seed) {
	nearest_index const index{World.tracks};
	std::vector<axis_line> const first{World.tracks.front()};
	nearest_index const on_first{first};
	photo_snap::raster photo;
	photo.step = 0.25;
	photo.origin = glm::floor(Low / photo.step) * photo.step;
	photo.width = static_cast<int>(std::ceil((High.x - photo.origin.x) / photo.step)) + 1;
	photo.height = static_cast<int>(std::ceil((High.y - photo.origin.y) / photo.step)) + 1;
	photo.values.resize(static_cast<std::size_t>(photo.width) * photo.height);
	photo_noise noise{Seed, 4.0};
	auto const grey = [&](glm::dvec2 const &P) {
		auto value{100.0 + 12.0 * std::sin(P.x * 0.31 + 0.4) * std::cos(P.y * 0.23) + 6.0 * std::sin(P.x * 1.7 + P.y * 1.3)};
		double across{0.0};
		double along{0.0};
		double north{1.0};
		if (index.locate(P, across, along, &north)) {
			auto const off{std::abs(across)};
			if (off <= 2.2) {
				value = 105.0;
				if (off < 1.3)
					value = std::fmod(std::abs(along) + 100.0, 0.6) < 0.24 ? 150.0 : 122.0;
				// the light head of each rail and its shadow to the north of it (the world's z)
				for (auto const rail : {-0.75, 0.75}) {
					auto const beyond{(across - rail) * north};
					if (std::abs(beyond) < 0.036)
						value = 160.0;
					else if (beyond > 0.036 && beyond < 0.2)
						value = 45.0;
				}
			}
		}
		// its wagons 15 m long, a gap between each two
		if (World.train_to > World.train_from && on_first.locate(P, across, along) && along > World.train_from && along < World.train_to && std::abs(across) < 1.5 && std::fmod(along, 16.0) > 1.0)
			value = 75.0 + 10.0 * std::sin(P.x * 0.7);
		if (World.crown > 0.0 && glm::length(P - World.tree) < World.crown)
			value = 60.0 + 15.0 * std::sin(P.x * 3.1) * std::sin(P.y * 2.7);
		return value;
	};
	for (int row = 0; row < photo.height; ++row)
		for (int column = 0; column < photo.width; ++column) {
			double sum{0.0};
			for (int a = 0; a < 2; ++a)
				for (int b = 0; b < 2; ++b)
					sum += grey(photo.origin + glm::dvec2{column + (a + 0.5) / 2.0 - 0.5, row + (b + 0.5) / 2.0 - 0.5} * photo.step);
			photo.at(column, row) = static_cast<float>(std::clamp(std::round(sum / 4.0 + noise()), 0.0, 255.0));
		}
	return photo;
}

// the photo source of a whole raster: the patch asked for cut out of it, as the editor cuts it out of the tiles
photo_follow::photo_source source_of(photo_snap::raster const &Photo) {
	return [&Photo](glm::dvec2 const &Centre, double const Half) {
		photo_snap::raster patch;
		patch.step = Photo.step;
		auto const first{glm::max(glm::ivec2{0}, glm::ivec2{glm::floor((Centre - glm::dvec2{Half} - Photo.origin) / Photo.step)})};
		auto const last{glm::min(glm::ivec2{Photo.width - 1, Photo.height - 1}, glm::ivec2{glm::ceil((Centre + glm::dvec2{Half} - Photo.origin) / Photo.step)})};
		if (last.x <= first.x || last.y <= first.y)
			return patch;
		patch.origin = Photo.origin + glm::dvec2{first} * Photo.step;
		patch.width = last.x - first.x + 1;
		patch.height = last.y - first.y + 1;
		patch.values.resize(static_cast<std::size_t>(patch.width) * patch.height);
		for (int row = 0; row < patch.height; ++row)
			for (int column = 0; column < patch.width; ++column)
				patch.at(column, row) = Photo.values[static_cast<std::size_t>(first.y + row) * Photo.width + first.x + column];
		return patch;
	};
}

// the bounds of the axes, a margin around
std::pair<glm::dvec2, glm::dvec2> bounds_of(std::vector<axis_line> const &Lines, double const Margin) {
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};
	for (auto const &line : Lines)
		for (auto const &p : line.points) {
			low = glm::min(low, p);
			high = glm::max(high, p);
		}
	return {low - glm::dvec2{Margin}, high + glm::dvec2{Margin}};
}

// how far the points found are off the axis of the track, the worst and the mean
std::pair<double, double> departures(photo_follow::result const &Run, axis_line const &Track) {
	std::vector<axis_line> const one{Track};
	nearest_index const index{one};
	double worst{0.0};
	double sum{0.0};
	int count{0};
	for (std::size_t i = 1; i < Run.found.size(); ++i) {
		double across{9.0};
		double along{0.0};
		if (false == index.locate(Run.found[i].position, across, along))
			across = 9.0;
		worst = std::max(worst, std::abs(across));
		sum += std::abs(across);
		++count;
	}
	return {worst, count > 0 ? sum / count : 0.0};
}

photo_follow::result run_along(photo_snap::raster const &Photo, axis_line const &Track, double const From, photo_follow::stop_test const &Stop = {}) {
	auto const i{static_cast<std::size_t>(From / 0.25)};
	return photo_follow::follow(source_of(Photo), Track.points[i], Track.ways[i], {}, Stop);
}

trace::result traced_from(photo_follow::result const &Run) {
	std::vector<glm::dvec2> points{Run.found.front().position};
	std::vector<double> sigmas{0.05};
	for (auto const &click : Run.clicks) {
		points.push_back(click.position);
		sigmas.push_back(std::max(0.03, click.sigma));
	}
	trace::settings settings;
	settings.speed = 100.0;
	return trace::traced(points, sigmas, settings);
}

} // namespace

TEST_CASE("photo follow: a straight of 400 m followed to the edge of the photo, on its axis") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 23.0, {{400.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 1)};
	auto const start{std::chrono::steady_clock::now()};
	auto const run{run_along(photo, w.tracks[0], 10.0)};
	auto const took{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()};
	auto const [worst, mean] = departures(run, w.tracks[0]);
	MESSAGE("straight: " << run.length << " m, " << run.found.size() << " points, " << run.clicks.size() << " clicks, end " << static_cast<int>(run.ending) << ", off the axis worst " << worst * 100.0
	                     << " cm, mean " << mean * 100.0 << " cm, " << took << " ms");
	CHECK(run.ending == photo_follow::end::edge);
	CHECK(run.length > 380.0);
	CHECK(worst < 0.2);
	CHECK(run.clicks.size() <= 10);
	auto const line{traced_from(run)};
	CHECK(line.valid);
	CHECK(line.curves.empty());
}

TEST_CASE("photo follow: a curve of R 500 m with its transitions followed through, the tracer finds it") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 10.0, {{80.0, 0.0, 0.0}, {60.0, 0.0, 1.0 / 500.0}, {160.0, 1.0 / 500.0, 1.0 / 500.0}, {60.0, 1.0 / 500.0, 0.0}, {80.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 2)};
	auto const start{std::chrono::steady_clock::now()};
	auto const run{run_along(photo, w.tracks[0], 5.0)};
	auto const took{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()};
	auto const [worst, mean] = departures(run, w.tracks[0]);
	auto const traced_start{std::chrono::steady_clock::now()};
	auto const line{traced_from(run)};
	auto const tracing{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - traced_start).count()};
	MESSAGE("R 500: " << run.length << " m, " << run.clicks.size() << " clicks, end " << static_cast<int>(run.ending) << ", off the axis worst " << worst * 100.0 << " cm, mean " << mean * 100.0 << " cm, "
	                  << took << " ms; traced in " << tracing << " ms: " << line.curves.size() << " curves" << (line.curves.empty() ? std::string{} : ", R " + std::to_string(line.curves.front().sharpest())));
	CHECK(run.ending == photo_follow::end::edge);
	CHECK(run.length > 420.0);
	CHECK(worst < 0.2);
	REQUIRE(line.valid);
	REQUIRE(line.curves.size() == 1);
	CHECK(std::abs(line.curves.front().sharpest() - 500.0) < 25.0);
}

TEST_CASE("photo follow: an S-curve followed through, two curves") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 0.0,
	                            {{60.0, 0.0, 0.0}, {40.0, 0.0, 1.0 / 600.0}, {100.0, 1.0 / 600.0, 1.0 / 600.0}, {40.0, 1.0 / 600.0, 0.0}, {40.0, 0.0, 0.0}, {40.0, 0.0, -1.0 / 600.0},
	                             {100.0, -1.0 / 600.0, -1.0 / 600.0}, {40.0, -1.0 / 600.0, 0.0}, {60.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 3)};
	auto const run{run_along(photo, w.tracks[0], 5.0)};
	auto const [worst, mean] = departures(run, w.tracks[0]);
	auto const line{traced_from(run)};
	MESSAGE("S-curve: " << run.length << " m, " << run.clicks.size() << " clicks, end " << static_cast<int>(run.ending) << ", off the axis worst " << worst * 100.0 << " cm; " << line.curves.size() << " curves");
	CHECK(run.ending == photo_follow::end::edge);
	CHECK(run.length > 480.0);
	CHECK(worst < 0.2);
	REQUIRE(line.valid);
	CHECK(line.curves.size() == 2);
}

TEST_CASE("photo follow: a tree over 20 m of the track is bridged") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 5.0, {{300.0, 0.0, 0.0}}));
	w.tree = w.tracks[0].points[static_cast<std::size_t>(150.0 / 0.25)];
	w.crown = 10.0;
	auto const [low, high] = bounds_of(w.tracks, 12.0);
	auto const photo{photographed(w, low, high, 4)};
	auto const run{run_along(photo, w.tracks[0], 10.0)};
	auto const [worst, mean] = departures(run, w.tracks[0]);
	MESSAGE("tree: " << run.length << " m, end " << static_cast<int>(run.ending) << ", off the axis worst " << worst * 100.0 << " cm");
	CHECK(run.ending == photo_follow::end::edge);
	CHECK(run.length > 280.0);
	CHECK(worst < 0.2);
}

TEST_CASE("photo follow: a track alongside 4.75 m away is never jumped to") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 40.0, {{350.0, 0.0, 0.0}}));
	auto const side{glm::dvec2{w.tracks[0].ways[0].y, -w.tracks[0].ways[0].x}};
	w.tracks.push_back(laid_out(side * 4.75, 40.0, {{350.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 5)};
	for (int which = 0; which < 2; ++which) {
		auto const run{run_along(photo, w.tracks[which], 10.0)};
		auto const [worst, mean] = departures(run, w.tracks[which]);
		MESSAGE("alongside, track " << which << ": " << run.length << " m, end " << static_cast<int>(run.ending) << ", off its axis worst " << worst * 100.0 << " cm");
		CHECK(run.length > 300.0);
		CHECK(worst < 0.2);
	}
}

TEST_CASE("photo follow: through a turnout the run goes straight on") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 15.0, {{400.0, 0.0, 0.0}}));
	// a turnout at 150 m: the diverging track off to the right, a curve of R 300 m to 1:9, then straight
	auto const at{w.tracks[0].points[static_cast<std::size_t>(150.0 / 0.25)]};
	w.tracks.push_back(laid_out(at, 15.0, {{33.0, -1.0 / 300.0, -1.0 / 300.0}, {150.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 6)};
	auto const run{run_along(photo, w.tracks[0], 20.0)};
	auto const [worst, mean] = departures(run, w.tracks[0]);
	MESSAGE("turnout: " << run.length << " m, end " << static_cast<int>(run.ending) << ", off the main track worst " << worst * 100.0 << " cm");
	CHECK(run.ending == photo_follow::end::edge);
	CHECK(run.length > 360.0);
	CHECK(worst < 0.2);
}

TEST_CASE("photo auto: a turnout moved by its blades takes the end of its diverging track with it") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 15.0, {{400.0, 0.0, 0.0}}));
	auto const at{w.tracks[0].points[static_cast<std::size_t>(150.0 / 0.25)]};
	w.tracks.push_back(laid_out(at, 15.0, {{33.0, -1.0 / 300.0, -1.0 / 300.0}, {150.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 6)};
	photo_auto::finder finder{source_of(photo), 1.5};
	for (std::size_t k = 0; k < 2; ++k) {
		photo_auto::track track;
		track.from = static_cast<int>(k) - 1;
		// the branch is told from the frog on
		for (std::size_t i = k == 0 ? 0 : 60; i < w.tracks[k].points.size(); i += 20) {
			photo_follow::point one;
			one.position = w.tracks[k].points[i];
			one.direction = glm::normalize(w.tracks[k].points[std::min(i + 1, w.tracks[k].points.size() - 1)] - w.tracks[k].points[i > 0 ? i - 1 : 0]);
			one.along = track.axis.empty() ? 0.0 : track.axis.back().along + glm::distance(track.axis.back().position, one.position);
			track.axis.push_back(one);
		}
		finder.add(track);
	}
	auto const shapes{photo_lay::shapes()};
	auto const told{finder.turnouts(shapes, 1)};
	REQUIRE(told.size() == 1);
	// put some metres further on, it finds back
	auto astray{told.front()};
	auto const way{glm::normalize(w.tracks[0].points.back() - w.tracks[0].points.front())};
	for (auto *point : {&astray.tip, &astray.end})
		*point += way * (6.0 * astray.direction);
	astray.start += 6.0 * astray.direction;
	auto const back{finder.by_blades(astray, shapes, {0, 1})};
	MESSAGE("start " << told.front().start << ", astray " << astray.start << ", found back " << back.start << ", its end off " << glm::distance(back.end, told.front().end));
	REQUIRE(std::abs(back.start - astray.start) > 3.0);
	CHECK(glm::distance(back.end - back.tip, told.front().end - told.front().tip) < 0.1);
	CHECK(glm::dot(back.heading, told.front().heading) > 0.9999);
}

TEST_CASE("photo follow: under a train the track alongside leads it, to the rails beyond") {
	world w;
	// a gentle curve, so that straight on wouldn't meet the track again
	w.tracks.push_back(laid_out({0.0, 0.0}, 40.0, {{150.0, 0.0, 0.0}, {500.0, 1.0 / 2500.0, 1.0 / 2500.0}, {100.0, 0.0, 0.0}}));
	auto const side{glm::dvec2{w.tracks[0].ways[0].y, -w.tracks[0].ways[0].x}};
	w.tracks.push_back(laid_out(side * 4.5, 40.0, {{150.0, 0.0, 0.0}, {500.0, 1.0 / 2504.5, 1.0 / 2504.5}, {100.0, 0.0, 0.0}}));
	w.train_from = 200.0;
	w.train_to = 500.0;
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 9)};
	auto const run{run_along(photo, w.tracks[0], 60.0)};
	auto const [worst, mean] = departures(run, w.tracks[0]);
	auto const led{std::ranges::count_if(run.found, &photo_follow::point::led)};
	MESSAGE("train: " << run.length << " m, " << led << " points led, off the axis worst " << worst * 100.0 << " cm");
	CHECK(run.length > 650.0);
	CHECK(led > 40);
	CHECK(worst < 0.4);
}

TEST_CASE("photo follow: a track ending in a field is followed to its end") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 120.0, {{200.0, 0.0, 0.0}}));
	auto const end_point{w.tracks[0].points.back()};
	auto const way{w.tracks[0].ways.back()};
	auto [low, high] = bounds_of(w.tracks, 8.0);
	low = glm::min(low, end_point + way * 80.0 - glm::dvec2{8.0});
	high = glm::max(high, end_point + way * 80.0 + glm::dvec2{8.0});
	auto const photo{photographed(w, low, high, 7)};
	auto const run{run_along(photo, w.tracks[0], 10.0)};
	MESSAGE("dead end: " << run.length << " m, end " << static_cast<int>(run.ending));
	CHECK(run.ending == photo_follow::end::lost);
	CHECK(run.length > 180.0);
	CHECK(run.length < 200.5);
}

TEST_CASE("photo follow: a track closed in a ring is followed once round") {
	world w;
	auto const round{2.0 * pi * 200.0};
	w.tracks.push_back(laid_out({0.0, 0.0}, 0.0, {{round, 1.0 / 200.0, 1.0 / 200.0}}));
	auto const [low, high] = bounds_of(w.tracks, 20.0);
	auto const photo{photographed(w, low, high, 10)};
	auto const run{run_along(photo, w.tracks[0], 10.0)};
	MESSAGE("ring of " << round << " m: " << run.length << " m, end " << static_cast<int>(run.ending));
	CHECK(run.ending == photo_follow::end::closed);
	CHECK(run.length > round - 25.0);
	CHECK(run.length < round + 10.0);
}

TEST_CASE("photo follow: a track laid already stops it") {
	world w;
	w.tracks.push_back(laid_out({0.0, 0.0}, 0.0, {{300.0, 0.0, 0.0}}));
	auto const [low, high] = bounds_of(w.tracks, 8.0);
	auto const photo{photographed(w, low, high, 8)};
	auto const stop{w.tracks[0].points[static_cast<std::size_t>(200.0 / 0.25)]};
	auto const run{run_along(photo, w.tracks[0], 10.0, [&](glm::dvec2 const &P, glm::dvec2 const &) { return glm::distance(P, stop) < 3.0; })};
	CHECK(run.ending == photo_follow::end::laid);
	CHECK(std::abs(run.length - 190.0) < 6.0);
}

TEST_CASE("photo follow: the points thinned, closer on curves") {
	std::vector<photo_follow::point> found;
	for (int i = 0; i <= 100; ++i) {
		photo_follow::point p;
		p.along = i * 5.0;
		// straight for 200 m, then bending
		auto const angle{i < 40 ? 0.0 : (i - 40) * 5.0 / 500.0};
		p.direction = {std::sin(angle), std::cos(angle)};
		found.push_back(p);
	}
	auto const kept{photo_follow::thinned(found, {})};
	int straight{0};
	int curved{0};
	for (auto const &p : kept)
		(p.along <= 200.0 ? straight : curved)++;
	CHECK(straight == 4);
	CHECK(curved >= 14);
	CHECK(kept.back().along == doctest::Approx(500.0));
}

// the real photo, by hand: Mostówka (line 29), the GUGiK photo of 25 cm a pixel, a mosaic of grey bytes 4096 x 6144 (the tiles 2027..2032
// north by 2598..2601 east, the first row the south one) named by EU07_FOLLOW_MOSAIC. The main track followed from its south end, track 2
// from the middle both ways; the axes found against the ones read off the photo by eye (to about 0.1 m): t along the main track from
// N 519143.0 E 665400.95, l across it, to the east-south-east
// eu07_unit_tests -tc="photo follow: the real photo*" --no-skip
TEST_CASE("photo follow: the real photo of Mostówka, by hand" * doctest::skip()) {
	char const *path{std::getenv("EU07_FOLLOW_MOSAIC")};
	REQUIRE(path != nullptr);
	FILE *file{std::fopen(path, "rb")};
	REQUIRE(file != nullptr);
	std::vector<unsigned char> bytes(4096u * 6144u);
	auto const read{std::fread(bytes.data(), 1, bytes.size(), file)};
	std::fclose(file);
	REQUIRE(read == bytes.size());
	photo_snap::raster photo;
	photo.step = 0.25;
	photo.origin = {665088.125, 518912.125};
	photo.width = 4096;
	photo.height = 6144;
	photo.values.assign(bytes.begin(), bytes.end());
	constexpr double mn{519143.0}, me{665400.95}, cb{0.94202}, sb{0.33557};
	auto const at = [&](double const T, double const L) { return glm::dvec2{me + T * sb + L * cb, mn + T * cb - L * sb}; };
	auto const frame = [&](glm::dvec2 const &P) { auto const dn{P.y - mn}; auto const de{P.x - me}; return glm::dvec2{dn * cb + de * sb, -dn * sb + de * cb}; };
	glm::dvec2 const north{sb, cb};
	auto const between = [](std::vector<std::pair<double, double>> const &Read, double const T) {
		if (T <= Read.front().first)
			return Read.front().second;
		for (std::size_t i = 0; i + 1 < Read.size(); ++i)
			if (T <= Read[i + 1].first)
				return Read[i].second + (Read[i + 1].second - Read[i].second) * (T - Read[i].first) / (Read[i + 1].first - Read[i].first);
		return Read.back().second;
	};
	std::vector<std::pair<double, double>> const main_read{{-40.0, -0.67}, {1140.0, -0.15}};
	std::vector<std::pair<double, double>> const two_read{{220.0, -5.60}, {320.0, -5.55}, {420.0, -5.50}, {520.0, -5.52}, {620.0, -5.47}, {720.0, -5.45}, {820.0, -5.37}, {900.0, -5.45}};
	char const *const endings[]{"lost", "laid", "edge", "closed", "stopped"};
	struct case_of {
		char const *name;
		std::vector<std::pair<double, double>> const *read;
		double t;
		int way;
		double from, to; // the t the eye reading holds over
	};
	for (auto const &c : {case_of{"main from the south", &main_read, -40.0, 1, -40.0, 1140.0}, case_of{"main north from the middle", &main_read, 545.0, 1, -40.0, 1140.0},
	                      case_of{"track 2 north from the middle", &two_read, 500.0, 1, 220.0, 900.0},
	                      case_of{"track 2 south from the middle", &two_read, 500.0, -1, 220.0, 900.0}}) {
		auto const source{source_of(photo)};
		// the click on the track: snapped onto its axis there
		photo_snap::settings snap;
		snap.heading = north * static_cast<double>(c.way);
		auto const start{photo_snap::find_axis(source(at(c.t, between(*c.read, c.t)), 13.0), at(c.t, between(*c.read, c.t) + 0.4), snap)};
		REQUIRE(start.found);
		auto const began{std::chrono::steady_clock::now()};
		auto const run{photo_follow::follow(source, start.point, start.direction, {})};
		auto const took{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count()};
		double worst{0.0}, sum{0.0}, squares{0.0};
		int count{0};
		for (auto const &p : run.found) {
			auto const tl{frame(p.position)};
			if (tl.x < c.from || tl.x > c.to)
				continue;
			auto const error{tl.y - between(*c.read, tl.x)};
			worst = std::max(worst, std::abs(error));
			sum += error;
			squares += error * error;
			++count;
		}
		// the departures over the last 60 m of the run, where it ends
		std::string tail;
		for (auto const &p : run.found) {
			auto const tl{frame(p.position)};
			if (p.along >= run.length - 60.0 && tl.x >= c.from && tl.x <= c.to)
				tail += " t " + std::to_string(static_cast<int>(std::lround(tl.x))) + ": " + std::to_string(static_cast<int>(std::lround((tl.y - between(*c.read, tl.x)) * 100.0))) + " cm;";
		}
		MESSAGE(c.name << ", the end of the run against the eye:" << tail);
		auto const line{traced_from(run)};
		std::string curves;
		for (auto const &curve : line.curves)
			curves += " R " + std::to_string(static_cast<int>(std::lround(curve.sharpest())));
		auto const stopped{frame(run.stopped)};
		MESSAGE(c.name << ": " << run.length << " m, " << run.found.size() << " points found of " << run.looked << " looked at, " << run.clicks.size() << " clicks, end " << endings[static_cast<int>(run.ending)] << " at t "
		               << stopped.x << " l " << stopped.y << "; against the eye (" << count << " points) mean " << (count ? sum / count * 100.0 : 0.0) << " cm, rms " << (count ? std::sqrt(squares / count) * 100.0 : 0.0)
		               << " cm, worst " << worst * 100.0 << " cm; " << took << " ms; traced: " << (line.valid ? "valid" : "invalid") << ", " << line.curves.size() << " curves" << curves);
	}
}
