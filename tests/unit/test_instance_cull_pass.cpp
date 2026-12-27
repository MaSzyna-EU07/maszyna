// characterisation of the cpu side of the culling of the model instances (gfx::instance_cull): the groups and the jobs made of the
// buckets queued in a pass, the places of their records in the buffer of the gpu, the planes of the view moved to the camera and the
// counts of the instances the cpu drew. the backend is a stand-in which keeps what it's given

#include "stdafx.h"
#include "doctest.h"

#include "light_stubs.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/common/instancecull.h"
#include "rendering/frustum.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

// a tree which sways, which only the loader of the models marks
template <auto Member_> struct culled_model_sways {
	friend bool &culled_sways_of(TModel3d &Model) { return Model.*Member_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
bool &culled_sways_of(TModel3d &Model);
template struct culled_model_sways<&TModel3d::m_sways>;

namespace {

using bucket = scene::basic_cell::instance_bucket;
using bucket_key = scene::basic_cell::instance_bucket_key;
using scene::bounding_area;
using Counts = std::vector<std::uint32_t>;

std::int64_t constexpr record_size{sizeof(scene::basic_cell::instance_record)};

class kept_cull : public gfx::instance_cull {
  public:
	explicit kept_cull(std::int64_t const Records) : m_size{std::make_shared<std::int64_t>(Records * record_size)} {}
	// one of another pass, with the same buffer
	static std::unique_ptr<kept_cull> sharing(kept_cull const &Shared) {
		auto made{std::make_unique<kept_cull>(0)};
		made->share_records(Shared);
		made->m_size = Shared.m_size;
		return made;
	}

	using instance_cull::dispatch_begin;
	using instance_cull::dispatch_end;
	using instance_cull::frustum_planes;
	using instance_cull::frustum_sides;
	using instance_cull::refresh_places;
	using instance_cull::candidates;
	using instance_cull::entries;
	using instance_cull::groups;
	using instance_cull::jobs;
	using instance_cull::outputs;

	std::int64_t capacity() const { return *m_size / record_size; }
	// what was sent since the last call: the first record and their number
	std::vector<std::pair<std::uint32_t, std::uint32_t>> sent() { return std::exchange(m_sent, {}); }
	// the gpu counted these in the frame, by entry
	void counted(unsigned int const Frame, Counts const &Entries) {
		std::uint32_t total{0};
		for (auto const count : Entries)
			total += count;
		m_arrived = {Frame, total, static_cast<std::uint32_t>(Entries.size()), 0, 0, 0, 0, 0};
		m_arrived.insert(m_arrived.end(), Entries.begin(), Entries.end());
	}
	// how many times the records were begun anew and the counts asked for
	int restarts() const { return m_restarts; }
	int pushed() const { return m_pushed; }

  protected:
	std::int64_t record_buffer_size() const override { return *m_size; }
	void resize_record_buffer(std::int64_t const Size) override { *m_size = Size; }
	void send_records(std::uint32_t const First, scene::basic_cell::instance_record const *, std::uint32_t const Count) override { m_sent.emplace_back(First, Count); }
	void restart_records() override { ++m_restarts; }
	void push_counts() override { ++m_pushed; }
	bool pop_counts(std::uint32_t *Into) override {
		if (m_arrived.empty())
			return false;
		std::ranges::copy(std::exchange(m_arrived, {}), Into);
		return true;
	}

  private:
	std::shared_ptr<std::int64_t> m_size;
	std::vector<std::pair<std::uint32_t, std::uint32_t>> m_sent;
	Counts m_arrived;
	int m_restarts{0};
	int m_pushed{0};
};

void records(bucket const &Bucket, std::size_t const Count) {
	Bucket.cache->records.resize(Count);
	Bucket.cache->gpustale = true;
}

// models of the test with the squared distances their levels of detail change at
std::unique_ptr<TModel3d> model(std::vector<float> Bounds = {}) {
	auto made{std::make_unique<TModel3d>()};
	// the stand-in for TModel3d::lod_bounds() gives the member itself (engine_stubs.cpp)
	const_cast<std::vector<float> &>(made->lod_bounds()) = std::move(Bounds); // NOSONAR(cpp:S859) as above
	return made;
}

gfx::instance_cull::pass_setup pass(unsigned int const Frame, bool const Drawing = true) {
	gfx::instance_cull::pass_setup setup;
	setup.frame = Frame;
	setup.drawing = Drawing;
	return setup;
}

bounding_area at(glm::dvec3 const &Center, float const Radius) {
	return {Center, Radius};
}

} // namespace

TEST_CASE("gpu culling: the buckets of a model with one set of skins are one group, each a job of its own") {
	auto const house{model({100.f, 400.f})};
	auto const post{model()};
	bucket first;
	bucket second;
	bucket third;
	records(first, 3);
	records(second, 5);
	records(third, 2);
	first.cache->recordorigin = {1000.0, 0.0, 0.0};
	kept_cull cull{100};
	auto setup{pass(1)};
	setup.camera = {990.0, 0.0, 0.0};
	setup.distancecamera = {900.0, 0.0, 0.0};
	setup.distancescale = 2.f;
	setup.distanceoffset = 10.f;
	cull.begin_pass(setup);
	CHECK(cull.in_pass());
	CHECK(cull.drawing());
	cull.add_bucket({house.get()}, first, at({1000.0, 0.0, 0.0}, 20.f)); // 80 m to 120 m
	cull.add_bucket({post.get()}, second, at({900.0, 0.0, 0.0}, 5.f)); // the camera within it
	cull.add_bucket({house.get()}, third, at({950.0, 0.0, 0.0}, 10.f)); // 40 m to 60 m
	cull.add_bucket({nullptr}, third, at({0.0, 0.0, 0.0}, 10.f)); // no model
	bucket const empty{};
	cull.add_bucket({post.get()}, empty, at({0.0, 0.0, 0.0}, 10.f)); // no instances

	CHECK(cull.candidates() == 10);
	CHECK(cull.outputs() == 10);
	CHECK(cull.entries() == 4); // the three bands of the house and the one of the post
	REQUIRE(cull.groups().size() == 2);
	CHECK(cull.groups()[0].lodfirst == 0);
	CHECK(cull.groups()[0].lodcount == 2);
	CHECK(cull.groups()[0].entryfirst == 0);
	CHECK(cull.groups()[1].lodfirst == 2);
	CHECK(cull.groups()[1].lodcount == 0);
	CHECK(cull.groups()[1].entryfirst == 3);
	CHECK(cull.lod_bounds() == std::vector<float>{100.f, 400.f});

	REQUIRE(cull.jobs().size() == 3);
	auto const &job{cull.jobs()[0]};
	CHECK(glm::vec3{job.origin} == glm::vec3{10.f, 0.f, 0.f});
	CHECK(glm::vec3{job.distanceorigin} == glm::vec3{100.f, 0.f, 0.f});
	CHECK(job.count == 3);
	CHECK(job.flags == 0);
	CHECK(cull.jobs()[1].group == 1);
	CHECK(cull.jobs()[1].candidatestart == 3);
	CHECK(cull.jobs()[2].group == 0);
	CHECK(cull.jobs()[2].candidatestart == 8);

	// the distances the draws are made for, squared, scaled and moved, with a thousandth to spare
	REQUIRE(cull.draw_groups().size() == 2);
	auto const &group{cull.draw_groups()[0]};
	CHECK(group.key->pModel == house.get());
	CHECK_FALSE(group.sleepers);
	CHECK(group.distancemin == doctest::Approx(0.999 * (40.0 * 40.0 * 2.0 + 10.0)));
	CHECK(group.distancemax == doctest::Approx(1.001 * (120.0 * 120.0 * 2.0 + 10.0)));
	CHECK(cull.draw_groups()[1].distancemin == doctest::Approx(0.999 * 10.0));
	CHECK(cull.draw_groups()[1].distancemax == doctest::Approx(1.001 * (25.0 * 2.0 + 10.0)));

	// the next pass starts with nothing
	cull.end_pass();
	CHECK_FALSE(cull.in_pass());
	cull.add_bucket({post.get()}, second, at({900.0, 0.0, 0.0}, 5.f));
	CHECK(cull.jobs().size() == 3); // out of a pass nothing is added
	cull.begin_pass(pass(2, false));
	CHECK(cull.jobs().empty());
	CHECK(cull.entries() == 0);
	CHECK_FALSE(cull.drawing());
	cull.add_bucket({post.get()}, second, at({900.0, 0.0, 0.0}, 5.f));
	CHECK(cull.draw_groups().empty()); // only when the gpu draws
	CHECK(cull.groups().size() == 1);
}

TEST_CASE("gpu culling: the sleepers have groups of their own and go by the plain distance from the camera of the pass") {
	auto const sleeper{model({100.f})};
	bucket track;
	records(track, 4);
	kept_cull cull{100};
	auto setup{pass(1)};
	setup.distancecamera = {500.0, 0.0, 0.0};
	setup.distancescale = 3.f;
	setup.distanceoffset = 7.f;
	setup.lodfade = true;
	culled_sways_of(*sleeper) = true;
	cull.begin_pass(setup);
	cull.add_sleepers({sleeper.get()}, track, at({50.0, 0.0, 0.0}, 10.f));
	cull.add_bucket({sleeper.get()}, track, at({50.0, 0.0, 0.0}, 10.f));
	REQUIRE(cull.groups().size() == 2);
	CHECK(cull.jobs()[0].flags == 1);
	CHECK(cull.jobs()[1].flags == 0);
	CHECK(cull.draw_groups()[0].sleepers);
	CHECK(cull.draw_groups()[0].distancemin == doctest::Approx(0.999 * 1600.0));
	CHECK(cull.draw_groups()[0].distancemax == doctest::Approx(1.001 * 3600.0));
	// only the instances of a tree fade between the levels: their bands twice, and room for each of them twice
	CHECK(cull.groups()[0].lodfade == 0);
	CHECK(cull.groups()[1].lodfade == 1);
	CHECK(cull.groups()[1].entryfirst == 2);
	CHECK(cull.draw_groups()[1].lodfade);
	CHECK(cull.entries() == 2 + 4);
	CHECK(cull.candidates() == 8);
	CHECK(cull.outputs() == 4 + 8);
}

TEST_CASE("gpu culling: the records are sent once, and again in their place once they changed") {
	auto const post{model()};
	bucket first;
	bucket second;
	records(first, 8);
	records(second, 4);
	kept_cull cull{100};
	auto const queue = [&](unsigned int const Frame) {
		cull.begin_pass(pass(Frame));
		cull.add_bucket({post.get()}, first, at({}, 1.f));
		cull.add_bucket({post.get()}, second, at({}, 1.f));
		cull.end_pass();
		return cull.sent();
	};
	using Sent = std::vector<std::pair<std::uint32_t, std::uint32_t>>;
	// a quarter more room than records
	CHECK(queue(1) == Sent{{0, 8}, {10, 4}});
	CHECK(cull.jobs()[0].first == 0);
	CHECK(cull.jobs()[1].first == 10);
	CHECK(queue(2).empty());
	records(first, 10); // still fits
	CHECK(queue(3) == Sent{{0, 10}});
	records(first, 11); // it doesn't: a new place after the others
	CHECK(queue(4) == Sent{{15, 11}});
	CHECK(cull.jobs()[0].first == 15);
	CHECK(queue(5).empty());
	CHECK(cull.capacity() == 100);
	CHECK(cull.restarts() == 0);
}

TEST_CASE("gpu culling: a full buffer is started over, and grows when it's too small or full again right away") {
	auto const post{model()};
	std::array<bucket, 4> buckets;
	for (auto const &made : buckets)
		records(made, 4); // 5 with the room
	auto const queue = [&post](kept_cull &Cull, unsigned int const Frame, std::vector<bucket const *> const &Queued) {
		Cull.begin_pass(pass(Frame));
		for (auto const *queued : Queued)
			Cull.add_bucket({post.get()}, *queued, at({}, 1.f));
		Cull.end_pass();
		return Cull.sent();
	};
	using Sent = std::vector<std::pair<std::uint32_t, std::uint32_t>>;
	kept_cull cull{10};
	CHECK(queue(cull, 1, {&buckets[0]}) == Sent{{0, 4}});
	CHECK(queue(cull, 1, {&buckets[1]}) == Sent{{5, 4}});
	// full: the places are given from the start, to the buckets of this pass alone
	CHECK(queue(cull, 10, {&buckets[2]}) == Sent{{0, 4}});
	CHECK(cull.restarts() == 1);
	CHECK(cull.capacity() == 10);
	CHECK(queue(cull, 10, {&buckets[0]}) == Sent{{5, 4}});
	// started over in the frame before: it grows
	CHECK(queue(cull, 11, {&buckets[1]}) == Sent{{0, 4}});
	CHECK(cull.capacity() == 20);
	CHECK(cull.restarts() == 1);

	// a pass which takes more than a half of it: the ones queued before get places in the new buffer too
	kept_cull tight{10};
	for (auto const &made : buckets)
		made.cache->gpugeneration = 0;
	CHECK(queue(tight, 1, {&buckets[0], &buckets[1], &buckets[2]}) == Sent{{0, 4}, {5, 4}, {0, 4}, {5, 4}, {10, 4}});
	CHECK(tight.capacity() == 30);
	REQUIRE(tight.jobs().size() == 3);
	CHECK(tight.jobs()[0].first == 0);
	CHECK(tight.jobs()[1].first == 5);
	CHECK(tight.jobs()[2].first == 10);
}

TEST_CASE("gpu culling: the places taken again after another pass started the buffer over") {
	auto const post{model()};
	bucket first;
	bucket second;
	bucket third;
	for (auto const *made : {&first, &second, &third})
		records(*made, 8);
	// two passes sharing one buffer
	kept_cull view{20};
	auto const other{kept_cull::sharing(view)};
	auto &shadows{*other};
	view.begin_pass(pass(5));
	view.add_bucket({post.get()}, first, at({}, 1.f));
	view.add_bucket({post.get()}, second, at({}, 1.f));
	CHECK(view.jobs()[1].first == 10);
	view.refresh_places();
	CHECK(view.jobs()[1].first == 10);
	view.sent();
	shadows.begin_pass(pass(5));
	shadows.add_bucket({post.get()}, second, at({}, 1.f)); // has its place already
	CHECK(shadows.sent().empty());
	shadows.add_bucket({post.get()}, third, at({}, 1.f)); // no room left
	CHECK(shadows.jobs()[0].first == 0);
	CHECK(shadows.jobs()[1].first == 10);
	CHECK(shadows.capacity() == 40);
	// the second bucket was moved, the first has no place any more: it goes after the third
	view.refresh_places();
	CHECK(view.jobs()[0].first == 20);
	CHECK(view.jobs()[1].first == 0);
	CHECK(first.cache->gpugeneration == second.cache->gpugeneration);
}

TEST_CASE("gpu culling: the planes of the view are moved to its camera") {
	cFrustum frustum;
	glm::dvec3 const camera{100000.0, 20.0, -300000.0};
	frustum.calculate(glm::dmat4{glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 100.f)}, glm::translate(glm::dmat4{1.0}, -camera));
	std::array<glm::vec4, 1> const sides{glm::vec4{0.f, 1.f, 0.f, -30.f}};
	frustum.set_sides(sides);
	kept_cull cull{10};
	auto setup{pass(1)};
	setup.camera = camera;
	setup.frustum = &frustum;
	cull.begin_pass(setup);

	std::array<glm::vec4, 6> planes;
	cull.frustum_planes(planes);
	auto const half{std::numbers::sqrt2_v<float> * 0.5f};
	auto const alike = [](glm::vec4 const &Plane, glm::vec4 const &Expected) { return glm::length(Plane - Expected) < 1e-3f; };
	CHECK(alike(planes[0], {-half, 0.f, -half, 0.f})); // right
	CHECK(alike(planes[1], {half, 0.f, -half, 0.f}));
	CHECK(alike(planes[2], {0.f, half, -half, 0.f})); // bottom
	CHECK(alike(planes[3], {0.f, -half, -half, 0.f}));
	CHECK(planes[4].z == doctest::Approx(1.f)); // the far one
	CHECK(planes[4].w == doctest::Approx(100.f).epsilon(1e-4));
	CHECK(alike(planes[5], {0.f, 0.f, -1.f, -1.f}));

	std::array<glm::vec4, cFrustum::max_sides> moved;
	cull.frustum_sides(moved);
	CHECK(moved[0] == glm::vec4{0.f, 1.f, 0.f, -10.f});
	for (std::size_t i = 1; i < moved.size(); ++i)
		CHECK(moved[i] == glm::vec4{0.f, 0.f, 0.f, 1.f}); // leaves nothing out
}

TEST_CASE("gpu culling: the instances the cpu drew are counted in the bands of their groups, for the comparison") {
	test::setting const gpucull{Global.gfx_gpucull, 2};
	auto const house{model({100.f, 400.f})};
	auto const post{model()};
	bucket first;
	bucket second;
	records(first, 9);
	records(second, 1);
	kept_cull cull{100};
	auto const drawn = [&] {
		cull.begin_pass(pass(7, false));
		cull.add_bucket({post.get()}, second, at({}, 1.f));
		cull.add_bucket({house.get()}, first, at({}, 1.f));
		cull.cpu_result({house.get()}, {50}); // too early, not counted
		REQUIRE(cull.dispatch_begin());
		cull.dispatch_end();
		CHECK(cull.dispatched());
		cull.cpu_result({house.get()}, {1, 0, 2, 100}); // bands past the last aren't counted
		cull.cpu_result({post.get()}, {4}, true); // no sleepers of it
		cull.cpu_instance({post.get()}, 1.0e9f);
		// a distance at a bound is in the band past it
		for (auto const distance : {0.f, 99.f, 100.f, 399.f, 400.f, 1.0e9f})
			cull.cpu_instance({house.get()}, distance);
		cull.cpu_instance({nullptr}, 0.f);
		cull.end_pass();
		CHECK_FALSE(cull.dispatched());
	};
	SUBCASE("the same as the gpu") {
		drawn();
		cull.counted(7, {1, 3, 2, 4});
		cull.collect();
		CHECK(cull.info().starts_with("\ngpu cull: 10 instances (cpu 10), 4 bands, 0 differ (by up to 0); frames differing 0 of 1"));
	}
	SUBCASE("one band fewer by three") {
		drawn();
		cull.counted(7, {1, 0, 2, 4});
		cull.collect();
		CHECK(cull.info().starts_with("\ngpu cull: 7 instances (cpu 10), 4 bands, 1 differ (by up to 3); frames differing 1 of 1"));
	}
	SUBCASE("counts of a frame which isn't kept") {
		drawn();
		cull.counted(8, {1, 3, 2, 4});
		cull.collect();
		CHECK(cull.info().starts_with("\ngpu cull: no result yet"));
	}
	CHECK(cull.pushed() == 1);
}

TEST_CASE("gpu culling: a pass with nothing queued isn't dispatched, and gives no counts") {
	kept_cull cull{10};
	CHECK_FALSE(cull.dispatch_begin());
	cull.begin_pass(pass(1));
	CHECK_FALSE(cull.dispatch_begin());
	cull.end_pass();
	CHECK(cull.pushed() == 0);
	CHECK(cull.ran());
}

TEST_CASE("gpu culling: what the panel says of a pass") {
	test::setting const gpucull{Global.gfx_gpucull, 1};
	test::setting const bucketrange{Global.gfx_gpucull_bucketrange, true};
	auto const post{model()};
	TAnimModel const alone{scene::node_data{}};
	bucket first;
	bucket track;
	records(first, 3);
	records(track, 40);
	kept_cull cull{200};
	cull.begin_pass(pass(3));
	cull.add_bucket({post.get(), {}, &alone}, first, at({}, 1.f));
	cull.add_sleepers({post.get()}, track, at({}, 1.f));
	cull.skip_bucket(first);
	cull.skip_bucket(track);
	REQUIRE(cull.dispatch_begin());
	cull.dispatch_end();
	cull.end_pass();
	cull.skip_bucket(first); // out of a pass
	std::string const queued{"\nview: 40 sleepers of 1 tracks queued\nview: 1 models drawn on their own queued\nview: 43 instances tested in 2 buckets, 2 buckets (43 instances) left out before the "
	                         "culling, 43 records sent"};
	CHECK(cull.info("view") == "\nview: no result yet" + queued);
	cull.counted(3, {2, 30});
	cull.collect();
	cull.draw_result(5, 4, 3, 2, 0.25);
	CHECK(cull.last_count() == 32);
	CHECK(cull.info("view", false) == "\nview: 32 instances drawn, 2 bands; 5 indirect draws in 3 calls, cpu 0.250 ms" + queued);
	CHECK(cull.info("view") == "\nview: 32 instances drawn, 0 hidden by occlusion (test off), 2 bands; 5 indirect draws in 3 calls (+4 depth prepass in 2), cpu 0.250 ms" + queued);
	Global.gfx_gpucull = 0;
	CHECK(cull.info("view") == "");
}
