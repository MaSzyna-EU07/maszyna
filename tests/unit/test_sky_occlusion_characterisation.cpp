#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"
#include "light_stubs.h"
#include "logcapture.h"
#include "scene_renderer.h"
#include "scenery_stubs.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/common/skyocclusion.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "world/Track.h"
#include "world/worldgeometry.h"

#include <glm/gtc/packing.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <format>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

// the maps of the sky and of the key light held back by the scenery around the camera (rendering/common/skyocclusion.cpp), from the
// scenery gathered in the main thread to what the thread of the maps gives the renderer. a renderer which only keeps the maps stands
// in for that of the game; each frame waits for the thread to have nothing left to do, so the maps come out the same every time.
// every tenth texel of the maps across and along goes into the texts in data/skyocclusion, and a hash of them whole

// what the thread of the maps has yet to do, which only the thread itself knows
template <auto Worker_> struct sky_occlusion_thread {
	friend gfx::sky_occlusion_worker &worker_of(gfx::sky_occlusion &Maps) { return Maps.*Worker_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
template <auto Jobs_, auto Dirty_, auto Mutex_, auto Wake_> struct sky_occlusion_work {
	friend std::deque<gfx::sky_occlusion_worker::raster_job> &jobs_in(gfx::sky_occlusion_worker &Worker) { return Worker.*Jobs_; } // NOSONAR(cpp:S995) the member is given out to be changed
	friend std::vector<bool> &dirty_in(gfx::sky_occlusion_worker &Worker) { return Worker.*Dirty_; } // NOSONAR(cpp:S995) the member is given out to be changed
	friend std::mutex &mutex_in(gfx::sky_occlusion_worker &Worker) { return Worker.*Mutex_; } // NOSONAR(cpp:S995) the member is given out to be changed
	friend std::condition_variable &wake_in(gfx::sky_occlusion_worker &Worker) { return Worker.*Wake_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
gfx::sky_occlusion_worker &worker_of(gfx::sky_occlusion &Maps);
std::deque<gfx::sky_occlusion_worker::raster_job> &jobs_in(gfx::sky_occlusion_worker &Worker);
std::vector<bool> &dirty_in(gfx::sky_occlusion_worker &Worker);
std::mutex &mutex_in(gfx::sky_occlusion_worker &Worker);
std::condition_variable &wake_in(gfx::sky_occlusion_worker &Worker);
template struct sky_occlusion_thread<&gfx::sky_occlusion::m_worker>;
template struct sky_occlusion_work<&gfx::sky_occlusion_worker::m_jobs, &gfx::sky_occlusion_worker::m_dirty, &gfx::sky_occlusion_worker::m_mutex, &gfx::sky_occlusion_worker::m_wake>;

// a tree which sways, which only the loader of the models marks
template <auto Member_> struct model_sways {
	friend bool &sways_of(TModel3d &Model) { return Model.*Member_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
bool &sways_of(TModel3d &Model);
template struct model_sways<&TModel3d::m_sways>;

namespace {

class kept_maps final : public gfx::sky_occlusion {
  public:
	~kept_maps() override = default;

	// the textures can't be made
	void refuse_textures() { m_refused = true; }
	// whether the renderer draws the lying snow
	void draw_snow(bool const Snow) { m_snow = Snow; }
	// what was asked of the renderer since the last time
	std::string taken_calls() { return std::exchange(m_calls, {}); }

	// the thread done with what it was given: a job of no tile is let go of as soon as the thread comes to it, after what it had under way
	void settle() {
		for (auto quiet{0}; active() && quiet < 3;) {
			give_empty_job();
			wake_in(worker_of(*this)).notify_one();
			while (jobs_left()) {
				std::this_thread::yield();
			}
			std::scoped_lock const lock{mutex_in(worker_of(*this))};
			auto const idle{jobs_in(worker_of(*this)).empty() && std::ranges::none_of(dirty_in(worker_of(*this)), [](bool const Dirty) { return Dirty; })};
			quiet = idle ? quiet + 1 : 0;
		}
	}
	// jobs of no tile the thread isn't told of, as if it was behind with its work
	void queue_up(int const Jobs) {
		for (auto job{0}; job < Jobs; ++job) {
			give_empty_job();
		}
	}
	// the maps where they aren't as they are with nothing around: the heights, the occlusion and the surface for the snow
	std::string text() const {
		std::string text;
		std::uint64_t hash{0xcbf29ce484222325ULL};
		auto const side{map_side()};
		for (int z = 0; z < side; ++z) {
			for (int x = 0; x < side; ++x) {
				auto const &texel{m_texels[static_cast<std::size_t>(z) * side + x]};
				for (auto const value : texel) {
					hash = (hash ^ std::bit_cast<std::uint32_t>(value)) * 0x100000001b3ULL;
				}
				if (x % 10 == 1 && z % 10 == 1 && texel != nothing) {
					text += text_of(x, z, texel);
				}
			}
		}
		return std::format("{}exact {}\n", text, hash);
	}

  protected:
	bool gpu_allocate(int const Side) override {
		m_calls += std::format("allocate {}\n", Side);
		m_texels.assign(static_cast<std::size_t>(Side) * Side, nothing);
		return false == m_refused;
	}
	void gpu_release() override { m_calls += "release\n"; }
	void gpu_upload(int const X, int const Y, int const Size, float const *Heights, std::uint16_t const *Occlusion) override {
		for (int texel = 0; texel < Size * Size; ++texel) {
			auto &kept{at(X, Y, Size, texel)};
			for (int i = 0; i < 4; ++i) {
				kept[i] = Heights[texel * 4 + i];
				kept[4 + i] = glm::unpackHalf1x16(Occlusion[texel * 4 + i]);
			}
		}
	}
	void gpu_upload_surface(int const X, int const Y, int const Size, float const *Surface) override {
		for (int texel = 0; texel < Size * Size; ++texel) {
			std::copy_n(Surface + texel * 4, 4, at(X, Y, Size, texel).begin() + 8);
		}
	}
	bool draws_snow() const override { return m_snow; }

  private:
	using texel_values = std::array<float, 12>;
	static constexpr texel_values nothing{-1.0e4f, 1.0e4f, 1.0e4f, -1.0e4f, 1.f, 1.f, 1.f, -1000.f, -1.0e4f, 1.0e4f, 1.0e4f, -1.f};

	std::string text_of(int const X, int const Z, texel_values const &Texel) const {
		auto text{std::format("{} {} :", X, Z)};
		for (std::size_t i = 0; i < (m_snow ? Texel.size() : 8); ++i) {
			text += (i % 4 == 0 && i > 0 ? " / " : " ") + test::number(Texel[i]);
		}
		return text + "\n";
	}
	void give_empty_job() {
		std::scoped_lock const lock{mutex_in(worker_of(*this))};
		jobs_in(worker_of(*this)).emplace_back();
		jobs_in(worker_of(*this)).back().generation = std::numeric_limits<std::uint32_t>::max();
	}
	bool jobs_left() {
		std::scoped_lock const lock{mutex_in(worker_of(*this))};
		return false == jobs_in(worker_of(*this)).empty();
	}
	texel_values &at(int const X, int const Y, int const Size, int const Texel) {
		auto const side{gfx::sky_occlusion::layout_of(1).side()};
		return m_texels[static_cast<std::size_t>(Y + Texel / Size) * side + X + Texel % Size];
	}

	bool m_refused{false};
	bool m_snow{false};
	std::string m_calls;
	std::vector<texel_values> m_texels;
};

// a scenery around the zero, in the axes of the body there, seen from above by the maps of the lowest level: 8 x 8 tiles of 32 m
class sky_scene {
  public:
	explicit sky_scene(bool const Curved = false) {
		if (Curved) {
			world_geometry::set_current_body(world_geometry::body::fictional_planet());
			auto const &body{world_geometry::current_body()};
			m_origin = body.surface_along(glm::dvec3{0.0, 1.0, 0.02});
			m_axes = glm::transpose(world_geometry::local_frame(body, m_origin));
		}
		light = {0.5f, 0.6f, 0.3f};
	}
	~sky_scene() {
		maps.reset();
		world_geometry::set_current_body(m_body);
		test::snow_on_tracks() = 0.0;
	}
	sky_scene(sky_scene const &) = delete;
	sky_scene &operator=(sky_scene const &) = delete;

	glm::dvec3 place(glm::dvec3 const &Point) const { return m_origin + m_axes * Point; }
	scene::basic_section &section() { return simulation::Region->section(m_origin); }
	scene::basic_cell &cell(glm::dvec3 const &Point = {}, float const Radius = 180.f) {
		auto &cell{simulation::Region->section(place(Point)).cell(place(Point))};
		cell.m_area.center = place(Point);
		cell.m_area.radius = Radius;
		return cell;
	}
	// a shape of flat pieces, each of four corners in order, seen from the side its normal points to
	struct face {
		std::array<glm::dvec3, 4> corners;
		glm::vec3 normal{0.f, 1.f, 0.f};
	};
	scene::shape_node shape(std::vector<face> const &Faces) const {
		std::vector<world_vertex> vertices;
		for (auto const &face : Faces) {
			for (auto const corner : {0, 1, 2, 0, 2, 3}) {
				vertices.push_back({place(face.corners[corner]), glm::vec3{m_axes * glm::dvec3{face.normal}}, {}});
			}
		}
		scene::shape_node made;
		made.make_terrain(1, std::move(vertices), glm::dvec3{0.0});
		return made;
	}
	static face level(double const X0, double const Z0, double const X1, double const Z1, double const Height, bool const Down = false) {
		return {{glm::dvec3{X0, Height, Z0}, glm::dvec3{X0, Height, Z1}, glm::dvec3{X1, Height, Z1}, glm::dvec3{X1, Height, Z0}}, {0.f, Down ? -1.f : 1.f, 0.f}};
	}
	// a slab, seen from above and from below
	static std::vector<face> slab(double const X0, double const Z0, double const X1, double const Z1, double const Bottom, double const Top) {
		return {level(X0, Z0, X1, Z1, Top), level(X0, Z0, X1, Z1, Bottom, true)};
	}
	// the ground with a hill, a deck of a bridge, a mast, a wall seen edge on and a long gallery
	void build() {
		auto &shapes{section().m_shapes};
		shapes.push_back(shape({level(-70.3, -75.7, 72.4, 66.1, 0.3)}));
		shapes.push_back(shape({level(20.2, 18.7, 41.9, 47.3, 9.4), level(43.6, 20.1, 44.4, 20.9, 25.0)}));
		shapes.push_back(shape(slab(-33.3, -14.6, 26.8, -5.2, 6.7, 7.9)));
		shapes.push_back(shape({{{glm::dvec3{-50.2, 0.0, 12.3}, glm::dvec3{-50.2, 12.0, 12.3}, glm::dvec3{-50.2, 12.0, 30.3}, glm::dvec3{-50.2, 0.0, 30.3}}, {1.f, 0.f, 0.f}}}));
		cell().m_shapesopaque.push_back(shape(slab(-61.7, -70.4, -52.1, 21.3, 4.6, 5.3)));
		// sloping, of normals which don't tell the side: by its winding, one up and one down
		shapes.push_back(shape({{{glm::dvec3{50.3, 3.0, -40.2}, glm::dvec3{50.3, 3.0, -20.2}, glm::dvec3{63.3, 6.0, -20.2}, glm::dvec3{63.3, 6.0, -40.2}}, {1.f, 0.f, 0.f}},
		                        {{glm::dvec3{50.3, 3.0, -60.2}, glm::dvec3{63.3, 6.0, -60.2}, glm::dvec3{63.3, 6.0, -44.2}, glm::dvec3{50.3, 3.0, -44.2}}, {1.f, 0.f, 0.f}}}));
	}
	TTrack &path(glm::dvec3 const &From, glm::dvec3 const &To, int const Category = 1, TEnvironmentType const Environment = e_flat) {
		segment_data piece;
		piece.points[segment_data::point::start] = place(From);
		piece.points[segment_data::point::end] = place(To);
		auto &track{m_scenery.track({piece})};
		track.iCategoryFlag = Category;
		track.eEnvironment = Environment;
		track.Segment = std::make_shared<TSegment>(&track);
		track.Segment->Init(place(From), place(To), 5.0);
		cell().m_paths.push_back(&track);
		return track;
	}

	void frame() {
		maps->update(simulation::Region, place(camera), glm::vec3{m_axes * glm::dvec3{light}});
		maps->settle();
	}
	void frames(int const Count) {
		for (auto drawn{0}; drawn < Count; ++drawn) {
			frame();
		}
	}
	// frames drawn until the scenery of every tile was looked at for changes and none was gathered again. a tile may take a few frames
	// to gather, as many as the machine needs, so there's no saying how many frames that is
	void frames() {
		auto gathered{counters()};
		auto quiet{0};
		while (quiet < 34) {
			frame();
			if (auto const now{counters()}; now != gathered) {
				gathered = now;
				quiet = 0;
			}
			++quiet;
		}
	}
	// "tiles 64/64 ready, 0 queued; gathered 64 (0 again"
	std::string counters() const {
		auto const info{maps->info()};
		auto const from{std::min(info.find("tiles"), info.size())};
		return info.substr(from, info.find(", last") - from);
	}
	// the maps as they come out
	std::string seen(std::string const &What, bool const Whole = true) {
		auto const calls{maps->taken_calls()};
		auto const text{"==== " + What + "\n" + calls + counters() + ")\n"};
		return Whole ? text + maps->text() : text;
	}

	std::unique_ptr<kept_maps> maps{std::make_unique<kept_maps>()};
	glm::dvec3 camera{3.0, 2.0, 5.0};
	glm::vec3 light;
	test::scene_renderer_scope renderer;
	// what the scene is made in, which the tests leave alone
	test::scenery_scope m_scenery;
	world_geometry::body m_body{world_geometry::current_body()};
	glm::dvec3 m_origin{0.0};
	glm::dmat3 m_axes{1.0};
	test::setting<int> m_level{Global.gfx_skyvisibility, 1};
	test::setting<bool> m_sun{Global.gfx_skyvisibility_sun, true};
	test::setting<bool> m_tunnels{Global.gfx_skyvisibility_tunnels, false};
};

// half floats: 11 bits
double constexpr tolerance{2e-3};

} // namespace

TEST_CASE("sky occlusion: the maps by the key light") {
	std::string text;
	for (auto const &[name, light] : {std::pair{"slanting", glm::vec3{0.5f, 0.6f, 0.3f}}, std::pair{"low", glm::vec3{-0.7f, 0.1f, 0.2f}}, std::pair{"overhead", glm::vec3{0.f, 1.f, 0.f}},
	                                 std::pair{"under the horizon", glm::vec3{0.4f, -0.3f, 0.1f}}, std::pair{"none", glm::vec3{0.f}}}) {
		sky_scene scene;
		scene.build();
		scene.light = light;
		scene.frames(3);
		text += scene.seen(name);
	}
	{
		sky_scene scene;
		scene.build();
		scene.frames(3);
		// the sun moves too little to be followed, then enough
		scene.light = {0.5f, 0.6f, 0.3001f};
		scene.frames(3);
		text += scene.seen("the light moved a little", false);
		scene.light = {0.2f, 0.6f, -0.3f};
		scene.frames(3);
		text += scene.seen("the light moved");
		test::setting const sun{Global.gfx_skyvisibility_sun, false};
		scene.frames(3);
		text += scene.seen("without the light");
	}
	test::check_golden_text("skyocclusion/light", text, tolerance);
}

TEST_CASE("sky occlusion: the maps around the tunnels only") {
	std::string text;
	sky_scene scene;
	test::setting const tunnels{Global.gfx_skyvisibility_tunnels, true};
	scene.build();
	scene.path({-20.0, 0.5, -40.0}, {-5.0, 0.5, 15.0});
	scene.frames(3);
	text += scene.seen("no tunnel");
	auto &tunnel{scene.path({-57.0, 0.5, -60.0}, {-55.0, 0.5, -20.0}, 1, e_tunnel)};
	scene.frames();
	text += scene.seen("a tunnel");
	tunnel.eEnvironment = e_flat;
	scene.frames();
	text += scene.seen("a tunnel no more");
	{
		sky_scene dark;
		test::setting const here{Global.gfx_skyvisibility_tunnels, true};
		test::setting const sun{Global.gfx_skyvisibility_sun, false};
		dark.build();
		dark.path({-57.0, 0.5, -60.0}, {-55.0, 0.5, -20.0}, 1, e_tunnel);
		dark.frames(3);
		text += dark.seen("a tunnel without the light");
	}
	test::check_golden_text("skyocclusion/tunnels", text, tolerance);
}

TEST_CASE("sky occlusion: the surface for the snow") {
	std::string text;
	sky_scene scene;
	test::setting const snow{Global.gfx_snow, 1};
	test::setting const lying{Global.physics_snow, true};
	test::setting const time{test::simulation_time(), 100.0};
	scene.maps->draw_snow(true);
	scene.build();
	auto &track{scene.path({-20.3, 0.9, -40.0}, {-4.6, 0.7, 45.0})};
	scene.path({10.0, 0.5, -60.0}, {14.0, 0.5, 40.0}, 2).fTrackWidth = 5.5f;
	scene.path({30.0, 0.5, -60.0}, {34.0, 0.5, 0.0}, 4);
	test::snow_on_tracks() = 0.12;
	scene.frames(3);
	text += scene.seen("a track, a road and a river");
	test::simulation_time() += 2.0;
	scene.frames(3);
	text += scene.seen("the snow on the track");
	track.m_editorremoved = true;
	scene.cell().m_paths.erase(scene.cell().m_paths.begin());
	test::simulation_time() += 2.0;
	scene.frames();
	// the order the tiles were gathered again in doesn't matter once the light has them all worked out anew
	scene.light = {0.5f, 0.6f, 0.2f};
	scene.frames(3);
	text += scene.seen("the track removed");
	scene.maps->draw_snow(false);
	scene.frames(3);
	text += scene.seen("a renderer without the snow", false);
	test::check_golden_text("skyocclusion/snow", text, tolerance);
}

TEST_CASE("sky occlusion: the snow on a track the wheels clear is read at once, the others every second") {
	sky_scene scene;
	test::setting const snow{Global.gfx_snow, 1};
	test::setting const lying{Global.physics_snow, true};
	test::setting const time{test::simulation_time(), 100.0};
	scene.maps->draw_snow(true);
	scene.build();
	auto &track{scene.path({-20.3, 0.9, -40.0}, {-4.6, 0.7, 45.0})};
	auto &beside{scene.path({12.0, 0.9, -40.0}, {12.0, 0.7, 45.0})};
	test::snow_on_tracks() = 0.12;
	scene.frames();
	test::simulation_time() += 2.0;
	scene.frame();
	auto const covered{scene.maps->text()};
	test::snow_on_tracks() = 0.0;
	test::simulation_time() += 0.1;
	scene.frame();
	CHECK(scene.maps->text() == covered);
	track.snow_driven(0.0, 10.0);
	test::simulation_time() += 0.1;
	scene.frame();
	auto const cleared{scene.maps->text()};
	CHECK(cleared != covered);
	// no sooner than a twentieth of a second after the last time
	beside.snow_driven(0.0, 10.0);
	test::simulation_time() += 0.01;
	scene.frame();
	CHECK(scene.maps->text() == cleared);
	test::simulation_time() += 0.1;
	scene.frame();
	auto const both{scene.maps->text()};
	CHECK(both != cleared);
	test::simulation_time() += 1.0;
	scene.frame();
	CHECK(scene.maps->text() == both);
}

TEST_CASE("sky occlusion: the scenery changes") {
	std::string text;
	sky_scene scene;
	scene.build();
	scene.frames(3);
	auto sun{0.3f};
	auto const changed = [&text, &scene, &sun](std::string const &What, bool const Whole = false) {
		scene.frames();
		text += scene.seen(What, false);
		sun -= 0.03f;
		scene.light = {0.5f, 0.6f, sun};
		scene.frames(3);
		text += scene.seen("and in another light", Whole);
	};
	changed("nothing");
	scene.section().m_shapes[1].visible(false);
	changed("a hill hidden", true);
	scene.section().m_shapes.push_back(scene.shape(sky_scene::slab(-3.3, 30.6, 12.8, 45.2, 3.7, 4.9)));
	changed("a roof more", true);
	scene.section().m_shapes.back().translucent(true);
	changed("a roof see-through, which isn't noticed");
	scene.cell().m_shapesopaque.back().visible(false);
	changed("the gallery hidden");
	scene.cell().m_shapesopaque.pop_back();
	changed("the gallery gone");
	scene.cell({500.0, 0.0, 500.0}, 10.f).m_shapesopaque.push_back(scene.shape(sky_scene::slab(495.0, 495.0, 505.0, 505.0, 3.7, 4.9)));
	changed("a roof far away");
	{
		// one tile a frame in the editor, none while the thread is behind
		test::setting const editor{EditorModeFlag, true};
		scene.section().m_shapes.pop_back();
		scene.maps->update(simulation::Region, scene.camera, scene.light);
		scene.frames(1);
		text += scene.seen("the roof gone in the editor", false);
		scene.maps->queue_up(8);
		scene.maps->update(simulation::Region, scene.camera, scene.light);
		scene.maps->settle();
		text += scene.seen("the thread behind", false);
		changed("the roof gone in the editor in the end", true);
	}
	test::check_golden_text("skyocclusion/changes", text, tolerance);
}

TEST_CASE("sky occlusion: the instances of the models") {
	std::string text;
	sky_scene scene;
	std::vector<std::unique_ptr<TSubModel>> submodels;
	std::vector<std::unique_ptr<float4x4>> matrices;
	auto const vertex = [](glm::vec3 const &Position, glm::vec3 const &Normal) { return gfx::basic_vertex{Position, Normal, {}}; };
	auto const plate = [&vertex](float const Half, float const Height, glm::vec3 const &Normal) {
		return gfx::vertex_array{vertex({-Half, Height, -Half}, Normal), vertex({-Half, Height, Half}, Normal), vertex({Half, Height, Half}, Normal),
		                         vertex({-Half, Height, -Half}, Normal), vertex({Half, Height, Half}, Normal),  vertex({Half, Height, -Half}, Normal)};
	};
	// a part with a plate of its own, moved
	auto const part = [&](std::string_view const Name, float const Half, float const Height, glm::vec3 const &Normal, glm::vec3 const &At, TSubModel *Child = nullptr, TSubModel *Next = nullptr) -> TSubModel & {
		auto &made{*submodels.emplace_back(std::make_unique<TSubModel>())};
		auto &matrix{*matrices.emplace_back(std::make_unique<float4x4>())};
		matrix.Identity();
		matrix(3)[0] = At.x;
		matrix(3)[1] = At.y;
		matrix(3)[2] = At.z;
		made.pName = Name;
		made.eType = GL_TRIANGLES;
		made.iFlags = 0x4010;
		made.fMatrix = &matrix;
		made.fSquareMinDist = 0.f;
		made.fSquareMaxDist = 1.0e6f;
		made.m_geometry.handle = scene.renderer->keep(plate(Half, Height, Normal));
		made.Child = Child;
		made.Next = Next;
		return made;
	};
	glm::vec3 const up{0.f, 1.f, 0.f};
	glm::vec3 const down{0.f, -1.f, 0.f};
	auto &letter{part("a letter", 9.f, 11.f, up, {})};
	auto &display{part("a text", 1.f, 1.f, up, {-14.f, 0.f, 0.f}, &letter)};
	display.eType = TP_TEXT;
	auto &faded{part("faded", 9.f, 12.f, up, {}, nullptr, &display)};
	faded.fVisible = 0.f;
	auto &empty{part("empty", 9.f, 12.f, up, {}, nullptr, &faded)};
	empty.m_geometry.handle = gfx::geometry_handle{0, 0};
	auto &glass{part("see-through", 9.f, 12.f, up, {}, nullptr, &empty)};
	glass.iFlags = 0x4020;
	auto &distant{part("the far level", 9.f, 13.f, up, {}, nullptr, &glass)};
	distant.fSquareMinDist = 100.f;
	auto &hidden{part("hidden", 9.f, 14.f, up, {}, nullptr, &distant)};
	hidden.iVisible = 0;
	auto &indexed{part("indexed", 1.f, 1.f, up, {0.f, 0.f, 14.f}, nullptr, &hidden)};
	indexed.m_geometry.handle = scene.renderer->keep({vertex({-4.f, 5.f, -4.f}, {1.f, 0.f, 0.f}), vertex({-4.f, 5.f, 4.f}, {1.f, 0.f, 0.f}), vertex({4.f, 5.f, 4.f}, {1.f, 0.f, 0.f}), vertex({4.f, 5.f, -4.f}, {1.f, 0.f, 0.f})},
	                                                 {0, 1, 2, 0, 2, 3, 0});
	auto &still{part("not moved", 3.f, 4.f, down, {50.f, 0.f, 0.f}, nullptr, &indexed)};
	still.iFlags = 0x10;
	auto &unmoved{part("without a transform", 2.f, 2.f, up, {}, nullptr, &still)};
	unmoved.fMatrix = nullptr;
	auto &gutter{part("gutter", 2.6f, 3.4f, down, {5.f, 0.5f, 0.f})};
	auto &roof{part("roof", 6.3f, 6.1f, up, {1.f, 0.f, 2.f}, &gutter, &unmoved)};
	auto &ceiling{part("ceiling", 6.2f, 5.7f, down, {1.f, 0.f, 2.f}, nullptr, &roof)};
	TModel3d house;
	house.iFlags = 0x10;
	house.Root = &ceiling;
	// a tree: the crown of its far level alone
	auto &crown{part("the crown from afar", 4.2f, 9.f, up, {})};
	crown.fSquareMaxDist = 1.0e9f;
	auto &leaves{part("the leaves", 5.4f, 9.5f, up, {}, nullptr, &crown)};
	leaves.fSquareMaxDist = 1.f;
	auto &speck{part("the crown from further", 5.4f, 9.5f, up, {}, nullptr, &leaves)};
	speck.fSquareMinDist = 1.0e8f;
	TModel3d tree;
	tree.iFlags = 0x10;
	tree.Root = &speck;
	sways_of(tree) = true;
	TModel3d nothing;
	nothing.iFlags = 0x10;

	std::vector<std::unique_ptr<TAnimModel>> instances;
	auto const put = [&](TModel3d &Model, glm::dvec3 const &At, glm::vec3 const &Angles = {}, float const Scale = 1.f) -> TAnimModel & {
		auto &made{*instances.emplace_back(std::make_unique<TAnimModel>(scene::node_data{}))};
		made.pModel = &Model;
		made.location(At);
		made.Angles(Angles);
		made.Scale(Scale);
		made.m_area.radius = 80.f;
		scene.cell().m_instancesopaque.push_back(&made);
		return made;
	};
	scene.section().m_shapes.push_back(scene.shape({sky_scene::level(-70.3, -75.7, 72.4, 66.1, 0.3)}));
	auto &first{put(house, {10.3, 0.2, 12.4}, {0.f, 30.f, 0.f})};
	put(house, {-40.7, 0.2, -31.2}, {4.f, 200.f, 7.f}, 1.3f);
	put(tree, {-22.2, 0.1, 40.4});
	put(nothing, {0.0, 0.0, 0.0});
	auto &deer{put(house, {40.0, 0.0, -40.0})};
	deer.m_animal = true;
	scene.frames(3);
	text += scene.seen("models");
	auto sun{0.3f};
	auto const changed = [&text, &scene, &sun](std::string const &What, bool const Whole = false) {
		scene.frames();
		text += scene.seen(What, false);
		sun -= 0.03f;
		scene.light = {0.5f, 0.6f, sun};
		scene.frames(3);
		text += scene.seen("and in another light", Whole);
	};
	deer.location({30.0, 0.0, -40.0});
	changed("an animal moved");
	first.visible(false);
	changed("a house hidden");
	first.visible(true);
	changed("a house shown");
	{
		test::setting const editor{EditorModeFlag, true};
		first.location({40.3, 0.2, 12.4});
		changed("a house moved in the editor", true);
	}
	test::check_golden_text("skyocclusion/models", text, tolerance);
}

TEST_CASE("sky occlusion: the camera moves") {
	std::string text;
	for (auto const curved : {false, true}) {
		sky_scene scene{curved};
		std::string const where{curved ? " on a body" : " on the plane"};
		scene.build();
		scene.frames(3);
		text += scene.seen("at the start" + where, curved);
		scene.camera.x += 33.0;
		scene.frames();
		text += scene.seen("a tile further" + where, false);
		scene.light = {0.5f, 0.6f, 0.2f};
		scene.frames(3);
		text += scene.seen("a tile further in another light" + where);
		// one after another before the thread is done
		for (auto const place : {200.0, -90.0, 700.0, -30.0}) {
			scene.camera.z = place;
			scene.maps->update(simulation::Region, scene.place(scene.camera), scene.light);
		}
		scene.maps->settle();
		scene.frames();
		scene.light = {0.5f, 0.6f, 0.25f};
		scene.frames(3);
		text += "==== jumping about" + where + "\n" + scene.maps->text();
		// too far for the axes of the maps on a body
		scene.camera.z = 12000.0;
		scene.frames(3);
		text += scene.seen("far away" + where);
	}
	test::check_golden_text("skyocclusion/camera", text, tolerance);
}

// a camera faster than the gathers leaves most of the square empty; the tiles are still gathered one in a frame, not all at once in
// one frame held up by them (as they are at the start and after a jump)
TEST_CASE("sky occlusion: the camera flies past the gathers") {
	sky_scene scene;
	scene.build();
	scene.frames(3);
	auto const gathered = [&scene]() {
		auto const info{scene.maps->info()};
		auto const from{info.find("gathered ") + std::string_view{"gathered "}.size()};
		return std::stoi(info.substr(from, info.find(' ', from) - from));
	};
	auto most{0};
	for (auto frame{0}; frame < 24; ++frame) {
		// one or two columns of tiles of 32 m in a frame
		scene.camera.x += 40.0;
		auto const before{gathered()};
		scene.frame();
		most = std::max(most, gathered() - before);
	}
	CHECK(most == 1);
	// a jump: the whole square at once
	scene.camera.z += 5000.0;
	auto const before{gathered()};
	scene.frame();
	CHECK(gathered() - before == 64);
}

// on a curved body the maps are laid out anew about the camera every 10 km of its way: a camera flying on has them gathered one tile
// in a frame too, a jump of the camera all at once
TEST_CASE("sky occlusion: the camera flies past the anchor of the maps") {
	sky_scene scene{true};
	scene.build();
	scene.frames(3);
	auto const gathered = [&scene]() {
		auto const info{scene.maps->info()};
		auto const from{info.find("gathered ") + std::string_view{"gathered "}.size()};
		return std::stoi(info.substr(from, info.find(' ', from) - from));
	};
	scene.camera.x = 9800.0;
	scene.frames();
	auto most{0};
	for (auto frame{0}; frame < 4; ++frame) {
		// past 10 km from where the maps were laid out, 100 m in a frame
		scene.camera.x += 100.0;
		auto const before{gathered()};
		scene.frame();
		most = std::max(most, gathered() - before);
	}
	CHECK(most == 1);
	// a jump past the reach of the anchor: the whole square at once
	scene.camera.x += 20000.0;
	auto const before{gathered()};
	scene.frame();
	CHECK(gathered() - before == 64);
}

TEST_CASE("sky occlusion: the maps come and go") {
	std::string text;
	test::log_capture const log;
	sky_scene scene;
	scene.build();
	auto const lamp = [&scene]() {
		auto const sample{scene.maps->sample({0.0, 1.0, -9.0})};
		return "sample " + test::number(sample.x) + " " + test::number(sample.y) + "\n";
	};
	scene.maps->update(nullptr, scene.camera, scene.light);
	text += scene.seen("no region", false) + lamp();
	scene.frames(3);
	text += scene.seen("a region", false) + lamp();
	{
		test::setting const level{Global.gfx_skyvisibility, 0};
		scene.frames(2);
		text += scene.seen("turned off", false) + lamp();
	}
	scene.frames(3);
	text += scene.seen("turned on", false) + lamp();
	{
		test::setting const tunnels{Global.gfx_skyvisibility_tunnels, true};
		scene.frames(3);
		text += scene.seen("around the tunnels", false) + lamp();
	}
	{
		// the snow asked for, and a renderer which draws it
		test::setting const snow{Global.gfx_snow, 1};
		scene.frames(3);
		text += scene.seen("the snow the renderer doesn't draw", false) + lamp();
		scene.maps->draw_snow(true);
		scene.frames(3);
		text += scene.seen("the snow", false) + lamp();
	}
	scene.maps->clear();
	text += scene.seen("cleared", false) + lamp();
	scene.maps->clear();
	text += scene.seen("cleared again", false) + lamp();
	scene.frames(3);
	text += scene.seen("seen again", false) + lamp();
	scene.maps->refuse_textures();
	scene.maps->clear();
	text += scene.seen("no textures", false) + lamp();
	scene.frames(2);
	auto const seenLater{scene.seen("no textures in the next frames", false)};
	text += std::format("{}{}level {}\n", seenLater, lamp(), Global.gfx_skyvisibility);
	for (auto const &line : log.lines()) {
		text += "log " + line + "\n";
	}
	// let go of in the middle of the work
	sky_scene hasty;
	hasty.build();
	hasty.maps->update(simulation::Region, hasty.camera, hasty.light);
	hasty.maps->update(simulation::Region, hasty.camera, hasty.light);
	hasty.maps.reset();
	test::check_golden_text("skyocclusion/state", text, tolerance);
}
