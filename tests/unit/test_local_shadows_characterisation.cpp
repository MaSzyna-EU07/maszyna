#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"
#include "light_stubs.h"

#include "rendering/common/localshadows.h"
#include "rendering/openglcamera.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <format>
#include <initializer_list>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

// which lights get shadow maps and when the maps are drawn (rendering/common/localshadows.cpp): the lights of the cab, the lamps of
// the scenery with the flashlight of the player, the headlights. the maps themselves are a stand-in, which notes what it's told to do.
// what comes out frame after frame goes into the texts in data/localshadows, recorded from the code of 1363b96d5

namespace {

using gfx::local_lights;
using gfx::local_shadows;

std::string text_of(glm::vec4 const &Vector) { return "( " + test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z) + " " + test::number(Vector.w) + " )"; }
std::string text_of(glm::dvec3 const &Vector) { return "( " + test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z) + " )"; }

std::string text_of(std::vector<std::size_t> const &Slots) {
	std::string text;
	for (auto const slot : Slots) {
		text += std::format(" {}", slot);
	}
	return text.empty() ? " none" : text;
}

// the maps of a renderer which has none: a line for each thing done to them
class noted_maps final : public local_shadows {
  public:
	std::string calls;
	bool memory{true}; // there's room for the maps
	std::set<int> freed; // the cubes of the lamps let go of
	bool kept{false}; // the cubes are parts of one texture, as with opengl

	// the counts told in the debug panel, without the time it took
	std::string told() const {
		std::string text;
		auto const all{info()};
		for (std::size_t at = 0; at < all.size();) {
			auto const time{all.find(", cpu ", at)};
			text += all.substr(at, time == std::string::npos ? time : time - at);
			at = time == std::string::npos ? all.size() : std::min(all.size(), all.find('\n', time));
		}
		return std::format("{}\nsizes {} {} {}\n", text, cab_size(), lamps_size(), headlights_size());
	}

  protected:
	bool gpu_allocate(int const Count, int const Size) override { return made("cab", Count, Size); }
	void gpu_release() override { calls += "  cab maps let go\n"; }
	bool gpu_allocate_lamps(int const Count, int const Size) override { return made("lamp", Count, Size); }
	void gpu_release_lamps() override { calls += "  lamp maps let go\n"; }
	bool gpu_free_lamp(int const Cube) override {
		freed.insert(Cube);
		return (false == kept);
	}
	bool gpu_allocate_headlights(int const Count, int const Size) override { return made("headlight", Count, Size); }
	void gpu_release_headlights() override { calls += "  headlight maps let go\n"; }
	void gpu_begin_cab(std::size_t const Slot) override { calls += std::format("  cab map {} begun, drawing {}\n", Slot, cab_drawing()); }
	void gpu_end_cab() override { calls += std::format("  cab map {} ended\n", cab_drawing()); }
	void gpu_begin_lamp(int const Scenerycube, int const Workingcube, bool const Vehicles) override {
		calls += std::format("  lamp cubes {} {} begun, vehicles {:d}, near {}\n", Scenerycube, Workingcube, Vehicles, test::number(lamp_nearplane()));
	}
	void gpu_end_lamp() override { calls += "  lamp cube ended\n"; }
	void gpu_begin_headlight(std::size_t const Slot) override { calls += std::format("  headlight map {} begun\n", Slot); }
	void gpu_end_headlight() override { calls += "  headlight map ended\n"; }
	void gpu_lamps_timer(bool const Begin) override { calls += std::format("  lamps timer {}\n", Begin ? "on" : "off"); }
	void gpu_headlights_timer(bool const Begin) override { calls += std::format("  headlights timer {}\n", Begin ? "on" : "off"); }

  private:
	bool made(std::string const &What, int const Count, int const Size) {
		calls += std::format("  {} maps made: {} of {}, {}\n", What, Count, Size, memory ? "done" : "no room");
		return memory;
	}
};

// a zeroed block the size of a vehicle, of which only what the test sets is read
class stand_in {
  public:
	explicit stand_in(glm::dvec3 const &At = {}) {
		object().bEnabled = true;
		object().vPosition = At;
	}
	TDynamicObject &object() { return *std::bit_cast<TDynamicObject *>(m_bytes.data()); }

  private:
	std::vector<std::byte> m_bytes{std::vector<std::byte>(sizeof(TDynamicObject))};
};

// things which only have an address: the instances and the submodels the lights come from
std::array<char, 32> const places{};

// the settings as they are by default, for the life of the object
struct settings {
	test::setting<int> level{Global.gfx_lights_shadows, 2};
	test::setting<int> cab{Global.gfx_lights_shadows_cab, 2};
	test::setting<int> lamps{Global.gfx_lights_shadows_lamps, 2};
	test::setting<int> lampsize{Global.gfx_lights_shadows_lamps_size, 512};
	test::setting<float> lampreach{Global.gfx_lights_shadows_lamps_range, 100.f};
	test::setting<float> vehiclereach{Global.gfx_lights_shadows_vehicles_range, 50.f};
	test::setting<bool> beams{Global.gfx_lights_headlights, true};
	test::setting<int> headlights{Global.gfx_lights_shadows_headlights, 2};
	test::setting<float> headlightreach{Global.gfx_lights_shadows_headlights_range, 250.f};
	test::setting<bool> tunnels{Global.gfx_tunnelflags, true};
	test::setting<double> luminance{Global.fLuminance, 0.1};
	test::setting<bool> flashlight{Global.flashlight, false};
};

// the lights of the cab ---------------------------------------------------------------------------------------------------

local_lights::cab_light cab_light(std::size_t const Part, glm::vec3 const &At, float const Range = 3.f, float const Radius = 0.f) {
	local_lights::cab_light light;
	light.source.part = &places[Part];
	light.source.range = Range;
	light.source.radius = Radius;
	light.local = At;
	return light;
}

// a frame: the lights given their maps, the maps drawn, what the shading reads then
std::string cab_frame(noted_maps &Maps, std::string const &What, TDynamicObject const *Vehicle, TModel3d const *Cab, std::vector<local_lights::cab_light> const &Lights, unsigned int const Frame,
                      bool const Draw = true) {
	Maps.update_cab(Vehicle, Cab, Lights, Frame);
	auto const draws{Maps.cab_draws()};
	auto text{std::format("== {}, frame {}, draws{}\n", What, Frame, text_of(draws))};
	for (std::size_t i = 0; Draw && i < draws.size(); ++i) {
		Maps.begin(draws[i]);
		Maps.end(static_cast<std::uint32_t>(10 + i));
	}
	text += std::exchange(Maps.calls, {});
	for (auto const &light : Lights) {
		auto const slot{Maps.cab_slot_of(Vehicle, light)};
		text += std::format("  light {}: slot {}", static_cast<char const *>(light.source.part) - places.data(), slot);
		if (slot >= 0) {
			auto const &kept{Maps.cab(static_cast<std::size_t>(slot))};
			text += std::format(" near {} drawn {} weights {}", test::number(kept.nearplane), kept.drawnframe, text_of(Maps.weights(static_cast<std::size_t>(slot))));
		}
		text += "\n";
	}
	return text + Maps.told();
}

// the lamps of the scenery ------------------------------------------------------------------------------------------------

local_lights::light lamp(std::size_t const Owner, glm::dvec3 const &At, float const Range = 20.f, float const Radius = 0.1f) {
	local_lights::light light;
	light.position = At;
	light.owner = &places[Owner];
	light.part = &places[Owner + 16];
	light.range = Range;
	light.radius = Radius;
	return light;
}

local_lights::light flashlight(glm::dvec3 const &At) {
	auto light{lamp(0, At, 30.f, 0.f)};
	light.owner = &Global.flashlight;
	light.part = &Global.flashlight;
	return light;
}

// a frame as the renderers go through it: the scenery of the lamps which want it, the vehicles by the lamps over it
std::string lamp_frame(noted_maps &Maps, std::string const &What, std::vector<local_lights::light> const &Lights, unsigned int const Frame, std::uint64_t const Version = 1) {
	glm::dvec3 const camera{0.0, 2.0, 0.0};
	Maps.update_lamps(Lights, camera, Version, Frame);
	auto text{std::format("== {}, frame {}, lamps{}\n", What, Frame, text_of(Maps.lamps()))};
	text += std::format("  vehicles near: {}\n", Maps.lamp_vehicles(camera).size());
	Maps.lamps_timer_begin();
	std::uint32_t calls{5};
	for (auto const slot : Maps.lamps()) {
		if (Maps.scenery_wanted(slot)) {
			Maps.begin_lamp(slot, false, Version, Frame);
			Maps.end_lamp(calls++);
		}
		if (Maps.slot_vehicles(Maps.slot(slot)).empty()) {
			Maps.no_vehicles(slot);
		}
		else if (Maps.vehicles_wanted(slot, Frame)) {
			Maps.begin_lamp(slot, true, Version, Frame);
			Maps.end_lamp(calls++);
		}
		text += std::format("  slot {}: {} vehicles by it\n", slot, std::as_const(Maps).slot_vehicles().size());
	}
	Maps.lamps_timer_end();
	Maps.lamps_timer_end(); // nothing the second time
	text += std::exchange(Maps.calls, {});
	for (std::size_t i = 0; i < Lights.size(); ++i) {
		std::size_t slot{99};
		auto const *kept{Maps.lamp(Lights[i], slot)};
		text += std::format("  light {}: ", i);
		if (kept == nullptr) {
			text += "no map\n";
			continue;
		}
		text += std::format("slot {} at {} range {} near {} self {:d} version {} vehicles {:d} in {} weights {}\n", slot, text_of(kept->position), test::number(kept->range), test::number(kept->nearplane),
		                    kept->shade_self, kept->version, kept->vehicles, kept->vehiclesframe, text_of(Maps.lamp_weights(slot)));
	}
	return text + Maps.told();
}

// the headlights ----------------------------------------------------------------------------------------------------------

light_array::light_record headlight(TDynamicObject const &Owner, int const Index, glm::dvec3 const &At, glm::vec3 const &Towards, float const Intensity) {
	light_array::light_record light{&Owner, Index};
	light.position = At;
	light.direction = Towards;
	light.intensity = Intensity;
	return light;
}

std::string headlight_frame(noted_maps &Maps, std::string const &What, light_array const &Lights, opengl_camera const &Camera, unsigned int const Frame, bool const Moved) {
	auto const &picked{Maps.pick_headlights(Lights, Camera)};
	auto text{std::format("== {}, frame {}, picked", What, Frame)};
	for (auto const *light : picked) {
		text += std::format(" {}", light - Lights.data.data());
	}
	Maps.update_headlights(picked, Frame);
	text += std::format(", slots{}\n", text_of(Maps.headlights()));
	Maps.headlights_timer_begin();
	std::uint32_t calls{7};
	for (auto const slot : Maps.headlights()) {
		if (Maps.headlight_wanted(slot, Moved, Frame)) {
			auto const projection{glm::perspective(glm::radians(20.f + 10.f * static_cast<float>(slot)), 1.f, 0.5f, 250.f)};
			Maps.begin_headlight(slot, {1.0 * Frame, 2.0, 3.0}, glm::mat3{1.f}, projection, {0.f, 0.f, -1.f}, Frame);
			Maps.end_headlight(calls++);
		}
	}
	Maps.headlights_timer_end();
	Maps.headlights_timer_end(); // nothing the second time
	text += std::exchange(Maps.calls, {});
	for (std::size_t i = 0; i < Lights.data.size(); ++i) {
		auto const &light{Lights.data[i]};
		auto const map{Maps.headlight_map(light.owner, light.index)};
		text += std::format("  set {}: map {}", i, map);
		if (map >= 0) {
			auto const &kept{Maps.headlight(static_cast<std::size_t>(map))};
			text += std::format(" drawn {} from {} params {}", kept.drawnframe, text_of(kept.projector), text_of(Maps.headlight_params(static_cast<std::size_t>(map))));
		}
		text += "\n";
	}
	return text + Maps.told();
}

} // namespace

TEST_CASE("local shadows: the lights of the cab keep their maps, and share them") {
	settings const defaults;
	stand_in loco;
	stand_in other;
	auto const *cab{std::bit_cast<TModel3d const *>(&places[0])};
	auto const *second{std::bit_cast<TModel3d const *>(&places[1])};
	noted_maps maps;
	std::string text;
	unsigned int frame{100};
	auto const run = [&](std::string const &What, std::vector<local_lights::cab_light> const &Lights, int const Frames = 1) {
		for (int i = 0; i < Frames; ++i) {
			text += cab_frame(maps, What, &loco.object(), cab, Lights, frame++);
		}
	};

	run("the lamp alone", {cab_light(1, {0.f, 2.f, 0.f})}, 3);
	auto dim{cab_light(4, {0.5f, 1.f, 0.f}, 0.2f)}; // too weak for a map
	auto shadeless{cab_light(5, {0.f, 1.5f, 0.f})};
	shadeless.source.cast_shadows = false;
	std::vector lights{cab_light(1, {0.f, 2.f, 0.f}), shadeless, cab_light(2, {1.f, 1.f, 0.f}, 1.f, 0.05f), dim, cab_light(3, {-1.f, 1.f, 0.f}, 0.5f, 0.9f), cab_light(6, {1.2f, 1.f, 0.f}), cab_light(7, {9.f, 1.f, 0.f})};
	run("more than there are maps", lights, 5);
	lights[2].local.x = 1.1f;
	run("one moved", lights, 2);
	lights.erase(lights.begin());
	run("one switched off", lights, 3);
	lights.push_back(cab_light(1, {0.f, 2.f, 0.f}));
	run("and on, as the last", lights, 2);
	// the lamp made for a cab without lights of its own names the vehicle
	auto top{cab_light(0, {0.f, 2.2f, 0.f})};
	top.source.part = &loco.object();
	Global.gfx_lights_shadows = 3;
	maps.update_cab(&loco.object(), cab, {top}, frame);
	text += std::format("== the lamp under the top, level 3: near {}, slot in another vehicle {}\n", test::number(maps.cab(maps.cab_draws().front()).nearplane), maps.cab_slot_of(&other.object(), top));
	++frame;
	Global.gfx_lights_shadows_cab = 16;
	lights.clear();
	for (std::size_t i = 0; i < 4; ++i) {
		lights.push_back(cab_light(i, {static_cast<float>(i), 1.f, 0.f}));
	}
	run("four lights, all of them refreshed in a frame", lights, 3);
	// at level 1 two of them are refreshed in a frame, the ones drawn longest ago: each is drawn in a frame of its own first, as the
	// order of those drawn in the same one isn't set
	Global.gfx_lights_shadows = 1;
	run("level 1", lights);
	for (auto const moved : {2, 0, 3}) {
		lights[moved].local.y = 1.5f;
		run("one moved", lights);
	}
	frame += 10;
	run("two of them after a while", lights, 7);
	text += cab_frame(maps, "not drawn", &loco.object(), cab, {lights[0], cab_light(20, {5.f, 5.f, 5.f})}, frame++, false);
	Global.gfx_lights_shadows_cab = 2;
	run("fewer maps allowed", lights, 2);
	text += cab_frame(maps, "another cab", &loco.object(), second, lights, frame++);
	text += cab_frame(maps, "another vehicle", &other.object(), second, lights, frame++);
	text += cab_frame(maps, "no cab", &other.object(), nullptr, {}, frame++);
	text += cab_frame(maps, "the lights off", &other.object(), second, {}, frame++);
	text += cab_frame(maps, "and on", &other.object(), second, {lights[0]}, frame++);
	Global.gfx_lights_shadows = 0;
	run("no shadows", lights, 2);
	Global.gfx_lights_shadows = 2;
	maps.memory = false;
	run("no room for the maps", lights, 2);
	text += std::format("the setting: {}\n", Global.gfx_lights_shadows);
	test::check_golden_text("localshadows/cab", text);
}

TEST_CASE("local shadows: the lamps of the scenery keep their maps, the vehicles are drawn over them") {
	settings const defaults;
	stand_in close{{10.0, 0.0, 5.0}};
	stand_in farther{{45.0, 0.0, 0.0}};
	stand_in away{{300.0, 0.0, 0.0}};
	simulation::Vehicles.sequence() = {&close.object(), &farther.object(), &away.object()};
	noted_maps maps;
	std::string text;
	unsigned int frame{500};
	auto const run = [&](std::string const &What, std::vector<local_lights::light> const &Lights, int const Frames = 1, std::uint64_t const Version = 1) {
		for (int i = 0; i < Frames; ++i) {
			text += lamp_frame(maps, What, Lights, frame++, Version);
		}
	};

	run("no lamps", {});
	auto shadeless{lamp(4, {1.0, 5.0, 0.0})};
	shadeless.cast_shadows = false;
	auto nameless{lamp(5, {1.0, 5.0, 0.0})};
	nameless.owner = nullptr;
	auto own{lamp(1, {30.0, 5.0, 0.0}, 20.f, 0.3f)};
	own.shade_self = true;
	std::vector lights{shadeless, nameless, lamp(6, {500.0, 5.0, 0.0}), lamp(7, {1.0, 5.0, 0.0}, 0.5f), own, lamp(2, {-60.0, 5.0, 0.0}), lamp(3, {5.0, 5.0, 0.0}, 4.f, 9.f)};
	run("two of them picked, level not known yet", lights, 3);
	// the cab, whose maps come first in a frame, sets the level they all go by: how often the vehicles are drawn anew
	for (auto const level : {1, 2, 3, 2}) {
		Global.gfx_lights_shadows = level;
		maps.update_cab(nullptr, nullptr, {}, frame);
		run(std::format("level {}", level), lights, 2 + 12 / (1 << level));
	}
	lights[4].position.x = 30.005;
	run("one moved a little", lights);
	lights[4].position.x = 30.1;
	run("one moved", lights, 2);
	std::swap(lights[5], lights[6]);
	run("another in the place of one", lights, 3);
	run("the scene changed", lights, 3, 2);
	Global.flashlight = true;
	lights.push_back(flashlight({1.0, 1.7, 0.0}));
	run("the flashlight on, all made anew", lights, 4, 2);
	lights.back().position.z = -1.0;
	run("the flashlight carried on", lights, 2, 2);
	lights.pop_back();
	Global.flashlight = false;
	run("the flashlight off, its map kept", lights, 2, 2);
	simulation::Vehicles.sequence().clear();
	run("no vehicles", lights, 2, 2);
	maps.reset_lamps();
	run("forgotten", lights, 3, 2);
	Global.gfx_lights_shadows = 3; // of the lamps, only the maps of the cab go by the level they were made for
	maps.update_cab(nullptr, nullptr, {}, frame);
	run("level 3, two sceneries in a frame", lights, 2, 3);
	Global.gfx_lights_shadows_vehicles_range = 0.f;
	simulation::Vehicles.sequence() = {&close.object()};
	run("vehicles cast no shadows", lights, 1, 3);
	Global.gfx_lights_shadows_lamps_size = 1024;
	maps.memory = false;
	run("no room for the maps", lights, 2, 3);
	text += std::format("the setting: {}\n", Global.gfx_lights_shadows_lamps);
	maps.memory = true;
	Global.gfx_lights_shadows_lamps = 4;
	run("four of them", lights, 2, 3);
	Global.gfx_lights_shadows = 0;
	run("no shadows", lights, 1, 3);
	simulation::Vehicles.sequence().clear();
	test::check_golden_text("localshadows/lamps", text);
}

TEST_CASE("local shadows: a lamp back within reach has its shadow at once where its map wasn't let go of") {
	settings const defaults;
	noted_maps maps;
	maps.kept = true;
	std::vector const lights{lamp(1, {8.0, 5.0, 0.0})};
	lamp_frame(maps, {}, lights, 1000);
	REQUIRE(maps.slot(0).scenery);
	auto const seen{maps.slot(0).wantedframe};
	lamp_frame(maps, {}, {}, seen + 301);
	CHECK(maps.slot(0).scenery);
	maps.calls.clear();
	maps.update_lamps(lights, {0.0, 2.0, 0.0}, 1, seen + 302);
	CHECK(maps.calls.find("lamp cubes") == std::string::npos);
}

TEST_CASE("local shadows: the maps of the lamps nobody needs for a while are let go of, and drawn again when they're needed") {
	settings const defaults;
	stand_in close{{10.0, 0.0, 5.0}};
	simulation::Vehicles.sequence() = {&close.object()};
	noted_maps maps;
	// the setting is two lamps: the cubes 0 and 1 hold the scenery, 2 and 3 the copies with the vehicles
	std::vector const lights{lamp(1, {8.0, 5.0, 0.0}), lamp(2, {-60.0, 5.0, 0.0})};
	auto const frame = [&](std::vector<local_lights::light> const &Lights, unsigned int const Frame) {
		maps.freed.clear();
		lamp_frame(maps, {}, Lights, Frame);
	};
	frame(lights, 1000);
	frame(lights, 1001);
	REQUIRE(maps.slot(0).scenery);
	REQUIRE(maps.slot(1).scenery);
	REQUIRE(maps.slot(0).vehicles);
	// the copy of the lamp without vehicles isn't needed, those in use stay
	CHECK(maps.freed == std::set{3});

	// the vehicle gone, its copy stays a while
	simulation::Vehicles.sequence().clear();
	auto const drawn{maps.slot(0).vehiclesframe};
	frame(lights, 1002);
	frame(lights, drawn + 300);
	CHECK_FALSE(maps.freed.contains(2));
	frame(lights, drawn + 301);
	CHECK(maps.freed == std::set{2, 3});
	CHECK(maps.slot(0).scenery);

	// the lamps out of reach too, and they start anew once they're back
	auto const seen{maps.slot(0).wantedframe};
	frame({}, seen + 300);
	CHECK_FALSE(maps.freed.contains(0));
	CHECK(maps.slot(0).scenery);
	frame({}, seen + 301);
	CHECK(maps.freed == std::set{0, 1, 2, 3});
	CHECK_FALSE(maps.slot(0).scenery);
	maps.calls.clear();
	maps.update_lamps(lights, {0.0, 2.0, 0.0}, 1, seen + 302);
	CHECK(maps.scenery_wanted(0));
}

TEST_CASE("local shadows: a vehicle taken off the road casts no shadow in the light of the lamps") {
	settings const defaults;
	stand_in car{{10.0, 0.0, 5.0}};
	simulation::Vehicles.sequence() = {&car.object()};
	noted_maps maps;
	CHECK(maps.lamp_vehicles({0.0, 2.0, 0.0}).size() == 1);
	car.object().bEnabled = false;
	CHECK(maps.lamp_vehicles({0.0, 2.0, 0.0}).empty());
	simulation::Vehicles.sequence().clear();
}

TEST_CASE("local shadows: the headlights which matter most get the maps") {
	settings const defaults;
	stand_in loco{{0.0, 0.0, -30.0}};
	stand_in second{{4.0, 0.0, -100.0}};
	stand_in third{{-4.0, 0.0, -60.0}};
	noted_maps maps;
	std::string text;
	opengl_camera camera;
	camera.position() = {0.0, 2.0, 0.0};
	auto const looking = [&camera](glm::dvec3 const &Towards) {
		camera.projection() = glm::perspective(glm::radians(60.f), 1.5f, 0.1f, 1000.f);
		camera.modelview() = glm::mat4{glm::lookAt(camera.position(), camera.position() + Towards, glm::dvec3{0.0, 1.0, 0.0})};
		camera.update_frustum();
	};
	looking({0.0, 0.0, -1.0});
	light_array lights;
	glm::vec3 const ahead{0.f, 0.f, 1.f};
	lights.data = {headlight(loco.object(), 0, {0.0, 2.0, -25.0}, ahead, 1.f),    headlight(loco.object(), 1, {0.0, 2.0, -35.0}, -ahead, 0.f),  headlight(second.object(), 0, {4.0, 2.0, -95.0}, ahead, 3.f),
	               headlight(second.object(), 1, {4.0, 2.0, -105.0}, -ahead, 0.1f), headlight(third.object(), 0, {-4.0, 2.0, -55.0}, ahead, 0.5f), headlight(third.object(), 1, {-4.0, 2.0, -900.0}, -ahead, 5.f)};
	unsigned int frame{1000};
	auto const run = [&](std::string const &What, bool const Moved, int const Frames = 1) {
		for (int i = 0; i < Frames; ++i) {
			text += headlight_frame(maps, What, lights, camera, frame++, Moved);
		}
	};

	run("standing", false, 6);
	run("moving, level not known yet", true, 3);
	maps.update_cab(nullptr, nullptr, {}, frame);
	run("standing, level 2", false, 5);
	run("moving, level 2", true, 3);
	lights.data[4].intensity = 50.f;
	run("a third set brighter", false, 2);
	lights.data[4].intensity = 0.f;
	run("and off", false, 2);
	looking({1.0, 0.0, 0.0});
	run("looking aside", false);
	looking({0.0, 0.0, 1.0});
	run("looking back", false);
	looking({0.0, 0.0, -1.0});
	Global.fLuminance = 1.0;
	run("by day", false);
	Global.fLuminance = 0.1;
	maps.reset_headlights();
	run("forgotten", false, 2);
	Global.gfx_lights_shadows = 3;
	Global.gfx_lights_shadows_headlights = 9;
	maps.update_cab(nullptr, nullptr, {}, frame);
	run("level 3, as many as there may be", false, 3);
	maps.add_drawcalls(100, 200);
	text += maps.told();
	Global.gfx_lights_headlights = false;
	run("the beams off", false);
	Global.gfx_lights_headlights = true;
	Global.gfx_lights_shadows = 1;
	maps.memory = false;
	run("level 1, no room for the maps", false, 2);
	text += std::format("the setting: {}\n", Global.gfx_lights_shadows_headlights);
	test::check_golden_text("localshadows/headlights", text);
}

TEST_CASE("local shadows: no cab casts shadows without a train driven from the inside") {
	test::setting const inside{FreeFlyModeFlag, false};
	test::setting const drawn{Global.render_cab, true};
	CHECK(local_shadows::shadow_cab() == nullptr);
	FreeFlyModeFlag = true;
	CHECK(local_shadows::shadow_cab() == nullptr);
}
