#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"
#include "light_stubs.h"
#include "scenery_stubs.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/common/arcflicker.h"
#include "rendering/common/locallights.h"
#include "rendering/geometrybank.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

// the lights gathered around the camera for a frame (rendering/common/locallights.cpp): of the lamps of the scenery, the light points
// and the compartments of the vehicles, the cab, the flashlight and the arcs, in the order they go to the renderer. the lights whole
// and what was done to the models on the way go into the texts in data/locallights

// the vehicle of a train, which only the game sets
template <auto Member_> struct train_vehicle {
	friend TDynamicObject *&vehicle_of(TTrain &Train) { return Train.*Member_; } // NOSONAR(cpp:S995) the member is given out to be changed
};
TDynamicObject *&vehicle_of(TTrain &Train);
template struct train_vehicle<&TTrain::DynamicObject>;

namespace {

std::string text_of(glm::vec3 const &Vector) { return "( " + test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z) + " )"; }
std::string text_of(glm::dvec3 const &Vector) { return "( " + test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z) + " )"; }

// a bank keeping nothing on a gpu
class cpu_bank final : public gfx::geometry_bank {
	void create_(gfx::geometry_handle const &) override { /* nothing to create */ }
	void replace_(gfx::geometry_handle const &) override { /* nothing to replace */ }
	auto draw_(gfx::geometry_handle const &, gfx::stream_units const &, unsigned int const) -> std::size_t override { return 0; }
	void release_() override { /* nothing to release */ }
};

// a night with the lamps lit, the vehicles, the instances and the models of a scene
class night {
  public:
	night() { m_bank = m_geometry.register_bank(std::make_unique<cpu_bank>()); }
	~night() {
		simulation::Vehicles.sequence().clear();
		simulation::Train = nullptr;
		test::catenary_arcs().clear();
		test::light_calls().clear();
		for (auto const &vehicle : m_vehicles) {
			std::destroy_at(&vehicle->object().mdAttachments);
			std::destroy_at(&vehicle->object().Sections);
		}
	}
	night(night const &) = delete;
	night &operator=(night const &) = delete;

	TSubModel &submodel(std::string const &Name, int const Type, glm::vec3 const &At = {}, TSubModel *Child = nullptr, TSubModel *Next = nullptr) {
		auto &made{*m_submodels.emplace_back(std::make_unique<TSubModel>())};
		auto &matrix{*m_matrices.emplace_back(std::make_unique<float4x4>())};
		matrix.Identity();
		matrix(3)[0] = At.x;
		matrix(3)[1] = At.y;
		matrix(3)[2] = At.z;
		made.pName = Name;
		made.eType = Type;
		made.iFlags = 0x4000;
		made.fMatrix = &matrix;
		made.fSquareMinDist = 0.f;
		made.fSquareMaxDist = 1.0e6f;
		made.f4Diffuse = glm::vec4{1.f, 0.8f, 0.5f, 1.f};
		made.f4Emision = glm::vec4{0.f, 0.f, 0.f, Type == TP_FREESPOTLIGHT ? 1.f : 0.f};
		made.fLight = 0.7f;
		made.Child = Child;
		made.Next = Next;
		m_names.try_emplace(&made, Name);
		return made;
	}
	// a submodel of a box of the size
	TSubModel &box(std::string const &Name, glm::vec3 const &At, glm::vec3 const &Half, TSubModel *Child = nullptr, TSubModel *Next = nullptr) {
		auto &made{submodel(Name, GL_TRIANGLES, At, Child, Next)};
		gfx::vertex_array vertices{gfx::basic_vertex{-Half, {}, {}}, gfx::basic_vertex{Half, {}, {}}, gfx::basic_vertex{glm::vec3{Half.x, -Half.y, 0.f}, {}, {}}};
		gfx::userdata_array userdata;
		made.m_geometry.handle = m_geometry.create_chunk(vertices, userdata, m_bank, GL_TRIANGLES);
		return made;
	}
	TModel3d &model(TSubModel &Root) {
		auto &made{*m_models.emplace_back(std::make_unique<TModel3d>())};
		made.Root = &Root;
		return made;
	}
	TModel3d &lamp(std::string const &Name, float const Power = 1.f) {
		auto &light{submodel(Name, TP_FREESPOTLIGHT, {0.f, 4.f, 0.f})};
		light.fHotspotPower = Power;
		// shining down: the -z axis of the submodel to -y
		(*light.fMatrix)(1)[1] = 0.f;
		(*light.fMatrix)(1)[2] = -1.f;
		(*light.fMatrix)(2)[1] = 1.f;
		(*light.fMatrix)(2)[2] = 0.f;
		return model(light);
	}
	TDynamicObject &vehicle(std::string const &Name, glm::dvec3 const &At) {
		auto &object{m_vehicles.emplace_back(std::make_unique<stand_in>())->object()};
		std::construct_at(&object.mdAttachments);
		std::construct_at(&object.Sections);
		object.bEnabled = true;
		object.vPosition = At;
		object.mMatrix = glm::rotate(glm::dmat4{1.0}, 0.5, glm::dvec3{0.0, 1.0, 0.0});
		object.InteriorLight = {0.9f, 0.8f, 0.6f};
		simulation::Vehicles.sequence().push_back(&object);
		m_names.try_emplace(&object, Name);
		return object;
	}
	// the inside of low detail of a vehicle, with the sections lit
	void inside(TDynamicObject &Vehicle, TSubModel &First, float const Level = 1.f) {
		Vehicle.mdLowPolyInt = &model(submodel("inside", TP_ROTATOR, {0.f, 1.f, 0.f}, &First));
		for (auto *section = &First; section != nullptr; section = section->Next) {
			Vehicle.Sections.emplace_back(section, nullptr, 0, Level);
		}
	}
	TAnimModel &instance(std::string const &Name, TModel3d &Model, glm::dvec3 const &At) {
		scene::node_data data;
		data.name = Name;
		auto &made{*m_instances.emplace_back(std::make_unique<TAnimModel>(data))};
		made.location(At);
		made.pModel = &Model;
		made.m_rangesquaredmin = 0.0;
		made.m_rangesquaredmax = 1.0e6;
		m_names.try_emplace(&made, Name);
		auto &cell{region().section(At).cell(At)};
		cell.m_active = true;
		cell.m_area.center = At;
		cell.m_area.radius = 200.f;
		cell.m_instancetranslucent.push_back(&made);
		return made;
	}
	scene::basic_region &region() { return *simulation::Region; }
	void drive(TDynamicObject &Vehicle) {
		vehicle_of(*std::bit_cast<TTrain *>(m_train.data())) = &Vehicle;
		simulation::Train = std::bit_cast<TTrain *>(m_train.data());
	}

	// the lights gathered in the next frame, seen from the camera
	std::string gathered(std::string const &What, glm::dvec3 const &Camera = {}) {
		m_lights.gather(Camera, region(), m_geometry, ++m_frame);
		std::string text{"==== " + What + "\n"};
		for (auto const &call : test::light_calls()) {
			text += call + "\n";
		}
		test::light_calls().clear();
		for (auto const &light : m_lights.lights()) {
			text += written(light);
		}
		for (auto const &light : m_lights.cab_lights()) {
			text += "in the cab at " + text_of(light.local) + " " + written(light.source);
		}
		auto const info{m_lights.info()};
		return text + info.substr(0, info.find(", placed")) + "\n";
	}
	gfx::local_lights &lights() { return m_lights; }
	// the middle of the box of the cab model
	glm::vec3 cab_middle(TModel3d const &Cab) {
		glm::vec3 middle{0.f};
		glm::vec3 extent{0.f};
		REQUIRE(m_lights.cab_bounds(&Cab, m_geometry, middle, extent));
		return middle;
	}

  private:
	// a zeroed block the size of the vehicle, of which only what the test sets and the lists are read
	struct stand_in {
		std::vector<std::byte> bytes{std::vector<std::byte>(sizeof(TDynamicObject))};
		TDynamicObject &object() { return *std::bit_cast<TDynamicObject *>(bytes.data()); }
	};

	std::string name_of(void const *Thing) const { // NOSONAR(cpp:S5008) the type of owner and part of local_lights::light
		if (Thing == nullptr) {
			return "none";
		}
		auto const lookup{m_names.find(Thing)};
		return lookup != m_names.end() ? "[" + lookup->second + "]" : "another";
	}
	std::string written(gfx::local_lights::light const &Light) const {
		return std::format("light {} to {} color {} cone {} {} range {} radius {} soft {:d} shadows {:d} {:d} of {} {}\n", text_of(Light.position), text_of(Light.direction), color_of(Light),
		                   test::number(Light.cos_outer), test::number(Light.cos_inner), test::number(Light.range), test::number(Light.radius), Light.soft_falloff, Light.cast_shadows, Light.shade_self,
		                   name_of(Light.owner), name_of(Light.part));
	}
	// an arc at a pantograph flickers by the address of its vehicle, so its colour is checked rather than written
	std::string color_of(gfx::local_lights::light const &Light) const {
		for (auto *vehicle : simulation::Vehicles.sequence()) {
			for (auto index{0}; vehicle->pants != nullptr && index < vehicle->iAnimType[ANIM_PANTS]; ++index) {
				auto const *pantograph{vehicle->pants[index].fParamPants};
				if (pantograph == nullptr || pantograph->arc_position != Light.position) {
					continue;
				}
				auto const flicker{gfx::arc_flicker(reinterpret_cast<std::uintptr_t>(vehicle), index, test::simulation_time())};
				CHECK(Light.color == glm::vec3{0.70f, 0.82f, 1.00f} * (60.f * Global.physics_weather.arc_brightness * pantograph->arc * flicker));
				return "flickering";
			}
		}
		return text_of(Light.color);
	}

	test::scenery_scope m_scenery;
	test::setting<double> m_luminance{Global.fLuminance, 0.1};
	test::setting<bool> m_clustered{Global.gfx_lights_clustered, true};
	gfx::geometrybank_manager m_geometry;
	gfx::geometrybank_handle m_bank;
	std::vector<std::unique_ptr<TSubModel>> m_submodels;
	std::vector<std::unique_ptr<float4x4>> m_matrices;
	std::vector<std::unique_ptr<TModel3d>> m_models;
	std::vector<std::unique_ptr<TAnimModel>> m_instances;
	std::vector<std::unique_ptr<stand_in>> m_vehicles;
	std::vector<std::byte> m_train{std::vector<std::byte>(sizeof(TTrain))};
	std::map<void const *, std::string> m_names;
	gfx::local_lights m_lights;
	unsigned int m_frame{0};
};

// pantographs of a vehicle: how strong the arc of each is and where, none for a strength below 0
class pantographs {
  public:
	pantographs(TDynamicObject &Vehicle, std::vector<std::pair<float, glm::dvec3>> const &Arcs) : m_parts(Arcs.size() * sizeof(TAnim)) {
		Vehicle.pants = std::bit_cast<TAnim *>(m_parts.data());
		Vehicle.iAnimType[ANIM_PANTS] = static_cast<int>(Arcs.size());
		for (std::size_t i = 0; i < Arcs.size(); ++i) {
			if (Arcs[i].first < 0.f) {
				continue;
			}
			auto &data{*m_data.emplace_back(std::make_unique<std::vector<std::byte>>(sizeof(TAnimPant)))};
			auto *pantograph{std::bit_cast<TAnimPant *>(data.data())};
			pantograph->arc = Arcs[i].first;
			pantograph->arc_position = Arcs[i].second;
			Vehicle.pants[i].fParamPants = pantograph;
		}
	}

  private:
	std::vector<std::byte> m_parts;
	std::vector<std::unique_ptr<std::vector<std::byte>>> m_data;
};

} // namespace

TEST_CASE("local lights: the lamps of the scenery and the flashlight") {
	std::string text;
	{
		night scene;
		text += scene.gathered("nothing around");
		auto &lamp{scene.instance("lamp", scene.lamp("bulb"), {30.0, 1.0, 10.0})};
		scene.instance("far lamp", scene.lamp("far bulb", 2.f), {350.0, 0.0, 10.0});
		scene.instance("post", scene.model(scene.box("pole", {}, {1.f, 1.f, 1.f})), {5.0, 0.0, 5.0});
		text += scene.gathered("a lamp");
		{
			test::setting const range{Global.gfx_lights_lamps_range, 600.f};
			text += scene.gathered("the lamps from farther");
		}
		{
			test::setting const range{Global.gfx_lights_range, 0.f};
			test::setting const lamps{Global.gfx_lights_lamps_range, 600.f};
			text += scene.gathered("no range");
		}
		{
			test::setting const off{Global.gfx_lights_scenery, false};
			text += scene.gathered("without the lamps");
		}
		{
			test::setting const off{Global.gfx_lights_clustered, false};
			test::setting const flashlight{Global.flashlight, true};
			text += scene.gathered("without the clusters");
		}
		for (auto const luminance : {0.325, 0.5, 1.0}) {
			test::setting const day{Global.fLuminance, luminance};
			text += scene.gathered("luminance " + test::number(luminance));
		}
		{
			test::setting const flashlight{Global.flashlight, true};
			test::setting const position{Global.pCamera.Pos, glm::dvec3{1.0, 2.0, 3.0}};
			test::setting const angle{Global.pCamera.Angle, decltype(Global.pCamera.Angle){0.2f, 0.7f, 0.f}};
			text += scene.gathered("the flashlight", {1.0, 2.0, 3.0});
			test::setting const day{Global.fLuminance, 1.0};
			text += scene.gathered("the flashlight by day", {1.0, 2.0, 3.0});
		}
		// a model which gets its light in the place of another is seen once the lists of the cells are made anew: in the editor, and in
		// the first frame after it
		auto &cell{scene.region().section(lamp.location()).cell(lamp.location())};
		auto *other{cell.m_instancetranslucent.back()};
		auto *shown{cell.m_instancetranslucent.front()};
		cell.m_instancetranslucent.front() = other;
		text += scene.gathered("the lamp taken out of its place");
		{
			test::setting const editor{EditorModeFlag, true};
			text += scene.gathered("in the editor");
			cell.m_instancetranslucent.front() = shown;
			test::setting const day{Global.fLuminance, 1.0};
			text += scene.gathered("in the editor by day");
		}
		text += scene.gathered("after the editor");
		cell.m_instancetranslucent.front() = other;
		text += scene.gathered("and later");
		scene.lights().reset();
		text += scene.gathered("from the start");
	}
	test::check_golden_text("locallights/scenery", text);
}

TEST_CASE("local lights: the arcs of the catenary and of the pantographs") {
	std::string text;
	{
		night scene;
		test::catenary_arcs() = {{{10.0, 6.0, 0.0}, {0.55f, 0.65f, 1.f}, 0.8f}, {{20.0, 6.0, 0.0}, {0.55f, 0.65f, 1.f}, 0.00001f}, {{40.0, 6.0, 0.0}, {0.05f, 0.06f, 0.1f}, 0.1f}, {{500.0, 6.0, 0.0}, {0.55f, 0.65f, 1.f}, 1.f}};
		text += scene.gathered("arcs not asked for");
		test::setting const arcs{Global.CatenaryArcing, true};
		text += scene.gathered("arcs");
		{
			test::setting const day{Global.fLuminance, 1.0};
			text += scene.gathered("arcs by day");
		}
		{
			test::setting const range{Global.gfx_lights_range, 0.f};
			text += scene.gathered("arcs without a range");
		}
	}
	{
		night scene;
		test::setting const time{test::simulation_time(), 12.34};
		test::setting const vehicles{Global.gfx_lights_vehicles, false};
		test::setting const brightness{Global.physics_weather.arc_brightness, 5.f};
		auto &first{scene.vehicle("first", {20.0, 0.0, 0.0})};
		auto &second{scene.vehicle("second", {-90.0, 0.0, 0.0})};
		auto &distant{scene.vehicle("far", {400.0, 0.0, 0.0})};
		scene.vehicle("without any", {5.0, 0.0, 0.0});
		pantographs const offirst{first, {{0.9f, {21.0, 5.5, 0.0}}, {-1.f, {}}, {0.f, {23.0, 5.5, 0.0}}, {0.5f, {60.0, 5.5, 0.0}}}};
		pantographs const ofsecond{second, {{0.0001f, {-300.0, 5.5, 0.0}}}};
		pantographs const ofdistant{distant, {{1.f, {400.0, 5.5, 0.0}}}};
		{
			test::setting const arcs{Global.physics_weather.arcs, false};
			text += scene.gathered("arcs at the pantographs not asked for");
		}
		test::setting const arcs{Global.physics_weather.arcs, true};
		{
			test::setting const weak{Global.physics_weather.arc_brightness, 5.f};
			second.iAnimType[ANIM_PANTS] = 0;
			text += scene.gathered("arcs at the pantographs");
		}
		{
			test::setting const day{Global.fLuminance, 1.0};
			text += scene.gathered("arcs at the pantographs by day");
		}
		{
			test::setting const range{Global.gfx_lights_range, 0.f};
			text += scene.gathered("arcs at the pantographs without a range");
		}
	}
	test::check_golden_text("locallights/arcs", text);
}

TEST_CASE("local lights: the light points of the vehicles") {
	std::string text;
	night scene;
	auto &body{scene.lamp("headlight")};
	auto &attachment{scene.lamp("marker", 0.5f)};
	auto &dark{scene.model(scene.box("chimney", {}, {1.f, 2.f, 1.f}))};
	auto &inside{scene.lamp("reading lamp", 0.3f)};
	auto &full{scene.vehicle("full", {10.0, 0.5, 20.0})};
	full.mdModel = &body;
	full.mdAttachments = {&dark, nullptr, &attachment};
	full.mdLowPolyInt = &inside;
	full.btnOn = true;
	scene.vehicle("bare", {-10.0, 0.0, 0.0});
	auto &unlit{scene.vehicle("unlit", {-20.0, 0.0, 0.0})};
	unlit.mdModel = &dark;
	unlit.mdAttachments = {&dark};
	unlit.btnOn = true;
	auto &attached{scene.vehicle("attached", {0.0, 0.0, 50.0})};
	attached.mdAttachments = {&attachment};
	auto &body2{scene.vehicle("far", {0.0, 0.0, 400.0})};
	body2.mdModel = &body;
	text += scene.gathered("vehicles");
	{
		// gathered from farther than the vehicles light
		test::setting const range{Global.gfx_lights_lamps_range, 600.f};
		text += scene.gathered("the lamps from farther");
	}
	{
		test::setting const off{Global.gfx_lights_vehicles, false};
		text += scene.gathered("without the vehicles");
	}
	{
		test::setting const zoom{Global.ZoomFactor, 3.f};
		text += scene.gathered("zoomed", {1.0, 2.0, 3.0});
	}
	for (auto const luminance : {0.5, 1.0}) {
		test::setting const day{Global.fLuminance, luminance};
		text += scene.gathered("luminance " + test::number(luminance));
	}
	{
		test::setting const owner{Global.pCamera.m_owner, &full};
		text += scene.gathered("from the vehicle");
		test::setting const cab{Global.render_cab, false};
		text += scene.gathered("from the vehicle with its cab not drawn");
	}
	{
		test::setting const cab{Global.render_cab, false};
		text += scene.gathered("the cab not drawn");
	}
	{
		test::setting const range{Global.gfx_lights_range, 0.f};
		text += scene.gathered("no range");
	}
	test::check_golden_text("locallights/vehicles", text);
}

TEST_CASE("local lights: a vehicle taken off the road takes its lights with it") {
	night scene;
	auto &car{scene.vehicle("car", {10.0, 0.5, 20.0})};
	car.mdModel = &scene.lamp("headlight");
	car.btnOn = true;
	scene.gathered("on the road");
	REQUIRE_FALSE(scene.lights().lights().empty());
	// a despawn point leaves it in the table where it was, disabled, for a spawn point to put it on the road again
	car.bEnabled = false;
	scene.gathered("taken off");
	CHECK(scene.lights().lights().empty());
	car.bEnabled = true;
	scene.gathered("back on the road");
	CHECK_FALSE(scene.lights().lights().empty());
}

TEST_CASE("local lights: a vehicle taken off the track takes the arcs at its pantographs with it") {
	night scene;
	test::setting const lamps{Global.gfx_lights_vehicles, false};
	test::setting const arcs{Global.physics_weather.arcs, true};
	auto &loco{scene.vehicle("loco", {20.0, 0.0, 0.0})};
	pantographs const ofloco{loco, {{0.9f, {21.0, 5.5, 0.0}}}};
	scene.gathered("on the track");
	REQUIRE_FALSE(scene.lights().lights().empty());
	// a portal takes it away with the arc as it was
	loco.bEnabled = false;
	scene.gathered("taken off");
	CHECK(scene.lights().lights().empty());
}

TEST_CASE("local lights: a faint compartment light reaches no farther than its brightness carries") {
	night scene;
	auto &coach{scene.vehicle("coach", {12.0, 1.0, -8.0})};
	auto &little{scene.box("little", {0.f, 0.f, 1.f}, {0.1f, 0.2f, 0.3f})};
	auto &large{scene.box("large", {0.f, 0.f, -4.f}, {1.5f, 1.2f, 30.f}, nullptr, &little)};
	scene.inside(coach, large);
	test::setting const faint{Global.gfx_lights_compartment_intensity, 0.05f};
	scene.gathered("faint");
	auto const &lights{scene.lights().lights()};
	REQUIRE(lights.size() == 2);
	for (auto const &light : lights) {
		// where the light falls under the threshold of 0.01 with the square of the distance, here nearer than the least reach of 2 m
		auto const carried{std::sqrt(std::max({light.color.r, light.color.g, light.color.b}) / 0.01f)};
		REQUIRE(carried > 1.f);
		REQUIRE(carried < 2.f);
		CHECK(light.range == doctest::Approx(carried));
	}
}

TEST_CASE("local lights: the lit compartments") {
	std::string text;
	night scene;
	auto &coach{scene.vehicle("coach", {12.0, 1.0, -8.0})};
	auto &lamppart{scene.submodel("a lamp of its own", TP_FREESPOTLIGHT, {0.f, 1.f, 0.f})};
	lamppart.f4Emision.a = 0.f;
	auto &hidden{scene.box("hidden", {0.f, 0.f, 9.f}, {1.f, 1.f, 2.f})};
	hidden.iVisible = 0;
	auto &lit{scene.box("lit by its lamp", {0.f, 0.f, 6.f}, {1.f, 1.f, 2.f}, &lamppart, &hidden)};
	auto &daylit{scene.box("goes out at dusk", {0.f, 0.f, 3.f}, {1.f, 1.f, 2.f}, nullptr, &lit)};
	daylit.fLight = 0.05f;
	auto &empty{scene.submodel("empty", TP_ROTATOR, {0.f, 0.f, 2.f}, nullptr, &daylit)};
	auto &tiny{scene.box("cab after a compartment", {0.f, 0.f, 1.f}, {0.1f, 0.2f, 0.3f}, nullptr, &empty)};
	auto &large{scene.box("compartment", {0.f, 0.f, -4.f}, {1.5f, 1.2f, 30.f}, nullptr, &tiny)};
	auto &shortname{scene.box("cab", {0.f, 0.f, -5.f}, {1.f, 1.f, 1.f}, nullptr, &large)};
	auto &cab2{scene.box("cab2", {0.5f, 0.f, -9.f}, {1.f, 1.f, 1.5f}, nullptr, &shortname)};
	auto &cab1{scene.box("cab1", {-0.5f, 0.f, 9.f}, {1.f, 1.f, 1.f}, nullptr, &cab2)};
	scene.inside(coach, cab1);
	text += scene.gathered("compartments");
	coach.Sections[0].light_level = 0.4f;
	coach.Sections[1].light_level = 0.f;
	coach.Sections[3].light_level = -1.f;
	text += scene.gathered("some of them dimmed or out");
	{
		test::setting const off{Global.gfx_lights_compartment_intensity, 0.f};
		text += scene.gathered("no brightness");
	}
	{
		test::setting const bright{Global.gfx_lights_compartment_intensity, 50.f};
		text += scene.gathered("bright");
	}
	{
		test::setting const dim{Global.gfx_lights_compartment_intensity, 0.4f};
		test::setting const day{Global.fLuminance, 0.6};
		text += scene.gathered("dim at dusk");
	}
	// the cab the player is in has its lamp for a light of its own
	auto &other{scene.vehicle("other", {-12.0, 1.0, -8.0})};
	auto &othercab{scene.box("cab1", {0.f, 0.f, 4.f}, {1.f, 1.f, 1.f}, nullptr, &scene.box("saloon", {0.f, 0.f, 0.f}, {1.f, 1.f, 3.f}))};
	scene.inside(other, othercab);
	coach.mdKabina = &scene.model(scene.box("cab model", {0.f, 1.f, 9.f}, {1.f, 1.f, 1.f}));
	coach.bDisplayCab = true;
	coach.InteriorLightLevel = 0.75f;
	test::setting const inside{FreeFlyModeFlag, false};
	text += scene.gathered("no train");
	scene.drive(coach);
	text += scene.gathered("in the cab");
	coach.InteriorLightLevel = 0.f;
	text += scene.gathered("in the cab, its lamp out");
	coach.InteriorLightLevel = 0.75f;
	{
		test::setting const off{Global.gfx_lights_cab, false};
		text += scene.gathered("in the cab, its lamp not a light");
	}
	scene.gathered("the lamp of the cab left on");
	simulation::Train = nullptr;
	text += scene.gathered("out of the train");
	test::check_golden_text("locallights/compartments", text);
}

TEST_CASE("local lights: the bounds of the cab are kept while only the state of its submodels is set") {
	night scene;
	auto &desk{scene.box("desk", {1.f, 0.f, 0.f}, {0.5f, 0.5f, 0.5f})};
	auto &cab{scene.model(desk)};
	CHECK(scene.cab_middle(cab).x == doctest::Approx(1.f));
	// moved with only the state said to be set, so the box shows whether it was worked out again
	(*desk.fMatrix)(3)[0] = 5.f;
	auto const version{cab.state_version()};
	cab.StateSet();
	CHECK(cab.state_version() != version);
	CHECK(scene.cab_middle(cab).x == doctest::Approx(1.f));
	// the submodels changed, as the editor does it
	cab.state_changed();
	CHECK(scene.cab_middle(cab).x == doctest::Approx(5.f));
}
