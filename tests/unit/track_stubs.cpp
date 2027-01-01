// stand-ins for the parts of the engine which the tracks reach for (world/Track.cpp and the sources linked with it, see
// CMakeLists.txt), so test_track_text.cpp can read a track from its text and write it back with the game's own TTrack::Load()
// and export_as_text(), with no scene. what reading and writing a track does use works: the log, the materials kept by their
// names (unit_tests_material_renderer()). the rest is the simulation of a scene the tests don't make: the events, the vehicles
// on the tracks, the regions, the geometry of the rails. it's never reached by reading or writing a track, and a test which
// strays into it stops with the name of what it reached, rather than passing on a stand-in which does nothing

#include "stdafx.h"
#include "scene_renderer.h"
#include "vehicle.h"
#include "utilities/Globals.h"
#include "world/Track.h"
#include "editor/editorTrack.hpp"
#include "world/TrackRails.h"
#include "world/TrackSleepers.h"
#include "world/SunkenTrackRoads.h"
#include "vehicle/dynamic/sceneryground.h"
#include "world/TrackBlend.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "environment/liveweather.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "vehicle/DynObj.h"
#include "vehicle/Driver.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "tools/package/packageevents.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationstateserializer.h"
#include "rendering/renderer.h"
#include "input/messaging.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/translation.h"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace {

[[noreturn]] void absent(char const *What) {
	std::cerr << "unit tests: " << What << " isn't a part of the tests, see tests/unit/track_stubs.cpp\n";
	std::abort();
}

} // namespace

// as vehicle.cpp of the unit tests has it, whose vehicles these tests do without
void test::reseed_random() {
	Global.random_engine.seed(1);
	Global.local_random_engine.seed(1);
}

// for the tests: puts a renderer in place which keeps the materials by their names, as they're given (the game's material manager
// reads the files and names them after where it found them), and draws nothing (true), or takes it away (false)
void unit_tests_material_renderer(bool const Enabled) {
	GfxRenderer = Enabled ? std::make_unique<test::scene_renderer>() : nullptr;
}

// the renderer -----------------------------------------------------------------------------------------------------------

std::unique_ptr<gfx_renderer> GfxRenderer; // NOSONAR the engine's extern global, rendering/renderer.h

// the key function of the class for GCC and Clang, which put its vtable where it's defined
auto gfx_renderer::Terrain_Material(material_handle const, std::vector<gfx::terrain_layer> const &, int const, std::uint8_t const *, glm::vec3 const &, int const, std::uint8_t const *) -> material_handle { // NOSONAR signature from rendering/renderer.h
	absent("gfx_renderer::Terrain_Material");
}

// the translations: the English messages back as they are ----------------------------------------------------------------

locale &Translations() {
	static locale translations;
	return translations;
}

const char *locale::lookup_n(const char *singular, const char *plural, long long n) { return n == 1 ? singular : plural; } // NOSONAR signature from utilities/translation.h

// the timer, utilities/Timer.cpp: the rest of it is stood in by engine_stubs.cpp ----------------------------------------

// no time goes by in the tests, as with the timer of the game never updated (the animations of the switches stand)
double Timer::GetDeltaTime() { // NOSONAR signature from utilities/Timer.h
	return 0.0;
}

double Timer::GetTime() { // NOSONAR signature from utilities/Timer.h
	return 0.0;
}

// the log --------------------------------------------------------------------------------------------------------------

// what eu07-package's check of an event statement reads of the log (engine_stubs.cpp): the package tool isn't a part of these tests
void package_tool::NoteLogLine(std::string_view, bool) { /* nobody reads it here */ }

void Error(std::string const &asMessage, bool const) { // NOSONAR signature from utilities/Logs.h
	ErrorLog(asMessage);
}

// the simulation of the scene ------------------------------------------------------------------------------------------

namespace simulation {

event_manager Events; // NOSONAR the engine's extern global, simulation/simulation.h
memory_table Memory; // NOSONAR the engine's extern global, simulation/simulation.h
path_table Paths; // NOSONAR the engine's extern global, simulation/simulation.h
instance_table Instances; // NOSONAR the engine's extern global, simulation/simulation.h
scene::basic_region *Region{nullptr}; // NOSONAR the engine's extern global, simulation/simulation.h
state_manager::state_manager() = default;
state_manager::~state_manager() = default;
state_manager State; // NOSONAR the engine's extern global, simulation/simulation.h
world_environment Environment; // NOSONAR the engine's extern global, simulation/simulationenvironment.h
bool is_ready{false}; // NOSONAR the engine's extern global, simulation/simulation.h

void state_manager::report_run_through(TTrack const &, TDynamicObject const &, double) const { absent("state_manager::report_run_through"); }

} // namespace simulation

event_manager::~event_manager() = default; // the tests put no events in it

// the parts of the environment the snow on the tracks lies in: made without a sky, sounds or a fetch of the weather
CSkyDome::CSkyDome(int const Tesselation) : m_tesselation(Tesselation) {}
CSkyDome::~CSkyDome() = default;
basic_precipitation::~basic_precipitation() = default;
sound_source::sound_source(sound_placement const, float const) {}
sound_source::~sound_source() = default;
live_weather::~live_weather() = default;

basic_event *event_manager::FindEvent(std::string const &) { absent("event_manager::FindEvent"); }
bool event_manager::AddToQuery(basic_event *, TDynamicObject const *, double) { absent("event_manager::AddToQuery"); }

namespace scene {

node_layers Layers; // NOSONAR the engine's extern global, scene/scenelayers.h

// the parser tells of the include directives it goes through; nobody keeps them here
layer_handle node_layers::open(std::string const &, include_site) { return null_handle; } // NOSONAR signature from scene/scenelayers.h
layer_handle node_layers::close() { return null_handle; } // NOSONAR signature from scene/scenelayers.h
void node_layers::instance_begin(std::string const &, source_span const &) { /* nobody keeps them here */ } // NOSONAR signature from scene/scenelayers.h

bool basic_cell::RaTrackAnimAdd(TTrack *) { absent("basic_cell::RaTrackAnimAdd"); }
void basic_cell::insert(TTrack *) { absent("basic_cell::insert"); }
void basic_cell::register_end(TTrack *) { absent("basic_cell::register_end"); }
void basic_cell::unregister_end(TTrack *) { absent("basic_cell::unregister_end"); }
void basic_section::note_radius(float) { absent("basic_section::note_radius"); }
basic_cell &basic_section::cell(glm::dvec3 const &, glm::ivec2 const &) { absent("basic_section::cell"); }
bool basic_region::point_inside(glm::dvec3 const &) const { absent("basic_region::point_inside"); }
basic_section &basic_region::section(glm::dvec3 const &) { absent("basic_region::section"); }
std::tuple<TTrack *, int> basic_region::find_path(glm::dvec3 const &, TTrack const *) { absent("basic_region::find_path"); }
void basic_region::note_outside(void const *, std::string const &, glm::dvec3 const &) { absent("basic_region::note_outside"); }
void basic_region::TrackJoin(TTrack *) { absent("basic_region::TrackJoin"); }
void basic_region::sections(glm::dvec3 const &, float const, std::vector<basic_section *> &) const { absent("basic_region::sections"); }

} // namespace scene

void multiplayer::WyslijString(std::string_view, int) { absent("multiplayer::WyslijString"); }

// the vehicles and the models ------------------------------------------------------------------------------------------

void TDynamicObject::Move(double) { absent("TDynamicObject::Move"); }
double TDynamicObject::GetVelocity() const { absent("TDynamicObject::GetVelocity"); }
void TDynamicObject::RenderSounds() { absent("TDynamicObject::RenderSounds"); }
void TDynamicObject::RadioStop() { absent("TDynamicObject::RadioStop"); }
void TDynamicObject::OverheadTrack(float) { absent("TDynamicObject::OverheadTrack"); }
std::string const &TController::TrainName() const { absent("TController::TrainName"); }
bool TController::PutCommand(std::string, double, double, glm::dvec3 const *, TStopReason) { absent("TController::PutCommand"); }
std::shared_ptr<TAnimContainer> TAnimModel::GetContainer(std::string const &) { absent("TAnimModel::GetContainer"); }
void TAnimContainer::EventAssign(basic_event *) { absent("TAnimContainer::EventAssign"); }
part_motion TAnimContainer::Motion() const { absent("TAnimContainer::Motion"); }
TModel3d *TModelsManager::GetModel(std::string const &, bool const, bool const, int, bool const) { absent("TModelsManager::GetModel"); }

// the buckling of the rails by the heat, world/TrackBuckle.cpp: the tests read the tracks with it off (Global.track_buckling)

track_buckle::shape TTrack::resolve_buckle(track_buckle::declared const &, std::uint32_t const) const { absent("TTrack::resolve_buckle"); }
void TTrack::buckle_pass_enter(TDynamicObject const &) { absent("TTrack::buckle_pass_enter"); }
void TTrack::buckle_pass_leave() { absent("TTrack::buckle_pass_leave"); }
double track_buckle::rail_temperature_now() { absent("track_buckle::rail_temperature_now"); }

// the geometry of the rails and the sleepers, world/Rail*.cpp and world/Sleeper*.cpp ------------------------------------

namespace track_rails {

// what's kept of the rails around: nothing, with no rails laid
void forget() { /* nothing kept */ }
rail_size measure_rail(gfx::vertex_array const &) { absent("track_rails::measure_rail"); }
int blade_steps(TTrack const &, int const) { absent("track_rails::blade_steps"); }
bool cut_rails(TTrack const &) { absent("track_rails::cut_rails"); }
double blade_length(TTrack const &, int const) { absent("track_rails::blade_length"); }
TTrack const *runon_track(TTrack const &, int const) { absent("track_rails::runon_track"); }
double blade_runon(TTrack const &, int const) { absent("track_rails::blade_runon"); }
material_handle cut_material(material_handle const) { absent("track_rails::cut_material"); }
void cap_loft(gfx::vertex_array const &, std::size_t const, bool const, bool const, gfx::vertex_array &) { absent("track_rails::cap_loft"); }
gfx::userdata_array worn_userdata(std::size_t const, bool const) { absent("track_rails::worn_userdata"); }
void cut_faces(gfx::vertex_array const &, std::size_t const, bool const, bool const, gfx::geometrybank_handle const &, TTrack::geometryhandle_sequence &, bool const) { absent("track_rails::cut_faces"); }
reused_chunks::reused_chunks(chunk_pool *) { absent("track_rails::reused_chunks"); }
reused_chunks::~reused_chunks() = default;
gfx::geometry_handle insert_chunk(gfx::vertex_array &, gfx::userdata_array &, gfx::geometrybank_handle const &, int const) { absent("track_rails::insert_chunk"); }

} // namespace track_rails

track_rails::switch_blade const &TTrack::blade(int const) const { absent("TTrack::blade"); }
double TTrack::blades_throw() const { absent("TTrack::blades_throw"); }
std::vector<track_rails::rail_crossing> TTrack::rail_crossings(bool const) const { absent("TTrack::rail_crossings"); }
track_rails::rail_layout TTrack::plan_rails(bool const, bool const) { absent("TTrack::plan_rails"); }
TTrack::rail_drawing TTrack::make_rail_drawing(gfx::geometrybank_handle const &) const { absent("TTrack::make_rail_drawing"); }
bool TTrack::lay_rail(track_rails::rail_layout const &, rail_drawing const &, gfx::vertex_array const &, track_rails::rail_course const &, geometryhandle_sequence &, geometryhandle_sequence &) { absent("TTrack::lay_rail"); }

std::vector<track_bed::ClearZone> RoadsOver(TTrack const &) { absent("RoadsOver"); }

namespace vehicle_dynamic {

std::vector<derail_motion::mesh_ground::triangle> SceneryGround(glm::dvec2 const &, glm::dvec2 const &) { absent("SceneryGround"); }

} // namespace vehicle_dynamic

namespace track_sleepers {

bool lays(TTrack const &) { absent("track_sleepers::lays"); }
double bed_lowering(TTrack const &) { absent("track_sleepers::bed_lowering"); }
void unsettle_around(TTrack const &) { absent("track_sleepers::unsettle_around"); }
double blade_rise(TTrack const &) { absent("track_sleepers::blade_rise"); }
void forget_rails(TTrack const &) { absent("track_sleepers::forget_rails"); }
void settle_background() { absent("track_sleepers::settle_background"); }

} // namespace track_sleepers

// the blending of the textures at the joints, world/TrackBlend.cpp: the tests make no geometry, so nothing is weighed
namespace track_blend {

blending const *weighed() { absent("track_blend::weighed"); }

blending setup(TTrack const &, kind const) { absent("track_blend::setup"); }
joined_ballast ballast_at(TTrack const &, int const) { absent("track_blend::ballast_at"); }
weighing::weighing(blending const *) {}
weighing::~weighing() = default;

} // namespace track_blend

// the track editor, editor/editorTrack.cpp: the tests take the rolls of the joints of editor/editorTrackShape.cpp alone ----------------

editor_track::point_ref editor_track::end_of(point_ref const &) { absent("editor_track::end_of"); }
glm::dvec3 editor_track::point_position(TTrack const &, point_ref const &) { absent("editor_track::point_position"); }
bool editor_track::is_connected(TTrack const &, point_ref const &) { absent("editor_track::is_connected"); }
bool editor_track::is_supported(TTrack const &) { absent("editor_track::is_supported"); }
std::vector<std::pair<TTrack *, editor_track::point_ref>> editor_track::connected_points(TTrack const &, glm::dvec3 const &) { absent("editor_track::connected_points"); }
editor_track::state editor_track::capture(TTrack const &) { absent("editor_track::capture"); }
