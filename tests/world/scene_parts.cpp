// stand-ins for what the scene (scene/scene.cpp) holds beside the shapes the tests put there, and asks of the rest of the engine:
// the tracks and the wires it draws, the launchers of the events, the sounds, the map, the grass

#include "stdafx.h"
#include "engine.h"

#include "audio/sound.h"
#include "input/command.h"
#include "model/AnimModel.h"
#include "rendering/common/fargrass.h"
#include "rendering/common/fieldinsects.h"
#include "rendering/geometrystreamer.h"
#include "rendering/renderer.h"
#include "scene/grassground.h"
#include "simulation/simulation.h"
#include "utilities/Timer.h"
#include "widgets/map_objects.h"
#include "world/EvLaunch.h"
#include "world/Event.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "world/Traction.h"

// the engine's extern globals, declared in the headers; they can't be const
map::objects map::Objects; // NOSONAR(cpp:S5421)
scene::ClassicGrassGround &scene::GrassGround()
{
	static scene::ClassicGrassGround instance;
	return instance;
}
event_manager simulation::Events; // NOSONAR(cpp:S5421)
bool simulation::is_ready{false}; // NOSONAR(cpp:S5421)

int gfx::ModelKind(std::string_view const) { return -1; }
double Timer::GetDeltaTime() { return 0.0; }
void scene::ClassicGrassGround::Clear() { /* there's no grass */ } // NOSONAR(cpp:S5817) signature from scene/grassground.h
void scene::ClassicGrassGround::Publish(glm::dvec3 const &, double, std::vector<gfx::grass_kind> &, std::vector<gfx::grass_chunk> &) { /* there's no grass */ } // NOSONAR(cpp:S5817) signature from scene/grassground.h
gfx::far_grass_paint gfx::FarGrassPaint(int const, std::uint8_t const *, std::array<int, 4> const &, std::vector<grass_kind> const &) { return {}; }

// the tracks, which aren't drawn ------------------------------------------------------------------------------------------

int TTrack::s_layoutstamp{0};
std::uint64_t TTrack::s_changestamp{0};
double TTrack::ActiveLength() const { return 0.0; }
void TTrack::ConnectPrevPrev(TTrack *, int) { /* no track is loaded into the scene */ } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::ConnectPrevNext(TTrack *, int) { /* no track is loaded into the scene */ } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::ConnectNextPrev(TTrack *, int) { /* no track is loaded into the scene */ } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::ConnectNextNext(TTrack *, int) { /* no track is loaded into the scene */ } // NOSONAR(cpp:S5817) signature from world/Track.h
TTrack *TTrack::Next(TTrack const *) { return nullptr; } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::RaAnimListAdd(TTrack *) const { /* nothing moves */ }
TTrack *TTrack::RaAnimate() { return nullptr; } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::RadioStop() const { /* no vehicle hears it */ }
void TTrack::RenderDynSounds() const { /* no sound is made */ }
int TTrack::TestPoint(glm::dvec3 const *) { return -1; } // NOSONAR(cpp:S5817) signature from world/Track.h
// not drawn, but a material comes with it, as those of the sleepers and of the blended ballast do
void TTrack::create_geometry(gfx::geometrybank_handle const &) { GfxRenderer->Fetch_Material("track " + name()); } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::create_map_geometry(std::vector<gfx::basic_vertex> &, gfx::geometrybank_handle const) { /* not drawn */ } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::get_map_active_paths(map_colored_paths &) const { /* not drawn */ }
glm::vec3 TTrack::get_nearest_point(glm::dvec3 const &) const { return glm::vec3{0.f}; }
bool TTrack::sort_by_material(TTrack const *, TTrack const *) { return false; }
bool track_rails::PlanAheadStep(TTrack &) { return false; }
void track_rails::forget() { /* nothing is kept of the rails here */ }

// the wires ----------------------------------------------------------------------------------------------------------------

std::size_t TTraction::create_geometry(gfx::geometrybank_handle const &) { return 0; } // NOSONAR(cpp:S5817) signature from world/Traction.h
glm::dvec3 TTraction::sway_at(double const) const { return glm::dvec3{0.0}; }
int TTraction::TestPoint(glm::dvec3 const &) const { return -1; }

// the models, the launchers, the sounds and the commands ---------------------------------------------------------------------

int TAnimModel::Flags() const { return 0; }
bool TEventLauncher::check_activation() { return false; } // NOSONAR(cpp:S5817) signature from world/EvLaunch.h
bool TEventLauncher::check_activation_key() const { return false; }
bool TEventLauncher::check_conditions() const { return false; }
event_manager::~event_manager() = default;
bool event_manager::AddToQuery(basic_event *, TDynamicObject const *, double) { return false; } // NOSONAR(cpp:S5817) signature from world/Event.h
void sound_source::play_event() { /* no sound is made */ } // NOSONAR(cpp:S5817) signature from audio/sound.h
void sound_source::export_as_text(std::ostream &) const { /* never written here */ }
void command_relay::post(user_command const, double const, double const, int const, std::uint16_t, glm::vec3, std::string const *) const { /* nobody takes commands */ }
