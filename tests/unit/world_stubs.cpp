// stand-ins for the parts of the engine which the world code under test (world/Traction.cpp, environment/weather.cpp) reaches for
// and which stand in the files of the game this test binary doesn't link: the global objects of the simulation, left empty, and the
// few functions of the scene and the renderers which these files call but the tests below never get to

#include "stdafx.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationtime.h"
#include "world/TractionPower.h"
#include "world/Traction.h"
#include "world/catenary_span.h"
#include "world/catenary_power_scene.h"
#include "audio/sound.h"
#include "environment/moon.h"
#include "environment/skydome.h"
#include "environment/sun.h"
#include "rendering/precipitation.h"
#include "scene/scene.h"
#include "editor/editorGeoMap.hpp"
#include "rendering/renderer.h"

namespace simulation {

world_environment Environment;
scenario_time Time;
TTrain *Train{nullptr};
scene::basic_region *Region{nullptr};
traction_table Traction;
powergridsource_table Powergrid;

} // namespace simulation

std::unique_ptr<gfx_renderer> GfxRenderer;

void world_environment::compute_weather() const {}
float cSun::getAngle() const { return 0.f; }

// the parts of the environment the weather sits in (simulation/simulationenvironment.h): made without a sky, a sun, a moon or sounds
CSkyDome::CSkyDome(int const Tesselation) : m_tesselation(Tesselation) {}
CSkyDome::~CSkyDome() {}
cSun::cSun() {}
cSun::~cSun() {}
cMoon::cMoon() {}
cMoon::~cMoon() {}
basic_precipitation::~basic_precipitation() {}
sound_source::sound_source(sound_placement const, float const) {}
sound_source::~sound_source() {}

// where the editor keeps the origin of the aerial photos of a scenery: nowhere, as no scenery is loaded
namespace editor_geo {
glm::dvec2 to_degrees(glm::dvec2 const &Point) { return Point; }
bool in_poland(glm::dvec2 const &) { return true; }
} // namespace editor_geo

// the nodes of the scene and the power sources, made of nothing but their names
scene::basic_node::basic_node(scene::node_data const &Nodedata) : m_name{Nodedata.name} {}
TTractionPowerSource::TTractionPowerSource(scene::node_data const &Nodedata) : basic_node{Nodedata} {}
void TTractionPowerSource::Init(double const, double const) {}
double TTractionPowerSource::CurrentGet(double const) { return 0.0; }

std::tuple<TTraction *, int> scene::basic_region::find_traction(glm::dvec3 const &, TTraction const *) { return {nullptr, 0}; }
std::tuple<TTraction *, int> scene::basic_region::find_traction(glm::dvec3 const &, TTraction const *, int const) { return {nullptr, 0}; }

// the catenary spans of the new network, which a span of the old one never has here
bool catenary_power_voltage(TTraction const &, double, double, double &) { return false; }
bool catenary_span_lines(TTraction const &, std::vector<gfx::basic_vertex> &) { return false; }
std::string catenary_span_symbol(TTraction const &) { return {}; }
void catenary_span_assign(TTraction &, std::string const &, double, double, catenary_span_extras const &) {}
void catenary_span_gaps(TTraction const &, double const *, double const *) {}
void catenary_span_no_y(TTraction const &, bool, bool) {}
void catenary_span_refresh(TTraction &) {}
void TTractionPowerSource::deserialize_(std::istream &) {}
void TTractionPowerSource::serialize_(std::ostream &) const {}
void TTractionPowerSource::export_as_text_(std::ostream &) const {}
