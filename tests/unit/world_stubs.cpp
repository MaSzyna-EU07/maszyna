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

#include <limits>

namespace simulation {

world_environment Environment; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
scenario_time Time; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
TTrain *Train{nullptr}; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
scene::basic_region *Region{nullptr}; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
traction_table Traction; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
powergridsource_table Powergrid; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

} // namespace simulation

std::unique_ptr<gfx_renderer> GfxRenderer; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

void world_environment::compute_weather() const { /* no weather is computed here */ }

// the parts of the environment the weather sits in (simulation/simulationenvironment.h): made without a sky or sounds
CSkyDome::CSkyDome(int const Tesselation) : m_tesselation(Tesselation) {}
CSkyDome::~CSkyDome() = default;
basic_precipitation::~basic_precipitation() = default;
sound_source::sound_source(sound_placement const, float const) {}
sound_source::~sound_source() = default;

// where the editor keeps the origin of the aerial photos of a scenery: nowhere, as no scenery is loaded
namespace editor_geo {
glm::dvec2 to_degrees(glm::dvec2 const &Point) { return Point; }
// the box of PUWG 1992 of the game (kPolandLow and kPolandHigh of editor/editorGeoMap.cpp), easting then northing
bool in_poland(glm::dvec2 const &Point) { return Point.x >= 140'000.0 && Point.x <= 890'000.0 && Point.y >= 120'000.0 && Point.y <= 800'000.0; }
} // namespace editor_geo

// the nodes of the scene and the power sources, made of nothing but what the scenery says of any node
scene::basic_node::basic_node(scene::node_data const &Nodedata) :
    node_type{Nodedata.type},
    m_rangesquaredmin{Nodedata.range_min * Nodedata.range_min},
    m_rangesquaredmax{Nodedata.range_max >= 0.0 ? Nodedata.range_max * Nodedata.range_max : std::numeric_limits<double>::max()},
    m_name{Nodedata.name},
    m_layer{Nodedata.layer},
    m_instance{Nodedata.instance}
{}
TTractionPowerSource::TTractionPowerSource(scene::node_data const &Nodedata) : basic_node{Nodedata} {}
void TTractionPowerSource::Init(double const, double const) { /* nothing to set up */ } // NOSONAR(cpp:S5817) signature from world/TractionPower.h
double TTractionPowerSource::CurrentGet(double const) { return 0.0; } // NOSONAR(cpp:S5817) signature from world/TractionPower.h

std::tuple<TTraction *, int> scene::basic_region::find_traction(glm::dvec3 const &, TTraction const *) { return {nullptr, 0}; } // NOSONAR(cpp:S5817) signature from scene/scene.h
std::tuple<TTraction *, int> scene::basic_region::find_traction(glm::dvec3 const &, TTraction const *, int const) { return {nullptr, 0}; } // NOSONAR(cpp:S5817) signature from scene/scene.h

// the catenary spans of the new network, which a span of the old one never has here (the rest of them in catenary_scene_world.cpp)
bool catenary_power_voltage(TTraction const &, double, double, double &) { return false; }
bool catenary_span_lines(TTraction const &, std::vector<gfx::basic_vertex> &) { return false; }
void TTractionPowerSource::deserialize_(std::istream &) { /* not reached by these tests */ }
void TTractionPowerSource::serialize_(std::ostream &) const { /* not reached by these tests */ }
void TTractionPowerSource::export_as_text_(std::ostream &) const { /* not reached by these tests */ }
