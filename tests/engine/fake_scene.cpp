// stand-ins for what the scene keeps and these tests never fill: the parser tells the groups and the layers of the include directives
// it goes through, and nobody notes them here

#include "stdafx.h"

#include "rendering/renderer.h"
#include "scene/scenelayers.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"

std::unique_ptr<gfx_renderer> GfxRenderer; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
scenario_time simulation::Time; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

namespace scene {

node_groups Groups; // NOSONAR(cpp:S5421) the engine's extern global, scene/scenenodegroups.h
node_layers Layers; // NOSONAR(cpp:S5421) the engine's extern global, scene/scenelayers.h

group_handle node_groups::create(bool const) { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenenodegroups.h
group_handle node_groups::close() { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenenodegroups.h
layer_handle node_layers::open(std::string const &, include_site) { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h
layer_handle node_layers::close() { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h
void node_layers::instance_begin(std::string const &, source_span const &) { /* nobody notes it */ } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h

} // namespace scene
