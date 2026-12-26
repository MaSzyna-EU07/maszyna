// stand-ins for what the scene keeps and these tests never fill: the parser tells the groups and the layers of the include directives
// it goes through, and nobody notes them here. the mouse clicks nothing of the scenery either

#include "stdafx.h"

#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "world/catenary_scene.h"

std::unique_ptr<gfx_renderer> GfxRenderer; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
scenario_time simulation::Time; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
scene::basic_region *simulation::Region{nullptr}; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

bool catenary_disconnector_click(TAnimModel const *) { return false; }

namespace scene {

void basic_region::on_click(TAnimModel const *) { /* no events here */ } // NOSONAR(cpp:S5817) signature from scene/scene.h

node_groups Groups; // NOSONAR(cpp:S5421) the engine's extern global, scene/scenenodegroups.h
node_layers Layers; // NOSONAR(cpp:S5421) the engine's extern global, scene/scenelayers.h

group_handle node_groups::create(bool const) { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenenodegroups.h
group_handle node_groups::close() { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenenodegroups.h
layer_handle node_layers::open(std::string const &, include_site) { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h
layer_handle node_layers::close() { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h
void node_layers::instance_begin(std::string const &, source_span const &) { /* nobody notes it */ } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h

} // namespace scene
