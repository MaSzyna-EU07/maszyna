/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <glm/glm.hpp>

#include "world/worldload.h"

class basic_event;
struct MemCellWords;
namespace launcher_words {
struct Definition;
}

// the readers of the records of version 8 of the logic (world/worldload.h): the events, the memory cells, the event launchers and the
// sounds. each reads the fields of its record into the values its text is read into (basic_event::Head and the Values of the kind,
// MemCellWords, launcher_words::Definition, the place and the file of a sound), and its statement makes the object of them with the
// functions the text way makes it with, so that neither has a copy of the other's rules
namespace world_load_logic {

std::unique_ptr<world_load::Statement> ReadEvent(std::uint32_t Form, std::uint32_t Version, world_load::Fields &Values, world_load::Origin const &Where);
std::unique_ptr<world_load::Statement> ReadMemoryCell(std::uint32_t Form, std::uint32_t Version, world_load::Fields &Values, world_load::Origin const &Where);
std::unique_ptr<world_load::Statement> ReadLauncher(std::uint32_t Form, std::uint32_t Version, world_load::Fields &Values, world_load::Origin const &Where);
std::unique_ptr<world_load::Statement> ReadSound(std::uint32_t Form, std::uint32_t Version, world_load::Fields &Values, world_load::Origin const &Where);

// the object made of the values read and put into the simulation, as the text way does it (state_serializer::add_event(),
// make_memorycell() and add_memorycell(), and the like): in the game world/worldloadreaders.cpp, stood in for by the tests,
// which have no serializer
void AddEvent(world_load::Context &Load, basic_event *Event);
void AddMemoryCell(world_load::Context &Load, scene::node_data const &Node, MemCellWords const &Words, world_load::Origin const &Where);
void AddLauncher(world_load::Context &Load, scene::node_data const &Node, glm::dvec3 const &Place, launcher_words::Definition const &Definition,
                 world_load::Origin const &Where);
void AddSound(world_load::Context &Load, scene::node_data const &Node, glm::dvec3 const &Place, std::string const &File, world_load::Origin const &Where);

// for the tests, which compare what the record makes with what its text makes: the event of a statement ReadEvent() gave, made but not
// put into the simulation (nullptr for a type which isn't one); the words of a memory cell and the definition of a launcher their
// statements make the object of
basic_event *EventOf(world_load::Statement const &Statement);
// the same, made with the placement of the scratchpad (the stacks of origin, rotation and scale of an include), as the run makes it
basic_event *EventOf(world_load::Statement const &Statement, scene::scratch_data &Scratchpad);
MemCellWords const &CellWordsOf(world_load::Statement const &Statement);
launcher_words::Definition const &LauncherOf(world_load::Statement const &Statement);
// the header of a memory cell, a launcher or a sound as its statement read it (with no layer), its place, and the file of a sound
scene::node_data const &NodeOf(world_load::Statement const &Statement);
glm::dvec3 const &PlaceOf(world_load::Statement const &Statement);
std::string const &SoundFileOf(world_load::Statement const &Statement);

} // namespace world_load_logic
