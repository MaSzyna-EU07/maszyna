/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/memorystats.h"

#include <cstdint>
#include <string>
#include <string_view>

// what the parts of the program keep in memory, as lines of text: for the memory section of the debug panel of the renderer and, with
// debug.memorystats, for the log. the parts the renderer keeps (textures, geometry banks) it adds itself, between the two parts here
struct memory_report {
    std::string text;
    std::uint64_t accounted { 0 }; // the bytes the lines count, to be set against the private memory of the process
};

// megabytes with one decimal: "12.3 MB"
std::string memory_megabytes( std::uint64_t Bytes );

// the process as the system counts it: resident, its peak, private
std::string process_memory_line( process_memory const &Process );

// what the program took with new: in all, by the size of the blocks, and the large blocks by the place which took them (shown of
// them at most Shown, the rest summed up). empty while new and delete aren't counted (heap_counting())
memory_report heap_memory_report( process_memory const &Process, std::size_t Shown );

// the models, the scenery, the model instances, the sounds, the vehicles and the tables of the simulation
memory_report program_memory_report();

// the line which sets what the report counted against the memory of the process
std::string accounted_memory_line( process_memory const &Process, std::uint64_t Accounted );

// with new and delete counted (debug.memorystats), writes to the log what the process and the parts of the program keep, the renderer's
// where it counts them, under the title When: so a run in the test mode, which draws nothing, shows where the memory of a scenery goes too
void log_memory_report( std::string_view When );
