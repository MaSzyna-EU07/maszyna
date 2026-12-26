#pragma once

#include <string>
#include <vector>

namespace test {

// what the code under test asked of the engine and wrote to the log, in the order it did
std::vector<std::string> &journal();
void note(std::string Line);
// the journal as text, each line after the Indent; the journal is empty then
std::string take_journal(std::string const &Indent = "  ");

// the time of the simulation
double &simulation_time();

// an engine as at the start of a run: the journal empty, the time zero, the settings the defaults, the random numbers from the start
void reset_engine();

} // namespace test
