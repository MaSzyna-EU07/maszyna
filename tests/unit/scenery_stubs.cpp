// stand-ins for the nodes of a scenery and the tables they are kept in, for the nodes of the game the tests link as they are
// (world/EvLaunch.cpp): the classes are those of the game, made of what their headers hold and nothing more. the models, the
// tracks and the region of the game reach into the whole of the simulator, so their files aren't linked

#include "stdafx.h"
#include "scenery_stubs.h"

#include "application/application.h"
#include "utilities/Timer.h"
#include "world/MemCell.h"

#include <cmath>
#include <limits>

// the window with the keyboard and the clock, which the launchers read as the simulation runs: no key is down, no time goes by

eu07_application Application; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
GLFWwindow *eu07_application::window(int const, bool, int, int, GLFWmonitor *, bool, bool) { return nullptr; } // NOSONAR(cpp:S5817,cpp:S107) signature from application/application.h
double Timer::GetDeltaTime() { return 0.0; }

// the nodes ----------------------------------------------------------------------------------------------------------------

// as they stand in scene/scenenode.cpp
void scene::basic_node::export_as_text(std::ostream &Output) const
{
	if (m_generated)
	{
		return;
	}
	Output << "node"
	       << ' ' << (m_rangesquaredmax < std::numeric_limits<double>::max() ? std::sqrt(m_rangesquaredmax) : -1)
	       << ' ' << std::sqrt(m_rangesquaredmin)
	       << ' ' << (m_name.empty() ? "none" : m_name) << ' ';
	export_as_text_(Output);
}

TMemCell::TMemCell(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
void TMemCell::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TMemCell::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TMemCell::export_as_text_(std::ostream &) const { /* never written here */ }

std::vector<test::memcell_question> &test::memcellQuestions()
{
	static std::vector<memcell_question> questions;
	return questions;
}

// notes what it was asked and says yes
bool TMemCell::Compare(std::string const &szTestText, double const fTestValue1, double const fTestValue2, int const CheckMask, comparison_operator const, comparison_operator const, // NOSONAR(cpp:S107) signature from world/MemCell.h
                       comparison_operator const, comparison_pass const) const
{
	test::memcellQuestions().emplace_back(szTestText, fTestValue1, fTestValue2, CheckMask);
	return true;
}
