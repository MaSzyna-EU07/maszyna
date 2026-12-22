#pragma once

#include <string>
#include <vector>

namespace test
{

// what a memory cell was asked by TMemCell::Compare(), in the order it was asked
struct memcell_question
{
	std::string text;
	double value1{0.0};
	double value2{0.0};
	int mask{0};
};
std::vector<memcell_question> &memcellQuestions();

} // namespace test
