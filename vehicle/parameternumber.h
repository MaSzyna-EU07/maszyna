#pragma once

#include <cstdlib>
#include <string>

// the whole number a parameter of the vehicle in the scenery starts with, taken off it: 12 of "12R3", which is left as "R3".
// 0 when there's none, and the text stays as it was then
inline int take_number(std::string &Parameter)
{
	auto const digits{Parameter.substr(0, Parameter.find_first_not_of("1234567890"))};
	Parameter.erase(0, digits.size());
	return std::atoi(digits.c_str());
}
