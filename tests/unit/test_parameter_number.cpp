#include "stdafx.h"
#include "doctest.h"

#include "vehicle/parameternumber.h"

#include <string>
#include <utility>

// the numbers of the additional parameters the scenery gives a vehicle, such as WF12R3P50 or L40: each is taken off the text, and
// what follows it is read next (eu07/maszyna#682)

namespace
{

// the number taken and what is left of the parameter
std::pair<int, std::string> taken(std::string Parameter)
{
	auto const number{take_number(Parameter)};
	return {number, Parameter};
}

} // namespace

TEST_CASE("vehicle parameters: a number is taken off with its digits only")
{
	CHECK(taken("12R3P50") == std::pair{12, std::string{"R3P50"}});
	CHECK(taken("40") == std::pair{40, std::string{}});
	CHECK(taken("007H1") == std::pair{7, std::string{"H1"}});
}

TEST_CASE("vehicle parameters: without a number it's 0, and the text is left for the next key")
{
	CHECK(taken("") == std::pair{0, std::string{}});
	CHECK(taken("R3") == std::pair{0, std::string{"R3"}});
	CHECK(taken("-5") == std::pair{0, std::string{"-5"}});
}
