#include "stdafx.h"
#include "doctest.h"

#include "scene/exactplaces.h"

#include <ios>
#include <sstream>

// the format of a stream while the places of a node are written to it (scene/exactplaces.h)

TEST_CASE("exact places: a place far from the origin keeps its centimetres, what follows has the format of the stream") {
	std::ostringstream output;
	{
		scene::exact_places const exact{output};
		output << 123456.78 << ' ';
	}
	output << 123456.78;
	CHECK(output.str() == "123456.78 123457");
}

TEST_CASE("exact places: the decimals of a model stay with the model") {
	std::ostringstream output;
	{
		scene::exact_places const exact{output};
		output.setf(std::ios::fixed, std::ios::floatfield);
		output.precision(3);
		output << 1.5 << ' ';
	}
	output << 1.5;
	CHECK(output.str() == "1.500 1.5");
}

TEST_CASE("exact places: a stream which writes more digits keeps them") {
	std::ostringstream output;
	output.precision(17);
	scene::exact_places const exact{output};
	CHECK(output.precision() == 17);
}
