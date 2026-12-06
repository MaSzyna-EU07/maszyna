#include "stdafx.h"
#include "doctest.h"
#include "editor/editorGeoreference.hpp"

TEST_CASE("georeference: a plain include is looked into, in any case and after any whitespace")
{
	georeference::IncludeScanner scanner;
	CHECK(scanner.Take("include a.inc end") == "a.inc");
	CHECK(scanner.Take("\t INCLUDE IRT\\irt_sceneria.inc end\r") == "IRT/irt_sceneria.inc");
	CHECK(scanner.Take("node -1 0 none include b.inc") == "");
}

TEST_CASE("georeference: a commented out include isn't looked into")
{
	georeference::IncludeScanner scanner;
	CHECK(scanner.Take("// include a.inc end") == "");
	CHECK(scanner.Take("/* include a.inc end */") == "");
	CHECK(scanner.Take("/* the old ones") == "");
	CHECK(scanner.Take("include a.inc end") == "");
	CHECK(scanner.Take("*/ include b.inc end") == "b.inc");
	CHECK(scanner.Take("// no block starts here /*") == "");
	CHECK(scanner.Take("include c.inc end // */") == "c.inc");
}

TEST_CASE("georeference: an include moved by origin isn't looked into")
{
	georeference::IncludeScanner scanner;
	scanner.Take("origin 100 0 200");
	scanner.Take("origin 1 0 2");
	CHECK(scanner.Take("include a.inc end") == "");
	scanner.Take("endorigin");
	CHECK(scanner.Take("include a.inc end") == "");
	scanner.Take("endorigin");
	CHECK(scanner.Take("include a.inc end") == "a.inc");
}

TEST_CASE("georeference: an include turned by rotate isn't looked into until the turn is zero again")
{
	georeference::IncludeScanner scanner;
	scanner.Take("rotate 0 90");
	scanner.Take("0");
	CHECK(scanner.Take("include a.inc end") == "");
	scanner.Take("rotate 0 0 0");
	CHECK(scanner.Take("include a.inc end") == "a.inc");
}
