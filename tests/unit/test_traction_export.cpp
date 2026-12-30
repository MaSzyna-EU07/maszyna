#include "stdafx.h"
#include "doctest.h"

#include "utilities/parser.h"
#include "world/Traction.h"

#include <memory>
#include <sstream>
#include <string>

// a span of the old catenary written to a scenery file (TTraction::export_as_text_()) and read back

namespace {

std::unique_ptr<TTraction> span_of(cParser &Parser) {
	scene::node_data const data;
	auto span{std::make_unique<TTraction>(data)};
	span->Load(&Parser, glm::dvec3{0.0});
	return span;
}

std::string text_of(TTraction const &Span) {
	std::ostringstream text;
	Span.export_as_text(text);
	return text.str();
}

} // namespace

TEST_CASE("traction: the ends of a wire far from the zero of the scenery are read back as they were written") {
	cParser entry{std::string{"none 3000 800 0.01 cu 1.0 0 -112345.678 205.4321 98765.4321 -112405.123 205.6543 98766.789 "
	                          "-112345.678 206.8321 98765.4321 -112405.123 207.0543 98766.789 1.0 5.0 2 0.0 vis endtraction"}};
	auto const span{span_of(entry)};
	REQUIRE(glm::distance(span->pPoint1, glm::dvec3{-112345.678, 205.4321, 98765.4321}) < 1e-6);

	cParser written{text_of(*span)};
	// node <max> <min> <name> traction
	written.getTokens(5);
	auto const again{span_of(written)};
	CHECK(glm::distance(again->pPoint1, span->pPoint1) < 1e-6);
	CHECK(glm::distance(again->pPoint2, span->pPoint2) < 1e-6);
	CHECK(glm::distance(again->pPoint3, span->pPoint3) < 1e-6);
	CHECK(glm::distance(again->pPoint4, span->pPoint4) < 1e-6);
}

TEST_CASE("traction: the digits of the ends of a wire stay with them, what is written after it has as many as before") {
	cParser entry{std::string{"none 3000 800 0.01 cu 1.0 0 0 5 0 60 5 0 0 6.4 0 60 6.4 0 1.0 5.0 2 0.0 vis endtraction"}};
	auto const span{span_of(entry)};
	std::ostringstream text;
	auto const before{text.precision()};
	span->export_as_text(text);
	CHECK(text.precision() == before);
}
