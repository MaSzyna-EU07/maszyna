#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "scene/scene.h"
#include "world/Traction.h"
#include "world/TractionPower.h"

#include <cmath>
#include <limits>
#include <vector>

// the partner of the end of a section is looked for only in the cells whose area reaches the end (basic_region::find_traction()), and the
// area grows with every node put in the cell. a load which streams the surroundings has the models of most of them not yet made when the
// catenary is joined, so it makes the cells reach as far as the load of the text had them (basic_region::RaiseCellReach(),
// world/tractionreach.h), and the catenary is joined as from the text

namespace {

// a span of the old catenary from one point to the other, as its loader leaves it
std::unique_ptr<TTraction> span(glm::dvec3 const &From, glm::dvec3 const &To)
{
	scene::node_data const data;
	auto result{std::make_unique<TTraction>(data)};
	result->pPoint1 = From;
	result->pPoint2 = To;
	result->Init();
	result->location(glm::mix(From, To, 0.5));
	return result;
}

// two regions: the one of the text, whose cell with the fed span holds something long too, as a cell holds models, and the one of a load
// which streams, without it. the end of a section lies in the next cell, beyond the reach of the cell of the fed span but for that. the
// long thing is a span of another section, put in the cell without its ends registered, so that it is no partner and no cell of its own
struct catenary {
	scene::node_data const data;
	TTractionPowerSource source{data};
	std::unique_ptr<TTraction> fed{span({10.0, 0.0, 10.0}, {30.0, 0.0, 10.0})};
	std::unique_ptr<TTraction> fedStreamed{span({10.0, 0.0, 10.0}, {30.0, 0.0, 10.0})};
	std::unique_ptr<TTraction> end;
	std::unique_ptr<TTraction> endStreamed;
	TTractionPowerSource otherSection{data};
	std::unique_ptr<TTraction> longer;
	scene::basic_region text;
	scene::basic_region streamed;
	glm::dvec3 point{0.0};

	catenary()
	{
		for (auto *piece : {fed.get(), fedStreamed.get()})
		{
			piece->psPower = {&source, &source};
			piece->fResistance = {0.f, 0.f};
		}
		text.insert_and_register(fed.get());
		streamed.insert_and_register(fedStreamed.get());
		// the middle of the cell of the fed span, and the point of the end: the middle of the next cell towards the middle of the section
		auto const cells{text.TractionCellReach()};
		REQUIRE(cells.size() == 1);
		auto const centre{cells.front().centre};
		auto const towards{text.section(centre).area().center.z >= centre.z ? 1.0 : -1.0};
		point = centre + glm::dvec3{0.0, 0.0, 250.0 * towards};
		end = span(point + glm::dvec3{0.0, 0.0, 20.0 * towards}, point);
		endStreamed = span(point + glm::dvec3{0.0, 0.0, 20.0 * towards}, point);
		text.insert_and_register(end.get());
		streamed.insert_and_register(endStreamed.get());
		longer = span(centre - glm::dvec3{300.0, 0.0, 0.0}, centre + glm::dvec3{300.0, 0.0, 0.0});
		longer->psSection = &otherSection;
		text.insert(longer.get());
	}
};

} // namespace

TEST_CASE("traction reach: the end of a section finds its partner in a load which streams as in the load of the text")
{
	test::reset_engine();
	catenary net;
	CHECK(std::get<0>(net.text.find_traction(net.point, net.end.get(), 0)) == net.fed.get());
	// without the models, the cell of the fed span doesn't reach the end
	CHECK(std::get<0>(net.streamed.find_traction(net.point, net.endStreamed.get(), 0)) == nullptr);
	auto const reach{net.text.TractionCellReach()};
	CHECK(net.streamed.RaiseCellReach(reach) == 0);
	CHECK(std::get<0>(net.streamed.find_traction(net.point, net.endStreamed.get(), 0)) == net.fedStreamed.get());
	// and the cells reach exactly as far as in the text
	CHECK(net.streamed.TractionCellReach() == reach);
}

TEST_CASE("traction reach: a reach of no cell of the catenary here, or not sane, is refused and changes nothing")
{
	test::reset_engine();
	catenary net;
	auto const reach{net.text.TractionCellReach()};
	auto const &farthest{reach.front()};
	auto const nan{std::numeric_limits<double>::quiet_NaN()};
	std::vector<traction_reach::Cell> const wrong{
		{farthest.centre + glm::dvec3{1000.0, 0.0, 0.0}, farthest.radius},
		{{nan, 0.0, 0.0}, farthest.radius},
		{{0.0, 0.0, 1e300}, farthest.radius},
		{farthest.centre, -1.f},
		{farthest.centre, 2e8f},
		{farthest.centre, std::numeric_limits<float>::quiet_NaN()},
		{farthest.centre, std::numeric_limits<float>::infinity()}};
	auto const before{net.streamed.TractionCellReach()};
	CHECK(net.streamed.RaiseCellReach(wrong) == wrong.size());
	CHECK(net.streamed.TractionCellReach() == before);
	CHECK(std::get<0>(net.streamed.find_traction(net.point, net.endStreamed.get(), 0)) == nullptr);
	// a reach shorter than the cell has leaves it as it is
	std::vector<traction_reach::Cell> shorter{reach};
	for (auto &cell : shorter)
	{
		cell.radius = 1.f;
	}
	CHECK(net.streamed.RaiseCellReach(shorter) == 0);
	CHECK(net.streamed.TractionCellReach() == before);
}
