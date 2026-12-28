// stand-ins for the spans of the old catenary and their power sources (world/Traction.cpp, world/TractionPower.cpp), which the region
// holds and searches (test_traction_reach_region.cpp): made, placed and measured as the game does, the rest not reached by these tests

#include "stdafx.h"

#include "world/Traction.h"
#include "world/TractionPower.h"

#include <algorithm>

TTraction::TTraction(scene::node_data const &Nodedata) : basic_node{Nodedata} {}
void TTraction::Init() { vParametric = pPoint2 - pPoint1; }
std::vector<glm::dvec3> TTraction::endpoints() const { return {pPoint1, pPoint2}; }
float TTraction::radius_() const
{
	auto radius{0.f};
	for (auto const &point : endpoints())
	{
		radius = std::max(radius, static_cast<float>(glm::length(m_area.center - point)));
	}
	return radius;
}
void TTraction::serialize_(std::ostream &) const { /* not reached by these tests */ }
void TTraction::deserialize_(std::istream &) { /* not reached by these tests */ }
void TTraction::export_as_text_(std::ostream &) const { /* not reached by these tests */ }

TTractionPowerSource::TTractionPowerSource(scene::node_data const &Nodedata) : basic_node{Nodedata} {}
void TTractionPowerSource::serialize_(std::ostream &) const { /* not reached by these tests */ }
void TTractionPowerSource::deserialize_(std::istream &) { /* not reached by these tests */ }
void TTractionPowerSource::export_as_text_(std::ostream &) const { /* not reached by these tests */ }
