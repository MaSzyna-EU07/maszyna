// stand-ins for the instances of the models, the vehicles, the moths, the arcs of the catenary and the parts of the region the lights
// around the camera and the occlusion of the sky go through (rendering/common/locallights.cpp, rendering/common/skyocclusion.cpp).
// the classes are those of the game, made of what their headers hold; those which are told something note it

#include "stdafx.h"
#include "light_stubs.h"
#include "golden_text.h"
#include "scenery_stubs.h"

#include "model/AnimModel.h"
#include "rendering/common/moths.h"
#include "simulation/simulation.h"
#include "utilities/Timer.h"
#include "vehicle/DynObj.h"
#include "world/catenary_arcing.h"
#include "world/worldgeometry.h"

#include <cmath>

std::vector<std::string> &test::light_calls()
{
	static std::vector<std::string> calls;
	return calls;
}

double &test::snow_on_tracks()
{
	static double snow{0.0};
	return snow;
}

double &test::simulation_time()
{
	static double seconds{0.0};
	return seconds;
}
double Timer::GetTime() { return test::simulation_time(); }

namespace simulation
{

vehicle_table Vehicles; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

} // namespace simulation

// the vehicles -------------------------------------------------------------------------------------------------------------

AirCoupler::~AirCoupler() = default;
TTrackFollower::~TTrackFollower() = default;
TAnim::~TAnim() = default;
TDynamicObject::~TDynamicObject() = default; // for the table of the vehicles; the tests take theirs out of it, they are no objects
double TDynamicObject::radius() const { return 10.0; } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
float TDynamicObject::CompartmentLightIntensity() const { return 0.5f; } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
void TDynamicObject::ABuLittleUpdate(double const ObjSqrDist) { test::light_calls().push_back("vehicle set up at " + test::number(ObjSqrDist)); } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
void TDynamicObject::TurnOff() { test::light_calls().emplace_back("vehicle put back"); } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h

// the instances of the models ----------------------------------------------------------------------------------------------

thread_local std::size_t TSubModel::iInstance{0};
thread_local std::uint32_t TSubModel::iVariantSeed{0};
thread_local float TSubModel::fSquareDist{0.f};
void TSubModel::RaAnimation(glm::mat4 &, TAnimType) { /* nothing moves */ } // NOSONAR(cpp:S5817) signature from model/Model3d.h

float const &scene::basic_node::radius()
{
	if (m_area.radius == -1.f)
	{
		m_area.radius = radius_();
	}
	return m_area.radius;
}

float scene::shape_node::radius() // NOSONAR(cpp:S5817) signature from scene/scenenode.h
{
	return m_data.area.radius;
}

TAnimModel::TAnimModel(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
float TAnimModel::radius_() const { return 5.f; }
void TAnimModel::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TAnimModel::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TAnimModel::export_as_text_(std::ostream &) const { /* never written here */ }
void TAnimModel::RaAnimate(unsigned int const Framestamp) { test::light_calls().push_back("instance " + name() + " animated in frame " + std::to_string(Framestamp)); } // NOSONAR(cpp:S5817) signature from model/AnimModel.h
void TAnimModel::RaPrepare() { test::light_calls().push_back("instance " + name() + " set up"); } // NOSONAR(cpp:S5817) signature from model/AnimModel.h
glm::mat4 const &TAnimModel::rotation_scale() { return m_rotationscale; } // NOSONAR(cpp:S5817) signature from model/AnimModel.h

// the tracks ---------------------------------------------------------------------------------------------------------------

std::vector<glm::dvec3> TTrack::endpoints() const
{
	std::vector<glm::dvec3> points;
	for (auto const &path : m_paths)
	{
		points.push_back(path.points[segment_data::point::start]);
		points.push_back(path.points[segment_data::point::end]);
	}
	return points;
}
double TTrack::snow_at(double const, double const) const { return test::snow_on_tracks(); }

// the region ---------------------------------------------------------------------------------------------------------------

namespace scene
{

bool sections_on_tiles() { return world_geometry::current_body().curved(); }
int region_index_low(int const Index) { return Index; }
int region_index_high(int const Index) { return Index; }

basic_section *basic_region::find_section(section_key const Key) const
{
	auto const found{m_sections.find(Key)};
	return found != m_sections.end() ? found->second : nullptr;
}

// all of them, whatever the point: the sections test their cells themselves
void basic_region::sections(glm::dvec3 const &, float const, std::vector<basic_section *> &Sections) const
{
	Sections.clear();
	for (auto const &[key, section] : m_sections)
	{
		Sections.push_back(section);
	}
}

std::vector<basic_section *> const &basic_region::sections(glm::dvec3 const &Point, float const Radius) // NOSONAR(cpp:S5817) signature from scene/scene.h
{
	static std::vector<basic_section *> found;
	sections(Point, Radius, found);
	return found;
}

void basic_section::create_geometry() { m_geometrycreated = true; }
void basic_section::MakeShapesNow() { /* the shapes are made already */ } // NOSONAR(cpp:S5817) signature from scene/scene.h

} // namespace scene

// the arcs and the moths ---------------------------------------------------------------------------------------------------

std::vector<catenary_arcing::arc> &test::catenary_arcs()
{
	static std::vector<catenary_arcing::arc> arcs;
	return arcs;
}
std::vector<catenary_arcing::arc> const &catenary_arcing::arcs() { return test::catenary_arcs(); }
catenary_arcing::settings const &catenary_arcing::parameters()
{
	static settings const defaults;
	return defaults;
}

namespace gfx
{

moths Moths; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
void moths::reset() { test::light_calls().emplace_back("moths forgotten"); } // NOSONAR(cpp:S5817) signature from rendering/common/moths.h
void moths::update(std::vector<local_lights::light> const &Lights, glm::dvec3 const &, unsigned int const Framestamp) // NOSONAR(cpp:S5817) signature from rendering/common/moths.h
{
	test::light_calls().push_back("moths given " + std::to_string(Lights.size()) + " lights in frame " + std::to_string(Framestamp));
}

} // namespace gfx

// the debug windows, which nothing opens here ------------------------------------------------------------------------------

namespace ImGui
{

bool Checkbox(char const *, bool *) { return false; } // NOSONAR(cpp:S5817) signature from imgui.h
bool SliderFloat(char const *, float *, float, float, char const *, ImGuiSliderFlags) { return false; }
bool Button(char const *, ImVec2 const &) { return false; }
bool Combo(char const *, int *, char const *const[], int, int) { return false; }
void Text(char const *, ...) { /* no window */ }        // NOSONAR(cpp:S923) signature from imgui.h
void TextWrapped(char const *, ...) { /* no window */ } // NOSONAR(cpp:S923) signature from imgui.h
void TextUnformatted(char const *, char const *) { /* no window */ }
void Image(ImTextureID, ImVec2 const &, ImVec2 const &, ImVec2 const &) { /* no window */ }

} // namespace ImGui
