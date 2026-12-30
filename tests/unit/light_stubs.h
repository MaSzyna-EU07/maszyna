#pragma once

#include "physics/vehicletypes.h"
#include "world/catenary_arcing.h"

#include <string>
#include <utility>
#include <vector>

namespace test
{

// what the code under test told the instances, the vehicles and the moths, a line for each call in the order they came
std::vector<std::string> &light_calls();

// the snow TTrack::snow_drawn() says lies on every track, m
double &snow_on_tracks();

// the time of the simulation Timer::GetTime() says, s
double &simulation_time();

// the speed TDynamicObject::GetVelocity() says every vehicle has
double &vehicle_speed();

// the movement TDynamicObject::get_future_movement() says every vehicle makes until the next frame
glm::dvec3 &vehicle_movement();

// the size TDynamicObject::Dimensions() says every vehicle has
TDimension &vehicle_size();

// the arcs of the catenary there are now, the sparks, and the number of their changes
std::vector<catenary_arcing::arc> &catenary_arcs();
std::vector<catenary_arcing::spark> &catenary_sparks();
std::size_t &catenary_revision();

// a value of the settings changed for the life of the object
template <typename Type_>
class setting
{
  public:
	setting(Type_ &Setting, Type_ Value) : m_setting{Setting}, m_before{std::exchange(Setting, std::move(Value))} {}
	~setting() { m_setting = m_before; }
	setting(setting const &) = delete;
	setting &operator=(setting const &) = delete;

  private:
	Type_ &m_setting;
	Type_ m_before;
};

} // namespace test
