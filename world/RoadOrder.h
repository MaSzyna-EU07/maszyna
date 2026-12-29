/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

#include <glm/glm.hpp>

#include "world/Event.h"

// an order for the drivers of road vehicles heading for a place they may have to wait at: a closed level crossing,
// a junction they have to give way at. to them it's what a signal is to the driver of a train. it doesn't go to
// the event manager and never runs: the drivers find it on the lane they scan, and ask it what speed it allows
class road_order : public basic_event
{

  public:
	// what stands beside the road to tell the drivers the same. lights: only while it's them that hold the vehicles
	enum class sign_kind
	{
		none,
		signs,
		lights
	};
	road_order()
	{
		m_passive = true;
	}
	void init() override { /* an order of a road has nothing to set up */ }
	std::string input_text() const override
	{
		return "SetVelocity";
	}
	TCommandType input_command() const override
	{
		return TCommandType::cm_SetVelocity;
	}
	double input_value(int const Index) const override
	{
		return m_velocity;
	}
	glm::dvec3 input_location() const override
	{
		return m_location;
	}
	// gives the order. Exempt: the vehicle let go on, while the ones behind it are told to stop
	void give(double const Velocity, sign_kind const Sign, TDynamicObject const *Exempt)
	{
		m_velocity = Velocity;
		m_sign = Sign;
		m_exempt = Exempt;
	}
	sign_kind sign() const
	{
		return m_sign;
	}
	bool exempts(TDynamicObject const *Vehicle) const
	{
		return m_exempt != nullptr && m_exempt == Vehicle;
	}
	// members
	double m_velocity{-1.0}; // km/h, up to the place of the order. 0: stop there, -1: no limit
	glm::dvec3 m_location{0.0};

  private:
	sign_kind m_sign{sign_kind::none};
	TDynamicObject const *m_exempt{nullptr}; // only compared with, never asked for anything
	std::string type() const override
	{
		return "roadorder";
	}
	void deserialize_(cParser &Input, scene::scratch_data &Scratchpad) override { /* the order has no text form of its own to read */ }
	void run_() override { /* the order has nothing to run: drivers only read it */ }
	void export_as_text_(std::ostream &Output) const override { /* the order is made by its road point, not saved on its own */ }
};

//---------------------------------------------------------------------------
