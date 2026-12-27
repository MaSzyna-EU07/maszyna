// stand-ins for the controls of the cab (vehicle/Gauge.cpp), with no model to move and no sounds: a control takes the value it's given

#include "stdafx.h"

#include "vehicle/Gauge.h"
#include "vehicle/Train.h"

bool TGauge::UpdateValue(float const fNewDesired)
{
	m_targetvalue = fNewDesired;
	return true;
}
bool TGauge::UpdateValue(float const fNewDesired, std::optional<sound_source> &) { return UpdateValue(fNewDesired); }
float TGauge::GetDesiredValue() const { return m_targetvalue; }
TGaugeType TGauge::type() const { return m_type; }

// the cab here has no buttons of its other vehicles
void TTrain::set_paired_open_motor_connectors_button(bool const) { /* no such button */ } // NOSONAR(cpp:S5817) signature from vehicle/Train.h
