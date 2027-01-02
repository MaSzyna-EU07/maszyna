/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the cab: its gauges, its buttons, the mapping of the controls, the screens it has

#include "stdafx.h"
#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/mainctrlact.h"
#include "utilities/datanumber.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
#include "model/modelbox.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "Console/Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <format>
#include "vehicle/cab/internal.h"

void control_mapper::clear()
{

	*this = control_mapper();
}

void control_mapper::insert(TGauge const &Gauge, std::string const &Label)
{

	insertNames(Gauge, Label);
	m_names.emplace(Label);
	// a control comes again with each definition of a duplicate of it. the duplicates aren't kept: they move in memory with the next one
	if (std::ranges::find(m_gauges, &Gauge, &std::pair<std::string, TGauge const *>::second) == m_gauges.end())
	{
		m_gauges.emplace_back(Label, &Gauge);
	}
	if (Gauge.SubModel != nullptr)
	{
		m_places.insert_or_assign(Label, Gauge.SubModel);
	}
}

TSubModel *control_mapper::submodel(std::string_view const Label) const
{

	auto const lookup = m_places.find(Label);
	return lookup != m_places.end() ? lookup->second : nullptr;
}

model_box TTrain::ElementBox(std::vector<TSubModel *> const &Parts) const
{

	// the submodels are turned and moved only for the vehicle which has set them so
	auto const instance{std::exchange(TSubModel::iInstance, reinterpret_cast<std::uintptr_t>(DynamicObject))};
	model_box box;
	for (auto *part : Parts)
	{
		part->box(box);
	}
	TSubModel::iInstance = instance;
	return box;
}

void control_mapper::insertPart(TSubModel &Submodel, std::string const &Label)
{

	m_controls.names.try_emplace(&Submodel, Label);
	m_names.emplace(Label);
	place(Label, &Submodel);
}

void control_mapper::insertNames(TGauge const &Gauge, std::string const &Label)
{

	if (Gauge.SubModel != nullptr)
	{
		m_controls.names.try_emplace(Gauge.SubModel, Label);
		// one which neither moves nor lights up
		if ((Gauge.SubModelOn == nullptr) && (false == Gauge.moves()))
		{
			m_controls.placeholders.emplace(Gauge.SubModel);
		}
	}
	if (Gauge.SubModelOn != nullptr)
	{
		m_controls.names.try_emplace(Gauge.SubModelOn, Label);
	}
	// the duplicate submodels of a control (duplicate: yes) work the control as well (eu07/maszyna#527)
	for (auto const &mirror : Gauge.mirrors())
	{
		insertNames(mirror, Label);
	}
}

std::string control_mapper::find(TSubModel const *Control) const
{

	return control_parts::label(
	    m_controls, Control, [](TSubModel const &Submodel) { return Submodel.ParentGet(); }, [](TSubModel const &Submodel) { return Submodel.screen_touch_list != nullptr; });
}

bool control_mapper::contains(std::string const &Control) const
{

	return m_names.contains(Control);
}

void TTrain::screen_entry::deserialize(cParser &Input)
{

	while (true == deserialize_mapping(Input))
	{
		// all work done by while()
	}
}

bool TTrain::screen_entry::deserialize_mapping(cParser &Input)
{
	// token can be a key or block end
	auto const key{Input.getToken<std::string>(true, "\n\r\t  ,;[]")};

	if (true == key.empty() || key == "}")
	{
		return false;
	}

	if (key == "{")
	{
		script = Input.getToken<std::string>();
	}
	else if (key == "target:")
	{
		target = Input.getToken<std::string>();
	}
	else if (key == "updatetime:")
	{
		updatetime = Input.getToken<int>();
	}
	else if (key == "parameters:")
	{
		parameters = dictionary_source(Input.getToken<std::string>());
	}
	else
	{
		// HACK: we expect this to be true only if the screen entry doesn't start with a { which means legacy configuration format
		target = key;
		script = Input.getToken<std::string>();
		return false;
	}

	return true;
}

void TCab::Load(cParser &Parser)
{
	// NOTE: clearing control tables here is bit of a crutch, imposed by current scheme of loading compartments anew on each cab change
	ggList.clear();
	btList.clear();
	blinds.clear();

	std::string token;
	Parser.getTokens();
	Parser >> token;
	if (token == "cablight:")
	{
		Parser.getTokens(9, false);
		// the nine values (dimm, intlit and intlitlow, r g b each) are read but not used
		Parser.getTokens();
		Parser >> token;
	}
	// a word instead of the number (a typo in the .mmd) is logged and taken as 0, instead of the exception ending the game
	CabPos1.x = static_cast<float>(data_number::read_from(token, 0.0, "cab position", Parser, logtype::model));
	Parser.getTokens(5, false);
	Parser >> CabPos1.y >> CabPos1.z >> CabPos2.x >> CabPos2.y >> CabPos2.z;

	bEnabled = true;
	bOccupied = true;
}

TGauge &TCab::Gauge(int n)
{ // returns the control animated by motion
	if (n < 0)
	{
		ggList.emplace_back();
		return ggList.back();
	}
	else
	{
		return ggList[n];
	}
};

TButton &TCab::Button(int n)
{ // returns the control animated by a choice of 1 of 2
	if (n < 0)
	{
		btList.emplace_back();
		return btList.back();
	}
	else
	{
		return btList[n];
	}
};

void TCab::Update(bool const Power)
{ // reads the parameters and sets the animations of the submodels
	for (auto &gauge : ggList)
	{
		// isometric animations
		gauge.UpdateValue(); // read the parameter and convert it into an angle
		gauge.Update(); // set the animation
	}

	for (auto &button : btList)
	{
		// two-state animations
		button.Update(Power); // read the parameter and choose the submodel
	}
};
