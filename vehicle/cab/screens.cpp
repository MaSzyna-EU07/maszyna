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

// the screens of the cab

#include "stdafx.h"
#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/mainctrlact.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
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
#include <array>
#include <format>
#include "vehicle/cab/internal.h"


void TTrain::update_screens(double dt)
{
	for (auto &screen : m_screens)
	{
		if (screen.updatetimecounter >= 0)
			screen.updatetimecounter += dt;

		if (screen.updatetimecounter <= screen.updatetime)
			continue;

		screen.updatetimecounter = screen.updatetime > 0 ? 0 : -1;

		auto state_dict = GetTrainState(screen.parameters);

		state_dict->insert("touches", *screen.touch_list);
		screen.touch_list->clear();

		Application.request({screen.script, state_dict, screen.rt});
	}
}

void TTrain::update_script_screens()
{
	auto &queue{Application.screens()};
	for (auto const &entry : m_scriptscreens)
	{
		if (false == queue.due(*entry.screen))
		{
			continue;
		}
		auto input{GetTrainState(entry.parameters)};
		input->insert("touches", *entry.touch_list);
		entry.touch_list->clear();
		queue.submit(entry.screen, std::move(input), id());
	}
}

bool TTrain::find_screen_surface(std::string const &Target, std::string_view const Kind, TSubModel *&Submodel, ITexture *&Texture) const
{
	if (DynamicObject->mdKabina)
		Submodel = DynamicObject->mdKabina->GetFromName(Target);
	else if (DynamicObject->mdLowPolyInt)
		Submodel = DynamicObject->mdLowPolyInt->GetFromName(Target);
	else
		Submodel = nullptr;
	if (Submodel == nullptr)
	{
		WriteLog(std::format("{}: submodel {} not found - Ignoring screen", Kind, Target));
		return false;
	}
	auto const material{Submodel->GetMaterial()};
	if (material <= 0)
	{
		// the submodel has no texture or a replaceable one - not supported
		WriteLog(std::format("{}: invalid texture id {} - Ignoring screen", Kind, material));
		return false;
	}

	Texture = &GfxRenderer->Texture(GfxRenderer->Material(material)->GetTexture(0));
	return true;
}

void TTrain::load_script_screen(cParser &Parser, script_language const Language)
{
	script_screen_entry entry;
	// the block is read whole even when the script screens are off
	entry.config.deserialize(Parser);
	if (entry.config.script.empty())
	{
		return;
	}
	if (auto path{script_screens::screen_script_path(DynamicObject->asBaseDir, entry.config.script)}; path.has_value())
	{
		entry.config.script = std::move(*path);
	}
	else
	{
		ErrorLog(std::format("Bad script screen: \"{}\" leads outside the game's folder", entry.config.script));
		return;
	}

	TSubModel *submodel{nullptr};
	ITexture *texture{nullptr};
	auto &queue{Application.screens()};
	if (false == queue.runs(Language))
	{
		// the screens of the language are off
		return;
	}
	if (entry.config.target != "none" &&
	    false == find_screen_surface(entry.config.target, Language == script_language::lua ? "Lua Screen" : "WASM Screen", submodel, texture))
	{
		return;
	}

	entry.screen = queue.acquire({.kind = script_screen_kind::cab,
	                              .language = Language,
	                              .script = entry.config.script,
	                              .key = std::format("cab:{}:{}:{}", DynamicObject->name(), entry.config.target, entry.config.script),
	                              .texture = texture,
	                              .frames = entry.config.frames});
	if (entry.screen == nullptr)
	{
		return;
	}
	if (texture != nullptr)
	{
		// the surface isn't released if the user spends long time outside the cab, only after the cab is gone
		entry.kept_texture = texture->keep();
		texture->create();
	}
	if (false == entry.config.parameters.empty())
	{
		entry.parameters = dictionary_source(entry.config.parameters);
	}
	entry.touch_list = std::make_shared<std::vector<glm::vec2>>();
	if (submodel != nullptr)
	{
		submodel->screen_touch_list = entry.touch_list;
	}
	m_scriptscreens.emplace_back(std::move(entry));
}

namespace
{

// the scripts of the radiotelephones are told by their names: nothing else in the .mmd says what a screen is
bool drawsRadio(std::string const &script)
{
	auto const name{ToLower(script)};
	return std::ranges::any_of(std::array{"koliber", "pyrylandia", "radiotelefon"}, [&name](char const *radio) { return name.find(radio) != std::string::npos; });
}

} // namespace

std::vector<TTrain::SharedScreen> TTrain::SharedScreens() const
{
	auto *const model{DynamicObject->mdKabina ? DynamicObject->mdKabina : DynamicObject->mdLowPolyInt};
	std::vector<SharedScreen> result;
	// named after the submodel it is on
	auto const add = [&result, model](std::string const &target, std::string const &source, std::shared_ptr<python_rt> const &python, std::shared_ptr<script_screen> const &script, std::shared_ptr<std::vector<glm::vec2>> const &touches)
	{
		if (target == "none" || model == nullptr)
			return;
		if (auto const *submodel{model->GetFromName(target)}; submodel != nullptr)
			result.emplace_back(target, python, script, touches, model, submodel->GetMaterial(), drawsRadio(source));
	};
	for (auto const &screen : m_screens)
		add(screen.target, screen.script, screen.rt, nullptr, screen.touch_list);
	for (auto const &entry : m_scriptscreens)
		add(entry.config.target, entry.config.script, nullptr, entry.screen, entry.touch_list);
	return result;
}

const TTrain::screenentry_sequence &TTrain::get_screens()
{
	update_screens(Timer::GetDeltaTime());
	return m_screens;
}
