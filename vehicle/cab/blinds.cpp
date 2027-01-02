/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the roller blinds of the cab (blind: in the .mmd): loaded, dragged, rolled up and shown

#include "stdafx.h"
#include "vehicle/cab/internal.h"
#include "utilities/Globals.h"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

// whether any of the blind rolled up is left to take hold of: the roller, or whatever of the submodel is behind its origin, or a
// submodel hung on it
bool canBeTaken(cab_blinds::Blind const &Blind)
{
	return Blind.submodel->ChildGet() != nullptr ||
	       std::ranges::any_of(Blind.submodel->geometry_positions(), [&Blind](glm::vec3 const &Position) { return glm::dot(Position, Blind.axis) < 0.f; });
}

} // namespace

void TTrain::loadBlind(cParser &Parser)
{
	std::vector<std::string> words;
	for (auto word{Parser.getToken<std::string>(true, "\n\r\t ,;")}; false == word.empty() && word != "}"; word = Parser.getToken<std::string>(true, "\n\r\t ,;"))
	{
		if (word != "{")
		{
			words.emplace_back(word);
		}
	}
	auto const definition{cab_blinds::Parse(words)};
	if (false == definition.has_value())
	{
		ErrorLog("Bad model: wrong blind: of the cab of \"" + DynamicObject->name() + "\", it needs { submodel axis length manual } or { submodel axis length cord submodel }, with the axis x, y or z and its sign",
		         logtype::model);
		return;
	}
	auto const find = [this](std::string const &Name) {
		auto *submodel{DynamicObject->mdKabina != nullptr ? DynamicObject->mdKabina->GetFromName(Name) : nullptr};
		if (submodel == nullptr)
		{
			ErrorLog("Bad model: failed to locate sub-model \"" + Name + "\" of a blind in the cab of \"" + DynamicObject->name() + "\"", logtype::model);
		}
		return submodel;
	};
	cab_blinds::Blind blind{.submodel = find(definition->submodel), .cord = definition->cord.empty() ? nullptr : find(definition->cord), .axis = definition->axis, .length = definition->length};
	if (blind.submodel == nullptr)
	{
		return;
	}
	// its origin stays at the roller, whatever the model is optimised to
	blind.submodel->WillBeAnimated();
	m_controlmapper.insertPart(*blind.submodel, "blind:");
	if (blind.cord != nullptr)
	{
		m_controlmapper.insertPart(*blind.cord, "blindcord:");
	}
	auto &cab{Cabine[iCabn]};
	// the definitions of the other cab are read for this one too: a submodel given again is the same blind
	if (auto const same{std::ranges::find(cab.blinds, blind.submodel, &cab_blinds::Blind::submodel)}; same != cab.blinds.end())
	{
		*same = blind;
		return;
	}
	cab.blinds.emplace_back(blind);
	if (cab.blindPositions.size() < cab.blinds.size())
	{
		cab.blindPositions.emplace_back(0.f);
	}
}

void TTrain::checkBlinds() const
{
	for (auto const &blind : Cabine[iCabn].blinds)
	{
		if (false == canBeTaken(blind))
		{
			ErrorLog("Bad model: blind \"" + blind.submodel->pName + "\" of the cab of \"" + DynamicObject->name() + "\" can't be taken with the mouse once rolled up, nothing of it is behind its origin",
			         logtype::model);
		}
	}
}

void TTrain::updateBlinds(double const Deltatime)
{
	auto &cab{Cabine[iCabn]};
	for (std::size_t i{0}; i < cab.blinds.size(); ++i)
	{
		auto &blind{cab.blinds[i]};
		auto &position{cab.blindPositions[i]};
		if (blind.rolling)
		{
			position = cab_blinds::RolledUp(position, blind.length, Deltatime);
		}
		if (position != blind.shown && blind.submodel->ClipAlong(blind.axis, position * blind.length))
		{
			blind.shown = position;
			DynamicObject->mdKabina->state_changed();
		}
	}
}

std::optional<TTrain::BlindGrip> TTrain::BlindAt(TSubModel const *Control) const
{
	auto const &blinds{Cabine[iCabn].blinds};
	for (auto const *submodel{Control}; submodel != nullptr; submodel = submodel->ParentGet())
	{
		auto const found{std::ranges::find_if(blinds, [submodel](cab_blinds::Blind const &Blind) { return Blind.submodel == submodel || Blind.cord == submodel; })};
		if (found != blinds.end())
		{
			return BlindGrip{static_cast<int>(found - blinds.begin()), found->cord == submodel};
		}
	}
	return std::nullopt;
}

cab_blinds::Drag TTrain::DragBlind(int const Index) const
{
	auto const &cab{Cabine[iCabn]};
	auto const &blind{cab.blinds[Index]};
	auto const position{cab.blindPositions[Index]};
	// the submodels are turned and moved only for the vehicle which has set them so
	auto const instance{std::exchange(TSubModel::iInstance, reinterpret_cast<std::uintptr_t>(DynamicObject))};
	auto const pose{blind.submodel->posed_transform()};
	TSubModel::iInstance = instance;
	auto const inview = [this, &pose, &blind](float const Distance) {
		auto const place{DynamicObject->GetWorldPosition(glm::vec3{pose * glm::vec4{blind.axis * Distance, 1.f}})};
		return glm::dvec3{GfxRenderer->Camera_View_Matrix() * glm::vec4{glm::vec3{place - GfxRenderer->Camera_Position()}, 1.f}};
	};
	// of its lower edge, where the hand takes it
	auto const travel{cab_blinds::OnScreen(inview(position * blind.length), inview(blind.length) - inview(0.f), glm::radians(Global.FieldOfView / std::max(Global.ZoomFactor, 0.01f)), Global.window_size.y)};
	return {travel, position, blind.cord != nullptr};
}

// the blind param2 dragged with the mouse to the position in param1, 0 rolled up .. 1 all the way down
void TTrain::OnCommand_blindset(TTrain *Train, command_data const &Command)
{
	auto &cab{Train->Cabine[Train->iCabn]};
	if (Command.action == GLFW_RELEASE || Command.param2 < 0.0 || Command.param2 >= static_cast<double>(cab.blinds.size()))
	{
		return;
	}
	auto const index{static_cast<std::size_t>(Command.param2)};
	auto const position{static_cast<float>(std::clamp(Command.param1, 0.0, 1.0))};
	// one with a cord is only pulled down by hand
	cab.blindPositions[index] = cab.blinds[index].cord != nullptr ? std::max(cab.blindPositions[index], position) : position;
}

// the cord of the blind param2 held: it rolls up till the cord is let go
void TTrain::OnCommand_blindroll(TTrain *Train, command_data const &Command)
{
	auto &blinds{Train->Cabine[Train->iCabn].blinds};
	if (Command.param2 < 0.0 || Command.param2 >= static_cast<double>(blinds.size()))
	{
		return;
	}
	auto &blind{blinds[static_cast<std::size_t>(Command.param2)]};
	blind.rolling = Command.action != GLFW_RELEASE && blind.cord != nullptr;
}
