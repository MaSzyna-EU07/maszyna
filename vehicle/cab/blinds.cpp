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

// whether there's anything to take hold of once the blind is rolled up: its grip, a submodel hung on it such as its bar, or the end
// of a sheet longer than the way it goes
bool canBeTaken(cab_blinds::Blind const &Blind)
{
	return Blind.grip != nullptr || Blind.submodel->ChildGet() != nullptr ||
	       std::ranges::any_of(Blind.submodel->geometry_positions(), [&Blind](glm::vec3 const &Position) { return glm::dot(Position, Blind.axis) > Blind.length; });
}

// the submodels are turned and moved only for the vehicle which has set them so: this one, for as long as it lives
class AnimatedFor
{
  public:
	explicit AnimatedFor(TDynamicObject const *Vehicle) : before{std::exchange(TSubModel::iInstance, reinterpret_cast<std::uintptr_t>(Vehicle))} {}
	~AnimatedFor() { TSubModel::iInstance = before; }
	AnimatedFor(AnimatedFor const &) = delete;
	AnimatedFor &operator=(AnimatedFor const &) = delete;

  private:
	std::uintptr_t before;
};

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
		ErrorLog("Bad model: wrong blind: of the cab of \"" + DynamicObject->name() + "\", it needs { submodel axis length manual } or { submodel axis length cord submodel }, with the axis x, y or z and its sign, and after that at most one grip submodel and one state 0..1",
		         logtype::model);
		return;
	}
	if (DynamicObject->mdKabina != nullptr && DynamicObject->mdKabina == DynamicObject->mdModel)
	{
		// the vehicles of the type share it, and the cut would be seen on all of them
		ErrorLog("Bad model: blind \"" + definition->submodel + "\" of the cab of \"" + DynamicObject->name() + "\" left out, the cab needs a model of its own and this one is in the main model of the vehicle",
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
	auto const findgiven = [&find](std::string const &Name) { return Name.empty() ? nullptr : find(Name); };
	cab_blinds::Blind blind{.submodel = find(definition->submodel),
	                        .cord = findgiven(definition->cord),
	                        .grip = findgiven(definition->grip),
	                        .axis = definition->axis,
	                        .length = definition->length,
	                        .state = definition->state};
	if (false == cab_blinds::Complete(*definition, blind))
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
	if (blind.grip != nullptr)
	{
		m_controlmapper.insertPart(*blind.grip, "blind:");
	}
	auto &cab{Cabine[iCabn]};
	// the definitions of the other cab are read for this one too: a submodel given again is the same blind
	if (auto const same{std::ranges::find(cab.blinds, blind.submodel, &cab_blinds::Blind::submodel)}; same != cab.blinds.end())
	{
		*same = blind;
		return;
	}
	cab.blinds.emplace_back(blind);
}

void TTrain::startBlinds()
{
	for (auto const &blind : Cabine[iCabn].blinds)
	{
		if (false == canBeTaken(blind))
		{
			ErrorLog("Bad model: blind \"" + blind.submodel->pName + "\" of the cab of \"" + DynamicObject->name() + "\" can't be taken with the mouse once rolled up, it has no grip, no bar hung on it and no sheet longer than its length",
			         logtype::model);
		}
	}
	updateBlinds(0.0);
}

void TTrain::updateBlinds(double const Deltatime)
{
	auto &blinds{Cabine[iCabn].blinds};
	auto &positions{DynamicObject->blindPositions[iCabn]};
	cab_blinds::Start(positions, blinds);
	AnimatedFor const vehicle{DynamicObject};
	for (std::size_t i{0}; i < blinds.size(); ++i)
	{
		auto &blind{blinds[i]};
		auto &position{positions[i]};
		if (blind.rolling)
		{
			position = cab_blinds::RolledUp(position, blind.length, Deltatime);
		}
		// what is left is further from the origin than what is rolled up, or nearer the other way
		if (auto const rolled{cab_blinds::RolledLength(position, blind.length)}; position != blind.shown && blind.submodel->ClipAlong(-blind.axis, -rolled))
		{
			blind.submodel->SetTranslate(-blind.axis * rolled);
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
		auto const found{std::ranges::find_if(blinds, [submodel](cab_blinds::Blind const &Blind) { return Blind.submodel == submodel || Blind.cord == submodel || Blind.grip == submodel; })};
		if (found != blinds.end())
		{
			return BlindGrip{static_cast<int>(found - blinds.begin()), found->cord == submodel};
		}
	}
	return std::nullopt;
}

cab_blinds::Drag TTrain::DragBlind(int const Index) const
{
	auto const &blind{Cabine[iCabn].blinds[Index]};
	AnimatedFor const vehicle{DynamicObject};
	auto const pose{blind.submodel->posed_transform()};
	auto const inview = [this, &pose, &blind](float const Distance) {
		auto const place{DynamicObject->GetWorldPosition(glm::vec3{pose * glm::vec4{blind.axis * Distance, 1.f}})};
		return glm::dvec3{GfxRenderer->Camera_View_Matrix() * glm::vec4{glm::vec3{place - GfxRenderer->Camera_Position()}, 1.f}};
	};
	// of its lower edge, where the hand takes it: the pose has the blind where it's moved to, with that edge at its length
	auto const travel{cab_blinds::OnScreen(inview(blind.length), inview(blind.length) - inview(0.f), glm::radians(Global.FieldOfView / std::max(Global.ZoomFactor, 0.01f)), Global.window_size.y)};
	return {travel, DynamicObject->blindPositions[iCabn][Index], blind.cord != nullptr};
}

// the blind param2 dragged with the mouse to the position in param1, 0 rolled up .. 1 all the way down
void TTrain::OnCommand_blindset(TTrain *Train, command_data const &Command)
{
	auto const &blinds{Train->Cabine[Train->iCabn].blinds};
	if (Command.action == GLFW_RELEASE || Command.param2 < 0.0 || Command.param2 >= static_cast<double>(blinds.size()))
	{
		return;
	}
	auto const index{static_cast<std::size_t>(Command.param2)};
	auto const position{static_cast<float>(std::clamp(Command.param1, 0.0, 1.0))};
	// one with a cord is only pulled down by hand
	auto &current{Train->DynamicObject->blindPositions[Train->iCabn][index]};
	current = blinds[index].cord != nullptr ? std::max(current, position) : position;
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
