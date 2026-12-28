/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the points of the train protection as the scenery gives them: their entries read and written, what they tell the trains

#include "stdafx.h"
#include "world/TrackPointDefinition.h"

#include "utilities/parser.h"

#include <algorithm>
#include <array>
#include <format>
#include <string>
#include <utility>

namespace
{

struct FacingName
{
	TrackPointFacing facing;
	std::string_view name;
};

constexpr std::array<FacingName, 3> kFacingNames{{{TrackPointFacing::both, "both"}, {TrackPointFacing::along, "along"}, {TrackPointFacing::against, "against"}}};

glm::dvec3 readVector(cParser &Input)
{
	glm::dvec3 vector{0.0};
	Input.getTokens(3);
	Input >> vector.x >> vector.y >> vector.z;
	return vector;
}

// the name of a cell or a track, none for empty
std::string nameOf(std::string Name)
{
	if (Name == "none")
		Name.clear();
	return Name;
}

// the properties of the model, a vector each
constexpr std::array<std::string_view, 3> kModelProperties{"offset", "rotation", "scale"};

// the properties of a word each
constexpr std::array<std::string_view, 10> kWordProperties{"track", "memcell", "signal", "event", "eventalong", "eventagainst", "facing", "system", "kind", "eventif"};

// the model block, after its keyword. returns: the token it ended with, endmodel unless the entry ended first
std::string readModel(cParser &Input, TrackPointModel &Model, std::vector<std::string> &Problems)
{
	Model.file = Input.getToken<std::string>();
	Model.skin = Input.getToken<std::string>();
	if (Model.skin.empty())
		Model.skin = "none";
	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "endmodel" && token != "endtrackpoint")
	{
		if (std::ranges::find(kModelProperties, token) != kModelProperties.end())
			SetTrackPointModelProperty(Model, token, readVector(Input));
		else
			Problems.emplace_back(std::format("unknown property of its model: \"{}\"", token));
		token = Input.getToken<std::string>();
	}
	if (token != "endmodel")
		Problems.emplace_back("its model isn't closed with \"endmodel\"");
	return token;
}

// a property of the entry, after its keyword. returns: false once the entry ended within it
bool readProperty(cParser &Input, std::string const &Token, TrackPointDefinition &Definition, std::vector<std::string> &Problems)
{
	if (std::ranges::find(kWordProperties, Token) != kWordProperties.end())
		SetTrackPointProperty(Definition, Token, Input.getToken<std::string>(), Problems);
	else if (Token == "data")
	{
		auto key{Input.getToken<std::string>()};
		auto value{Input.getToken<std::string>(false)};
		Definition.data.emplace_back(std::move(key), std::move(value));
	}
	else if (Token == "model")
	{
		TrackPointModel model;
		auto const last{readModel(Input, model, Problems)};
		Definition.model = std::move(model);
		return last != "endtrackpoint";
	}
	else
		Problems.emplace_back(std::format("unknown property \"{}\"", Token));
	return true;
}

// a value of the data as the entry writes it: in quotes when it has a character which ends a word, or the start of
// a comment, so it's read back whole
std::string valueText(std::string const &Value)
{
	if (Value.find_first_of(" \t;") != std::string::npos || Value.find("//") != std::string::npos || Value.find("/*") != std::string::npos)
		return std::format("\"{}\"", Value);
	return Value;
}

std::string vectorText(glm::dvec3 const &Vector)
{
	return std::format("{} {} {}", Vector.x, Vector.y, Vector.z);
}

} // namespace

void SetTrackPointProperty(TrackPointDefinition &Definition, std::string_view const Property, std::string Word, std::vector<std::string> &Problems)
{
	if (Property == "track")
		Definition.track = nameOf(std::move(Word));
	else if (Property == "facing")
	{
		if (auto const facing{TrackPointFacingNamed(Word)}; facing.has_value())
			Definition.facing = *facing;
		else
			Problems.emplace_back(std::format("unknown facing \"{}\"", Word));
	}
	else if (Property == "system")
	{
		if (auto const system{physics::AtpSystemNamed(Word)}; system.has_value())
			Definition.system = *system;
		else
			Problems.emplace_back(std::format("unknown system \"{}\"", Word));
	}
	else if (Property == "kind")
		Definition.kind = std::move(Word);
	else if (Property == "memcell")
		Definition.memcell = nameOf(std::move(Word));
	else if (Property == "signal")
		Definition.signal = nameOf(std::move(Word));
	else if (Property == "event")
		Definition.event = nameOf(std::move(Word));
	else if (Property == "eventalong")
		Definition.eventAlong = nameOf(std::move(Word));
	else if (Property == "eventagainst")
		Definition.eventAgainst = nameOf(std::move(Word));
	else if (Property == "eventif")
	{
		if (Word != "any" && Word != "read")
			Problems.emplace_back(std::format("unknown condition of its events \"{}\"", Word));
		Definition.eventIfRead = Word == "read";
	}
}

void SetTrackPointModelProperty(TrackPointModel &Model, std::string_view const Property, glm::dvec3 const &Value)
{
	if (Property == "offset")
		Model.offset = Value;
	else if (Property == "rotation")
		Model.rotation = Value;
	else if (Property == "scale")
		Model.scale = Value;
}

std::string_view TrackPointFacingName(TrackPointFacing const Facing)
{
	auto const found{std::ranges::find(kFacingNames, Facing, &FacingName::facing)};
	return found != kFacingNames.end() ? found->name : std::string_view{"both"};
}

std::optional<TrackPointFacing> TrackPointFacingNamed(std::string_view const Name)
{
	auto const found{std::ranges::find(kFacingNames, Name, &FacingName::name)};
	if (found == kFacingNames.end())
		return std::nullopt;
	return found->facing;
}

bool TrackPointReadBy(TrackPointFacing const Facing, bool const Along)
{
	switch (Facing)
	{
	case TrackPointFacing::along: return Along;
	case TrackPointFacing::against: return false == Along;
	default: return true;
	}
}

TrackPointModel ShpResonatorModel()
{
	// rezonator.inc: the model 0.1 m to the right of the axis, turned about, in a frame turned as a signal facing the trains
	TrackPointModel model;
	model.file = "pkp/rezonator.t3d";
	model.offset = {0.1, 0.0, 0.0};
	model.rotation = {0.0, 180.0, 0.0};
	return model;
}

TrackPointModel EtcsBaliseModel()
{
	TrackPointModel model;
	model.file = "przytorowe/etcs_balisa";
	model.offset = {0.0, -0.17, 0.0};
	return model;
}

TrackPointDefinition ReadTrackPoint(cParser &Input, std::vector<std::string> &Problems)
{
	TrackPointDefinition definition;
	definition.position = readVector(Input);
	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "endtrackpoint")
	{
		if (false == readProperty(Input, token, definition, Problems))
			return definition;
		token = Input.getToken<std::string>();
	}
	if (token.empty())
		Problems.emplace_back("the entry isn't closed with \"endtrackpoint\"");
	return definition;
}

std::string TrackPointText(TrackPointDefinition const &Definition, glm::dvec3 const &Offset)
{
	auto text{std::format("trackpoint {}", vectorText(Definition.position - Offset))};
	if (false == Definition.track.empty())
		text += std::format(" track {}", Definition.track);
	text += std::format(" facing {} system {}", TrackPointFacingName(Definition.facing), physics::AtpSystemName(Definition.system));
	if (false == Definition.kind.empty())
		text += std::format(" kind {}", Definition.kind);
	if (false == Definition.memcell.empty())
		text += std::format(" memcell {}", Definition.memcell);
	if (false == Definition.signal.empty())
		text += std::format(" signal {}", Definition.signal);
	// an empty key or value can't be read back: the parser would take the next keyword for it
	for (auto const &[key, value] : Definition.data)
		if (false == key.empty() && false == value.empty())
			text += std::format(" data {} {}", key, valueText(value));
	for (auto const &[keyword, name] : {std::pair{"event", &Definition.event}, std::pair{"eventalong", &Definition.eventAlong}, std::pair{"eventagainst", &Definition.eventAgainst}})
		if (false == name->empty())
			text += std::format(" {} {}", keyword, *name);
	if (Definition.eventIfRead)
		text += " eventif read";
	// a model without a file can't be read back either
	if (Definition.model.has_value() && false == Definition.model->file.empty())
	{
		auto const &model{*Definition.model};
		text += std::format(" model {} {} offset {} rotation {} scale {} endmodel", model.file, model.skin.empty() ? std::string{"none"} : model.skin, vectorText(model.offset), vectorText(model.rotation),
		                    vectorText(model.scale));
	}
	text += " endtrackpoint";
	return text;
}

std::vector<std::string> TrackPointEvents(TrackPointDefinition const &Definition, bool const Along, bool const Read)
{
	std::vector<std::string> names;
	if (Definition.eventIfRead && false == Read)
		return names;
	auto const &directed{Along ? Definition.eventAlong : Definition.eventAgainst};
	for (auto const *name : {&Definition.event, &directed})
		if (false == name->empty())
			names.push_back(*name);
	return names;
}

physics::AtpTelegram TrackPointTelegram(TrackPointDefinition const &Definition, std::string_view const Name, bool const Along)
{
	physics::AtpTelegram telegram;
	telegram.system = Definition.system;
	telegram.point = Name;
	telegram.kind = Definition.kind;
	telegram.signal = Definition.signal;
	for (auto const &[key, value] : Definition.data)
		telegram.data.insert_or_assign(key, value);
	telegram.along = Along;
	return telegram;
}
