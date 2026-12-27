/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <functional>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <glm/vec3.hpp>

class cParser;
struct config_setting;
namespace world_load {
class Fields;
}

// the values of the statements of a scenario as the loader takes them: from the text (Read...(), which reads a statement from the word
// after its keyword, as state_serializer::deserialize_...() did) and from the fields of their records (...Of(), world/worldload.h, in the
// order of the form of the type, world/worldsourcescenario.cpp). both go to the same function (Apply...() here, or the serializer's Load...()
// where it needs the scene), which has the defaults, the limits, the messages and the order of the game: the values hold what the
// statement says, not what the game makes of it
namespace scenario_values {

// a number as the statement has it: the number, or the word the game reads in its place, which it logs where it uses the value
using FloatWord = std::variant<float, std::string>;

// atmo: the range of the fog, and the overcast where it is given (the colours of old the game reads past)
struct Atmo {
	double fogStart{0.0};
	double fogEnd{0.0};
	std::optional<FloatWord> overcast;
	friend bool operator==(Atmo const &, Atmo const &) = default;
};
// reads the statement to endatmo; Where gets the place of an overcast which isn't a number, for its message
Atmo ReadAtmo(cParser &input, std::string &where);
Atmo AtmoOf(world_load::Fields &fields);
// the fog drawn in its range, and the overcast; Where names the statement for the message of an overcast which isn't a number
void ApplyAtmo(Atmo const &values, std::function<std::string()> const &where);

// camera: a place of the free camera, its turn in degrees, and its number (-1 for the next one)
struct Camera {
	glm::dvec3 position{0.0};
	glm::dvec3 angles{0.0};
	int number{-1};
	friend bool operator==(Camera const &, Camera const &) = default;
};
Camera ReadCamera(cParser &input);
Camera CameraOf(world_load::Fields &fields);
void ApplyCamera(Camera const &values);

// sky: the model of the sky
struct Sky {
	std::string model;
	friend bool operator==(Sky const &, Sky const &) = default;
};
// reads the model; the loader reads past the rest, to endsky
Sky ReadSky(cParser &input);
Sky SkyOf(world_load::Fields &fields);
void ApplySky(Sky const &values);

// time: the hour and the minute of the start, each where the statement gives it (the clock keeps its own otherwise)
struct Time {
	std::optional<int> hour;
	std::optional<int> minute;
	friend bool operator==(Time const &, Time const &) = default;
};
// reads the word h:mm; the loader reads past the rest, to endtime
Time ReadTime(cParser &input);
Time TimeOf(world_load::Fields &fields);
// sets the clock of the scenario; the loader sets up the time after it (state_serializer::LoadTime())
void ApplyTime(Time const &values);

// lua: the script, relative to the folder of the scenery
struct Lua {
	std::string file;
	friend bool operator==(Lua const &, Lua const &) = default;
};
Lua ReadLua(cParser &input);
Lua LuaOf(world_load::Fields &fields);

// light, description and test: sections of old the game reads past; the fields of a record of one, passed over
void PassOldOf(world_load::Fields &fields);

// trainset: its name (its timetable), the track of its first vehicle, its place there and its speed
struct Trainset {
	std::string name;
	std::string track;
	float offset{0.f};
	float velocity{0.f};
	friend bool operator==(Trainset const &, Trainset const &) = default;
};
Trainset ReadTrainset(cParser &input);

// assignment: the texts shown to the player, by their languages, in their order
struct Assignment {
	std::vector<std::pair<std::string, std::string>> texts;
	friend bool operator==(Assignment const &, Assignment const &) = default;
};
Assignment ReadAssignment(cParser &input);

// a vehicle, from its folder on: alone with its track and speed, in a trainset with its couplings to the one ahead (the track and the
// speed are the trainset's); the load, and the destination where it is read with the rest
struct Vehicle {
	std::string folder;
	std::string skin;
	std::string mmd;
	// alone: its track, its speed
	std::string track;
	float velocity{0.f};
	double offset{0.0};
	std::string driver;
	// the couplings by their bits as written (negative: can't be uncoupled), and the parameters after them (3.<parameters>)
	int coupling{3};
	std::string parameters;
	int loadCount{0};
	std::string loadType;
	std::optional<std::string> destination;
	friend bool operator==(Vehicle const &, Vehicle const &) = default;
};
// the text reads the vehicle up to its load; Ended is set where enddynamic came in place of the type of the load, which ends it there.
// the destination after the load the loader reads from the text once the vehicle is made, as the game did
Vehicle ReadVehicle(cParser &input, bool inTrainset, bool &ended);

// the header of the node of a vehicle: its ranges and its name as the parser gives it
struct Node {
	double rangeMax{0.0};
	double rangeMin{0.0};
	std::string name;
	friend bool operator==(Node const &, Node const &) = default;
};
// a vehicle alone, of the fields of its record
struct PlacedVehicle {
	Node node;
	Vehicle vehicle;
	friend bool operator==(PlacedVehicle const &, PlacedVehicle const &) = default;
};
PlacedVehicle VehicleOf(world_load::Fields &fields);

// a trainset whole, of the fields of its record: the header, reversed, the vehicles, the assignment
struct TrainsetRecord {
	Trainset header;
	bool reversed{false};
	std::vector<PlacedVehicle> vehicles;
	// the line of each vehicle, counted from that of the trainset
	std::vector<std::size_t> lines;
	std::optional<Assignment> assignment;
	friend bool operator==(TrainsetRecord const &, TrainsetRecord const &) = default;
};
TrainsetRecord TrainsetOf(world_load::Fields &fields);

// config: the words of the block as its record holds them (world_source_scenario::ConfigType()), the keys and their values in
// their order, each word quoted where the block had it quoted (a space, a ';' or a comment in it; the record takes a value starting with
// a letter for a key): what the parser of eu07.ini reads (global_settings::ConfigParseScenery())
std::string ConfigText(std::span<config_setting const> settings);

} // namespace scenario_values
