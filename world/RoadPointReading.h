/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Road points (world/RoadPoint.h): what is read of an entry of the scenery, a crossing, a spawn point, a despawn point or a crosswalk,
// by the loader of the text (roadpoint_node::import_from()), the loader of the records (world/worldloadtracks.h) and the check of the
// records alike

#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

class cParser;

namespace roadpoint_reading {

struct Vehicle {
	std::string folder; // where the vehicle is defined, in the folder of the vehicles
	std::string skin;
	std::string type; // name of its definition files
	int load{0};
	std::string loadtype;
	bool operator==(Vehicle const &Other) const = default;
};

// what an entry gives a point, the defaults of a point where it doesn't give it
struct Values {
	glm::dvec3 position{0.0};
	// level crossing
	float clearance{6.f}; // distance along the road from the point to the places the vehicles stop at
	float warning{800.f}; // how far along the rails a train coming closes the crossing
	bool stoplines{true}; // lines are painted where the vehicles stop
	std::string memcell; // name of the memory cell the scenery tells the crossing by; empty: the one named after the crossing
	// point where vehicles appear
	float interval{20.f}; // seconds from a vehicle to the next
	float variation{0.5f}; // part of the interval which is drawn at random
	float velocity{50.f}; // speed the vehicles appear with, and are told to keep, km/h
	int count{6}; // how many vehicles of the point can be on the roads at a time. that many are made ready, drawn from the listed ones
	std::vector<Vehicle> vehicles;
	// point where vehicles are taken away
	float radius{2.f}; // vehicles on lanes this close to the point are taken
	// pedestrian crossing
	float length{4.f}; // how much of the road the stripes take along it
	bool operator==(Values const &Other) const = default;
};

struct Statement {
	Values values; // the position as written
	int copies{0}; // of each vehicle, the way the first sceneries with spawn points gave the size of the set
	bool counted{false}; // the count is given
	std::vector<std::string> problems; // what the log tells of the entry, in the order read
	bool operator==(Statement const &Other) const = default;
};

// how the log names the point of the kind (crossing, spawn, despawn, crosswalk) and the name
std::string Label(std::string_view Type, std::string_view Name);
// reads the entry past its kind (Type) up to and including its end word, end<Type>
void Read(cParser &Input, std::string_view Type, std::string_view Label, Statement &Output);

// the rules of Read(), which the loader of the records shares, each value as the parser reads it: the number a property sets (nullptr
// for a property of another kind), a whole number (count, copies), a word (stoplines, memcell; in lower case), and a vehicle of the words
// of its entry after its kind (in lower case), Rest those after its type up to its enddynamic
float *FloatProperty(Values &Values, std::string_view Property);
void SetWhole(Statement &Output, std::string_view Property, int Value);
void SetWord(Values &Values, std::string_view Property, std::string Word);
void AddVehicle(Values &Values, std::string Folder, std::string Skin, std::string Type, std::vector<std::string> const &Rest);

} // namespace roadpoint_reading
