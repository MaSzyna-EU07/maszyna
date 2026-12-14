/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vocabulary of the automatic train protection (ATP): the systems a point along the track belongs to, and what such a point
// tells the vehicle whose antenna runs over it. the points are the trackpoint nodes of the scenery (world/TrackPoint.h), the
// equipment on board is physics::Atp (physics/components/atp.h)

#pragma once

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>

#include "physics/etcs/etcstypes.h"

namespace physics
{

// the systems of the train protection. a point is read only by a vehicle which carries its system. a new system gets its value
// here, its name in AtpSystemName(), and its unit on board in physics::Atp
enum class AtpSystem
{
	shp, // the Polish SHP: a track resonator sets off the cab signal, which the driver acknowledges
	etcs // the European train control system: its balise groups give the movement authority in level 1, the levels to change to
};

// the name of the system in the scenery files (trackpoint ... system <name>), lower case
std::string_view AtpSystemName(AtpSystem const System);
// the system of the name, as the scenery files give it, in any case. none for a name of no system
std::optional<AtpSystem> AtpSystemNamed(std::string_view const Name);

// what a point along the track tells the vehicle whose antenna runs over it
struct AtpTelegram
{
	AtpSystem system{AtpSystem::shp};
	std::string point; // the name of the point, for the log
	std::string kind; // what the point is within its system; empty for a system of points of a single kind (SHP)
	std::string signal; // the signal the point belongs to, the one it stands before; empty for none
	std::map<std::string, std::string, std::less<>> data; // the static data written into the point
	// the memory cell of a point the scenery switches (a signal ahead of it, a level crossing): what it holds at the moment
	bool switched{false}; // the point has a cell, the three below are its content
	std::string cellText;
	double cellValue1{0.0};
	double cellValue2{0.0};
	bool along{true}; // the antenna ran over the point towards the end of the path of its track (Point2), against it otherwise
	// of a balise group of the ETCS: what it tells the train, worked out by the track as the train runs over it
	std::optional<EtcsMessage> etcs;
};

} // namespace physics
