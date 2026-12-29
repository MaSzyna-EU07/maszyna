/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotcab.h"

#include <algorithm>
#include <format>

namespace simulation::snapshot {

void set_cab(record &Entry, cab_state const &State)
{
	for (std::size_t cab{0}; cab < State.lights.size(); ++cab)
		Entry.set(std::format("light{}", cab), State.lights[cab].on).set(std::format("light{}dimmed", cab), State.lights[cab].dimmed);
	Entry.set("instrumentlight", State.instruments).set("desklight", State.desk).set("timetablelight", State.timetable);
	Entry.set("radiovolume", State.radio_volume);
	Entry.set("fmpower", State.fm_power).set("fmvolume", State.fm_volume);
	if (State.fm_dial.has_value())
		Entry.set("fmdial", *State.fm_dial);
}

cab_state read_cab(record const &Entry, cab_state Now)
{
	for (std::size_t cab{0}; cab < Now.lights.size(); ++cab)
	{
		Entry.get(std::format("light{}", cab), Now.lights[cab].on);
		Entry.get(std::format("light{}dimmed", cab), Now.lights[cab].dimmed);
	}
	Entry.get("instrumentlight", Now.instruments);
	Entry.get("desklight", Now.desk);
	Entry.get("timetablelight", Now.timetable);
	Entry.get("radiovolume", Now.radio_volume, 0.f, 1.f);
	Entry.get("fmpower", Now.fm_power);
	Entry.get("fmvolume", Now.fm_volume, 0.f, 1.f);
	if (auto dial{0.f}; Entry.get("fmdial", dial, 0.f, 100.f))
		Now.fm_dial = dial;
	return Now;
}

bool driven_by_ai(document const &Document, std::string_view const Vehicle)
{
	auto const drivers{Document.of("driver")};
	auto const driver{std::ranges::find_if(drivers, [Vehicle](record const *Driver) { return Driver->name == Vehicle; })};
	// not read with get(): a value which is neither is told of once, as the driver is put back
	return driver != drivers.end() && (*driver)->text("ai") == "1";
}

void set_free_camera(record &Entry, free_camera const &Camera)
{
	Entry.set("x", Camera.position.x).set("y", Camera.position.y).set("z", Camera.position.z);
	Entry.set("pitch", Camera.angle.x).set("yaw", Camera.angle.y).set("roll", Camera.angle.z);
}

std::optional<free_camera> read_free_camera(document const &Document)
{
	auto const entries{Document.of("camera")};
	if (entries.empty())
		return std::nullopt;
	auto const &entry{*entries.front()};
	free_camera camera;
	auto const placed{entry.get("x", camera.position.x) && entry.get("y", camera.position.y) && entry.get("z", camera.position.z)};
	auto const turned{entry.get("pitch", camera.angle.x) && entry.get("yaw", camera.angle.y) && entry.get("roll", camera.angle.z)};
	return placed && turned ? std::optional{camera} : std::nullopt;
}

} // namespace simulation::snapshot
