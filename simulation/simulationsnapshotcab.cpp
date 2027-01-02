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

#include "vehicle/driverorders.h"

#include <algorithm>
#include <format>
#include <limits>
#include <vector>

namespace simulation::snapshot {

namespace {

void set_blinds(record &Entry, cab_state const &State)
{
	for (std::size_t cab{0}; cab < State.blinds.size(); ++cab)
	{
		std::vector<double> const positions(State.blinds[cab].begin(), State.blinds[cab].end());
		if (false == positions.empty())
			Entry.set_numbers(std::format("blinds{}", cab), positions);
	}
}

void read_blinds(record const &Entry, cab_state &Now)
{
	for (std::size_t cab{0}; cab < Now.blinds.size(); ++cab)
	{
		auto const key{std::format("blinds{}", cab)};
		auto const positions{Entry.numbers(key)};
		if (positions.empty())
			continue;
		if (std::ranges::any_of(positions, [](double const Position) { return Position < 0.0 || Position > 1.0; }))
			Entry.refuse(key, "a blind is between 0 and 1");
		else
			Now.blinds[cab].assign(positions.begin(), positions.end());
	}
}

} // namespace

void set_cab(record &Entry, cab_state const &State)
{
	for (std::size_t cab{0}; cab < State.lights.size(); ++cab)
		Entry.set(std::format("light{}", cab), State.lights[cab].on).set(std::format("light{}dimmed", cab), State.lights[cab].dimmed);
	set_blinds(Entry, State);
	Entry.set("instrumentlight", State.instruments).set("desklight", State.desk).set("timetablelight", State.timetable);
	Entry.set("radiovolume", State.radio_volume);
	Entry.set("fmpower", State.fm_power).set("fmvolume", State.fm_volume);
	if (State.fm_dial.has_value())
		Entry.set("fmdial", *State.fm_dial);
	if (State.measured_distance.has_value())
		Entry.set("measureddistance", *State.measured_distance);
	if (State.measurement_press.has_value())
		Entry.set("measurementpress", *State.measurement_press);
}

cab_state read_cab(record const &Entry, cab_state Now)
{
	for (std::size_t cab{0}; cab < Now.lights.size(); ++cab)
	{
		Entry.get(std::format("light{}", cab), Now.lights[cab].on);
		Entry.get(std::format("light{}dimmed", cab), Now.lights[cab].dimmed);
	}
	read_blinds(Entry, Now);
	Entry.get("instrumentlight", Now.instruments);
	Entry.get("desklight", Now.desk);
	Entry.get("timetablelight", Now.timetable);
	Entry.get("radiovolume", Now.radio_volume, 0.f, 1.f);
	Entry.get("fmpower", Now.fm_power);
	Entry.get("fmvolume", Now.fm_volume, 0.f, 1.f);
	if (auto dial{0.f}; Entry.get("fmdial", dial, 0.f, 100.f))
		Now.fm_dial = dial;
	// a cab without the sound which ends the measurement goes on with it, so it can be of a long way
	if (auto distance{0.f}; Entry.get("measureddistance", distance, 0.f, 1.0e7f))
		Now.measured_distance = distance;
	if (auto left{0.f}; Entry.get("measurementpress", left, 0.f, 3600.f))
		Now.measurement_press = left;
	return Now;
}

bool driven_by_ai(document const &Document, std::string_view const Vehicle)
{
	auto const drivers{Document.of("driver")};
	auto const driver{std::ranges::find_if(drivers, [Vehicle](record const *Driver) { return Driver->name == Vehicle; })};
	// not read with get(): a value which is neither is told of once, as the driver is put back
	return driver != drivers.end() && (*driver)->text("ai") == "1";
}

bool makes_ai_driver(record const &Entry)
{
	// not read with get(), as in driven_by_ai(): the driver made reads the entry, and tells of what's refused
	auto const whole = [](double const Number, int const Min, int const Max) { return whole_number(Number, Min, Max).has_value(); };
	auto const single = [&Entry, &whole](std::string_view const Key, int const Min, int const Max) {
		auto const number{text_number(Entry.text(Key))};
		return number.has_value() && whole(*number, Min, Max);
	};
	// every order there is, as bits (DriverOrders)
	constexpr int every_order{(static_cast<int>(DriverOrder::jumpToFirstOrder) << 1) - 1};
	auto const orders{text_numbers(Entry.text("orders"))};
	return Entry.text("ai") == "1" && false == orders.empty() && std::ranges::all_of(orders, [&whole](double const Order) { return whole(Order, 0, every_order); }) &&
	       single("orderpos", 0, static_cast<int>(orders.size())) && single("flags", std::numeric_limits<int>::min(), std::numeric_limits<int>::max());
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
