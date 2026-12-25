#include "stdafx.h"
#include "doctest.h"
#include "signalling/signallingsystem.h"
#include "vehicle/signalscope.h"

#include <string>

// how far the speed of a signal holds for the driver of a train past it (vehicle/signalscope.h)

namespace {

using signal_scope::SpeedEnd;

signalling::Head headOf(signalling::SignalKind const Kind = signalling::SignalKind::main) {
	signalling::Head head;
	head.kind = Kind;
	head.lamps = "zpcpb";
	head.stripes = "z";
	return head;
}

SpeedEnd endOf(std::string const &Name, signalling::Head const &Signal) {
	auto const &system{*signalling::Find("pl.ie1")};
	return signal_scope::EndOf(system.Interpret(signalling::Aspect{Name}, Signal), Signal);
}

} // namespace

TEST_CASE("a reduced speed of a signal ends past its switches, and the line speed nowhere") {
	auto const head{headOf()};
	for (auto const *const aspect : {"S6", "S9", "S10", "S13"})
		CHECK(endOf(aspect, head) == SpeedEnd::switches);
	for (auto const *const aspect : {"S1", "S2", "S5", ""})
		CHECK(endOf(aspect, head) == SpeedEnd::unknown);
}

TEST_CASE("the substitute signal holds to the next signal from an entry signal, to the end of the switches from an exit one") {
	auto entry{headOf()};
	entry.entry = true;
	CHECK(endOf("Sz", entry) == SpeedEnd::nextSignal);
	auto exit{headOf()};
	exit.exit = true;
	CHECK(endOf("Sz", exit) == SpeedEnd::switches);
	CHECK(endOf("S10", exit) == SpeedEnd::switches);
	// the head doesn't tell which it is: the driver goes on as at any other signal
	CHECK(endOf("Sz", headOf()) == SpeedEnd::unknown);
}

TEST_CASE("the switches of a signal are left once none of those found is ahead") {
	signal_scope::SwitchArea area;
	area.Enter();
	// none in the scan yet
	CHECK_FALSE(area.Left(false));
	CHECK_FALSE(area.Left(true));
	CHECK_FALSE(area.Left(true));
	CHECK(area.Left(false));
	// the next signal has switches of its own
	area.Enter();
	CHECK_FALSE(area.Left(false));
	signal_scope::SwitchArea loaded;
	loaded.Restore(true);
	CHECK(loaded.Left(false));
}
