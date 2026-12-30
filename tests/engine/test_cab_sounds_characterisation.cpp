// the sounds of the cab (vehicle/cab/sounds.cpp): what each of them is told in the states of the vehicle, the cab and the weather,
// kept as it was before TTrain::update_sounds() was split

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_cab.h"
#include "fake_sound.h"
#include "kept_text.h"

#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

constexpr std::string_view locomotive{"Param. Category=train M=80000 Mred=10000 Vmax=125 PWR=2000\n"
                                      "Dimensions: L=15.9 H=4.3 W=3.0 Cx=0.9\n"
                                      "Wheels: D=1.25 Tw=1.435 AIM=1000 Axle=Bo'Bo' BearingType=Roll\n"
                                      "Brake: BrakeValve=ESt3 NBpA=2 MaxBP=3.8 MaxLBP=3.8 BCN=4 BCR=0.2 BCD=0.15 BCM=4 HiPP=5.0 LoPP=3.5 Vv=0.8 BVV=100 MinCP=7.0 MaxCP=8.0 CompressorSpeed=0.05\n"
                                      "Cntrl. BrakeSystem=Pneumatic BCPN=6 BrakeDelays=GP BrakeHandle=FV4a LocBrakeHandle=FD1 LocalBrake=PneumaticBrake MCPN=10 SCPN=2\n"
                                      "Security: AwareSystem=Active,CabSignal AwareDelay=60 AwareMinSpeed=0 SoundSignalDelay=2 EmergencyBrakeDelay=3 RadioStop=Yes\n"};

using Slot = std::optional<sound_source> TTrain::*;

// the sounds of the cab the function looks after, by the names they have in the kept texts
std::vector<std::pair<std::string_view, Slot>> const &slots()
{
	static std::vector<std::pair<std::string_view, Slot>> const list{
	    {"local release", &TTrain::rsSBHiss}, {"local engage", &TTrain::rsSBHissU}, {"release", &TTrain::rsHiss},           {"fill", &TTrain::rsHissU},
	    {"emergency", &TTrain::rsHissE},      {"control", &TTrain::rsHissX},        {"timed", &TTrain::rsHissT},            {"blocks", &TTrain::rsBrake},
	    {"clock", &TTrain::rsFadeSound},      {"slip", &TTrain::dsbSlipAlarm},      {"wind", &TTrain::rsWindSound},         {"resonance", &TTrain::rsResonanceNoise},
	    {"running", &TTrain::rsRunningNoise}, {"hunting", &TTrain::rsHuntingNoise}, {"rain", &TTrain::m_rainsound},         {"hasler", &TTrain::dsbHasler},
	    {"shp", &TTrain::dsbBuzzerShp},       {"buzzer", &TTrain::dsbBuzzer},       {"distance", &TTrain::m_distancecounterclear}, {"radiostop", &TTrain::m_radiostop}};
	return list;
}

struct Loudness
{
	float offset{0.f};
	float factor{1.f};
};

void give(TTrain &Train, std::pair<std::string_view, Slot> const &Slot, bool const Combined, Loudness const &Gain, Loudness const &Pitch)
{
	auto &source{(Train.*Slot.second).emplace()};
	source.m_amplitudeoffset = Gain.offset;
	source.m_amplitudefactor = Gain.factor;
	source.m_frequencyoffset = Pitch.offset;
	source.m_frequencyfactor = Pitch.factor;
	auto &sound{test::sound(source)};
	sound = {};
	sound.name = Slot.first;
	sound.combined = Combined;
}

// the settings and the weather the sounds look at, as they were before the test once it's over
class Surroundings
{
  public:
	Surroundings() { test::takeJournal(); }
	~Surroundings()
	{
		FreeFlyModeFlag = m_freefly;
		Global.CabWindowOpen = m_window;
		Global.Weather = m_weather;
		Global.Overcast = m_overcast;
		test::forgetSounds();
		test::takeJournal();
	}
	Surroundings(Surroundings const &) = delete;
	Surroundings &operator=(Surroundings const &) = delete;

  private:
	bool m_freefly{FreeFlyModeFlag};
	bool m_window{Global.CabWindowOpen};
	std::string m_weather{Global.Weather};
	float m_overcast{Global.Overcast};
};

// a cab with every sound there is
class SoundedCab
{
  public:
	explicit SoundedCab(bool const Combined = false)
	{
		for (auto const &slot : slots())
		{
			give(cab.train(), slot, Combined, {0.1f, 0.8f}, {0.5f, 0.01f});
		}
		cab.drivenTrain(200.0);
		cab.physics().SetRadio(true);
		cab.track().iQualityFlag = 15;
		auto &shake{cab.vehicle().HuntingShake};
		shake.fadein_begin = 60.f;
		shake.fadein_end = 100.f;
		test::takeJournal(); // of the loading of the vehicle
	}

	std::string frame(std::string_view const Title)
	{
		cab.updateSounds(0.05);
		return std::format("{}\n{}  = pressure rate {} distance {}\n", Title, test::takeJournal(), test::number(cab.train().m_localbrakepressurechange), test::number(cab.state().distance));
	}
	physics::Vehicle &vehicle() { return cab.physics(); }
	void power(bool const On)
	{
		vehicle().lowVoltage.Set24vAvailableForTest(On);
		vehicle().lowVoltage.Set110vAvailableForTest(false);
	}

	Surroundings surroundings;
	test::Cab cab{std::string{locomotive}};
};

} // namespace

TEST_CASE("cab sounds: none there")
{
	Surroundings const surroundings;
	test::Cab cab{std::string{locomotive}};
	test::takeJournal();
	cab.updateSounds(0.05);
	cab.physics().lowVoltage.Set110vAvailableForTest(true);
	cab.physics().SetSpeedForTest(80.0);
	cab.updateSounds(0.05);
	CHECK(test::takeJournal().empty());
}

TEST_CASE("cab sounds: the independent brake")
{
	SoundedCab sounded;
	auto &pressure{sounded.vehicle().brakes.independentCylinderPressure};
	pressure = 0.5;
	auto text{sounded.frame("first")};
	for (auto const change : {0.0, 0.01, 0.05, 0.0, 0.0, -0.01, -0.06, -0.06, 0.0})
	{
		pressure += change;
		text += sounded.frame(std::format("by {}", test::number(change)));
	}
	sounded.vehicle().brakes.cylinderPressure = 3.0;
	pressure -= 0.1;
	text += sounded.frame("with the train brake on");
	for (Slot const slot : {&TTrain::rsSBHiss, &TTrain::rsSBHissU})
	{
		test::sound((sounded.cab.train().*slot).value()).gain = 0.052f;
	}
	pressure += 0.11;
	text += sounded.frame("fading out");
	text += sounded.frame("and out");
	test::checkKept("cab_independent_brake", text);
}

TEST_CASE("cab sounds: the driver's brake valve")
{
	using enum TBrakeHandle;
	std::string text;
	for (auto const kind : {FV4a, FVel6, M394})
	{
		SoundedCab sounded;
		sounded.vehicle().brakes.config.driverValveType = kind;
		text += std::format("kind {}\n{}", static_cast<int>(kind), sounded.frame("silent"));
		for (auto const &sounds : {std::array<double, 5>{0.4, 0.0, 0.0, 0.3, 0.0}, std::array<double, 5>{0.0, 2.0, 1.0, 0.0, 0.7}, std::array<double, 5>{}, std::array<double, 5>{-9.0, -9.0, -0.3, -0.3, -0.3}})
		{
			sounded.cab.valve() = sounds;
			sounded.vehicle().brakes.driverValveFlow = sounds[0] - sounds[1];
			text += sounded.frame("valve");
			text += sounded.frame("again");
		}
	}
	test::checkKept("cab_driver_valve", text);
}

TEST_CASE("cab sounds: the hiss of the driver's valve fades out, one with a sound for the end is ended by it")
{
	using enum TBrakeHandle;
	SoundedCab sounded;
	sounded.vehicle().brakes.config.driverValveType = FV4a;
	auto const &train{sounded.cab.train()};
	auto &faded{test::sound(train.rsHissE.value())};
	auto &ended{test::sound(train.rsHissT.value())};
	ended.ending = true;
	sounded.cab.valve() = std::array<double, 5>{1.0, 1.0, 1.0, 1.0, 1.0};
	sounded.frame("open");
	REQUIRE(faded.playing);
	REQUIRE(ended.playing);
	CHECK(faded.gain == doctest::Approx(0.45));
	sounded.cab.valve() = std::array<double, 5>{-9.0, -9.0, -9.0, -9.0, -9.0};
	sounded.frame("shut");
	CHECK_FALSE(ended.playing);
	CHECK(faded.playing);
	CHECK(faded.gain == doctest::Approx(0.45 * std::exp(-0.5)));
	auto frames{1};
	for (; faded.playing && frames < 100; ++frames)
	{
		auto const before{faded.gain};
		sounded.frame("fading");
		CHECK(faded.gain <= before);
	}
	CHECK(frames == 8); // of 0.05 s
}

TEST_CASE("cab sounds: at speed, in the cab and out of it")
{
	std::string text;
	for (auto const combined : {false, true})
	{
		SoundedCab sounded{combined};
		sounded.cab.vehicle().IsHunting = true;
		for (auto const speed : {0.0, 0.3, 12.0, 85.0, 130.0})
		{
			sounded.vehicle().SetSpeedForTest(speed);
			text += sounded.frame(std::format("at {}", speed));
			sounded.vehicle().brakes.unitForce = 20000.0;
			text += sounded.frame("braking");
			FreeFlyModeFlag = true;
			text += sounded.frame("from outside");
			FreeFlyModeFlag = false;
			Global.CabWindowOpen = true;
			text += sounded.frame("with the window open");
			Global.CabWindowOpen = false;
			sounded.vehicle().brakes.unitForce = 0.0;
		}
		sounded.cab.vehicle().IsHunting = false;
		text += sounded.frame("running calmly");
		sounded.cab.slip(true);
		text += sounded.frame("slipping");
		sounded.vehicle().SetSpeedForTest(0.9);
		text += sounded.frame("slipping at a walk");
	}
	test::checkKept("cab_speed", text);
}

TEST_CASE("cab sounds: the rain and the speedometer")
{
	std::string text;
	for (auto const combined : {false, true})
	{
		SoundedCab sounded{combined};
		Global.Weather = "rain:";
		Global.Overcast = 1.5f;
		text += sounded.frame("rain");
		FreeFlyModeFlag = true;
		text += sounded.frame("from outside");
		FreeFlyModeFlag = false;
		Global.CabWindowOpen = true;
		text += sounded.frame("with the window open");
		Global.CabWindowOpen = false;
		Global.Weather = "snow:";
		for (auto const count : {0.f, 1.5f, 3.5f, 2.f, 0.5f})
		{
			sounded.cab.state().tachoCount = count;
			sounded.cab.state().tachoVelocity = 70.f;
			text += sounded.frame(std::format("snow, count {}", test::number(count)));
		}
	}
	test::checkKept("cab_rain", text);
}

TEST_CASE("cab sounds: those which need the power")
{
	SoundedCab sounded;
	auto &security{sounded.vehicle().SecuritySystem};
	auto text{sounded.frame("no power")};
	sounded.power(true);
	security.set_enabled(true);
	security.update(0.1, 60.0, true, 1);
	text += sounded.frame("power");
	security.update(1.0, 60.0, true, 1);
	CHECK(security.is_beeping());
	CHECK(security.is_cabsignal_beeping());
	text += sounded.frame("alarm");
	text += sounded.frame("still");
	security.acknowledge_press();
	security.update(0.1, 60.0, true, 1);
	security.acknowledge_release();
	security.update(0.1, 60.0, true, 1);
	CHECK_FALSE(security.is_beeping());
	text += sounded.frame("acknowledged");
	text += sounded.frame("quiet");
	sounded.cab.state().distance = 199.f;
	text += sounded.frame("the train not yet past");
	sounded.cab.state().distance = 201.f;
	text += sounded.frame("the train past");
	text += sounded.frame("the meter off");
	sounded.cab.vehicle().ctOwner = nullptr;
	sounded.cab.state().distance = 201.f;
	text += sounded.frame("led by nobody else");
	sounded.vehicle().SetRadioStopFlag(true);
	text += sounded.frame("radio stop");
	security.set_cabsignal();
	security.update(3.0, 60.0, true, 1);
	text += sounded.frame("alarm again");
	auto const &warning{sounded.cab.train().etcsWarningSound.emplace()};
	test::sound(warning) = {.name = "etcs", .playing = true};
	sounded.power(false);
	text += sounded.frame("power lost");
	text += sounded.frame("no power");
	sounded.vehicle().lowVoltage.Set110vAvailableForTest(true);
	text += sounded.frame("from the other circuit");
	test::checkKept("cab_power", text);
}

namespace {

class Chance
{
  public:
	unsigned int below(unsigned int const Count) { return static_cast<unsigned int>(m_random() % Count); }
	bool oneIn(unsigned int const Count) { return below(Count) == 0; }
	// from From up, in steps which keep the numbers off the edges the function decides at
	double number(double const From, double const To) { return From + (To - From) * (below(997) + 0.37) / 998.0; }
	// nothing, one time in Count
	double numberOrNone(unsigned int const Count, double const From, double const To) { return oneIn(Count) ? 0.0 : number(From, To); }
	Loudness loudness(double const Offset, double const Factor)
	{
		auto const offset{static_cast<float>(number(-Offset, Offset))};
		return {offset, static_cast<float>(number(0.0, Factor))};
	}

  private:
	std::mt19937 m_random{20261222}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
};

// a cab with some of the sounds, and with one of the driver's brake valves
void furnish(SoundedCab &Sounded, Chance &Random)
{
	for (auto const &slot : slots())
	{
		(Sounded.cab.train().*slot.second).reset();
		if (Random.oneIn(5))
		{
			continue;
		}
		auto const combined{Random.oneIn(2)};
		auto const gain{Random.loudness(0.3, 1.5)};
		auto const pitch{Random.loudness(0.4, 0.03)};
		give(Sounded.cab.train(), slot, combined, gain, pitch);
	}
	using enum TBrakeHandle;
	Sounded.vehicle().brakes.config.driverValveType = std::array{FV4a, FVel6, M394, NoHandle}[Random.below(4)];
	Sounded.vehicle().SecuritySystem.set_enabled(true);
	Sounded.cab.track().iQualityFlag = static_cast<int>(Random.below(25));
}

void changeRide(SoundedCab &Sounded, Chance &Random)
{
	auto &cab{Sounded.cab};
	FreeFlyModeFlag = Random.oneIn(6);
	Global.CabWindowOpen = Random.oneIn(6);
	Global.Weather = Random.oneIn(2) ? "rain:" : "clear:";
	Global.Overcast = static_cast<float>(Random.number(0.0, 2.0));
	Sounded.power(false == Random.oneIn(5));
	Sounded.vehicle().SetSpeedForTest(Random.numberOrNone(5, 0.0, 140.0));
	cab.slip(Random.oneIn(4));
	cab.vehicle().IsHunting = Random.oneIn(2);
	cab.state().tachoCount = static_cast<float>(Random.number(0.0, 5.0));
	cab.state().tachoVelocity = static_cast<float>(Random.number(0.0, 120.0));
	cab.state().distance = Random.oneIn(2) ? -1.f : static_cast<float>(Random.number(150.0, 250.0));
}

void changeBrakes(SoundedCab &Sounded, Chance &Random)
{
	auto &brakes{Sounded.vehicle().brakes};
	brakes.unitForce = Random.numberOrNone(3, 0.0, 40000.0);
	if (false == Random.oneIn(3))
	{
		brakes.independentCylinderPressure = Random.number(0.0, 4.0);
	}
	brakes.cylinderPressure = Random.number(0.0, 4.0);
	brakes.driverValveFlow = Random.numberOrNone(3, -1.0, 1.0);
	for (auto &loud : Sounded.cab.valve())
	{
		loud = Random.numberOrNone(3, -0.5, 1.5);
	}
}

void changeAlarms(SoundedCab &Sounded, Chance &Random)
{
	auto &vehicle{Sounded.vehicle()};
	vehicle.SecuritySystem.update(Random.number(0.0, 2.0), vehicle.Vel, vehicle.lowVoltage.IsAvailable(), 1);
	if (Random.oneIn(4))
	{
		vehicle.SecuritySystem.acknowledge_press();
		vehicle.SecuritySystem.acknowledge_release();
	}
	vehicle.SetRadioStopFlag(Random.oneIn(4));
}

} // namespace

TEST_CASE("cab sounds: the signal of the radio-stop is silent here while a phone plays it")
{
	SoundedCab sounded;
	auto &train{sounded.cab.train()};
	auto &signal{test::sound(train.m_radiostop.value())};
	sounded.power(true);
	sounded.frame("quiet");
	CHECK(train.RadioSounds().empty());
	sounded.vehicle().SetRadioStopFlag(true);
	sounded.frame("here");
	CHECK(signal.playing);
	auto const heard{train.RadioSounds()};
	REQUIRE(heard.size() == 1);
	CHECK(heard.front().files == std::vector<std::string>{"radiostop"});
	CHECK(heard.front().loop);
	train.PlayRadioElsewhere();
	sounded.frame("on the phone");
	CHECK_FALSE(signal.playing);
	// the phone goes on with the same one
	REQUIRE(train.RadioSounds().size() == 1);
	CHECK(train.RadioSounds().front().id == heard.front().id);
	// one which the phone can't have stays here
	signal.combined = true;
	sounded.frame("of chunks");
	CHECK(signal.playing);
	CHECK(train.RadioSounds().empty());
	signal.combined = false;
	// the phone is gone
	train.radioElsewhereUntil = {};
	sounded.frame("back");
	CHECK(signal.playing);
	sounded.vehicle().SetRadioStopFlag(false);
	sounded.frame("over");
	CHECK_FALSE(signal.playing);
	CHECK(train.RadioSounds().empty());
	sounded.vehicle().SetRadioStopFlag(true);
	sounded.frame("another");
	CHECK(train.RadioSounds().front().id != heard.front().id);
}

TEST_CASE("cab sounds: states at random")
{
	Chance random;
	std::string text;
	for (auto run{test::runs(8, 6000)}; run > 0; --run)
	{
		SoundedCab sounded;
		text += "run\n";
		furnish(sounded, random);
		for (int step = 0; step < 15; ++step)
		{
			changeRide(sounded, random);
			changeBrakes(sounded, random);
			changeAlarms(sounded, random);
			text += sounded.frame("frame");
		}
	}
	test::checkKept("cab_random", text);
}
