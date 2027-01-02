/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/Driver.h"

#include "simulation/simulation.h"
#include "simulation/simulationsnapshotworld.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "world/Event.h"
#include "world/RoadOrder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

// the part of a simulation snapshot kept by the driver of a train (TController): the orders it has and which one it's
// on, where it is in its timetable, the consist it drives, and what it has made up its mind about: the speeds it
// holds to, why it stands, what it waits for, and its table of what's ahead on the track with the limits it latched

namespace {

namespace snapshot = simulation::snapshot;

// the most events sharing a name a snapshot looks among
constexpr int most_siblings{100000};
// every order the driver knows, as bits (DriverOrders)
constexpr int every_order{(static_cast<int>(DriverOrder::jumpToFirstOrder) << 1) - 1};

// the orders as their numbers joined with commas: "1,128,16,32"
std::string join(std::span<DriverOrders const> const Orders)
{
	std::string text;
	for (auto const order : Orders)
	{
		if (false == text.empty())
			text += ',';
		text += std::to_string(order.Bits());
	}
	return text;
}

// the whole numbers of a list between Min and Max. returns: empty if one of them isn't such a number
std::optional<std::vector<int>> split(std::string_view Text, int const Min, int const Max)
{
	std::vector<int> numbers;
	while (false == Text.empty())
	{
		auto const comma{Text.find(',')};
		auto const number{snapshot::text_number(Text.substr(0, comma))};
		auto const whole{number.has_value() ? snapshot::whole_number(*number, Min, Max) : std::nullopt};
		if (false == whole.has_value())
			return std::nullopt;
		numbers.emplace_back(*whole);
		Text.remove_prefix(comma == std::string_view::npos ? Text.size() : comma + 1);
	}
	return numbers;
}

// an event under the keys "<key>" (its name) and "<key>sibling" (its place among the events sharing the name). an order of a road isn't
// among the events of the scenery: it goes under "<key>order" (its name) and "<key>place" (where it stands)
void save_event(snapshot::record &Entry, std::string const &Key, basic_event const *Event)
{
	if (Event == nullptr)
		return;
	if (auto const *order{dynamic_cast<road_order const *>(Event)}; order != nullptr)
	{
		std::array const place{order->m_location.x, order->m_location.y, order->m_location.z};
		Entry.set(Key + "order", order->m_name).set_numbers(Key + "place", place);
		return;
	}
	Entry.set(Key, Event->m_name);
	if (auto const sibling{snapshot::event_sibling(Event)}; sibling != 0)
		Entry.set(Key + "sibling", sibling);
}

basic_event *load_event(snapshot::record const &Entry, std::string const &Key)
{
	if (Entry.has(Key + "order"))
	{
		auto const place{Entry.numbers(Key + "place")};
		return place.size() == 3 ? snapshot::find_road_order(Entry.text(Key + "order"), {place[0], place[1], place[2]}) : nullptr;
	}
	auto const name{Entry.text(Key)};
	auto sibling{0};
	if (name.empty() || (false == Entry.get(Key + "sibling", sibling, 0, most_siblings) && Entry.has(Key + "sibling")))
		return nullptr;
	return snapshot::find_event(name, sibling);
}

// the most a measure of the driver can be, far above any the game reaches: what goes over the track ahead goes as far as these
// say. a speed [km/h] or an acceleration, a distance [m], a time [s], a level of a control or a pressure
constexpr double most_speed{1e4};
constexpr double most_distance{1e6};
constexpr double longest_time{1e9};
constexpr double most_level{1e6};
constexpr int most_vehicles{10000};

bool beyond_distance(double const Number)
{
	return std::abs(Number) > most_distance;
}

// a point of the table of what's ahead: its numbers under "<key>", its track and its event beside them
void save_point(snapshot::record &Entry, std::string const &Key, TSpeedPos const &Point)
{
	std::array const numbers{Point.fDist,  Point.fVelNext, Point.fSectionVelocityDist, Point.fPointDist, static_cast<double>(Point.LegacyFlagsValue()),
	                         Point.bMoved ? 1.0 : 0.0, Point.fMoved,   Point.vPos.x,               Point.vPos.y,     Point.vPos.z};
	Entry.set_numbers(Key, numbers);
	if (Point.trTrack != nullptr)
		Entry.set(Key + "track", snapshot::track_reference(Point.trTrack));
	save_event(Entry, Key + "event", Point.evEvent);
}

// returns: false if the entry has no such point, or it's of another make
bool load_point(snapshot::record const &Entry, std::string const &Key, TSpeedPos &Point)
{
	auto const numbers{Entry.numbers(Key)};
	if (numbers.size() != 10)
		return false;
	if (std::ranges::any_of(std::span{numbers}.first(4), beyond_distance) || std::ranges::any_of(std::span{numbers}.subspan(6), beyond_distance))
	{
		Entry.refuse(Key, "a number of the point is out of its range");
		return false;
	}
	// the flags of a point are bits of a whole number
	auto const flags{snapshot::whole_number(numbers[4], std::numeric_limits<int>::min(), std::numeric_limits<int>::max())};
	if (false == flags.has_value())
	{
		Entry.refuse(Key, "its flags aren't a whole number");
		return false;
	}
	Point.fDist = numbers[0];
	Point.fVelNext = numbers[1];
	Point.fSectionVelocityDist = numbers[2];
	Point.fPointDist = numbers[3];
	// the flags and, in their top 4 bits, the route through a crossing, -8..7
	Point.flags = SpeedPointFlags::FromBits(static_cast<int>(static_cast<unsigned>(*flags) & 0x0fffffffu));
	Point.crossRoute = *flags >> 28;
	Point.bMoved = numbers[5] != 0.0;
	Point.fMoved = numbers[6];
	Point.vPos = {numbers[7], numbers[8], numbers[9]};
	Point.trTrack = snapshot::find_track(Entry.text(Key + "track"));
	Point.evEvent = load_event(Entry, Key + "event");
	// a point whose track or event the scenery no longer has can't be told from one which had none
	return (Point.trTrack != nullptr) == Entry.has(Key + "track") && (Point.evEvent != nullptr) == (Entry.has(Key + "event") || Entry.has(Key + "eventorder"));
}

// the independent brake the AI asked for (TController::independentBrakeAsked). returns: empty with no key
std::optional<double> loadIndependentBrakeAsked(simulation::snapshot::record const &Entry)
{
	if (auto asked{0.0}; Entry.get("independentbrakeasked", asked, 0.0, 1.0))
		return asked;
	return std::nullopt;
}

} // namespace

// the variables kept one for one, by groups in the order of the entry. they're members so that they can name the private
// ones. Driver_ and Converted_ are const for a save; Visit takes the key, the variable and, for a whole number which has
// to be in a range, the range
struct TController::snapshot_members {
	// what the driver keeps in another form than the snapshot has it, as the numbers of the snapshot: taken for a save and
	// for a load, put back once the load has set what the entry has
	struct converted {
		int flags{0}; // the driving flags, as the bits of iDrivigFlags they were (TMovementStatus)
		int brakeTest{0}; // the stage of the running brake test, as the number of DynamicBrakeTest it was
		int staticBrakeTest{0}; // StaticBrakeTest, which nothing read or wrote and which is gone: 0, read and left
		int coupler{0}; // the couplings to make when the driver couples next (iCoupler), as the bits of the set
		int signalSpeedEnd{0}; // where the speed of the last signal ends
		int signalSwitches{0}; // whether switches were found past it
		bool uphillStart{false}; // starting uphill: the train brake holds the train until the power does, or is being released
	};

	// the driving flags in the order of their bits in iDrivigFlags (moveStopCloser 0x1 .. moveDepartureWarned 0x400000), then the newer ones
	template <typename Flags_> static auto driving_flags(Flags_ &Flags)
	{
		return std::array{&Flags.stopCloser, &Flags.stopPoint, &Flags.active, &Flags.press, &Flags.connect, &Flags.primary,
		                  &Flags.late, &Flags.stopHere, &Flags.startHorn, &Flags.startHornNow, &Flags.startHornDone, &Flags.oerlikons,
		                  &Flags.incSpeed, &Flags.trackEnd, &Flags.switchFound, &Flags.guardSignal, &Flags.visibility, &Flags.doorOpened,
		                  &Flags.pushPull, &Flags.signalFound, &Flags.stopPointFound, &Flags.guardOpenDoor, &Flags.departureWarned,
		                  &Flags.shuntHold, &Flags.shuntPastStop};
	}

	static converted take(TController const &Driver)
	{
		converted values;
		auto bits{0u};
		auto bit{1u};
		for (auto const *flag : driving_flags(Driver.drivingFlags))
		{
			bits |= *flag ? bit : 0u;
			bit <<= 1;
		}
		// the signals the map asked to show were bits Signal_Pc6 and Signal_A1 of the same number
		bits |= Driver.drivingFlags.signalPc6 ? 1u << Signal_Pc6 : 0u;
		bits |= Driver.drivingFlags.signalA1 ? 1u << Signal_A1 : 0u;
		values.flags = static_cast<int>(bits);
		values.brakeTest = static_cast<int>(Driver.brakeTest.stage);
		values.coupler = Driver.iCoupler.Bits();
		values.signalSpeedEnd = static_cast<int>(Driver.signalSpeedEnd);
		values.signalSwitches = Driver.signalSwitches.Found() ? 1 : 0;
		values.uphillStart = Driver.uphillStart.IsActive();
		return values;
	}

	static void put(TController &Driver, converted const &Values)
	{
		auto const bits{static_cast<unsigned>(Values.flags)};
		auto bit{1u};
		for (auto *flag : driving_flags(Driver.drivingFlags))
		{
			*flag = (bits & bit) != 0;
			bit <<= 1;
		}
		Driver.drivingFlags.signalPc6 = (bits & (1u << Signal_Pc6)) != 0;
		Driver.drivingFlags.signalA1 = (bits & (1u << Signal_A1)) != 0;
		Driver.brakeTest.stage = static_cast<RunningBrakeTest::Stage>(Values.brakeTest);
		Driver.iCoupler = CouplingSet::FromBits(Values.coupler);
		Driver.signalSpeedEnd = static_cast<signal_scope::SpeedEnd>(Values.signalSpeedEnd);
		Driver.signalSwitches.Restore(Values.signalSwitches != 0);
		// a start uphill was kept as starting or not: one going on goes on, one given in the entry starts holding
		if (false == Values.uphillStart)
			Driver.uphillStart.phase = uphill_start::Phase::none;
		else if (false == Driver.uphillStart.IsActive())
			Driver.uphillStart.phase = uphill_start::Phase::holding;
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void speeds(Driver_ &D, Converted_ &, Visit_ const &Visit)
	{
		Visit("accpreferred", D.AccPreferred);
		Visit("accdesired", D.AccDesired);
		Visit("veldesired", D.VelDesired);
		Visit("accdesiredav", D.fAccDesiredAv);
		Visit("accdesiredgravity", D.fAccDesiredGravity);
		Visit("velfordriver", D.VelforDriver);
		Visit("velsignal", D.VelSignal);
		Visit("vellimit", D.VelLimit);
		Visit("velsignallast", D.VelSignalLast);
		Visit("velsignalnext", D.VelSignalNext);
		Visit("vellimitlast", D.VelLimitLast);
		Visit("velroad", D.VelRoad);
		Visit("velnext", D.VelNext);
		Visit("velrestricted", D.VelRestricted);
		Visit("shuntvelocity", D.fShuntVelocity);
		Visit("velmax", D.fVelMax);
		Visit("velplus", D.fVelPlus);
		Visit("velminus", D.fVelMinus);
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void distances(Driver_ &D, Converted_ &, Visit_ const &Visit)
	{
		Visit("firstsemaphordist", D.FirstSemaphorDist);
		Visit("actualproximitydist", D.ActualProximityDist);
		Visit("switchcleardist", D.SwitchClearDist);
		Visit("signalareaenddist", D.SignalAreaEndDist);
		Visit("minproximitydist", D.fMinProximityDist);
		Visit("maxproximitydist", D.fMaxProximityDist);
		Visit("laststopexpdist", D.fLastStopExpDist);
		Visit("driverdist", D.fDriverDist);
		Visit("brakedist", D.fBrakeDist);
		Visit("movelen", D.dMoveLen);
		Visit("length", D.fLength);
		Visit("mass", D.fMass, 0.0, 1e9);
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void timers(Driver_ &D, Converted_ &, Visit_ const &Visit)
	{
		Visit("brakeheldtime", D.fBrakeHeldTime);
		Visit("brakechargebest", D.BrakeCharge.best);
		Visit("brakechargebesttime", D.BrakeCharge.best_time);
		Visit("shortfall", D.brakingShortfall.value);
		Visit("shortfalltime", D.brakingShortfall.time);
		Visit("uphillstarttime", D.uphillStart.startTime);
		Visit("warningduration", D.fWarningDuration);
		Visit("waitingtime", D.WaitingTime);
		Visit("waitingexpiretime", D.WaitingExpireTime);
		Visit("idletime", D.IdleTime);
		Visit("stoptime", D.fStopTime);
		Visit("reactiontime", D.ReactionTime);
		Visit("lastreactiontime", D.LastReactionTime);
		Visit("braketime", D.fBrakeTime);
		Visit("actiontime", D.fActionTime);
		Visit("radiocontroltime", D.m_radiocontroltime);
		Visit("brakechargingcooldown", D.BrakeChargingCooldown);
		Visit("brakechargingstart", D.BrakeChargingStart);
		Visit("departblockedstart", D.DepartBlockedStart);
		Visit("dbtvelocitybrake", D.brakeTest.velocityBrake);
		Visit("dbtvelocityrelease", D.brakeTest.velocityRelease);
		Visit("dbtvelocityfinish", D.brakeTest.velocityFinish);
		Visit("dbtbrakingtime", D.brakeTest.brakingTime);
		Visit("dbtreleasingtime", D.brakeTest.releasingTime);
		Visit("dbtmidpointacc", D.brakeTest.midPointAcc);
		Visit("lastupdatedtime", D.LastUpdatedTime);
		Visit("elapsedtime", D.ElapsedTime);
		// when the power was last taken down a step for a slip while starting (#494)
		Visit("sandedstarttime", D.sandedStart.decreaseTime);
		Visit("busstopholdend", D.busStopHoldEnd);
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void levels(Driver_ &D, Converted_ &, Visit_ const &Visit)
	{
		Visit("brakectrlposition", D.BrakeCtrlPosition, gbh_MIN, gbh_MAX);
		Visit("overhead1", D.fOverhead1);
		Visit("overhead2", D.fOverhead2);
		Visit("voltage", D.fVoltage);
		Visit("driverbraking", D.fDriverBraking);
		Visit("brakereaction", D.fBrakeReaction);
		Visit("nominalaccthreshold", D.fNominalAccThreshold);
		Visit("accthreshold", D.fAccThreshold);
		// these three are infinite for a driver whose train hasn't been looked over yet, which has no mass and no vehicles
		Visit("absaccs", D.AbsAccS, -HUGE_VAL, HUGE_VAL);
		Visit("brakinginitiallevel", D.BrakingInitialLevel);
		Visit("brakinglevelincrease", D.BrakingLevelIncrease);
		Visit("accgravity", D.fAccGravity, -HUGE_VAL, HUGE_VAL);
		Visit("ready", D.fReady);
		Visit("consistshade", D.ConsistShade, -HUGE_VAL, HUGE_VAL);
		Visit("medamax", D.fMedAmax);
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void numbers(Driver_ &D, Converted_ &C, Visit_ const &Visit)
	{
		Visit("flags", C.flags);
		Visit("direction", D.iDirection, -1, 1);
		Visit("directionorder", D.iDirectionOrder, -1, 1);
		Visit("vehiclecount", D.iVehicleCount, -most_vehicles, most_vehicles);
		Visit("coupler", C.coupler, 0, snapshot::coupling_flags_mask);
		Visit("failcount", D.iDriverFailCount, 0, 1000000000);
		Visit("overheadzero", D.iOverheadZero);
		Visit("overheaddown", D.iOverheadDown);
		Visit("universalbrakebuttons", D.UniversalBrakeButtons);
		Visit("dizelpercentage", D.DizelPercentage, -100, 100);
		// 101: the last position kept to start with, on the unit which holds the speed (vehicle/ai/controls.cpp)
		Visit("dizelpercentagespeed", D.DizelPercentage_Speed, -100, 101);
		Visit("helperstate", D.HelperState);
		Visit("shortfallgrowth", D.brakingShortfall.growth, 0, 1000000);
		Visit("signalspeedend", C.signalSpeedEnd, static_cast<int>(signal_scope::SpeedEnd::unknown), static_cast<int>(signal_scope::SpeedEnd::nextSignal));
		Visit("signalswitches", C.signalSwitches, 0, 1);
		Visit("dynamicbraketest", C.brakeTest, static_cast<int>(RunningBrakeTest::Stage::waiting), static_cast<int>(RunningBrakeTest::Stage::done));
		Visit("staticbraketest", C.staticBrakeTest);
		Visit("radiochannel", D.iRadioChannel);
		Visit("guardradio", D.iGuardRadio);
		Visit("vehicles", D.iVehicles, 0, most_vehicles);
		Visit("engines", D.ControlledEnginesCount, 0, most_vehicles);
		Visit("lastexchangeplatforms", D.m_lastexchangeplatforms);
		Visit("lastexchangedirection", D.m_lastexchangedirection);
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void flags(Driver_ &D, Converted_ &C, Visit_ const &Visit)
	{
		Visit("stoptargetispassengerstop", D.bStopTargetIsPassengerStop);
		Visit("uphillstart", C.uphillStart);
		Visit("needtryagain", D.Need_TryAgain);
		Visit("heatingtemperatureok", D.IsHeatingTemperatureOK);
		Visit("heatingtemperaturetoolow", D.IsHeatingTemperatureTooLow);
		Visit("atpassengerstop", D.IsAtPassengerStop);
		Visit("scheduledstopvisible", D.IsScheduledPassengerStopVisible);
		Visit("forcepnbrake", D.ForcePNBrake);
		Visit("brakereinspection", D.BrakeReinspectionPending);
		Visit("engineactive", D.iEngineActive);
		Visit("passengertrain", D.IsPassengerTrain);
		Visit("cargotrain", D.IsCargoTrain);
		Visit("heavycargotrain", D.IsHeavyCargoTrain);
		Visit("isready", D.Ready);
		Visit("consistbraked", D.IsConsistBraked);
		Visit("consistcharged", D.IsConsistCharged);
		Visit("brakechargestalled", D.BrakeCharge.stalled);
		Visit("brakechargegoing", D.BrakeCharge.going);
		Visit("brakechargestart", D.bBrakeChargeStart);
		Visit("brakechargehold", D.bBrakeChargeHold);
		Visit("hasrun", D.bHasRun);
		Visit("nextstopannouncement", D.m_makenextstopannouncement);
		Visit("doorneedsopening", D.DoesAnyDoorNeedOpening);
		// a start that slipped: sanding under power until the train is under way (#494)
		Visit("sandedstart", D.sandedStart.active);
		// drives a bank engine in the train of another driver (eu07/maszyna#49)
		Visit("banks", D.banks);
		// the driver of a road vehicle handed it what it asks for, so the light model may take the vehicle (physics.roadsimple)
		Visit("roaddemandhanded", D.roadDemandHanded);
	}

	template <typename Driver_, typename Converted_, typename Visit_> static void texts(Driver_ &D, Converted_ &, Visit_ const &Visit)
	{
		Visit("nextstop", D.asNextStop);
		Visit("lastexchangestop", D.m_lastexchangestop);
		Visit("assignment", D.m_assignment);
	}
};

namespace {

// writes a variable of the driver to the entry
struct save_visit {
	snapshot::record &entry;
	template <typename Type_, typename... Range_> void operator()(std::string_view const Key, Type_ const &Value, Range_...) const { entry.set(Key, Value); }
};

// sets a variable of the driver from the entry: one given a range only within it, another measure up to the most of its group
struct load_visit {
	snapshot::record const &entry;
	double most{longest_time};
	template <typename Type_, typename... Range_> void operator()(std::string_view const Key, Type_ &Target, Range_... Range) const
	{
		if constexpr (sizeof...(Range) == 2)
			entry.get(Key, Target, static_cast<Type_>(Range)...);
		else if constexpr (std::is_floating_point_v<Type_>)
			entry.get(Key, Target, static_cast<Type_>(-most), static_cast<Type_>(most));
		else
			entry.get(Key, Target);
	}
};

} // namespace

void TController::snapshot_save(simulation::snapshot::record &Entry) const
{
	using members = snapshot_members;
	auto const converted{members::take(*this)};
	save_visit const save{Entry};
	// who drives, and what
	Entry.set("ai", aiControlled);
	Entry.set("front", snapshot::vehicle_reference(pVehicles[VehicleEnd::front]));
	Entry.set("rear", snapshot::vehicle_reference(pVehicles[VehicleEnd::rear]));
	// the orders: the one it's on, in words for the reader of the file, then all of them
	Entry.set("order", Order2Str(OrderCurrentGet()));
	Entry.set("orderpos", OrderPos);
	Entry.set("orders", join(std::span{OrderList}.first(static_cast<std::size_t>(std::clamp(OrderTop, 0, maxorders)))));
	// the timetable
	Entry.set("train", TrainParams.TrainName);
	// a timetable given as text (TController::PutTimetableText()) has no file to be read again from
	if (false == TrainParams.source.text.empty())
		Entry.set("tttext", TrainParams.source.text).set("ttshift", TrainParams.source.shift);
	// one of a file is read again from it, by the name it was asked for by: the file may be in a folder of its own, and give the train
	// another name
	else if (false == TrainParams.source.file.empty())
		Entry.set("ttfile", TrainParams.source.file).set("ttshift", TrainParams.source.shift);
	Entry.set("station", TrainParams.StationIndex);
	Entry.set("stationstart", TrainParams.StationStart);
	Entry.set("nextstation", TrainParams.NextStationName);
	Entry.set("latency", TrainParams.LastStationLatency);
	Entry.set("timetabledirection", TrainParams.Direction);
	Entry.set("ttvmax", TrainParams.TTVmax);
	// the service flags of the stop the train is at or left last: central doors, doorstep, conductor, brake test
	Entry.set("stopflags", std::format("{},{},{},{}", static_cast<int>(m_stopflags.central_doors), static_cast<int>(m_stopflags.doorstep),
	                                   static_cast<int>(m_stopflags.conductor), static_cast<int>(m_stopflags.brake_test)));
	members::texts(*this, converted, save);
	// what it does and why
	Entry.set("action", eAction);
	Entry.set("stopreason", eStopReason);
	members::numbers(*this, converted, save);
	members::flags(*this, converted, save);
	members::speeds(*this, converted, save);
	members::distances(*this, converted, save);
	members::timers(*this, converted, save);
	members::levels(*this, converted, save);
	Entry.set("exchangetime", ExchangeTime);
	// the driver of a dual-mode vehicle took the genset by itself, so it's the one to go back to the wire
	genset_takeover::save(Entry, m_gensettakeover);
	// what the brake of the consist gives at each speed, as worked out when the consist was last looked over
	Entry.set_numbers("brakea0", fBrake_a0);
	Entry.set_numbers("brakea1", fBrake_a1);
	Entry.set("brakesystem", BrakeSystem);
	Entry.set("doorclosure", DoorClosure);
	Entry.set("lastannouncement", m_lastannouncement);
	Entry.set("vellimitlastdist0", VelLimitLastDist.first).set("vellimitlastdist1", VelLimitLastDist.second);
	Entry.set("lighthint0", m_lighthints[VehicleEnd::front]).set("lighthint1", m_lighthints[VehicleEnd::rear]);
	if (iDirectionBackup.has_value())
		Entry.set("directionbackup", *iDirectionBackup);
	// the independent brake the AI asks for, while the handle of a valve worked by time is at fill, lap or release
	if (independentBrakeAsked.has_value())
		Entry.set("independentbrakeasked", *independentBrakeAsked);
	if (iCouplingVehicle.has_value() && iCouplingVehicle->first != nullptr)
		Entry.set("couplingvehicle", snapshot::vehicle_reference(iCouplingVehicle->first)).set("couplingend", iCouplingVehicle->second);
	save_event(Entry, "signskip", eSignSkip);
	save_event(Entry, "signnext", eSignNext);
	snapshot_save_table(Entry);
}

// what the driver sees ahead: the table of the tracks and signs on its way, and the speed limits of points it has
// passed the signs of
void TController::snapshot_save_table(simulation::snapshot::record &Entry) const
{
	Entry.set("table", sSpeedTable.size());
	Entry.set("tablelast", iLast).set("tabledirection", iTableDirection).set("tablelastvel", fLastVel);
	if (tLast != nullptr)
		Entry.set("tablelasttrack", snapshot::track_reference(tLast));
	if (SemNextIndex != npos)
		Entry.set("semnext", SemNextIndex);
	if (SemNextStopIndex != npos)
		Entry.set("semnextstop", SemNextStopIndex);
	for (std::size_t index{0}; index < sSpeedTable.size(); ++index)
		save_point(Entry, std::format("p{}", index), sSpeedTable[index]);

	Entry.set("limits", m_pointlimits.size());
	for (std::size_t index{0}; index < m_pointlimits.size(); ++index)
	{
		auto const &limit{m_pointlimits[index]};
		auto const key{std::format("l{}", index)};
		std::array const numbers{limit.velocity, limit.distance, limit.celldistance, limit.heading.x, limit.heading.y, limit.heading.z, limit.end, limit.endknown ? 1.0 : 0.0};
		Entry.set_numbers(key, numbers);
		save_event(Entry, key + "event", limit.source);
	}
	if (m_pointlimitsvehicle != nullptr)
	{
		std::array const position{m_pointlimitsposition.x, m_pointlimitsposition.y, m_pointlimitsposition.z, m_pointlimitslength};
		Entry.set("limitsvehicle", snapshot::vehicle_reference(m_pointlimitsvehicle)).set_numbers("limitsposition", position);
		Entry.set("limitsend0", snapshot::vehicle_reference(m_pointlimitsends[0])).set("limitsend1", snapshot::vehicle_reference(m_pointlimitsends[1]));
	}
}

// returns: false if the table of the entry can't be put back whole; the driver then looks at the track again
bool TController::snapshot_load_table(simulation::snapshot::record const &Entry)
{
	TableClear();
	m_pointlimits.clear();
	m_pointlimitsvehicle = nullptr;
	// each point of the table has a key of its own: a count past the keys of the entry can't be the count of its points
	auto const points{snapshot::read_count(Entry, "table")};
	if (false == points.has_value())
		return false;
	auto const count{*points};
	std::vector<TSpeedPos> table(count);
	for (std::size_t index{0}; index < count; ++index)
	{
		if (false == load_point(Entry, std::format("p{}", index), table[index]))
			return false;
	}
	// the indices into the table point at one of its points, or at none (-1 and npos, which the entry doesn't write)
	auto last{-1};
	auto const next{snapshot::read_index(Entry, "semnext", count)};
	auto const nextstop{snapshot::read_index(Entry, "semnextstop", count)};
	if ((false == Entry.get("tablelast", last, -1, static_cast<int>(count) - 1) && Entry.has("tablelast")) || (false == next.has_value() && Entry.has("semnext")) ||
	    (false == nextstop.has_value() && Entry.has("semnextstop")))
		return false;
	sSpeedTable = std::move(table);
	// the limits the AI keeps to on the curves without one aren't written, it works them out again
	limitCurves();
	iLast = last;
	Entry.get("tabledirection", iTableDirection, -1, 1);
	Entry.get("tablelastvel", fLastVel, -most_speed, most_speed);
	tLast = snapshot::find_track(Entry.text("tablelasttrack"));
	SemNextIndex = next.value_or(npos);
	SemNextStopIndex = nextstop.value_or(npos);
	eSignNext = load_event(Entry, "signnext");

	auto const limits{snapshot::read_count(Entry, "limits").value_or(0)};
	for (std::size_t index{0}; index < limits; ++index)
	{
		auto const key{std::format("l{}", index)};
		auto const numbers{Entry.numbers(key)};
		auto const *source{load_event(Entry, key + "event")};
		if (numbers.size() != 8 || source == nullptr || std::ranges::any_of(numbers, beyond_distance))
			continue;
		auto &limit{m_pointlimits.emplace_back()};
		limit.source = source;
		limit.velocity = numbers[0];
		limit.distance = numbers[1];
		limit.celldistance = numbers[2];
		limit.heading = {numbers[3], numbers[4], numbers[5]};
		limit.end = numbers[6];
		limit.endknown = numbers[7] != 0.0;
	}
	if (auto const position{Entry.numbers("limitsposition")}; position.size() == 4)
	{
		m_pointlimitsvehicle = snapshot::find_vehicle(Entry.text("limitsvehicle"));
		m_pointlimitsposition = {position[0], position[1], position[2]};
		m_pointlimitslength = position[3];
		m_pointlimitsends[0] = snapshot::find_vehicle(Entry.text("limitsend0"));
		m_pointlimitsends[1] = snapshot::find_vehicle(Entry.text("limitsend1"));
	}
	return true;
}

namespace {

// the timetable: the scenery gave the train the one it started with, which another may have replaced since. one given as
// text comes back from its text, which the entry holds
void load_timetable(Mtable::TTrainParameters &params, snapshot::record const &entry, std::string_view const owner)
{
	constexpr auto minutesOfDay{24 * 60};
	auto shift{0};
	entry.get("ttshift", shift, -minutesOfDay, minutesOfDay);
	if (auto const *text{entry.find("tttext")}; text != nullptr)
	{
		params = Mtable::TTrainParameters("");
		if (params.LoadTTtext(*text, shift) != 0)
			ErrorLog(std::format("snapshot: the timetable text of {} can't be read", owner));
	}
	else if (auto const file{entry.text("ttfile")}; false == file.empty())
	{
		// the one the scenery gave stays, unless it's another one or moved in time otherwise
		if (file == params.source.file && shift == params.source.shift && entry.text("train", params.TrainName) == params.TrainName)
			return;
		params = Mtable::TTrainParameters(file);
		if (false == params.LoadTTfile(Global.asCurrentSceneryPath, shift, entry.value("ttvmax", 0.0)))
			ErrorLog(std::format("snapshot: timetable \"{}\" of {} can't be loaded", file, owner));
	}
	// a snapshot taken before it kept the name of the file has the name of the train only
	else if (auto const train{entry.text("train", params.TrainName)}; train != params.TrainName)
	{
		params = Mtable::TTrainParameters(train);
		if (train != "none" && false == params.LoadTTfile(Global.asCurrentSceneryPath, 0, entry.value("ttvmax", 0.0)))
			ErrorLog(std::format("snapshot: timetable \"{}\" of {} can't be loaded", train, owner));
	}
}

// the numbers kept under the key, where there are as many of them as there's room for
void load_numbers(std::span<double> const target, snapshot::record const &entry, std::string_view const key)
{
	if (auto const numbers{entry.numbers(key)}; numbers.size() == target.size())
		std::ranges::copy(numbers, target.begin());
}

// the first and the last of the vehicles coupled to the one given, from its end the consist goes to
std::pair<TDynamicObject *, TDynamicObject *> coupled_ends(TDynamicObject &vehicle, int end)
{
	// end comes back as the end of the vehicle found
	auto *first{vehicle.FirstFind(end)};
	if (first == nullptr)
		first = &vehicle;
	// from the head to the back, the coupler to go on through turned with each vehicle coupled the other way round;
	// no further than FirstFind() looks, should the couplings close a ring
	auto *last{first};
	auto side{1 - end};
	for (auto count{0}; count < 300; ++count)
	{
		auto *next{last->Neighbour(side)};
		if (next == nullptr)
			break;
		last = next;
	}
	return {first, last};
}

// the vehicle the driver is to couple to and the end of it, one of its two couplers
std::optional<std::pair<TDynamicObject *, int>> load_coupling_vehicle(simulation::snapshot::record const &Entry)
{
	auto *vehicle{simulation::snapshot::find_vehicle(Entry.text("couplingvehicle"))};
	if (vehicle == nullptr)
		return std::nullopt;
	if (auto end{0}; Entry.get("couplingend", end, 0, 1) || false == Entry.has("couplingend"))
		return std::make_pair(vehicle, end);
	return std::nullopt;
}

} // namespace

void TController::snapshot_load(simulation::snapshot::record const &Entry, function_ref<bool(TDynamicObject const *)> const Left)
{
	using members = snapshot_members;
	auto converted{members::take(*this)};
	load_visit const load{Entry};
	load_timetable(TrainParams, Entry, OwnerName());
	// the stations are entries of the table of the timetable, 1..StationCount, and the one after the last
	auto const laststation{std::clamp(TrainParams.StationCount + 1, 0, Mtable::MaxTTableSize)};
	Entry.get("station", TrainParams.StationIndex, 0, laststation);
	Entry.get("stationstart", TrainParams.StationStart, 0, laststation);
	Entry.get("nextstation", TrainParams.NextStationName);
	load("latency", TrainParams.LastStationLatency);
	Entry.get("timetabledirection", TrainParams.Direction, -1, 1);
	load_visit{Entry, most_speed}("ttvmax", TrainParams.TTVmax);
	m_stopflags = TrainParams.stop_flags();
	if (auto const stopflags{split(Entry.text("stopflags"), 0, static_cast<int>(timetable::tristate::no)).value_or(std::vector<int>{})}; stopflags.size() == 4)
	{
		using timetable::tristate;
		m_stopflags.central_doors = static_cast<tristate>(stopflags[0]);
		m_stopflags.doorstep = static_cast<tristate>(stopflags[1]);
		m_stopflags.conductor = static_cast<tristate>(stopflags[2]);
		m_stopflags.brake_test = static_cast<tristate>(stopflags[3]);
	}
	members::texts(*this, converted, load);

	// the orders
	if (Entry.has("orders"))
	{
		// the orders are bits, and the stack holds so many of them
		if (auto const orders{split(Entry.text("orders"), 0, every_order)}; orders.has_value() && orders->size() <= static_cast<std::size_t>(maxorders))
		{
			OrdersClear();
			OrderTop = static_cast<int>(orders->size());
			for (auto index{0}; index < OrderTop; ++index)
				OrderList[index] = DriverOrders::FromBits((*orders)[index]);
		}
		else
			Entry.refuse("orders", std::format("they aren't up to {} numbers of orders", maxorders));
	}
	// the order the driver is on is an index into the stack
	Entry.get("orderpos", OrderPos, 0, maxorders - 1);

	Entry.get("action", eAction, TAction::actUnknown, TAction::actTrial);
	Entry.get("stopreason", eStopReason, TStopReason::stopNone, TStopReason::stopError);
	members::numbers(*this, converted, load);
	members::flags(*this, converted, load);
	members::speeds(*this, converted, load_visit{Entry, most_speed});
	members::distances(*this, converted, load_visit{Entry, most_distance});
	members::timers(*this, converted, load);
	members::levels(*this, converted, load_visit{Entry, most_level});
	members::put(*this, converted);
	// the stop in a bay asks for it anew with each step, never for longer: a damaged time doesn't hold the driver for good
	busStopHoldEnd = std::min(busStopHoldEnd, ElapsedTime + bus_stop_hold);
	load("exchangetime", ExchangeTime);
	genset_takeover::load(Entry, m_gensettakeover);
	load_numbers(fBrake_a0, Entry, "brakea0");
	load_numbers(fBrake_a1, Entry, "brakea1");
	Entry.get("brakesystem", BrakeSystem, TBrakeSystem::Individual, TBrakeSystem::ElectroPneumatic);
	Entry.get("doorclosure", DoorClosure, door_closure_t::none, door_closure_t::open);
	Entry.get("lastannouncement", m_lastannouncement, announcement_t::idle, announcement_t::end);
	load_visit{Entry, most_speed}("vellimitlastdist0", VelLimitLastDist.first);
	load_visit{Entry, most_distance}("vellimitlastdist1", VelLimitLastDist.second);
	Entry.get("lighthint0", m_lighthints[VehicleEnd::front]);
	Entry.get("lighthint1", m_lighthints[VehicleEnd::rear]);
	iDirectionBackup.reset();
	if (auto direction{0}; Entry.get("directionbackup", direction, -1, 1))
		iDirectionBackup = direction;
	independentBrakeAsked = loadIndependentBrakeAsked(Entry);
	iCouplingVehicle = load_coupling_vehicle(Entry);
	if (drivingFlags.connect && false == iCouplingVehicle.has_value())
	{
		// the driver looks for the vehicle to couple to again
		drivingFlags.connect = false;
		Entry.refuse("flags", "the driver couples with no vehicle of the train given");
	}

	// the consist: its ends as they were, the vehicles driven and braked found anew among what's coupled now. an end left
	// where the scenery put it isn't coupled to the consist any more: the ends are then those of what's coupled now
	auto *first{snapshot::find_vehicle(Entry.text("front"))};
	auto *last{snapshot::find_vehicle(Entry.text("rear"))};
	if ((first != nullptr && Left(first)) || (last != nullptr && Left(last)))
	{
		// as CheckVehicles() finds them, from the end the consist goes to
		std::tie(first, last) = coupled_ends(*pVehicle, CheckDirection() >= 0 ? 0 : 1);
	}
	if (first != nullptr)
		pVehicles[VehicleEnd::front] = first;
	if (last != nullptr)
		pVehicles[VehicleEnd::rear] = last;
	ControllingSet();
	if (auto ai{aiControlled}; Entry.get("ai", ai))
	{
		aiControlled = ai;
		pVehicle->Controller = ai;
	}
	// what's ahead on the track as the driver had it; without it the table is filled anew from where the train is now
	if (false == snapshot_load_table(Entry))
		TableClear();
	eSignSkip = load_event(Entry, "signskip");
	// the hints of what the driver is about to do are for the player, and made again as the driver goes on
	m_hints.clear();
	BrakeChargingPipeOverchargeStart.clear();
}
