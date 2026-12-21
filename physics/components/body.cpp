/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vehicle as a body: construction, the forces on it, its movement along the track, adhesion and sand

#include "stdafx.h"
#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#include "physics/oerlikonest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <iterator>
#include <limits>
#include <ranges>
#include <utility>
#include <vector>
#include "physics/components/internal.h"
#include "physics/components/drive.h"


int DirPatch(VehicleEnd const Coupler1, VehicleEnd const Coupler2)
{ // poprawka dla liczenia sil przy ustawieniu przeciwnym obiektow
	return Coupler1 != Coupler2 ? 1 : -1;
}
namespace
{


// physics.collisions new: a rail vehicle derailed the legacy way keeps the deceleration of the legacy model, g, as the
// friction of its weight, and the forces of the vehicles coupled to it act on it as on any other: the train behind it
// pushes it on, and it holds the train back. alone it stops as the legacy model has it. the legacy model stops it
// whatever pushes it, and the train behind it stopped at once against it, in a hit no train had
bool legacy_derailed_slides(physics::Vehicle const &Vehicle)
{
	return Global.collisions == global_settings::collision_model::physical && TestFlag(Vehicle.CategoryFlag, 1) && Vehicle.DamageFlag.HasAll(VehicleDamage::derailed) &&
	       Vehicle.Derailed() == derailment::outcome::none;
}

// the vehicles coupled to this one in a line, this one first, each with the direction of its axis to the axis of this one
std::vector<std::pair<physics::Vehicle *, int>> coupledLine(physics::Vehicle &Vehicle)
{
	std::vector<std::pair<physics::Vehicle *, int>> train{{&Vehicle, 1}};
	// the line grows as it's gone along
	std::size_t next{0};
	while (next < train.size())
	{
		auto const [vehicle, direction] = train[next];
		++next;
		for (auto const end : VehicleEnds)
		{
			auto const &coupler{vehicle->Couplers[end]};
			auto *other{coupler.Connected};
			if (other == nullptr || coupler.CouplingFlag == Coupling::none || std::ranges::any_of(train, [other](auto const &Entry) { return Entry.first == other; }))
			{
				continue;
			}
			train.emplace_back(other, direction * DirPatch(end, coupler.ConnectedEnd()));
		}
	}
	return train;
}

} // namespace

int DirF(VehicleEnd CouplerN)
{
	switch (CouplerN)
	{
	case VehicleEnd::front:
		return -1;
	case VehicleEnd::rear:
		return 1;
	default:
		return 0;
	}
}

// *************************************************************************************************
//  główny konstruktor
// *************************************************************************************************
physics::Vehicle::Vehicle(double VelInitial, std::string const &TypeNameInit, std::string const &NameInit, int Cab) : TypeName(TypeNameInit), Name(NameInit), cabOccupied(Cab)
{
	WriteLog("------------------------------------------------------");
	WriteLog("init default physic values for " + NameInit + ", [" + TypeNameInit + "]");

	// BrakeLevelSet(-2); //Pascal ustawia na 0, przestawimy na odcięcie (CHK jest jeszcze nie wczytane!)
	litLights[0] = 0;
	litLights[1] = 0; // światła zgaszone

	// inicjalizacja stalych
	for (auto &scheme : RList)
	{
		scheme = TScheme();
	}
	RlistSize = 0;
	for (auto &motorparam : MotorParam)
	{
		motorparam = TMotorParameters();
	}

	for (auto &cablights : Lights)
		for (int k = 0; k < 17; ++k)
			cablights[k] = 0;

	for (auto &compressorrow : air.compressor.config.list)
		for (int k = 1; k < 9; ++k)
			compressorrow[k] = 0;
	air.compressor.config.list[0][0] = 0.0;
	air.compressor.config.list[1][0] = 1.0;
	air.compressor.config.list[2][0] = 1.0;
	air.compressor.config.list[3][0] = 1.0;

	for (int b = -1; b <= MainBrakeMaxPos; ++b)
	{
		brakes.config.pressureTable[b].PipePressureVal = 0.0;
		brakes.config.pressureTable[b].BrakePressureVal = 0.0;
		brakes.config.pressureTable[b].FlowSpeedVal = 0.0;
	}
	// with BrakePressureTable[-2] do  {pozycja odciecia}
	{
		brakes.config.pressureTable[-2].PipePressureVal = -1.0;
		brakes.config.pressureTable[-2].BrakePressureVal = -1.0;
		brakes.config.pressureTable[-2].FlowSpeedVal = 0.0;
	}
	for (auto &delay : brakes.config.delays)
	{
		delay = 0.0;
	}

	for (int b = 0; b < 2; ++b) // Ra: kto tu zrobił "for b:=1 to 2 do" ???
	{
		Couplers[b].CouplerType = TCouplerType::NoCoupler;
		Couplers[b].SpringKB = 1.0;
		Couplers[b].SpringKC = 1.0;
		Couplers[b].DmaxB = 0.1;
		Couplers[b].FmaxB = 1000.0;
		Couplers[b].DmaxC = 0.1;
		Couplers[b].FmaxC = 1000.0;
	}
	for (auto &cylindermult : brakes.config.cylinders.leverRatio)
	{
		cylindermult = 0.0;
	}

	for (auto &couplerentry : Couplers)
	{
		couplerentry.AllowedFlag = Coupling::coupler | Coupling::brakeHose; // domyślnie hak i hamulec, inne trzeba włączyć jawnie w FIZ
		couplerentry.CouplingFlag = {};
		couplerentry.Connected = nullptr;
		couplerentry.ConnectedNr = 0; // Ra: to nie ma znaczenia jak nie podłączony
		couplerentry.Render = false;
		couplerentry.CForce = 0.0;
		couplerentry.Dist = 0.0;
		couplerentry.CheckCollision = false;
	}

	for (auto &brakepress : brakes.config.maxCylinderPressure)
	{
		brakepress = 0.0;
	}

	Vel = abs(VelInitial);
	travelSpeed = VelInitial / 3.6;

	RunningShape.Len = 1.0;

	RunningTrack.CategoryFlag = CategoryFlag;
	RunningTrack.Width = TrackW;
	RunningTrack.friction = Steel2Steel_friction;
	RunningTrack.QualityFlag = 20;
	RunningTrack.DamageFlag = 0;
	RunningTrack.Velmax = 100.0; // dla uzytku maszynisty w ai_driver}

	RunningTraction.TractionVoltage = 0.0;
	RunningTraction.TractionFreq = 0.0;
	RunningTraction.TractionMaxCurrent = 0.0;
	RunningTraction.TractionResistivity = 1.0;
};

void physics::Vehicle::change_train_velocity(double const Change)
{
	auto const train{coupledLine(*this)};
	// the vehicles coupled to this one, not this one
	for (auto const &[vehicle, direction] : train | std::views::drop(1))
	{
		vehicle->travelSpeed += Change * direction;
	}
}

void physics::Vehicle::SetConsistMotionKinematic(double const Speed, double const Acceleration)
{
	for (auto const &[vehicle, direction] : coupledLine(*this))
	{
		vehicle->travelSpeed = Speed * direction;
		vehicle->accS = Acceleration * direction;
		vehicle->accSVBased = vehicle->accS;
		vehicle->accN = 0.0;
		vehicle->Vel = std::abs(Speed) * 3.6;
		vehicle->nrotValue = vehicle->travelSpeed / std::numbers::pi / vehicle->wheelDiameter;
	}
}

double physics::Vehicle::KinematicMovement(double const Deltatime, double const TrackVelmax)
{
	RunningTrack.Velmax = TrackVelmax;
	auto const distance{travelSpeed * Deltatime};
	distCounter += std::abs(distance) / 1000.0;
	Odometer.run(distance);
	if (loadStatus > 0)
	{
		LastLoadChangeTime += Deltatime;
	}
	// the commands the driver sends along the consist, and the doors it opens and closes at the stops
	RunInternalCommand();
	update_doors(Deltatime);
	return distance;
}

void physics::Vehicle::SettleConsistBrakes()
{
	double constexpr step{0.01}; // [s], as the physics steps
	int constexpr stepsPerCheck{100};
	int constexpr maxChecks{120};
	double constexpr tolerance{0.01}; // [bar] in a second
	auto const train{coupledLine(*this)};
	std::vector<physics::Vehicle *> vehicles;
	vehicles.reserve(train.size());
	std::ranges::transform(train, std::back_inserter(vehicles), [](auto const &Entry) { return Entry.first; });
	// the air of a step, as compute_movement_() and the exchange through the hoses after it step it. the driver's valve gets the
	// average pressure in the brake pipe of the consist, as TDynamicObject::GetEPP() gives it
	auto const stepAir = [this, &vehicles]() {
		auto pipe{0.0};
		auto length{0.0};
		for (auto const *vehicle : vehicles)
		{
			pipe += vehicle->brakePipe.Pressure() * vehicle->Dim.L;
			length += vehicle->Dim.L;
		}
		brakes.equivalentPipePressure = pipe / length;
		for (auto *vehicle : vehicles)
		{
			vehicle->air.UpdatePressure();
			vehicle->UpdateBrakePressure(step);
			vehicle->UpdatePipePressure(step);
			vehicle->UpdateScndPipePressure(step);
		}
		UpdatePipeCouplers(vehicles, step);
	};
	auto const pressures = [&vehicles]() {
		std::vector<double> values;
		values.reserve(vehicles.size() * 2);
		for (auto const *vehicle : vehicles)
		{
			values.push_back(vehicle->brakePipe.Pressure());
			values.push_back(vehicle->brakes.cylinderPressure);
		}
		return values;
	};
	// a second at a time, till no pipe and no cylinder changes in one, two minutes at most
	auto previous{pressures()};
	auto settled{false};
	for (int check = 0; check < maxChecks && false == settled; ++check)
	{
		for (int i = 0; i < stepsPerCheck; ++i)
		{
			stepAir();
		}
		auto current{pressures()};
		settled = std::ranges::equal(current, previous, [](double const Now, double const Before) { return std::abs(Now - Before) <= tolerance; });
		previous = std::move(current);
	}
}

// *************************************************************************************************
// Oblicza przemieszczenie taboru
// *************************************************************************************************
double physics::Vehicle::ComputeMovement(double dt, double dt1, const TTrackShape &Shape, TTrackParam const &Track, TTractionParam const &ElectricTraction, TLocation const &NewLoc, TRotation const & /*NewRot*/)
{

	if (!DamageFlag.HasAll(VehicleDamage::derailed))
	{ // Ra: to przepisywanie tu jest bez sensu
		RunningShape = Shape;
		RunningTrack = Track;
		RunningTraction = ElectricTraction;

		// if (!DynamicBrakeFlag)
		//     RunningTraction.TractionVoltage = ElectricTraction.TractionVoltage /*-
		//                                       abs(ElectricTraction.TractionResistivity *
		//                                           (Itot + HVCouplers[0][0] + HVCouplers[1][0]))*/;
		// else
		//     RunningTraction.TractionVoltage =
		//         ElectricTraction.TractionVoltage /*-
		//         abs(ElectricTraction.TractionResistivity * Itot *
		//             0)*/; // zasadniczo ED oporowe nie zmienia napięcia w sieci
	}
	else if (OffTrack.active())
	{
		// off the track the grade is that of the ground under it, along its heading
		RunningShape.dHtrack = Shape.dHtrack;
	}

	if (CategoryFlag == 4)
		offsetTrackV = totalMass / (Dim.L * Dim.W * 1000.0);
	else if (TestFlag(CategoryFlag, 1) && TestFlag(RunningTrack.CategoryFlag, 1) && DamageFlag.HasAll(VehicleDamage::derailed))
	{
		offsetTrackV = -0.2;
		offsetTrackH = Sign(RunningShape.R) * 0.2;
	}

	// NewRot (the heading of the vehicle, modelRot.z, from TDynamicObject) isn't used here or in FastComputeMovement(): the member
	// Rot it was kept in had no reader left once CollisionDetect() went over to CollisionVelocity(). The parameter can go together
	// with its callers
	location = NewLoc;

	if (dL == 0) // oblicz przesuniecie}
	{
		auto const AccSprev{accS};
		// przyspieszenie styczne
		accS = std::lerp(AccSprev, FTotal / totalMass, 0.5);
		// std::clamp( dt * 3.0, 0.0, 1.0 ) ); // prawo Newtona ale z wygladzaniem (średnia z poprzednim)

		// a vehicle derailed by the physical criteria slides on with the friction of ComputeTotalForce(), and so does one
		// derailed the legacy way with physics.collisions new
		if (DamageFlag.HasAll(VehicleDamage::derailed) && derailOutcome == derailment::outcome::none && false == legacy_derailed_slides(*this))
			accS = -Sign(travelSpeed) * g * 1; // random(0.0, 0.1)
		// stuck in the ballast: the friction holds a derailed vehicle once it stopped, until the forces on it are larger
		auto const stuck{(derailOutcome != derailment::outcome::none || legacy_derailed_slides(*this)) && travelSpeed == 0.0 && std::abs(FTrain) <= std::abs(FStand)};
		if (stuck)
			accS = 0.0;

		// przyspieszenie normalne
		if (abs(Shape.R) > 0.01)
			accN = square(travelSpeed) / Shape.R + g * Shape.dHrail / TrackW; // Q: zamieniam SQR() na sqr()
		else
			accN = g * Shape.dHrail / TrackW;

		// velocity change
		auto const Vprev{travelSpeed};
		travelSpeed += (3.0 * accS - AccSprev) * dt / 2.0; // przyrost predkosci
		if (stuck)
			travelSpeed = 0.0;
		if (travelSpeed * Vprev <= 0 && std::abs(FStand) > std::abs(FTrain))
		{
			// tlumienie predkosci przy hamowaniu
			// zahamowany
			travelSpeed = 0;
		}

		// tangential acceleration, from velocity change
		accSVBased = std::lerp(accSVBased, (travelSpeed - Vprev) / dt, std::clamp(dt * 3.0, 0.0, 1.0));

		// vertical acceleration
		accVert = std::abs(accVert) < 0.01 ? 0.0 : accVert * 0.5;
		// szarpanie
		/*
		#ifdef EU07_USE_FUZZYLOGIC
		        if( FuzzyLogic( ( 10.0 + Track.DamageFlag ) * emptyMass * Vel / vmax, 500000.0, p_accn ) ) {
		            // Ra: czemu tu masa bez ładunku?
		            AccV /= ( 2.0 * 0.95 + 2.0 * Random() * 0.1 ); // 95-105% of base modifier (2.0)
		        }
		        else
		#endif
		            AccV = AccV / 2.0;

		        if (AccV > 1.0)
		            accN += (7.0 - Random(5)) * (100.0 + Track.DamageFlag / 2.0) * AccV / 2000.0;
		*/
		// wykolejanie na luku oraz z braku szyn
		if (TestFlag(CategoryFlag, 1))
		{
			if (TestFlag(Track.DamageFlag, dtrack_norail))
				Derail(END_OF_TRACK);
			// too fast in a curve: the legacy draw in every step (physics.derailment old), or the physical criteria
			// once the step's distance is known, below
			if ((Global.derailment == global_settings::derailment_model::old || Global.derailment == global_settings::derailment_model::monitor) && FuzzyLogic(accN / g * (1.0 + 0.1 * (Track.DamageFlag & dtrack_freerail)), TrackW / Dim.H, 1))
				Derail(TOO_HIGH_SPEED);
			// wykolejanie na poszerzeniu toru
			if (FuzzyLogic(abs(Track.Width - TrackW), TrackW / 10.0, 1))
				Derail(GAUGE_MISMATCH);
		}
		// wykolejanie wkutek niezgodnosci kategorii toru i pojazdu
		if (!TestFlag(RunningTrack.CategoryFlag, CategoryFlag))
			Derail(WRONG_TRACK_TYPE);

		// przyrost dlugosci czyli przesuniecie
		dL = (3.0 * travelSpeed - Vprev) * dt / 2.0; // metoda Adamsa-Bashfortha}
		if (Global.derailment == global_settings::derailment_model::physical || Global.derailment == global_settings::derailment_model::monitor)
		{
			// over the distance of this step and of the simpler ones of the frame before it
			check_derailment(Shape, Track, derailmentDistance + std::abs(dL));
		}
		derailmentDistance = 0.0;
		// ale jesli jest kolizja (zas. zach. pedu) to...}
		for (auto const b : VehicleEnds)
			if (Couplers[b].CheckCollision)
				CollisionDetect(b, dt); // zmienia niejawnie AccS, V !!!
		buffer_stop_contact(dt);
		check_pushed_off(dt, std::abs(dL));

	} // liczone dL, predkosc i przyspieszenie

	auto const d{(EngineType == TEngineType::WheelsDriven ? dL * CabActive : // na chwile dla testu
	                                                        dL)};

	distCounter += fabs(dL) / 1000.0;
	Odometer.run(dL);
	dL = 0;

	// koniec procedury, tu nastepuja dodatkowe procedury pomocnicze
	compute_movement_(dt);

	// security system
	SecuritySystemCheck(dt1);

	return d;
};

// *************************************************************************************************
// Oblicza przemieszczenie taboru - uproszczona wersja
// *************************************************************************************************

double physics::Vehicle::FastComputeMovement(double dt, const TTrackShape & /*Shape*/, TTrackParam & /*Track*/, TLocation const &NewLoc, TRotation const & /*NewRot*/)
{
	location = NewLoc;

	if (dL == 0) // oblicz przesuniecie
	{
		auto const AccSprev{accS};
		// przyspieszenie styczne
		accS = std::lerp(AccSprev, FTotal / totalMass, 0.5);
		// std::clamp( dt * 3.0, 0.0, 1.0 ) ); // prawo Newtona ale z wygladzaniem (średnia z poprzednim)

		if (DamageFlag.HasAll(VehicleDamage::derailed) && derailOutcome == derailment::outcome::none && false == legacy_derailed_slides(*this))
			accS = -Sign(travelSpeed) * g * 1; // * random(0.0, 0.1)
		auto const stuck{(derailOutcome != derailment::outcome::none || legacy_derailed_slides(*this)) && travelSpeed == 0.0 && std::abs(FTrain) <= std::abs(FStand)};
		if (stuck)
			accS = 0.0;

		// simple mode skips calculation of normal acceleration

		// velocity change
		auto const Vprev{travelSpeed};
		travelSpeed += (3.0 * accS - AccSprev) * dt / 2.0; // przyrost predkosci
		if (stuck)
			travelSpeed = 0.0;
		if (travelSpeed * Vprev <= 0 && std::abs(FStand) > std::abs(FTrain))
		{
			// tlumienie predkosci przy hamowaniu
			// zahamowany
			travelSpeed = 0;
		}

		// simple mode skips calculation of tangential acceleration

		// simple mode skips calculation of vertical acceleration
		accVert = 0.0;

		// a vehicle derailed by the physical criteria slides on with the friction of ComputeTotalForce(), and so does one
		// derailed the legacy way with physics.collisions new
		if (true == DamageFlag.HasAll(VehicleDamage::derailed) && derailOutcome == derailment::outcome::none && false == legacy_derailed_slides(*this) && Vel < 1.0)
		{
			travelSpeed = 0.0;
			accS = 0.0;
		}

		dL = (3.0 * travelSpeed - Vprev) * dt / 2.0; // metoda Adamsa-Bashfortha
		// the criteria of derailment go by the distance, checked in the full step which ends the frame
		derailmentDistance += std::abs(dL);
		// ale jesli jest kolizja (zas. zach. pedu) to...
		for (auto const b : VehicleEnds)
			if (Couplers[b].CheckCollision)
				CollisionDetect(b, dt); // zmienia niejawnie AccS, V !!!
		buffer_stop_contact(dt);
		check_pushed_off(dt, std::abs(dL));
	} // liczone dL, predkosc i przyspieszenie

	auto const d{(EngineType == TEngineType::WheelsDriven ? dL * CabActive : // na chwile dla testu
	                                                        dL)};

	distCounter += fabs(dL) / 1000.0;
	Odometer.run(dL);
	dL = 0;

	// koniec procedury, tu nastepuja dodatkowe procedury pomocnicze
	compute_movement_(dt);

	return d;
};

// updates shared between 'fast' and regular movement computation methods
void physics::Vehicle::compute_movement_(double const Deltatime)
{

	// sprawdzanie i ewentualnie wykonywanie->kasowanie poleceń
	if (loadStatus > 0) // czas doliczamy tylko jeśli trwa (roz)ładowanie
		LastLoadChangeTime += Deltatime; // czas (roz)ładunku

	RunInternalCommand();

	// relay settings
	// adjust motor overload relay threshold
	if (EngineType == TEngineType::ElectricSeriesMotor && imaxHi > imaxLo)
	{
		if (motorOverloadRelayHighThreshold)
		{ // set high threshold
			if (trainType != train_type::et42 ? RList[mainCtrlPos].Bn < 2 : mainCtrlPos == 0)
			{
				Imax = imaxHi;
			}
		}
		else
		{ // set low threshold
			if (trainType != train_type::et42 || mainCtrlPos == 0)
			{
				Imax = imaxLo;
			}
		}
	}

	// Uproszczona symulacja wentylatorow rezystora hamowania

	// Prad oddawany na rezystor

	if (dieselCircuitTakesEffort())
	{
		// a main circuit which takes the effort set brakes with its motors itself, and the fans are those of its resistor
		brakes.electrodynamic.resistorFansRunning = dieselMainCircuit->BrakingResistorFanStage() > 0;
	}
	// Wlacz wentylator jesli prad rekuperacji przekroczy maksymalny dla pasywnego chlodzenia rezystora
	else if (double Irh = abs(inductionMotor.state.electricalPower) - abs(inductionMotor.state.lineCurrent); Irh > brakes.electrodynamic.resistorPassiveMaxCurrent && inductionMotor.state.lineCurrent < 0)
	{
		brakes.electrodynamic.resistorFansTimer = 0;
		brakes.electrodynamic.resistorFansRunning = true;
	}
	else
	{
		brakes.electrodynamic.resistorFansTimer += Deltatime;
		if (brakes.electrodynamic.resistorFansTimer > brakes.electrodynamic.resistorFansSustain)
			brakes.electrodynamic.resistorFansRunning = false;
	}

	// the master controller set directly, not through IncMainCtrl()/DecMainCtrl() (AI, consist): the locked shunt follows it as well
	ScndCtrlResistiveLockCheck();
	// automatyczny rozruch, silnik spalinowy
	if (Drive().UpdateEngine(*this, Deltatime))
	{
		SetFlag(soundFlag, sound::relay);
	}

	// TODO: gather and move current calculations to dedicated method
	TotalCurrent = 0;

	// low voltage power sources
	LowVoltagePowerCheck(Deltatime);
	// power sources
	PantographsCheck(Deltatime);
	GensetCheck(Deltatime);
	// main circuit
	MainsCheck(Deltatime);
	// traction motors
	MotorBlowersCheck(Deltatime);
	// uklady hamulcowe:
	ConverterCheck(Deltatime);
	air.UpdatePressure();
	if (air.config.mainReservoirVolume > 0.0)
	{
		// sprężarka musi mieć jakąś niezerową wydajność żeby rozważać jej załączenie i pracę
		CompressorCheck(Deltatime);
	}
	if (Power > 1.0)
	{
		// w rozrządczym nie (jest błąd w FIZ!) - Ra 2014-07: teraz we wszystkich
		UpdatePantVolume(Deltatime); // Ra 2014-07: obsługa zbiornika rozrządu oraz pantografów
	}
	// heating
	HeatingCheck(Deltatime);
	// lighting
	LightsCheck(Deltatime);

	UpdateBrakePressure(Deltatime);
	UpdatePipePressure(Deltatime);
	UpdateBatteryVoltage(Deltatime);
	UpdateScndPipePressure(Deltatime); // druga rurka, youBy

	if ((brakes.emuDynamic.checkedCoupler & 1) != 0 && Couplers[VehicleEnd::front].CouplingFlag.HasAny(Coupling::control))
	{
		brakes.electrodynamic.emuWorking &= Couplers[VehicleEnd::front].Connected->brakes.electrodynamic.emuWorking;
	}
	if ((brakes.emuDynamic.checkedCoupler & 2) != 0 && Couplers[VehicleEnd::rear].CouplingFlag.HasAny(Coupling::control))
	{
		brakes.electrodynamic.emuWorking &= Couplers[VehicleEnd::rear].Connected->brakes.electrodynamic.emuWorking;
	}

	if (brakes.antiSlipTimer > 0.8 && brakes.config.antiSlipType != 128)
	{ // ASBSpeed=0.8
		// hamulec antypoślizgowy - wyłączanie
		brakes.distributor->ASB(0);
	}
	brakes.antiSlipTimer += Deltatime;
	// automatic doors
	update_doors(Deltatime);

	m_plc.update(Deltatime);

	PowerCouplersCheck(Deltatime, Coupling::highVoltage);
	PowerCouplersCheck(Deltatime, Coupling::power110v);
	PowerCouplersCheck(Deltatime, Coupling::power24v);

	lowVoltage.SetSupply(std::max(PowerCircuits[0].first, GetTrainsetVoltage(Coupling::power24v)), PowerCircuits[1].first > 0 || GetTrainsetVoltage(Coupling::power110v) > 0);
}

// *************************************************************************************************
// Q: 20160710
// Siła napędzająca drezynę po naciśnięciu wajhy
// *************************************************************************************************
bool physics::Vehicle::AddPulseForce(int Multipler)
{
	bool APF;
	if (EngineType == TEngineType::WheelsDriven && EnginePowerSource.SourceType == TPowerSource::InternalSource && EnginePowerSource.PowerType == TPowerType::BioPower)
	{
		DirActive = CabActive;
		DirAbsolute = DirActive * CabActive;
		if (Vel > 0)
			PulseForce = std::min(1000.0 * Power / (abs(travelSpeed) + 0.1), Ftmax);
		else
			PulseForce = Ftmax;
		if (PulseForceCount > 1000.0)
			PulseForce = 0;
		else
			PulseForce = PulseForce * Multipler;
		PulseForceCount = PulseForceCount + abs(Multipler);
		APF = PulseForce > 0;
	}
	else
		APF = false;
	return APF;
}

// *************************************************************************************************
// yB: 20190909
// sypanie piasku reczne
// *************************************************************************************************
bool physics::Vehicle::SandboxManual(bool const State, range_t const Notify)
{
	bool result{false};

	if (SandDoseManual != State)
	{
		if (SandDoseManual == false)
		{
			// switch on
			if (Sand > 0)
			{
				SandDoseManual = true;
				result = true;
			}
		}
		else
		{
			// switch off
			SandDoseManual = false;
			result = true;
		}
	}

	Sandbox(SandDoseManual || SandDoseAuto, Notify);

	return result;
}

// *************************************************************************************************
// yB: 20190909
// sypanie piasku automatyczne
// *************************************************************************************************
bool physics::Vehicle::SandboxAuto(bool const State, range_t const Notify)
{
	bool result{false};
	if (bool NewState = State && SandDoseAutoAllow; SandDoseAuto != NewState)
	{
		if (SandDoseAuto == false)
		{
			// switch on
			if (Sand > 0)
			{
				SandDoseAuto = true;
				result = true;
			}
		}
		else
		{
			// switch off
			SandDoseAuto = false;
			result = true;
		}
	}

	Sandbox(SandDoseManual || SandDoseAuto, Notify);

	return result;
}

// *************************************************************************************************
// Q: 20160713
// sypanie piasku
// *************************************************************************************************
bool physics::Vehicle::Sandbox(bool const State, range_t const Notify)
{
	bool result{false};

	if (sandDose != State)
	{
		if (sandDose == false)
		{
			// switch on
			if (Sand > 0 && DirActive != 0)
			{
				sandDose = true;
				result = true;
			}
		}
		else
		{
			// switch off
			sandDose = false;
			result = true;
		}
	}

	if (Notify != range_t::local)
	{
		// if requested pass the command on
		auto const couplingtype = Notify == range_t::unit ? Coupling::control | Coupling::permanent : Coupling::control;

		if (State == true)
		{
			// switch on
			SendCtrlToNext(VehicleCommand::sandbox, 1, CabActive, couplingtype);
		}
		else
		{
			// switch off
			SendCtrlToNext(VehicleCommand::sandbox, 0, CabActive, couplingtype);
		}
	}

	return result;
}

// *************************************************************************************************
// yB: 20190909
// włączenie / wyłączenie automatycznej piasecznicy
// *************************************************************************************************
bool physics::Vehicle::SandboxAutoAllow(bool State)
{
	// SendCtrlToNext(VehicleCommand::sandboxAutoAllow, int(State), CabActive, Coupling::control);

	if (SandDoseAutoAllow != State)
	{
		SandDoseAutoAllow = State;
		return true;
	}
	else
		return false;
}

// *************************************************************************************************
// Q: 20160713
// Obliczenie stałych potrzebnych do dalszych obliczeń
// *************************************************************************************************
void physics::Vehicle::ComputeConstans(void)
{
	double BearingF;
	double RollF;
	double HideModifier;
	double Curvature; // Ra 2014-07: odwrotność promienia

	TotalMassxg = totalMass * g; // TotalMass*g
	BearingF = DamageFlag.HasAny(VehicleDamage::bearing) ? 2.0 : 0;

	HideModifier = 0; // int(Couplers[0].CouplingFlag>0)+int(Couplers[1].CouplingFlag>0);

	if (BearingType == 0)
		RollF = 0.05; // slizgowe
	else
		RollF = 0.015; // toczne
	RollF += BearingF / 200.0;

	//    if (NPoweredAxles > 0)
	//     RollF = RollF * 1.5;    //dodatkowe lozyska silnikow

	if (nPoweredAxles > 0) // drobna optymalka
	{
		RollF += 0.025;
		//       if (Ft * Ft < 1)
		//         HideModifier = HideModifier - 3;
	}
	Ff = TotalMassxg * (BearingF + RollF * travelSpeed * travelSpeed / 10.0) / 1000.0;
	// dorobic liczenie temperatury lozyska!
	FrictConst1 = TotalMassxg * RollF / 10000.0;
	// the weight the file's running resistance is for: of the vehicle with its load, without the masses turning
	auto const loadedWeight{(totalMass - mred) * g};
	if (runningResistanceSquare >= 0.0)
	{
		// the part with the square of the speed from the file (Dimensions: Rb) in place of the one by the bearings and the
		// driven axles, and nothing else: a damaged bearing adds what it adds to that one, by the same weight
		FrictConst1 = (loadedWeight * runningResistanceSquare + TotalMassxg * BearingF / 2000.0) * 0.001;
		Ff = (TotalMassxg * BearingF + FrictConst1 * 1000.0 * travelSpeed * travelSpeed) / 1000.0;
	}
	// drag calculation
	{
		// NOTE: draft effect of previous vehicle is simplified and doesn't have much to do with reality
		auto const *previousvehicle{Couplers[travelSpeed >= 0.0 ? VehicleEnd::front : VehicleEnd::rear].Connected};
		auto dragarea{Dim.W * Dim.H};
		if (previousvehicle)
		{
			dragarea = std::max(0.0, dragarea - 0.85 * previousvehicle->Dim.W * previousvehicle->Dim.H);
		}
		dragConst = Cx * dragarea;
		FrictConst1 += dragConst;
	}

	if (CategoryFlag & 1)
	{
		Curvature = RunningShape.R == 0.0 ? // zero oznacza nieskończony promień
		                0.0 :
		                1.0 / std::abs(RunningShape.R);
	}
	else
	{
		// vehicles other than trains don't experience friction against the rail on curves
		Curvature = 0.0;
	}
	// opór składu na łuku (youBy): +(500*TrackW/R)*TotalMassxg*0.001 do FrictConst2s/d
	FrictConst2s = TotalMassxg * (500.0 * TrackW * Curvature + 2.5 - HideModifier + 2 * BearingF / 4.0) * 0.001;
	FrictConst2d = TotalMassxg * (500.0 * TrackW * Curvature + 2.0 - HideModifier + BearingF / 4.0) * 0.001;
	if (runningResistanceConstant >= 0.0)
	{
		// the part which doesn't change with the speed from the file (Dimensions: Ra) in place of the 2 N/kN, and nothing
		// else: the curve, a damaged bearing and the 0.5 N/kN more of a vehicle standing as before, by the same weight
		auto const fromFile{loadedWeight * runningResistanceConstant * 0.001};
		FrictConst2s = TotalMassxg * (500.0 * TrackW * Curvature + 0.5 - HideModifier + 2 * BearingF / 4.0) * 0.001 + fromFile;
		FrictConst2d = TotalMassxg * (500.0 * TrackW * Curvature - HideModifier + BearingF / 4.0) * 0.001 + fromFile;
	}
}

// *************************************************************************************************
// Q: 20160713
// Oblicza masę ładunku
// *************************************************************************************************
void physics::Vehicle::ComputeMass()
{
	// Ra: na razie tak, ale nie wszędzie masy wirujące się wliczają
	totalMass = emptyMass + mred;

	if (loadAmount == 0)
	{
		return;
	}

	// include weight of carried load
	auto loadtypeunitweight{0.f};

	if (ToLower(LoadQuantity) == "tonns")
	{
		loadtypeunitweight = 1000;
	}
	else
	{
		auto const lookup{simulation::Weights.find(LoadType.name)};
		loadtypeunitweight = lookup != simulation::Weights.end() ? lookup->second : 1000.f; // legacy default unit weight value
	}

	totalMass += loadAmount * loadtypeunitweight;
}

// *************************************************************************************************
// Q: 20160713
// Obliczanie wypadkowej siły z wszystkich działających sił
// *************************************************************************************************
// TBD, TODO: move some of the calculations out of the method, they're relevant to more than just force calculations
void physics::Vehicle::ComputeTotalForce(double dt)
{

	Vel = std::abs(travelSpeed) * 3.6; // prędkość w km/h

	// McZapkie-031103: sprawdzanie czy warto liczyc fizyke i inne updaty
	// ABu 300105: cos tu mieszalem , dziala teraz troche lepiej, wiec zostawiam
	{
		// asleep, the brake force is the one of the step it fell asleep in: a vehicle whose brakes have changed since, released
		// or applied, wakes for the 5 s of LastSwitchingTime, which take the new force into FStand, and sleeps again if it's
		// still held. none of the causes of the test below, so as "other"
		if (brakes_changed_asleep())
			switch_physics(true, wake_cause::other);

		auto const vehicleisactive{CabActive != 0 || Vel > 0.0001 || accelerating() || LastSwitchingTime < 5 || is_multiple_unit()};

		auto const movingvehicleahead{Neighbours[VehicleEnd::front].vehicle != nullptr &&
		                              (Neighbours[VehicleEnd::front].vehicle->physics->Vel > 0.0001 || Neighbours[VehicleEnd::front].vehicle->physics->accelerating())};

		auto const movingvehiclebehind{Neighbours[VehicleEnd::rear].vehicle != nullptr &&
		                               (Neighbours[VehicleEnd::rear].vehicle->physics->Vel > 0.0001 || Neighbours[VehicleEnd::rear].vehicle->physics->accelerating())};

		auto const calculatephysics{vehicleisactive || movingvehicleahead || movingvehiclebehind};

		switch_physics(calculatephysics, Vel > 0.0001                     ? wake_cause::speed :
		                                 accelerating()                   ? wake_cause::acceleration :
		                                 vehicleisactive                  ? wake_cause::rest :
		                                                                    wake_cause::neighbour);
	}

	if (false == physicActivation)
	{
		return;
	}

	// juz zoptymalizowane:
	FStand = FrictionForce(); // siła oporów ruchu
	FStand += SnowForce();
	if (true == DamageFlag.HasAll(VehicleDamage::derailed))
	{
		if (derailOutcome != derailment::outcome::none)
		{
			// off the rails by the physical criteria: the vehicle slides on the sleepers and the ballast, or on its side;
			// off the track on the ground, as far as it tipped over (physics.derailment new)
			auto const friction{OffTrack.active() ? OffTrack.friction() : derailment::sliding_friction(derailOutcome)};
			FStand = friction * (totalMass - mred) * g;
		}
		else if (legacy_derailed_slides(*this))
		{
			// derailed the legacy way with physics.collisions new: the deceleration of g of the legacy model, as a friction
			FStand = totalMass * g;
		}
		else
		{
			// HACK: crude way to reduce speed after derailment
			// TBD, TODO: more accurate approach?
			FStand *= 1e20;
		}
	}
	double old_nrot = abs(nrotValue);
	nrotValue = v2n(); // przeliczenie prędkości liniowej na obrotową

	if (true == TestFlag(brakes.config.method, bp_MHS) && brakePipe.Pressure() < 3.0 // ustawione na sztywno na 3 bar
	    && Vel > 45 && true == TestFlag(brakes.delaySetting, bdelay_M))
	{
		// doliczenie hamowania hamulcem szynowym
		FStand += brakes.config.trackBrakeForce;
	}
	// w charakterystykach jest wartość siły hamowania zamiast nacisku

	LastSwitchingTime += dt;
	Drive().UpdateEngineVoltage(*this, dt);

	FTrain = Power > 0 ? TractionForce(dt) : 0;
	double FT_factor = 1.0;
	if (EngineType == TEngineType::ElectricInductionMotor && inductionMotor.inverterRatio > 0.0)
	{
		FT_factor = 1.0 / inductionMotor.inverterRatio;
		FTrain *= FT_factor;
	}

	UpdateBrakeWeather(dt);
	UpdateBrakeHeat(dt);
	brakingForce = BrakeForce(RunningTrack);
	// poslizg
	if (wheelsetAdhesion.config.enabled && nAxles > 0)
	{
		UpdateWheelsetAdhesion(dt);
	}
	else
	{
		UpdateVehicleSlip(dt);
	}
	nrot_eps = (abs(nrotValue) - old_nrot) / dt;
	// doliczenie sił z innych pojazdów
	for (auto const end : VehicleEnds)
	{
		// a new step: the hit of the pair not taken by either vehicle yet
		Couplers[end].hit_handled = false;
		Couplers[end].hit_force = 0.0;
		Couplers[end].hit_duration = 0.0;
		Couplers[end].since_crush += dt;
		Couplers[end].closing = 0.0;
		if (Neighbours[end].vehicle != nullptr)
		{
			// the velocities before the step, the forces of all the vehicles come before their movement
			Couplers[end].closing = -CouplerVelocityDifference(end, *Neighbours[end].vehicle->physics, Neighbours[end].FacingEnd()) * DirF(end);
			Couplers[end].CForce = CouplerForce(end, dt);
			// off the track (physics.derailment new) the vehicles are apart in another direction than along the axis of
			// this one: of the force between them, along it the share the gap goes by, which for ends gone past each
			// other is the other way. the force as a whole stays in CForce, for the motion off the track
			FTrain += Couplers[end].CForce * (Neighbours[end].off_track ? coupler_gap_change(end, 1.0, 0.0) * DirF(end) : 1.0);
			// what the buffers of the pair take in, for the budget of the crush (physics.collisions new and monitor)
			auto &coupler{Couplers[end]};
			coupler.contact.update(coupler.Dist < 0.0, coupler.CheckCollision, coupler.closing, compression_at(coupler, end), std::max(0.0, -coupler.Dist), dt);
			note_meeting(end, dt);
		}
		else
		{
			Couplers[end].CForce = 0;
			Couplers[end].contact.reset();
		}
	}

	FStand += brakingForce;
	// doliczenie składowej stycznej grawitacji
	FTrain /= FT_factor;
	FTrain += TotalMassxg * RunningShape.dHtrack;
	// the wind pushes the body, as the gravity does: against the vehicle, or on with it
	FTrain += WeatherDragForce();
	//! niejawne przypisanie zmiennej!
	FTotal = FTrain - Sign(travelSpeed) * FStand;
}

double physics::Vehicle::BrakeForceR(double ratio, double velocity) const
{
	double press = 0;
	ratio = brakes.distributor->GetBrakeRatio(ratio);
	if (brakes.config.maxPressureMass > 2)
	{
		press = brakes.config.maxCylinderPressure[1] + (brakes.config.maxCylinderPressure[3] - brakes.config.maxCylinderPressure[1]) * std::min(1.0, (totalMass - emptyMass) / (brakes.config.maxPressureMass - emptyMass));
	}
	else
	{
		if (brakes.config.maxCylinderPressure[1] > 0.1)
		{
			press = brakes.config.maxCylinderPressure[brakes.loadSetting];
		}
		else
		{
			press = brakes.config.maxCylinderPressure[3];
			if (brakes.electrodynamic.type == dbrake_automatic)
				ratio = ratio + (1.5 - ratio) * std::min(1.0, Vel * 0.02);
			if (brakes.delaySetting & bdelay_R && brakes.config.method % 128 != bp_Cosid && brakes.config.method % 128 != bp_D1 && brakes.config.method % 128 != bp_D2 && Power < 1)
				ratio *= brakes.distributor->GetRapidRatio(velocity);
			if (trainType == train_type::dmu && velocity < 30.0)
			{
				ratio -= 0.3;
			}
		}
	}
	return BrakeForceP(press * ratio, velocity);
}

double physics::Vehicle::BrakeForceP(double press, double velocity) const
{
	double BFP = 0;
	double K = ((press * brakes.config.pressureToForce - brakes.config.cylinders.springForce) * brakes.config.cylinders.leverRatio[0] - brakes.config.cylinders.slackAdjusterForce) * brakes.config.cylinders.riggingEfficiency;
	K *= static_cast<double>(brakes.config.cylinders.count) / (nAxles * std::max(1, brakes.config.blocksPerAxle));
	BFP = brakes.distributor->GetFC(velocity, K) * K * (nAxles * std::max(1, brakes.config.blocksPerAxle)) * 1000;
	return BFP;
}

// the pressure for a force, by the force of the greatest pressure of the cylinders and the pressure their springs and the
// slack adjuster take before the pads press at all: exact where the friction doesn't change with the force on a pad
double physics::Vehicle::brakePressureForForce(double const force) const
{
	if (force <= 0.0)
	{
		return 0.0;
	}
	auto const &cylinders{brakes.config.cylinders};
	auto const full{brakes.config.maxCylinderPressure[3]};
	auto const fullForce{BrakeForceP(full, Vel)};
	if (brakes.config.pressureToForce <= 0.0 || cylinders.leverRatio[0] <= 0.0 || fullForce <= 0.0)
	{
		// no force by the pressure to count with: the valve isn't held
		return full;
	}
	auto const idle{(cylinders.slackAdjusterForce / cylinders.leverRatio[0] + cylinders.springForce) / brakes.config.pressureToForce};
	return idle + (full - idle) * force / fullForce;
}

// *************************************************************************************************
// Q: 20160713
// oblicza siłę na styku koła i szyny
// *************************************************************************************************
double physics::Vehicle::BrakeForce(TTrackParam const & /*Track*/)
{

	double K{0};
	double brakeforce{0};

	switch (brakes.config.localKind)
	{
	case TLocalBrake::ManualBrake:
	{
		K = brakes.config.maxForce * ManualBrakeRatio();
		break;
	}
	case TLocalBrake::HydraulicBrake:
	{
		K = brakes.config.maxForce * LocalBrakeRatio();
		break;
	}
	default:
	{
		break;
	}
	}

	if (brakes.config.hasHandBrake == true)
	{
		K = brakes.config.maxForce * ManualBrakeRatio();
	}

	// the spring brake of a vehicle prepared for hauling (PulleeMode) is released by hand: no force, whatever its cylinder has
	if (brakes.spring.isReady && false == pulleeMode)
		K += std::max(0.0, brakes.spring.minForcePressure - brakes.spring.cylinder->P()) * brakes.spring.maxForce;

	u = (brakes.cylinderPressure * brakes.config.pressureToForce - brakes.config.cylinders.springForce) * brakes.config.cylinders.leverRatio[0] - brakes.config.cylinders.slackAdjusterForce;
	if (u * brakes.config.cylinders.riggingEfficiency > Ntotal) // histereza na nacisku klockow
		Ntotal = u * brakes.config.cylinders.riggingEfficiency;
	else
	{
		u = (brakes.cylinderPressure * brakes.config.pressureToForce - brakes.config.cylinders.springForce) * brakes.config.cylinders.leverRatio[0] - brakes.config.cylinders.slackAdjusterForce;
		if (u * (2.0 - brakes.config.cylinders.riggingEfficiency) < Ntotal) // histereza na nacisku klockow
			Ntotal = u * (2.0 - brakes.config.cylinders.riggingEfficiency);
	}

	auto const NBrakeAxles{nAxles};

	if (NBrakeAxles * brakes.config.blocksPerAxle > 0)
	{
		if (Ntotal > 0) // nie luz
			K += Ntotal; // w kN
		K *= static_cast<double>(brakes.config.cylinders.count) / (NBrakeAxles * static_cast<double>(brakes.config.blocksPerAxle)); // w kN na os
	}
	if (brakes.config.kind == TBrakeSystem::Pneumatic || brakes.config.kind == TBrakeSystem::ElectroPneumatic)
	{
		u = brakes.distributor->GetFC(Vel, K);
		brakes.unitForce = u * K * 1000.0; // sila na jeden klocek w N
	}
	else
		brakes.unitForce = K * 1000.0;
	//     if (LocalBrake=ManualBrake)or(MBrake=true)) and (BrakePress<0.3) then
	//      Fb:=UnitBrakeForce*NBpA {ham. reczny dziala na jedna os}
	//     else  //yB: to nie do konca ma sens, ponieważ ręczny w wagonie działa na jeden cylinder
	//     hamulcowy/wózek, dlatego potrzebne są oddzielnie liczone osie
	brakeforce = brakes.unitForce * NBrakeAxles * std::max(1, brakes.config.blocksPerAxle);

	//  u:=((BrakePress*P2FTrans)-BrakeCylSpring*BrakeCylMult[BCMFlag]/BrakeCylNo-0.83*BrakeSlckAdj/(BrakeCylNo))*BrakeCylNo;
	// {  end; }
	return brakeforce;
}

// *************************************************************************************************
// Q: 20160713
// Obliczanie siły tarcia
// *************************************************************************************************
double physics::Vehicle::SnowForce() const
{
	if (RunningTrack.snow <= 0.0)
		return 0.0;
	// m the heads of the rails stand over the snow lying beside the sleepers; m the snow is pushed aside over (the width of the
	// front of a vehicle), and m the flanges cut through the snow between the rails
	double constexpr railhead{0.17};
	double constexpr width{3.0};
	double constexpr flanges{0.15};
	double const over{std::max(RunningTrack.snow - railhead, 0.0)};
	double const between{std::min(RunningTrack.snow, railhead)};
	// the snow set moving at the speed of the vehicle, and what it takes to break it up and press it when it hardly moves
	double const moving{travelSpeed * travelSpeed + 10.0};
	return RunningTrack.snow_density * (width * over + flanges * between) * moving;
}

double physics::Vehicle::WeatherDragForce() const
{
	auto const &settings{Global.physics_weather};
	if ((false == settings.enabled) || (dragConst <= 0.0))
		return 0.0;
	auto const wind{settings.wind};
	auto const along{wind ? runningWeather.wind_along : 0.0};
	auto const across{wind ? runningWeather.wind_across : 0.0};
	auto const density{settings.air_density ? runningWeather.air_density : 1.0};
	if ((along == 0.0) && (across == 0.0) && (density == 1.0))
		return 0.0;
	// the drag of the weather, less the one of the calm air FrictionForce() has already
	return weather_physics::aerodynamic_force(dragConst, travelSpeed, along, across, density, settings.wind_yaw) + Sign(travelSpeed) * dragConst * travelSpeed * travelSpeed;
}

void physics::Vehicle::UpdateBrakeWeather(double const dt)
{
	if (brakes.distributor == nullptr)
		return;
	auto const &settings{Global.physics_weather};
	if ((false == settings.enabled) || (false == settings.brakes))
	{
		brakeWeather = weather_physics::brake_state{};
		brakes.distributor->weather_factor(1.0);
		return;
	}
	// the heat of the braking of the previous step dries and thaws the blocks
	weather_physics::brake_weather const weather{runningWeather.rain, runningWeather.snow, runningWeather.temperature};
	weather_physics::update_brakes(brakeWeather, weather, travelSpeed, std::abs(brakingForce * travelSpeed), totalMass, dt);
	brakes.distributor->weather_factor(weather_physics::brake_factor(settings, brakes.distributor->material(), brakeWeather));
}

void physics::Vehicle::UpdateBrakeHeat(double const dt)
{
	auto *const circuit{dieselMainCircuit.Get()};
	if (brakes.distributor == nullptr || circuit == nullptr)
		return;
	// the heat of the braking of the previous step, as the weather of the brakes takes it
	circuit->UpdateBrakeHeat({.power = std::abs(brakingForce * travelSpeed), .speed = travelSpeed, .ambient = Global.AirTemperature, .dt = dt});
	brakes.distributor->SetHeatFactor(circuit->BrakeHeatFactor());
}

double physics::Vehicle::FrictionForce() const
{
	double FF = 0;
	// ABu 240205: chyba juz ekstremalnie zoptymalizowana funkcja liczaca sily tarcia
	if (abs(travelSpeed) > 0.01)
		FF = FrictConst1 * travelSpeed * travelSpeed + FrictConst2d;
	else
		FF = FrictConst1 * travelSpeed * travelSpeed + FrictConst2s;
	return FF;
}

// the wheels of the vehicle as a whole slipping, by Adhesive(): FTrain and brakingForce held to what the rail takes
void physics::Vehicle::UpdateVehicleSlip(double const dt)
{
	auto Fwheels{FTrain - brakingForce * Sign(travelSpeed)};
	if (Vel > 0.1 // crude trap, to prevent braked stationary vehicles from passing fb > mass * adhesive test
	    && std::abs(Fwheels) > TotalMassxg * Adhesive(RunningTrack.friction))
	{
		slippingWheels = true;
	}
	if (true == slippingWheels && Vel < 0.1 // the same crude trap: (nearly) stopped vehicle...
	    && std::abs(nrotValue * std::numbers::pi * wheelDiameter - travelSpeed) < 0.1 / 3.6) // ...with wheels turning at its speed, i.e. locked wheels at the end of a skid
	{
		// locked wheels never pass the rotation speed test below once the vehicle stops, and a skidding vehicle
		// keeps its braking force capped by the sliding adhesion, so the rest of the consist could push it around
		slippingWheels = false;
		nrotValue = travelSpeed / std::numbers::pi / wheelDiameter;
	}
	double temp_nrot = nrotValue;
	if (true == slippingWheels)
	{

		temp_nrot = ComputeRotatingWheel(Fwheels - Sign(nrotValue * std::numbers::pi * wheelDiameter - travelSpeed) * Adhesive(RunningTrack.friction) * TotalMassxg, dt, nrotValue);
		if (Sign(nrotValue * std::numbers::pi * wheelDiameter - travelSpeed) * Sign(temp_nrot * std::numbers::pi * wheelDiameter - travelSpeed) < 0)
		{
			slippingWheels = false;
			temp_nrot = travelSpeed / std::numbers::pi / wheelDiameter;
		}
	}
	if (true == slippingWheels)
	{
		Fwheels = Sign(temp_nrot * std::numbers::pi * wheelDiameter - travelSpeed) * TotalMassxg * Adhesive(RunningTrack.friction);
		LimitForcesToWheels(Fwheels);
		if (std::abs(nrotValue) < 0.1)
		{
			wheelFlat = sqrt(square(wheelFlat) + abs(Fwheels) / nAxles * Vel * 0.000002);
		}

		nrotValue = temp_nrot;
	}
}

// the wheels slipping: the tractive and the braking force held to Fwheels, what the rails take, the share of each as it
// was
void physics::Vehicle::LimitForcesToWheels(double const Fwheels)
{
	if (Fwheels * Sign(travelSpeed) > 0)
	{
		FTrain = Fwheels + brakingForce * Sign(travelSpeed);
	}
	else if (FTrain * Sign(travelSpeed) > 0)
	{
		brakingForce = FTrain * Sign(travelSpeed) - Fwheels * Sign(travelSpeed);
	}
	else
	{
		double const factor = FTrain - brakingForce * Sign(travelSpeed) != 0 ? Fwheels / (FTrain - brakingForce * Sign(travelSpeed)) : 1.0;
		brakingForce *= factor;
		FTrain *= factor;
	}
}

// AdhesionModel=Polach: the wheelsets each by the law of Polach (physics/components/wheelsetadhesion.h). while none slips
// FTrain and brakingForce stay as asked, the vehicle's reduced mass carrying the wheelsets along; one slipping, they're
// held to what the rails take, shared as the slip of the vehicle as a whole does
void physics::Vehicle::UpdateWheelsetAdhesion(double const dt)
{
	auto const speedFactor{wheelsetAdhesion.SpeedFactor(travelSpeed)};
	// the sand as the main circuit's type has it (DieselElectricMainCircuit::Sand()): with a gain of the wheelsets behind
	// the leading one, it goes before that one, the others run on what it leaves
	auto const sand{dieselMainCircuit ? dieselMainCircuit->Sand() : DieselElectricMainCircuit::SandGains{}};
	auto const sandLeading{sandDose && sand.trailing > 0.0};
	auto rail{sandLeading ? wheelsetAdhesion.Rail(RunningTrack.friction, true, sand.trailing) : wheelsetAdhesion.Rail(RunningTrack.friction, sandDose, sand.gain)};
	rail.mu0 *= speedFactor;
	auto leadingRail{wheelsetAdhesion.Rail(RunningTrack.friction, true, sand.gain)};
	leadingRail.mu0 *= speedFactor;
	auto const forward{travelSpeed != 0.0 ? travelSpeed > 0.0 : DirAbsolute >= 0};
	WheelsetAdhesion::Inputs const inputs{
	    .speed = travelSpeed,
	    .radius = 0.5 * wheelDiameter,
	    .inertia = AxleInertialMoment / nAxles,
	    .weight = TotalMassxg,
	    .wheelsets = nAxles,
	    .powered = nPoweredAxles,
	    .tractiveForce = FTrain,
	    .brakeForce = brakingForce,
	    .rail = rail,
	    .leading = sandLeading ? WheelsetAdhesion::LeadingWheelset(nAxles, forward) : 0u,
	    .leadingRail = leadingRail,
	    .dt = dt,
	    .pivotBase = bDist,
	    .bogieBase = aDist,
	    .forceShares = circuitForceShares(),
	    .forceDivisor = wheelsetForceDivisor,
	};
	auto const Fwheels{wheelsetAdhesion.Update(inputs)};
	slippingWheels = wheelsetAdhesion.IsSlipping();
	if (false == slippingWheels)
	{
		return;
	}
	LimitForcesToWheels(Fwheels);
	auto const rimSpeed{wheelsetAdhesion.RimSpeed(travelSpeed)};
	if (std::abs(rimSpeed) < 0.1 * std::numbers::pi * wheelDiameter)
	{
		wheelFlat = sqrt(square(wheelFlat) + abs(Fwheels) / nAxles * Vel * 0.000002);
	}
	nrotValue = rimSpeed / (std::numbers::pi * wheelDiameter);
}

// *************************************************************************************************
// Q: 20160713
// Oblicza przyczepność
// *************************************************************************************************
double physics::Vehicle::Adhesive(double staticfriction) const
{
	double adhesion = 0.0;
	const double adh_factor = 0.25; // współczynnik określający, jak bardzo spada tarcie przy poślizgu
	const double slipfactor = 0.33; // współczynnik określający, jak szybko spada tarcie przy poślizgu
	const double sandfactor = 1.25; // współczynnik określający, jak mocno pomaga piasek
	/*
	    // ABu: male przerobki, tylko czy to da jakikolwiek skutek w FPS?
	    //     w kazdym razie zaciemni kod na pewno :)
	    if (slippingWheels == false)
	    {
	        if (sandDose)
	            adhesion = (std::max(staticfriction * (100.0 + Vel) / ((50.0 + Vel) * 11.0), 0.048)) *
	                       (11.0 - 2.0 * Random(0.0, 1.0));
	        else
	            adhesion = (staticfriction * (100.0 + Vel) / ((50.0 + Vel) * 10.0)) *
	                       (11.0 - 2.0 * Random(0.0, 1.0));
	    }
	    else
	    {
	        if (sandDose)
	            adhesion = (0.048) * (11.0 - 2.0 * Random(0.0, 1.0));
	        else
	            adhesion = (staticfriction * 0.02) * (11.0 - 2.0 * Random(0.0, 1.0));
	    }
	    //  WriteLog(FloatToStr(adhesive));      // tutaj jest na poziomie 0.2 - 0.3
	    return adhesion;

	    //wersja druga
	    if( true == slippingWheels ) {

	        if( true == sandDose ) { adhesion = 0.48; }
	        else                   { adhesion = staticfriction * 0.2; }
	    }
	    else {

	        if( true == sandDose ) { adhesion = std::max( staticfriction * ( 100.0 + Vel ) / ( 50.0 + Vel ) * 1.1, 0.48 ); }
	        else                   { adhesion = staticfriction * ( 100.0 + Vel ) / ( 50.0 + Vel ); }
	    }
	//    adhesion *= ( 0.9 + 0.2 * Random() );
	*/
	// wersja3 by youBy - uwzględnia naturalne mikropoślizgi i wpływ piasecznicy, usuwa losowość z pojazdu
	double Vwheels = nrotValue * std::numbers::pi * wheelDiameter; // predkosc liniowa koła wynikająca z obrotowej
	double deltaV = travelSpeed - Vwheels; // poślizg - różnica prędkości w punkcie styku koła i szyny
	deltaV = std::max(0.0, std::abs(deltaV) - 0.25); // mikropoślizgi do ok. 0,25 m/s nie zrywają przyczepności
	Vwheels = std::abs(Vwheels);
	// the sand gives a share more on a dry rail, and on a slippery one at least a share of the dry one (physics.weather.sand)
	auto sanding{sandfactor};
	if (sandDose && Global.physics_weather.enabled && Global.physics_weather.adhesion && RunningTrack.friction_dry > 0.0)
		sanding = weather_physics::sanded(Global.physics_weather, staticfriction, RunningTrack.friction_dry, sandfactor);
	adhesion = staticfriction * (28 + Vwheels) / (14 + Vwheels) * ((sandDose ? sanding : 1) - (1 - adh_factor) * (deltaV / (deltaV + slipfactor)));

	return adhesion;
}

// *************************************************************************************************
// Q: 20160713
// Obliczenie predkości obrotowej kół???
// *************************************************************************************************
double physics::Vehicle::ComputeRotatingWheel(double WForce, double dt, double n) const
{
	double newn = 0;
	double eps = 0;
	if (n == 0 && WForce * Sign(travelSpeed) < 0)
		newn = 0;
	else
	{
		eps = WForce * wheelDiameter / (2.0 * AxleInertialMoment);
		newn = n + eps * dt;
		if (newn * n <= 0 && eps * n < 0)
			newn = 0;
	}
	return newn;
}

// *************************************************************************************************
// Q: 20160713
// Przesuwa pojazd o podaną wartość w bok względem toru (dla samochodów)
// *************************************************************************************************
bool physics::Vehicle::ChangeOffsetH(double DeltaOffset)
{
	bool COH = false;
	if (TestFlag(CategoryFlag, 2) && TestFlag(RunningTrack.CategoryFlag, 2))
	{
		offsetTrackH = offsetTrackH + DeltaOffset;
		//     if (abs(OffsetTrackH) > (RunningTrack.Width / 1.95 - TrackW / 2.0))
		if (abs(offsetTrackH) > 0.5 * (RunningTrack.Width - Dim.W) - 0.05) // Ra: może pół pojazdu od brzegu?
			COH = false; // kola na granicy drogi
		else
			COH = true;
	}
	else
		COH = false;

	return COH;
}

// *************************************************************************************************
// Q: 20160713
// Testuje zmienną (narazie tylko 0) i na podstawie uszkodzenia zwraca informację tekstową
// *************************************************************************************************
std::string physics::Vehicle::EngineDescription(int what) const
{
	std::string outstr{"OK"};
	if (what == 0)
	{
		if (DamageFlag == DamageSet::FromBits(255)) // every damage but the pantograph
		{
			outstr = "WRECKED";
		}
		else
		{
			if (DamageFlag.HasAll(VehicleDamage::thinWheel))
			{
				if (Power > 0.1)
					outstr = "Thin wheel";
				else
					outstr = "Load shifted";
			}
			if (wheelFlat > 5.0 || DamageFlag.HasAll(VehicleDamage::wheelWear))
			{
				outstr = "Wheel wear";
			}
			if (DamageFlag.HasAll(VehicleDamage::bearing))
			{
				outstr = "Bearing damaged";
			}
			if (DamageFlag.HasAll(VehicleDamage::coupling))
			{
				outstr = "Coupler broken";
			}
			if (DamageFlag.HasAll(VehicleDamage::loadDamage))
			{
				if (Power > 0.1)
					outstr = "Ventilator damaged";
				else
					outstr = "Load damaged";
			}
			if (DamageFlag.HasAll(VehicleDamage::loadDestroyed))
			{
				if (Power > 0.1)
					outstr = "Engine damaged";
				else
					outstr = "LOAD DESTROYED";
			}
			if (DamageFlag.HasAll(VehicleDamage::axle))
			{
				outstr = "Axle broken";
			}
			if (DamageFlag.HasAll(VehicleDamage::derailed))
			{
				outstr = "DERAILED";
			}
		}
	}
	else
	{
		outstr = "Invalid qualifier";
	}
	return outstr;
}

// *************************************************************************************************
// whether the vehicle accelerates, for the test which turns the physics off in vehicles standing still
// *************************************************************************************************
bool physics::Vehicle::accelerating() const
{
	if (std::abs(accS) <= 0.0001)
		return false;
	// standing still and held by the brakes and the resistance, against the slope and the couplers: the test ComputeMovement()
	// sets the speed to zero by. the forces are of the last ComputeTotalForce(), the ones the movement went by. a vehicle whose
	// brake cylinders still fill or release isn't held yet: asleep, it would keep the brake force (and the pressure the AI waits on
	// to set off) it had when it fell asleep. 0.05 bar/s is less than a distributor moves the cylinder when it applies or releases, and
	// more than the leaks take
	auto const held{Global.physics_sleepheld && Vel <= 0.0001 && std::abs(FStand) > std::abs(FTrain) && brakes.cylinderPressureRate <= 0.05};
	return false == held;
}

void physics::Vehicle::wake_for_brake()
{
	if (Global.physics_sleepheld)
	{
		switch_physics(true, wake_cause::command);
	}
}

// *************************************************************************************************
// whether the brakes of a vehicle whose physics sleeps have changed since it fell asleep: the pressure in the brake cylinders
// or in the one of the spring brake by more than 0.05 bar, the hand brake by a notch, or the local brake by 1 percent. the brake system
// itself steps on while asleep in the vehicle the user is in (TDynamicObject::Update(), MechInside); the settings change by
// hand or by a command in any vehicle. 0.05 bar is less than what a distributor applying or releasing moves the cylinder by in
// a second, and much less than the pressure the cylinder's return spring takes (BrakeCylSpring, some tenths of a bar), below
// which the cylinder gives no force: a release ends with the vehicle asleep and no force left. a cylinder holding its
// pressure, or settling within that, leaves the vehicle asleep
// *************************************************************************************************
bool physics::Vehicle::brakes_changed_asleep() const
{
	if (physicActivation)
		return false;
	constexpr double pressure_change{0.05}; // [bar]
	return std::abs(brakes.cylinderPressure - sleep_brakes.cylinder) > pressure_change || std::abs(brakes.spring.pressure - sleep_brakes.spring) > pressure_change ||
	       brakes.HandBrakePosition() != sleep_brakes.manual || std::abs(brakes.IndependentPosition() - sleep_brakes.local) > 0.01;
}

// *************************************************************************************************
// Kasowanie zmiennych pracy fizyki
// *************************************************************************************************
bool physics::Vehicle::switch_physics(bool const State, wake_cause const Cause) // DO PRZETLUMACZENIA NA KONCU
{
	if (physicActivation == State)
	{
		return false;
	}

	physicActivation = State;
	if (true == State)
	{
		LastSwitchingTime = 0;
		Timer::subsystem.switching.note(static_cast<Timer::switching_counter::source>(Timer::switching_counter::wake + static_cast<std::size_t>(Cause)), this, &TypeName, &Name);
	}
	else
	{
		// what the brake force of the last step came from, which it keeps while asleep (brakes_changed_asleep())
		sleep_brakes = {brakes.cylinderPressure, brakes.spring.pressure, brakes.HandBrakePosition(), brakes.IndependentPosition()};
	}

	return true;
}

namespace simulation
{

weights_table Weights;

} // namespace simulation

void physics::Vehicle::SetEquipmentFaults(EquipmentFaultSet const Faults)
{
	if (Faults.HasAll(EquipmentFault::differentialRelay)) // różnicówka nie robi nic
	{
		MainSwitch(false);
		FuseOff();
	}
	// the faults of the control and of the camshaft hold the start, or the steps of the controller, by delays that never
	// pass: the delays of the definition moved out of reach, and back when the fault clears
	constexpr double faultoffset{100000001};
	constexpr double faultthreshold{100000000};
	if (Faults.HasAll(EquipmentFault::control)) // usterka sterowania
	{
		lineContactors.Open();
		if (initialCtrlDelay < faultthreshold)
			initialCtrlDelay += faultoffset;
	}
	else if (initialCtrlDelay > faultthreshold)
	{
		initialCtrlDelay -= faultoffset;
	}
	if (Faults.HasAll(EquipmentFault::converter) && converter.config.start != start_t::disabled) // blokada przetwornicy
	{
		converter.Overload();
	}
	air.compressor.SetFault(Faults.HasAll(EquipmentFault::compressor)); // blokada sprezarki
	if (Faults.HasAll(EquipmentFault::camshaft)) // blokada wału
	{
		if (CtrlDelay < faultthreshold)
			CtrlDelay += faultoffset;
		if (CtrlDownDelay < faultthreshold)
			CtrlDownDelay += faultoffset;
	}
	else
	{
		if (CtrlDelay > faultthreshold)
			CtrlDelay -= faultoffset;
		if (CtrlDownDelay > faultthreshold)
			CtrlDownDelay -= faultoffset;
	}
	// hamowanie nagłe (emergencyBrake): nothing yet
	equipmentFaults = Faults;
}

void physics::Vehicle::ClearAIFlag(int const Flag)
{
	ClearFlag(aiFlag, Flag);
}
