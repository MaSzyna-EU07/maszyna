/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/brakesetting.h"

#include "physics/vehicle.h"
#include "physics/brakes.h"
#include "vehicle/Driver.h"

#include <algorithm>
#include <cmath>

namespace brake_setting {

namespace {

// the limits of Cw-1 §19.2 and §19.3 for the length and mass of a freight train (the "skład pociągu"): its
// wagons and the locomotives hauled dead, without the working ones (Cw-1 §6 counts the mass of the train
// "zwykle bez uwzględnienia czynnego pojazdu z napędem")
constexpr double freight_p_max_length{500.0}; // [m]
constexpr double freight_p_max_mass{1300000.0}; // [kg]
constexpr double freight_p_all_max_length{300.0}; // [m]
constexpr double freight_p_all_max_mass{600000.0}; // [kg]

// the most P-braked vehicles a passenger train on R may carry (Cw-1 §18.3, §18.4)
constexpr int passenger_r_max_p_wagons{3};

bool has(int const Delays, int const Setting) {
	return (Delays & Setting) == Setting;
}

// Wanted when the vehicle has it, else Fallback when it has that, else 0
int pick(int const Delays, int const Wanted, int const Fallback) {
	if (has(Delays, Wanted)) {
		return Wanted;
	}
	if (has(Delays, Fallback)) {
		return Fallback;
	}
	return 0;
}

// the wagons of the train by the fastest setting they have, and the length and mass of the train for Cw-1 §19.2
// and §19.3: the wagons and the locomotives hauled dead. a dead locomotive isn't a wagon though: it doesn't make
// the train a freight or a passenger one (Cw-1 §18.3), nor is it one of the five wagons kept on G (Cw-1 §19.3b)
struct wagon_counts {
	int r{0}; // with R: passenger cars of fast trains
	int goods{0}; // with G but no R: freight wagons
	int p{0}; // the rest: passenger cars with P only
	int r_cut_out{0}; // of those with R, the ones with their brake cut out
	double length{0.0}; // of the wagons and the dead locomotives [m]
	double mass{0.0}; // of the wagons and the dead locomotives [kg]

	explicit wagon_counts(std::vector<vehicle> const &Consist) {
		for (auto const &item : Consist) {
			if (item.powered) {
				if (item.hauled) {
					length += item.length;
					mass += item.mass;
				}
				continue;
			}
			length += item.length;
			mass += item.mass;
			if (has(item.delays, bdelay_R)) {
				++r;
				if (item.cut_out) {
					++r_cut_out;
				}
			}
			else if (has(item.delays, bdelay_G)) {
				++goods;
			}
			else {
				++p;
			}
		}
	}

	int wagons() const {
		return r + goods + p;
	}
	// a train is a passenger one unless it has at least as many freight wagons as there are others,
	// or four of them (the inspector's rule of the earlier releases, Cw-1 doesn't tell)
	bool passenger() const {
		return goods < std::min(4, r + p);
	}
};

int passenger_r_setting(vehicle const &Item) {
	if (false == Item.powered && has(Item.delays, bdelay_R | bdelay_M)) {
		return bdelay_R | bdelay_M;
	}
	return pick(Item.delays, bdelay_R, bdelay_P);
}

} // namespace

train_setting choose_train_setting(std::vector<vehicle> const &Consist) {
	using enum train_setting;
	wagon_counts const counts{Consist};
	if (counts.wagons() == 0) {
		return light_engine;
	}
	if (counts.passenger()) {
		// wagons without R run on P, and a wagon with its brake cut out counts as one on P (Cw-1 §18.3). there may
		// be no more than three of them, fewer than those on R
		auto const pwagons{counts.goods + counts.p + counts.r_cut_out};
		auto const rwagons{counts.r - counts.r_cut_out};
		return pwagons <= passenger_r_max_p_wagons && rwagons > pwagons ? passenger_r : passenger_p;
	}
	if (counts.length > freight_p_max_length || counts.mass > freight_p_max_mass) {
		return freight_g;
	}
	if (counts.length > freight_p_all_max_length || counts.mass > freight_p_all_max_mass) {
		return freight_gp;
	}
	return freight_p;
}

namespace {

// the setting of a freight vehicle in a train on G: G where it has it, else P for a vehicle the train needs a brake of, else
// the brake cut out
int freight_g_setting(vehicle const &Item, bool const Train) {
	if (has(Item.delays, bdelay_G)) {
		return bdelay_G;
	}
	if (Item.powered || Item.driven || Item.delays == 0 || false == Train) {
		// a locomotive, or the vehicle the train is driven from, keeps a working brake: on P. a vehicle
		// which tells no settings at all is left alone. a consist being shunted isn't a train (a bank
		// engine's run is) and §19.9 doesn't apply to it: its wagons keep their brakes, on P
		return pick(Item.delays, bdelay_P, bdelay_P);
	}
	// a wagon without G (a passenger car with P and R) has its brake cut out (Cw-1 §19.9)
	return cut_out;
}

// the setting of a single vehicle; Wagonsfromhead is the count of the wagons since the head of the train, this one included
int vehicle_setting(train_setting const Setting, vehicle const &Item, int const Wagonsfromhead, bool const Train) {
	switch (Setting) {
		case train_setting::light_engine: {
			return pick(Item.delays, bdelay_R, bdelay_P);
		}
		case train_setting::passenger_r: {
			return passenger_r_setting(Item);
		}
		case train_setting::passenger_p: {
			return pick(Item.delays, bdelay_P, bdelay_P);
		}
		case train_setting::freight_p: {
			return Item.powered ? pick(Item.delays, bdelay_G, bdelay_P) : pick(Item.delays, bdelay_P, bdelay_G);
		}
		case train_setting::freight_gp: {
			// the wagons are counted from the head of the train, past any locomotive in the middle of it.
			// the train runs on P (Cw-1 §19.3b), so §19.9 doesn't apply: a vehicle without G among the ones
			// kept on G brakes on P like the rest of the train, rather than being cut out
			auto const ong{Item.powered || Wagonsfromhead <= freight_gp_wagons_on_g};
			return ong ? pick(Item.delays, bdelay_G, bdelay_P) : pick(Item.delays, bdelay_P, bdelay_G);
		}
		case train_setting::freight_g:
		default: {
			return freight_g_setting(Item, Train);
		}
	}
}

} // namespace

std::vector<int> choose(std::vector<vehicle> const &Consist, bool const Train) {
	auto const setting{choose_train_setting(Consist)};
	std::vector<int> settings;
	settings.reserve(Consist.size());
	auto wagonsfromhead{0};
	for (auto const &item : Consist) {
		if (false == item.powered) {
			++wagonsfromhead;
		}
		settings.emplace_back(vehicle_setting(setting, item, wagonsfromhead, Train));
	}
	return settings;
}

bool runs_as_train(DriverOrders const Orders) {
	return Orders.HasAny(DriverOrder::obeyTrain | DriverOrder::bank);
}

bool inspects_train(DriverOrders const Orders, bool const Coupled) {
	using enum DriverOrder;
	return Orders.HasAny(shunt | looseShunt | obeyTrain | bank) || (Orders.HasAny(connect) && false == Coupled);
}

bool at_standstill(double const Velocity) {
	return std::abs(Velocity) < EU07_AI_MOVEMENT;
}

namespace {

train_setting choose_legacy_setting(wagon_counts const &Counts, double const Length, double const Mass) {
	if (Counts.wagons() <= 0) {
		return train_setting::light_engine;
	}
	if (Counts.passenger()) {
		return Counts.goods && Counts.r < Counts.goods + Counts.p ? train_setting::passenger_p : train_setting::passenger_r;
	}
	if (Length < 300.0 && Mass < 600000.0) {
		return train_setting::freight_p;
	}
	if (Length < 500.0 && Mass < 1300000.0) {
		return train_setting::freight_gp;
	}
	return train_setting::freight_g;
}

// the setting of a single vehicle; Wagonsfromloco is the count of the wagons since the last locomotive, kept by the caller
int legacy_vehicle_setting(train_setting const Setting, vehicle const &Item, int &Wagonsfromloco) {
	switch (Setting) {
		case train_setting::light_engine:
		case train_setting::passenger_r: {
			return has(Item.delays, bdelay_R) ? bdelay_R : bdelay_P;
		}
		case train_setting::passenger_p: {
			return bdelay_P;
		}
		case train_setting::freight_p: {
			return Item.powered ? bdelay_G : bdelay_P;
		}
		case train_setting::freight_gp: {
			// the count started anew at every locomotive
			if (Item.powered) {
				Wagonsfromloco = 0;
				return bdelay_G;
			}
			++Wagonsfromloco;
			return Wagonsfromloco <= freight_gp_wagons_on_g ? bdelay_G : bdelay_P;
		}
		case train_setting::freight_g:
		default: {
			return has(Item.delays, bdelay_G) ? bdelay_G : bdelay_P;
		}
	}
}

} // namespace

std::vector<int> choose_legacy(std::vector<vehicle> const &Consist) {
	wagon_counts const counts{Consist};
	auto length{0.0};
	auto mass{0.0};
	for (auto const &item : Consist) {
		length += item.length;
		mass += item.mass;
	}
	auto const setting{choose_legacy_setting(counts, length, mass)};
	std::vector<int> settings;
	settings.reserve(Consist.size());
	auto wagonsfromloco{0};
	for (auto const &item : Consist) {
		settings.emplace_back(legacy_vehicle_setting(setting, item, wagonsfromloco));
	}
	return settings;
}

bool is_cut_out(physics::Vehicle const &Vehicle) {
	return (Vehicle.brakes.distributor->GetBrakeStatus() & b_dmg) == b_dmg;
}

vehicle describe(physics::Vehicle const &Vehicle, bool const Driven, bool const Working) {
	vehicle described;
	described.delays = Vehicle.brakes.config.availableDelays;
	// a locomotive has Power > 1, a working one or one hauled dead: the dead one counts into the length and mass
	// of the train, but it's no wagon still
	described.powered = Vehicle.Power >= 1.0;
	described.hauled = described.powered && false == Working;
	described.length = Vehicle.Dim.L;
	described.mass = Vehicle.TotalMass();
	described.cut_out = is_cut_out(Vehicle) && false == Vehicle.brakes.cutOutByInspector;
	described.driven = Driven;
	return described;
}

bool works(bool const Driven, bool const CrewDrives, bool const MultipleControl) {
	return Driven || CrewDrives || MultipleControl;
}

bool apply(physics::Vehicle &Vehicle, int const Setting, bool const Standstill) {
	auto &brake{*Vehicle.brakes.distributor};
	if (Vehicle.brakes.cutOutByInspector && false == is_cut_out(Vehicle)) {
		// someone put the brake back in the meantime, it's theirs now
		Vehicle.brakes.cutOutByInspector = false;
	}
	if (Setting == cut_out) {
		if (is_cut_out(Vehicle)) {
			// a brake cut out already, by the inspector or for a reason of its own, stays as it is
			return false;
		}
		if (false == Standstill) {
			// on the run the vehicle is left alone, brake and setting, until the inspector looks at the train
			// standing: the caller is told to come back
			return true;
		}
		// close the cut-out cock and empty the brake with the releaser, as the scenery's '0' does: the
		// distributor, cut off the brake pipe, has no air left to brake with and lets the cylinders go
		brake.ForceEmptiness();
		brake.SetBrakeStatus(brake.GetBrakeStatus() | b_dmg);
		Vehicle.brakes.cutOutByInspector = true;
		return false;
	}
	if (Vehicle.brakes.cutOutByInspector) {
		// open the cut-out cock: the distributor charges from the brake pipe again
		brake.SetBrakeStatus(brake.GetBrakeStatus() & ~b_dmg);
		Vehicle.brakes.cutOutByInspector = false;
	}
	if (Setting != 0) {
		Vehicle.BrakeDelaySwitch(Setting);
	}
	return false;
}

} // namespace brake_setting
