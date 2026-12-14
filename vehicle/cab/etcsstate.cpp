/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the state of the ETCS on board for the screens of the cab, which draw its DMI. the keys are read by the scripts of the screens,
// so they stay as they are named here

#include "stdafx.h"
#include "vehicle/cab/internal.h"

#include "utilities/dictionary.h"

#include <algorithm>
#include <format>
#include <string>

namespace
{

std::string levelText(physics::EtcsLevel const Level)
{
	return std::string{physics::EtcsLevelName(Level)};
}

// the speeds of the planning: "<m from the head>:<km/h>;..."
std::string speedsText(std::vector<physics::EtcsSpeedStep> const &Steps)
{
	std::string text;
	for (auto const &step : Steps)
		text += std::format("{:.0f}:{:.0f};", step.start, step.speed);
	return text;
}

std::string gradientsText(std::vector<physics::EtcsGradientStep> const &Steps)
{
	std::string text;
	for (auto const &step : Steps)
		text += std::format("{:.0f}:{:.1f};", step.start, step.gradient);
	return text;
}

// "<id>:<code>:<class>;...", the class 0 auxiliary, 1 important, 2 to be acknowledged: a text message of the track is the code
// "text:<its text>", without semicolons
std::string messagesText(std::vector<physics::EtcsTextMessage> const &Messages)
{
	std::string text;
	for (auto const &message : Messages)
	{
		auto code{message.code};
		std::ranges::replace(code, ';', ',');
		auto kind{message.important ? 1 : 0};
		if (message.acknowledge)
			kind = 2;
		text += std::format("{}:{}:{};", message.id, code, kind);
	}
	return text;
}

// the track conditions, "<kind>:<m from the head>:<length m>:<value>:<phase>;...", the kind and the phase as the numbers of
// physics::EtcsTrackConditionKind and physics::EtcsConditionPhase
std::string conditionsText(std::vector<physics::EtcsConditionState> const &States)
{
	std::string text;
	for (auto const &state : States)
	{
		auto const &condition{state.condition};
		text += std::format("{}:{:.0f}:{:.0f}:{}:{};", static_cast<int>(condition.kind), condition.start, condition.length, condition.value, static_cast<int>(state.phase));
	}
	return text;
}

std::string levelsText(physics::EtcsOnboard::Config const &Config)
{
	std::string text{"0"};
	if (Config.level1)
		text += ",1";
	if (Config.level2)
		text += ",2";
	if (Config.nationalSystem)
		text += ",ntc";
	return text;
}

} // namespace

namespace vehicle_cab
{

void InsertEtcsState(dictionary_source &Dict, physics::Atp const &Atp)
{
	Dict.insert("etcs", Atp.EtcsEquipped());
	if (false == Atp.EtcsEquipped())
		return;
	auto const &etcs{Atp.Etcs()};
	auto const display{etcs.Display()};
	auto const &supervision{display.supervision};
	Dict.insert("etcs_powered", display.powered);
	Dict.insert("etcs_levels", levelsText(etcs.config));
	Dict.insert("etcs_mode", std::string{physics::EtcsModeName(display.mode)});
	Dict.insert("etcs_level", levelText(display.level));
	Dict.insert("etcs_level_stored", levelText(display.storedLevel));
	Dict.insert("etcs_start", static_cast<int>(display.start));
	Dict.insert("etcs_ack", static_cast<int>(display.acknowledgement));
	Dict.insert("etcs_ack_level", levelText(display.acknowledgedLevel));
	Dict.insert("etcs_status", static_cast<int>(supervision.status));
	Dict.insert("etcs_target_monitoring", supervision.targetMonitoring);
	Dict.insert("etcs_monitoring", static_cast<int>(supervision.monitoring)); // 0 CSM, 1 TSM, 2 RSM
	Dict.insert("etcs_v_permitted", supervision.permitted);
	Dict.insert("etcs_v_warning", supervision.warningSpeed);
	Dict.insert("etcs_v_sbi", supervision.sbi);
	Dict.insert("etcs_v_ebi", supervision.ebi);
	Dict.insert("etcs_v_target", supervision.targetSpeed);
	Dict.insert("etcs_d_target", supervision.targetDistance);
	Dict.insert("etcs_v_release", supervision.releaseSpeed);
	Dict.insert("etcs_d_indication", supervision.indicationDistance);
	Dict.insert("etcs_tti", supervision.timeToIndication); // [s], below 0 not shown
	Dict.insert("etcs_planning", display.planning);
	Dict.insert("etcs_brake", display.brake);
	Dict.insert("etcs_override", display.overrideActive);
	Dict.insert("etcs_radio", static_cast<int>(display.radio));
	Dict.insert("etcs_rbc", display.radioBlockCentre);
	Dict.insert("etcs_driver_id", display.driverId);
	Dict.insert("etcs_trn", display.trainRunningNumber);
	Dict.insert("etcs_td_brake_percentage", display.trainData.brakePercentage);
	Dict.insert("etcs_td_length", display.trainData.length);
	Dict.insert("etcs_td_max_speed", display.trainData.maxSpeed);
	Dict.insert("etcs_td_regime", display.brakeRegime);
	Dict.insert("etcs_td_category", static_cast<int>(display.trainData.category));
	Dict.insert("etcs_td_valid", display.trainDataValid);
	Dict.insert("etcs_brake_test", static_cast<int>(display.brakeTest));
	Dict.insert("etcs_announced_level", levelText(display.announcedLevel));
	Dict.insert("etcs_announced_distance", display.announcedDistance);
	Dict.insert("etcs_info_sound", display.informationSound);
	Dict.insert("etcs_speeds", speedsText(display.speeds));
	Dict.insert("etcs_gradients", gradientsText(display.gradients));
	Dict.insert("etcs_messages", messagesText(display.messages));
	Dict.insert("etcs_conditions", conditionsText(display.conditions));
	Dict.insert("etcs_conditions_auto", display.conditionsAutomatic);
	Dict.insert("etcs_shp_active", Atp.ShpActive());
	Dict.insert("etcs_sr_speed", display.staffResponsibleSpeed);
	Dict.insert("etcs_sr_distance", display.staffResponsibleDistance);
	Dict.insert("etcs_lx", display.levelCrossingNotProtected);
}

} // namespace vehicle_cab
