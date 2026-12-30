/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the sounds of the cab

#include "stdafx.h"
#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/mainctrlact.h"
#include "utilities/Globals.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "world/Track.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "Console/Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <format>
#include "vehicle/cab/internal.h"


namespace
{

constexpr int continuous{sound_flags::exclusive | sound_flags::looping};

void playOnce(std::optional<sound_source> &Sound, int const Flags)
{
	if (false == Sound.has_value())
		return;
	Sound->pitch(Sound->m_frequencyoffset + Sound->m_frequencyfactor);
	Sound->gain(Sound->m_amplitudeoffset + Sound->m_amplitudefactor);
	Sound->play(Flags);
}

// plays the sound at the volume. when that's not above the threshold it fades out, unless it has a sound of its own for the end
void playAbove(sound_source &Sound, double const Volume, double const Threshold, double const Deltatime)
{
	if (Volume > Threshold)
	{
		Sound.gain(static_cast<float>(Volume));
		Sound.play(continuous);
		return;
	}
	constexpr double fadingTime{0.1}; // s, to a third or so of the volume
	constexpr double silence{0.01};
	auto const volume{Sound.is_playing() && false == Sound.has_end() ? Sound.gain() * std::exp(-Deltatime / fadingTime) : 0.0};
	if (volume > silence)
	{
		Sound.gain(static_cast<float>(volume));
	}
	else
	{
		Sound.stop();
	}
}

// the hiss of the independent brake while its pressure changes at the rate
void playPressureChange(std::optional<sound_source> &Sound, float const Rate, bool const Audible, double const Deltatime)
{
	if (false == Sound.has_value())
		return;
	if (Audible)
	{
		Sound->gain(static_cast<float>(std::clamp(Sound->m_amplitudeoffset + Sound->m_amplitudefactor * Rate * 0.05, 0.0, 1.5)));
		Sound->play(continuous);
		return;
	}
	// don't stop the sound too abruptly
	auto const volume{std::max(0.0, Sound->gain() - 0.1 * Deltatime)};
	Sound->gain(static_cast<float>(volume));
	if (volume < 0.05)
	{
		Sound->stop();
	}
}

// of the driver's brake valves of the FV4a kind
constexpr double valveVolumeScale{0.5};

// the hiss of one of the outlets of such a valve
void playOutlet(std::optional<sound_source> &Sound, TDriverHandle &Valve, int const Outlet, double const Deltatime)
{
	if (false == Sound.has_value())
		return;
	auto const volume{Valve.GetSound(Outlet) * Sound->m_amplitudefactor + Sound->m_amplitudeoffset};
	playAbove(*Sound, volume * valveVolumeScale, 0.05, Deltatime);
}

// starts or stops the buzzer. returns: true if it wasn't in that state already
bool switchBuzzer(std::optional<sound_source> &Sound, bool const State)
{
	if (false == Sound.has_value() || Sound->is_playing() == State)
		return false;
	if (State)
		playOnce(Sound, sound_flags::looping);
	else
		Sound->stop();
	return true;
}

} // namespace

void TTrain::update_sounds(double const Deltatime)
{
	updateIndependentBrakeSounds(Deltatime);
	// McZapkie-280302 - syczenie
	if (occupied->brakes.config.driverValveType == TBrakeHandle::FV4a || occupied->brakes.config.driverValveType == TBrakeHandle::FVel6)
	{
		updateFv4aSounds(Deltatime);
	}
	else
	{
		updateDriverValveSounds(Deltatime);
	}
	updateBlocksSound();

	// ambient sound
	// since it's typically ticking of the clock we can center it on tachometer or on middle of compartment bounding area
	if (rsFadeSound)
	{
		rsFadeSound->play(continuous);
	}

	if (dsbSlipAlarm)
	{
		// alarm przy poslizgu dla 181/182 - BOMBARDIER
		if (controlled->SlippingWheels() && DynamicObject->GetVelocity() > 1.0)
		{
			dsbSlipAlarm->play(continuous);
		}
		else
		{
			dsbSlipAlarm->stop();
		}
	}

	updateSpeedSounds();
	updateRainSound();
	updateHaslerSound();

	if (occupied->lowVoltage.Is24vAvailable() || occupied->lowVoltage.Is110vAvailable())
	{
		updatePoweredSounds();
	}
	else
	{
		stopPoweredSounds();
	}

	update_sounds_radio();
	update_sounds_fmradio(Deltatime);
}

// Winger-160404 - syczenie pomocniczego (luzowanie)
void TTrain::updateIndependentBrakeSounds(double const Deltatime)
{
	if (m_lastlocalbrakepressure != -1.f)
	{
		// calculate rate of pressure drop in local brake cylinder, once it's been initialized
		auto const brakepressuredifference{occupied->brakes.independentCylinderPressure - m_lastlocalbrakepressure};
		m_localbrakepressurechange = static_cast<float>(std::lerp(m_localbrakepressurechange, 10 * (brakepressuredifference / Deltatime), 0.1f));
	}
	m_lastlocalbrakepressure = static_cast<float>(occupied->brakes.independentCylinderPressure);
	// local brake, release
	playPressureChange(rsSBHiss, -m_localbrakepressurechange, m_localbrakepressurechange < -0.05f && occupied->brakes.independentCylinderPressure > occupied->brakes.cylinderPressure - 0.05, Deltatime);
	// local brake, engage
	playPressureChange(rsSBHissU, m_localbrakepressurechange, m_localbrakepressurechange > 0.05f, Deltatime);
}

// the driver's brake valves of the FV4a kind, which tell how loud each of their outlets is
void TTrain::updateFv4aSounds(double const Deltatime)
{
	auto &valve{*occupied->brakes.driverValve};
	// upuszczanie z PG
	if (rsHiss)
	{
		fPPress = std::lerp(fPPress, static_cast<float>(valve.GetSound(s_fv4a_b)), 0.05f);
		auto const volume{fPPress > 0 ? rsHiss->m_amplitudefactor * fPPress * 0.25 + rsHiss->m_amplitudeoffset : 0.0};
		playAbove(*rsHiss, volume * valveVolumeScale, 0.05, Deltatime);
	}
	// napelnianie PG
	if (rsHissU)
	{
		fNPress = std::lerp(fNPress, static_cast<float>(valve.GetSound(s_fv4a_u)), 0.25f);
		auto const volume{fNPress > 0 ? rsHissU->m_amplitudefactor * fNPress + rsHissU->m_amplitudeoffset : 0.f};
		playAbove(*rsHissU, volume * valveVolumeScale, 0.05, Deltatime);
	}
	// upuszczanie przy naglym
	playOutlet(rsHissE, valve, s_fv4a_e, Deltatime);
	// upuszczanie sterujacego fala
	playOutlet(rsHissX, valve, s_fv4a_x, Deltatime);
	// upuszczanie z czasowego
	playOutlet(rsHissT, valve, s_fv4a_t, Deltatime);
}

// the other driver's brake valves, by the air through them
void TTrain::updateDriverValveSounds(double const Deltatime)
{
	// upuszczanie z PG
	if (rsHiss)
	{
		fPPress = static_cast<float>((4.0f * fPPress + std::max(0.0, occupied->brakes.driverValveFlow)) / (4.0f + 1.0f));
		playAbove(*rsHiss, fPPress > 0.0f ? 2.0 * rsHiss->m_amplitudefactor * fPPress + rsHiss->m_amplitudeoffset : 0.0, 0.05, Deltatime);
	}
	// napelnianie PG
	if (rsHissU)
	{
		fNPress = static_cast<float>((4.0f * fNPress + std::min(0.0, occupied->brakes.driverValveFlow)) / (4.0f + 1.0f));
		playAbove(*rsHissU, fNPress < 0.0f ? -1.0 * rsHissU->m_amplitudefactor * fNPress + rsHissU->m_amplitudeoffset : 0.0, 0.01, Deltatime);
	}
}

// the brake blocks on the wheels
void TTrain::updateBlocksSound()
{
	if (false == rsBrake.has_value())
		return;
	if (occupied->brakes.unitForce > 10.0 && occupied->Vel > 0.05)
	{
		auto const brakeforceratio{
		    std::clamp(occupied->brakes.unitForce / std::max(1.0, occupied->BrakeForceR(1.0, occupied->Vel) / (occupied->NAxles() * std::max(1, occupied->brakes.config.blocksPerAxle))), 0.0, 1.0)};
		// HACK: in external view mute the sound rather than stop it, in case there's an opening bookend it'd (re)play on sound restart after returning inside
		auto const volume{FreeFlyModeFlag ? 0.0 : rsBrake->m_amplitudeoffset + std::sqrt(brakeforceratio * std::lerp(0.4, 1.0, occupied->Vel / (1 + occupied->Vmax()))) * rsBrake->m_amplitudefactor};
		rsBrake->pitch(static_cast<float>(rsBrake->m_frequencyoffset + occupied->Vel * rsBrake->m_frequencyfactor));
		rsBrake->gain(static_cast<float>(volume));
		rsBrake->play(continuous);
	}
	else
	{
		rsBrake->stop();
	}
}

// the noises of the ride, heard in a closed cab. the optional ending sounds aren't played if the listener switches views
void TTrain::updateSpeedSounds()
{
	auto const audible{false == FreeFlyModeFlag && false == Global.CabWindowOpen && DynamicObject->GetVelocity() > 0.5};
	// dzwiek wiatru rozbijajacego sie o szyby w kabinie, dzwiek rezonansu (taki drugi runningnoise w sumie)
	for (auto *sound : {&rsWindSound, &rsResonanceNoise})
	{
		if (false == sound->has_value())
			continue;
		if (audible)
			update_sounds_resonancenoise(**sound);
		else
			(*sound)->stop(FreeFlyModeFlag);
	}
	// szum w czasie jazdy
	if (rsRunningNoise && audible)
	{
		update_sounds_runningnoise(*rsRunningNoise);
	}
	else if (rsRunningNoise)
	{
		rsRunningNoise->stop(FreeFlyModeFlag);
	}
	// hunting oscillation noise
	if (rsHuntingNoise && audible && DynamicObject->IsHunting)
	{
		update_sounds_runningnoise(*rsHuntingNoise);
		// modify calculated sound volume by hunting amount
		auto const huntingamount = std::lerp(
		    0.0, 1.0, std::clamp((occupied->Vel - DynamicObject->HuntingShake.fadein_begin) / (DynamicObject->HuntingShake.fadein_end - DynamicObject->HuntingShake.fadein_begin), 0.0, 1.0));

		rsHuntingNoise->gain(static_cast<float>(rsHuntingNoise->gain() * huntingamount));
	}
	else if (rsHuntingNoise)
	{
		rsHuntingNoise->stop(FreeFlyModeFlag);
	}
}

void TTrain::updateRainSound()
{
	if (false == m_rainsound.has_value())
		return;
	if (FreeFlyModeFlag || Global.CabWindowOpen || Global.Weather != "rain:")
	{
		m_rainsound->stop();
		return;
	}
	if (m_rainsound->is_combined())
	{
		m_rainsound->pitch(static_cast<float>(Global.Overcast - 1.0));
	}
	m_rainsound->gain(m_rainsound->m_amplitudeoffset + m_rainsound->m_amplitudefactor * 1.f);
	m_rainsound->play(continuous);
}

// the ticking of the speedometer
void TTrain::updateHaslerSound()
{
	if (false == dsbHasler.has_value())
		return;
	if (fTachoCount >= 3.f)
	{
		auto const soundfrequency{(true == dsbHasler->is_combined() ? fTachoVelocity * 0.01 : dsbHasler->m_frequencyoffset + dsbHasler->m_frequencyfactor)};
		dsbHasler->pitch(static_cast<float>(soundfrequency));
		dsbHasler->gain(dsbHasler->m_amplitudeoffset + dsbHasler->m_amplitudefactor);
		dsbHasler->play(continuous);
	}
	else if (fTachoCount < 1.f)
	{
		dsbHasler->stop();
	}
}

// power-reliant sounds
void TTrain::updatePoweredSounds()
{
	updateEtcsSounds();

	// buzzer shp
	switchBuzzer(dsbBuzzerShp, occupied->SecuritySystem.is_cabsignal_beeping());
	// McZapkie-141102: SHP i czuwak
	// hunter-091012: rozdzielenie alarmow
	switchAlerterBuzzer(occupied->SecuritySystem.is_beeping());

	// distance meter alert
	if (false == m_distancecounterclear.has_value())
		return;
	auto const *owner{(DynamicObject->ctOwner != nullptr ? DynamicObject->ctOwner : DynamicObject->Mechanik)};
	if (m_distancecounter > owner->ConsistLength())
	{
		// play assigned sound if the train travelled its full length since meter activation
		// TBD: check all combinations of directions and active cab
		m_distancecounter = -1.f; // turn off the meter after its task is done
		playOnce(m_distancecounterclear, sound_flags::exclusive);
	}
}

// stop power-reliant sounds if power is cut
void TTrain::stopPoweredSounds()
{
	switchAlerterBuzzer(false);
	switchBuzzer(dsbBuzzerShp, false);
	switchBuzzer(etcsWarningSound, false);
	if (m_distancecounterclear)
	{
		m_distancecounterclear->stop();
	}
}

void TTrain::switchAlerterBuzzer(bool const State)
{
	if (false == switchBuzzer(dsbBuzzer, State))
		return;
#ifdef _WIN32
	// ustawienie bitu 16 na PoKeys
	if (State)
		Console::BitsSet(1 << 14);
	else
		Console::BitsClear(1 << 14);
#endif
}

void TTrain::updateEtcsSounds()
{
	auto const &atp{occupied->atp};
	if (false == atp.EtcsEquipped())
		return;
	auto const &etcs{atp.Etcs()};
	// S_info once for each new message or refused request
	auto const information{etcs.InformationSound()};
	if (etcsInformation >= 0 && information != etcsInformation)
		playOnce(etcsInfoSound, sound_flags::exclusive);
	etcsInformation = information;
	// S1 once as the speed goes over the permitted one braking to a target, not over the ceiling speed (ERA_ERTMS_015560 14.3.2)
	auto const &supervision{etcs.Supervision()};
	auto const overspeed{supervision.status >= physics::EtcsSupervisionStatus::overspeed && supervision.monitoring == physics::EtcsMonitoring::target};
	if (overspeed && false == etcsOverspeed)
		playOnce(etcsOverspeedSound, sound_flags::exclusive);
	etcsOverspeed = overspeed;
	// S2 as long as the warning status lasts (14.3.3)
	if (false == etcsWarningSound.has_value())
		return;
	auto const warning{supervision.status == physics::EtcsSupervisionStatus::warning};
	if (warning && false == etcsWarningSound->is_playing())
		playOnce(etcsWarningSound, sound_flags::exclusive | sound_flags::looping);
	else if (false == warning && etcsWarningSound->is_playing())
		etcsWarningSound->stop();
}

void TTrain::update_sounds_resonancenoise(sound_source &Sound) const
{
	// frequency calculation
	auto const normalizer{occupied->Vmax() * 0.01f};
	auto const soundfrequency{Sound.m_frequencyoffset + Sound.m_frequencyfactor * occupied->Vel * normalizer};

	// volume calculation
	auto volume = Sound.m_amplitudeoffset + Sound.m_amplitudefactor * std::lerp(occupied->Vel / (1 + occupied->Vmax()), 1.0, 0.5); // scale base volume between 0.5-1.0

	if (volume > 0.05)
	{
		Sound.pitch(static_cast<float>(soundfrequency)).gain(static_cast<float>(volume)).play(sound_flags::exclusive | sound_flags::looping);
	}
	else
	{
		Sound.stop();
	}
}

void TTrain::update_sounds_runningnoise(sound_source &Sound)
{
	// frequency calculation
	auto const normalizer{(true == Sound.is_combined() ? occupied->Vmax() * 0.01f : 1.f)};
	auto const soundfrequency{Sound.m_frequencyoffset + Sound.m_frequencyfactor * occupied->Vel * normalizer};

	// volume calculation
	auto volume = Sound.m_amplitudeoffset + Sound.m_amplitudefactor * std::lerp(occupied->Vel / (1 + occupied->Vmax()), 1.0,
	                                                                              0.5); // scale base volume between 0.5-1.0
	if (std::abs(occupied->nrot()) > 0.01)
	{
		// hamulce wzmagaja halas
		auto const brakeforceratio{(std::clamp(occupied->brakes.unitForce / std::max(1.0, occupied->BrakeForceR(1.0, occupied->Vel) / (occupied->NAxles() * std::max(1, occupied->brakes.config.blocksPerAxle))), 0.0, 1.0))};

		volume *= 1 + 0.125 * brakeforceratio;
	}
	// scale volume by track quality
	// GE#685: track quality and/or environment factors as separate subroutine
	volume *= std::lerp(0.8, 1.2, std::clamp(DynamicObject->MyTrack->iQualityFlag / 20.0, 0.0, 1.0));
	// for single sample sounds muffle the playback at low speeds
	if (false == Sound.is_combined())
	{
		volume *= std::lerp(0.0, 1.0, std::clamp(occupied->Vel / 25.0, 0.0, 1.0));
	}

	if (volume > 0.05)
	{
		Sound.pitch(static_cast<float>(soundfrequency)).gain(static_cast<float>(volume)).play(sound_flags::exclusive | sound_flags::looping);
	}
	else
	{
		Sound.stop();
	}
}

bool TTrain::radioHeard(int const channel) const
{
	return occupied->RadioPowered() && Dynamic()->Mechanik != nullptr && channel == RadioChannel();
}

bool TTrain::radioElsewhere() const
{
	return std::chrono::steady_clock::now() < radioElsewhereUntil;
}

float TTrain::radioVolumeHere(RadioMessage const &message, float const volume) const
{
	return radioHeard(message.channel) && (false == radioElsewhere() || message.sound->PlayedFiles().empty()) ? volume : 0.f;
}

void TTrain::PlayRadioElsewhere()
{
	radioElsewhereUntil = std::chrono::steady_clock::now() + std::chrono::seconds(1);
}

std::vector<TTrain::RadioSound> TTrain::RadioSounds() const
{
	std::vector<RadioSound> sounds;
	auto const add = [&sounds](std::uint64_t const id, sound_source const &sound, bool const loop, double const started, float const volume) {
		if (auto files{sound.PlayedFiles()}; false == files.empty())
			sounds.emplace_back(id, std::move(files), loop, audio::renderer.time() - started, volume);
	};
	for (auto const &message : m_radiomessages)
		if (radioHeard(message.channel) && message.sound->is_playing())
			add(message.id, *message.sound, false, message.started, m_radiovolume);
	if (m_radiostop && radioStopId != 0)
		add(radioStopId, *m_radiostop, true, radioStopStarted, m_radiostop->gain());
	return sounds;
}

void TTrain::update_sounds_radio()
{

	radio_message_played = false;
	// erase completed radio messages from the list
	std::erase_if(m_radiomessages, [](RadioMessage const &message) { return false == message.sound->is_playing(); });
	// adjust audibility of remaining messages based on current radio conditions
	for (auto const &message : m_radiomessages)
	{
		message.sound->gain(radioVolumeHere(message, m_radiovolume));
		radio_message_played |= radioHeard(message.channel);
	}
	// radiostop
	if (m_radiostop)
	{
		if (occupied->RadioPowered() && occupied->RadioStopFlag())
		{
			if (radioStopId == 0)
			{
				radioStopId = ++radioSoundId;
				radioStopStarted = audio::renderer.time();
			}
			if (radioElsewhere() && false == m_radiostop->PlayedFiles().empty())
				m_radiostop->stop(true);
			else
				m_radiostop->play(sound_flags::exclusive | sound_flags::looping);
			radio_message_played |= true;
		}
		else
		{
			radioStopId = 0;
			m_radiostop->stop();
		}
	}
	if (radio_message_played)
	{
		btLampkaRadioMessage.gain(m_radiovolume);
	}
}

// operates the broadcast radio receiver
void TTrain::update_sounds_fmradio(double const Deltatime)
{
	// NOTE: there's a single receiver in the simulation, it plays in the cab occupied by the user
	if (simulation::Train != this || false == m_fmradiopresent || false == Global.fmradio_enabled)
	{
		return;
	}
	auto &fmradio{audio::renderer.fmradio()};
	auto const bandwidth{audio::EU07_FMRADIO_BANDEND - audio::EU07_FMRADIO_BANDSTART};
	if (false == m_fmradiotuned)
	{
		// initially the receiver is tuned to the first station on the list
		m_fmradiodial = 100.f * (fmradio.default_frequency() - audio::EU07_FMRADIO_BANDSTART) / bandwidth;
		m_fmradiotuned = true;
	}
	// knobs
	if (m_fmradiovolumechange != 0)
	{
		m_fmradiovolume = std::clamp(m_fmradiovolume + static_cast<float>(m_fmradiovolumechange) * 0.5f * static_cast<float>(Deltatime), 0.f, 1.f);
		if (false == m_controlmapper.contains("fmradio_sw:"))
		{
			// receivers without dedicated switch are switched with the volume knob
			m_fmradiopower = m_fmradiovolume > 0.f;
		}
	}
	if (m_fmradiotunechange != 0)
	{
		// the knob moves slowly at first to allow fine tuning, then speeds up
		m_fmradiotunetime += static_cast<float>(Deltatime);
		auto const tunerate{std::lerp(0.15f, 2.5f, std::clamp(m_fmradiotunetime * 0.5f, 0.f, 1.f))}; // MHz per second
		m_fmradiodial = std::clamp(m_fmradiodial + 100.f * static_cast<float>(m_fmradiotunechange) * tunerate * static_cast<float>(Deltatime) / bandwidth, 0.f, 100.f);
	}
	else
	{
		m_fmradiotunetime = 0.f;
	}

	fmradio.type(m_fmradiotype);
	fmradio.tune(audio::EU07_FMRADIO_BANDSTART + m_fmradiodial * 0.01f * bandwidth);
	fmradio.volume(m_fmradiovolume);
	fmradio.placement(m_fmradiosound.location(), m_fmradiosound.soundproofing_factor(), m_fmradiosound.range());
	// NOTE: the receiver runs on batteries of its own, so it doesn't care about the state of the vehicle
	fmradio.power(m_fmradiopower);
}
