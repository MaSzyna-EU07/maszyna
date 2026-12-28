/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/fireworks.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <string>
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "utilities/globalgraphics.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/fireworksschedule.h"
#include "world/worldgeometry.h"

namespace
{

// how far from the camera shells are let off, metres
constexpr double Nearest{300.0};
constexpr double Farthest{2200.0};
// the chance of a shell from a new place, and how many go from a place
constexpr double NewSite{0.35};
constexpr double SiteShells0{2.0};
constexpr double SiteShells1{14.0};
// a shell of the least and of the greatest calibre
constexpr double Rise0{1.7};
constexpr double Rise1{3.4};
constexpr double Height0{70.0};
constexpr double Height1{230.0};
constexpr double Radius0{25.0};
constexpr double Radius1{95.0};
// seconds after the burst its last sparks are gone (fireworks.vert)
constexpr float Afterglow{6.0f};
constexpr std::size_t MostInAir{128};

// metres a second
constexpr double SpeedOfSound{335.0};
// the ranges of the sounds, metres; a burst farther than DistantFrom is a distant one
constexpr float BurstRange{4000.0f};
constexpr float LaunchRange{900.0f};
constexpr double DistantFrom{1200.0};
constexpr std::size_t Voices{32};
constexpr int MostRecordings{8};

simulation::ShellKind randomKind()
{
	using enum simulation::ShellKind;
	// the ball of sparks is the commonest
	std::array const kinds{peony, peony, peony, chrysanthemum, chrysanthemum, willow, ring, crackle, crackle, palm};
	return kinds[std::min(static_cast<std::size_t>(LocalRandom(static_cast<double>(kinds.size()))), kinds.size() - 1)];
}

// a place around the camera on the level of the train, or of the camera when it's away from the train
glm::dvec3 randomPlace(glm::dvec3 const &Camera)
{
	auto middle{Camera};
	if (simulation::Train != nullptr)
	{
		if (auto const train{simulation::Train->Dynamic()->GetPosition()}; glm::distance(train, Camera) < Farthest)
		{
			middle = train;
		}
	}
	auto const angle{LocalRandom(0.0, 2.0 * std::numbers::pi)};
	// evenly by the distance, so not most of them far away and small
	auto const distance{LocalRandom(Nearest, Farthest)};
	return middle + world_geometry::from_local(middle, glm::dvec3{std::cos(angle) * distance, 0.0, std::sin(angle) * distance});
}

} // namespace

simulation::FireworksShow &simulation::Fireworks()
{
	static simulation::FireworksShow instance;
	return instance;
}

void simulation::FireworksShow::Update(double const Deltatime)
{
	if ((m_region != simulation::Region) || (false == Global.fireworks))
	{
		// another scenery, or turned off
		m_region = simulation::Region;
		m_shells.clear();
		m_sites.clear();
		m_echoes.clear();
	}
	if (false == Global.fireworks)
	{
		return;
	}
	for (auto &shell : m_shells)
	{
		shell.age += static_cast<float>(Deltatime);
	}
	std::erase_if(m_shells, [](Shell const &Item) { return Item.age > Item.rise + Afterglow; });
	for (auto &echo : m_echoes)
	{
		echo.delay -= Deltatime;
		if (echo.delay <= 0.0)
		{
			hear(echo);
		}
	}
	std::erase_if(m_echoes, [](Echo const &Item) { return Item.delay <= 0.0; });

	auto const &time{simulation::Time.data()};
	auto const moment{fireworks::MomentAt(time.wMonth, time.wDay, time.wHour * 3600.0 + time.wMinute * 60.0 + simulation::Time.second())};
	if (false == moment.has_value())
	{
		return;
	}
	if (false == m_soundsLoaded)
	{
		loadSounds();
	}
	m_due -= fireworks::ShellsPerSecond(*moment) * Deltatime;
	while (m_due <= 0.0)
	{
		if (m_shells.size() < MostInAir)
		{
			letOff();
		}
		// they go independently of each other
		m_due -= std::log(std::max(LocalRandom(), 1e-6));
	}
}

// looks for the recordings quietly, as the data may have none of them
void simulation::FireworksShow::loadSounds()
{
	m_soundsLoaded = true;
	std::array<std::string, static_cast<std::size_t>(Sound::count)> const names{"launch", "burst", "crackle", "distant"};
	std::size_t found{0};
	for (std::size_t kind = 0; kind < names.size(); ++kind)
	{
		for (int number = 1; number <= MostRecordings; ++number)
		{
			auto const name{std::format("fireworks/{}_{}", names[kind], number)};
			if (DataFileExists({paths::sounds + name}, {".ogg", ".flac", ".wav", ".opus", ".mp3"}).first.empty())
			{
				continue;
			}
			m_recordings[kind].emplace_back(audio::renderer.fetch_buffer(name));
			++found;
		}
	}
	m_voices.assign(Voices, sound_source{sound_placement::external, BurstRange});
	WriteLog(std::format("Fireworks: {} recordings in {}fireworks", found, paths::sounds));
}

// the recordings of a sound, or of the ones nearest to it when it has none
std::vector<audio::buffer_handle> const &simulation::FireworksShow::recordings(Sound const Kind) const
{
	auto const &own{m_recordings[static_cast<std::size_t>(Kind)]};
	return (own.empty() && (Kind != Sound::launch)) ? m_recordings[static_cast<std::size_t>(Sound::burst)] : own;
}

void simulation::FireworksShow::letOff()
{
	glm::dvec3 const camera{Global.pCamera.Pos};
	std::erase_if(m_sites, [&camera](Site const &Item) {
		auto const distance{glm::distance(Item.place, camera)};
		return (Item.shells <= 0) || (distance < 0.5 * Nearest) || (distance > Farthest);
	});
	if (m_sites.empty() || (LocalRandom() < NewSite))
	{
		m_sites.push_back(Site{randomPlace(camera), static_cast<int>(LocalRandom(SiteShells0, SiteShells1))});
	}
	auto &site{m_sites[std::min(static_cast<std::size_t>(LocalRandom(static_cast<double>(m_sites.size()))), m_sites.size() - 1)]};
	--site.shells;

	// small ones are commoner
	auto const calibre{std::pow(LocalRandom(), 1.5)};
	Shell shell{};
	shell.origin = site.place;
	shell.seed = static_cast<std::uint32_t>(LocalRandom(static_cast<double>(std::numeric_limits<std::uint32_t>::max())));
	shell.kind = randomKind();
	shell.rise = static_cast<float>(std::lerp(Rise0, Rise1, calibre));
	shell.height = static_cast<float>(std::lerp(Height0, Height1, calibre) * LocalRandom(0.85, 1.15));
	shell.radius = static_cast<float>(std::lerp(Radius0, Radius1, calibre));
	m_shells.push_back(shell);

	if (auto const distance{glm::distance(shell.origin, camera)}; distance < LaunchRange)
	{
		m_echoes.push_back(Echo{Sound::launch, shell.origin, distance / SpeedOfSound});
	}
	auto const burst{shell.origin + world_geometry::lift(shell.origin, shell.height)};
	auto const distance{glm::distance(burst, camera)};
	auto sound{shell.kind == ShellKind::crackle ? Sound::crackle : Sound::burst};
	if (distance > DistantFrom)
	{
		sound = Sound::distant;
	}
	m_echoes.push_back(Echo{sound, burst, shell.rise + distance / SpeedOfSound});
}

void simulation::FireworksShow::hear(Echo const &Heard)
{
	auto const &sounds{recordings(Heard.sound)};
	// a voice plays one sound at a time, as it has one place; with all of them taken the sound is lost among the others
	auto const voice{std::ranges::find_if(m_voices, [](sound_source const &Item) { return false == Item.is_playing(); })};
	if (sounds.empty() || (voice == m_voices.end()))
	{
		return;
	}
	voice->main_buffer(sounds[std::min(static_cast<std::size_t>(LocalRandom(static_cast<double>(sounds.size()))), sounds.size() - 1)]);
	voice->range(Heard.sound == Sound::launch ? LaunchRange : BurstRange);
	voice->offset(glm::vec3{Heard.place});
	voice->pitch(static_cast<float>(LocalRandom(0.92, 1.08)));
	voice->play();
}
