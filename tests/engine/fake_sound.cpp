// stand-ins for the sounds (audio/): what a source is told goes to the journal of the test

#include "stdafx.h"
#include "fake_sound.h"
#include "engine.h"
#include "kept_text.h"

#include "Console/Console.h"
#include "audio/audiorenderer.h"
#include "vehicle/Button.h"

#include <format>
#include <map>

audio::openal_renderer audio::renderer; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

namespace {

std::map<sound_source const *, test::Sound> &sounds()
{
	static std::map<sound_source const *, test::Sound> table;
	return table;
}

} // namespace

test::Sound &test::sound(sound_source const &Source)
{
	return sounds()[&Source];
}

void test::forgetSounds()
{
	sounds().clear();
}

sound_source::sound_source(sound_placement const Placement, float const Range) : m_placement{Placement}, m_range{Range} {}
sound_source::~sound_source() = default;
void sound_source::play(int const Flags) // NOSONAR(cpp:S5817) signature from audio/sound.h
{
	auto &sound{test::sound(*this)};
	sound.playing = true;
	test::note(std::format("{} played {}", sound.name, Flags));
}
void sound_source::stop(bool const Skipend) // NOSONAR(cpp:S5817) signature from audio/sound.h
{
	auto &sound{test::sound(*this)};
	sound.playing = false;
	test::note(std::format("{} stopped {}", sound.name, Skipend));
}
sound_source &sound_source::gain(float const Gain)
{
	auto &sound{test::sound(*this)};
	sound.gain = Gain;
	test::note(std::format("{} gain {}", sound.name, test::number(Gain)));
	return *this;
}
float sound_source::gain() const { return test::sound(*this).gain; }
sound_source &sound_source::pitch(float const Pitch)
{
	auto &sound{test::sound(*this)};
	sound.pitch = Pitch;
	test::note(std::format("{} pitch {}", sound.name, test::number(Pitch)));
	return *this;
}
bool sound_source::is_playing(bool) const { return test::sound(*this).playing; }
bool sound_source::is_combined() const { return test::sound(*this).combined; }
std::vector<std::string> sound_source::PlayedFiles() const
{
	auto const &sound{test::sound(*this)};
	return sound.combined ? std::vector<std::string>{} : std::vector{sound.name};
}
bool sound_source::has_end() const { return test::sound(*this).ending; }
glm::dvec3 sound_source::location() const { return {}; }
float sound_source::soundproofing_factor() { return 1.f; } // NOSONAR(cpp:S5817) signature from audio/sound.h
float sound_source::range() const { return m_range; }

void TButton::gain(float const Volume) { test::note(std::format("button gain {}", test::number(Volume))); } // NOSONAR(cpp:S5817) signature from vehicle/Button.h

// the signals of the cabs with switches of their own. only windows has them, so they'd tell the kept texts apart
void Console::BitsSet(int const, int const) { /* no such cab here */ }
void Console::BitsClear(int const, int const) { /* no such cab here */ }

namespace audio {

struct buffer_manager::decoder
{
};
buffer_manager::buffer_manager() = default;
buffer_manager::~buffer_manager() = default;
radio_stream::~radio_stream() = default;
openal_renderer::~openal_renderer() = default;

// the broadcast receiver of the cab, which these tests have none of
void fm_radio::power(bool) { /* no receiver */ } // NOSONAR(cpp:S5817) signature from audio/fmradio.h
void fm_radio::tune(float) { /* no receiver */ } // NOSONAR(cpp:S5817) signature from audio/fmradio.h
void fm_radio::volume(float) { /* no receiver */ } // NOSONAR(cpp:S5817) signature from audio/fmradio.h
void fm_radio::type(fmradio_type) { /* no receiver */ } // NOSONAR(cpp:S5817) signature from audio/fmradio.h
void fm_radio::placement(glm::dvec3 const &, float, float) { /* no receiver */ } // NOSONAR(cpp:S5817) signature from audio/fmradio.h
float fm_radio::default_frequency() { return 100.f; } // NOSONAR(cpp:S5817) signature from audio/fmradio.h

} // namespace audio
