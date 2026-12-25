#pragma once

#include "audio/sound.h"

#include <string>

namespace test {

// what a sound of the test was told, as nothing is played. it plays from its play() till its stop(), or till the test says it ended
struct Sound
{
	std::string name;
	float gain{1.f};
	float pitch{1.f};
	bool playing{false};
	bool combined{false}; // of several samples
	bool ending{false}; // with a sound of its own for the end
};
// that of a source; one never asked for before is made
Sound &sound(sound_source const &Source);
void forgetSounds();

} // namespace test
