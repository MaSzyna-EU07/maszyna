// stand-ins for the sounds and the submodels of the cab controls (vehicle/Gauge.cpp), which note what they were told to do. the
// sounds of the game reach into OpenAL and the submodels into the renderer, so their files aren't linked

#include "stdafx.h"
#include "gauge_stubs.h"
#include "golden_text.h"

#include "audio/sound.h"
#include "model/Model3d.h"
#include "utilities/parser.h"

#include <algorithm>
#include <array>
#include <format>

namespace
{

std::string text_of(glm::vec3 const &Vector) { return "( " + test::number(Vector.x) + " " + test::number(Vector.y) + " " + test::number(Vector.z) + " )"; }

} // namespace

std::vector<std::string> &test::gauge_calls()
{
	static std::vector<std::string> calls;
	return calls;
}

// a sound is a word: one starting with "placed" has its own place, one starting with "proofed" its own soundproofing, one starting
// with "quiet" and "raised" its own volume
sound_source &sound_source::deserialize(cParser &Input, sound_type const Legacytype, int const, int const)
{
	name(Input.getToken<std::string>(true, "\n\r\t ,;"));
	if (name().starts_with("placed"))
	{
		offset({7.f, 8.f, 9.f});
	}
	if (name().starts_with("proofed"))
	{
		soundproofing() = std::array{0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
	}
	if (name().starts_with("quiet"))
	{
		m_amplitudefactor = 0.5f;
	}
	if (name().starts_with("raised"))
	{
		m_amplitudefactor = 0.5f;
		m_amplitudeoffset = 0.25f;
	}
	test::gauge_calls().push_back("read " + name() + (Legacytype == sound_type::single ? " single" : " multipart"));
	return *this;
}

bool sound_source::empty() const { return name().empty(); }

sound_source &sound_source::gain(float const Gain)
{
	m_properties.gain = std::clamp(Gain, 0.f, 2.f); // as the game does it
	return *this;
}

float sound_source::gain() const { return m_properties.gain; }

void sound_source::play(int const Flags)
{
	auto text{std::format("play [{}] flags {} at {}{}", name(), Flags, text_of(offset()), owner() != nullptr ? " owned" : " not owned")};
	if (soundproofing().has_value())
	{
		text += " proofed";
		for (auto const value : *soundproofing())
		{
			text += " " + test::number(value);
		}
	}
	if (gain() != 1.f)
	{
		text += " volume " + test::number(gain());
	}
	test::gauge_calls().push_back(text);
}

void TSubModel::SetRotate(float3 const vNewRotateAxis, float const fNewAngle) // NOSONAR(cpp:S5817) signature from model/Model3d.h
{
	test::gauge_calls().push_back("rotate " + pName + " " + text_of({vNewRotateAxis.x, vNewRotateAxis.y, vNewRotateAxis.z}) + " " + test::number(fNewAngle));
}

void TSubModel::SetTranslate(float3 const vNewTransVector) // NOSONAR(cpp:S5817) signature from model/Model3d.h
{
	test::gauge_calls().push_back("move " + pName + " " + text_of({vNewTransVector.x, vNewTransVector.y, vNewTransVector.z}));
}

// where the transformation of the submodel puts it
glm::vec3 TSubModel::offset(float const) const { return fMatrix != nullptr ? glm::vec3{fMatrix->readArray()[12], fMatrix->readArray()[13], fMatrix->readArray()[14]} : glm::vec3{}; }
