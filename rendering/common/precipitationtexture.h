#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace gfx {

// the texture of the rain and the snow the renderers draw on a cone around the camera (gfx.precipitation.gpu no)
class precipitation_texture
{
  public:
	// the texture to take from now on, when the clouds or the weather aren't those of the last call: the rain turns to snow with
	// the temperature, with the clouds staying as they are. none when nothing changed, or neither rain nor snow falls
	std::optional<std::string> changed(float const Overcast, std::string_view const Weather)
	{
		if (m_overcast == Overcast && m_weather == Weather)
			return std::nullopt;
		m_overcast = Overcast;
		m_weather = Weather;
		std::string const density{Overcast < 1.35 ? "_light" : "_medium"};
		if (Weather == "rain:")
			return "fx/rain" + density;
		if (Weather == "snow:")
			return "fx/snow" + density;
		return std::nullopt;
	}

  private:
	float m_overcast{-1.f};
	std::string m_weather;
};

} // namespace gfx
