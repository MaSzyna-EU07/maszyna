// stand-ins for the parts of the engine which the code of the editor under test reaches for: the translations give the English
// messages back as they are

#include "stdafx.h"
#include "scene/sceneterrain.h"
#include "utilities/translation.h"

locale Translations;

const char *locale::lookup_c(const char *msg, bool) { return msg; }

const std::string &locale::lookup_s(const std::string &msg, bool) { return msg; }

const char *locale::lookup_n(const char *singular, const char *plural, long long n) { return n == 1 ? singular : plural; }

// of the data in the files of the terrain: any which tells two apart will do, the tests read what they wrote themselves
std::uint32_t scene::terrain_file::checksum(char const *Data, std::size_t const Size)
{
	std::uint32_t result{2166136261u};
	for (std::size_t i = 0; i < Size; ++i)
		result = (result ^ static_cast<std::uint8_t>(Data[i])) * 16777619u;
	return result;
}
