/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

class cParser;

// the profiles of the rails (models/tory/railprofile_<name>.txt, the railprofile of a track): the outline of a rail across, as the game
// reads it, and its file of the binary form (docs/world-format-eu07.md, section 13, "Records"), a record of the type rail profile
// (world_source_tracks::RailProfileType()) the compiler writes beside the packages of the world source for each profile it read from
// its text, and the game reads where the text isn't there, as it reads the stored files
namespace rail_profile {

// the kind of the file of the binary form of a profile
inline constexpr std::uint32_t file_type{world_cache::four_cc('E', 'R', 'P', 'F')};

// a point of the outline, as TTrack::deserialize_profile() reads it: where it is across the rail, its normal, and the coordinate of the
// texture along the outline
struct Point {
    float x {};
    float y {};
    float normalX {};
    float normalY {};
    float u {};
    friend bool operator==( Point const &, Point const & ) = default;
};

// the breaks between the words of the text of a profile
inline constexpr char const *text_breaks { "\n\r\t ;,{}" };

// the points of the text of a profile, read to its end
std::vector<Point> ReadText( cParser &Input );
// the text of the points, a line of five numbers each, which ReadText() reads to the same points
std::string Text( std::vector<Point> const &Points );

// the record of the points, and back: the empty string on success, the reason why the record holds no profile otherwise
world_source_record::Record RecordOf( std::vector<Point> const &Points );
std::string PointsOf( world_source_record::Record const &Record, std::vector<Point> &Points );

// the file of the binary form of the points, and back: the empty string on success, the reason why the bytes can't be read otherwise
std::string Pack( std::vector<Point> const &Points );
std::string Unpack( std::string_view Bytes, std::vector<Point> &Points );

// the file of the binary form of the profile of the name, beside the packages of the world source of the folder of the sceneries:
// source/railprofiles/railprofile_<name>.eu07
std::string StoredName( std::string const &SceneryFolder, std::string const &Name );

// whether the game reads a profile whose text isn't there from its file of the binary form: with the stored files of the world source
// (set where cParser::ReadStoredFiles() is), and the folder of the sceneries it is in
void ReadStored( bool Read, std::string const &SceneryFolder );
// the points of the profile of the name from its file of the binary form, where the game reads them (ReadStored()); false if it doesn't,
// or there is none, or it can't be read (the reason in the log)
bool ReadStoredProfile( std::string const &Name, std::vector<Point> &Points );

// the profiles the game read from their texts, by their names, for the compiler to store (Noted())
void Note( std::string const &Name, std::vector<Point> const &Points );
std::vector<std::pair<std::string, std::vector<Point>>> Noted();

} // namespace rail_profile
