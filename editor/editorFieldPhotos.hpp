/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The photos taken in the field with a phone (GeoTools, Field photos): where each was taken and which way it looks, read from its
// EXIF, and the corrections made by hand, kept next to the scenery. The photos themselves are only read.
// Nothing here knows the scenery or draws: the places are in PUWG 1992 (EPSG:2180), east and north, the directions are azimuths
// of its grid, degrees clockwise from its north

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace field_photos
{

double constexpr eyeHeight{1.6}; // m over the ground, of a photo taken from the hand

// what the EXIF of a photo tells, as it's written there
struct Exif
{
	std::optional<glm::dvec2> degrees; // latitude, longitude
	std::optional<double> direction; // the way the camera looks, degrees clockwise from the north
	bool magnetic{false}; // that north is the one of the compass
	std::optional<double> pitch; // degrees, up positive; from the comment of Open Camera or the notes of an iPhone
	std::optional<double> focalLength; // mm, as of a 35 mm film
	int orientation{1}; // how the picture is turned to be seen upright, 1 to 8
	std::string taken; // "2026:12:26 10:15:00"
};
// the EXIF of the bytes of a JPEG file (its start is enough); none when it's no JPEG, an empty one for a JPEG without EXIF
std::optional<Exif> ReadExif(std::span<std::uint8_t const> Jpeg);

// how a photo stands: read from it, or corrected
struct Pose
{
	std::optional<glm::dvec2> place; // east, north; none: it isn't known where it was taken
	double azimuth{0.0}; // degrees
	double pitch{0.0}; // degrees, up positive
	double height{eyeHeight}; // m over the ground
	bool operator==(Pose const &) const = default;
};

struct Photo
{
	std::string file; // the whole path, UTF-8, forward slashes; the name alone while its folder isn't known on this computer
	std::string folder; // the mark of the folder in the file it was read from, kept for the author who has it while it isn't known here
	std::string taken;
	double focalLength{0.0}; // mm, as of a 35 mm film
	int orientation{1};
	bool directed{false}; // the photo told its direction
	Pose measured; // as the photo tells
	Pose pose; // as it's shown: measured until it's corrected
	bool Corrected() const { return pose != measured; }
};

// the photo of the file as its EXIF tells
Photo FromExif(std::string File, Exif const &Of);
// degrees from the true north to the one of the compass in Poland, east positive: a plane laid over the country for 2026, good
// to about a degree, which is less than what the compass of a phone is off by
double Declination(glm::dvec2 const &Degrees);

// the vertical field of view of the photo, degrees, for a picture as it's seen upright
double FieldOfView(double FocalLength, double Width, double Height);

// the azimuth of the grid as the yaw of the camera of the world (x to the west, z to the north), radians, and back, degrees 0 to 360
double YawOf(double Azimuth);
double AzimuthOf(double Yaw);

// the photos found put to those kept: a new one is added, one already kept stays with its corrections. A photo whose file is gone
// from where it was is taken for the found one of the same name and time, so a folder can be moved. returns: how many were added
std::size_t Merge(std::vector<Photo> &Kept, std::vector<Photo> Found);

struct Scan
{
	std::vector<Photo> photos; // by the time they were taken, each with its place
	std::vector<std::string> placeless; // the names of the photos left out, as they don't tell where they were taken
	std::size_t unreadable{0}; // pictures of a kind which isn't read (HEIC), or broken
	bool opened{false}; // the folder is there
};
// the JPEG files of the folder, not of the folders inside
Scan ScanFolder(std::string const &Folder);

// the text of the file the photos are kept in: it goes with the scenery, so it has only the names of their files, and of their folders
// a mark the ones known on this computer are told by
std::string Write(std::vector<Photo> const &Photos);
// the photos of the text, but for those without a place; none for a text which isn't one. Folders: where they may be
std::optional<std::vector<Photo>> Read(std::string_view Text, std::vector<std::string> const &Folders = {});
// the folders the photos are in, each once
std::vector<std::string> FoldersOf(std::vector<Photo> const &Photos);
// written under another name and renamed, so a write broken off leaves the old file whole
bool Save(std::filesystem::path const &File, std::vector<Photo> const &Photos);

struct Picture
{
	int width{0};
	int height{0};
	std::vector<std::uint8_t> rgba; // rows from the top; empty: the file can't be read
};
// the picture turned upright by its EXIF orientation
Picture Upright(Picture const &Source, int Orientation);
// the picture made smaller until its longer side is at most Most
Picture Shrunk(Picture Source, int Most);
// empty as well when there's no memory for it
Picture LoadPicture(Photo const &Of, int Most);

std::filesystem::path PathOf(std::string_view Utf8);
std::string TextOf(std::filesystem::path const &Path);

} // namespace field_photos
