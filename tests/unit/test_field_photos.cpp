#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "editor/editorFieldPhotos.hpp"
#include "world/worldimport.h"

#include <cstdint>
#include <fstream>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace
{

using Bytes = std::vector<std::uint8_t>;

// a TIFF block put together directory by directory, in either order of the bytes
class TiffWriter
{
  public:
	explicit TiffWriter(bool const Little) : m_data{Little ? Bytes{'I', 'I', 42, 0} : Bytes{'M', 'M', 0, 42}}, m_little{Little}
	{
		put(8, 4);
	}
	struct Value
	{
		int tag;
		int type;
		std::uint32_t count;
		Bytes bytes;
	};
	Value Text(int const Tag, std::string const &Text) const { return {Tag, 2, static_cast<std::uint32_t>(Text.size() + 1), withEnd(Text)}; }
	Value Comment(std::string const &Text) const { return {0x9286, 7, static_cast<std::uint32_t>(Text.size() + 1), withEnd(Text)}; }
	Value Short(int const Tag, std::uint32_t const Number) const { return {Tag, 3, 1, ordered(Number, 2)}; }
	Value Long(int const Tag, std::uint32_t const Number) const { return {Tag, 4, 1, ordered(Number, 4)}; }
	Value Fractions(int const Tag, std::vector<std::pair<std::uint32_t, std::uint32_t>> const &Numbers) const
	{
		Value value{Tag, 5, static_cast<std::uint32_t>(Numbers.size()), {}};
		for (auto const &[above, below] : Numbers)
			for (auto const number : {above, below})
			{
				auto const bytes{ordered(number, 4)};
				value.bytes.insert(value.bytes.end(), bytes.begin(), bytes.end());
			}
		return value;
	}
	// the place the next directory will stand at
	std::uint32_t Next() const { return static_cast<std::uint32_t>(m_data.size()); }
	static std::uint32_t Size(std::vector<Value> const &Values)
	{
		std::size_t size{2 + Values.size() * 12 + 4};
		for (auto const &value : Values)
			size += value.bytes.size() > 4 ? value.bytes.size() : 0;
		return static_cast<std::uint32_t>(size);
	}
	void Directory(std::vector<Value> const &Values)
	{
		auto data{static_cast<std::uint32_t>(m_data.size() + 2 + Values.size() * 12 + 4)};
		put(static_cast<std::uint32_t>(Values.size()), 2);
		Bytes remote;
		for (auto const &value : Values)
		{
			put(static_cast<std::uint32_t>(value.tag), 2);
			put(static_cast<std::uint32_t>(value.type), 2);
			put(value.count, 4);
			if (value.bytes.size() > 4)
			{
				put(data, 4);
				data += static_cast<std::uint32_t>(value.bytes.size());
				remote.insert(remote.end(), value.bytes.begin(), value.bytes.end());
				continue;
			}
			auto inPlace{value.bytes};
			inPlace.resize(4);
			m_data.insert(m_data.end(), inPlace.begin(), inPlace.end());
		}
		put(0, 4);
		m_data.insert(m_data.end(), remote.begin(), remote.end());
	}
	Bytes Jpeg() const
	{
		Bytes jpeg{0xFF, 0xD8, 0xFF, 0xE0, 0, 4, 1, 2, 0xFF, 0xE1};
		auto const length{m_data.size() + 8};
		jpeg.push_back(static_cast<std::uint8_t>(length >> 8));
		jpeg.push_back(static_cast<std::uint8_t>(length & 0xFF));
		for (auto const letter : {'E', 'x', 'i', 'f', '\0', '\0'})
			jpeg.push_back(static_cast<std::uint8_t>(letter));
		jpeg.insert(jpeg.end(), m_data.begin(), m_data.end());
		jpeg.insert(jpeg.end(), {0xFF, 0xDA, 0, 2, 0xFF, 0xD9});
		return jpeg;
	}

  private:
	static Bytes withEnd(std::string_view const Text)
	{
		Bytes bytes(Text.begin(), Text.end());
		bytes.push_back(0);
		return bytes;
	}
	Bytes ordered(std::uint32_t const Number, int const Count) const
	{
		Bytes bytes;
		for (int i = 0; i < Count; ++i)
			bytes.push_back(static_cast<std::uint8_t>(Number >> (8 * (m_little ? i : Count - 1 - i))));
		return bytes;
	}
	void put(std::uint32_t const Number, int const Count)
	{
		auto const bytes{ordered(Number, Count)};
		m_data.insert(m_data.end(), bytes.begin(), bytes.end());
	}
	Bytes m_data;
	bool m_little;
};

// the maker's notes of an iPhone: the header, a directory of one entry, the pull of the gravity along the axes of the phone
Bytes appleNotes(std::vector<std::pair<std::int32_t, std::int32_t>> const &Pull)
{
	std::string const header{"Apple iOS\0\0\1MM", 14};
	Bytes notes(header.begin(), header.end());
	auto put = [&notes](std::uint32_t const Number, int const Count) {
		for (int i = Count - 1; i >= 0; --i)
			notes.push_back(static_cast<std::uint8_t>(Number >> (8 * i)));
	};
	put(1, 2);
	put(8, 2);
	put(10, 2);
	put(static_cast<std::uint32_t>(Pull.size()), 4);
	put(14 + 2 + 12 + 4, 4);
	put(0, 4);
	for (auto const &[above, below] : Pull)
	{
		put(static_cast<std::uint32_t>(above), 4);
		put(static_cast<std::uint32_t>(below), 4);
	}
	return notes;
}

Bytes applePhoto(bool const Little, Bytes const &Notes)
{
	TiffWriter tiff{Little};
	std::vector const camera{TiffWriter::Value{0x927C, 7, static_cast<std::uint32_t>(Notes.size()), Notes}};
	std::vector main{tiff.Long(0x8769, 0)};
	main = {tiff.Long(0x8769, tiff.Next() + TiffWriter::Size(main))};
	tiff.Directory(main);
	tiff.Directory(camera);
	return tiff.Jpeg();
}

// a photo from a phone: 53 deg 6' 45" N, 20 deg 22' 30" E, looking at Direction of the north of the letter
Bytes phonePhoto(bool const Little, std::string const &North = "T", std::uint32_t const Direction = 9050)
{
	TiffWriter tiff{Little};
	auto main = [&tiff](std::uint32_t const Camera, std::uint32_t const Gps) {
		return std::vector{tiff.Short(0x0112, 6), tiff.Long(0x8769, Camera), tiff.Long(0x8825, Gps)};
	};
	std::vector const camera{tiff.Text(0x9003, "2026:12:26 10:15:00"), tiff.Comment(std::string("ASCII\0\0\0", 8) + "Yaw:90.5,Pitch:-3.25,Roll:1.0"), tiff.Short(0xA405, 24)};
	std::vector const gps{tiff.Text(1, "N"), tiff.Fractions(2, {{53, 1}, {6, 1}, {4500, 100}}), tiff.Text(3, "E"), tiff.Fractions(4, {{20, 1}, {22, 1}, {30, 1}}), tiff.Text(16, North), tiff.Fractions(17, {{Direction, 100}})};
	auto const cameraAt{tiff.Next() + TiffWriter::Size(main(0, 0))};
	tiff.Directory(main(cameraAt, cameraAt + TiffWriter::Size(camera)));
	tiff.Directory(camera);
	tiff.Directory(gps);
	return tiff.Jpeg();
}

std::string textOf(Bytes const &Data)
{
	return {Data.begin(), Data.end()};
}

field_photos::Photo photoAt(std::string_view const File, double const East, double const North)
{
	field_photos::Photo photo;
	photo.file = File;
	photo.taken = "2026:12:26 10:15:00";
	photo.focalLength = 24.0;
	photo.directed = true;
	photo.measured.place = glm::dvec2{East, North};
	photo.measured.azimuth = 90.0;
	photo.pose = photo.measured;
	return photo;
}

} // namespace

TEST_CASE("field photos: the EXIF of a phone is read in both orders of the bytes")
{
	for (auto const little : {true, false})
	{
		CAPTURE(little);
		auto const exif{field_photos::ReadExif(phonePhoto(little))};
		REQUIRE(exif.has_value());
		REQUIRE(exif->degrees.has_value());
		CHECK(exif->degrees->x == doctest::Approx(53.1125).epsilon(1e-9));
		CHECK(exif->degrees->y == doctest::Approx(20.375).epsilon(1e-9));
		REQUIRE(exif->direction.has_value());
		CHECK(*exif->direction == doctest::Approx(90.5));
		CHECK_FALSE(exif->magnetic);
		REQUIRE(exif->pitch.has_value());
		CHECK(*exif->pitch == doctest::Approx(-3.25));
		CHECK(exif->focalLength.value_or(0.0) == doctest::Approx(24.0));
		CHECK(exif->orientation == 6);
		CHECK(exif->taken == "2026:12:26 10:15:00");
	}
	CHECK(field_photos::ReadExif(phonePhoto(true, "M"))->magnetic);
}

TEST_CASE("field photos: a file cut or broken anywhere is read without going past its end")
{
	auto const whole{phonePhoto(true)};
	for (std::size_t length = 0; length < whole.size(); ++length)
	{
		Bytes const cut(whole.begin(), whole.begin() + static_cast<std::ptrdiff_t>(length));
		CHECK(field_photos::ReadExif(cut).has_value() == (length >= 4));
	}
	for (std::size_t at = 4; at < whole.size(); ++at)
	{
		auto broken{whole};
		broken[at] = 0xFF;
		auto const exif{field_photos::ReadExif(broken)};
		REQUIRE(exif.has_value());
		auto const photo{field_photos::FromExif("a.jpg", *exif)};
		CHECK(std::isfinite(photo.measured.azimuth));
		if (photo.measured.place.has_value())
			CHECK((std::isfinite(photo.measured.place->x) && std::isfinite(photo.measured.place->y)));
	}
	CHECK_FALSE(field_photos::ReadExif(Bytes{'n', 'o', 't', ' ', 'o', 'n', 'e'}).has_value());
	auto const bare{field_photos::ReadExif(Bytes{0xFF, 0xD8, 0xFF, 0xD9})};
	REQUIRE(bare.has_value());
	CHECK_FALSE(bare->degrees.has_value());
}

TEST_CASE("field photos: the place is in PUWG 1992, the direction from the north of its grid")
{
	field_photos::Exif exif;
	exif.degrees = glm::dvec2{52.0, 19.0};
	exif.direction = 350.0;
	// on the central meridian both norths are one, and the easting is the false one
	auto photo{field_photos::FromExif("a.jpg", exif)};
	REQUIRE(photo.measured.place.has_value());
	CHECK(photo.measured.place->x == doctest::Approx(500000.0).epsilon(1e-9));
	CHECK(photo.measured.azimuth == doctest::Approx(350.0));
	// east of it the north of the grid lies east of the true one, by (21 - 19) sin 52: what looks at it has a lesser azimuth
	exif.degrees = glm::dvec2{52.0, 21.0};
	photo = field_photos::FromExif("a.jpg", exif);
	CHECK(photo.measured.place->x > 630000.0);
	CHECK(photo.measured.azimuth == doctest::Approx(350.0 - 2.0 * std::sin(glm::radians(52.0))).epsilon(1e-4));
	// the compass points east of the true north in Poland
	exif.magnetic = true;
	CHECK(field_photos::FromExif("a.jpg", exif).measured.azimuth == doctest::Approx(photo.measured.azimuth + field_photos::Declination({52.0, 21.0})));
	// a photo without a place or a direction says so
	auto const blank{field_photos::FromExif("b.jpg", field_photos::Exif{})};
	CHECK_FALSE(blank.measured.place.has_value());
	CHECK_FALSE(blank.directed);
	CHECK_FALSE(blank.Corrected());
	CHECK(blank.focalLength > 0.0);
}

TEST_CASE("field photos: the azimuth and the yaw of the camera")
{
	// the camera looks along (-sin yaw, -cos yaw) in x, z; x runs to the west and z to the north
	auto const look = [](double const Azimuth) {
		auto const yaw{field_photos::YawOf(Azimuth)};
		return glm::dvec2{-std::sin(yaw), -std::cos(yaw)};
	};
	CHECK(look(0.0).y == doctest::Approx(1.0));
	CHECK(look(90.0).x == doctest::Approx(-1.0));
	CHECK(look(180.0).y == doctest::Approx(-1.0));
	CHECK(look(270.0).x == doctest::Approx(1.0));
	for (double const azimuth : {0.5, 45.0, 180.0, 271.0, 359.0})
		CHECK(field_photos::AzimuthOf(field_photos::YawOf(azimuth)) == doctest::Approx(azimuth));
}

TEST_CASE("field photos: the field of view of a picture lying and standing")
{
	// 24 mm on a frame of 36 x 24: 2 atan(12 / 24) up and down
	CHECK(field_photos::FieldOfView(24.0, 3600.0, 2400.0) == doctest::Approx(53.13).epsilon(1e-3));
	CHECK(field_photos::FieldOfView(24.0, 2400.0, 3600.0) == doctest::Approx(73.74).epsilon(1e-3));
	CHECK(field_photos::FieldOfView(0.0, 2400.0, 3600.0) == doctest::Approx(45.0));
}

TEST_CASE("field photos: the file gives back what was kept but for a photo without a place, a broken one gives nothing")
{
	std::vector photos{photoAt("D:/zdj\xC4\x99" "cia/\"a\" b.jpg", 591234.125, 579876.5), photoAt("D:/b.jpg", 1.0, 2.0)};
	photos[0].pose.place->x += 3.0;
	photos[0].pose.azimuth = 97.5;
	photos[1].measured.place.reset();
	photos[1].pose.place.reset();
	auto const text{field_photos::Write(photos)};
	CHECK(text.find("D:/") == std::string::npos); // it goes with the scenery
	auto const read{field_photos::Read(text, {"D:/other", "D:/zdj\xC4\x99" "cia"})};
	REQUIRE(read.has_value());
	REQUIRE(read->size() == 1);
	CHECK((*read)[0].file == photos[0].file);
	CHECK((*read)[0].Corrected());
	CHECK(((*read)[0].pose == photos[0].pose));
	CHECK(((*read)[0].measured == photos[0].measured));
	auto const elsewhere{field_photos::Read(text)};
	REQUIRE(elsewhere.has_value());
	CHECK((*elsewhere)[0].file == "\"a\" b.jpg");
	CHECK(field_photos::FoldersOf(*elsewhere).empty());
	// saved by an author without the folder, it's still found by the one who has it
	auto const again{field_photos::Read(field_photos::Write(*elsewhere), {"D:/zdj\xC4\x99" "cia"})};
	REQUIRE(again.has_value());
	CHECK((*again)[0].file == photos[0].file);
	CHECK(field_photos::FoldersOf(photos).size() == 2);
	// as it was written at first, with the whole path
	auto const old{field_photos::Read(R"({"version":1,"photos":[{"file":"C:/a/b.jpg","taken":"","focal":26,"orientation":1,"directed":false,"measured":{"east":1,"north":2,"azimuth":0,"pitch":0,"height":1.6}}]})")};
	REQUIRE(old.has_value());
	REQUIRE(old->size() == 1);
	CHECK((*old)[0].file == "C:/a/b.jpg");
	CHECK_FALSE(field_photos::Read("").has_value());
	CHECK_FALSE(field_photos::Read(R"({"version":2,"photos":[]})").has_value());
	CHECK_FALSE(field_photos::Read(R"({"version":1,"photos":[{"file":"a"}]})").has_value());
}

TEST_CASE("field photos: a folder read again adds the new photos only and keeps the corrections")
{
	test::scratch_folder const folder{"field_photos"};
	auto const first{folder.write("old/IMG_1.jpg", textOf(phonePhoto(true)))};
	folder.write("old/IMG_2.heic", "not read");
	folder.write("old/notes.txt", "no photo");
	folder.write("old/sent b.jpeg", textOf(Bytes{0xFF, 0xD8, 0xFF, 0xE0, 0, 4, 1, 2, 0xFF, 0xD9})); // as a messenger leaves it
	folder.write("old/IMG_4.jpg", textOf(applePhoto(true, {1, 2, 3, 4, 5}))); // EXIF without a place
	auto const scan{field_photos::ScanFolder(folder.path("old"))};
	CHECK(scan.opened);
	CHECK(scan.unreadable == 1);
	CHECK(scan.placeless == std::vector<std::string>{"IMG_4.jpg", "sent b.jpeg"});
	REQUIRE(scan.photos.size() == 1);
	CHECK(scan.photos[0].file == first);

	std::vector<field_photos::Photo> kept;
	CHECK(field_photos::Merge(kept, scan.photos) == 1);
	kept[0].pose.azimuth = 12.0;
	folder.write("old/IMG_3.JPG", textOf(phonePhoto(false)));
	CHECK(field_photos::Merge(kept, field_photos::ScanFolder(folder.path("old")).photos) == 1);
	REQUIRE(kept.size() == 2);
	CHECK(kept[0].pose.azimuth == doctest::Approx(12.0));

	// the folder moved: the same photos at their new place
	std::filesystem::rename(folder.root() / "old", folder.root() / "new");
	CHECK(field_photos::Merge(kept, field_photos::ScanFolder(folder.path("new")).photos) == 0);
	REQUIRE(kept.size() == 2);
	CHECK(kept[0].file == folder.path("new/IMG_1.jpg"));
	CHECK(kept[0].pose.azimuth == doctest::Approx(12.0));
	CHECK_FALSE(field_photos::ScanFolder(folder.path("gone")).opened);

	// written over the file which is there
	auto const file{folder.root() / "a.zdjecia"};
	CHECK(field_photos::Save(file, {}));
	CHECK(field_photos::Save(file, kept));
	std::ifstream input{file, std::ios::binary};
	std::string const text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	CHECK(field_photos::Read(text).value_or(std::vector<field_photos::Photo>{}).size() == 2);
}

TEST_CASE("field photos: a picture is turned upright and made smaller")
{
	// 1 2 3
	// 4 5 6
	field_photos::Picture source{3, 2, {}};
	for (std::uint8_t pixel = 1; pixel <= 6; ++pixel)
		source.rgba.insert(source.rgba.end(), {pixel, 0, 0, 255});
	auto const seen = [&source](int const Orientation) {
		auto const picture{field_photos::Upright(source, Orientation)};
		std::string text;
		for (int y = 0; y < picture.height; ++y)
		{
			for (int x = 0; x < picture.width; ++x)
				text += static_cast<char>('0' + picture.rgba[static_cast<std::size_t>(y * picture.width + x) * 4]);
			text += '/';
		}
		return text;
	};
	CHECK(seen(1) == "123/456/");
	CHECK(seen(2) == "321/654/");
	CHECK(seen(3) == "654/321/");
	CHECK(seen(4) == "456/123/");
	CHECK(seen(5) == "14/25/36/");
	CHECK(seen(6) == "41/52/63/");
	CHECK(seen(7) == "63/52/41/");
	CHECK(seen(8) == "36/25/14/");

	field_photos::Picture const wide{4, 2, {0, 0, 0, 255, 10, 0, 0, 255, 100, 0, 0, 255, 100, 0, 0, 255, 20, 0, 0, 255, 30, 0, 0, 255, 100, 0, 0, 255, 100, 0, 0, 255}};
	auto const shrunk{field_photos::Shrunk(wide, 2)};
	REQUIRE(shrunk.width == 2);
	REQUIRE(shrunk.height == 1);
	CHECK(shrunk.rgba[0] == 15);
	CHECK(shrunk.rgba[4] == 100);
	CHECK(field_photos::Shrunk(wide, 4).width == 4);
}

TEST_CASE("field photos: the tilt of an iPhone comes from the maker's notes")
{
	auto pitchOf = [](Bytes const &Notes, bool const Little = false) { return field_photos::ReadExif(applePhoto(Little, Notes))->pitch; };
	// the pull a real photo had, taken with the phone on its side and the lens a little up
	auto const up{appleNotes({{-100294, 100000}, {-6882, 100000}, {12983, 100000}})};
	for (bool const little : {true, false})
	{
		REQUIRE(pitchOf(up, little).has_value());
		CHECK(*pitchOf(up, little) == doctest::Approx(7.36).epsilon(0.002));
	}
	// upright, the lens down
	auto const down{pitchOf(appleNotes({{0, 1}, {-866, 1000}, {-1, 2}}))};
	REQUIRE(down.has_value());
	CHECK(*down == doctest::Approx(-30.0).epsilon(0.001));

	CHECK_FALSE(pitchOf(appleNotes({{-1, 2}, {0, 1}, {0, 1}})).has_value()); // shaken
	CHECK_FALSE(pitchOf(appleNotes({{-1, 1}, {0, 1}})).has_value()); // an axis missing
	CHECK_FALSE(pitchOf(appleNotes({{-1, 0}, {0, 0}, {0, 0}})).has_value());
	for (std::size_t length = 5; length < up.size(); ++length)
		CHECK_FALSE(pitchOf(Bytes(up.begin(), up.begin() + static_cast<std::ptrdiff_t>(length))).has_value());
}
