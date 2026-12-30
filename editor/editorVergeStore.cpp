/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorVergeStore.hpp"

#include <algorithm>
#include <format>
#include <fstream>
#include <iterator>
#include <sstream>
#include <system_error>
#include <utility>

#include "yaml-cpp/yaml.h"

namespace
{

namespace fs = std::filesystem;

std::array<char const *, 3> constexpr grassNames{"left", "away", "grown"};
char const *const stripsFile{"verge.yaml"};
char const *const memoryFile{"verge.mem"};
int constexpr fileVersion{1};

void write(YAML::Emitter &out, VergeCover const &cover)
{
	auto const &shape{cover.shape};
	out << YAML::Flow << YAML::BeginMap;
	auto const put = [&out](char const *key, auto const &value) { out << YAML::Key << key << YAML::Value << value; };
	put("width", shape.width);
	put("feather", shape.feather);
	put("noise", shape.noise);
	put("noise_scale", shape.noiseScale);
	put("clumps", shape.clumps);
	put("clump_scale", shape.clumpScale);
	put("density", shape.density);
	put("spacing", shape.spacing);
	put("material", cover.material);
	put("grass", std::string{grassNames[static_cast<std::size_t>(cover.grass)]});
	put("grass_kind", cover.grassKind);
	put("fullness", cover.fullness);
	put("models", cover.models.source);
	put("set", cover.models.set);
	put("group", cover.models.group);
	put("scale_least", cover.models.scaleLeast);
	put("scale_most", cover.models.scaleMost);
	out << YAML::EndMap;
}

void write(YAML::Emitter &out, VergeRoom const &room)
{
	out << YAML::Flow << YAML::BeginMap;
	out << YAML::Key << "rails" << YAML::Value << room.rails << YAML::Key << "roads" << YAML::Value << room.roads << YAML::Key << "signals" << YAML::Value << room.signals;
	out << YAML::EndMap;
}

void write(YAML::Emitter &out, std::vector<VergeCover> const &covers, bool const inLine)
{
	out << (inLine ? YAML::Flow : YAML::Block) << YAML::BeginSeq;
	for (auto const &cover : covers)
		write(out, cover);
	out << YAML::EndSeq;
}

template <typename Value_> void read(YAML::Node const &from, char const *const key, Value_ &value)
{
	if (auto const node{from[key]})
		value = node.as<Value_>();
}

VergeCover readCover(YAML::Node const &from)
{
	VergeCover cover;
	auto &shape{cover.shape};
	read(from, "width", shape.width);
	read(from, "feather", shape.feather);
	read(from, "noise", shape.noise);
	read(from, "noise_scale", shape.noiseScale);
	read(from, "clumps", shape.clumps);
	read(from, "clump_scale", shape.clumpScale);
	read(from, "density", shape.density);
	read(from, "spacing", shape.spacing);
	read(from, "material", cover.material);
	std::string grass;
	read(from, "grass", grass);
	if (auto const named{std::ranges::find(grassNames, grass)}; named != grassNames.end())
		cover.grass = static_cast<VergeCover::Grass>(named - grassNames.begin());
	read(from, "grass_kind", cover.grassKind);
	read(from, "fullness", cover.fullness);
	read(from, "models", cover.models.source);
	read(from, "set", cover.models.set);
	read(from, "group", cover.models.group);
	read(from, "scale_least", cover.models.scaleLeast);
	read(from, "scale_most", cover.models.scaleMost);
	return cover;
}

std::vector<VergeCover> readCovers(YAML::Node const &from)
{
	std::vector<VergeCover> covers;
	if (from && from.IsSequence())
		std::ranges::transform(from, std::back_inserter(covers), readCover);
	return covers;
}

VergeRoom readRoom(YAML::Node const &from)
{
	VergeRoom room;
	if (false == static_cast<bool>(from))
		return room;
	read(from, "rails", room.rails);
	read(from, "roads", room.roads);
	read(from, "signals", room.signals);
	return room;
}

VergeStrip readStrip(YAML::Node const &from)
{
	VergeStrip strip;
	strip.id = from["id"].as<std::string>();
	read(from, "label", strip.label);
	auto const at{from["at"].as<std::vector<double>>()};
	strip.at = {at.at(0), at.at(1)};
	auto const ends{from["ends"].as<std::vector<double>>()};
	strip.from = {ends.at(0), ends.at(1)};
	strip.to = {ends.at(2), ends.at(3)};
	auto const sides{from["sides"].as<std::vector<bool>>()};
	strip.sides = {sides.at(0), sides.at(1)};
	read(from, "across", strip.across);
	read(from, "seed", strip.seed);
	strip.covers = readCovers(from["zones"]);
	strip.room = readRoom(from["room"]);
	read(from, "plants", strip.plants);
	read(from, "lost", strip.lost);
	return strip;
}

template <typename Bytes_> std::optional<std::string> writeFile(fs::path const &file, Bytes_ const &bytes)
{
	auto temporary{file};
	temporary += ".part";
	std::error_code fault;
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output.write(reinterpret_cast<char const *>(bytes.data()), std::ssize(bytes)); // NOSONAR: the bytes of a file
		output.close();
		if (output.fail())
		{
			fs::remove(temporary, fault);
			return "can't write " + file.string();
		}
	}
	fs::rename(temporary, file, fault);
	if (false == static_cast<bool>(fault))
		return std::nullopt;
	std::error_code ignored;
	fs::remove(temporary, ignored);
	return "can't write " + file.string();
}

std::optional<std::string> removeFile(fs::path const &file)
{
	std::error_code fault;
	fs::remove(file, fault);
	return static_cast<bool>(fault) ? std::optional{"can't remove " + file.string()} : std::nullopt;
}

// the file, if it's there, under a name no other one has
std::optional<std::string> putAside(fs::path const &file)
{
	std::error_code fault;
	if (false == fs::exists(file, fault))
		return std::nullopt;
	auto aside{file};
	aside += ".old";
	int number{2};
	while (fs::exists(aside, fault))
	{
		aside = file;
		aside += std::format(".old{}", number);
		++number;
	}
	fs::rename(file, aside, fault);
	return static_cast<bool>(fault) ? std::optional{"can't rename " + file.string()} : std::nullopt;
}

template <typename Bytes_> Bytes_ readFile(fs::path const &file)
{
	std::ifstream input{file, std::ios::binary};
	return {std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

} // namespace

VergeStrip const *VergeBook::Find(std::string_view const id) const
{
	auto const found{std::ranges::find(strips, id, &VergeStrip::id)};
	return found != strips.end() ? std::to_address(found) : nullptr;
}

std::string VergeBook::NextId() const
{
	for (std::size_t number = 1;; ++number)
		if (auto id{std::format("verge{}", number)}; Find(id) == nullptr)
			return id;
}

void VergeBook::Put(VergeStrip strip)
{
	if (auto const there{std::ranges::find(strips, strip.id, &VergeStrip::id)}; there != strips.end())
		*there = std::move(strip);
	else
		strips.push_back(std::move(strip));
}

void VergeBook::Remove(std::string_view const id)
{
	std::erase_if(strips, [id](VergeStrip const &strip) { return strip.id == id; });
}

std::vector<verge::ChunkMemory const *> VergeBook::OthersOn(std::string_view const id, heightmap::chunk_key const &key) const
{
	std::vector<verge::ChunkMemory const *> others;
	for (auto const &strip : strips)
	{
		if (strip.id == id || strip.memory == nullptr)
			continue;
		if (auto const there{strip.memory->find(key)}; there != strip.memory->end())
			others.push_back(&there->second);
	}
	return others;
}

void VergeBook::HandDown(std::string_view const id, verge::Memory const &gone, verge::Memory const &still)
{
	verge::ChunkMemory const nothing;
	for (auto &strip : strips)
	{
		if (strip.id == id || strip.memory == nullptr)
			continue;
		std::shared_ptr<verge::Memory> changed; // the book before keeps the old one
		for (auto const &[key, known] : gone)
		{
			auto const there{strip.memory->find(key)};
			if (there == strip.memory->end())
				continue;
			auto const left{still.find(key)};
			auto memory{there->second};
			verge::HandDown(memory, known, left != still.end() ? left->second : nothing);
			if (memory == there->second)
				continue;
			if (changed == nullptr)
				changed = std::make_shared<verge::Memory>(*strip.memory);
			(*changed)[key] = std::move(memory);
		}
		if (changed != nullptr)
			strip.memory = std::move(changed);
	}
}

namespace verge
{

std::string WriteStrips(VergeBook const &book)
{
	YAML::Emitter out;
	out.SetDoublePrecision(12);
	out << YAML::Comment("the green strips laid in the editor (GeoTools); the simulation doesn't read this file");
	out << YAML::BeginMap << YAML::Key << "version" << YAML::Value << fileVersion << YAML::Key << "strips" << YAML::Value << YAML::BeginSeq;
	for (auto const &strip : book.strips)
	{
		out << YAML::BeginMap;
		out << YAML::Key << "id" << YAML::Value << strip.id << YAML::Key << "label" << YAML::Value << strip.label;
		out << YAML::Key << "at" << YAML::Value << YAML::Flow << std::vector{strip.at.x, strip.at.y};
		out << YAML::Key << "ends" << YAML::Value << YAML::Flow << std::vector{strip.from.x, strip.from.y, strip.to.x, strip.to.y};
		out << YAML::Key << "sides" << YAML::Value << YAML::Flow << YAML::BeginSeq << strip.sides[0] << strip.sides[1] << YAML::EndSeq;
		out << YAML::Key << "across" << YAML::Value << strip.across << YAML::Key << "seed" << YAML::Value << strip.seed;
		out << YAML::Key << "room" << YAML::Value;
		write(out, strip.room);
		out << YAML::Key << "plants" << YAML::Value << YAML::Flow << strip.plants;
		if (strip.lost > 0)
			out << YAML::Key << "lost" << YAML::Value << strip.lost;
		out << YAML::Key << "zones" << YAML::Value;
		write(out, strip.covers, false);
		out << YAML::EndMap;
	}
	out << YAML::EndSeq << YAML::EndMap;
	return std::string{out.c_str()} + "\n";
}

std::optional<VergeBook> ReadStrips(std::string const &text)
{
	try
	{
		auto const document{YAML::Load(text)};
		if (false == document.IsMap() || false == document["strips"].IsSequence())
			return std::nullopt;
		// one of a newer version may hold what would be lost when it's written again
		if (auto const version{document["version"]}; version && version.as<int>() > fileVersion)
			return std::nullopt;
		VergeBook book;
		std::ranges::transform(document["strips"], std::back_inserter(book.strips), readStrip);
		return book;
	}
	catch (std::exception const &) // of yaml-cpp, or an entry with too few numbers
	{
		return std::nullopt;
	}
}

std::string WriteRecipe(VergeRecipe const &recipe)
{
	YAML::Emitter out;
	out.SetDoublePrecision(12);
	out << YAML::Flow << YAML::BeginMap << YAML::Key << "name" << YAML::Value << recipe.name << YAML::Key << "room" << YAML::Value;
	write(out, recipe.room);
	out << YAML::Key << "zones" << YAML::Value;
	write(out, recipe.covers, true);
	out << YAML::EndMap;
	std::string text{out.c_str()};
	std::ranges::replace(text, '\n', ' '); // a long flow is broken into lines
	return text;
}

std::optional<VergeRecipe> ReadRecipe(std::string const &text)
{
	try
	{
		auto const document{YAML::Load(text)};
		if (false == document.IsMap())
			return std::nullopt;
		VergeRecipe recipe{document["name"].as<std::string>(), readCovers(document["zones"]), readRoom(document["room"])};
		return recipe.covers.empty() ? std::nullopt : std::optional{std::move(recipe)};
	}
	catch (YAML::Exception const &)
	{
		return std::nullopt;
	}
}

std::optional<std::string> SaveBook(fs::path const &folder, VergeBook const &book, Palette const &palette, bool const aside)
{
	if (aside)
		for (auto const *name : {stripsFile, memoryFile})
			if (auto error{putAside(folder / name)})
				return error;
	if (book.strips.empty())
	{
		auto error{removeFile(folder / stripsFile)};
		return error.has_value() ? error : removeFile(folder / memoryFile);
	}
	std::map<std::string, Memory const *, std::less<>> memories;
	for (auto const &strip : book.strips)
		if (strip.memory != nullptr)
			memories.try_emplace(strip.id, strip.memory.get());
	auto const bytes{WriteMemories(memories, palette)};
	if (bytes.empty())
		return "the memory of the green strips is too large to be written: remove some of them";
	if (auto error{writeFile(folder / memoryFile, bytes)})
		return error;
	return writeFile(folder / stripsFile, WriteStrips(book));
}

VergeBook LoadBook(fs::path const &folder, Palette const &palette, std::string &trouble)
{
	if (std::error_code ignored; false == fs::exists(folder / stripsFile, ignored))
		return {};
	auto book{ReadStrips(readFile<std::string>(folder / stripsFile))};
	if (false == book.has_value())
	{
		trouble = std::string{stripsFile} + " can't be read";
		return {};
	}
	auto memories{ReadMemories(readFile<std::vector<std::uint8_t>>(folder / memoryFile), palette)};
	if (false == memories.has_value())
	{
		trouble = std::string{memoryFile} + " can't be read: what was changed by hand isn't told from what the strips made";
		return std::move(*book);
	}
	std::size_t lost{0};
	for (auto &strip : book->strips)
	{
		auto const found{memories->find(strip.id)};
		if (found == memories->end())
		{
			trouble = std::format("{}: there's nothing in it of the strip {}", memoryFile, strip.id);
			continue;
		}
		strip.memory = std::make_shared<Memory const>(std::move(found->second.memory));
		strip.lost += found->second.lost;
		lost += found->second.lost;
	}
	if (lost > 0)
		trouble = std::format("{}: on {} chunks it isn't known what the ground was before the strips", memoryFile, lost);
	return std::move(*book);
}

} // namespace verge
