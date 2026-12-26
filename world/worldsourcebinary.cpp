/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcebinary.h"

#include <algorithm>
#include <bit>
#include <exception>
#include <format>
#include <fstream>
#include <memory>
#include <thread>

#include "utilities/workerpool.h"
#include "world/worldsourcelimits.h"
// for ZSTD_c_useRowMatchFinder, set rather than left to what the processor has (below)
#define ZSTD_STATIC_LINKING_ONLY
#include "zstd.h"

namespace world_source_binary {

namespace {

// the fields are packed in frames of this many of their bytes, each on its own: the frames of a large region are packed on threads of
// their own, and where a frame ends depends on the fields alone, so the bytes are the same however many threads pack them
constexpr std::size_t frame_size{1024 * 1024};
constexpr std::size_t frames_per_thread{8};
// fixed, as are the other parameters, so that the same fields give the same bytes
constexpr int compression_level{9};

void put(std::string &bytes, std::uint64_t value, std::size_t const size) {
	for (std::size_t index = 0; index < size; ++index) {
		bytes += static_cast<char>(value & 0xFF);
		value >>= 8;
	}
}

std::uint64_t get(std::string_view const bytes, std::size_t const position, std::size_t const size) {
	std::uint64_t value{0};
	for (std::size_t index = 0; index < size; ++index)
		value |= static_cast<std::uint64_t>(static_cast<unsigned char>(bytes[position + index])) << (8 * index);
	return value;
}

// the bytes [begin, begin + length) of the parts one after another; Starts: where each part begins among them
void gather(std::vector<std::string_view> const &parts, std::vector<std::size_t> const &starts, std::size_t begin, std::size_t length, std::string &result) {
	result.clear();
	auto part{static_cast<std::size_t>(std::ranges::upper_bound(starts, begin) - starts.begin()) - 1};
	while (length > 0 && part < parts.size()) {
		auto const offset{begin - starts[part]};
		auto const taken{std::min(length, parts[part].size() - offset)};
		result.append(parts[part].substr(offset, taken));
		begin += taken;
		length -= taken;
		++part;
	}
}

struct ContextDeleter {
	void operator()(ZSTD_CCtx *context) const { ZSTD_freeCCtx(context); }
};

// the frames [first, last) packed one after another; false if zstd failed
bool packFrames(std::vector<std::string_view> const &parts, std::vector<std::size_t> const &starts, std::size_t const total, std::size_t const first, std::size_t const last, std::string &packed) {
	std::unique_ptr<ZSTD_CCtx, ContextDeleter> const context{ZSTD_createCCtx()};
	if (context == nullptr)
		return false;
	auto *const cctx{context.get()};
	// the row match finder whatever the processor: left to zstd, it is taken for some sizes of frames only where the processor has
	// 128-bit vectors, and the bytes would depend on it
	if (ZSTD_isError(ZSTD_CCtx_setParameter(cctx, ZSTD_c_compressionLevel, compression_level)) || ZSTD_isError(ZSTD_CCtx_setParameter(cctx, ZSTD_c_checksumFlag, 1))
	    || ZSTD_isError(ZSTD_CCtx_setParameter(cctx, ZSTD_c_contentSizeFlag, 1)) || ZSTD_isError(ZSTD_CCtx_setParameter(cctx, ZSTD_c_useRowMatchFinder, ZSTD_ps_enable)))
		return false;
	std::string raw;
	std::string frame;
	for (auto index{first}; index < last; ++index) {
		auto const begin{index * frame_size};
		gather(parts, starts, begin, std::min(frame_size, total - begin), raw);
		frame.resize(ZSTD_compressBound(raw.size()));
		auto const size{ZSTD_compress2(cctx, frame.data(), frame.size(), raw.data(), raw.size())};
		if (ZSTD_isError(size))
			return false;
		packed.append(frame, 0, size);
	}
	return true;
}

} // namespace

bool IsBinary(std::string_view const bytes) {
	return bytes.size() >= 4 && get(bytes, 0, 4) == file_magic;
}

bool IsKind(std::string_view const bytes, std::uint32_t const type) {
	return bytes.size() >= 8 && true == IsBinary(bytes) && get(bytes, 4, 4) == type;
}

std::optional<std::uint32_t> HeaderVersion(std::string_view const bytes, std::uint32_t const type) {
	if (bytes.size() < 12 || false == IsKind(bytes, type))
		return std::nullopt;
	return static_cast<std::uint32_t>(get(bytes, 8, 4));
}

std::optional<std::uint32_t> FileHeaderVersion(std::filesystem::path const &file, std::uint32_t const type) {
	std::ifstream input{file, std::ios_base::binary};
	std::string header(header_size, '\0');
	if (false == input.read(header.data(), static_cast<std::streamsize>(header.size())).good())
		return std::nullopt;
	return HeaderVersion(header, type);
}

std::string Pack(std::uint32_t const type, std::vector<std::string_view> const &parts, std::uint32_t const fileVersion) {
	std::vector<std::size_t> starts;
	std::size_t total{0};
	for (auto const part : parts) {
		starts.push_back(total);
		total += part.size();
	}
	std::string bytes;
	put(bytes, file_magic, 4);
	put(bytes, type, 4);
	put(bytes, fileVersion, 4);
	put(bytes, 0, 4);
	put(bytes, total, 8);
	auto const frames{(total + frame_size - 1) / frame_size};
	auto const threads{std::max<std::size_t>(1, std::min(worker_pool::capacity(), frames / frames_per_thread))};
	std::vector<std::string> slices(threads);
	// not a std::vector<bool>, whose elements the threads couldn't write at once
	std::vector<char> packed(threads, 0);
	std::vector<std::exception_ptr> failures(threads);
	auto const packSlice{[&parts, &starts, total, frames, threads, &slices, &packed, &failures](std::size_t const index) {
		try {
			packed[index] = packFrames(parts, starts, total, frames * index / threads, frames * (index + 1) / threads, slices[index]) ? 1 : 0;
		}
		catch (...) {
			failures[index] = std::current_exception();
		}
	}};
	{
		std::vector<std::jthread> workers;
		workers.reserve(threads - 1);
		for (std::size_t index = 1; index < threads; ++index)
			workers.emplace_back(packSlice, index);
		packSlice(0);
	}
	if (auto const failure{std::ranges::find_if(failures, [](std::exception_ptr const &thrown) { return thrown != nullptr; })}; failure != failures.end())
		std::rethrow_exception(*failure);
	if (std::ranges::find(packed, 0) != packed.end())
		return {};
	for (auto const &slice : slices)
		bytes += slice;
	return bytes;
}

std::string PackWithModel(std::uint32_t const type, std::vector<std::string_view> parts, std::uint32_t const fileVersion, std::string_view const model) {
	if (model.empty())
		return Pack(type, parts, fileVersion);
	FieldWriter end;
	end.U64(model.size());
	end.U32(fileVersion);
	parts.push_back(model);
	parts.emplace_back(end.Bytes());
	return Pack(type, parts, model_version);
}

namespace {

// the fields of a file of model_version without the model at their end, which goes to model where given. returns the empty string on
// success, the reason why the file can't be read otherwise
std::string takeModel(std::string &fields, std::uint32_t *const fileVersion, std::string *const model) {
	constexpr std::size_t end_size{12};
	if (fields.size() < end_size)
		return "the model of its tracks is broken";
	FieldReader end{std::string_view{fields}.substr(fields.size() - end_size)};
	auto const size{end.U64()};
	auto const inner{end.U32()};
	fields.resize(fields.size() - end_size);
	if (size > fields.size())
		return "the model of its tracks is broken";
	if (inner < first_version || inner > version)
		return std::format("of the version {}, newer than this build reads ({})", inner, version);
	auto const start{fields.size() - static_cast<std::size_t>(size)};
	if (model != nullptr)
		*model = fields.substr(start);
	if (fileVersion != nullptr)
		*fileVersion = inner;
	fields.resize(start);
	return {};
}

} // namespace

std::string Unpack(std::string_view const bytes, std::uint32_t const type, std::string &fields, std::uint32_t *const fileVersion, std::string *const model) {
	if (model != nullptr)
		model->clear();
	if (bytes.size() < header_size || false == IsBinary(bytes))
		return "not a file of the binary form";
	if (get(bytes, 4, 4) != type)
		return "a file of another kind";
	auto const found{get(bytes, 8, 4)};
	auto const withModel{found == model_version && (type == package_type || type == scenario_type || type == file_type)};
	if (found > version && false == withModel)
		return std::format("of the version {}, newer than this build reads ({})", found, version);
	if (found < first_version)
		return std::format("of an unknown version {}", found);
	if (fileVersion != nullptr)
		*fileVersion = static_cast<std::uint32_t>(found);
	auto const size{get(bytes, 16, 8)};
	auto const packed{bytes.substr(header_size)};
	// no more than the frames can hold: a broken size isn't a reason to allocate it
	if (auto const bound{ZSTD_decompressBound(packed.data(), packed.size())}; bound == ZSTD_CONTENTSIZE_ERROR || size > bound || size > fields.max_size())
		return "its packed fields are broken";
	using namespace world_source_limits;
	if (size > most_file || (size > free_size && size / most_ratio > packed.size()))
		return std::format("its fields are {} bytes unpacked, more than the game takes of a file of {} bytes", size, bytes.size());
	fields.resize(static_cast<std::size_t>(size));
	if (size == 0)
		return packed.empty() ? std::string{} : std::string{"its packed fields are broken"};
	if (auto const unpacked{ZSTD_decompress(fields.data(), fields.size(), packed.data(), packed.size())}; ZSTD_isError(unpacked) || unpacked != size)
		return "its packed fields are broken";
	return withModel ? takeModel(fields, fileVersion, model) : std::string{};
}

void FieldWriter::U8(std::uint8_t const value) {
	put(m_bytes, value, 1);
}

void FieldWriter::U32(std::uint32_t const value) {
	put(m_bytes, value, 4);
}

void FieldWriter::U64(std::uint64_t const value) {
	put(m_bytes, value, 8);
}

void FieldWriter::F32(float const value) {
	U32(std::bit_cast<std::uint32_t>(value));
}

void FieldWriter::F64(double const value) {
	U64(std::bit_cast<std::uint64_t>(value));
}

void FieldWriter::Text(std::string_view const value) {
	U64(value.size());
	m_bytes.append(value);
}

std::uint64_t FieldReader::Unsigned(std::size_t const size) {
	if (m_failed || m_bytes.size() - m_position < size) {
		m_failed = true;
		return 0;
	}
	auto const value{get(m_bytes, m_position, size)};
	m_position += size;
	return value;
}

std::uint8_t FieldReader::U8() {
	return static_cast<std::uint8_t>(Unsigned(1));
}

std::uint32_t FieldReader::U32() {
	return static_cast<std::uint32_t>(Unsigned(4));
}

std::uint64_t FieldReader::U64() {
	return Unsigned(8);
}

float FieldReader::F32() {
	return std::bit_cast<float>(U32());
}

double FieldReader::F64() {
	return std::bit_cast<double>(U64());
}

std::string_view FieldReader::Text() {
	auto const length{U64()};
	if (m_failed || m_bytes.size() - m_position < length) {
		m_failed = true;
		return {};
	}
	auto const text{m_bytes.substr(m_position, static_cast<std::size_t>(length))};
	m_position += static_cast<std::size_t>(length);
	return text;
}

} // namespace world_source_binary
