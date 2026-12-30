#include "stdafx.h"
#include "streambuffer.h"

#include <algorithm>
#include <cstring>
#include <format>

#include "utilities/Logs.h"

namespace
{
// a buffer of a frame doesn't grow past this; a frame which streams more goes on in further buffers of this size
constexpr GLsizeiptr STREAM_SIZE_MAX = 256 * 1024 * 1024;
constexpr GLbitfield STREAM_MAP_FLAGS = GL_MAP_WRITE_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT;

GLsizeiptr align_up(GLsizeiptr const Value, GLsizeiptr const Alignment)
{
	return (Value + Alignment - 1) / Alignment * Alignment;
}
} // namespace

gl::frame_stream::frame_stream(GLsizeiptr Size, GLsizeiptr Alignment, bool Mapped, std::span<std::byte const> Header)
    : m_alignment(std::max<GLsizeiptr>(Alignment, 1)), m_mapped(Mapped)
{
	m_header.resize(Header.size());
	std::ranges::copy(Header, std::as_writable_bytes(std::span{m_header}).begin());
	m_start = align_up(static_cast<GLsizeiptr>(m_header.size()), m_alignment);
	m_fill = m_start;
	Size = std::max(Size, m_start + m_alignment);
	for (auto &slot : m_slots)
	{
		create(slot, Size);
	}
}

gl::frame_stream::~frame_stream()
{
	for (auto &slot : m_slots)
	{
		release(slot);
	}
	for (auto &retired : m_retired)
	{
		if (!retired.empty())
			glDeleteBuffers(static_cast<GLsizei>(retired.size()), retired.data());
	}
}

void gl::frame_stream::create(slot &Slot, GLsizeiptr Size)
{
	++m_generation;
	glCreateBuffers(1, &Slot.buffer);
	Slot.size = Size;
	Slot.data = nullptr;
	if (m_mapped)
	{
		glNamedBufferStorage(Slot.buffer, Size, nullptr, STREAM_MAP_FLAGS);
		Slot.data = static_cast<std::uint8_t *>(glMapNamedBufferRange(Slot.buffer, 0, Size, STREAM_MAP_FLAGS));
		if (Slot.data == nullptr)
		{
			// the driver wouldn't map it: this buffer and the ones made later are written the plain way
			ErrorLog("Bad buffer: persistent mapping failed, buffer streaming falls back to glNamedBufferSubData");
			m_mapped = false;
			glDeleteBuffers(1, &Slot.buffer);
			glCreateBuffers(1, &Slot.buffer);
		}
	}
	if (!m_mapped)
	{
		glNamedBufferStorage(Slot.buffer, Size, nullptr, GL_DYNAMIC_STORAGE_BIT);
	}
	if (!m_header.empty())
	{
		if (Slot.data != nullptr)
			std::memcpy(Slot.data, m_header.data(), m_header.size());
		else
			glNamedBufferSubData(Slot.buffer, 0, static_cast<GLsizeiptr>(m_header.size()), m_header.data());
	}
}

void gl::frame_stream::release(slot &Slot) const
{
	if (Slot.fence != nullptr)
	{
		glDeleteSync(Slot.fence);
		Slot.fence = nullptr;
	}
	if (Slot.buffer != 0)
	{
		// a mapped buffer is unmapped by its deletion. draws issued before which read it keep its storage until they are done
		glDeleteBuffers(1, &Slot.buffer);
		Slot.buffer = 0;
	}
	Slot.data = nullptr;
	Slot.size = 0;
}

void gl::frame_stream::wait(slot &Slot)
{
	if (Slot.fence == nullptr)
		return;

	if (auto result{glClientWaitSync(Slot.fence, 0, 0)}; result == GL_TIMEOUT_EXPIRED)
	{
		++m_waits;
		do
		{
			result = glClientWaitSync(Slot.fence, GL_SYNC_FLUSH_COMMANDS_BIT, 1000000000);
		} while (result == GL_TIMEOUT_EXPIRED);
	}
	glDeleteSync(Slot.fence);
	Slot.fence = nullptr;
}

void gl::frame_stream::next_frame()
{
	if (auto &current{m_slots[m_slot]}; current.data != nullptr)
	{
		// the cpu writes to a mapped buffer behind the back of the driver, the frames take turns by the fences
		if (current.fence != nullptr)
			glDeleteSync(current.fence);
		current.fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
		// the fence may be waited for in another context, whose flush wouldn't send it
		glFlush();
	}
	m_slot = (m_slot + 1) % FRAMES;
	wait(m_slots[m_slot]);
	// the buffers this slot outgrew in its last frame, which the gpu is done with now
	if (auto &retired{m_retired[m_slot]}; !retired.empty())
	{
		glDeleteBuffers(static_cast<GLsizei>(retired.size()), retired.data());
		retired.clear();
	}
	m_fill = m_start;
}

GLintptr gl::frame_stream::push_bytes(std::span<std::byte const> Data)
{
	auto const size{static_cast<GLsizeiptr>(Data.size())};
	auto const offset{reserve(size)};
	if (auto const &current{m_slots[m_slot]}; current.data != nullptr)
		std::memcpy(current.data + offset, Data.data(), Data.size());
	else
		glNamedBufferSubData(current.buffer, offset, size, Data.data());
	return offset;
}

GLintptr gl::frame_stream::reserve(GLsizeiptr Size)
{
	auto *current{&m_slots[m_slot]};
	auto offset{align_up(m_fill, m_alignment)};
	if (offset + Size > current->size)
	{
		auto const needed{m_start + align_up(Size, m_alignment)};
		auto const size{needed > STREAM_SIZE_MAX ? needed : std::min(std::max(needed, 2 * current->size), STREAM_SIZE_MAX)};
		if (size <= current->size)
		{
			// the frame wrote as much as a buffer may hold. what it wrote may still be bound by draws it makes later, so it isn't
			// written over: the rest of the frame goes to another buffer of the same size
			ErrorLog(std::format("Bad buffer: a frame streamed more than {} MiB, another buffer is made for it", STREAM_SIZE_MAX / (1024 * 1024)));
		}
		// a new buffer for the rest of the frame, starting after its header again. the fence of the slot (if any) was waited for
		// when the frame took the slot over, the old buffer is only read by this frame, which may still bind it for what it
		// wrote there (a recorded draw drawn later), so it's kept, mapped, until the slot is taken over again
		m_retired[m_slot].push_back(current->buffer);
		current->buffer = 0;
		current->data = nullptr;
		current->size = 0;
		create(*current, size);
		++m_grows;
		offset = m_start;
	}
	m_fill = offset + Size;
	return offset;
}

gl::stream_ubo::stream_ubo(GLsizeiptr Blocksize, GLuint Index, bool Streamed) : m_index(Index), m_blocksize(Blocksize)
{
	if (!Streamed)
	{
		m_plain = std::make_unique<ubo>(static_cast<size_t>(Blocksize), static_cast<int>(Index), GL_STREAM_DRAW);
		return;
	}
	GLint alignment{256};
	glGetIntegerv(GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT, &alignment);
	// a frame draws some thousands of times; the buffers grow when it draws more
	m_stream = std::make_unique<frame_stream>(align_up(Blocksize, std::max<GLsizeiptr>(alignment, 1)) * 8192, std::max<GLint>(alignment, 1), true);
	m_last.resize(static_cast<std::size_t>(Blocksize));
}

void gl::stream_ubo::update_bytes(std::span<std::byte const> Data)
{
	auto const size{static_cast<GLsizeiptr>(Data.size())};
	++m_updates;
	if (m_plain)
	{
		m_plain->update(Data, 0);
		return;
	}
	m_boundoffset = m_stream->push(Data.data(), size);
	m_boundbuffer = m_stream->buffer();
	m_lastsize = std::min(size, m_blocksize);
	// the block of the frame before is sent from its copy (next_frame())
	if (auto const last{std::as_bytes(std::span{m_last})}; Data.data() != last.data())
		std::memcpy(m_last.data(), Data.data(), static_cast<std::size_t>(m_lastsize));
	// the plural form leaves the general GL_UNIFORM_BUFFER binding alone, which the binding tracker of gl::buffer relies on
	glBindBuffersRange(GL_UNIFORM_BUFFER, m_index, 1, &m_boundbuffer, &m_boundoffset, &size);
}

void gl::stream_ubo::bind_uniform() const
{
	if (m_plain)
	{
		m_plain->bind_uniform();
		return;
	}
	if (m_boundbuffer == 0)
		return;
	GLsizeiptr const size{m_lastsize};
	glBindBuffersRange(GL_UNIFORM_BUFFER, m_index, 1, &m_boundbuffer, &m_boundoffset, &size);
}

void gl::stream_ubo::next_frame()
{
	m_updates = 0;
	if (m_plain)
		return;
	m_stream->next_frame();
	if (m_lastsize > 0)
	{
		update(m_last.data(), m_lastsize);
		m_updates = 0;
	}
}
