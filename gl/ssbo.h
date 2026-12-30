#pragma once

#include <cstddef>
#include <span>
#include <type_traits>

#include "object.h"
#include "utilities/bytes.h"

namespace gl
{
	// shader storage buffer (std430 data, compute shader input and output), on 4.6 core direct state access.
	// the storage is immutable: resize() to a different size replaces the buffer object, drops its contents and
	// leaves it unbound (call bind_base() again).
	// binding goes through glBindBuffersBase, which leaves the general GL_SHADER_STORAGE_BUFFER binding point
	// alone, so the binding tracker of gl::buffer stays valid
	class ssbo : public object
	{
	  public:
		// size in bytes, > 0. index is the binding point used by the shaders: layout(std430, binding = index)
		ssbo(GLsizeiptr size, GLuint index);
		~ssbo();

		void bind_base() const;
		// the same buffer at another point as well, for a block which sees its data as another type
		void bind_base(GLuint Index) const;
		// the same buffer as the uniform block of Index, for data a compute pass writes and the shading reads uniformly
		// (std140 and std430 lay it out alike, e.g. vec4 arrays). glBindBuffersBase, like bind_base()
		void bind_uniform(GLuint Index) const;
		void resize(GLsizeiptr size);
		GLsizeiptr size() const
		{
			return m_size;
		}

		// size: in bytes, it may be less than the size of what data points to
		template <typename T> void update(const T *data, GLintptr offset, GLsizeiptr size) const
		{
			update_bytes(bytes_of(data, static_cast<std::size_t>(size)), offset);
		}
		template <typename T> void update(const T &data, GLintptr offset = 0)
		{
			static_assert(std::is_trivially_copyable_v<T>, "ssbo data must be trivially copyable");
			update(&data, offset, sizeof(data));
		}
		// synchronous read back, waits for the gpu; for debug data, not for per-frame use
		template <typename T> void download(T *data, GLintptr offset, GLsizeiptr size) const
		{
			download_bytes(writable_bytes_of(data, static_cast<std::size_t>(size)), offset);
		}

	  private:
		void update_bytes(std::span<std::byte const> data, GLintptr offset) const;
		void download_bytes(std::span<std::byte> data, GLintptr offset) const;
		void create(GLsizeiptr size);

		GLuint m_index;
		GLsizeiptr m_size = 0;
	};

	// makes writes done by shaders (compute dispatches, storage buffer stores) visible to the operations named
	// by barriers, e.g. GL_SHADER_STORAGE_BARRIER_BIT before a draw that reads what a dispatch wrote
	void memory_barrier(GLbitfield barriers);
} // namespace gl
