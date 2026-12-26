#pragma once

#include "object.h"
#include "bindable.h"
#include "buffer.h"

namespace gl
{
    class vao : private object, public bindable<vao>
    {
		struct attrib_params {
			// TBD: should be shared_ptr? (when buffer is destroyed by owner VAO could still potentially exist)
			gl::buffer &buffer;

			int attrib;
			int size;
			int type;
			int stride;
			int offset;
			bool normalized;
		};
		buffer *ebo = nullptr;

		std::vector<attrib_params> params;

    public:
		vao();
		~vao();

		// Normalized: integers read as floats of -1..1 (signed) or 0..1 (unsigned)
		void setup_attrib(buffer &buffer, int attrib, int size, int type, int stride, int offset, bool normalized = false);
		void setup_ebo(buffer &ebo);

		void bind();
		static void unbind();

		static bool use_vao;
    };
}
