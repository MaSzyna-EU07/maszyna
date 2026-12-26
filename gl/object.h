#pragma once

#include <glad/glad.h>

namespace gl
{
    class object
    {
    private:
        GLuint id = 0;

    public:
        // the name opengl gave the object
        GLuint Handle() const
        {
            return id;
        }

        // where the name is, for the calls which make, delete or bind several objects at once
        GLuint *HandleAddress()
        {
            return &id;
        }

        const GLuint *HandleAddress() const
        {
            return &id;
        }

        object() = default;
        object(const object&) = delete;
        object& operator=(const object&) = delete;
    };
}
