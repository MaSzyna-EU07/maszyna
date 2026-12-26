#pragma once

namespace gl
{
    template <typename T>
    class bindable
    {
    protected:
		thread_local static bindable<T>* active;

    public:
        bindable() = default;
        // the object opengl has bound is known by its address, so a copy would be another one
        bindable(bindable const &) = delete;
        bindable &operator=(bindable const &) = delete;
        ~bindable()
        {
            // deleting an object leaves its address free for the next one, which must not be taken for the bound one
            if (active == this)
                active = nullptr;
        }

        void bind()
        {
            if (active == this)
                return;
            active = this;
            T::bind(static_cast<T*>(active)->Handle());
        }
        static void unbind()
        {
            active = nullptr;
            T::bind(0);
        }
    };

	template <typename T> thread_local bindable<T>* bindable<T>::active;
}
