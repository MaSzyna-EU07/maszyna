/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <concepts>
#include <memory>
#include <type_traits>

// a reference to a callable object (a lambda, a std::function), for the parameters of functions which only call it before they
// return: the object isn't copied and no memory is taken for it, as std::function may do. (std::function_ref of C++26)
// it doesn't keep the object: a variable or a member of this type made from a temporary lambda is left with nothing to call, so
// what has to be kept is a std::function. objects called as const only: a mutable lambda would change the caller's own state
// the arguments are passed on with a cast, which is what std::forward does: their types come from the signature, not from the call,
// so they are no forwarding references, the only ones std::forward is meant for
template <typename Signature_> class function_ref;

template <typename Result_, typename... Args_> class function_ref<Result_(Args_...)>
{
  public:
	// from the callable straight, as std::function: the argument of a call is written as a lambda
	template <typename Function_>
	    requires(false == std::same_as<Function_, function_ref> && std::is_object_v<Function_> && std::is_invocable_r_v<Result_, Function_ const &, Args_...>)
	function_ref(Function_ const &Function) noexcept
	    : m_object{std::addressof(Function)}, m_call{[](void const *Object, Args_... Args) -> Result_ { return (*static_cast<Function_ const *>(Object))(static_cast<Args_ &&>(Args)...); }}
	{
	}

	Result_ operator()(Args_... Args) const
	{
		return m_call(m_object, static_cast<Args_ &&>(Args)...);
	}

  private:
	void const *m_object;
	Result_ (*m_call)(void const *, Args_...);
};
