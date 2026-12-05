/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a cache which an object keeps for the users which see it as const, held through a pointer the way a pimpl is: the constness
// of the owner stops at the pointer, so the cache doesn't have to be a mutable member. it guards nothing, the owner says at the
// member what does (or that only one thread ever gets to it).
// it isn't copied (nothing copies the owners). a move takes the cache along and leaves the source without one, fit only to be
// destroyed or assigned to

#pragma once

#include <memory>

template <typename Type_>
class detached_cache {
public:
	detached_cache() : m_cache(std::make_unique<Type_>()) {}
	detached_cache(detached_cache const &) = delete;
	detached_cache(detached_cache &&) noexcept = default;
	detached_cache &operator=(detached_cache const &) = delete;
	detached_cache &operator=(detached_cache &&) noexcept = default;
	~detached_cache() = default;

	Type_ *operator->() const { return m_cache.get(); }
	Type_ &operator*() const { return *m_cache; }

private:
	std::unique_ptr<Type_> m_cache;
};
