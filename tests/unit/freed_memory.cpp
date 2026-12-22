// the global new and delete of the unit tests, for test::freed_memory_filled. The blocks come from malloc(), as with the default ones; the
// other forms (arrays, nothrow) go through these two by default, the aligned ones are left to the runtime

#include "stdafx.h"
#include "freed_memory.h"

#include <cstddef>
#include <cstdlib>
#include <new>

namespace {

bool &filling() {
	thread_local bool state{false};
	return state;
}

} // namespace

namespace test {

freed_memory_filled::freed_memory_filled() {
	filling() = true;
}

freed_memory_filled::~freed_memory_filled() {
	filling() = false;
}

} // namespace test

void *operator new(std::size_t const Size) {
	while (true) {
		if (auto *block{std::malloc(Size == 0 ? 1 : Size)}; block != nullptr) {
			return block;
		}
		auto const handler{std::get_new_handler()};
		if (handler == nullptr) {
			throw std::bad_alloc();
		}
		handler();
	}
}

void operator delete(void *Block) noexcept { // NOSONAR(cpp:S1265) the sized one is right below
	std::free(Block);
}

// the containers give their memory back with this one
void operator delete(void *Block, std::size_t const Size) noexcept {
	if (Block != nullptr && filling()) {
		// volatile: writes to memory about to be freed are left out otherwise
		auto *bytes{static_cast<unsigned char volatile *>(Block)};
		for (std::size_t index = 0; index < Size; ++index) {
			bytes[index] = 0xDD;
		}
	}
	std::free(Block);
}
