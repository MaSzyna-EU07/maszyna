#pragma once

namespace test {

// while it's alive, a block of memory this thread gives back is filled with 0xDD first. what is read from it afterwards by mistake is then
// wrong every time (a string too long, a number of 1e144), not only when something else has been put there in the meantime
class freed_memory_filled {
  public:
	freed_memory_filled();
	~freed_memory_filled();
	freed_memory_filled(freed_memory_filled const &) = delete;
	freed_memory_filled &operator=(freed_memory_filled const &) = delete;
};

} // namespace test
