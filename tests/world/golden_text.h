#pragma once

#include <string>
#include <string_view>

namespace test {

// a number as the texts have it, to the sixth place; zero has no sign, and one which isn't a number is the same with every compiler
std::string number(double Value);

// compares the text with the one kept in data/<Name>.txt, line by line and word by word: the words and the whole numbers have to be the
// same, the numbers with a fraction may differ in their last digits, as the compilers and their mathematical functions do.
// EU07_WORLD_TESTS_UPDATE=1 writes the kept text anew. with EU07_WORLD_TESTS_DUMP=<folder> the text goes there instead, with all the
// digits of its numbers: two builds of one compiler can be compared byte by byte, before and after a change
void check_golden_text(std::string_view Name, std::string const &Text);

// how many runs of its own numbers a test makes: Kept in the repository, many more to set two builds side by side
int runs(int Kept, int Dumped);
bool dumping();

} // namespace test
