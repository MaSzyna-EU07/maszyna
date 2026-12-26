#pragma once

#include <string>
#include <string_view>

namespace test {

// a number as the texts have it: to the sixth place, or whole with the texts dumped; zero has no sign
std::string number(double Value);

// compares the Text with the one kept in data/<Name>.txt: the words have to be the same, and the numbers with a fraction may differ in
// their last digits, as the compilers and their mathematical functions do. with EU07_ENGINE_TESTS_KEEP=<folder> the texts are written
// there instead, with all the digits of the numbers and of many more runs: those of two builds of one compiler, before and after a
// change of the code, are compared byte by byte. with the folder data/ itself given as "data" they are the texts to keep
void checkKept(std::string_view Name, std::string const &Text);
bool dumping();
// how many runs of its random numbers a test makes: as many as its kept text has, or many more to set two builds side by side
int runs(int Kept, int Dumped);

} // namespace test
