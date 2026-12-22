// application/scriptedinput.cpp the way the builds with the self-tests have it (WITH_EDITOR_SELFTESTS), which read their scripts:
// the others, those of the continuous integration among them, would never get to the steps of a script

#undef WITH_EDITOR_SELFTESTS
#define WITH_EDITOR_SELFTESTS 1
#include "application/scriptedinput.cpp" // NOSONAR(cpp:S5536) see above
