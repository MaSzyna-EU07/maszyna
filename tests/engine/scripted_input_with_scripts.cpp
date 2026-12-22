// application/scriptedinput.cpp the way the builds with the self-tests have it (WITH_EDITOR_SELFTESTS), which read their scripts:
// the others, those of the continuous integration among them, would never get to the steps of a script

#undef WITH_EDITOR_SELFTESTS // NOSONAR(cpp:S959) the macro comes from the command line of the build; see above
#define WITH_EDITOR_SELFTESTS 1
#include "application/scriptedinput.cpp" // NOSONAR(cpp:S5536) see above
