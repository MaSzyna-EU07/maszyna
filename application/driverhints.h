#ifndef DRIVER_HINT_INCL
#define DRIVER_HINT_INCL
#define DRIVER_HINT_DEF(a, b) a,

enum class driver_hint {
    #include "application/driverhints_def.h"
};

#undef DRIVER_HINT_DEF
#endif

#ifdef DRIVER_HINT_CONTENT
#define DRIVER_HINT_DEF(a, b) b,

auto const driver_hints_texts = std::to_array<char const *>(
{
    #include "application/driverhints_def.h"
});

#undef DRIVER_HINT_DEF
#endif
