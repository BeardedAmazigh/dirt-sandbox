// Tracy instrumentation where the profiler is built in (the Windows app), nothing elsewhere.
#pragma once
#if defined(DIRT_HAS_TRACY)
#include <tracy/Tracy.hpp>
#else
#define ZoneScoped
#define ZoneScopedN(name)
#define FrameMark
#endif
