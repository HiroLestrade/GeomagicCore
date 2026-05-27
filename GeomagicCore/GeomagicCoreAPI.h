#pragma once

#ifdef GEOMAGICCORE_EXPORTS
#   define GEOMAGICCORE_API __declspec(dllexport)
#else
#   define GEOMAGICCORE_API __declspec(dllimport)
#endif
