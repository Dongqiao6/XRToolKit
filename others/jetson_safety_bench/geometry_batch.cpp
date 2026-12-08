// Array dispatch for the original convex_distance kernel and its C ABI.
#include <cstdint>

#if defined(_WIN32)
#define GEOMETRY_EXPORT extern "C" __declspec(dllexport)
#else
#define GEOMETRY_EXPORT extern "C" __attribute__((visibility("default")))
#endif

extern "C" int convex_distance(const double*, int, const double*, int, double*);

GEOMETRY_EXPORT void benchmark_distance_batch(
    const double* points, const std::int64_t* offsets, const std::int32_t* pairs,
    int count, double* results, std::int32_t* status) {
    for (int i = 0; i < count; ++i) {
        const int a = pairs[2 * i];
        const int b = pairs[2 * i + 1];
        status[i] = convex_distance(points + 3 * offsets[a], int(offsets[a + 1] - offsets[a]),
                                    points + 3 * offsets[b], int(offsets[b + 1] - offsets[b]),
                                    results + 7 * i);
    }
}
