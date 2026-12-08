#include "orvd/control/vtt_ea_reference_path.h"

#include <array>
#include <cmath>
#include <cstdio>

int main() {
    using orvd::control::VttEaReferencePath;
    // Straight corridor, left-positive coordinates. Each body needs 1.325 m plus 0.3 m clearance.
    const orvd::control::VttEaRoadTask road{
        -40., 130., -5.8, 2.2, 13.700000000000001, 0.7, 0.3, 30.720348197973784, -4.15, 4.3,
        1.3, 0.3, 0.1};
    const VttEaReferencePath path(road, 8.8, 2.65, 5.3);
    const std::array<double, 4> offsets{0., -1.55, -1.55, 0.};
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        if (std::abs(path.offsets_meters()[i] - offsets[i]) > 1e-13) {
            std::fprintf(stderr, "incorrect corridor centre at knot %zu\n", i);
            return 1;
        }
    }

    // With a 6 m/s start, the first and last samples span the start of the
    // quintic transition. Values from the original arc-length not-a-knot spline.
    std::array<double, 18> state{};
    state[9] = 6.;
    const auto preview = path.Preview(state, 5.3, 30, 0.01);
    if (std::abs(preview.front()[0] + 1.3890716052417724e-6) > 1e-13 ||
        std::abs(preview.back()[0] + 0.030385638356084856) > 1e-13 ||
        std::abs(preview.back()[1] + 0.005733170719921965) > 1e-13 ||
        preview.back()[2] != 0. || preview.back()[3] != 0.) {
        std::fprintf(stderr, "spline position or chord heading differs on entry\n");
        return 1;
    }

    // Entire train on the far straight. In the frozen lead frame, each 1 m
    // forward step projects to -sin(psi); the 0.5 m offset projects to -0.5 cos(psi).
    state[0] = 150.;
    state[1] = 0.5;
    state[2] = 0.2;
    state[5] = -0.1;
    state[8] = 0.1;
    state[9] = 10.;
    const auto straight = path.Preview(state, 5.3, 1, 0.1).front();
    const std::array<double, 4> expected{-std::sin(0.2) - 0.5 * std::cos(0.2), -0.2, 0.1, -0.1};
    for (std::size_t i = 0; i < expected.size(); ++i) {
        if (std::abs(straight[i] - expected[i]) > 1e-13) {
            std::fprintf(stderr, "incorrect frozen-frame target %zu\n", i);
            return 1;
        }
    }
    return 0;
}
