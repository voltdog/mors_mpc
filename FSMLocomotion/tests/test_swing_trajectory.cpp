#include "SwingTrajectoryGenerator.hpp"

#include <cmath>
#include <stdexcept>

namespace {
void check_near(double actual, double expected) {
    if (!(std::abs(actual - expected) < 1e-9))
        throw std::runtime_error("Unexpected swing trajectory value");
}

void check_swing(double rise, std::optional<double> distance, double expected) {
    constexpr double duration = 0.25;
    SwingTrajectoryGenerator generator(500.0, rise, distance);
    generator.set_parameters(duration, -0.4);
    using Points = std::vector<std::array<double, 3>>;
    Points start(4, {0.1, 0.2, 0.0}), finish(4, {0.3, 0.1, 0.02});
    Points apex(4, {0.0, 0.0, 0.08});
    apex[1] = {0.01, 0.02, 0.08};
    generator.set_points(start, apex, finish, Points(4));
    auto sample = [&](double phase) {
        return generator.step(std::vector<double>(4, phase * duration),
                              std::vector<int>(4), std::vector<int>(4, SWING));
    };

    const auto [p, v, a] = sample(rise);
    check_near(p[X], 0.1 + 0.2 * expected);
    check_near(p[Y], 0.2 - 0.1 * expected);
    check_near(p[Z], 0.08);
    check_near(p[3 + X] - p[X], 0.01);
    check_near(p[3 + Y] - p[Y], 0.02);
    if (expected > 0.0 && expected < 1.0 && !(v[X] > 0.0))
        throw std::runtime_error("Foot stopped at swing apex");

    for (int i = 0; i <= 500; ++i) {
        const auto [pos, vel, acc] = sample(i / 500.0);
        if (!(vel[X] >= -1e-9 && vel[Y] <= 1e-9))
            throw std::runtime_error("Foot reversed along the step");
        if (i == 0 || i == 500) {
            for (int axis : {X, Y}) {
                check_near(pos[3 + axis], i == 0 ? start[1][axis] : finish[1][axis]);
                check_near(vel[3 + axis], 0.0);
                check_near(acc[3 + axis], 0.0);
            }
        }
    }
}
} // namespace

int main() {
    check_swing(0.43, std::nullopt, 0.3704549158);
    check_swing(0.43, 0.20, 0.20);
    check_swing(0.60, 0.20, 0.20);
    check_swing(0.43, 0.75, 0.75);
    check_swing(0.43, 0.0, 0.0);
    check_swing(0.43, 1.0, 1.0);
}
