#include "ContactStateFSM.hpp"
#include "SimpleGaitScheduler.hpp"
#include "SwingTrajectoryGenerator.hpp"

#include <cmath>
#include <stdexcept>

namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Gait {
    static constexpr double dt = 0.002;
    SimpleGaitScheduler scheduler{dt}, mpc;
    ContactStateFSM contacts{0.55};
    std::vector<int> state = std::vector<int>(4, STANCE), scheduled = state, table;
    std::vector<bool> active = std::vector<bool>(4, true), touch = std::vector<bool>(4, false);
    std::vector<double> phase = std::vector<double>(4), vz = phase;
    int tick = 0;

    explicit Gait(double stance = 0.3, std::vector<double> offsets = {0, 0.5, 0.5, 0}) {
        for (auto* s : {&scheduler, &mpc}) {
            s->set_gait_params(stance, 0.2, offsets, state);
            s->reset();
        }
        mpc.setMpcParams(0.01, 16);
    }

    bool step(bool stop = false) {
        const auto previous = state;
        scheduler.step(stop, scheduled, phase);
        contacts.step(touch, phase, scheduled, vz, state);
        const bool timeout = scheduler.guard_liftoff(++tick * dt, 0.1, 0.01, active, previous, state, phase);
        mpc.getMpcTable(scheduler.phase(), stop, state, active, table);
        return timeout;
    }

    void until_late() {
        touch[R2] = true;
        while (state[L1] != LATE_CONTACT && tick < 200) step();
        check(state[L1] == LATE_CONTACT, "Missing late touchdown");
    }
};

void check_trot() {
    Gait gait;
    gait.until_late();
    const int touchdown = gait.tick;
    while (gait.phase[R1] != 1.0 && gait.tick < 200) {
        check(!gait.step(), "Timeout before liftoff");
        check(gait.state[R1] == STANCE && gait.state[L2] == STANCE, "Early liftoff");
    }
    check(std::abs((gait.tick - touchdown) * gait.dt - 0.05) <= gait.dt, "Lost stance overlap");
    const double held = gait.scheduler.phase().phi;
    for (int i = 1; i <= 100; ++i) {
        const bool timeout = gait.step();
        if (i < 50) check(!timeout, "Early timeout");
        if (i > 50) check(timeout, "Timeout not latched");
        check(gait.scheduler.phase().phi == held, "Phase drift while waiting");
        for (int k = 0; k < 16; ++k)
            for (int leg = 0; leg < 4; ++leg)
                check(gait.table[4*k+leg] == (leg == L1 ? SWING : STANCE), "Wrong delayed MPC contact");
    }
    gait.touch[L1] = true;
    gait.step();
    check(gait.state[L1] == STANCE && gait.state[R1] == STANCE, "Missing load transfer");
    for (int i = 0; i < 7; ++i) gait.step();
    check(gait.state[R1] == SWING && gait.state[L2] == SWING, "Trot did not resume");
    check(gait.phase[R1] < 0.05 && gait.table[R1] == SWING, "Skipped start of swing");
}

void check_other_contacts() {
    Gait brief;
    brief.until_late();
    brief.touch[L1] = true;
    while (brief.tick < 151) brief.step();
    check(brief.state[R1] == SWING, "Brief late contact delayed next swing");

    Gait inactive;
    inactive.active[L1] = false;
    inactive.until_late();
    while (inactive.tick < 151) inactive.step();
    check(inactive.state[R1] == SWING && inactive.table[L1] == SWING, "Inactive leg blocked gait");

    Gait simultaneous(0.2);
    simultaneous.until_late();
    check(simultaneous.state[R1] == STANCE, "Simultaneous touchdown and liftoff slipped through");
    simultaneous.touch[L1] = true;
    simultaneous.step();
    for (int leg = 0; leg < 4; ++leg)
        check(simultaneous.table[leg] == STANCE, "Lost contact during transfer");

    Gait pair;
    while (pair.tick < 160) pair.step();
    pair.touch[L1] = true;
    for (int i = 0; i < 60; ++i) pair.step();
    check(pair.state[R2] == LATE_CONTACT && pair.state[R1] == STANCE, "Second late leg ignored");
    pair.touch[R2] = true;
    for (int i = 0; i < 20; ++i) check(!pair.step(true), "Stop kept timeout latched");
    check(pair.state == std::vector<int>(4, STANCE), "Stop started a new swing");
}

void check_overlapping_swings() {
    // L1 приземляется в 0.25 с, R2 в 0.40 с. Отрыв R1 в 0.30 с задерживается.
    Gait gait(0.3, {0, 0.5, 0.2, 0});
    while (gait.tick < 175) gait.step();
    check(gait.state[R1] == STANCE && gait.state[R2] == SWING, "Overlapping swing interrupted");
    check(std::abs(gait.phase[R2] - 0.75) < 0.02, "Swing stopped progressing");
    check(gait.table[R2] == SWING && gait.table[6*4+R2] == STANCE, "MPC lost pending touchdown");
    while (gait.tick < 210) gait.step();
    check(gait.state[R2] == LATE_CONTACT, "Existing swing never finished");
}
void check_search_depth() {
    SwingTrajectoryGenerator swing(500.0, 0.6, std::nullopt, 0.08);
    swing.set_parameters(0.2, -0.37);
    std::vector<double> time(4, 0.198);
    std::vector<int> count(4), state(4, STANCE);
    std::vector<std::array<double, 3>> points(4, {0.1, 0.2, 0.03});
    swing.set_points(points, points, points, points);
    for (int cycle = 0; cycle < 2; ++cycle) {
        state[L1] = SWING;
        const auto start = std::get<0>(swing.step(time, count, state))[3*L1+Z];
        state[L1] = LATE_CONTACT;
        for (int i = 1; i <= 300; ++i) {
            const auto [p, v, a] = swing.step(time, count, state);
            const double depth = std::min(0.08, i * 0.002 * 0.37);
            check(std::abs(start - p[3*L1+Z] - depth) < 1e-10, "Wrong search depth");
            if (depth == 0.08)
                for (int j = 3*L1; j < 3*L1+3; ++j)
                    check(v[j] == 0.0 && a[j] == 0.0, "Foot moving at depth limit");
        }
    }
}
} // namespace

int main() {
    check_trot();
    check_other_contacts();
    check_overlapping_swings();
    check_search_depth();
}
