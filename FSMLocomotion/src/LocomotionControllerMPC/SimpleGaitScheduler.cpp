#include "SimpleGaitScheduler.hpp"
#include <algorithm>
#include <cmath>

SimpleGaitScheduler::SimpleGaitScheduler()
{
    t_offset = 0.0;
    t_start = 0.0;
    pre_leg_state = {STANCE, STANCE, STANCE, STANCE};
    pre_phi = 0.0;
    this->phase_init_ = {STANCE, STANCE, STANCE, STANCE};
    num_legs_ = static_cast<int>(phase_init_.size());
    mpc_leg_state_ = phase_init_;
}

SimpleGaitScheduler::SimpleGaitScheduler(double dt)
{
    t_offset = 0.0;
    t_start = 0.0;
    pre_leg_state = {STANCE, STANCE, STANCE, STANCE};
    pre_phi = 0.0;

    this->dt = dt;
    this->phase_init_ = {STANCE, STANCE, STANCE, STANCE};
    num_legs_ = static_cast<int>(phase_init_.size());
    mpc_leg_state_ = phase_init_;
}

void SimpleGaitScheduler::set_timestep(double dt)
{
    this->dt = dt;
}

void SimpleGaitScheduler::set_gait_params(double T_st,
    double T_sw,
    const std::vector<double>& phase_offsets,
    const std::vector<int>& phase_init)
{
    this->T_st_ = T_st;
    this->T_sw_ = T_sw;
    this->phase_offsets_ = phase_offsets;

    num_legs_ = static_cast<int>(phase_offsets.size());
    full_cycle_period_ = T_st_ + T_sw_;
    duty_factor_ = T_st_ / full_cycle_period_;
    stride_freq = 1.0 / full_cycle_period_;
}
void SimpleGaitScheduler::reset()
{
    phase_ = {};
    wait_since_.reset();
    landed_at_.reset();
    pre_standing = true;
    normalized_phase_.assign(num_legs_, 0.0);
    desired_leg_state_ = phase_init_;
}

void SimpleGaitScheduler::reset_mpc_table()
{
    mpc_leg_state_ = phase_init_;
}

void SimpleGaitScheduler::step(bool standing, std::vector<int>& leg_state, std::vector<double>& leg_phase)
{
    if (pre_standing && !standing) phase_ = {};
    pre_phi = phase_.phi;
    phase_.phi = std::fmod(pre_phi + stride_freq * dt, 1.0);

    for (int leg = 0; leg < num_legs_; ++leg) {
        const double nominal = std::fmod(phase_.phi + phase_offsets_[leg], 1.0);
        auto& advance = phase_.swing_advance[leg];
        if (nominal < duty_factor_) advance = 0.0;
        const double local = nominal + advance;
        if (local < duty_factor_ || local >= 1.0) {
            desired_leg_state_[leg] = STANCE;
            if (!standing) normalized_phase_[leg] = std::fmod(local, 1.0) / duty_factor_;
        } else {
            if (!standing) desired_leg_state_[leg] = SWING;
            normalized_phase_[leg] = (local - duty_factor_) / (1.0 - duty_factor_);
        }
        leg_state[leg] = desired_leg_state_[leg];
        leg_phase[leg] = normalized_phase_[leg];
    }
    pre_standing = standing;
}

bool SimpleGaitScheduler::guard_liftoff(double now_s, double timeout_s, double load_time_s,
                                        const std::vector<bool>& active, const std::vector<int>& previous,
                                        std::vector<int>& state, std::vector<double>& leg_phase)
{
    bool late = false, liftoff = false;
    for (int leg = 0; leg < num_legs_; ++leg) {
        if (!active[leg]) continue;
        late |= state[leg] == LATE_CONTACT;
        liftoff |= previous[leg] == STANCE && state[leg] == SWING;
    }

    phase_.resume_delay_s = 0.0;
    if (late) landed_at_.reset();
    if (!pre_standing && late && liftoff && !wait_since_) wait_since_ = now_s;
    if (wait_since_ && !late) {
        // Даём MPC один период на перераспределение нагрузки перед отрывом.
        if (!landed_at_) landed_at_ = now_s;
        phase_.resume_delay_s = std::max(0.0, *landed_at_ + load_time_s - now_s);
    }
    if (pre_standing || (!late && phase_.resume_delay_s == 0.0)) {
        wait_since_.reset();
        landed_at_.reset();
        phase_.resume_delay_s = 0.0;
    }
    if (!wait_since_) return false;

    phase_.phi = pre_phi;
    for (int leg = 0; leg < num_legs_; ++leg) {
        if (previous[leg] == STANCE && state[leg] == SWING) {
            state[leg] = desired_leg_state_[leg] = STANCE;
            leg_phase[leg] = normalized_phase_[leg] = 1.0;
        } else if (desired_leg_state_[leg] == SWING) {
            // Пока общая фаза стоит, уже начатый перенос доходит до касания.
            phase_.swing_advance[leg] += stride_freq * dt;
        }
    }
    return landed_at_.value_or(now_s) - *wait_since_ >= timeout_s;
}

void SimpleGaitScheduler::setMpcParams(double dt_mpc, int n_horizon)
{
    this->dt_mpc_ = dt_mpc;
    this->n_horizon_ = n_horizon;
}

void SimpleGaitScheduler::getMpcTable(Phase phase, bool standing, const std::vector<int>& current_leg_state,
                                      const vector<bool>& active_legs, vector<int>& gait_table)
{
    if (static_cast<int>(gait_table.size()) != num_legs_ * n_horizon_) {
        gait_table.resize(num_legs_ * n_horizon_);
    }

    // Пока контакт не подтверждён, на всём горизонте разрешены только
    // завершение текущих переносов и опора на уже поставленные ноги.
    bool prevent_liftoff = standing;
    for (int leg = 0; leg < num_legs_; ++leg) {
        if (active_legs[leg] && current_leg_state[leg] == LATE_CONTACT) prevent_liftoff = true;
        mpc_leg_state_[leg] = current_leg_state[leg] == SWING ? SWING : STANCE;
    }
    for (int i = 0; i < n_horizon_; ++i) {
        const double elapsed = (i + 1) * dt_mpc_;
        const double progress = std::max(0.0, elapsed - phase.resume_delay_s);
        const double phi = phase.phi + stride_freq * progress;
        for (int leg = 0; leg < num_legs_; ++leg) {
            int& contact = gait_table[i * num_legs_ + leg];
            if (!active_legs[leg] || current_leg_state[leg] == LATE_CONTACT) {
                contact = SWING;
                continue;
            }
            // Уже поднятая нога продолжает перенос и при передаче нагрузки.
            const double extra = current_leg_state[leg] == SWING ? elapsed - progress : 0.0;
            const double nominal = std::fmod(phi + phase_offsets_[leg] + stride_freq * extra, 1.0);
            if (nominal < duty_factor_) phase.swing_advance[leg] = 0.0;
            const bool stance = nominal < duty_factor_ || nominal + phase.swing_advance[leg] >= 1.0;
            if (stance || current_leg_state[leg] == EARLY_CONTACT) mpc_leg_state_[leg] = STANCE;
            else if (!prevent_liftoff && progress > 0.0) mpc_leg_state_[leg] = SWING;
            contact = mpc_leg_state_[leg];
        }
    }
}
