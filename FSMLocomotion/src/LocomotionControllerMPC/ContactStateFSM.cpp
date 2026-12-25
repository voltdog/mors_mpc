#include "ContactStateFSM.hpp"
#include <cmath>
#include <algorithm>

// Конструктор
ContactStateFSM::ContactStateFSM(double start_td_detecting,
                                 int contact_debounce,
                                 double vz_contact_thresh)
    : start_td_detecting(start_td_detecting),
      contact_debounce_(std::max(1, contact_debounce)),
      vz_contact_thresh_(vz_contact_thresh),
      contact_count_(4, 0) {}

// Метод step
void ContactStateFSM::step(const std::vector<bool>& contact_flag,
                           const std::vector<double>& phi,
                           const std::vector<int>& des_leg_state,
                           const std::vector<double>& foot_vz, std::vector<int>& state)
{
    for (int i = 0; i < 4; ++i) {
        // Считаем такты с контактом подряд. Скорость проверяем только при выходе из SWING.
        if (contact_flag[i])
            contact_count_[i] = std::min(contact_count_[i] + 1, contact_debounce_);
        else
            contact_count_[i] = 0;

        const bool debounced_contact = contact_count_[i] >= contact_debounce_;

        if (state[i] == SWING) {
            const bool confirmed_contact = debounced_contact && std::fabs(foot_vz[i]) < vz_contact_thresh_;
            if (des_leg_state[i] == SWING) {
                if (confirmed_contact && phi[i] > start_td_detecting) {
                    state[i] = EARLY_CONTACT;
                }
            } else if (des_leg_state[i] == STANCE) {
                state[i] = confirmed_contact ? STANCE : LATE_CONTACT;
            }
        } else if (state[i] == STANCE) {
            if (des_leg_state[i] == SWING) {
                contact_count_[i] = 0;
                state[i] = SWING;
            }
        } else if (state[i] == LATE_CONTACT) {
            // Выход по устойчивому сигналу без фильтра по |vz|. В LATE_CONTACT нога уже
            // прошла плановый touchdown, и SwingTrajectoryGenerator продавливает её вниз со
            // скоростью dz_near_ground. Требование "стопа почти неподвижна" здесь образует
            // положительную обратную связь: пока нога не в STANCE, её продолжают опускать,
            // из-за чего |vz| только растёт и условие выхода не выполняется никогда.
            // На повороте это защёлкивается намертво (|omega x r| стопы > порога всё время),
            // нога уходит на 10 см под опору и корпус теряет устойчивость.
            if (debounced_contact) {
                state[i] = STANCE;
            }
        } else if (state[i] == EARLY_CONTACT) {
            if (des_leg_state[i] == STANCE) {
                state[i] = STANCE;
            }
        }
    }
}
