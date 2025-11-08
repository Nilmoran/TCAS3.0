#ifndef TRUTH_MODEL_H
#define TRUTH_MODEL_H

#include "datatypes.h"
#include "configs.h"

// =======================================================
// Global variable for storing true states
// (Accessed by other modules for sensor generation)
// =======================================================
extern TrueState own_aircraft_true;
extern TrueState target_aircrafts_true[MAX_TCAS_TARGETS];


// =======================================================
// TRUTH_MODEL Functions
// =======================================================

/**
 * @brief �������������� �������� ��������� ������������ ��.
 * @param own_true ��������� �� TrueState ������������ ��.
 * @param initial_pos_lla ��������� LLA �������.
 * @param initial_vel_ned ��������� �������� NED.
 * @param initial_att ��������� ����������.
 */
void initialize_own_true_state(TrueState* own_true,
    const LLA initial_pos_lla,
    const NED_Vel initial_vel_ned,
    const Quaternion initial_att);

/**
 * @brief ��������� �������� ��������� ������������ �� ��� ���������� ���� ���������.
 *        ������������ ����� �� �������� ���������� (��������, ����� �� �������).
 * @param own_true ��������� �� TrueState ������������ ��.
 * @param dt ��� �������.
 */
void update_own_true_state(TrueState* own_true, double dt, double current_time);

/**
 * @brief �������������� �������� ��������� ������� ��.
 * @param targets ������ TrueState ��� ������� ��.
 * @param count ���������� ������� ��.
 * @param airport_ref_lla ������� LLA ������� ��������� (��� ���������� �����).
 */
void initialize_target_states(TrueState targets[], int count, const LLA airport_ref_lla);

/**
 * @brief ��������� �������� ��������� ������� �� ��� ���������� ���� ���������.
 *        ������������ �������� �� ������� ����������� (��������, �����, �������).
 * @param targets ������ TrueState ��� ������� ��.
 * @param count ���������� ������� ��.
 * @param dt ��� �������.
 * @param current_time ������� ����� ���������.
 */
void update_target_states(TrueState targets[], int count, double dt, double current_time);


#endif // TRUTH_MODEL_H