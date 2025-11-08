#ifndef SENSOR_MODELS_H
#define SENSOR_MODELS_H

#include "datatypes.h"
#include "configs.h"

// =======================================================
// SENSOR_MODELS Functions
// =======================================================

/**
 * @brief ���������� ��������������� ��������� IMU (����������� � ������� ��������)
 *        ��� ������������ ��. �������� ��� � �������� ����������/��������������.
 * @param true_state_own �������� ��������� ������������ �� (��� ��������� ��������� IMU ���������).
 * @param ins_out ��������� �� ��������� ��� ������ ��������������� ��������� ���.
 */
void generate_ins_meas(const TrueState* true_state_own, INS_Measurement* ins_out);

/**
 * @brief ���������� ��������������� ��������� GNSS (������� � ��������) ��� ������������ ��.
 *        �������� ���. ���������� ���������� � ����� ������� GNSS.
 * @param true_state_own �������� ��������� ������������ ��.
 * @param gnss_out ��������� �� ��������� ��� ������ ��������������� ��������� GNSS.
 * @param current_time ������� ����� ��������� ��� ��������� ����������.
 */
void generate_gnss_meas(const TrueState* true_state_own, GNSS_Measurement* gnss_out, double current_time);

/**
 * @brief ���������� ��������������� ��������� ���������������� ���������� ��� ������������ ��.
 *        �������� ���.
 * @param true_state_own �������� ��������� ������������ ��.
 * @param baro_out ��������� �� ��������� ��� ������ ��������������� ��������� ��������������.
 */
void generate_baro_meas(const TrueState* true_state_own, Baro_Measurement* baro_out);

/**
 * @brief ���������� ��������������� ��������� TCAS ��� ������������ �� �� ��������� � ������� ��.
 *        �������� ��� � ���������, ������, ������������� ������.
 *        ����� �������� "��������" ���������� �������� �� (�������� ADS-B).
 * @param true_state_own �������� ��������� ������������ ��.
 * @param targets_true ������ �������� ��������� ������� ��.
 * @param num_targets ���������� ������� ��.
 * @param tcas_out_array ������ ��� ������ ��������������� ��������� TCAS ��� ������ ����.
 */
void generate_tcas_meas(const TrueState* true_state_own,
    const TrueState targets_true[],
    int num_targets,
    TCAS_TargetMeasurement tcas_out_array[]);

#endif // SENSOR_MODELS_H