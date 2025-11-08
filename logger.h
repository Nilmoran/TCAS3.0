#ifndef LOGGER_H
#define LOGGER_H

#include <stdio.h> // ��� FILE*
#include "datatypes.h"

// =======================================================
// LOGGER Functions
// =======================================================

/**
 * @brief ��������� ���� ��� ������ ����� ���������.
 * @param filename ��� ����� ��� ������.
 * @return 1 � ������ ������, 0 � ������ ������.
 */
int open_log_file(const char* filename);

/**
 * @brief ���������� ������ ��������� � ���-����.
 * @param header_string ������ ��������� (��������, "Time,Lat,Lon,Alt").
 */
void log_file_header(const char* header_string);

/**
 * @brief ���������� ������� ������ ��������� � ���-����.
 * @param current_time ������� ����� ���������.
 * @param own_true_state �������� ��������� ������������ ��.
 * @param ekf_state_error_no_tcas ������ ������ ��������� EKF ��� �������� ��� TCAS.
 * @param ekf_state_error_with_tcas ������ ������ ��������� EKF ��� �������� � TCAS.
 * @param ekf_reference_state ����������� ���������, ������������ �������� ����������� ������.
 */
void log_data(double current_time,
    const TrueState* own_true_state,
    const EKF_StateVector ekf_state_error_no_tcas,
    const TrueState* ekf_reference_state_no_tcas,
    const EKF_StateVector ekf_state_error_with_tcas,
    const TrueState* ekf_reference_state_with_tcas);

/**
 * @brief ��������� ���-����.
 */
void close_log_file();

#endif // LOGGER_H