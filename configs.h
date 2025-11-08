#ifndef CONFIGS_H
#define CONFIGS_H

#include <math.h> // ��� M_PI

// ����� ��������� ���������
#define SIM_DT          0.1     // ��� ��������� � ��������
#define SIM_DURATION    900.0   // ����� ������������ ��������� � �������� (15 �����)
#define MAX_TCAS_TARGETS 20     // ������������ ���������� ������� �� ��� TCAS (������������ ��������� ��������)
#define EARTH_RADIUS_AVG 6371000.0 // ������� ������ ����� � ������
#define OMEGA_EARTH      7.292115e-5 // ������� �������� �������� ����� (���/�)
#define G_ACCEL         9.80665 // ��������� ���������� ������� (�/�^2)

// ��������� ����� �������� (��������� ��������, ��������� � ���������)
#define INS_ACCEL_NOISE  0.01   // ��� �������������� ��� (�/�^2/sqrt(Hz))
#define INS_GYRO_NOISE   0.0001 // ��� ���������� ��� (���/�/sqrt(Hz))
#define GNSS_POS_NOISE   5.0    // ��� ����������� ������ ��� (�����)
#define GNSS_VEL_NOISE   0.5    // ��� ���������� ������ ��� (�/�)
#define BARO_ALT_NOISE   10.0   // ��� ���������������� ���������� (�����)
#define TCAS_RANGE_NOISE 5.0    // ��� ��������� TCAS (�����) — ��������� ��� ���������� ��������
#define TCAS_AZIMUTH_NOISE (1.0 * (M_PI/180.0)) // ��� ������� TCAS (�������, 1 �������)
#define TCAS_REL_ALT_NOISE 10.0 // ��� ������������� ������ TCAS (�����)

// ��������� �������� ���������� ���
#define GNSS_DEGRADE_START_TIME 300.0 // ����� ������ ���������� ���
#define GNSS_DEGRADE_END_TIME   600.0 // ����� ��������� ���������� ���
#define GNSS_DEGRADE_FACTOR     10.0  // ��������� ���� ��� �� ���� ����������� �� ����� ����������
#define GNSS_OUTAGE_START_TIME  400.0 // ����� ������� ������ ���
#define GNSS_OUTAGE_DURATION    60.0  // ������������ ������ ���

// ������� �������� ��������� EKF � ������ ����������
// ��������� ������ ��������� EKF: [ Lat_err, Lon_err, Alt_err, Vx_err, Vy_err, Vz_err, phi_err, theta_err, psi_err, gyro_bias_x, gyro_bias_y, gyro_bias_z, accel_bias_x, accel_bias_y, accel_bias_z ]
#define EKF_STATE_DIM   15 // ����������� ������� ��������� EKF

// ������������ ����������� �������� ��������� ��� ������������ ���������� ��������
#define MEAS_DIM_GNSS   6
#define MEAS_DIM_BARO   1
#define MEAS_DIM_TCAS   3
#define MATRIX_MAX_DIM EKF_STATE_DIM // ������ ���� EKF_STATE_DIM

// COV_MATRIX_DIM ������ ���� ��������� �����, �� DATATYPES.H, ���� �� ��� ������������
#define COV_MATRIX_DIM EKF_STATE_DIM // !!! ��� ������� �������� !!!

#endif