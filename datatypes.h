#ifndef DATATYPES_H
#define DATATYPES_H

#include "configs.h" // ������ configs.h �������������� ���������� COV_MATRIX_DIM

// 3D �������
typedef struct { double x, y, z; } Vec3;
// ����������� ��� ��������
typedef struct { double w, x, y, z; } Quaternion;

// ������������� ���������� (������, ������� � ��������, ������ � ������)
typedef struct { double lat_rad, lon_rad, alt_m; } LLA;
// �������� � ������� NED (�����, ������, ����)
typedef struct { double vn_mps, ve_mps, vd_mps; } NED_Vel;
// ��������� IMU � ��������� ������� ���������
typedef struct { Vec3 accel_body, gyro_body; } IMU_Data;

// "��������" ��������� �� (��� ��������� ������)
typedef struct {
    LLA lla;            // �������� �������
    NED_Vel vel_ned;    // �������� ��������
    Quaternion attitude;// �������� ����������
    IMU_Data imu_ideal; // ��������� ��������� IMU, ���������� �� ��������
} TrueState;

// ��������������� ��������� ��������
typedef struct {
    IMU_Data imu_meas;  // ��������� ��� � ����� � ����������
} INS_Measurement;

typedef struct {
    LLA pos_meas_lla;   // ���������� ������� ���
    NED_Vel vel_meas_ned;// ���������� �������� ���
    int is_valid;       // 1, ���� ������ ��� �������� � ������������
} GNSS_Measurement;

typedef struct {
    double alt_baro_m;  // ���������� ��������������� ������
} Baro_Measurement;

typedef struct {
    double range_m;     // ���������� ��������� �� ���� TCAS
    double azimuth_rad; // ���������� ������ �� ���� TCAS (������������ ����� ������������ ��)
    double rel_alt_m;   // ���������� ������������� ������ �� ���� TCAS
    int is_valid;       // 1, ���� ���� ���������� � ��������� ��������
    LLA target_lla;     // ������� ����, ����������, ��������, ����� ADS-B
} TCAS_TargetMeasurement;

// ������ ��������� EKF
typedef double EKF_StateVector[EKF_STATE_DIM];
// �������������� ������� EKF
typedef double EKF_CovarianceMatrix[COV_MATRIX_DIM][COV_MATRIX_DIM]; // ������ COV_MATRIX_DIM ���������

#endif