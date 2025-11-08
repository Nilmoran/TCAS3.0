#ifndef EKF_H
#define EKF_H

#include "datatypes.h"
#include "configs.h"

// =======================================================
// EKF State Indices (��� �������� ������ � EKF_StateVector)
// ��� ���������� ������ ���������.
// ������ ��������� �� ����� ��������� � ��������� TrueState (ekf_reference_state)
// � ����������� ����� ���������� ���� ������, ����� ���� ekf_state_error ����������.
// =======================================================
#define IDX_POS_LAT     0   // ������ ������ (�������)
#define IDX_POS_LON     1   // ������ ������� (�������)
#define IDX_POS_ALT     2   // ������ ������ (�����)
#define IDX_VEL_N       3   // ������ �������� ���������� �������� (�/�)
#define IDX_VEL_E       4   // ������ ��������� ���������� �������� (�/�)
#define IDX_VEL_D       5   // ������ ������������ (����) ���������� �������� (�/�)
#define IDX_ATT_ROLL    6   // ������ ���� ����� (�������)
#define IDX_ATT_PITCH   7   // ������ ���� ������� (�������)
#define IDX_ATT_YAW     8   // ������ ���� �������� (�������)
#define IDX_BIAS_GYRO_X 9   // ������ �������� ��������� �� ��� X (���/�)
#define IDX_BIAS_GYRO_Y 10  // ������ �������� ��������� �� ��� Y (���/�)
#define IDX_BIAS_GYRO_Z 11  // ������ �������� ��������� �� ��� Z (���/�)
#define IDX_BIAS_ACCEL_X 12 // ������ �������� ������������� �� ��� X (�/�^2)
#define IDX_BIAS_ACCEL_Y 13 // ������ �������� ������������� �� ��� Y (�/�^2)
#define IDX_BIAS_ACCEL_Z 14 // ������ �������� ������������� �� ��� Z (�/�^2)

// =======================================================
// ������� EKF
// =======================================================

/**
 * @brief �������������� ��������� EKF � �������������� �������.
 *        ����� �������������� ����������� (����������) ���������,
 *        ������� ����� ��������� ���������������� ��������.
 * @param ekf_state_error ������ ������ ��������� EKF.
 * @param P_covariance ������� ���������� ������ EKF.
 * @param initial_lla ��������� ������, �������, ������ (�������� ��� ���).
 * @param initial_vel ��������� �������� NED.
 * @param initial_att ��������� ����������.
 * @param ekf_reference_state_out ��������� �� ��������� TrueState ��� ������������ ���������.
 */
void ekf_init_state_and_covariance(EKF_StateVector ekf_state_error,
    EKF_CovarianceMatrix P_covariance,
    const LLA initial_lla, const NED_Vel initial_vel,
    const Quaternion initial_att,
    TrueState* ekf_reference_state_out);

/**
 * @brief ������������ ����������� ��������� (���������, ��������, ����������)
 *        �� �� ������ ��������� ���. ��� ����, � ������� ����������� ������ ������.
 * @param ekf_reference_state ��������� �� ��������� TrueState ������������ ���������.
 * @param ins_meas ��������� ��������� ��� (����������� � ������� ��������).
 * @param dt ��� �������.
 */
void ekf_predict_reference_state(TrueState* ekf_reference_state,
    const INS_Measurement* ins_meas, double dt);

/**
 * @brief ��� ��������������� EKF: ��������� ������ ������ ��������� (���� ���
 *        ������ ������ ����� ������� ����� ��� ������ ���������� �� ���� ����)
 *        � �������������� �������.
 * @param ekf_state_error ������ ������ ��������� EKF.
 * @param P_covariance ������� ���������� ������ EKF.
 * @param ins_meas ��������� ��������� ��� (��� ������������ F � Q).
 * @param ekf_reference_state ������� ����������� ���������.
 * @param dt ��� �������.
 */
void ekf_predict(EKF_StateVector ekf_state_error, EKF_CovarianceMatrix P_covariance,
    const INS_Measurement* ins_meas, // �������� �������� IMU_Measurement
    const TrueState* ekf_reference_state, double dt);


/**
 * @brief ��� ���������� EKF � �������������� ������ ���.
 * @param ekf_state_error ������ ������ ��������� EKF.
 * @param P_covariance ������� ���������� ������ EKF.
 * @param gnss_meas ��������� ��������� ���.
 * @param ekf_reference_state ������� ����������� ���������.
 * @param current_time ������� ����� ��������� (��� ��������� ����������).
 */
void ekf_update_gnss(EKF_StateVector ekf_state_error, EKF_CovarianceMatrix P_covariance,
    const GNSS_Measurement* gnss_meas, const TrueState* ekf_reference_state,
    double current_time); // �������� current_time

/**
 * @brief ��� ���������� EKF � �������������� ������ ���������������� ����������.
 * @param ekf_state_error ������ ������ ��������� EKF.
 * @param P_covariance ������� ���������� ������ EKF.
 * @param baro_meas ��������� ��������� ��������������� ������.
 * @param ekf_reference_state ������� ����������� ���������.
 */
void ekf_update_baro(EKF_StateVector ekf_state_error, EKF_CovarianceMatrix P_covariance,
    const Baro_Measurement* baro_meas, const TrueState* ekf_reference_state);

/**
 * @brief ��� ���������� EKF � �������������� ������ TCAS.
 * @param ekf_state_error ������ ������ ��������� EKF.
 * @param P_covariance ������� ���������� ������ EKF.
 * @param tcas_target_meas ��������� TCAS ��� ����� ���� (���������, ������, ���. ������),
 *                         � ����� ���������� ������� ���� (��������, � ADS-B).
 * @param ekf_reference_state ������� ����������� ���������.
 */
void ekf_update_tcas(EKF_StateVector ekf_state_error, EKF_CovarianceMatrix P_covariance,
    const TCAS_TargetMeasurement* tcas_target_meas,
    const TrueState* ekf_reference_state);

#endif // EKF_H