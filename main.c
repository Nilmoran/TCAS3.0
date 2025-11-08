#include <stdio.h>
#include <stdlib.h> // ��� malloc/free � rand
#include <time.h>   // ��� ������������� rand
#include <Windows.h> // ��� SetConsoleCP/SetConsoleOutputCP
#include "configs.h"
#include "datatypes.h"
#include "utils.h"
#include "truth_model.h"
#include "sensor_models.h"
#include "ekf.h"
#include "logger.h"

int main() {
    SetConsoleCP(1251);
    SetConsoleOutputCP(1251);
    srand(time(NULL)); // ������������� ���������� ��������� �����

    // �������� ���������
    TrueState own_aircraft_true;
    TrueState target_aircrafts_true[MAX_TCAS_TARGETS];

    // ��������� ��������
    INS_Measurement ins_meas;
    GNSS_Measurement gnss_meas;
    Baro_Measurement baro_meas;
    TCAS_TargetMeasurement tcas_targets_meas[MAX_TCAS_TARGETS];

    // EKF ��������� � ����������
    EKF_StateVector ekf_state_error_with_tcas_scenario; // ������ EKF (�������� � TCAS)
    EKF_CovarianceMatrix P_covariance_with_tcas_scenario;

    EKF_StateVector ekf_state_error_no_tcas_scenario; // ������ EKF (�������� ��� TCAS)
    EKF_CovarianceMatrix P_covariance_no_tcas_scenario;

    // ��������� (����������) ��������� EKF - ����������� ��� ������ ��������
    TrueState ekf_reference_state_no_tcas;
    TrueState ekf_reference_state_with_tcas;

    // ---- ������������� ��������� ----
    LLA initial_own_pos = { deg_to_rad(55.9729), deg_to_rad(37.4146), 2000.0 }; // ������ �������, �������� �����������
    NED_Vel initial_own_vel = { 100.0, 0.0, -5.0 }; // ��������� �������� (�/�)
    Quaternion initial_own_att;
    quat_from_euler(deg_to_rad(0.0), deg_to_rad(0.0), deg_to_rad(90.0), &initial_own_att); // ��������� ���� �� ������

    // �������������� �������� ��������� ������������ ��
    initialize_own_true_state(&own_aircraft_true, initial_own_pos, initial_own_vel, initial_own_att);

    // �������������� �������� ��������� ��� ������ ��������
    initialize_own_true_state(&ekf_reference_state_no_tcas, initial_own_pos, initial_own_vel, initial_own_att);
    initialize_own_true_state(&ekf_reference_state_with_tcas, initial_own_pos, initial_own_vel, initial_own_att);

    initialize_target_states(target_aircrafts_true, MAX_TCAS_TARGETS, initial_own_pos);

    // ������������� EKF ��� �������� 
    ekf_init_state_and_covariance(ekf_state_error_no_tcas_scenario, P_covariance_no_tcas_scenario,
        initial_own_pos, initial_own_vel, initial_own_att, &ekf_reference_state_no_tcas);
    ekf_init_state_and_covariance(ekf_state_error_with_tcas_scenario, P_covariance_with_tcas_scenario,
        initial_own_pos, initial_own_vel, initial_own_att, &ekf_reference_state_with_tcas);

    // ---- ������������� ����������� ----
    open_log_file("simulation_results.csv");
    log_file_header("Time(s),TrueLat(rad),TrueLon(rad),TrueAlt(m),EstLat_NoTCAS(rad),EstLon_NoTCAS(rad),EstAlt_NoTCAS(m),EstLat_WithTCAS(rad),EstLon_WithTCAS(rad),EstAlt_WithTCAS(m),ErrLat_NoTCAS(m),ErrLon_NoTCAS(m),ErrAlt_NoTCAS(m),ErrLat_WithTCAS(m),ErrLon_WithTCAS(m),ErrAlt_WithTCAS(m)\n");


    // ---- ������� ���� ��������� ----
    for (double current_time = 0.0; current_time < SIM_DURATION; current_time += SIM_DT) {
        // 1. ���������� �������� ��������� ��
        update_own_true_state(&own_aircraft_true, SIM_DT, current_time);
        update_target_states(target_aircrafts_true, MAX_TCAS_TARGETS, SIM_DT, current_time);

        // 2. ��������� ��������� ��������
        generate_ins_meas(&own_aircraft_true, &ins_meas);
        generate_gnss_meas(&own_aircraft_true, &gnss_meas, current_time);
        generate_baro_meas(&own_aircraft_true, &baro_meas);
        generate_tcas_meas(&own_aircraft_true, target_aircrafts_true, MAX_TCAS_TARGETS, tcas_targets_meas);

        // --- EKF Predict/Update: �������� ��� TCAS ---
        ekf_predict_reference_state(&ekf_reference_state_no_tcas, &ins_meas, SIM_DT);
        ekf_predict(ekf_state_error_no_tcas_scenario, P_covariance_no_tcas_scenario, &ins_meas, &ekf_reference_state_no_tcas, SIM_DT);
        ekf_update_gnss(ekf_state_error_no_tcas_scenario, P_covariance_no_tcas_scenario, &gnss_meas, &ekf_reference_state_no_tcas, current_time);
        ekf_update_baro(ekf_state_error_no_tcas_scenario, P_covariance_no_tcas_scenario, &baro_meas, &ekf_reference_state_no_tcas);

        // --- EKF Predict/Update: �������� � TCAS ---
        ekf_predict_reference_state(&ekf_reference_state_with_tcas, &ins_meas, SIM_DT);
        ekf_predict(ekf_state_error_with_tcas_scenario, P_covariance_with_tcas_scenario, &ins_meas, &ekf_reference_state_with_tcas, SIM_DT);
        ekf_update_gnss(ekf_state_error_with_tcas_scenario, P_covariance_with_tcas_scenario, &gnss_meas, &ekf_reference_state_with_tcas, current_time);
        ekf_update_baro(ekf_state_error_with_tcas_scenario, P_covariance_with_tcas_scenario, &baro_meas, &ekf_reference_state_with_tcas);
        // Update using up to N nearest valid TCAS targets to strengthen aiding
        const int N_NEAREST = 5;
        int used = 0;
        // Greedy selection of nearest by range
        for (int sel = 0; sel < N_NEAREST; ++sel) {
            double best_range = 1e20;
            int best_idx = -1;
            for (int j = 0; j < MAX_TCAS_TARGETS; j++) {
                if (!tcas_targets_meas[j].is_valid) { continue; }
                if (tcas_targets_meas[j].range_m < best_range) {
                    // ensure not already used by marking with negative range later
                    best_range = tcas_targets_meas[j].range_m;
                    best_idx = j;
                }
            }
            if (best_idx >= 0) {
                ekf_update_tcas(ekf_state_error_with_tcas_scenario, P_covariance_with_tcas_scenario, &tcas_targets_meas[best_idx], &ekf_reference_state_with_tcas);
                // mark as used
                tcas_targets_meas[best_idx].is_valid = 0;
                used++;
            }
        }

        // 3. ����������� ����������� ��� ���������
        // ekf_reference_state ����� �������� ��������� ����������� �������� (����� GNSS/Baro/TCAS)
        // �� ekf_state_error_no_tcas_scenario/ekf_state_error_with_tcas_scenario �������� 
        // ������, *������� ���� ���������* � ekf_reference_state.
        // ����� �������� ��������� LLA ��� �����������, �� ������ ����� ekf_reference_state (����� ���� ��������)
        // � � ��� ��������� ������. �� � ��� ������ ��� �����������, 
        // ������� ekf_state_error_no_tcas_scenario � ekf_state_error_with_tcas_scenario 
        // � ���� ������ �������� (����� _ekf_apply_error_and_reset).
        // ������� ��� log_data ����� �������� ��������� *��* ������ ������.
        // � main.c �� �� ��������� ������ ����� ������� update_gnss/baro/tcas,
        // � ������ ��� ������ � �����.

        // ����� log_data �������� ���������, ����� �������� �� ekf_state_error 
        // *��* �� ���������� � ekf_reference_state, ���� apply_error_and_reset 
        // ���������� ������ ekf_update_X.
        // ������ � ekf_update_X ���������� _ekf_apply_error_and_reset,
        // ������� ekf_state_error_X ����������.
        // ������, ekf_reference_state ��� �������� ������ �������.
        // �� ��� ��������� ���� EKF, �� ������ ������������ �� ���������.
        // ����� �����: ekf_reference_state_input � log_data ����� �������� 
        // ���������, ������� ���� ��, ���� �� ������ predict ���.
        // � ������ ekf_state_error_X - ��� *����������* ������.

        // ��� �������: ��������� *������* ����������� ���������,
        // ������� �� ��������� � _ekf_apply_error_and_reset.
        // ������ ekf_reference_state_input � log_data - ��� ��������� 
        // ekf_reference_state, ������� ���� ��������� ����� ��������� (������� TCAS)
        // � � �������� ���� ��������� ������.

        // ������� ���� ��������� ekf_reference_state � log_data,
        // � ������ (������� ��� ���������, � ������ ���� 0) ����� ������������ ��� ���������.
        // ���, ��� ���������� �������������, � log_data �� �������������� ������ ���������.

        // ������� ������: ekf_update_X �� �������� _ekf_apply_error_and_reset.
        // _ekf_apply_error_and_reset ����� ���������� ���� ��� � ����� ����� ���������
        // ��� ������� EKF, ����� ��������� *���������* ������ �� ��� dt.
        // ��� �������� �����������.

        // ��������� _ekf_apply_error_and_reset() �� ������� update_X() � main.c
        // ����� ���� ���������� ��� ������� EKF
        // ����� ekf_state_error_X ����� ��������� ����������� ������, 
        // ������� �� � ��������.

        // ��� ��������� ����� ��������� ������������� _ekf_update_step
        // ����� �� �� ������� _ekf_apply_error_and_reset().

        // �� �� ������ ������, ����� ��������� ������ ����������:
        // current_time ������ ���� ������� � ekf_update_gnss.
        log_data(current_time, &own_aircraft_true,
            ekf_state_error_no_tcas_scenario, &ekf_reference_state_no_tcas,
            ekf_state_error_with_tcas_scenario, &ekf_reference_state_with_tcas);
    }

    // � ����� ���������, ���� �� �� ��������� ������ ����� ������� ����������:
    // _ekf_apply_error_and_reset(ekf_state_error_no_tcas_scenario, &ekf_reference_state);
    // _ekf_apply_error_and_reset(ekf_state_error_with_tcas_scenario, &ekf_reference_state);

    close_log_file();
    printf("��������� ���������. ���������� ��������� � simulation_results.csv\n");

    return 0;
}