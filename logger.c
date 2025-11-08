#define _CRT_SECURE_NO_WARNINGS // ��� ���������� �������������� fopen
#include "logger.h"
#include "configs.h" // ��� EARTH_RADIUS_AVG
#include "utils.h"   // ��� ����������� �������� � ����� ������ � deg_to_rad
#include "ekf.h"     // ��� IDX_POS_LAT � ��.
#include <stdio.h>
#include <math.h> // ��� M_PI

// �������� ��������� ��� ������ �����
static FILE* log_file_ptr = NULL;

int open_log_file(const char* filename) {
    log_file_ptr = fopen(filename, "w"); // ������� ��� ������, "w" ����������� ����
    if (log_file_ptr == NULL) {
        fprintf(stderr, "Error: Could not open log file %s\n", filename);
        return 0; // ������
    }
    return 1; // �����
}

void log_file_header(const char* header_string) {
    if (log_file_ptr) {
        fprintf(log_file_ptr, "%s", header_string);
    }
}

void log_data(double current_time,
    const TrueState* own_true_state,
    const EKF_StateVector ekf_state_error_no_tcas,
    const TrueState* ekf_reference_state_no_tcas,
    const EKF_StateVector ekf_state_error_with_tcas,
    const TrueState* ekf_reference_state_with_tcas) {

    if (!log_file_ptr) {
        fprintf(stderr, "Error: Log file not open. Cannot write data.\n");
        return;
    }

    // �������� ��������� ������ ��������� ��������� ��� �����������
    LLA own_est_lla_no_tcas, own_est_lla_with_tcas;

    // Compose estimates using their respective reference states
    own_est_lla_no_tcas.lat_rad = ekf_reference_state_no_tcas->lla.lat_rad + ekf_state_error_no_tcas[IDX_POS_LAT];
    own_est_lla_no_tcas.lon_rad = ekf_reference_state_no_tcas->lla.lon_rad + ekf_state_error_no_tcas[IDX_POS_LON];
    own_est_lla_no_tcas.alt_m = ekf_reference_state_no_tcas->lla.alt_m + ekf_state_error_no_tcas[IDX_POS_ALT];

    own_est_lla_with_tcas.lat_rad = ekf_reference_state_with_tcas->lla.lat_rad + ekf_state_error_with_tcas[IDX_POS_LAT];
    own_est_lla_with_tcas.lon_rad = ekf_reference_state_with_tcas->lla.lon_rad + ekf_state_error_with_tcas[IDX_POS_LON];
    own_est_lla_with_tcas.alt_m = ekf_reference_state_with_tcas->lla.alt_m + ekf_state_error_with_tcas[IDX_POS_ALT];


    // --- ������ ������ � ������ ��� �������� ������� ---
    double error_lat_m_no_tcas = (own_est_lla_no_tcas.lat_rad - own_true_state->lla.lat_rad) * (EARTH_RADIUS_AVG + own_true_state->lla.alt_m);
    double error_lon_m_no_tcas = (own_est_lla_no_tcas.lon_rad - own_true_state->lla.lon_rad) * (EARTH_RADIUS_AVG + own_true_state->lla.alt_m) * cos(own_true_state->lla.lat_rad);
    double error_alt_m_no_tcas = own_est_lla_no_tcas.alt_m - own_true_state->lla.alt_m;

    double error_lat_m_with_tcas = (own_est_lla_with_tcas.lat_rad - own_true_state->lla.lat_rad) * (EARTH_RADIUS_AVG + own_true_state->lla.alt_m);
    double error_lon_m_with_tcas = (own_est_lla_with_tcas.lon_rad - own_true_state->lla.lon_rad) * (EARTH_RADIUS_AVG + own_true_state->lla.alt_m) * cos(own_true_state->lla.lat_rad);
    double error_alt_m_with_tcas = own_est_lla_with_tcas.alt_m - own_true_state->lla.alt_m;

    fprintf(log_file_ptr, "%.2f,%.8f,%.8f,%.2f,%.8f,%.8f,%.2f,%.8f,%.8f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
        current_time,
        own_true_state->lla.lat_rad, own_true_state->lla.lon_rad, own_true_state->lla.alt_m,
        own_est_lla_no_tcas.lat_rad, own_est_lla_no_tcas.lon_rad, own_est_lla_no_tcas.alt_m,
        own_est_lla_with_tcas.lat_rad, own_est_lla_with_tcas.lon_rad, own_est_lla_with_tcas.alt_m,
        error_lat_m_no_tcas, error_lon_m_no_tcas, error_alt_m_no_tcas,
        error_lat_m_with_tcas, error_lon_m_with_tcas, error_alt_m_with_tcas
    );
}

void close_log_file() {
    if (log_file_ptr) {
        fclose(log_file_ptr);
        log_file_ptr = NULL;
    }
}