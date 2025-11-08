#include "sensor_models.h"
#include "utils.h"       // ��� ��������� ����, �������������� ��������� � �.�.
#include "truth_model.h" // ��� ������� � �������� ����������
#include <math.h>        // ��� cos, sin, M_PI (����� #define M_PI)
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
// ��� ���: ������� ������ �������� �������������� � ����������
// ��� "��������" ��������, ������� ������ ������������� EKF.
static Vec3 imu_gyro_bias = { 0.0, 0.0, 0.0 };     // ���/�
static Vec3 imu_accel_bias = { 0.0, 0.0, 0.0 };    // �/�^2

void generate_ins_meas(const TrueState* true_state_own, INS_Measurement* ins_out) {
    // IMU ������������� �������� �������� ���� (Specific Force), 
    // �� ����������� ���������� � ������� ��������� ����.
    // ��������� �������� ������� ��������.

    // 1. ��������� ��������� IMU ������� �� true_state
    // ��� �������� ��� ������������ *���������* ���������� ���� � ������� ��������
    // � ��������� ������� ���������.
    ins_out->imu_meas.accel_body = true_state_own->imu_ideal.accel_body;
    ins_out->imu_meas.gyro_body = true_state_own->imu_ideal.gyro_body;

    // 2. ���������� ���� (��������)
    ins_out->imu_meas.accel_body.x += generate_gaussian_noise(INS_ACCEL_NOISE / sqrt(SIM_DT)); // ������������ ��� (sqrt(Hz) -> /sqrt(dt))
    ins_out->imu_meas.accel_body.y += generate_gaussian_noise(INS_ACCEL_NOISE / sqrt(SIM_DT));
    ins_out->imu_meas.accel_body.z += generate_gaussian_noise(INS_ACCEL_NOISE / sqrt(SIM_DT));

    ins_out->imu_meas.gyro_body.x += generate_gaussian_noise(INS_GYRO_NOISE / sqrt(SIM_DT));
    ins_out->imu_meas.gyro_body.y += generate_gaussian_noise(INS_GYRO_NOISE / sqrt(SIM_DT));
    ins_out->imu_meas.gyro_body.z += generate_gaussian_noise(INS_GYRO_NOISE / sqrt(SIM_DT));

    // 3. ���������� �������� (Bias) 
    ins_out->imu_meas.accel_body.x += imu_accel_bias.x;
    ins_out->imu_meas.accel_body.y += imu_accel_bias.y;
    ins_out->imu_meas.accel_body.z += imu_accel_bias.z;

    ins_out->imu_meas.gyro_body.x += imu_gyro_bias.x;
    ins_out->imu_meas.gyro_body.y += imu_gyro_bias.y;
    ins_out->imu_meas.gyro_body.z += imu_gyro_bias.z;

    // TODO: ��������� ��������� �������� (Bias Random Walk)
    // imu_gyro_bias.x += generate_gaussian_noise(BIAS_RW_GYRO * sqrt(SIM_DT)); // BIAS_RW_GYRO (rad/s / sqrt(s))
}

void generate_gnss_meas(const TrueState* true_state_own, GNSS_Measurement* gnss_out, double current_time) {
    // ���������� ������� ������ GNSS ��������
    gnss_out->is_valid = 1;

    // 1. ������������� ���������� � ������ ������� GNSS
    if (gnss_outage_scenario(current_time)) { // current_time ������������
        gnss_out->is_valid = 0; // ������ �����, �� �������� ������
        return;
    }

    double current_gnss_pos_noise = GNSS_POS_NOISE;
    double current_gnss_vel_noise = GNSS_VEL_NOISE;

    if (gnss_degrade_scenario(current_time)) { // current_time ������������
        current_gnss_pos_noise *= GNSS_DEGRADE_FACTOR;
        current_gnss_vel_noise *= GNSS_DEGRADE_FACTOR;
    }

    // 2. ��������� ��������� ������� �� ��������� ���������
    gnss_out->pos_meas_lla = true_state_own->lla;
    gnss_out->vel_meas_ned = true_state_own->vel_ned;

    // 3. ���������� ����
    gnss_out->pos_meas_lla.lat_rad += generate_gaussian_noise(current_gnss_pos_noise / (EARTH_RADIUS_AVG + gnss_out->pos_meas_lla.alt_m));
    gnss_out->pos_meas_lla.lon_rad += generate_gaussian_noise(current_gnss_pos_noise / ((EARTH_RADIUS_AVG + gnss_out->pos_meas_lla.alt_m) * cos(gnss_out->pos_meas_lla.lat_rad)));
    gnss_out->pos_meas_lla.alt_m += generate_gaussian_noise(current_gnss_pos_noise);

    gnss_out->vel_meas_ned.vn_mps += generate_gaussian_noise(current_gnss_vel_noise);
    gnss_out->vel_meas_ned.ve_mps += generate_gaussian_noise(current_gnss_vel_noise);
    gnss_out->vel_meas_ned.vd_mps += generate_gaussian_noise(current_gnss_vel_noise);
}

void generate_baro_meas(const TrueState* true_state_own, Baro_Measurement* baro_out) {
    baro_out->alt_baro_m = true_state_own->lla.alt_m;
    baro_out->alt_baro_m += generate_gaussian_noise(BARO_ALT_NOISE);
}

void generate_tcas_meas(const TrueState* true_state_own,
    const TrueState targets_true[],
    int num_targets,
    TCAS_TargetMeasurement tcas_out_array[]) {

    for (int i = 0; i < num_targets; ++i) {
        const TrueState* target_true = &targets_true[i];

        // Local small-angle approximation around ownship for slant range and azimuth
        double R_eff = EARTH_RADIUS_AVG + 0.5 * (true_state_own->lla.alt_m + target_true->lla.alt_m);
        double dLat = (target_true->lla.lat_rad - true_state_own->lla.lat_rad);
        double dLon = (target_true->lla.lon_rad - true_state_own->lla.lon_rad);
        double dN = dLat * R_eff;
        double dE = dLon * R_eff * cos(true_state_own->lla.lat_rad);
        double dZ = (target_true->lla.alt_m - true_state_own->lla.alt_m); // up-positive

        double horizontal_sq = dN * dN + dE * dE;
        double slant_range = sqrt(horizontal_sq + dZ * dZ);

        if (slant_range > 120000.0) { // ����� 120 �� (������� ������� �������� TCAS ��� ������������� ��������)
            tcas_out_array[i].is_valid = 0;
            continue;
        }

        tcas_out_array[i].is_valid = 1;

        // VOR/DME-like: azimuth relative to own heading (bearing - yaw), range is slant distance
        tcas_out_array[i].range_m = slant_range;
        double own_yaw = quat_to_yaw(true_state_own->attitude);
        tcas_out_array[i].azimuth_rad = wrap_angle_rad(atan2(dE, dN) - own_yaw);
        tcas_out_array[i].rel_alt_m = dZ;

        tcas_out_array[i].range_m += generate_gaussian_noise(TCAS_RANGE_NOISE);
        tcas_out_array[i].azimuth_rad += generate_gaussian_noise(TCAS_AZIMUTH_NOISE);
        tcas_out_array[i].rel_alt_m += generate_gaussian_noise(TCAS_REL_ALT_NOISE);

        tcas_out_array[i].target_lla = target_true->lla;
    }
}