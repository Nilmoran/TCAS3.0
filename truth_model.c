#include "truth_model.h"
#include "utils.h" // ��� �������������� ������
#include <stdio.h>
#include <math.h> // ��� M_PI (����� #define M_PI)

// ���������� ����������, ����������� � truth_model.h
TrueState own_aircraft_true;
TrueState target_aircrafts_true[MAX_TCAS_TARGETS];


void initialize_own_true_state(TrueState* own_true,
    const LLA initial_pos_lla,
    const NED_Vel initial_vel_ned,
    const Quaternion initial_att) {
    own_true->lla = initial_pos_lla;
    own_true->vel_ned = initial_vel_ned;
    own_true->attitude = initial_att;
    own_true->imu_ideal.accel_body = (Vec3){ 0.0, 0.0, 0.0 };
    own_true->imu_ideal.gyro_body = (Vec3){ 0.0, 0.0, 0.0 };
}

// =======================================================
// �������� ������������ ��: ����� �� �������
// =======================================================

void update_own_true_state(TrueState* own_true, double dt, double current_time) {
    Vec3 desired_gyro_body = { 0.0, 0.0, 0.0 };
    if (current_time > 10.0 && current_time < 30.0) {
        desired_gyro_body.x = deg_to_rad(1.0);
    }
    else if (current_time > 60.0 && current_time < 80.0) {
        desired_gyro_body.y = deg_to_rad(0.5);
    }

    // �������������� ����������
    Quaternion delta_att_quat;
    double gyro_mag_sq = desired_gyro_body.x * desired_gyro_body.x +
        desired_gyro_body.y * desired_gyro_body.y +
        desired_gyro_body.z * desired_gyro_body.z;
    if (gyro_mag_sq * dt * dt < 1e-12) { // ��� ����� ������� ��������� (������������� ������� �� 0)
        delta_att_quat.w = 1.0;
        delta_att_quat.x = 0.5 * desired_gyro_body.x * dt;
        delta_att_quat.y = 0.5 * desired_gyro_body.y * dt;
        delta_att_quat.z = 0.5 * desired_gyro_body.z * dt;
    }
    else {
        double angle = sqrt(gyro_mag_sq) * dt;
        double sin_half_angle = sin(angle * 0.5);
        double cos_half_angle = cos(angle * 0.5);
        delta_att_quat.w = cos_half_angle;
        delta_att_quat.x = desired_gyro_body.x * sin_half_angle / angle;
        delta_att_quat.y = desired_gyro_body.y * sin_half_angle / angle;
        delta_att_quat.z = desired_gyro_body.z * sin_half_angle / angle;
    }
    quat_normalize(&delta_att_quat);
    own_true->attitude = quat_multiply(own_true->attitude, delta_att_quat);
    quat_normalize(&own_true->attitude);

    Vec3 accel_ned = { 0.0, 0.0, 0.0 };

    double speed_horz = 120.0;
    double sink_rate = 3.0;

    if (current_time < SIM_DURATION / 2.0) {
        own_true->vel_ned.vn_mps = speed_horz;
        own_true->vel_ned.ve_mps = 0.0;
        own_true->vel_ned.vd_mps = sink_rate;
    }
    else if (current_time < SIM_DURATION - 50.0) {
        own_true->vel_ned.vn_mps = speed_horz * cos(deg_to_rad(current_time * 0.5));
        own_true->vel_ned.ve_mps = speed_horz * sin(deg_to_rad(current_time * 0.5));
        own_true->vel_ned.vd_mps = sink_rate;
    }
    else {
        own_true->vel_ned.vn_mps = 80.0;
        own_true->vel_ned.ve_mps = 0.0;
        own_true->vel_ned.vd_mps = 1.0;
    }

    own_true->vel_ned.vn_mps += accel_ned.x * dt;
    own_true->vel_ned.ve_mps += accel_ned.y * dt;
    own_true->vel_ned.vd_mps += accel_ned.z * dt;

    double current_earth_radius = EARTH_RADIUS_AVG + own_true->lla.alt_m;
    own_true->lla.lat_rad += (own_true->vel_ned.vn_mps / current_earth_radius) * dt;
    own_true->lla.lon_rad += (own_true->vel_ned.ve_mps / (current_earth_radius * cos(own_true->lla.lat_rad))) * dt;
    own_true->lla.alt_m -= (own_true->vel_ned.vd_mps) * dt;

    Vec3 gravity_ned_true = { 0.0, 0.0, G_ACCEL };
    Vec3 accel_ned_minus_gravity = {
        accel_ned.x,
        accel_ned.y,
        accel_ned.z - G_ACCEL
    };

    Quaternion conjugate_att = quat_conjugate(own_true->attitude);
    quat_rotate_vec(conjugate_att, accel_ned_minus_gravity, &own_true->imu_ideal.accel_body);

    own_true->imu_ideal.gyro_body = desired_gyro_body;
}

// =======================================================
// �������� ������� ��
// =======================================================

void initialize_target_states(TrueState targets[], int count, const LLA airport_ref_lla) {
    for (int i = 0; i < count; ++i) {
        targets[i].lla.lat_rad = airport_ref_lla.lat_rad + generate_gaussian_noise(deg_to_rad(0.01 + i * 0.005));
        targets[i].lla.lon_rad = airport_ref_lla.lon_rad + generate_gaussian_noise(deg_to_rad(0.01 + i * 0.005));
        targets[i].lla.alt_m = 500.0 + (i * 200.0);
        targets[i].vel_ned.vn_mps = 50.0 + (i * 5.0);
        targets[i].vel_ned.ve_mps = 5.0 - (i * 2.0);
        targets[i].vel_ned.vd_mps = 0.0;

        quat_from_euler(deg_to_rad(0.0), deg_to_rad(0.0), deg_to_rad(i * 45.0), &targets[i].attitude);
        targets[i].imu_ideal = (IMU_Data){ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // ��������
    }
}

void update_target_states(TrueState targets[], int count, double dt, double current_time) {
    for (int i = 0; i < count; ++i) {
        double speed_horz = 50.0;

        // ������: �������� �� ����� ��������
        targets[i].vel_ned.vn_mps = speed_horz * cos(deg_to_rad(current_time * 0.1 * (i + 1)));
        targets[i].vel_ned.ve_mps = speed_horz * sin(deg_to_rad(current_time * 0.1 * (i + 1)));
        targets[i].vel_ned.vd_mps = 0.0;

        double current_earth_radius = EARTH_RADIUS_AVG + targets[i].lla.alt_m;
        targets[i].lla.lat_rad += (targets[i].vel_ned.vn_mps / current_earth_radius) * dt;
        targets[i].lla.lon_rad += (targets[i].vel_ned.ve_mps / (current_earth_radius * cos(targets[i].lla.lat_rad))) * dt;
        targets[i].lla.alt_m -= (targets[i].vel_ned.vd_mps) * dt;

        Quaternion target_delta_att;
        double yaw_rate_deg_s = 0.2 + i * 0.1; // ������ �������� ��������
        quat_from_euler(deg_to_rad(0.0), deg_to_rad(0.0), deg_to_rad(yaw_rate_deg_s * dt), &target_delta_att);
        targets[i].attitude = quat_multiply(targets[i].attitude, target_delta_att);
        quat_normalize(&targets[i].attitude);
    }
}