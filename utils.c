#include "utils.h"
#include "configs.h" // ��� EARTH_RADIUS_AVG, G_ACCEL � �.�.
#include <stdlib.h> // ��� rand()
#include <stdio.h>  // ��� fprintf
#include <math.h>   // ��� trig, atan2, sqrt, M_PI
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
// ��� generate_gaussian_noise
static int has_next_gaussian = 0;
static double next_gaussian_value;

// =======================================================
// Mathematical Utilities Implementations
// =======================================================

double deg_to_rad(double deg) {
    return deg * (M_PI / 180.0);
}

double rad_to_deg(double rad) {
    return rad * (180.0 / M_PI);
}

double wrap_angle_rad(double angle_rad) {
    double wrapped_angle = fmod(angle_rad, 2.0 * M_PI);
    if (wrapped_angle >= M_PI) {
        wrapped_angle -= 2.0 * M_PI;
    }
    else if (wrapped_angle < -M_PI) {
        wrapped_angle += 2.0 * M_PI;
    }
    return wrapped_angle;
}


double generate_gaussian_noise(double std_dev) {
    if (has_next_gaussian) {
        has_next_gaussian = 0;
        return next_gaussian_value * std_dev;
    }

    double u1, u2;
    do {
        u1 = (double)rand() / RAND_MAX;
        u2 = (double)rand() / RAND_MAX;
    } while (u1 <= 1e-6);

    double z0 = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
    next_gaussian_value = sqrt(-2.0 * log(u1)) * sin(2.0 * M_PI * u2);
    has_next_gaussian = 1;

    return z0 * std_dev;
}

// =======================================================
// Vector and Quaternion Operations Implementations
// =======================================================

void quat_normalize(Quaternion* q) {
    double norm = sqrt(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (norm < 1e-9) {
        fprintf(stderr, "Warning: Normalizing a near-zero quaternion.\n");
        q->w = 1.0; q->x = 0.0; q->y = 0.0; q->z = 0.0;
        return;
    }
    q->w /= norm;
    q->x /= norm;
    q->y /= norm;
    q->z /= norm;
}

Quaternion quat_multiply(Quaternion q1, Quaternion q2) {
    Quaternion q_res;
    q_res.w = q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z;
    q_res.x = q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y;
    q_res.y = q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x;
    q_res.z = q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w;
    return q_res;
}

void quat_from_euler(double roll_rad, double pitch_rad, double yaw_rad, Quaternion* q) {
    double cy = cos(yaw_rad * 0.5);
    double sy = sin(yaw_rad * 0.5);
    double cp = cos(pitch_rad * 0.5);
    double sp = sin(pitch_rad * 0.5);
    double cr = cos(roll_rad * 0.5);
    double sr = sin(roll_rad * 0.5);

    q->w = cr * cp * cy + sr * sp * sy;
    q->x = sr * cp * cy - cr * sp * sy;
    q->y = cr * sp * cy + sr * cp * sy;
    q->z = cr * cp * sy - sr * sp * cy;

    quat_normalize(q);
}


Quaternion quat_conjugate(Quaternion q) {
    Quaternion q_conj = { q.w, -q.x, -q.y, -q.z };
    return q_conj;
}

void quat_rotate_vec(Quaternion q, Vec3 v_in, Vec3* v_out) {
    Quaternion v_quat = { 0.0, v_in.x, v_in.y, v_in.z }; // Changed 0 to 0.0

    Quaternion temp = quat_multiply(q, v_quat);

    Quaternion q_conj = quat_conjugate(q);
    Quaternion result = quat_multiply(temp, q_conj);

    v_out->x = result.x;
    v_out->y = result.y;
    v_out->z = result.z;
}

// =======================================================
// Coordinate Transformation & Geographical Utilities Implementations
// =======================================================

double haversine_distance(LLA p1, LLA p2) {
    double dLat = p2.lat_rad - p1.lat_rad;
    double dLon = p2.lon_rad - p1.lon_rad;

    double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
        cos(p1.lat_rad) * cos(p2.lat_rad) *
        sin(dLon / 2.0) * sin(dLon / 2.0);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

    return EARTH_RADIUS_AVG * c;
}

double calculate_bearing(LLA p1, LLA p2) {
    double lat1 = p1.lat_rad;
    double lon1 = p1.lon_rad;
    double lat2 = p2.lat_rad;
    double lon2 = p2.lon_rad;

    double y = sin(lon2 - lon1) * cos(lat2);
    double x = cos(lat1) * sin(lat2) -
        sin(lat1) * cos(lat2) * cos(lon2 - lon1);

    return atan2(y, x);
}

void lla_to_ecef(LLA lla, Vec3* ecef_out) {
    // ������������ ��������� WGS84
    double a = EARTH_RADIUS_AVG; // ������� �������
    double f = 1.0 / 298.257223563; // ������������
    double e_sq = 2.0 * f - f * f; // �������������� � ��������

    double N_val = a / sqrt(1.0 - e_sq * sin(lla.lat_rad) * sin(lla.lat_rad)); // ���������� ������ ��������

    ecef_out->x = (N_val + lla.alt_m) * cos(lla.lat_rad) * cos(lla.lon_rad);
    ecef_out->y = (N_val + lla.alt_m) * cos(lla.lat_rad) * sin(lla.lon_rad);
    ecef_out->z = (N_val * (1.0 - e_sq) + lla.alt_m) * sin(lla.lat_rad);
}

void ecef_to_lla(Vec3 ecef, LLA* lla_out) {
    // ��� ������� ����������� �������.
    // ��� �������� ���� ���������� ������������ ����������� ������,
    // �� ��� �������� ��� ������ ���� ��������� �����������.
    fprintf(stderr, "Warning: ecef_to_lla is a simplified stub. For accuracy, implement an iterative solution.\n");
    double p = sqrt(ecef.x * ecef.x + ecef.y * ecef.y);
    lla_out->lon_rad = atan2(ecef.y, ecef.x);
    // ������������ ������ � ������ ��� �����
    lla_out->lat_rad = atan2(ecef.z, p);
    lla_out->alt_m = sqrt(p * p + ecef.z * ecef.z) - EARTH_RADIUS_AVG;
}


void ned_to_ecef_vector(LLA ref_lla, NED_Vel vel_ned, Vec3* vel_ecef_out) {
    double lat = ref_lla.lat_rad;
    double lon = ref_lla.lon_rad;

    double R_ned_to_ecef[3][3] = {
        {-sin(lat) * cos(lon), -sin(lon), -cos(lat) * cos(lon)},
        {-sin(lat) * sin(lon), cos(lon),  -cos(lat) * sin(lon)},
        {cos(lat),             0.0,       -sin(lat)}
    };

    vel_ecef_out->x = R_ned_to_ecef[0][0] * vel_ned.vn_mps + R_ned_to_ecef[0][1] * vel_ned.ve_mps + R_ned_to_ecef[0][2] * vel_ned.vd_mps;
    vel_ecef_out->y = R_ned_to_ecef[1][0] * vel_ned.vn_mps + R_ned_to_ecef[1][1] * vel_ned.ve_mps + R_ned_to_ecef[1][2] * vel_ned.vd_mps;
    vel_ecef_out->z = R_ned_to_ecef[2][0] * vel_ned.vn_mps + R_ned_to_ecef[2][1] * vel_ned.ve_mps + R_ned_to_ecef[2][2] * vel_ned.vd_mps;
}


// ������� ��� ����������� ��������� ���������� GNSS. (������������ � sensor_models.c)
_Bool gnss_degrade_scenario(double current_time) {
    return (current_time >= GNSS_DEGRADE_START_TIME && current_time < GNSS_DEGRADE_END_TIME);
}

double quat_to_yaw(Quaternion q) {
    // yaw from quaternion (assuming Z is up in navigation frame convention used for yaw)
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    double yaw = atan2(siny_cosp, cosy_cosp);
    return wrap_angle_rad(yaw);
}

_Bool gnss_outage_scenario(double current_time) {
    return (current_time >= GNSS_OUTAGE_START_TIME && current_time < (GNSS_OUTAGE_START_TIME + GNSS_OUTAGE_DURATION));
}