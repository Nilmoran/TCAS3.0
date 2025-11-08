#pragma once
#ifndef UTILS_H
#define UTILS_H

#include "datatypes.h"
#include <math.h> // ��� trig, sqrt, M_PI

// =======================================================
// Mathematical Utilities
// =======================================================

/**
 * @brief ����������� ������� � �������.
 * @param deg ���� � ��������.
 * @return ���� � ��������.
 */
double deg_to_rad(double deg);

/**
 * @brief ����������� ������� � �������.
 * @param rad ���� � ��������.
 * @return ���� � ��������.
 */
double rad_to_deg(double rad);

/**
 * @brief ����������� ���� �� ��������� [-pi, pi) ��������.
 * @param angle_rad ���� � ��������.
 * @return ��������������� ���� � ��������.
 */
double wrap_angle_rad(double angle_rad);

/**
 * @brief ���������� ��������� ����� �� ������������ ����������� ������������� (��������).
 *        ���������� ����� Box-Muller.
 * @param std_dev ����������� ����������.
 * @return ��������� ����� � �������� ����������� �����������.
 */
double generate_gaussian_noise(double std_dev);

// =======================================================
// Vector and Quaternion Operations
// =======================================================

/**
 * @brief ����������� ����������.
 * @param q ��������� �� ����������.
 */
void quat_normalize(Quaternion* q);

/**
 * @brief �������� ��� ����������� (q_res = q1 * q2).
 * @param q1 ������ ����������.
 * @param q2 ������ ����������.
 * @return �������������� ���������� (�� ������������, ���� �������� �� ����).
 */
Quaternion quat_multiply(Quaternion q1, Quaternion q2);

/**
 * @brief ������� ����������, �������������� ���������� �� ����� ������ (����, ������, ��������).
 *        �������������� ������� YAW -> PITCH -> ROLL.
 * @param roll_rad ���� ����� � ��������.
 * @param pitch_rad ���� ������� � ��������.
 * @param yaw_rad ���� �������� � ��������.
 * @param q ��������� �� ����������, ������� ����� ��������.
 */
void quat_from_euler(double roll_rad, double pitch_rad, double yaw_rad, Quaternion* q);

/**
 * @brief ��������� ����������� ���������� (conjugate).
 * @param q ������� ����������.
 * @return ����������� ����������.
 */
Quaternion quat_conjugate(Quaternion q);

/**
 * @brief ������� 3D ������ ������������ (v_rotated = q * v_original * q_conjugate).
 * @param q ���������� ��������.
 * @param v_in ������� 3D ������.
 * @param v_out ��������� �� 3D ������, ���� ����� ������� ���������.
 */
void quat_rotate_vec(Quaternion q, Vec3 v_in, Vec3* v_out);


// =======================================================
// Coordinate Transformation & Geographical Utilities
// =======================================================

/**
 * @brief ��������� ���������� ����� ����� ������� LLA �� ����� (������� �����������).
 * @param p1 ������ ����� (������, ������� � ��������, ������).
 * @param p2 ������ ����� (������, ������� � ��������, ������).
 * @return ���������� � ������.
 */
double haversine_distance(LLA p1, LLA p2);

/**
 * @brief ��������� ��������� ������ (bearing) �� p1 �� p2.
 * @param p1 ������ ����� (������, ������� � ��������).
 * @param p2 ������ ����� (������, ������� � ��������).
 * @return ������ � ��������, � ��������� [-pi, pi) �� ������ (0).
 */
double calculate_bearing(LLA p1, LLA p2);

/**
 * @brief ����������� ������������� ���������� (LLA) � ��������������� (ECEF).
 * @param lla ������� LLA-����������.
 * @param ecef_out ��������� �� Vec3 ��� ������ ECEF-���������.
 */
void lla_to_ecef(LLA lla, Vec3* ecef_out);

/**
 * @brief ����������� ��������������� ���������� (ECEF) � ������������� (LLA).
 *        ���������� ������������ ����� ��� ������� ����������� ���������.
 * @param ecef ������� ECEF-����������.
 * @param lla_out ��������� �� LLA ��� ������ LLA-���������.
 */
void ecef_to_lla(Vec3 ecef, LLA* lla_out);

/**
 * @brief ����������� ������ �������� �� NED-������� � ECEF-�������.
 * @param ref_lla LLA-���������� ����������� ����� (��).
 * @param vel_ned ������� ������ �������� � NED-�������.
 * @param vel_ecef_out ��������� �� Vec3 ��� ������ ������� �������� � ECEF-�������.
 */
void ned_to_ecef_vector(LLA ref_lla, NED_Vel vel_ned, Vec3* vel_ecef_out);

/**
 * @brief Extract yaw (heading) from quaternion, range [-pi, pi).
 * @param q input quaternion (normalized).
 * @return yaw angle in radians.
 */
double quat_to_yaw(Quaternion q);

// ��������������� ������� ��� ��������� ��������� ����������/������ ���.
// ����� �� ekf.c ��������
_Bool gnss_degrade_scenario(double current_time);
_Bool gnss_outage_scenario(double current_time);


#endif // UTILS_H