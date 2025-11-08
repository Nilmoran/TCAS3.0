#ifndef MATRIX_OPERATIONS_H
#define MATRIX_OPERATIONS_H

#include "configs.h" // ��� EKF_STATE_DIM
#include <stdio.h>   // ��� fprintf
#include <math.h>    // ��� fabs, pow

// ����������� ��� ������������ ����������� ������.
// ���������� EKF_STATE_DIM ��� ������������ ���������.
// ���� ���� �������, ������� ����� ���� ������ EKF_STATE_DIM,
// ����� �������� ��� �����������.
// ��������, ���� meas_dim ����� ���� 20, � EKF_STATE_DIM 15,
// MATRIX_MAX_DIM ������ ���� 20. � ����� ������ EKF_STATE_DIM=15
// � meas_dim �� 6, ��� ��� EKF_STATE_DIM ����������.
#define MATRIX_MAX_DIM EKF_STATE_DIM


// =======================================================
// Basic Matrix Operations
// =======================================================

/**
 * @brief �������������� ������� ������.
 * @param mat ��������� �� ������� (����������� ������ rows x cols).
 * @param rows ���������� �����.
 * @param cols ���������� ��������.
 */
void matrix_set_zero(double mat[][MATRIX_MAX_DIM], int rows, int cols);

/**
 * @brief �������������� ���������� ������� ��������� ��������.
 * @param mat ��������� �� ������� (����������� ������ dim x dim).
 * @param dim ����������� ������� (rows == cols).
 */
void matrix_set_identity(double mat[][MATRIX_MAX_DIM], int dim);

/**
 * @brief �������� ���������� ����� ������� � ������.
 * @param src �������� �������.
 * @param dest ������� �������.
 * @param rows ���������� �����.
 * @param cols ���������� ��������.
 */
void matrix_copy(const double src[][MATRIX_MAX_DIM], double dest[][MATRIX_MAX_DIM], int rows, int cols);

/**
 * @brief ��������� ��� �������. result = mat1 + mat2.
 * @param mat1 ������ �������.
 * @param mat2 ������ �������.
 * @param result �������������� �������.
 * @param rows ���������� �����.
 * @param cols ���������� ��������.
 */
void matrix_add(const double mat1[][MATRIX_MAX_DIM], const double mat2[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int rows, int cols);

/**
 * @brief �������� ���� ������� �� ������. result = mat1 - mat2.
 * @param mat1 ������ �������.
 * @param mat2 ������ �������.
 * @param result �������������� �������.
 * @param rows ���������� �����.
 * @param cols ���������� ��������.
 */
void matrix_subtract(const double mat1[][MATRIX_MAX_DIM], const double mat2[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int rows, int cols);

/**
 * @brief �������� ��� �������. result = mat1 * mat2.
 * @param mat1 ������ ������� (r1 x c1).
 * @param mat2 ������ ������� (c1 x c2).
 * @param result �������������� ������� (r1 x c2).
 * @param r1 ���������� ����� mat1.
 * @param c1 ���������� �������� mat1 (� ����� mat2).
 * @param c2 ���������� �������� mat2.
 */
void matrix_multiply(const double mat1[][MATRIX_MAX_DIM], const double mat2[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int r1, int c1, int c2);

/**
 * @brief �������� ������� �� ������.
 * @param mat �������� �������.
 * @param scalar ������.
 * @param result �������������� �������.
 * @param rows ���������� �����.
 * @param cols ���������� ��������.
 */
void matrix_scale(const double mat[][MATRIX_MAX_DIM], double scalar, double result[][MATRIX_MAX_DIM], int rows, int cols);

/**
 * @brief ������������� �������. result = input_mat^T.
 * @param input_mat ������� ������� (rows_in x cols_in).
 * @param result �������������� (�����������������) ������� (cols_in x rows_in).
 * @param rows_in ���������� ����� ������� �������.
 * @param cols_in ���������� �������� ������� �������.
 */
void matrix_transpose(const double input_mat[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int rows_in, int cols_in);


// =======================================================
// Matrix Inversion Functions (����� �������)
// =======================================================

/**
 * @brief ��������� �������� ������� ��� 2x2 �������.
 * @param mat ������� 2x2 �������.
 * @param inv_mat �������� 2x2 �������.
 * @return 1 � ������ ������, 0 � ������ ������ (����������� �������).
 */
int matrix_inverse_2x2(const double mat[][MATRIX_MAX_DIM], double inv_mat[][MATRIX_MAX_DIM]);

/**
 * @brief ��������� �������� ������� ��� 3x3 �������.
 * @param mat ������� 3x3 �������.
 * @param inv_mat �������� 3x3 �������.
 * @return 1 � ������ ������, 0 � ������ ������ (����������� �������).
 */
int matrix_inverse_3x3(const double mat[][MATRIX_MAX_DIM], double inv_mat[][MATRIX_MAX_DIM]);

/**
 * @brief ��������� �������� ������� ��� NxN ������� ������ ���� ������� ������-�������.
 * @param mat ������� ���������� �������.
 * @param inv_mat �������� �������.
 * @param n ����������� �������.
 * @return 1 � ������ ������, 0 � ������ ������ (����������� �������).
 */
int matrix_inverse_general_NxN(const double mat[][MATRIX_MAX_DIM], double inv_mat[][MATRIX_MAX_DIM], int n);


// =======================================================
// ��������������� ������� (��������, ��� �������)
// =======================================================
/**
 * @brief �������� ������� � ������� ��� �������.
 * @param mat ������� ��� ������.
 * @param rows ���������� �����.
 * @param cols ���������� ��������.
 * @param name ��� ������� (��� ���������).
 */
void matrix_print(const double mat[][MATRIX_MAX_DIM], int rows, int cols, const char* name);

#endif // MATRIX_OPERATIONS_H