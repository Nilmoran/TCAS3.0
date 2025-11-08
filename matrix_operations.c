#include "matrix_operations.h"
#include <string.h> // ��� memset
#include <stdio.h>  // ��� fprintf (� matrix_print)


// =======================================================
// Basic Matrix Operations Implementations
// =======================================================

void matrix_set_zero(double mat[][MATRIX_MAX_DIM], int rows, int cols) {
    for (int i = 0; i < rows; ++i) {
        memset(mat[i], 0, sizeof(double) * cols);
    }
}

void matrix_set_identity(double mat[][MATRIX_MAX_DIM], int dim) {
    matrix_set_zero(mat, dim, dim);
    for (int i = 0; i < dim; ++i) {
        mat[i][i] = 1.0;
    }
}

void matrix_copy(const double src[][MATRIX_MAX_DIM], double dest[][MATRIX_MAX_DIM], int rows, int cols) {
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            dest[i][j] = src[i][j];
        }
    }
}

void matrix_add(const double mat1[][MATRIX_MAX_DIM], const double mat2[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int rows, int cols) {
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            result[i][j] = mat1[i][j] + mat2[i][j];
        }
    }
}

void matrix_subtract(const double mat1[][MATRIX_MAX_DIM], const double mat2[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int rows, int cols) {
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            result[i][j] = mat1[i][j] - mat2[i][j];
        }
    }
}

// ������������ ��������� ��� matrix_multiply
void matrix_multiply(const double mat1[][MATRIX_MAX_DIM], const double mat2[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int r1, int c1, int c2) {
    // r1: ���������� ����� mat1
    // c1: ���������� �������� mat1 � ���������� ����� mat2
    // c2: ���������� �������� mat2
    matrix_set_zero(result, r1, c2); // �������� �������������� �������

    for (int i = 0; i < r1; ++i) {
        for (int j = 0; j < c2; ++j) {
            for (int k = 0; k < c1; ++k) {
                result[i][j] += mat1[i][k] * mat2[k][j];
            }
        }
    }
}

void matrix_scale(const double mat[][MATRIX_MAX_DIM], double scalar, double result[][MATRIX_MAX_DIM], int rows, int cols) {
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            result[i][j] = mat[i][j] * scalar;
        }
    }
}

void matrix_transpose(const double input_mat[][MATRIX_MAX_DIM], double result[][MATRIX_MAX_DIM], int rows_in, int cols_in) {
    for (int i = 0; i < rows_in; ++i) {
        for (int j = 0; j < cols_in; ++j) {
            result[j][i] = input_mat[i][j];
        }
    }
}

// =======================================================
// Matrix Inversion Implementations
// =======================================================

int matrix_inverse_2x2(const double mat[][MATRIX_MAX_DIM], double inv_mat[][MATRIX_MAX_DIM]) {
    double det = mat[0][0] * mat[1][1] - mat[0][1] * mat[1][0];
    if (fabs(det) < 1e-12) { // ��������� �������� ��� �������� �������������
        fprintf(stderr, "Error: matrix_inverse_2x2 - Determinant is zero (%.15f).\n", det);
        matrix_set_zero(inv_mat, 2, 2); // ���������� ������� ������� ��� ������
        return 0; // ������
    }
    double inv_det = 1.0 / det;
    inv_mat[0][0] = mat[1][1] * inv_det;
    inv_mat[0][1] = -mat[0][1] * inv_det;
    inv_mat[1][0] = -mat[1][0] * inv_det;
    inv_mat[1][1] = mat[0][0] * inv_det;
    return 1; // �����
}

int matrix_inverse_3x3(const double mat[][MATRIX_MAX_DIM], double inv_mat[][MATRIX_MAX_DIM]) {
    double det = mat[0][0] * (mat[1][1] * mat[2][2] - mat[1][2] * mat[2][1]) -
        mat[0][1] * (mat[1][0] * mat[2][2] - mat[1][2] * mat[2][0]) +
        mat[0][2] * (mat[1][0] * mat[2][1] - mat[1][1] * mat[2][0]);

    if (fabs(det) < 1e-12) {
        fprintf(stderr, "Error: matrix_inverse_3x3 - Determinant is zero (%.15f).\n", det);
        matrix_set_zero(inv_mat, 3, 3);
        return 0;
    }

    double inv_det = 1.0 / det;

    inv_mat[0][0] = (mat[1][1] * mat[2][2] - mat[1][2] * mat[2][1]) * inv_det;
    inv_mat[1][0] = (mat[2][0] * mat[1][2] - mat[1][0] * mat[2][2]) * inv_det;
    inv_mat[2][0] = (mat[1][0] * mat[2][1] - mat[2][0] * mat[1][1]) * inv_det;
    inv_mat[0][1] = (mat[0][2] * mat[2][1] - mat[0][1] * mat[2][2]) * inv_det;
    inv_mat[1][1] = (mat[0][0] * mat[2][2] - mat[0][2] * mat[2][0]) * inv_det;
    inv_mat[2][1] = (mat[2][0] * mat[0][1] - mat[0][0] * mat[2][1]) * inv_det;
    inv_mat[0][2] = (mat[0][1] * mat[1][2] - mat[0][2] * mat[1][1]) * inv_det;
    inv_mat[1][2] = (mat[1][0] * mat[0][2] - mat[0][0] * mat[1][2]) * inv_det;
    inv_mat[2][2] = (mat[0][0] * mat[1][1] - mat[1][0] * mat[0][1]) * inv_det;

    return 1;
}

int matrix_inverse_general_NxN(const double mat[][MATRIX_MAX_DIM], double inv_mat[][MATRIX_MAX_DIM], int n) {
    double temp_mat[MATRIX_MAX_DIM][MATRIX_MAX_DIM * 2]; // ����������� ������� [mat | I]

    // 1. �������� ����������� ������� [mat | I]
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            temp_mat[i][j] = mat[i][j];
            temp_mat[i][j + n] = (i == j) ? 1.0 : 0.0;
        }
    }

    // 2. ������ ��� ������-�������
    for (int i = 0; i < n; ++i) {
        // ����� �������� �������� (��������)
        int pivot_row = i;
        for (int k = i + 1; k < n; ++k) {
            if (fabs(temp_mat[k][i]) > fabs(temp_mat[pivot_row][i])) {
                pivot_row = k;
            }
        }
        if (pivot_row != i) {
            // ����� �����
            for (int j = i; j < n * 2; ++j) {
                double temp = temp_mat[i][j];
                temp_mat[i][j] = temp_mat[pivot_row][j];
                temp_mat[pivot_row][j] = temp;
            }
        }

        // ���� ������� ������� ������ � ����, ������� ����������
        if (fabs(temp_mat[i][i]) < 1e-12) {
            fprintf(stderr, "Error: matrix_inverse_general_NxN - Matrix is singular (pivot element %.15f).\n", temp_mat[i][i]);
            matrix_set_zero(inv_mat, n, n);
            return 0; // ������
        }

        // ������������ ������� ������: Leading element = 1
        double divisor = temp_mat[i][i];
        for (int j = i; j < n * 2; ++j) {
            temp_mat[i][j] /= divisor;
        }

        // ��������� ������ ����� � ������� �������
        for (int row = 0; row < n; ++row) {
            if (row != i) {
                double factor = temp_mat[row][i];
                for (int col = i; col < n * 2; ++col) {
                    temp_mat[row][col] -= factor * temp_mat[i][col];
                }
            }
        }
    }

    // 3. ����������� �������� �������
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            inv_mat[i][j] = temp_mat[i][j + n];
        }
    }

    return 1; // �����
}


// =======================================================
// Auxiliary Function Implementations
// =======================================================

void matrix_print(const double mat[][MATRIX_MAX_DIM], int rows, int cols, const char* name) {
    printf("--- Matrix: %s (%dx%d) ---\n", name, rows, cols);
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            printf("%12.6f ", mat[i][j]);
        }
        printf("\n");
    }
    printf("------------------------------\n");
}