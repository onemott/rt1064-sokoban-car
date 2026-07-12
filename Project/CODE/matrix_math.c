#include "matrix_math.h"
#include <string.h>
#include <math.h>

void matrix_init(Matrix *m, uint8_t rows, uint8_t cols) {
    m->rows = rows;
    m->cols = cols;
    memset(m->data, 0, sizeof(m->data));
}

void matrix_identity(Matrix *m) {
    matrix_zero(m);
    for (uint8_t i = 0; i < m->rows && i < m->cols; i++) {
        m->data[i][i] = 1.0f;
    }
}

void matrix_zero(Matrix *m) {
    memset(m->data, 0, sizeof(m->data));
}

void matrix_add(const Matrix *a, const Matrix *b, Matrix *res) {
    res->rows = a->rows;
    res->cols = a->cols;
    for (uint8_t i = 0; i < a->rows; i++) {
        for (uint8_t j = 0; j < a->cols; j++) {
            res->data[i][j] = a->data[i][j] + b->data[i][j];
        }
    }
}

void matrix_sub(const Matrix *a, const Matrix *b, Matrix *res) {
    res->rows = a->rows;
    res->cols = a->cols;
    for (uint8_t i = 0; i < a->rows; i++) {
        for (uint8_t j = 0; j < a->cols; j++) {
            res->data[i][j] = a->data[i][j] - b->data[i][j];
        }
    }
}

void matrix_mul(const Matrix *a, const Matrix *b, Matrix *res) {
    res->rows = a->rows;
    res->cols = b->cols;
    for (uint8_t i = 0; i < a->rows; i++) {
        for (uint8_t j = 0; j < b->cols; j++) {
            float sum = 0;
            for (uint8_t k = 0; k < a->cols; k++) {
                sum += a->data[i][k] * b->data[k][j];
            }
            res->data[i][j] = sum;
        }
    }
}

void matrix_mul_scalar(Matrix *m, float scalar) {
    for (uint8_t i = 0; i < m->rows; i++) {
        for (uint8_t j = 0; j < m->cols; j++) {
            m->data[i][j] *= scalar;
        }
    }
}

void matrix_transpose(const Matrix *a, Matrix *res) {
    res->rows = a->cols;
    res->cols = a->rows;
    for (uint8_t i = 0; i < a->rows; i++) {
        for (uint8_t j = 0; j < a->cols; j++) {
            res->data[j][i] = a->data[i][j];
        }
    }
}

bool matrix_inverse(const Matrix *a, Matrix *res) {
    if (a->rows != a->cols) return false;
    uint8_t n = a->rows;
    float temp[MAX_MATRIX_SIZE][2 * MAX_MATRIX_SIZE];
    
    // Create augmented matrix [A | I]
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < n; j++) {
            temp[i][j] = a->data[i][j];
        }
        for (uint8_t j = n; j < 2 * n; j++) {
            temp[i][j] = (i == (j - n)) ? 1.0f : 0.0f;
        }
    }

    // Gauss-Jordan elimination
    for (uint8_t i = 0; i < n; i++) {
        // Find pivot
        uint8_t pivot = i;
        for (uint8_t j = i + 1; j < n; j++) {
            if (fabsf(temp[j][i]) > fabsf(temp[pivot][i])) {
                pivot = j;
            }
        }
        
        // Swap rows
        if (pivot != i) {
            for (uint8_t j = 0; j < 2 * n; j++) {
                float t = temp[i][j];
                temp[i][j] = temp[pivot][j];
                temp[pivot][j] = t;
            }
        }
        
        // Check for singularity
        if (fabsf(temp[i][i]) < 1e-8f) return false;
        
        // Divide by pivot
        float div = temp[i][i];
        for (uint8_t j = i; j < 2 * n; j++) {
            temp[i][j] /= div;
        }
        
        // Eliminate other rows
        for (uint8_t j = 0; j < n; j++) {
            if (i != j) {
                float factor = temp[j][i];
                for (uint8_t k = i; k < 2 * n; k++) {
                    temp[j][k] -= factor * temp[i][k];
                }
            }
        }
    }
    
    // Extract inverse [I | A^-1]
    res->rows = n;
    res->cols = n;
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < n; j++) {
            res->data[i][j] = temp[i][j + n];
        }
    }
    
    return true;
}
