#ifndef MATRIX_MATH_H
#define MATRIX_MATH_H

#include <stdint.h>
#include <stdbool.h>

#define MAX_MATRIX_SIZE 6

typedef struct {
    uint8_t rows;
    uint8_t cols;
    float data[MAX_MATRIX_SIZE][MAX_MATRIX_SIZE];
} Matrix;

void matrix_init(Matrix *m, uint8_t rows, uint8_t cols);
void matrix_identity(Matrix *m);
void matrix_zero(Matrix *m);
void matrix_add(const Matrix *a, const Matrix *b, Matrix *res);
void matrix_sub(const Matrix *a, const Matrix *b, Matrix *res);
void matrix_mul(const Matrix *a, const Matrix *b, Matrix *res);
void matrix_mul_scalar(Matrix *m, float scalar);
void matrix_transpose(const Matrix *a, Matrix *res);
bool matrix_inverse(const Matrix *a, Matrix *res); // 仅支持方阵，目前实现 2x2, 3x3, 6x6 (Gauss-Jordan)

#endif // MATRIX_MATH_H
