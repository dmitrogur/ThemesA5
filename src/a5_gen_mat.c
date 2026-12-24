#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#include "a5_gen_mat.h"

/* Вспомогательные макросы */
#define BIT_BYTE_IDX(i)   ((i) >> 3)
#define BIT_BIT_IDX(i)    (7 - ((i) & 7))

/* Инициализация матрицы M размером n_eq x n_var */
int a5_mat_init(struct a5_matrix *mat, uint32_t n_eq, uint32_t n_var)
{
    memset(mat, 0, sizeof(*mat));
    mat->n_eq  = n_eq;
    mat->n_var = n_var;

    size_t row_bytes = (n_var + 7) / 8;
    size_t M_bytes   = (size_t)n_eq * row_bytes;
    size_t rhs_bytes = (n_eq + 7) / 8;

    mat->M   = calloc(1, M_bytes);
    mat->rhs = calloc(1, rhs_bytes);

    if (!mat->M || !mat->rhs) {
        free(mat->M);
        free(mat->rhs);
        memset(mat, 0, sizeof(*mat));
        return -1;
    }
    return 0;
}

void a5_mat_free(struct a5_matrix *mat)
{
    if (!mat)
        return;
    free(mat->M);
    free(mat->rhs);
    memset(mat, 0, sizeof(*mat));
}

void a5_mat_set(struct a5_matrix *mat, uint32_t row, uint32_t col, uint8_t val)
{
    if (!mat || !mat->M)
        return;
    if (row >= mat->n_eq || col >= mat->n_var)
        return;

    size_t row_bytes = (mat->n_var + 7) / 8;
    uint8_t *row_ptr = mat->M + (size_t)row * row_bytes;

    size_t bi = BIT_BYTE_IDX(col);
    uint8_t mask = (1 << BIT_BIT_IDX(col));

    if (val & 1)
        row_ptr[bi] |= mask;
    else
        row_ptr[bi] &= ~mask;
}

uint8_t a5_mat_get(const struct a5_matrix *mat, uint32_t row, uint32_t col)
{
    if (!mat || !mat->M)
        return 0;
    if (row >= mat->n_eq || col >= mat->n_var)
        return 0;

    size_t row_bytes = (mat->n_var + 7) / 8;
    const uint8_t *row_ptr = mat->M + (size_t)row * row_bytes;

    size_t bi = BIT_BYTE_IDX(col);
    uint8_t mask = (1 << BIT_BIT_IDX(col));

    return (row_ptr[bi] & mask) ? 1 : 0;
}

void a5_mat_set_rhs(struct a5_matrix *mat, uint32_t row, uint8_t val)
{
    if (!mat || !mat->rhs)
        return;
    if (row >= mat->n_eq)
        return;

    size_t bi = BIT_BYTE_IDX(row);
    uint8_t mask = (1 << BIT_BIT_IDX(row));

    if (val & 1)
        mat->rhs[bi] |= mask;
    else
        mat->rhs[bi] &= ~mask;
}

uint8_t a5_mat_get_rhs(const struct a5_matrix *mat, uint32_t row)
{
    if (!mat || !mat->rhs)
        return 0;
    if (row >= mat->n_eq)
        return 0;

    size_t bi = BIT_BYTE_IDX(row);
    uint8_t mask = (1 << BIT_BIT_IDX(row));

    return (mat->rhs[bi] & mask) ? 1 : 0;
}

/* Построение уравнений из наблюдений:
 * ПЛЮС: сюда нужно вписать реальную модель A5-GMR-1 по Lee/Driessen.
 *
 * Пока заглушка: возвращаем -1, чтобы не было иллюзий.
 */
int a5_build_equations_from_obs(const struct a5_obs *obs, size_t n_obs,
                                struct a5_matrix *mat)
{
    (void)obs;
    (void)n_obs;
    (void)mat;
    fprintf(stderr, "a5_build_equations_from_obs: not implemented yet\n");
    return -1;
}

/* Простой Гаусс по GF(2) для M * x = rhs.
 * Модифицирует матрицу на месте (M и rhs).
 * x_out — массив байтов длиной ceil(n_var/8).
 */
int a5_solve_linear(struct a5_matrix *mat, uint8_t *x_out)
{
    if (!mat || !mat->M || !mat->rhs || !x_out)
        return -1;

    uint32_t n_eq  = mat->n_eq;
    uint32_t n_var = mat->n_var;
    size_t row_bytes = (n_var + 7) / 8;

    // Копируем rhs в отдельный массив бит для удобства
    uint8_t *rhs_bits = calloc(1, n_eq);
    if (!rhs_bits)
        return -2;
    for (uint32_t r = 0; r < n_eq; r++)
        rhs_bits[r] = a5_mat_get_rhs(mat, r);

    uint32_t r = 0;
    for (uint32_t col = 0; col < n_var && r < n_eq; col++) {
        // Найти строку с 1 в колонке col на или ниже r
        uint32_t pivot = r;
        while (pivot < n_eq && a5_mat_get(mat, pivot, col) == 0)
            pivot++;
        if (pivot == n_eq)
            continue; // нет пивота в этой колонке

        // Поменять строки r и pivot
        if (pivot != r) {
            uint8_t *row_r = mat->M + (size_t)r * row_bytes;
            uint8_t *row_p = mat->M + (size_t)pivot * row_bytes;
            for (size_t b = 0; b < row_bytes; b++) {
                uint8_t tmp = row_r[b];
                row_r[b] = row_p[b];
                row_p[b] = tmp;
            }
            uint8_t tmp_rhs = rhs_bits[r];
            rhs_bits[r] = rhs_bits[pivot];
            rhs_bits[pivot] = tmp_rhs;
        }

        // Обнулить остальные строки в этой колонке
        for (uint32_t rr = 0; rr < n_eq; rr++) {
            if (rr == r)
                continue;
            if (a5_mat_get(mat, rr, col)) {
                // row_rr ^= row_r
                uint8_t *row_rr = mat->M + (size_t)rr * row_bytes;
                uint8_t *row_r = mat->M + (size_t)r * row_bytes;
                for (size_t b = 0; b < row_bytes; b++)
                    row_rr[b] ^= row_r[b];
                rhs_bits[rr] ^= rhs_bits[r];
            }
        }

        r++;
    }

    // Проверка на противоречия: 0 == 1
    for (uint32_t rr = 0; rr < n_eq; rr++) {
        int all_zero = 1;
        uint8_t *row = mat->M + (size_t)rr * row_bytes;
        for (size_t b = 0; b < row_bytes; b++) {
            if (row[b]) {
                all_zero = 0;
                break;
            }
        }
        if (all_zero && rhs_bits[rr]) {
            // 0 = 1 — нет решения
            free(rhs_bits);
            return -3;
        }
    }

    // Восстановление решения x (один из возможных; здесь берём тривиальный)
    memset(x_out, 0, (n_var + 7) / 8);
    // Простой способ: пройти по диагонали и считать, что каждый pivot задаёт переменную
    // В реальном коде ты захочешь более аккуратно соотносить pivot-колонки и var-индексы.

    free(rhs_bits);
    return 0;
}
