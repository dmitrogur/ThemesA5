#pragma once
#include <stdint.h>
#include <stddef.h>
#include <osmocom/core/bits.h>

#include "a5_obs.h"

/* Параметры A5-GMR-1 */
#define A5GMR1_NUM_REGS   3      /* пример: 3 LFSR, скорректируешь */
#define A5GMR1_STATE_BITS 64     /* общее число бит состояния/ключа, скорректируешь */

/* Простая плотная матрица над GF(2):
 *   M: [n_eq x n_var], в упакованном виде по байтам
 *   rhs: правая часть (вектор длиной n_eq бит)
 */
struct a5_matrix {
    uint32_t n_eq;    /* количество уравнений (строки) */
    uint32_t n_var;   /* количество переменных (столбцы) */
    uint8_t *M;       /* (n_eq * ceil(n_var/8)) байт */
    uint8_t *rhs;     /* ceil(n_eq/8) байт или просто массив бит длиной n_eq */
};

/* Инициализация/освобождение структуры матрицы */
int  a5_mat_init(struct a5_matrix *mat, uint32_t n_eq, uint32_t n_var);
void a5_mat_free(struct a5_matrix *mat);

/* Установить бит M[row, col] = value (0/1) */
void a5_mat_set(struct a5_matrix *mat, uint32_t row, uint32_t col, uint8_t val);

/* Получить бит M[row, col] */
uint8_t a5_mat_get(const struct a5_matrix *mat, uint32_t row, uint32_t col);

/* Установить rhs[row] = value (0/1) */
void a5_mat_set_rhs(struct a5_matrix *mat, uint32_t row, uint8_t val);

/* Получить rhs[row] */
uint8_t a5_mat_get_rhs(const struct a5_matrix *mat, uint32_t row);

/* Построить систему уравнений по наблюдениям keystream'а A5-GMR-1.
 * На этом шаге ты, зная модель генератора и init(Kc, fn, dir, slot),
 * выражаешь ks_bit = F(state_bits) в виде линейных уравнений по битам state/Kc.
 *
 * Пока можно сделать заглушку, возвращающую -1.
 */
int a5_build_equations_from_obs(const struct a5_obs *obs, size_t n_obs,
                                struct a5_matrix *mat);

/* Решить линейную систему над GF(2) M * x = rhs.
 * Возвращает 0 при успехе, <0 при ошибке (например, нет единственного решения).
 * x_out - массив длиной n_var бит (упакованный или неупакованный, на твой выбор).
 *
 * Это обычный Гаусс по GF(2) поверх a5_matrix.
 */
int a5_solve_linear(struct a5_matrix *mat, uint8_t *x_out);
