#include "a5_obs.h"
#include "a5_gen_mat.h"

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "Usage: %s ks_frags.bin\n", argv[0]);
        return 1;
    }

    struct a5_obs *obs = NULL;
    size_t n_obs = 0;
    if (a5_obs_load(argv[1], &obs, &n_obs) != 0) {
        fprintf(stderr, "Failed to load %s\n", argv[1]);
        return 1;
    }

    // На первом шаге можно ограничиться одним FN:
    uint32_t target_fn = obs[0].fn;
    size_t cnt = 0;
    for (size_t i = 0; i < n_obs; i++)
        if (obs[i].fn == target_fn)
            cnt++;

    struct a5_obs *obs_fn = malloc(cnt * sizeof(*obs_fn));
    size_t j = 0;
    for (size_t i = 0; i < n_obs; i++)
        if (obs[i].fn == target_fn)
            obs_fn[j++] = obs[i];

    free(obs);

    // Скажем, хотим построить N_eq = сумма(len_bits) по этому FN,
    // N_var = A5GMR1_STATE_BITS (64 или сколько нужно).
    uint32_t n_eq = 0;
    for (size_t i = 0; i < cnt; i++)
        n_eq += obs_fn[i].len_bits;

    struct a5_matrix mat;
    if (a5_mat_init(&mat, n_eq, A5GMR1_STATE_BITS) != 0) {
        fprintf(stderr, "a5_mat_init failed\n");
        free(obs_fn);
        return 1;
    }

    if (a5_build_equations_from_obs(obs_fn, cnt, &mat) != 0) {
        fprintf(stderr, "a5_build_equations_from_obs not implemented or failed\n");
        a5_mat_free(&mat);
        free(obs_fn);
        return 1;
    }

    uint8_t x_out[(A5GMR1_STATE_BITS + 7) / 8];
    if (a5_solve_linear(&mat, x_out) != 0) {
        fprintf(stderr, "a5_solve_linear failed\n");
        a5_mat_free(&mat);
        free(obs_fn);
        return 1;
    }

    // x_out сейчас — одно из решений (состояние или ключ).
    // Здесь можно распечатать или попытаться использовать как Kc.

    a5_mat_free(&mat);
    free(obs_fn);
    return 0;
}
