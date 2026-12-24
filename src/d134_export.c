/* D13.4: 9k6 TCH9 channel-block export, diagnostics only.
 * Included by the existing gmr1_rx translation unit immediately after
 * d131_rx_hook.c; deliberately does not change the DSP path.
 * A decoded TCH9 60-byte block has NO L1 CRC. 'demod_ok' is only a
 * demodulator-success flag, never a declaration of valid RLP/user data.
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#ifndef O_NOFOLLOW
#define O_NOFOLLOW 0
#endif

static int d134_export_emit(const struct d131_rx_hook *h, uint32_t fn,
                            const uint8_t *block, size_t nbytes,
                            unsigned mode_bps, int demod_ok)
{
    const char *dir, *cipher;
    char path[4096];
    struct stat st;
    FILE *fp;
    int fd, n, status;
    size_t i;
    if (!h || !d131_rx_hook_is_live(h) || !block || nbytes != 60u ||
        mode_bps != 9600u || !demod_ok)
        return 0; /* No proof of a decoded 9k6 TCH9 candidate. */
    switch (d131_rx_hook_cipher(h)) {
    case D131_CIPHER_CLEAR_CONFIRMED:
        cipher = "clear-confirmed";
        break;
    case D131_CIPHER_KC_CONFIRMED_AND_APPLIED:
        cipher = "a5-applied-confirmed";
        break;
    default:
        return 0; /* No secret/key guessing, no unknown as cleartext. */
    }
    dir = getenv("D134_OUTPUT_DIR");
    if (!dir || !*dir)
        return 0; /* Opt-in; existing D13.2 runs are unaffected. */
    n = snprintf(path, sizeof(path), "%s/d134_tch9_blocks.csv", dir);
    if (n < 0 || (size_t)n >= sizeof(path))
        return -1;
    fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_NOFOLLOW, 0600);
    if (fd < 0)
        return -1;
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        close(fd);
        return -1;
    }
    fp = fdopen(fd, "a");
    if (!fp) {
        close(fd);
        return -1;
    }
    if (st.st_size == 0 &&
        fputs("session_id,arfcn,tn,fn,mode_bps,cipher_state,demod_ok,block_hex\n", fp) < 0)
        goto io_fail;
    if (fprintf(fp, "%" PRIu64 ",%u,%u,%" PRIu32 ",%u,%s,1,",
                h->session_id, (unsigned)h->arfcn, (unsigned)h->tn,
                fn, mode_bps, cipher) < 0)
        goto io_fail;
    for (i = 0; i < nbytes; ++i)
        if (fprintf(fp, "%02x", block[i]) < 0)
            goto io_fail;
    status = fputc('\n', fp) == EOF ? -1 : 0;
    if (fflush(fp) != 0) status = -1;
    if (fclose(fp) != 0) status = -1;
    return status ? -1 : 1;
io_fail:
    fclose(fp);
    return -1;
}
