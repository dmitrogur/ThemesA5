/* D13.7 RC1 -- passive, metadata-only NT9/FACCH3 observation.
 * Included AFTER d131_rx_hook.c and d134_export.c in gmr1_rx.c.
 * A sync ID is NOT proof of PC9, RLP, plaintext, Kc or a call.
 * No modification to the existing demodulator, decoder or ciphertext gate.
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

static int d137_event_write(const char *event, uint64_t sid, unsigned arfcn,
                            int tn, uint32_t fn, int demod_ok,
                            const char *sync_type, const char *cipher_source,
                            int csd_iq_available)
{
    const char *dir = getenv("D137_OUTPUT_DIR");
    char path[4096];
    struct stat st;
    FILE *f;
    int fd, n, fail = 0;
    if (!dir || !*dir)
        return 0; /* explicitly opt-in */
    n = snprintf(path, sizeof(path), "%s/d137_nt9_events.csv", dir);
    if (n < 0 || (size_t)n >= sizeof(path))
        return -1;
    fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_NOFOLLOW, 0600);
    if (fd < 0)
        return -1;
    if (fstat(fd, &st) || !S_ISREG(st.st_mode)) {
        close(fd);
        return -1;
    }
    f = fdopen(fd, "a");
    if (!f) {
        close(fd);
        return -1;
    }
    if (st.st_size == 0 && fputs("event,session_id,arfcn,tn,fn,demod_ok,sync_type,cipher_source,csd_iq_available\n", f) < 0)
        fail = 1;
    if (!fail && fprintf(f, "%s,%" PRIu64 ",%u,%d,%" PRIu32 ",%d,%s,%s,%d\n",
                         event, sid, arfcn, tn, fn, demod_ok,
                         sync_type, cipher_source, csd_iq_available) < 0)
        fail = 1;
    if (fflush(f))
        fail = 1;
    if (fclose(f))
        fail = 1;
    return fail ? -1 : 1;
}

/* FACCH3 CRC-OK ASS_CMD_1 only: a control indication, NOT validated PC9. */
static void __attribute__((unused)) d137_facch3_assignment(uint32_t fn, unsigned arfcn, int has_csd_iq)
{
    if (d137_event_write("FACCH3_ASS_CMD_1", 0, arfcn, -1, fn, 1,
                         "UNCLASSIFIED", "SIGNALING_COMMAND_NOT_PC9_PROOF",
                         has_csd_iq) < 0)
        fprintf(stderr, "[D13.7] diagnostic CSV write failure (assignment)\n");
}

/* Called AFTER NT9 demod and BEFORE D13.1 cipher-UNKNOWN early return. */
static void d137_nt9_candidate(const struct d131_rx_hook *h, uint32_t fn,
                                int demod_rv, int sync_id)
{
    const char *event, *cipher;
    if (!d131_rx_hook_is_live(h))
        return;
    event = demod_rv != 0 ? "NT9_DEMOD_FAIL" :
            (sync_id ? "NT9_TCH9_CANDIDATE" : "NT9_FACCH9_CANDIDATE");
    switch (d131_rx_hook_cipher(h)) {
    case D131_CIPHER_CLEAR_CONFIRMED:
        cipher = "OPERATOR_CLEAR_ASSERTED";
        break;
    case D131_CIPHER_KC_CONFIRMED_AND_APPLIED:
        cipher = "OPERATOR_A5_ASSERTED";
        break;
    default:
        cipher = "UNKNOWN";
    }
    if (d137_event_write(event, h->session_id, (unsigned)h->arfcn,
                         (int)h->tn, fn, demod_rv == 0,
                         demod_rv != 0 ? "UNKNOWN" : (sync_id ? "TCH9" : "FACCH9"),
                         cipher, 1) < 0)
        fprintf(stderr, "[D13.7] diagnostic CSV write failure (NT9)\n");
}
