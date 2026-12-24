/* D13.8.1: private, checked CF32 loader for gmr1_rx.
 * Derived from libosmo-dsp/src/cfile.c, Copyright (C) 2011 Sylvain Munaut.
 * GPL-2.0-or-later. Kept private so other users of libosmodsp are unaffected.
 * Source files must remain immutable during replay (mmap cannot prevent external truncation).
 */
#include <complex.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <osmocom/dsp/cfile.h>

/* Reserve headroom for the existing signed 32-bit sample coordinates.
 * This is a safety limit, NOT 64-bit decoder support. */
#define D1381_MAX_SAMPLES ((uint64_t)INT_MAX - UINT64_C(1048576))
_Static_assert(sizeof(float complex) == 8, "CF32 requires 8 bytes per sample");
static struct cfile *d1381_cfile_load(const char *filename)
{
    struct stat st;
    struct cfile *cf = NULL;
    int fd = open(filename, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) goto fail;
    if (fstat(fd, &st) < 0) goto fail;
    if (!S_ISREG(st.st_mode) || st.st_size <= 0 ||
        (uintmax_t)st.st_size % sizeof(float complex)) { errno = EINVAL; goto fail; }
    if ((uintmax_t)st.st_size > SIZE_MAX ||
        (uintmax_t)st.st_size / sizeof(float complex) > D1381_MAX_SAMPLES) {
        errno = EFBIG; goto fail;
    }
    cf = calloc(1, sizeof(*cf));
    if (!cf) goto fail;
    cf->_blen = (size_t)st.st_size;
    cf->len = (unsigned int)(cf->_blen / sizeof(float complex));
    cf->data = mmap(NULL, cf->_blen, PROT_READ, MAP_PRIVATE, fd, 0);
    if (cf->data == MAP_FAILED) goto fail;
    close(fd);
    return cf;
fail: {
    int saved = errno;
    if (fd >= 0) close(fd);
    free(cf);
    errno = saved;
    perror("[D13.8.1] CF32 load");
    return NULL;
}}
static void d1381_cfile_release(struct cfile *cf)
{
    if (!cf) return;
    if (munmap(cf->data, cf->_blen) != 0) perror("[D13.8.1] munmap");
    free(cf);
}
