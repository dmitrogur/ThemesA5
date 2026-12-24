/* R21.9 FIX2: message verbosity only. Never modify RF, PCM, CSV, DAT or IQ.
 * The only intercepted calls are those in the receiver translation unit, after
 * system headers. FILE streams other than stderr are passed through unchanged.
 * Mirroring all stderr primitives is essential: diagnostic messages may be
 * assembled from fprintf + a loop of fprintf + fputc('\n').
 */
#ifndef GMR1_R219_LOGGING_H
#define GMR1_R219_LOGGING_H
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
static int r219_log_verbose=0;
static FILE *r219_machine_fp=NULL;
static int r219_log_last_visible=0;
static void r219_machine_close(void)
{
    if (r219_machine_fp) {
        if (fclose(r219_machine_fp)) {
            fputs("[ERROR] closing machine evidence file failed\n",stderr);
            /* An incomplete machine report must never be accepted as success. */
            _Exit(EXIT_FAILURE);
        }
        r219_machine_fp=NULL;
    }
}
/* Keep true faults visible even when their wording is lower case.
 * Do not treat per-frame FEC/DEMOD failures as program failures: those are
 * expected radio diagnostics and must remain behind --log.
 */
static int r219_log_ci_contains(const char *s, const char *needle)
{
    const unsigned char *p=(const unsigned char *)s;
    const unsigned char *q=(const unsigned char *)needle;
    for(; *p; ++p) {
        const unsigned char *a=p,*b=q;
        while (*a && *b) {
            unsigned char x=*a,y=*b;
            if (x>='A' && x<='Z') x=(unsigned char)(x+('a'-'A'));
            if (y>='A' && y<='Z') y=(unsigned char)(y+('a'-'A'));
            if (x!=y) break;
            ++a; ++b;
        }
        if (!*b) return 1;
    }
    return 0;
}
static int r219_log_keep(const char *fmt)
{
    static const char *fault_words[]={
        " error", "error:", "[error]", " failure", "failed",
        "fatal", "invalid", " rejected", "refused", "cannot ",
        "not enough", "out of memory", "mismatch", "inconsistent",
        "warning", "warn", "not found", "out of range"
    };
    size_t i;
    if (!fmt) return 1;
    /* Ordinary radio/FEC failure statistics belong only to verbose logs. */
    if (strstr(fmt,"TCH3_FEC_ERROR") ||
        strstr(fmt,"TCH3_DEMOD_ERROR") ||
        strstr(fmt,"TCH9_DEMOD_ERROR") ||
        strstr(fmt,"SDCCH_DEMOD_ERROR") ||
        strstr(fmt,"UNAVAILABLE_IA_L2")) return 0;
    /* R6 FIX1: retain only the three bounded, final M06 evidence records
     * in QUIET. Other per-burst M06 traces remain behind --log.
     * Match the literal fprintf format prefix, not formatted parameters.
     */
    if (strncmp(fmt,"[M06 R6] HYP ",sizeof("[M06 R6] HYP ")-1)==0 ||
        strncmp(fmt,"[M06 R6] PAIR ",sizeof("[M06 R6] PAIR ")-1)==0 ||
        strncmp(fmt,"[M06 R6] DECISION ",sizeof("[M06 R6] DECISION ")-1)==0)
        return 1;
    if (strncmp(fmt,"[M06 R7] ",sizeof("[M06 R7] ")-1)==0) return 1;
    if (strncmp(fmt,"[M06 R7F1] ",sizeof("[M06 R7F1] ")-1)==0) return 1;
    if (strncmp(fmt,"[M06 R7F2] ",sizeof("[M06 R7F2] ")-1)==0) return 1;
    /* R8: one summary per native BCCH context, no per-frame spam in QUIET. */
    if (strncmp(fmt,"[R8] FCCH_VALIDATED ",sizeof("[R8] FCCH_VALIDATED ")-1)==0 ||
        strncmp(fmt,"[R8] MULTI_",sizeof("[R8] MULTI_")-1)==0 ||
        strncmp(fmt,"[R8] CONTEXT_END ",sizeof("[R8] CONTEXT_END ")-1)==0 ||
        strncmp(fmt,"[R8] RESOURCE_LIMIT ",sizeof("[R8] RESOURCE_LIMIT ")-1)==0)
        return 1;
    /* Structured I/O and source warnings are meaningful, not burst noise. */
    if (strstr(fmt,"SESSION_OUTPUT_UNAVAILABLE") ||
        strstr(fmt,"DIAG_CSV_UNAVAILABLE") ||
        strstr(fmt,"LAPSAT_CSV_UNAVAILABLE") ||
        strstr(fmt,"SDCCH_SOURCE_NOT_MATCHED") ||
        strstr(fmt,"FOLLOW_BLOCKED") ||
        strstr(fmt,"FOLLOW_UNSUPPORTED_L1")) return 1;
    if (strstr(fmt,"[!]") || strstr(fmt,"unavailable") ||
        strstr(fmt,"SESSION_START") || strstr(fmt,"SESSION_END") ||
        strstr(fmt,"Processing BCCH") ||
        strstr(fmt,"[R21.3 FAST] selected=") ||
        strstr(fmt,"[CCCH-D10] SUMMARY") ||
        strstr(fmt,"SOURCE_END") || strstr(fmt,"SUMMARY hyp=")) return 1;
    for (i=0;i<sizeof(fault_words)/sizeof(fault_words[0]);++i)
        if (r219_log_ci_contains(fmt,fault_words[i])) return 1;
    return 0;
}
static void r219_log_machine_error(void)
{
    fputs("[ERROR] writing machine evidence failed\n",stderr);
    exit(EXIT_FAILURE);
}
static int r219_log_fprintf(FILE *stream,const char *fmt,...)
{
    int ret=0;
    va_list args;
    va_start(args,fmt);
    if (stream==stderr) {
        if (r219_machine_fp) {
            va_list copy;
            va_copy(copy,args);
            if (vfprintf(r219_machine_fp,fmt,copy)<0) r219_log_machine_error();
            va_end(copy);
        }
        r219_log_last_visible=(r219_log_verbose || r219_log_keep(fmt));
        if (r219_log_last_visible) ret=vfprintf(stream,fmt,args);
    } else {
        ret=vfprintf(stream,fmt,args);
    }
    va_end(args);
    return ret;
}
/* All fputs(stderr) in the receiver are warnings/errors and must stay visible. */
static inline int r219_log_fputs(const char *message,FILE *stream)
{
    if (stream==stderr) {
        if (r219_machine_fp && fputs(message,r219_machine_fp)==EOF)
            r219_log_machine_error();
        r219_log_last_visible=1;
    }
    return fputs(message,stream);
}
static inline int r219_log_fputc(int ch,FILE *stream)
{
    if (stream==stderr) {
        if (r219_machine_fp && fputc(ch,r219_machine_fp)==EOF)
            r219_log_machine_error();
        if (!r219_log_verbose && !r219_log_last_visible)
            return (unsigned char)ch; /* suppress isolated debug fragments */
    }
    return fputc(ch,stream);
}
#endif
