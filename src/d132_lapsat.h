#ifndef D132_LAPSAT_H
#define D132_LAPSAT_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#define D132_MAX_L3 251u

enum d132_kind { D132_REJECT=0, D132_I=1, D132_S=2, D132_U=3 };
enum d132_event { D132_HEADER_INVALID, D132_CONTROL_ONLY, D132_FRAGMENT,
 D132_L3_COMPLETE, D132_DUPLICATE, D132_SEQ_GAP, D132_CONFLICT,
 D132_ORPHAN_LAST, D132_OVERFLOW, D132_SESSION_END_UNFINISHED,
 D132_RESTART_UNFINISHED, D132_UNSUPPORTED_U };
struct d132_frame {
 enum d132_kind kind;
 uint8_t sapi, sst, lpd, si, lfi, ns, nr, command;
 uint8_t data[7];
 size_t len;
};
struct d132_link { uint8_t pending[D132_MAX_L3]; size_t pending_len;
 uint8_t next_ns, last_ns, last_si, last_data[7]; size_t last_len;
 uint8_t have_last, desync; uint32_t first_fn; };
struct d132_result { enum d132_event event; uint8_t sapi, ns, nr;
 uint32_t first_fn,end_fn; uint8_t l3[D132_MAX_L3]; size_t l3_len;
 const char *status; };
struct d132_reassembler { struct d132_link links[4]; uint64_t session_id;
 uint16_t arfcn; uint8_t tn; uint8_t ready; };
void d132_begin(struct d132_reassembler *s,uint64_t sid,uint16_t arfcn,uint8_t tn);
int d132_parse(const uint8_t bits[76], struct d132_frame *out);
int d132_feed(struct d132_reassembler *s,const uint8_t bits[76],uint32_t fn,struct d132_result *out);
int d132_finish(struct d132_reassembler *s,uint8_t sapi,struct d132_result *out);
const char *d132_event_name(enum d132_event event);
void d132_write_csv(FILE *file,const struct d132_reassembler *s,const struct d132_result *r);
#endif
