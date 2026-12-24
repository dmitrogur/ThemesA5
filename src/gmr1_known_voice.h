#pragma once
#include <stdint.h>
#include "ks_known.h"

int gmr1_tch3_known_fields(uint16_t n_bits,
                           struct gmr1_known_field *out,
                           int max_out);
