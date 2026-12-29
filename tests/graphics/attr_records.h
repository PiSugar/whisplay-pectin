/* What command_decoder.c found in the attribute records of the last shader record it checked. */
#pragma once
#include <stdint.h>

struct attr_records {
   uint32_t count;
   uint32_t bin[16], render[16]; /* values read by the coordinate and by the vertex shader */
   uint32_t address[16], stride[16], divisor[16];
   uint32_t vpm[2]; /* the places in the VPM that the code of the two shaders reads, one bit each */
};
extern struct attr_records attr_records;
