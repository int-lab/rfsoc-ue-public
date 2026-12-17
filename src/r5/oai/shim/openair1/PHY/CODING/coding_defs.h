/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * coding_defs.h: Stand-in for OAI's header of the same name.
 */
/* crc24b is referenced by nr_segmentation's buffer path, which the job compiler never takes (NULL buffers): the R5 /
 * shim definition traps (r5o_assert). */
#ifndef R5O_CODING_DEFS_H
#define R5O_CODING_DEFS_H
#include <stdint.h>
#include <string.h>
uint32_t get_C(uint32_t B, uint32_t Kcb);
uint32_t get_K(uint32_t Zout, uint8_t BG);
uint32_t get_Kb(uint8_t BG, uint32_t B);
uint32_t get_Zout(uint32_t Kb, uint32_t Kprime);
int32_t nr_segmentation(unsigned char *input_buffer, unsigned char **output_buffers, unsigned int B, unsigned int *C,
                        unsigned int *K, unsigned int *Zout, unsigned int *F, uint8_t BG);
uint32_t crc24b(uint8_t *inPtr, int32_t bitlen);
#endif
