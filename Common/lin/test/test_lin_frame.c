/* PC unit tests for lin_frame. Build: gcc -std=c99 -Wall -Wextra -Werror -I.. test_lin_frame.c ../lin_frame.c */
#include <stdio.h>
#include <string.h>
#include "lin_frame.h"

static int g_fail = 0, g_n = 0;
#define CHECK(c) do { g_n++; if (!(c)) { g_fail++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

int main(void)
{
    /* PID values for the LIN 2.x protected identifier table (checked against the spec table
       and an independent Python implementation). */
    static const struct { uint8_t id, pid; } pidtab[] = {
        {0x00,0x80},{0x01,0xC1},{0x02,0x42},{0x03,0x03},{0x10,0x50},{0x11,0x11},
        {0x12,0x92},{0x13,0xD3},{0x3C,0x3C},{0x3D,0x7D},{0x3E,0xFE},{0x3F,0xBF}
    };
    unsigned i;
    for (i = 0; i < sizeof pidtab / sizeof pidtab[0]; i++) {
        CHECK(lin_protected_id(pidtab[i].id) == pidtab[i].pid);
    }
    /* round trip + parity error detection for all 64 ids */
    for (i = 0; i <= 0x3F; i++) {
        uint8_t pid = lin_protected_id((uint8_t)i), id = 0xAA;
        CHECK(lin_id_from_pid(pid, &id) == LIN_OK && id == i);
        CHECK(lin_id_from_pid((uint8_t)(pid ^ 0x40), &id) == LIN_ERR_PARITY);  /* flip P0 */
        CHECK(lin_id_from_pid((uint8_t)(pid ^ 0x80), &id) == LIN_ERR_PARITY);  /* flip P1 */
        CHECK(lin_id_from_pid((uint8_t)(pid ^ 0x01), &id) == LIN_ERR_PARITY);  /* flip data bit */
    }
    /* checksum: LIN spec style example, classic: data 4A 55 93 E5 -> 0xE6 */
    {
        const uint8_t d[4] = {0x4A,0x55,0x93,0xE5};
        CHECK(lin_checksum(0x00, d, 4, LIN_CHECKSUM_CLASSIC) == 0xE6);
        /* enhanced, PID 0xDF (id 0x1F... any) cross-checked by independent calc below */
        CHECK(lin_checksum(0x4A, d, 4, LIN_CHECKSUM_ENHANCED) == (uint8_t)~(((0x4A+0x4A+0x55+0x93+0xE5) & 0xFF) + ((0x4A+0x4A+0x55+0x93+0xE5) >> 8)));
    }
    /* model per id */
    CHECK(lin_checksum_model_for_id(0x13) == LIN_CHECKSUM_ENHANCED);
    CHECK(lin_checksum_model_for_id(0x3B) == LIN_CHECKSUM_ENHANCED);
    CHECK(lin_checksum_model_for_id(0x3C) == LIN_CHECKSUM_CLASSIC);
    CHECK(lin_checksum_model_for_id(0x3D) == LIN_CHECKSUM_CLASSIC);
    /* header */
    { uint8_t h[2]; CHECK(lin_build_header(0x13,h)==LIN_OK && h[0]==0x55 && h[1]==0xD3);
      CHECK(lin_build_header(0x40,h)==LIN_ERR_ARG); CHECK(lin_build_header(0x01,NULL)==LIN_ERR_ARG); }
    /* response build/parse round trip, all lengths 1..8, and single bit corruption detected */
    {
        uint8_t data[8] = {0x12,0xFF,0x00,0x80,0xFE,0x01,0x7F,0xA5}, out[9], back[8], olen, blen;
        uint8_t pid = lin_protected_id(0x13);
        unsigned len, b;
        for (len = 1; len <= 8; len++) {
            CHECK(lin_build_response(pid,data,(uint8_t)len,LIN_CHECKSUM_ENHANCED,out,sizeof out,&olen)==LIN_OK && olen==len+1);
            memset(back,0,sizeof back);
            CHECK(lin_parse_response(pid,out,olen,LIN_CHECKSUM_ENHANCED,back,sizeof back,&blen)==LIN_OK && blen==len && memcmp(back,data,len)==0);
            for (b = 0; b < olen*8u; b++) {   /* every single-bit error must be caught */
                uint8_t bad[9]; memcpy(bad,out,olen); bad[b/8] ^= (uint8_t)(1u<<(b%8));
                CHECK(lin_parse_response(pid,bad,olen,LIN_CHECKSUM_ENHANCED,back,sizeof back,&blen)==LIN_ERR_CHECKSUM);
            }
        }
        CHECK(lin_build_response(pid,data,0,LIN_CHECKSUM_ENHANCED,out,sizeof out,&olen)==LIN_ERR_ARG);
        CHECK(lin_build_response(pid,data,9,LIN_CHECKSUM_ENHANCED,out,sizeof out,&olen)==LIN_ERR_ARG);
        CHECK(lin_build_response(pid,data,8,LIN_CHECKSUM_ENHANCED,out,8,&olen)==LIN_ERR_ARG);
        CHECK(lin_parse_response(pid,out,1,LIN_CHECKSUM_ENHANCED,back,8,&blen)==LIN_ERR_LENGTH);
        CHECK(lin_parse_response(pid,out,10,LIN_CHECKSUM_ENHANCED,back,8,&blen)==LIN_ERR_LENGTH);
        /* classic vs enhanced must differ -> wrong model rejected */
        lin_build_response(pid,data,2,LIN_CHECKSUM_ENHANCED,out,sizeof out,&olen);
        CHECK(lin_parse_response(pid,out,olen,LIN_CHECKSUM_CLASSIC,back,8,&blen)==LIN_ERR_CHECKSUM);
    }
    printf("%d checks, %d failed\n", g_n, g_fail);
    return g_fail ? 1 : 0;
}
