/* lin_frame.c - see lin_frame.h. Pure C, no hardware access. */
#include "lin_frame.h"

static uint8_t lin_bit(uint8_t v, uint8_t n)
{
    return (uint8_t)((v >> n) & 1U);
}

uint8_t lin_protected_id(uint8_t id)
{
    uint8_t i  = (uint8_t)(id & LIN_ID_MAX);
    /* P0 = ID0 ^ ID1 ^ ID2 ^ ID4 ;  P1 = NOT(ID1 ^ ID3 ^ ID4 ^ ID5) */
    uint8_t p0 = (uint8_t)(lin_bit(i, 0) ^ lin_bit(i, 1) ^ lin_bit(i, 2) ^ lin_bit(i, 4));
    uint8_t p1 = (uint8_t)(lin_bit(i, 1) ^ lin_bit(i, 3) ^ lin_bit(i, 4) ^ lin_bit(i, 5) ^ 1U);
    return (uint8_t)(i | (uint8_t)(p0 << 6) | (uint8_t)(p1 << 7));
}

lin_status_t lin_id_from_pid(uint8_t pid, uint8_t *id)
{
    uint8_t i;
    if (id == NULL) { return LIN_ERR_ARG; }
    i = (uint8_t)(pid & LIN_ID_MAX);
    if (lin_protected_id(i) != pid) { return LIN_ERR_PARITY; }
    *id = i;
    return LIN_OK;
}

lin_checksum_model_t lin_checksum_model_for_id(uint8_t id)
{
    return ((id & LIN_ID_MAX) >= LIN_ID_DIAG_REQUEST) ? LIN_CHECKSUM_CLASSIC
                                                       : LIN_CHECKSUM_ENHANCED;
}

uint8_t lin_checksum(uint8_t pid, const uint8_t *data, uint8_t len, lin_checksum_model_t model)
{
    uint16_t sum = (model == LIN_CHECKSUM_ENHANCED) ? (uint16_t)pid : 0U;
    uint8_t  k;
    if (data == NULL) { len = 0U; }
    for (k = 0U; k < len; k++)
    {
        sum = (uint16_t)(sum + data[k]);
        if (sum > 0xFFU) { sum = (uint16_t)(sum - 0xFFU); }   /* carry wraps around */
    }
    return (uint8_t)(~sum & 0xFFU);
}

lin_status_t lin_build_header(uint8_t id, uint8_t out[2])
{
    if ((out == NULL) || (id > LIN_ID_MAX)) { return LIN_ERR_ARG; }
    out[0] = LIN_SYNC_BYTE;
    out[1] = lin_protected_id(id);
    return LIN_OK;
}

lin_status_t lin_build_response(uint8_t pid, const uint8_t *data, uint8_t len,
                                lin_checksum_model_t model,
                                uint8_t *out, uint8_t out_size, uint8_t *out_len)
{
    uint8_t k;
    if ((data == NULL) || (out == NULL) || (out_len == NULL)) { return LIN_ERR_ARG; }
    if ((len == 0U) || (len > LIN_DATA_MAX) || (out_size < (uint8_t)(len + 1U))) { return LIN_ERR_ARG; }
    for (k = 0U; k < len; k++) { out[k] = data[k]; }
    out[len] = lin_checksum(pid, data, len, model);
    *out_len = (uint8_t)(len + 1U);
    return LIN_OK;
}

lin_status_t lin_parse_response(uint8_t pid, const uint8_t *rx, uint8_t rx_len,
                                lin_checksum_model_t model,
                                uint8_t *data, uint8_t data_size, uint8_t *data_len)
{
    uint8_t n, k;
    if ((rx == NULL) || (data == NULL) || (data_len == NULL)) { return LIN_ERR_ARG; }
    if ((rx_len < 2U) || (rx_len > (uint8_t)(LIN_DATA_MAX + 1U))) { return LIN_ERR_LENGTH; }
    n = (uint8_t)(rx_len - 1U);
    if (data_size < n) { return LIN_ERR_ARG; }
    if (lin_checksum(pid, rx, n, model) != rx[n]) { return LIN_ERR_CHECKSUM; }
    for (k = 0U; k < n; k++) { data[k] = rx[k]; }
    *data_len = n;
    return LIN_OK;
}
