#include <iostream>
#include <string.h>
#include "yesense_decoder_comm.h"
#include "yesense_decoder.h"

// ===========================================================================


// ===========================================================================
namespace yesense{

yesense_decoder::yesense_decoder() : decode_buf_len(0u)
{
    memset(decode_data, 0, DATA_BUF_SIZE);
    std_out_decoder = new yis_std_out_decoder();

    cmd_info.flg        = 0u;
    cmd_info.result     = 0x00u;
    cmd_info.data_class = 0x00u;
}

yesense_decoder::~yesense_decoder()
{

}

int yesense_decoder::data_proc(unsigned char *data, unsigned int len, yis_out_data_t *result)
{   
    int ret = no_header;

    // Under the serial reader's 512-byte limit, a partial frame (at most
    // 261 bytes) always fits alongside the next read.
    if(len > DATA_BUF_SIZE - decode_buf_len)
    {
        return buf_full;
    }
    memcpy(decode_data + decode_buf_len, data, len);
    decode_buf_len += len;

    while(decode_buf_len != 0u)
    {
        ret = std_out_decoder->data_proc(decode_data, decode_buf_len, result);
        const auto *idx = std_out_decoder->msg_idx_obt();
        if(no_header == ret)
        {
            // Preserve a split 0x59 0x53 sync word across reads.
            decode_buf_len = decode_data[decode_buf_len - 1u] == 0x59 ? 1u : 0u;
            if(decode_buf_len) decode_data[0] = 0x59;
            return ret;
        }
        if(data_len_err == ret)
        {
            if(idx->st_idx) clear_buf_data(0u, idx->st_idx - 1u);
            return ret;
        }
        if(crc_err == ret)
        {
            clear_buf_data(0u, idx->st_idx);
            continue;
        }
        clear_buf_data(0u, idx->end_idx);
        return ret;
    }

    return no_header;
}

int yesense_decoder::clear_buf_data(unsigned int st_idx, unsigned int end_idx)
{
    const unsigned int cnt = end_idx - st_idx + 1u;
    memmove(decode_data + st_idx, decode_data + end_idx + 1u,
            decode_buf_len - end_idx - 1u);
    decode_buf_len -= cnt;

    return analysis_ok;
}

}
