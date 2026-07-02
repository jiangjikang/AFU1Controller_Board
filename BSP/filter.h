//
// Created by Jack on 2026/6/25.
//

#ifndef AFU1_CAIL_BOARD_FILTER_H
#define AFU1_CAIL_BOARD_FILTER_H

#include <stdint.h>

struct median_filter
{
    int32_t *buf;
    int32_t *sort_buf;
    int32_t len;
    int32_t last_value;
    uint16_t cnt;
    uint8_t full_flag;
};




void median_filter_init(struct median_filter *filter, uint16_t len);
int32_t median_filter(struct median_filter *filter, int32_t value);


#endif //AFU1_CAIL_BOARD_FILTER_H
