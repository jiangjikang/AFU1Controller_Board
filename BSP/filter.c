//
// Created by Jack on 2026/6/25.
//

#include "filter.h"

#include <stdlib.h>
#include <string.h>

/**
 * @brief  初始化中值滤波器
 * @param  filter 滤波器对象指针
 * @param  len    滤波窗口长度
 * @retval None
 *
 * @note
 *         1. 为滤波器缓存区动态申请内存；
 *         2. 初始化计数器和状态标志；
 *         3. 滤波器在缓存区填满前直接输出输入值；
 *         4. len建议设置为奇数（如5、7、9、11），
 *            可获得更好的中值滤波效果。
 */
void median_filter_init(struct median_filter *filter, uint16_t len)
{
    filter->len = len;
    filter->buf = malloc(len * sizeof(int32_t));
    filter->sort_buf = malloc(len * sizeof(int32_t));
    filter->last_value = 0;
    filter->cnt = 0;
    filter->full_flag = 0;
}


/**
 * @brief  中值平均滤波
 * @param  filter 滤波器对象指针
 * @param  value  当前输入数据
 * @retval int32_t 滤波后的结果
 *
 * @details
 *         工作流程：
 *         1. 将新采样值写入环形缓冲区；
 *         2. 缓冲区未填满时直接返回当前值；
 *         3. 缓冲区填满后复制数据到临时数组；
 *         4. 对临时数组进行升序排序；
 *         5. 取中间若干个数据求平均值作为输出：
 *              - 奇数长度：取中间3个数求平均；
 *              - 偶数长度：取中间4个数求平均；
 *         6. 返回滤波结果。
 *
 * @note
 *         本算法兼具：
 *         - 中值滤波的抗脉冲干扰能力；
 *         - 均值滤波的平滑能力；
 *
 *         适用于：
 *         - ADC采样值滤波
 *         - 流量信号滤波
 *         - 压力信号滤波
 *         - 温度信号滤波
 *
 * @warning
 *         当前实现每次调用都会：
 *             malloc()
 *             free()
 *         会增加CPU开销并产生内存碎片。
 *
 *         对于STM32长期运行系统，
 *         建议在初始化时申请一次临时缓存区，
 *         避免频繁动态分配内存。
 */
int32_t median_filter(struct median_filter *filter, int32_t value)
{
    uint16_t i, j;
    int32_t temp;

    if ((filter->buf == NULL) || (filter->sort_buf == NULL))
    {
        filter->last_value = value;
        return value;
    }

    filter->buf[filter->cnt++] = value;

    if((filter->full_flag == 0) && (filter->cnt >= filter->len))
    {
        filter->full_flag = 1;
    }

    if (filter->full_flag != 1)    // 数据开始未填满输出实时值
    {
        return value;
    }

    if(filter->cnt >= filter->len)
    {
        filter->cnt = 0;
    }

    memcpy(filter->sort_buf,filter->buf,filter->len * sizeof(int32_t));

    for (i = 0; i < filter->len - 1; i++)
    {
        for (j = 0; j < filter->len - i - 1; j++)
        {
            if (filter->sort_buf[j] > filter->sort_buf[j + 1])
            {
                temp = filter->sort_buf[j];
                filter->sort_buf[j] = filter->sort_buf[j + 1];
                filter->sort_buf[j + 1] = temp;
            }
        }
    }

    uint16_t mid_index = (filter->len - 1) >> 1;
    if((filter->len & 0x01) > 0)
    {
        filter->last_value = ( filter->sort_buf[mid_index-1] + filter->sort_buf[mid_index] + filter->sort_buf[mid_index+1] )/3;
    }
    else
    {
        filter->last_value = (filter->sort_buf[mid_index-1] + filter->sort_buf[mid_index] + filter->sort_buf[mid_index + 1] + filter->sort_buf[mid_index + 2]) >> 2;
    }

    return filter->last_value;
}
