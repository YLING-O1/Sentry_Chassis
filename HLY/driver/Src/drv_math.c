/**
 * @file drv_math.c
 * @brief 浮点数量化、字节序转换、无符号数组求和与 sinc 计算。
 * @author YLING
 * @date 2026/12/20
 *
 * 提供原地交换字节和逆序复制两种接口，分别处理 16 位或 32 位数据。
 * 求和长度按元素计数，返回值与输入元素的位宽一致。
 */

#include "drv_math.h"
#include <string.h>

/**
 * @brief 将浮点数线性量化为指定位宽的无符号值。
 *
 * 先把输入限制在 [x_min, x_max]，再映射到 [0, 2^bits − 1]。应保证 x_max 大于 x_min，bits 在 1 至 16 之间。
 *
 * @param x 待量化的浮点数。
 * @param x_min 输入区间下限。
 * @param x_max 输入区间上限。
 * @param bits 有效位数，范围为 1 至 16。
 * @return 量化后截去小数部分的无符号整数。
 */
uint16_t float_to_uint16(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;

    // 限制范围，防止溢出
    if (x < x_min) x = x_min;
    else if (x > x_max) x = x_max;

    // 线性映射计算
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/**
 * @brief 将浮点数线性量化为 32 位无符号整数。
 *
 * 输入达到上界时返回满量程，达到下界时返回零，区间内使用双精度计算并四舍五入。应保证 x_max 大于 x_min。
 *
 * @param x 待量化的浮点数。
 * @param x_min 输入区间下限。
 * @param x_max 输入区间上限。
 * @return 量化后的 32 位无符号整数，范围为 0 至 4294967295。
 */
uint32_t float_to_uint32(float x, float x_min, float x_max)
{
    // 1. 边界限制（Clamp），防止计算结果溢出 uint32_t 范围
    if (x <= x_min) return 0;
    if (x >= x_max) return 0xFFFFFFFF;

    // 2. 计算跨度
    double span = (double)x_max - (double)x_min;

    // 3. 线性映射
    // 使用 double 进行计算：(x - min) / span * (2^32 - 1)
    // 加上 0.5 是为了实现四舍五入，而不是简单的向下取整
    return (uint32_t)((((double)x - (double)x_min) * 4294967295.0 / span) + 0.5);
}

/**
 * @brief 原地交换 16 位数据的两个字节。
 *
 * Address 应指向可按 uint16_t 访问的可写存储区，转换结果覆盖原数据。
 *
 * @param Address 地址
 */
void Math_Endian_Reverse_16(void *Address)
{
    uint8_t *temp_address_8 = (uint8_t *)Address;
    uint16_t *temp_address_16 = (uint16_t *)Address;
    *temp_address_16 = (uint16_t)((temp_address_8[0] << 8) | temp_address_8[1]);
}

/**
 * @brief 将源数据的两个字节逆序复制到目标地址。
 *
 * 源区与目标区各需至少两个字节，且应互不重叠。需要原地转换时使用 Math_Endian_Reverse_16。
 *
 * @param Source 源数据地址
 * @param Destination 目标存储地址
 */
void Math_Endian_Reverse_16_Copy(void *Source, void *Destination)
{
    uint8_t *temp_source, *temp_destination;
    temp_source = (uint8_t *)Source;
    temp_destination = (uint8_t *)Destination;

    temp_destination[0] = temp_source[1];
    temp_destination[1] = temp_source[0];
}

/**
 * @brief 原地反转 32 位数据的字节顺序。
 *
 * Address 应指向可按 uint32_t 访问的可写存储区，转换结果覆盖原数据。
 *
 * @param Address 地址
 */
void Math_Endian_Reverse_32(void *Address)
{
    uint8_t *temp_address_8 = (uint8_t *)Address;
    uint32_t *temp_address_32 = (uint32_t *)Address;
    *temp_address_32 = (uint32_t)((temp_address_8[0] << 24) | (temp_address_8[1] << 16) | (temp_address_8[2] << 8) | temp_address_8[3]);
}

/**
 * @brief 将源数据的四个字节逆序复制到目标地址。
 *
 * 源区与目标区各需至少四个字节，且应互不重叠。需要原地转换时使用 Math_Endian_Reverse_32。
 *
 * @param Source 源数据地址
 * @param Destination 目标存储地址
 */
void Math_Endian_Reverse_32_Copy(void *Source, void *Destination)
{
    uint8_t *temp_source, *temp_destination;
    temp_source = (uint8_t *)Source;
    temp_destination = (uint8_t *)Destination;

    temp_destination[0] = temp_source[3];
    temp_destination[1] = temp_source[2];
    temp_destination[2] = temp_source[1];
    temp_destination[3] = temp_source[0];
}

/**
 * @brief 累加 8 位无符号数组的元素。
 *
 * 从 Address 开始读取 Length 个元素，返回累加结果的低 8 位。长度为零时返回 0。
 *
 * @param Address 起始地址
 * @param Length 待累加的元素个数。
 * @return uint8_t 结果
 */
uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length)
{
    uint8_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 累加 16 位无符号数组的元素。
 *
 * Length 表示 uint16_t 元素的个数，返回累加结果的低 16 位。
 *
 * @param Address 起始地址
 * @param Length 待累加的元素个数。
 * @return uint16_t 结果
 */
uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length)
{
    uint16_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 累加 32 位无符号数组的元素。
 *
 * Length 表示 uint32_t 元素的个数，返回累加结果的低 32 位。
 *
 * @param Address 起始地址
 * @param Length 待累加的元素个数。
 * @return uint32_t 结果
 */
uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 计算 sin(x)/x 的值。
 *
 * 当 x 的绝对值不超过 2 倍 FLT_EPSILON 时直接返回极限值 1，避免在原点除以零。
 *
 * @param x 输入
 * @return float 输出
 */
float Math_Sinc(float x)
{
    //分母为0则按极限求法，调用宏 MATH_ABS
    if (MATH_ABS(x) <= 2.0f * FLT_EPSILON)
    {
        return (1.0f);
    }

    // 在标准 C 语言中处理 float 类型的 sin 需要用 sinf
    return (sinf(x) / x);
}
