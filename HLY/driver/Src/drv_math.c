/**
 * @file drv_math.c
 * @brief 字节序转换、求和、sinc 计算及 RS05 协议量化
 * @author YLING
 * @date 2026/12/20
 *
 * 实现 16 位和 32 位数据的原地字节序反转与拷贝转换
 * 为算法层及设备驱动提供不同位宽的求和运算和 sinc 函数计算
 */

#include "drv_math.h"
#include <string.h>

/**
 * @brief 按指定位宽将浮点数映射到无符号整数
 *
 * 先将输入限制在给定区间，再线性映射到 0 至 2^bits − 1。上限应大于下限，位宽取 1 至 16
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
 * @brief 将浮点数映射为 32 位无符号整数
 *
 * 低于下限时返回零，高于上限时返回 UINT32_MAX。区间内使用双精度计算并四舍五入
 *
 * @param x       待映射的输入值
 * @param x_min   浮点数最小值
 * @param x_max   浮点数最大值
 * @return uint32_t 映射后的 32 位整数 (范围: 0 ~ 4294967295)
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
 * @brief 原地交换 16 位数据的字节序
 *
 * 将两个字节按高位在前的顺序组合后写回，地址应满足 16 位访问的对齐要求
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
 * @brief 逆序复制 16 位数据
 *
 * 从源地址读取两个字节并反序写入目标地址，源与目标区域应互不重叠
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
 * @brief 原地反转 32 位数据的字节序
 *
 * 将四个字节按高位在前的顺序组合后写回，地址应满足 32 位访问的对齐要求
 *
 * @param Address 地址
 */
void Math_Endian_Reverse_32(void *Address)
{
    uint8_t *temp_address_8 = (uint8_t *)Address;
    uint32_t *temp_address_32 = (uint32_t *)Address;
    *temp_address_32 = (uint32_t)((temp_address_8[0] << 24) | (temp_address_8[1] << 16) |
                                  (temp_address_8[2] << 8) | temp_address_8[3]);
}

/**
 * @brief 逆序复制 32 位数据
 *
 * 将源数据的四个字节按相反顺序写入目标区域，源与目标区域应互不重叠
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
 * @brief 累加 8 位无符号数组
 *
 * Length 表示元素个数，返回累加结果的低 8 位
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint8_t 结果
 */
uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length)
{
    uint8_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return sum;
}

/**
 * @brief 累加 16 位无符号数组
 *
 * Length 按 16 位元素计数，返回累加结果的低 16 位
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint16_t 结果
 */
uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length)
{
    uint16_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return sum;
}

/**
 * @brief 累加 32 位无符号数组
 *
 * Length 按 32 位元素计数，返回累加结果的低 32 位
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint32_t 结果
 */
uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return sum;
}

/**
 * @brief 计算 sin(x)/x
 *
 * 当输入绝对值不超过两倍 FLT_EPSILON 时直接返回极限值 1，避免在零点执行除法
 *
 * @param x 输入
 * @return float 输出
 */
float Math_Sinc(float x)
{
    //分母为0则按极限求法
    if (fabsf(x) <= 2.0f * FLT_EPSILON)
    {
        return 1.0f;
    }

    return sinf(x) / x;
}

/**
 * @brief 将有限角度折算到 [-π, π] 之间，非有限输入安全返回 0
 */
float Math_Wrap_PI(float x)
{
    if (!isfinite(x))
    {
        return 0.0f;
    }

    x = fmodf(x, 6.28318531f);
    if (x > 3.14159265f)
    {
        x -= 6.28318531f;
    }
    else if (x < -3.14159265f)
    {
        x += 6.28318531f;
    }
    return x;
}

/**
 * @brief 提取目标角速度的符号
 *
 * 正值返回 1，负值返回 −1，零返回 0，用于确定阻力补偿扭矩的方向
 */
float Math_Sign(float val)
{
    if (val > 0.0f) return 1.0f;
    if (val < 0.0f) return -1.0f;
    return 0.0f;
}
