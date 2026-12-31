/**
 * @file drv_math.h
 * @brief 通用数学、字节序转换和电机协议量化接口
 * @author YLING
 * @date 2026/12/20
 *
 * 提供圆周率、限幅和绝对值宏，并声明 16 位与 32 位字节序转换函数
 * 同时声明不同位宽的数据求和函数以及 sinc 函数
 */

#ifndef DRV_MATH_H
#define DRV_MATH_H

#include <stdint.h>
#include <limits.h>
#include <math.h>
#include <float.h>

//圆周率PI
#define PI 3.14159265358979323846f

/**
 * @brief 限幅宏 (替代C++的Template)
 *
 * @param x_ptr 传入数据的指针
 * @param min 最小值
 * @param max 最大值
 */
#define MATH_CONSTRAIN(x_ptr, min, max) \
do {                                \
if (*(x_ptr) < (min)) {         \
*(x_ptr) = (min);           \
} else if (*(x_ptr) > (max)) {  \
*(x_ptr) = (max);           \
}                               \
} while (0)

/**
 * @brief 求绝对值宏 (替代C++的Template)
 *
 * @param x 传入数据
 */
#define MATH_ABS(x) (((x) > 0) ? (x) : -(x))

/**
 * @brief 按指定位宽将浮点数映射到无符号整数
 *
 * 先将输入限制在给定区间，再线性映射到 0 至 2^bits − 1。上限应大于下限，位宽取 1 至 16
 */
uint16_t float_to_uint16(float x, float x_min, float x_max, int bits);

/**
 * @brief 将浮点数映射为 32 位无符号整数
 *
 * 低于下限时返回零，高于上限时返回 UINT32_MAX。区间内使用双精度计算并四舍五入
 */
uint32_t float_to_uint32(float x, float x_min, float x_max);

/**
 * @brief 原地交换 16 位数据的字节序
 *
 * 将两个字节按高位在前的顺序组合后写回，地址应满足 16 位访问的对齐要求
 */
void Math_Endian_Reverse_16(void *Address);

/**
 * @brief 逆序复制 16 位数据
 *
 * 从源地址读取两个字节并反序写入目标地址，源与目标区域应互不重叠
 */
void Math_Endian_Reverse_16_Copy(void *Source, void *Destination);

/**
 * @brief 原地反转 32 位数据的字节序
 *
 * 将四个字节按高位在前的顺序组合后写回，地址应满足 32 位访问的对齐要求
 */
void Math_Endian_Reverse_32(void *Address);

/**
 * @brief 逆序复制 32 位数据
 *
 * 将源数据的四个字节按相反顺序写入目标区域，源与目标区域应互不重叠
 */
void Math_Endian_Reverse_32_Copy(void *Source, void *Destination);

/**
 * @brief 累加 8 位无符号数组
 *
 * Length 表示元素个数，返回累加结果的低 8 位
 */
uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length);

/**
 * @brief 累加 16 位无符号数组
 *
 * Length 按 16 位元素计数，返回累加结果的低 16 位
 */
uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length);

/**
 * @brief 累加 32 位无符号数组
 *
 * Length 按 32 位元素计数，返回累加结果的低 32 位
 */
uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length);

/**
 * @brief 计算 sin(x)/x
 *
 * 当输入绝对值不超过两倍 FLT_EPSILON 时直接返回极限值 1，避免在零点执行除法
 *
 * @param x 输入
 * @return float 输出
 */
float Math_Sinc(float x);

/**
 * @brief 将有限角度折算到 [-π, π] 之间，非有限输入安全返回 0
 */
float Math_Wrap_PI(float x);

/**
 * @brief 提取目标角速度的符号
 *
 * 正值返回 1，负值返回 −1，零返回 0，用于确定阻力补偿扭矩的方向
 */
float Math_Sign(float val);

#endif
