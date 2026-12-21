/**
 * @file drv_math.h
 * @brief 通用数学、字节序转换和电机协议量化接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 提供圆周率、限幅和绝对值宏，并声明 16 位与 32 位字节序转换函数。
 * 同时声明不同位宽的数据求和函数以及 sinc 函数。
 */

#ifndef DRV_MATH_H
#define DRV_MATH_H


#include <stdint.h>
#include <limits.h>
#include <math.h>
#include <float.h>

/**
 * @brief 将指针指向的值限制在给定区间内。
 *
 * 越界时直接修改原值，参数可能被多次求值，应避免使用带副作用的表达式。
 *
 * @param x_ptr 待限幅数据的指针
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
 * @brief 取输入值的绝对值。
 *
 * 参数会在判断符号和返回结果时分别求值，应避免传入自增等带副作用的表达式。
 *
 * @param x 待计算的数据
 */
#define MATH_ABS(x) (((x) > 0) ? (x) : -(x))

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
uint16_t float_to_uint16(float x, float x_min, float x_max, int bits);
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
uint32_t float_to_uint32(float x, float x_min, float x_max);

/* C语言不支持函数重载，修改了带源/目标地址参数的函数名称 */
/**
 * @brief 原地交换 16 位数据的两个字节。
 *
 * Address 应指向可按 uint16_t 访问的可写存储区，转换结果覆盖原数据。
 */
void Math_Endian_Reverse_16(void *Address);
/**
 * @brief 将源数据的两个字节逆序复制到目标地址。
 *
 * 源区与目标区各需至少两个字节，且应互不重叠。需要原地转换时使用 Math_Endian_Reverse_16。
 */
void Math_Endian_Reverse_16_Copy(void *Source, void *Destination);
/**
 * @brief 原地反转 32 位数据的字节顺序。
 *
 * Address 应指向可按 uint32_t 访问的可写存储区，转换结果覆盖原数据。
 */
void Math_Endian_Reverse_32(void *Address);
/**
 * @brief 将源数据的四个字节逆序复制到目标地址。
 *
 * 源区与目标区各需至少四个字节，且应互不重叠。需要原地转换时使用 Math_Endian_Reverse_32。
 */
void Math_Endian_Reverse_32_Copy(void *Source, void *Destination);

/**
 * @brief 累加 8 位无符号数组的元素。
 *
 * 从 Address 开始读取 Length 个元素，返回累加结果的低 8 位。长度为零时返回 0。
 */
uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length);
/**
 * @brief 累加 16 位无符号数组的元素。
 *
 * Length 表示 uint16_t 元素的个数，返回累加结果的低 16 位。
 */
uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length);
/**
 * @brief 累加 32 位无符号数组的元素。
 *
 * Length 表示 uint32_t 元素的个数，返回累加结果的低 32 位。
 */
uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length);

/**
 * @brief 计算 sin(x)/x 的值。
 *
 * 当 x 的绝对值不超过 2 倍 FLT_EPSILON 时直接返回极限值 1，避免在原点除以零。
 */
float Math_Sinc(float x);


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <limits.h>
#include <math.h>
#include <float.h>

//圆周率PI
#define PI 3.14159265358979323846f



#ifdef __cplusplus
}
#endif

#endif
