/**
 * @file alg_rotation_matrix.c
 * @brief 旋转矩阵构造、坐标变换与坡面姿态计算实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 根据 IMU 姿态和云台编码器角度计算底盘及云台旋转关系，并提供矩阵基础运算。
 * 旋转角使用 rad，矩阵存储动态分配，使用结束后应释放对应矩阵。
 */

#include "alg_rotation_matrix.h"
#include <stdlib.h>
#include <math.h>

/**
 * @brief 为指定行列数的矩阵分配零初始化存储区。
 *
 * 元素按行连续存放。调用方应检查 data 是否分配成功，并在使用后调用 Free_Matrix。
 *
 * @param rows 行数
 * @param cols 列数
 * @return Struct_Matrix 创建的矩阵
 */
Struct_Matrix Create_Matrix(int rows, int cols)
{
    Struct_Matrix matrix;
    matrix.rows = rows;
    matrix.columns = cols;
    matrix.data = (float *)calloc(rows * cols, sizeof(float)); //calloc自动初始化为0
    return matrix;
}

/**
 * @brief 释放矩阵元素占用的动态内存。
 *
 * 对持有有效数据的矩阵，释放后将 data 置空，并将行数和列数清零。
 *
 * @param matrix 要释放的矩阵
 */
void Free_Matrix(Struct_Matrix *matrix)
{
    if (matrix->data != NULL)
    {
        free(matrix->data);
        matrix->data = NULL;
    }
    matrix->rows = 0;
    matrix->columns = 0;
}

/**
 * @brief 构造二维平面旋转矩阵。
 *
 * 输入角 alpha 的单位为 rad。返回的 2×2 矩阵左乘列向量时，正角表示逆时针旋转。
 *
 * @param alpha 旋转角度（弧度制）
 * @return Struct_Matrix 2x2的旋转矩阵
 */
Struct_Matrix Calculate_2D_Rotation_Matrix(float alpha)
{
    Struct_Matrix matrix = Create_Matrix(2, 2);

    matrix.data[0 * matrix.columns + 0] = cosf(alpha);
    matrix.data[0 * matrix.columns + 1] = -sinf(alpha);
    matrix.data[1 * matrix.columns + 0] = sinf(alpha);
    matrix.data[1 * matrix.columns + 1] = cosf(alpha);

    return matrix;
}

/**
 * @brief 构造绕 Z 轴的偏航旋转矩阵。
 *
 * 偏航角 alpha 用 rad 表示。返回的 3×3 矩阵作用于列向量时保持 Z 分量不变。
 *
 * @param alpha Yaw旋转角度（弧度制）
 * @return Struct_Matrix 3x3的旋转矩阵
 */
Struct_Matrix Calculate_3D_Yaw_Matrix(float alpha)
{
    Struct_Matrix matrix = Create_Matrix(3, 3);

    matrix.data[0 * matrix.columns + 0] = cosf(alpha);
    matrix.data[0 * matrix.columns + 1] = -sinf(alpha);
    matrix.data[0 * matrix.columns + 2] = 0;

    matrix.data[1 * matrix.columns + 0] = sinf(alpha);
    matrix.data[1 * matrix.columns + 1] = cosf(alpha);
    matrix.data[1 * matrix.columns + 2] = 0;

    matrix.data[2 * matrix.columns + 0] = 0;
    matrix.data[2 * matrix.columns + 1] = 0;
    matrix.data[2 * matrix.columns + 2] = 1;

    return matrix;
}

/**
 * @brief 构造绕 Y 轴的俯仰旋转矩阵。
 *
 * 俯仰角 beta 用 rad 表示。返回的 3×3 矩阵作用于列向量时保持 Y 分量不变。
 *
 * @param beta Pitch旋转角度（弧度制）
 * @return Struct_Matrix 3x3的旋转矩阵
 */
Struct_Matrix Calculate_3D_Pitch_Matrix(float beta)
{
    Struct_Matrix matrix = Create_Matrix(3, 3);

    matrix.data[0 * matrix.columns + 0] = cosf(beta);
    matrix.data[0 * matrix.columns + 1] = 0;
    matrix.data[0 * matrix.columns + 2] = sinf(beta);

    matrix.data[1 * matrix.columns + 0] = 0;
    matrix.data[1 * matrix.columns + 1] = 1;
    matrix.data[1 * matrix.columns + 2] = 0;

    matrix.data[2 * matrix.columns + 0] = -sinf(beta);
    matrix.data[2 * matrix.columns + 1] = 0;
    matrix.data[2 * matrix.columns + 2] = cosf(beta);

    return matrix;
}

/**
 * @brief 构造绕 X 轴的横滚旋转矩阵。
 *
 * 横滚角 theta 用 rad 表示。返回的 3×3 矩阵作用于列向量时保持 X 分量不变。
 *
 * @param theta Roll旋转角度（弧度制）
 * @return Struct_Matrix 3x3的旋转矩阵
 */
Struct_Matrix Calculate_3D_Roll_Matrix(float theta)
{
    Struct_Matrix matrix = Create_Matrix(3, 3);

    matrix.data[0 * matrix.columns + 0] = 1;
    matrix.data[0 * matrix.columns + 1] = 0;
    matrix.data[0 * matrix.columns + 2] = 0;

    matrix.data[1 * matrix.columns + 0] = 0;
    matrix.data[1 * matrix.columns + 1] = cosf(theta);
    matrix.data[1 * matrix.columns + 2] = -sinf(theta);

    matrix.data[2 * matrix.columns + 0] = 0;
    matrix.data[2 * matrix.columns + 1] = sinf(theta);
    matrix.data[2 * matrix.columns + 2] = cosf(theta);

    return matrix;
}

/**
 * @brief 构造依次绕固定 Z、Y、X 轴旋转的外旋矩阵。
 *
 * 三个输入角均以 rad 表示。对列向量，合成矩阵为 Rx(theta) · Ry(beta) · Rz(alpha)。
 *
 * @param alpha 绕Z轴旋转的角度（弧度制）
 * @param beta  绕Y轴旋转的角度（弧度制）
 * @param theta 绕X轴旋转的角度（弧度制）
 * @return Struct_Matrix 3x3的旋转矩阵
 */
Struct_Matrix Calculate_Extrinsic_Rotation_Matrix(float alpha, float beta, float theta)
{
    Struct_Matrix matrix = Create_Matrix(3, 3);

    float c_a = cosf(alpha), s_a = sinf(alpha);
    float c_b = cosf(beta),  s_b = sinf(beta);
    float c_t = cosf(theta), s_t = sinf(theta);

    matrix.data[0 * matrix.columns + 0] = c_b * c_a;
    matrix.data[0 * matrix.columns + 1] = -c_b * s_a;
    matrix.data[0 * matrix.columns + 2] = s_b;

    matrix.data[1 * matrix.columns + 0] = s_t * s_b * c_a + c_t * s_a;
    matrix.data[1 * matrix.columns + 1] = -s_t * s_b * s_a + c_t * c_a;
    matrix.data[1 * matrix.columns + 2] = -s_t * c_b;

    matrix.data[2 * matrix.columns + 0] = -c_t * s_b * c_a + s_t * s_a;
    matrix.data[2 * matrix.columns + 1] = c_t * s_b * s_a + s_t * c_a;
    matrix.data[2 * matrix.columns + 2] = c_t * c_b;

    return matrix;
}

/**
 * @brief 按偏航、俯仰、横滚顺序构造内旋矩阵。
 *
 * 三个输入角均以 rad 表示。对列向量，合成矩阵为 Rz(alpha) · Ry(beta) · Rx(theta)。
 *
 * @param alpha Yaw旋转角度（弧度制）
 * @param beta  Pitch旋转角度（弧度制）
 * @param theta Roll旋转角度（弧度制）
 * @return Struct_Matrix 3x3的旋转矩阵
 */
Struct_Matrix Calculate_Intrinsic_Rotation_Matrix(float alpha, float beta, float theta)
{
    Struct_Matrix matrix = Create_Matrix(3, 3);

    float c_a = cosf(alpha), s_a = sinf(alpha);
    float c_b = cosf(beta),  s_b = sinf(beta);
    float c_t = cosf(theta), s_t = sinf(theta);

    matrix.data[0 * matrix.columns + 0] = c_a * c_b;
    matrix.data[0 * matrix.columns + 1] = -s_a * c_t + c_a * s_b * s_t;
    matrix.data[0 * matrix.columns + 2] = s_a * s_t + c_a * s_b * c_t;

    matrix.data[1 * matrix.columns + 0] = s_a * c_b;
    matrix.data[1 * matrix.columns + 1] = c_a * c_t + s_a * s_b * s_t;
    matrix.data[1 * matrix.columns + 2] = -c_a * s_t + s_a * s_b * c_t;

    matrix.data[2 * matrix.columns + 0] = -s_b;
    matrix.data[2 * matrix.columns + 1] = c_b * s_t;
    matrix.data[2 * matrix.columns + 2] = c_b * c_t;

    return matrix;
}

/**
 * @brief 由底盘 IMU 的欧拉角构造姿态矩阵。
 *
 * 按 Yaw、Pitch、Roll 顺序进行内旋，输入单位为 rad。返回的矩阵由调用方释放。
 *
 * @param imu_data IMU数据结构体
 * @return Struct_Matrix 底盘旋转矩阵
 */
Struct_Matrix Get_Chassis_Rotation_Matrix(Struct_IMU_Data* imu_data)
{
    return Calculate_Intrinsic_Rotation_Matrix(imu_data->Yaw, imu_data->Pitch, imu_data->Roll);
}

/**
 * @brief 由底盘姿态估算坡面倾角。
 *
 * 使用底盘 Z 轴在水平面上的投影长度取负值，与竖直分量一起求反正切，结果单位为 rad。
 *
 * @param imu_data 底盘IMU数据结构体
 * @return float 斜坡的倾角（弧度制）
 */
float Get_Slope_Pitch(Struct_IMU_Data* imu_data)
{
    // 1. 获取底盘的旋转矩阵 C
    Struct_Matrix C = Get_Chassis_Rotation_Matrix(imu_data);

    // 2. 提取矩阵C的第三列，即z轴方向向量 c_z (c_zx, c_zy, c_zz)
    float c_zx = C.data[0 * C.columns + 2];
    float c_zy = C.data[1 * C.columns + 2];
    float c_zz = C.data[2 * C.columns + 2];

    // 3. 根据公式计算斜坡Pitch角 beta_S
    // 使用 atan2f 能够更好地处理分母为0的情况并确保值域落在正确的象限
    float beta_s = atan2f(-sqrtf(c_zx * c_zx + c_zy * c_zy), c_zz);

    // 4. 释放矩阵内存
    Free_Matrix(&C);

    return beta_s;
}

/**
 * @brief 由底盘姿态估算坡面方位角。
 *
 * 结果单位为 rad。坡面倾角正弦的绝对值不超过 1e-6 时，方位角按 0 处理。
 *
 * @param imu_data 底盘IMU数据结构体
 * @return float 斜坡的朝向（弧度制）
 */
float Get_Slope_Yaw(Struct_IMU_Data* imu_data)
{
    // 1. 获取底盘的旋转矩阵 C
    Struct_Matrix C = Get_Chassis_Rotation_Matrix(imu_data);

    // 2. 提取矩阵C的第三列，即z轴方向向量 c_z
    float c_zx = C.data[0 * C.columns + 2];
    float c_zy = C.data[1 * C.columns + 2];
    float c_zz = C.data[2 * C.columns + 2];

    // 3. 先计算出斜坡的倾角 beta_S
    float beta_s = atan2f(-sqrtf(c_zx * c_zx + c_zy * c_zy), c_zz);

    float alpha_s = 0.0f;
    float sin_beta_s = sinf(beta_s);

    // 4. 根据公式反解斜坡的 Yaw 角 alpha_S
    // 逻辑：c_zy = sin(alpha_s) * sin(beta_s)
    //      c_zx = cos(alpha_s) * sin(beta_s)
    // 防止机器在平地上（倾角接近0）导致除以0，加入容差判断
    if (fabsf(sin_beta_s) > 1e-6f)
    {
        alpha_s = atan2f(c_zy / sin_beta_s, c_zx / sin_beta_s);
    }
    else
    {
        // 如果在平地上，斜坡朝向无意义，默认返回0
        alpha_s = 0.0f;
    }

    // 5. 释放矩阵内存
    Free_Matrix(&C);

    return alpha_s;
}

/**
 * @brief 计算底盘相对坡面的偏航角。
 *
 * 直接返回底盘偏航角减去坡面方位角的差值，单位为 rad，结果未做角度归一化。
 *
 * @param imu_data 底盘IMU数据结构体
 * @return float 底盘在斜坡上的相对朝向（弧度制）
 */
float Get_Chassis_Yaw_Relative_To_Slope(Struct_IMU_Data* imu_data)
{
    // 1. 获取底盘在世界坐标系下的 Yaw 角 (alpha_C)
    float alpha_c = imu_data->Yaw;

    // 2. 调用刚才写好的函数，获取斜坡在世界坐标系下的 Yaw 角 (alpha_S)
    float alpha_s = Get_Slope_Yaw(imu_data);

    // 3. 返回两者的差值 (c - s)
    return alpha_c - alpha_s;
}

/**
 * @brief 计算矩阵乘积 A · B。
 *
 * 结果另行分配，行数取自 A，列数取自 B。A 的列数与 B 的行数不匹配时返回 0×0 矩阵。
 *
 * @param A 左矩阵
 * @param B 右矩阵
 * @return Struct_Matrix 乘积矩阵
 */
Struct_Matrix Multiply_Matrix(Struct_Matrix A, Struct_Matrix B)
{
    // 确保矩阵维度可以相乘 (A的列数等于B的行数)
    if (A.columns != B.rows)
    {
        // 返回一个空矩阵作为错误处理
        return Create_Matrix(0, 0);
    }

    Struct_Matrix result = Create_Matrix(A.rows, B.columns);

    for (int i = 0; i < A.rows; i++)
    {
        for (int j = 0; j < B.columns; j++)
        {
            float sum = 0.0f;
            for (int k = 0; k < A.columns; k++)
            {
                sum += A.data[i * A.columns + k] * B.data[k * B.columns + j];
            }
            result.data[i * result.columns + j] = sum;
        }
    }

    return result;
}

/**
 * @brief 合成云台相对世界坐标系的旋转矩阵。
 *
 * 将底盘姿态矩阵右乘由编码器偏航角和俯仰角构造的相对旋转矩阵，云台相对横滚角取零。
 *
 * @param imu_data     底盘IMU数据结构体指针
 * @param encoder_data 云台电机编码器数据结构体指针
 * @return Struct_Matrix 云台在世界坐标系下的旋转矩阵 G
 */
Struct_Matrix Get_Gimbal_Rotation_Matrix(Struct_IMU_Data* imu_data, Struct_Gimbal_Encoder_Data* encoder_data)
{
    // 1. 获取底盘相对于世界坐标系的旋转矩阵 C
    Struct_Matrix C = Get_Chassis_Rotation_Matrix(imu_data);

    // 2. 获取云台相对于底盘的旋转矩阵 ^C G
    // 云台转动属于内旋
    // 通常步兵机器人的云台只具有 Yaw 和 Pitch 两个自由度，因此 Roll 传入 0.0f。
    // 如果您的云台有 Roll 轴，请将 0.0f 替换为 encoder_data->Roll
    Struct_Matrix C_G = Calculate_Intrinsic_Rotation_Matrix(encoder_data->Yaw, encoder_data->Pitch, 0.0f);

    // 3. 计算云台相对于世界坐标系的旋转矩阵 G = C * ^C G
    Struct_Matrix G = Multiply_Matrix(C, C_G);

    // 4. 释放过程中产生的中间矩阵内存，防止内存泄漏
    Free_Matrix(&C);
    Free_Matrix(&C_G);

    // 5. 返回最终的云台旋转矩阵
    return G;
}

/**
 * @brief 生成输入矩阵的转置矩阵。
 *
 * 交换行列索引，将元素写入独立分配的结果矩阵，原矩阵保持不变。
 */
Struct_Matrix Helper_Transpose_Matrix(Struct_Matrix mat)
{
    Struct_Matrix res = Create_Matrix(mat.columns, mat.rows);
    for (int i = 0; i < mat.rows; i++)
    {
        for (int j = 0; j < mat.columns; j++)
        {
            res.data[j * res.columns + i] = mat.data[i * mat.columns + j];
        }
    }
    return res;
}

/**
 * @brief 计算三维列向量的叉积 a × b。
 *
 * 两个输入均应为 3×1 矩阵。任一输入尺寸不符时返回 3×1 零向量。
 */
Struct_Matrix Helper_Cross_Product(Struct_Matrix a, Struct_Matrix b)
{
    Struct_Matrix res = Create_Matrix(3, 1);
    if (a.rows == 3 && a.columns == 1 && b.rows == 3 && b.columns == 1)
    {
        res.data[0] = a.data[1] * b.data[2] - a.data[2] * b.data[1];
        res.data[1] = a.data[2] * b.data[0] - a.data[0] * b.data[2];
        res.data[2] = a.data[0] * b.data[1] - a.data[1] * b.data[0];
    }
    return res;
}
