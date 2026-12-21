/**
 * @file alg_rotation_matrix.h
 * @brief 旋转矩阵、IMU 姿态及云台编码器数据的定义与运算接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 提供二维和三维旋转、矩阵乘法与转置、向量叉乘及底盘和云台姿态转换接口。
 * 角度使用 rad；返回的动态矩阵由调用方通过 Free_Matrix 释放。
 */


#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ROTATION_MATRIX_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ROTATION_MATRIX_H


/**
 * @brief 底盘运动控制和姿态变换共用的惯性测量数据。
 *
 * 加速度和角速度按传感器轴保存。底盘应用先扣除三轴陀螺仪静止零偏，再更新欧拉角。
 * 姿态矩阵按偏航、俯仰、横滚的顺序进行内旋，三个角均以 rad 表示。
 */
typedef struct
{
    float Accel_X;     /**< X 轴加速度，单位为 m/s²，包含重力在该轴上的分量。 */
    float Accel_Y;     /**< Y 轴加速度，单位为 m/s²，与 Z 轴分量共同确定初始横滚角。 */
    float Accel_Z;     /**< Z 轴加速度，单位为 m/s²，与另外两轴共同用于估计重力方向。 */
    float Gyro_X;      /**< 绕 X 轴的角速度，单位为 rad/s，底盘应用已扣除 X 轴零偏。 */
    float Gyro_Y;      /**< 绕 Y 轴的角速度，单位为 rad/s，底盘应用已扣除 Y 轴零偏。 */
    float Gyro_Z;      /**< 绕 Z 轴的角速度，单位为 rad/s，数据有效时用于小陀螺相位补偿。 */
    float Roll;        /**< 绕 X 轴的横滚角，单位为 rad，由更新后的姿态四元数解算。 */
    float Pitch;       /**< 绕 Y 轴的俯仰角，单位为 rad，底盘解算结果位于 [−π/2, π/2]。 */
    float Yaw;         /**< 绕 Z 轴的偏航角，单位为 rad，底盘解算跨越 ±π 时累计圈数以保持连续。 */

    float temperature; /**< BMI088 内部温度，单位为 ℃。温度读数无效时可能为 NAN。 */
} Struct_IMU_Data;

/**
 * @brief 描述云台相对底盘的两个关节机械角。
 *
 * 使用前应校正编码器零偏、电机方向与减速比。关节角描述机构之间的相对转动，不能直接用云台 IMU 的姿态角代替。
 */
typedef struct
{
    float Yaw;   /**< 云台偏航关节相对底盘的转角，单位为 rad，用于平移指令的坐标变换和跟随控制。 */
    float Pitch; /**< 云台俯仰关节相对偏航机构的转角，单位为 rad，与 Yaw 共同构造云台相对姿态矩阵。 */
    // float Roll; // RM机器人云台一般没有Roll轴，如果有请取消注释
} Struct_Gimbal_Encoder_Data;

/**
 * @brief 以连续浮点数组按行存放的动态矩阵。
 *
 * 下标从 0 开始，第 i 行第 j 列对应 data[i * columns + j]。复制结构体会共享数据指针，使用结束后只释放一次。
 */
typedef struct
{
    int rows;    /**< 矩阵行数。计算 A 与 B 的乘积时，结果行数取自 A。 */
    int columns; /**< 矩阵列数，也是从一行首元素跨到下一行所需的元素数。 */
    float *data; /**< 指向 rows × columns 个连续的 float 元素，由 Create_Matrix 分配、Free_Matrix 释放。 */
} Struct_Matrix;

/**
 * @brief 为指定行列数的矩阵分配零初始化存储区。
 *
 * 元素按行连续存放。调用方应检查 data 是否分配成功，并在使用后调用 Free_Matrix。
 */
Struct_Matrix Create_Matrix(int rows, int cols);
/**
 * @brief 释放矩阵元素占用的动态内存。
 *
 * 对持有有效数据的矩阵，释放后将 data 置空，并将行数和列数清零。
 */
void Free_Matrix(Struct_Matrix *matrix);

/**
 * @brief 构造二维平面旋转矩阵。
 *
 * 输入角 alpha 的单位为 rad。返回的 2×2 矩阵左乘列向量时，正角表示逆时针旋转。
 */
Struct_Matrix Calculate_2D_Rotation_Matrix(float alpha);
/**
 * @brief 构造绕 Z 轴的偏航旋转矩阵。
 *
 * 偏航角 alpha 用 rad 表示。返回的 3×3 矩阵作用于列向量时保持 Z 分量不变。
 */
Struct_Matrix Calculate_3D_Yaw_Matrix(float alpha);
/**
 * @brief 构造绕 Y 轴的俯仰旋转矩阵。
 *
 * 俯仰角 beta 用 rad 表示。返回的 3×3 矩阵作用于列向量时保持 Y 分量不变。
 */
Struct_Matrix Calculate_3D_Pitch_Matrix(float beta);
/**
 * @brief 构造绕 X 轴的横滚旋转矩阵。
 *
 * 横滚角 theta 用 rad 表示。返回的 3×3 矩阵作用于列向量时保持 X 分量不变。
 */
Struct_Matrix Calculate_3D_Roll_Matrix(float theta);

/**
 * @brief 构造依次绕固定 Z、Y、X 轴旋转的外旋矩阵。
 *
 * 三个输入角均以 rad 表示。对列向量，合成矩阵为 Rx(theta) · Ry(beta) · Rz(alpha)。
 */
Struct_Matrix Calculate_Extrinsic_Rotation_Matrix(float alpha, float beta, float theta);
/**
 * @brief 按偏航、俯仰、横滚顺序构造内旋矩阵。
 *
 * 三个输入角均以 rad 表示。对列向量，合成矩阵为 Rz(alpha) · Ry(beta) · Rx(theta)。
 */
Struct_Matrix Calculate_Intrinsic_Rotation_Matrix(float alpha, float beta, float theta);

/**
 * @brief 由底盘 IMU 的欧拉角构造姿态矩阵。
 *
 * 按 Yaw、Pitch、Roll 顺序进行内旋，输入单位为 rad。返回的矩阵由调用方释放。
 */
Struct_Matrix Get_Chassis_Rotation_Matrix(Struct_IMU_Data* imu_data);
/**
 * @brief 由底盘姿态估算坡面倾角。
 *
 * 使用底盘 Z 轴在水平面上的投影长度取负值，与竖直分量一起求反正切，结果单位为 rad。
 */
float Get_Slope_Pitch(Struct_IMU_Data* imu_data);
/**
 * @brief 由底盘姿态估算坡面方位角。
 *
 * 结果单位为 rad。坡面倾角正弦的绝对值不超过 1e-6 时，方位角按 0 处理。
 */
float Get_Slope_Yaw(Struct_IMU_Data* imu_data);
/**
 * @brief 计算底盘相对坡面的偏航角。
 *
 * 直接返回底盘偏航角减去坡面方位角的差值，单位为 rad，结果未做角度归一化。
 */
float Get_Chassis_Yaw_Relative_To_Slope(Struct_IMU_Data* imu_data);

/**
 * @brief 计算矩阵乘积 A · B。
 *
 * 结果另行分配，行数取自 A，列数取自 B。A 的列数与 B 的行数不匹配时返回 0×0 矩阵。
 */
Struct_Matrix Multiply_Matrix(Struct_Matrix A, Struct_Matrix B);
/**
 * @brief 合成云台相对世界坐标系的旋转矩阵。
 *
 * 将底盘姿态矩阵右乘由编码器偏航角和俯仰角构造的相对旋转矩阵，云台相对横滚角取零。
 */
Struct_Matrix Get_Gimbal_Rotation_Matrix(Struct_IMU_Data* imu_data, Struct_Gimbal_Encoder_Data* encoder_data);

/**
 * @brief 生成输入矩阵的转置矩阵。
 *
 * 交换行列索引，将元素写入独立分配的结果矩阵，原矩阵保持不变。
 */
Struct_Matrix Helper_Transpose_Matrix(Struct_Matrix mat);
/**
 * @brief 计算三维列向量的叉积 a × b。
 *
 * 两个输入均应为 3×1 矩阵。任一输入尺寸不符时返回 3×1 零向量。
 */
Struct_Matrix Helper_Cross_Product(Struct_Matrix a, Struct_Matrix b);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ROTATION_MATRIX_H
