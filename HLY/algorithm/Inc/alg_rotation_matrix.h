/**
 * @file alg_rotation_matrix.h
 * @brief 旋转矩阵、IMU 姿态及云台编码器数据的定义与运算接口
 * @author YLING
 * @date 2026/12/20
 *
 * 提供二维和三维旋转、矩阵乘法与转置、向量叉乘及底盘和云台姿态转换接口
 * 角度使用 rad；返回的动态矩阵由调用方通过 Free_Matrix 释放
 */

#ifndef ALG_ROTATION_MATRIX_H
#define ALG_ROTATION_MATRIX_H

/**
 * @brief 三轴惯性测量值、姿态角和温度
 *
 * 底盘与云台各自维护一份数据，调用方应按数据所在的坐标系使用各轴分量
 */
typedef struct
{
    //加速度计数据
    float Accel_X;      /**< X 轴加速度（m/s²） */
    float Accel_Y;      /**< Y 轴加速度（m/s²） */
    float Accel_Z;      /**< Z 轴加速度（m/s²） */

    //陀螺仪数据
    float Gyro_X;       /**< 绕 X 轴的角速度（rad/s） */
    float Gyro_Y;       /**< 绕 Y 轴的角速度（rad/s） */
    float Gyro_Z;       /**< 绕 Z 轴的角速度（rad/s） */

    //欧拉角数据
    float Roll;         /**< 横滚角（rad） */
    float Pitch;        /**< 俯仰角（rad） */
    float Yaw;          /**< 偏航角（rad），云台解算端已处理跨圈连续性 */

    float temperature;  /**< 传感器温度（℃） */
} Struct_IMU_Data;

/**
 * @brief 云台编码器换算得到的关节机械角
 *
 * 写入前应扣除零位并按安装方向和传动比换算。关节相对转角与云台 IMU 给出的姿态角采用不同参考系
 */
typedef struct
{
    float Yaw;    /**< 偏航关节相对底盘的机械角（rad） */
    float Pitch;  /**< 俯仰关节相对偏航机构的机械角（rad） */
    // float Roll; // RM机器人云台一般没有Roll轴，如果有取消注释
} Struct_Gimbal_Encoder_Data;

/**
 * @brief 按行连续存储的浮点矩阵
 *
 * 行列下标从零开始，元素偏移量为行号乘以列数再加列号。动态存储由 Free_Matrix 释放
 */
typedef struct
{
    int rows;     /**< 矩阵行数 */
    int columns;  /**< 矩阵列数，也是相邻两行起点之间的元素数 */
    float *data;  /**< 按行依次存放各元素的一维浮点数组 */
} Struct_Matrix;

/**
 * @brief 创建一个指定行数和列数的矩阵
 *
 * 按行连续分配并清零浮点数组，调用方使用结束后应调用 Free_Matrix
 */
Struct_Matrix Create_Matrix(int rows, int cols);

/**
 * @brief 释放矩阵的内存
 *
 * 释放数据区，将数据指针置空并清零行列数。传入的矩阵对象本身须有效
 */
void Free_Matrix(Struct_Matrix *matrix);

/**
 * @brief 构造二维平面旋转矩阵
 *
 * 旋转角 alpha 使用 rad，返回按行存储的 2×2 矩阵
 */
Struct_Matrix Calculate_2D_Rotation_Matrix(float alpha);

/**
 * @brief 构造绕 Z 轴的偏航旋转矩阵
 *
 * 输入角 alpha 使用 rad，返回的 3×3 矩阵保持 Z 分量不变
 */
Struct_Matrix Calculate_3D_Yaw_Matrix(float alpha);

/**
 * @brief 构造绕 Y 轴的俯仰旋转矩阵
 *
 * 输入角 beta 使用 rad，返回的 3×3 矩阵保持 Y 分量不变
 */
Struct_Matrix Calculate_3D_Pitch_Matrix(float beta);

/**
 * @brief 构造绕 X 轴的横滚旋转矩阵
 *
 * 输入角 theta 使用 rad，返回的 3×3 矩阵保持 X 分量不变
 */
Struct_Matrix Calculate_3D_Roll_Matrix(float theta);

/**
 * @brief 按固定轴 Z、Y、X 的顺序构造外旋矩阵
 *
 * 三个角度均使用 rad，对列向量的组合变换为 Rx(theta) · Ry(beta) · Rz(alpha)
 */
Struct_Matrix Calculate_Extrinsic_Rotation_Matrix(float alpha, float beta, float theta);

/**
 * @brief 按随动轴偏航、俯仰、横滚的顺序构造内旋矩阵
 *
 * 三个角度均使用 rad，矩阵乘积为 Rz(alpha) · Ry(beta) · Rx(theta)
 */
Struct_Matrix Calculate_Intrinsic_Rotation_Matrix(float alpha, float beta, float theta);

/**
 * @brief 由底盘 IMU 欧拉角构造旋转矩阵
 *
 * 依次读取 Yaw、Pitch 和 Roll（rad），按内旋约定生成 3×3 矩阵
 */
Struct_Matrix Get_Chassis_Rotation_Matrix(Struct_IMU_Data* imu_data);

/**
 * @brief 根据底盘姿态求坡面倾角
 *
 * 取旋转矩阵第三列，用水平投影长度的相反数和竖直分量计算倾角（rad）
 */
float Get_Slope_Pitch(Struct_IMU_Data* imu_data);

/**
 * @brief 根据底盘姿态求坡面朝向
 *
 * 通过坡面倾角和底盘 Z 轴的水平投影计算方位角（rad），倾角正弦接近零时返回零
 */
float Get_Slope_Yaw(Struct_IMU_Data* imu_data);

/**
 * @brief 计算底盘相对坡面的偏航角
 *
 * 从底盘偏航角中减去坡面朝向，结果以 rad 表示，保留原始角差
 */
float Get_Chassis_Yaw_Relative_To_Slope(Struct_IMU_Data* imu_data);

/**
 * @brief 计算矩阵乘积 A × B
 *
 * 结果使用独立存储。A 的列数与 B 的行数不相等时返回 0×0 矩阵
 */
Struct_Matrix Multiply_Matrix(Struct_Matrix A, Struct_Matrix B);

/**
 * @brief 由底盘姿态和云台编码器角度计算云台全局旋转矩阵
 *
 * 底盘旋转矩阵右乘云台相对旋转矩阵，云台相对横滚角取零
 */
Struct_Matrix Get_Gimbal_Rotation_Matrix(Struct_IMU_Data* imu_data, Struct_Gimbal_Encoder_Data* encoder_data);

/**
 * @brief 生成输入矩阵的转置
 *
 * 交换行列并将元素写入新矩阵，原矩阵仍由调用方管理
 */
Struct_Matrix Helper_Transpose_Matrix(Struct_Matrix mat);

/**
 * @brief 计算两个三维列向量的叉积
 *
 * 按 a × b 的顺序返回 3×1 列向量，任一输入维度不符时返回零向量
 */
Struct_Matrix Helper_Cross_Product(Struct_Matrix a, Struct_Matrix b);

#endif
