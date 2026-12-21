/**
 * @file alg_queue.h
 * @brief 动态循环队列的数据结构与访问接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过 Queue_Data_Type 定义元素类型，提供初始化、入队、出队、查询及清空接口。
 * 队列存储在初始化时动态分配，不再使用时须调用 Free_Queue 释放。
 */


#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_QUEUE_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_QUEUE_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// 可以自由修改这里的类型，例如 typedef int Queue_Data_Type;
typedef float Queue_Data_Type;

/**
 * @brief 动态分配存储区的先进先出循环队列。
 *
 * 首尾下标按容量回绕，当前长度用于区分队空和队满。清空队列保留存储区，销毁时调用 Free_Queue。
 */
typedef struct
{
    Queue_Data_Type *Data; /**< 指向连续的 Queue_Data_Type 元素数组，分配失败或释放后为 NULL。 */

    uint32_t Max_Size;     /**< 存储区能容纳的元素总数，也是首尾下标回绕时使用的模数。 */
    uint32_t Front;        /**< 队列非空时指向最早入队的元素，成功出队后按容量循环前移一位。 */
    uint32_t Rear;         /**< 队列非空时指向最近写入的元素，再次入队前先移到下一位置。 */
    uint32_t Length;       /**< 当前有效元素数。为零表示队空，达到 Max_Size 时忽略新的入队请求。 */
} Struct_Queue;

/**
 * @brief 按指定元素容量初始化循环队列。
 *
 * 容量须大于零。函数分配存储区并清零首尾索引和长度，使用前可通过 Data 判断分配是否成功。
 */
void Init_Queue(Struct_Queue *queue, uint32_t max_size);
/**
 * @brief 释放循环队列的元素存储区。
 *
 * 将 Data 置空并将容量和长度清零。再次入队前需要重新初始化。
 */
void Free_Queue(Struct_Queue *queue);
/**
 * @brief 读取队列内当前存储的元素个数。
 *
 * 返回值为已占用的元素数，传入空指针时返回 0。
 */
uint32_t Get_Queue_Length(Struct_Queue *queue);
/**
 * @brief 查看最早入队且尚未取出的元素。
 *
 * 读取后队首位置和长度保持不变。空队列返回 0，可结合队列长度区分有效零值。
 */
Queue_Data_Type Get_Queue_Front(Struct_Queue *queue);
/**
 * @brief 查看队列中最后写入的元素。
 *
 * 读取后保留队尾元素。队列为空或存储区不可用时返回 0。
 */
Queue_Data_Type Get_Queue_Rear(Struct_Queue *queue);
/**
 * @brief 将一个元素追加到循环队列尾部。
 *
 * 队尾索引到达缓冲区末端后回绕。队列已满时忽略新元素，保留原有数据。
 */
void Push_Queue(Struct_Queue *queue, Queue_Data_Type data);
/**
 * @brief 取出并移除队首元素。
 *
 * 成功时将队首索引向前移动一位，长度减 1。队列为空或存储区不可用时返回 0。
 */
Queue_Data_Type Pop_Queue(Struct_Queue *queue);
/**
 * @brief 将循环队列重置为空队列。
 *
 * 清零首尾索引和元素计数，保留已分配的存储区供后续入队使用。
 */
void Clear_Queue(Struct_Queue *queue);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_QUEUE_H
