/**
 * @file alg_queue.h
 * @brief 动态循环队列的数据结构与访问接口
 * @author YLING
 * @date 2026/12/20
 *
 * 通过 Queue_Data_Type 定义元素类型，提供初始化、入队、出队、查询及清空接口
 * 队列存储在初始化时动态分配，不再使用时须调用 Free_Queue 释放
 */

#ifndef ALG_QUEUE_H
#define ALG_QUEUE_H

#include <stdint.h>

// 可以自由修改这里的类型，例如 typedef int Queue_Data_Type;
typedef float Queue_Data_Type;

/**
 * @brief 动态分配的循环队列
 *
 * 队首指向下一个出队元素，队尾指向最近入队的元素。应先检查有效长度，再使用首尾下标
 */
typedef struct
{
    Queue_Data_Type *Data;  /**< 按 Queue_Data_Type 存储队列元素的动态数组 */

    uint32_t Max_Size;      /**< 队列最多可容纳的元素个数 */
    uint32_t Front;         /**< 当前队首元素在数组中的下标 */
    uint32_t Rear;          /**< 当前队尾元素在数组中的下标 */
    uint32_t Length;        /**< 当前已存储的元素个数，零表示队列为空 */
} Struct_Queue;

/**
 * @brief 初始化循环队列，动态分配存储空间
 *
 * 为 max_size 个元素分配存储并清零首尾索引和队列长度，使用结束后调用 Free_Queue
 */
void Init_Queue(Struct_Queue *queue, uint32_t max_size);

/**
 * @brief 释放队列动态分配的内存
 *
 * 释放元素数组并清零容量和长度，再次使用前需重新初始化
 */
void Free_Queue(Struct_Queue *queue);

/**
 * @brief 获取队列当前元素个数
 *
 * 返回已入队且尚未取出的元素数量，传入空指针时返回零
 */
uint32_t Get_Queue_Length(Struct_Queue *queue);

/**
 * @brief 获取队首元素的值（不出队）
 *
 * 查看下一次出队将返回的值，队列为空时返回零并保持索引不变
 */
Queue_Data_Type Get_Queue_Front(Struct_Queue *queue);

/**
 * @brief 获取队尾元素的值（不出队）
 *
 * 读取最近一次成功入队的元素，队列为空时返回零
 */
Queue_Data_Type Get_Queue_Rear(Struct_Queue *queue);

/**
 * @brief 将元素入队（插入队尾）
 *
 * 沿环形缓冲区推进队尾，队列已满时忽略本次写入
 */
void Push_Queue(Struct_Queue *queue, Queue_Data_Type data);

/**
 * @brief 将队首元素出队并返回其值
 *
 * 成功取出元素后推进队首并减少长度，队列为空时返回零
 */
Queue_Data_Type Pop_Queue(Struct_Queue *queue);

/**
 * @brief 清空队列所有元素
 *
 * 重置首尾索引和长度，保留已分配的元素数组供后续入队复用
 */
void Clear_Queue(Struct_Queue *queue);

#endif
