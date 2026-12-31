/**
 * @file alg_queue.c
 * @brief 动态循环队列的存储管理与先进先出操作实现
 * @author YLING
 * @date 2026/12/20
 *
 * 维护首尾索引和元素数量，队列满时忽略入队，空队列读取或出队返回零值
 * Clear_Queue 仅清空逻辑状态，Free_Queue 负责释放动态存储
 */

#include "alg_queue.h"
#include <stdlib.h>
#include <string.h>

/**
 * @brief 初始化循环队列，动态分配存储空间
 *
 * 为 max_size 个元素分配存储并清零首尾索引和队列长度，使用结束后调用 Free_Queue
 *
 * @param queue    队列结构体指针
 * @param max_size 队列最大容量（元素个数，必须 > 0）
 */
void Init_Queue(Struct_Queue *queue, uint32_t max_size)
{
    if (queue == NULL || max_size == 0) return;

    queue->Max_Size = max_size;
    queue->Front = 0;
    queue->Rear = 0;
    queue->Length = 0;
    queue->Data = (Queue_Data_Type *)calloc(max_size, sizeof(Queue_Data_Type));
}

/**
 * @brief 释放队列动态分配的内存
 *
 * 释放元素数组并清零容量和长度，再次使用前需重新初始化
 *
 * @param queue 队列结构体指针
 */
void Free_Queue(Struct_Queue *queue)
{
    if (queue != NULL)
    {
        if (queue->Data != NULL)
        {
            free(queue->Data);
            queue->Data = NULL;
        }
        queue->Max_Size = 0;
        queue->Length = 0;
    }
}

/**
 * @brief 获取队列当前元素个数
 *
 * 返回已入队且尚未取出的元素数量，传入空指针时返回零
 *
 * @param queue 队列结构体指针
 * @return uint32_t 队列中已存储的元素个数，queue 为空时返回 0
 */
uint32_t Get_Queue_Length(Struct_Queue *queue)
{
    return (queue != NULL) ? queue->Length : 0;
}

/**
 * @brief 获取队首元素的值（不出队）
 *
 * 查看下一次出队将返回的值，队列为空时返回零并保持索引不变
 *
 * @param queue 队列结构体指针
 * @return Queue_Data_Type 队首元素的值
 */
Queue_Data_Type Get_Queue_Front(Struct_Queue *queue)
{
    if (queue == NULL || queue->Data == NULL || queue->Length == 0) return (Queue_Data_Type)0;
    return queue->Data[queue->Front];
}

/**
 * @brief 获取队尾元素的值（不出队）
 *
 * 读取最近一次成功入队的元素，队列为空时返回零
 *
 * @param queue 队列结构体指针
 * @return Queue_Data_Type 队尾元素的值
 */
Queue_Data_Type Get_Queue_Rear(Struct_Queue *queue)
{
    if (queue == NULL || queue->Data == NULL || queue->Length == 0) return (Queue_Data_Type)0;
    return queue->Data[queue->Rear];
}

/**
 * @brief 将元素入队（插入队尾）
 *
 * 沿环形缓冲区推进队尾，队列已满时忽略本次写入
 *
 * @param queue 队列结构体指针
 * @param data  要入队的元素
 */
void Push_Queue(Struct_Queue *queue, Queue_Data_Type data)
{
    if (queue == NULL || queue->Data == NULL || queue->Length == queue->Max_Size)
    {
        return;
    }
    else
    {
        if (queue->Length == 0)
        {
            queue->Front = 0;
            queue->Rear = 0;
        }
        else
        {
            queue->Rear = (queue->Rear + 1) % queue->Max_Size;
        }

        queue->Data[queue->Rear] = data;
        queue->Length++;
    }
}

/**
 * @brief 将队首元素出队并返回其值
 *
 * 成功取出元素后推进队首并减少长度，队列为空时返回零
 *
 * @param queue 队列结构体指针
 * @return Queue_Data_Type 被移除的队首元素值
 */
Queue_Data_Type Pop_Queue(Struct_Queue *queue)
{
    if (queue == NULL || queue->Data == NULL || queue->Length == 0)
    {
        return (Queue_Data_Type)0;
    }

    Queue_Data_Type temp = queue->Data[queue->Front];

    queue->Front = (queue->Front + 1) % queue->Max_Size;
    queue->Length--;

    return temp;
}

/**
 * @brief 清空队列所有元素
 *
 * 重置首尾索引和长度，保留已分配的元素数组供后续入队复用
 *
 * @param queue 队列结构体指针
 */
void Clear_Queue(Struct_Queue *queue)
{
    if (queue != NULL)
    {
        queue->Front = 0;
        queue->Rear = 0;
        queue->Length = 0;
    }
}

