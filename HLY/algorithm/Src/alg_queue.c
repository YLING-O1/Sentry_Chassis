/**
 * @file alg_queue.c
 * @brief 动态循环队列的存储管理与先进先出操作实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 维护首尾索引和元素数量，队列满时忽略入队，空队列读取或出队返回零值。
 * Clear_Queue 仅清空逻辑状态，Free_Queue 负责释放动态存储。
 */

#include "alg_queue.h"

/**
 * @brief 按指定元素容量初始化循环队列。
 *
 * 容量须大于零。函数分配存储区并清零首尾索引和长度，使用前可通过 Data 判断分配是否成功。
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
 * @brief 释放循环队列的元素存储区。
 *
 * 将 Data 置空并将容量和长度清零。再次入队前需要重新初始化。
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
 * @brief 读取队列内当前存储的元素个数。
 *
 * 返回值为已占用的元素数，传入空指针时返回 0。
 *
 * @param queue 队列结构体指针
 * @return uint32_t 队列中已存储的元素个数，queue 为空时返回 0
 */
uint32_t Get_Queue_Length(Struct_Queue *queue)
{
    return (queue != NULL) ? queue->Length : 0;
}

/**
 * @brief 查看最早入队且尚未取出的元素。
 *
 * 读取后队首位置和长度保持不变。空队列返回 0，可结合队列长度区分有效零值。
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
 * @brief 查看队列中最后写入的元素。
 *
 * 读取后保留队尾元素。队列为空或存储区不可用时返回 0。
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
 * @brief 将一个元素追加到循环队列尾部。
 *
 * 队尾索引到达缓冲区末端后回绕。队列已满时忽略新元素，保留原有数据。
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
 * @brief 取出并移除队首元素。
 *
 * 成功时将队首索引向前移动一位，长度减 1。队列为空或存储区不可用时返回 0。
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
 * @brief 将循环队列重置为空队列。
 *
 * 清零首尾索引和元素计数，保留已分配的存储区供后续入队使用。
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

