#include "RingBuff/ringbuff.h"
#include <stdio.h>
#include <string.h>
#include "UART/uart.h"
#include "Tactics/tactics.h"
// 定义帧头和长度字段
#define FRAME_HEADER 0xAA
#define FRAME_LEN_SIZE 2

//环形缓冲区初始化
void RingBuff_Init(RingBuff_t *pRingBuff, uint8_t *pBuff, uint16_t buf_size)
{
    if(NULL == pRingBuff || NULL == pBuff)
        return;

    pRingBuff->head = 0;
    pRingBuff->tail = 0;
    pRingBuff->size = buf_size;
    pRingBuff->frameHead = 0;
    pRingBuff->frameTail = 0;
    pRingBuff->unreadFrames = 0;
    memset(pRingBuff->buffer, 0, buf_size);
    memset(pRingBuff->frameLen, 0, sizeof(pRingBuff->frameLen));
}

// 获取空闲空间
uint16_t RingBuff_GetFreeSpace(RingBuff_t *pRingBuff) 
{
    if (pRingBuff->tail >= pRingBuff->head) {
        return pRingBuff->size - (pRingBuff->tail - pRingBuff->head) - 1;
    } else {
        return pRingBuff->head - pRingBuff->tail - 1;
    }
}

// 判断缓冲区是否为空
uint8_t RingBuff_IsEmpty(RingBuff_t *pRingBuff) 
{
    return (pRingBuff->head == pRingBuff->tail);
}

// 判断缓冲区是否为满
uint8_t RingBuff_IsFull(RingBuff_t *pRingBuff) 
{
    return ((pRingBuff->tail + 1) % pRingBuff->size == pRingBuff->head);
}

// 获取当前未读数据的总字节数
uint16_t RingBuff_GetUnreadBytes(RingBuff_t *pRingBuff) 
{
    if (pRingBuff->tail >= pRingBuff->head) {
        return pRingBuff->tail - pRingBuff->head;
    } else {
        return pRingBuff->size - pRingBuff->head + pRingBuff->tail;
    }
}

// 获取当前未读帧数
uint16_t RingBuff_GetUnreadFrames(RingBuff_t *pRingBuff) 
{
    return pRingBuff->unreadFrames;
}

// 写入一帧数据
uint8_t RingBuff_WriteFrame(RingBuff_t *pRingBuff, uint8_t *pData, uint16_t len) 
{
    if (pRingBuff == NULL || pData == NULL || len == 0) return false;

    // 计算总长度（帧头 + 长度字段 + 数据）
    uint16_t totalLen = 1 + FRAME_LEN_SIZE + len;
    
    // 检查空间
    uint16_t available = RingBuff_GetFreeSpace(pRingBuff);
    if (available < len)        return false;

    // 如果帧记录已满，丢弃最旧帧
    if (pRingBuff->unreadFrames >= MAX_FRAME_RECORDS) 
    {
        // 获取最旧帧的长度
        uint16_t oldestFrameLen = pRingBuff->frameLen[pRingBuff->frameHead];
        // 移动 head 指针，丢弃最旧帧的数据
        pRingBuff->head = (pRingBuff->head + oldestFrameLen) % pRingBuff->size;
        // 更新帧记录头指针
        pRingBuff->frameHead = (pRingBuff->frameHead + 1) % MAX_FRAME_RECORDS;
        // 减少未读帧数
        pRingBuff->unreadFrames--;
    }
    
    // 写入帧头
    pRingBuff->buffer[pRingBuff->tail] = FRAME_HEADER;
    pRingBuff->tail = (pRingBuff->tail + 1) % pRingBuff->size;

    // 写入帧长度（大端序）
    pRingBuff->buffer[pRingBuff->tail] = (len >> 8) & 0xFF;
    pRingBuff->tail = (pRingBuff->tail + 1) % pRingBuff->size;
    pRingBuff->buffer[pRingBuff->tail] = len & 0xFF;
    pRingBuff->tail = (pRingBuff->tail + 1) % pRingBuff->size;
    
    // 分段写入数据
    uint16_t firstPart = pRingBuff->size - pRingBuff->tail;
    if (firstPart >= len) {
        memcpy(&pRingBuff->buffer[pRingBuff->tail], pData, len);
    } else {
        memcpy(&pRingBuff->buffer[pRingBuff->tail], pData, firstPart);
        memcpy(&pRingBuff->buffer[0], pData + firstPart, len - firstPart);
    }
    pRingBuff->tail = (pRingBuff->tail + len) % pRingBuff->size;

    // 记录帧长度
    pRingBuff->frameLen[pRingBuff->frameTail] = totalLen;
    pRingBuff->frameTail = (pRingBuff->frameTail + 1) % MAX_FRAME_RECORDS;
    pRingBuff->unreadFrames++;
    
    return true;
}

// 读取一帧数据
uint8_t RingBuff_ReadFrame(RingBuff_t *pRingBuff, uint8_t *pData, uint16_t *pLen) 
{
    if (pRingBuff == NULL || pData == NULL || pLen == NULL) 
    {
        return false;
    }

    // 检查是否有未读帧
    if (pRingBuff->unreadFrames <= 0) 
    {
        return false;
    }

    // 查找帧头
    uint16_t originalHead = pRingBuff->head;
    while (pRingBuff->buffer[pRingBuff->head] != FRAME_HEADER) 
    {
        pRingBuff->head = (pRingBuff->head + 1) % pRingBuff->size;
        if (pRingBuff->head == originalHead)
        {
            return false; // 未找到帧头
        }
    }
    
    // 读取帧长度（大端序）
    uint16_t lenPos = (pRingBuff->head + 1) % pRingBuff->size;
    uint16_t frameLen = (pRingBuff->buffer[lenPos] << 8) | pRingBuff->buffer[(lenPos + 1) % pRingBuff->size];

    *pLen = frameLen;
    
    // 校验长度
    if (frameLen == 0 || frameLen > pRingBuff->size - 3)    
    {
        return false;
    }
    
    // 移动 head 到数据起始位置
    pRingBuff->head = (pRingBuff->head + 1 + FRAME_LEN_SIZE) % pRingBuff->size;
    
    // 分段读取数据
    uint16_t firstPart = pRingBuff->size - pRingBuff->head;
    if (firstPart >= frameLen) {
        memcpy(pData, &pRingBuff->buffer[pRingBuff->head], frameLen);
    } else {
        memcpy(pData, &pRingBuff->buffer[pRingBuff->head], firstPart);
        memcpy(pData + firstPart, &pRingBuff->buffer[0], frameLen - firstPart);
    }
    pRingBuff->head = (pRingBuff->head + frameLen) % pRingBuff->size;
    
    // 更新帧记录
    pRingBuff->frameHead = (pRingBuff->frameHead + 1) % MAX_FRAME_RECORDS;
    pRingBuff->unreadFrames--;

    return true;
}
