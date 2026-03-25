#ifndef _RINGBUFF_H_
#define _RINGBUFF_H_

#include <stdint.h>

#define MAX_FRAME_RECORDS   8  // 最大记录次数，可自定义修改
#define RING_BUFF_SIZE      1024


typedef struct ringBuff
{
    uint8_t buffer[RING_BUFF_SIZE];        // 数据存储区
    uint16_t head;                         // 数据头指针
    uint16_t tail;                         // 数据尾指针
    uint16_t size;                         // 缓冲区大小
    uint16_t frameLen[MAX_FRAME_RECORDS];  // 每帧数据长度记录
    uint16_t frameHead;                    // 帧记录头指针
    uint16_t frameTail;                    // 帧记录尾指针
    uint16_t unreadFrames;                 // 未读帧数
}RingBuff_t, *pRingBuff_t;

//环形缓冲区初始化
void RingBuff_Init(RingBuff_t *pRingBuff, uint8_t *pBuff, uint16_t buf_size);

// 判断缓冲区是否为空
uint8_t RingBuff_IsEmpty(RingBuff_t *pRingBuff);

// 判断缓冲区是否为满
uint8_t RingBuff_IsFull(RingBuff_t *pRingBuff);
// 获取当前未读数据的总字节数
uint16_t RingBuff_GetUnreadBytes(RingBuff_t *pRingBuff);

// 获取当前未读帧数
uint16_t RingBuff_GetUnreadFrames(RingBuff_t *pRingBuff);

// 写入一帧数据
uint8_t RingBuff_WriteFrame(RingBuff_t *pRingBuff, uint8_t *pData, uint16_t len);

// 读取一帧数据
uint8_t RingBuff_ReadFrame(RingBuff_t *pRingBuff, uint8_t *pData, uint16_t *pLen);


#endif

