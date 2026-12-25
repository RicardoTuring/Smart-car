/*********************************************************************************************************************
* 文件名称          common_typedef.h
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-14
* 修改记录
* 功能描述          公共定义：统一的数据类型别名、布尔量、函数返回状态枚举
* 说明              本文件只定义类型与枚举，没有函数实体，因此不需要加入工程编译，
*                   各驱动源文件直接 #include 本头文件即可。
*********************************************************************************************************************/

#ifndef _COMMON_TYPEDEF_H_
#define _COMMON_TYPEDEF_H_

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdio.h>

/*********************************************************************************************************************
*                                              类型别名定义
*********************************************************************************************************************/

typedef unsigned char       uint8;                  // 无符号 8 位
typedef unsigned short      uint16;                 // 无符号 16 位
typedef unsigned int        uint32;                 // 无符号 32 位
typedef unsigned long long  uint64;                 // 无符号 64 位

typedef signed char         int8;                   // 有符号 8 位
typedef signed short        int16;                  // 有符号 16 位
typedef signed int          int32;                  // 有符号 32 位
typedef signed long long    int64;                  // 有符号 64 位

typedef volatile uint8      vuint8;                 // 易变无符号 8 位
typedef volatile uint16     vuint16;                // 易变无符号 16 位
typedef volatile uint32     vuint32;                // 易变无符号 32 位

typedef unsigned char       boolean;                // 布尔量

#ifndef TRUE
#define TRUE                (1)                     // 逻辑真
#endif

#ifndef FALSE
#define FALSE               (0)                     // 逻辑假
#endif

#define ENABLE_STATE        (1)                     // 使能（避免与标准外设库的 ENABLE 冲突，单独取名）
#define DISABLE_STATE       (0)                     // 禁止

/*********************************************************************************************************************
*                                              枚举定义
*********************************************************************************************************************/

/**
 * @brief 函数统一返回状态
 * @note  各驱动函数统一用该枚举表示执行结果，成功返回 STATUS_OK
 */
typedef enum
{
    STATUS_OK       = 0,                            // 成功，无错误
    STATUS_ERROR    = 1,                            // 失败，通用错误
    STATUS_PARAM    = 2,                            // 失败，入参非法
    STATUS_TIMEOUT  = 3,                            // 失败，等待超时
    STATUS_BUSY     = 4,                            // 忙：上一次操作尚未完成
} status_enum;

#endif /* _COMMON_TYPEDEF_H_ */
