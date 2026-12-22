/**
*********************************************************************************************************
* Copyright (C) 2015-2021 by Tether - All Rights Reserved. *
*                                                                                                       *
* This file is part of the project. *
*                                                                                                       *
* This file can not be copied and/or distributed without the express permission
*of the project owner.   *
*********************************************************************************************************/

/**
*********************************************************************************************************
* @file   : errorcode.h
* @author : ssw
* @date   : 01 Feb 2026
* @brief  : Error code definition
*
*********************************************************************************************************
*/

#ifndef UTILS_INC_ERRORCODE_H_
#define UTILS_INC_ERRORCODE_H_

/**
*********************************************************************************************************
* @brief Error code definition
*********************************************************************************************************
*/
typedef enum {
    ERR_SUCCESS = 0,  // 成功
    ERR_FAILURE = 1,  // 一般错误
    ERR_TIMEOUT = 2,  // 超时
    ERR_INVALID = 3,  // 参数无效
    ERR_BUSY    = 6,  // 设备忙
    ERR_SKIPPED = 7,  // 已跳过，未执行
} ErrorCode;

#endif /* UTILS_INC_ERRORCODE_H_ */
