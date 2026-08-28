/******************************************************************************
 * Copyright (C) 2024 EternalChip, Inc.(Gmbh) or its affiliates.
 * 
 * All Rights Reserved.
 * 
 * @file Debug.h
 * 
 * @par dependencies 
 * - Debug.h
 * 
 * @author Simon | R&D Dept. | EternalChip 立芯嵌入式
 * 
 * @brief Provide all the debugging tools in this project.
 * 
 * Processing flow:
 * 
 * call directly.
 * 
 * @version V1.0 2025-2-24
 *
 * @note 1 tab == 4 spaces!
 * 
 *****************************************************************************/
#ifndef __DEBUG_H__  //Avoid repeated including same files later
#define __DEBUG_H__

//******************************** Includes *********************************//

#if RPD_DEBUG_ENABLE
#include "elog.h"
#else
/* Logging disabled: compile out every log_x / elog_hexdump call so the
 * application sources still build without RPD_DEBUG_ENABLE. */
#define log_a(...)         ((void)0)
#define log_e(...)         ((void)0)
#define log_w(...)         ((void)0)
#define log_i(...)         ((void)0)
#define log_d(...)         ((void)0)
#define log_v(...)         ((void)0)
#define elog_hexdump(...)  ((void)0)
#endif
//******************************** Includes *********************************//

//******************************** Defines **********************************//
//******************************** Defines **********************************//

//******************************** Declaring ********************************//
void Debug_Init(void);                                                       
//******************************** Declaring ********************************//

#endif /* __EC_BSP_AHT21_DRIVER_H__ */
