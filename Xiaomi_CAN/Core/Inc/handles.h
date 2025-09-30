/*
 * handles.h
 *
 *  Created on: Sep 11, 2025
 *      Author: trung
 */

#ifndef INC_HANDLES_H_
#define INC_HANDLES_H_

extern CAN_HandleTypeDef hcan2;  // <-- brings in the global from main.c'
extern CAN_HandleTypeDef hcan1;  // <-- brings in the global from main.c
extern UART_HandleTypeDef huart2;
#endif /* INC_HANDLES_H_ */
