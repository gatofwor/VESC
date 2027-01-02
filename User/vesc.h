#ifndef VESC_H
#define VESC_H

#include "fdcan.h"

typedef enum
{
	CAN_PACKET_SET_DUTY 					= 0,
	CAN_PACKET_SET_CURRENT 					= 1,
	CAN_PACKET_SET_CURRENT_BRAKE 			= 2,//刹车阻尼，软刹车
	CAN_PACKET_SET_RPM 						= 3,
	CAN_PACKET_SET_POS 						= 4,
	CAN_PACKET_FILL_RX_BUFFER 				= 5,
	CAN_PACKET_FILL_RX_BUFFER_LONG 			= 6,
	CAN_PACKET_PROCESS_RX_BUFFER 			= 7,
	CAN_PACKET_PROCESS_SHORT_BUFFER 		= 8,
	CAN_PACKET_STATUS_1 					= 9,
	CAN_PACKET_SET_CURRENT_REL 				= 10,
	CAN_PACKET_SET_CURRENT_BRAKE_REL 		= 11,
	CAN_PACKET_SET_CURRENT_HANDBRAKE 		= 12,//手刹，急刹，可以保持锁死(刹车20A差不多)
	CAN_PACKET_SET_CURRENT_HANDBRAKE_REL 	= 13,
	CAN_PACKET_STATUS_2 					= 14,
	CAN_PACKET_STATUS_3 					= 15,
	CAN_PACKET_STATUS_4 					= 16,
	CAN_PACKET_PING 						= 17,
	CAN_PACKET_PONG 						= 18,
	CAN_PACKET_DETECT_APPLY_ALL_FOC 		= 19,
	CAN_PACKET_DETECT_APPLY_ALL_FOC_RES 	= 20,
	CAN_PACKET_CONF_CURRENT_LIMITS 			= 21,
	CAN_PACKET_CONF_STORE_CURRENT_LIMITS 	= 22,
	CAN_PACKET_CONF_CURRENT_LIMITS_IN 		= 23,
	CAN_PACKET_CONF_STORE_CURRENT_LIMITS_IN = 24,
	CAN_PACKET_CONF_FOC_ERPMS 				= 25,
	CAN_PACKET_CONF_STORE_FOC_ERPMS 		= 26,
	CAN_PACKET_STATUS_5 					= 27,
	CAN_PACKET_POLL_TS5700N8501_STATUS 		= 28,
	CAN_PACKET_CONF_BATTERY_CUT 			= 29,
	CAN_PACKET_CONF_STORE_BATTERY_CUT 		= 30,
	CAN_PACKET_SHUTDOWN 					= 31,
	CAN_PACKET_IO_BOARD_ADC_1_TO_4 			= 32,
	CAN_PACKET_IO_BOARD_ADC_5_TO_8 			= 33,
	CAN_PACKET_IO_BOARD_ADC_9_TO_12 		= 34,
	CAN_PACKET_IO_BOARD_DIGITAL_IN 			= 35,
	CAN_PACKET_IO_BOARD_SET_OUTPUT_DIGITAL 	= 36,
	CAN_PACKET_IO_BOARD_SET_OUTPUT_PWM 		= 37,
	CAN_PACKET_BMS_V_TOT 					= 38,
	CAN_PACKET_BMS_I 						= 39,
	CAN_PACKET_BMS_AH_WH 					= 40,
	CAN_PACKET_BMS_V_CELL 					= 41,
	CAN_PACKET_BMS_BAL 						= 42,
	CAN_PACKET_BMS_TEMPS 					= 43,
	CAN_PACKET_BMS_HUM 						= 44,
	CAN_PACKET_BMS_SOC_SOH_TEMP_STAT 		= 45,
	CAN_PACKET_PSW_STAT 					= 46,
	CAN_PACKET_PSW_SWITCH 					= 47,
	CAN_PACKET_BMS_HW_DATA_1 				= 48,
	CAN_PACKET_BMS_HW_DATA_2 				= 49,
	CAN_PACKET_BMS_HW_DATA_3 				= 50,
	CAN_PACKET_BMS_HW_DATA_4 				= 51,
	CAN_PACKET_BMS_HW_DATA_5 				= 52,
	CAN_PACKET_BMS_AH_WH_CHG_TOTAL 			= 53,
	CAN_PACKET_BMS_AH_WH_DIS_TOTAL 			= 54,
	CAN_PACKET_UPDATE_PID_POS_OFFSET 		= 55,
	CAN_PACKET_POLL_ROTOR_POS 				= 56,
	CAN_PACKET_NOTIFY_BOOT 					= 57,
	CAN_PACKET_STATUS_6 					= 58,
	CAN_PACKET_GNSS_TIME 					= 59,
	CAN_PACKET_GNSS_LAT 					= 60,
	CAN_PACKET_GNSS_LON 					= 61,
	CAN_PACKET_GNSS_ALT_SPEED_HDOP 			= 62,
} CAN_PACKET_ID;

extern CAN_PACKET_ID cmd;//指令大全

#define VESC_STATUS1_BASE_ID (9UL << 8U)
#define VESC_STATUS4_BASE_ID (16UL << 8U)
#define VESC_MOTOR_NUM 1U

typedef struct {
    uint8_t can_id;                //电调id
    uint8_t command;               //指令 0：无；1：电流模式(value=0,是滑行)；2：制动模式（value表示制动电流, = 0即滑行）完全没用；3：速度模式；4：位置模式
    float target_value;          //目标值，不同模式下有着不同的意义(速度模式下输入的是电气转速)
	
    float erpm;                  //电气转速，电气转速/磁极对数（18） = 电机转速
    float motor_current_deciamp; //电流
    float duty_permille;         //占空比
    float fet_temp_c;            //电调温度
    float motor_temp_c;          //电机温度
    float input_current_a;       //母线电流
    float position_deg;          //位置，单位：°
} VESC_Motor;

HAL_StatusTypeDef VESC_SetID(uint8_t index, uint8_t controller_id);
void VESC_Speed_Mode(uint8_t index, float target_speed);
void VESC_SetTarget(uint8_t index, uint8_t command, float value);
void VESC_Position_Mode(uint8_t index, float target_degrees);
HAL_StatusTypeDef VESC_GetMotor(uint8_t index, VESC_Motor *motor);
HAL_StatusTypeDef VESC_Send(void);
void VESC_Return_Process(const FDCAN_RxHeaderTypeDef *header, const uint8_t *data);
float chassis_S_speed(float target);

#endif
