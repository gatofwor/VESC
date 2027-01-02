#include "vesc.h"

#define VESC_CAN_SET_CURRENT 1U
#define VESC_CAN_SET_RPM     3U
#define VESC_CAN_SET_POS     4U
#define VESC_CAN_BROADCAST 255U

float Hand_Break_Current = 20.0;
float Soft_Break_Current = 0.5;
uint8_t hand_note = 0;
float brake_tick = 0;
float position_memory = 0.0f;
VESC_Motor vesc_motors[VESC_MOTOR_NUM];
CAN_PACKET_ID cmd = CAN_PACKET_SET_DUTY;
/**
 * @brief 第index个电调的id为controller_id
 */
HAL_StatusTypeDef VESC_SetID(uint8_t index, uint8_t controller_id)
{
    uint8_t i;
    uint32_t primask;

    if (index >= VESC_MOTOR_NUM || controller_id == VESC_CAN_BROADCAST) {
        return HAL_ERROR;
    }
    if (vesc_motors[index].command != 0U) {
        return vesc_motors[index].can_id == controller_id ? HAL_OK : HAL_ERROR;
    }
    for (i = 0U; i < VESC_MOTOR_NUM; i++) {
        if (vesc_motors[i].command != 0U && vesc_motors[i].can_id == controller_id) {
            return HAL_ERROR;
        }
    }

    primask = __get_PRIMASK();
    __disable_irq();
    vesc_motors[index].target_value = 20.0f;
    vesc_motors[index].can_id = controller_id;
    vesc_motors[index].command = 12U;
    __set_PRIMASK(primask);
    return HAL_OK;
}
/**
 * @brief 给第index个电调command指令以达到value目标
 */
void VESC_SetTarget(uint8_t index, uint8_t command, float value)
{
    uint32_t primask;

    if (index >= VESC_MOTOR_NUM || vesc_motors[index].command == 0U) {
        return;
    }

    if (command == VESC_CAN_SET_RPM) {
        value *= 21.0f;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    vesc_motors[index].command = command;
    vesc_motors[index].target_value = value;
    __set_PRIMASK(primask);
}

void VESC_Speed_Mode(uint8_t index, float target_speed)
{
    if (index >= VESC_MOTOR_NUM || vesc_motors[index].command == 0U) {
        return;
    }
    // float step = chassis_S_speed(target_speed);
    // if(step == 0){
    //     if((HAL_GetTick() - brake_tick) < 500)//转速小于50时，手刹
    //                                           //延时500ms，转化为位置自锁，按需调节
    //     {
    //         position_memory = vesc_motors[index].position_deg;
    //         hand_note = 1;
    //         cmd = CAN_PACKET_SET_CURRENT_HANDBRAKE;
    //         VESC_SetTarget(index, cmd, Hand_Break_Current*1000);  //电调处解码时电流会被除以1000，故需要乘回来
    //     }else if(fabs(vesc_motors[index].erpm/21) == 0.0f){
    //         VESC_Position_Mode(index, position_memory);
    //     }
    // }else{
    //     if(hand_note == 1){
    //         cmd = CAN_PACKET_SET_CURRENT_HANDBRAKE;
    //         VESC_SetTarget(index, cmd, 0.0f);
    //         hand_note = 0;
    //     }else{
    //         brake_tick = HAL_GetTick();
    //         VESC_SetTarget(index, VESC_CAN_SET_RPM, step);
    //     }
    // }



    if(target_speed == 0){
			if(fabs(vesc_motors[index].erpm/21) < 50.0f && (HAL_GetTick() - brake_tick) < 500)//转速小于50时，手刹
                                                                                              //延时500ms，转化为位置自锁，按需调节
        {
            position_memory = vesc_motors[index].position_deg;
            hand_note = 1;
            cmd = CAN_PACKET_SET_CURRENT_HANDBRAKE;
            VESC_SetTarget(index, cmd, Hand_Break_Current*1000);  //电调处解码时电流会被除以1000，故需要乘回来
        }else if(fabs(vesc_motors[index].erpm/21) == 0.0f){
            VESC_Position_Mode(index, position_memory);
        }else if(fabs(vesc_motors[index].erpm/21) > 50.0f){//减速过渡态，辅助完成手刹和自锁的切换，线性曲线需在上位机里自设，因为我懒的写
						brake_tick = HAL_GetTick();
            VESC_SetTarget(index, VESC_CAN_SET_RPM, 30.0f);
        }
    }else{
        if(hand_note == 1){//手刹到速度模式之间必须经过一个0A的卸电流过程
            cmd = CAN_PACKET_SET_CURRENT_HANDBRAKE;
            VESC_SetTarget(index, cmd, 0.0f);
            hand_note = 0;
        }else{
            VESC_SetTarget(index, VESC_CAN_SET_RPM, target_speed);
        }
    }

}

void VESC_Position_Mode(uint8_t index, float target_degrees)
{
    if (!(target_degrees >= 0.0f && target_degrees <= 360.0f)) {
        return;
    }

    VESC_SetTarget(index, VESC_CAN_SET_POS, (float)(target_degrees * 1000000.0f));
}

HAL_StatusTypeDef VESC_GetMotor(uint8_t index, VESC_Motor *motor)
{
    uint32_t primask;

    if (index >= VESC_MOTOR_NUM || motor == NULL || vesc_motors[index].command == 0U) {
        return HAL_ERROR;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *motor = vesc_motors[index];
    __set_PRIMASK(primask);
    return HAL_OK;
}

HAL_StatusTypeDef VESC_SendMotor(const VESC_Motor *motor)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[4];
    uint32_t bits;

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
        return HAL_BUSY;
    }

    bits = (uint32_t)motor->target_value;
    data[0] = (uint8_t)(bits >> 24U);
    data[1] = (uint8_t)(bits >> 16U);
    data[2] = (uint8_t)(bits >> 8U);
    data[3] = (uint8_t)bits;

    header.Identifier = ((uint32_t)motor->command << 8U) | motor->can_id;
    header.IdType = FDCAN_EXTENDED_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_4;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

HAL_StatusTypeDef VESC_Send(void)
{
    uint8_t i;
    VESC_Motor motor;
    HAL_StatusTypeDef status;

    for (i = 0U; i < VESC_MOTOR_NUM; i++) {
        if (VESC_GetMotor(i, &motor) == HAL_OK) {
            status = VESC_SendMotor(&motor);
            if (status != HAL_OK) {
                return status;
            }
        }
    }

    return HAL_OK;
}

int16_t VESC_ReadInt16BE(const uint8_t *data)
{
    uint32_t value = ((uint32_t)data[0] << 8U) | data[1];

    return (int16_t)(value <= INT16_MAX ? (int32_t)value : (int32_t)value - 65536);
}

uint32_t caamd;
uint32_t coomd;
void VESC_Return_Process(const FDCAN_RxHeaderTypeDef *header, const uint8_t *data)
{
    uint8_t id = (uint8_t)header->Identifier;
		caamd = header->Identifier >> 8;	
		coomd = header->Identifier & ~0xFFUL;
    uint32_t status_id = header->Identifier & ~0xFFUL;
    uint8_t i;
    uint32_t erpm_bits;

    if (header->IdType != FDCAN_EXTENDED_ID || header->RxFrameType != FDCAN_DATA_FRAME ||
        header->FDFormat != FDCAN_CLASSIC_CAN || header->DataLength != FDCAN_DLC_BYTES_8 ||
        (status_id != VESC_STATUS1_BASE_ID && status_id != VESC_STATUS4_BASE_ID)) {
        return;
    }

    for (i = 0U; i < VESC_MOTOR_NUM; i++) {
        if (vesc_motors[i].command != 0U && vesc_motors[i].can_id == id) {
            if (status_id == VESC_STATUS1_BASE_ID) {
                erpm_bits = ((uint32_t)data[0] << 24U) | ((uint32_t)data[1] << 16U) |
                            ((uint32_t)data[2] << 8U) | data[3];
                vesc_motors[i].erpm = erpm_bits <= INT32_MAX
                                   ? (int32_t)erpm_bits : -1 - (int32_t)(UINT32_MAX - erpm_bits);
                vesc_motors[i].motor_current_deciamp = VESC_ReadInt16BE(&data[4])/10.0f;
                vesc_motors[i].duty_permille = VESC_ReadInt16BE(&data[6]);
            } else {
                vesc_motors[i].fet_temp_c = VESC_ReadInt16BE(&data[0]) / 10.0f;
                vesc_motors[i].motor_temp_c = VESC_ReadInt16BE(&data[2]) / 10.0f;
                vesc_motors[i].input_current_a = VESC_ReadInt16BE(&data[4]) / 10.0f;
                vesc_motors[i].position_deg = VESC_ReadInt16BE(&data[6]) / 50.0f;
            }
            break;
        }
    }
}
float flexible = 2;
float S_start = 0;
float current = 0;
float length = 100;//理想加减速点的总和，即仅是加速阶段和减速阶段的点
float target_last = 0;
float num;
int i = 0;
#define DEAD_END_S 10.0f
/**
 * @brief AAA电抗S曲线
 */
float chassis_S_speed(float target){
    num = length / 2;
    if(target != target_last){
        S_start = current;
        target_last = target;
        i = 0;
    }else if(fabs(target - current) > DEAD_END_S){
        float p0 = 1.0f / (1.0f + expf(flexible));
        float p  = 1.0f / (1.0f + expf(-(flexible / num) * i + flexible));
        current = S_start + (target - S_start) * (p - p0) / (1.0f - p0);
        i++;
    }else{
        current = target;
        target_last = target;
        S_start = target_last;
        i = 0;
    }
    return current;
}
