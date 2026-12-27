/*
 * STM32F103ZET6 mecanum-wheel robot - main control logic.
 *
 * - 4x encoder motor speed loop + mecanum kinematics
 * - Bluetooth remote control with heartbeat/timeout protection
 * - OpenMV visual servoing alignment (dual-axis, dead band, lost-target timeout)
 * - Gripper / turntable / platform servos and Emm_V5 lift stepper
 * - Automatic pick-and-place task sequence
 *
 * Historical comments in this file were removed during repository cleanup;
 * see README.md and docs/ for the full control flow and protocol.
 */
#include "ALL_Head.h"
/* -100: idle; -3..5: automatic pick-and-place task stages */
int flag_do_task = -100;

#define BT_USE_UART5 1
#define BT_HOLD_MODE 1
#define BT_LIFT_UP_CLK 3000
#define BT_LIFT_DOWN_CLK 3000
#define BT_LIFT_VEL 150
#define BT_TURNTABLE_STEP 10
#define BT_PLATFORM_STEP 5
#define BT_CLIP_STEP 2
#define BT_TURNTABLE_STEP_180 180
#define BT_CMD_TURNTABLE_180_CW 'G'
#define BT_CMD_TURNTABLE_180_CCW 'I'
#define BT_PLATFORM_STEP_125 125
#define BT_CMD_PLATFORM_125_CW 'T'
#define BT_CMD_PLATFORM_125_CCW 'Y'
#define BT_CMD_TASK_START 'M'

static const uint16_t bt_clip_min = Servo_clip_loosen;
static const uint16_t bt_clip_max = Servo_clip_hold;

static volatile uint8_t bt_cmd = 0;
static volatile uint8_t bt_speed_level = 2;
static volatile uint8_t bt_drive_mode = 1;
static volatile float bt_vx = 0.0f;
static volatile float bt_vy = 0.0f;
static volatile float bt_w = 0.0f;
static volatile uint16_t bt_clip_target = Servo_clip_loosen;
static volatile unsigned long bt_last_rx_tick = 0;
static volatile unsigned long bt_last_tx_tick = 0;

static volatile uint8_t openmv_grab_pending = 0;
static volatile uint8_t openmv_camera_test = 0;
static volatile uint8_t openmv_drive_timer = 0;
static volatile uint8_t camera_auto_align = 0;
static volatile uint8_t openmv_parse_flag = 0;
static volatile uint8_t openmv_has_target = 0;
static volatile uint8_t openmv_new_frame = 0;
static volatile uint8_t openmv_lost_ticks = 0;
static volatile uint8_t openmv_stable_ticks = 0;

#define BT_TIMEOUT_TICKS 1
#define BT_HEARTBEAT_TICKS 2
#define OPENMV_AUTO_START 0
#define OPENMV_CENTER_X 160
#define OPENMV_CENTER_Y 120
#define OPENMV_ALIGN_DEAD_X 8
#define OPENMV_ALIGN_DEAD_Y 8
#define OPENMV_ALIGN_KP_X -0.28f
#define OPENMV_ALIGN_KP_Y -0.20f
#define OPENMV_ALIGN_MIN_SPEED 12.0f
#define OPENMV_ALIGN_MAX_SPEED 45.0f
#define OPENMV_ALIGN_STABLE_TICKS 10
#define OPENMV_ALIGN_LOST_TICKS 25

static float Openmv_LimitSpeed(float speed)
{
	if (speed > OPENMV_ALIGN_MAX_SPEED) return OPENMV_ALIGN_MAX_SPEED;
	if (speed < -OPENMV_ALIGN_MAX_SPEED) return -OPENMV_ALIGN_MAX_SPEED;
	if (speed > 0.0f && speed < OPENMV_ALIGN_MIN_SPEED) return OPENMV_ALIGN_MIN_SPEED;
	if (speed < 0.0f && speed > -OPENMV_ALIGN_MIN_SPEED) return -OPENMV_ALIGN_MIN_SPEED;
	return speed;
}

static void Openmv_StopAlign(const char *msg)
{
	my_car.v_x = 0.0f;
	my_car.v_y = 0.0f;
	my_car.w = 0.0f;
	my_car.stop_flag = 1;
	bt_vx = 0.0f;
	bt_vy = 0.0f;
	bt_w = 0.0f;
	Openmv_track_start = 0;
	camera_auto_align = 0;
	bt_drive_mode = 1;
	openmv_has_target = 0;
	openmv_new_frame = 0;
	openmv_lost_ticks = 0;
	openmv_stable_ticks = 0;
	if (msg != 0)
	{
		uart_write_string(UART5, (uint8_t *)msg);
	}
}

/* Decode and apply one Bluetooth command byte. */
static void BT_ApplyCommand(uint8_t raw_cmd)
{
	if (raw_cmd == 0)
		return;

	uint8_t cmd = raw_cmd;
	uint8_t is_press = 1;
	if (cmd >= 'a' && cmd <= 'z')
	{

		cmd = (uint8_t)(cmd - 'a' + 'A');
		is_press = 1;
	}
	else if (cmd >= 'A' && cmd <= 'Z')
	{

		#if BT_HOLD_MODE
		is_press = 0;
		#else
		is_press = 1;
		#endif
	}

	float speed = 20.0f + (float)bt_speed_level * 10.0f;
	float w = 0.4f + 0.1f * (float)bt_speed_level;
	uint16_t turntable_min = Servo_turntable_front;
	uint16_t turntable_max = Servo_turntable_behind;
	uint16_t turntable_mid = (uint16_t)((turntable_min + turntable_max) / 2);
	uint16_t platform_min = Servo_platform_three;
	uint16_t platform_max = Servo_platform_two;
	uint16_t platform_mid = Servo_platform_one;

	switch (cmd)
	{
		case '1': if (is_press) bt_speed_level = 0; break;
		case '2': if (is_press) bt_speed_level = 1; break;
		case '3': if (is_press) bt_speed_level = 2; break;
		case '4': if (is_press) bt_speed_level = 3; break;
		case '5': if (is_press) bt_speed_level = 4; break;
		case '+':
			if (is_press)
			{
				if (bt_speed_level < 4) bt_speed_level++;
			}
			break;
		case '-':
			if (is_press)
			{
				if (bt_speed_level > 0) bt_speed_level--;
			}
			break;

		case 'X':
		case 'S':
			bt_vx = 0.0f;
			bt_vy = 0.0f;
			bt_w = 0.0f;
			camera_auto_align = 0;
			Openmv_track_start = 0;
			openmv_has_target = 0;
			openmv_new_frame = 0;
			openmv_lost_ticks = 0;
			openmv_stable_ticks = 0;
			my_car.stop_flag = 1;
			break;

		case 'F':
			if (is_press)
			{
				bt_vx = 0.0f; bt_vy = speed; bt_w = 0.0f; my_car.stop_flag = 0;
			}
			else
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;
		case 'B':
			if (is_press)
			{
				bt_vx = 0.0f; bt_vy = -speed; bt_w = 0.0f; my_car.stop_flag = 0;
			}
			else
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;
		case 'L':
			if (is_press)
			{
				bt_vx = -speed; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 0;
			}
			else
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;
		case 'R':
			if (is_press)
			{
				bt_vx = speed; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 0;
			}
			else
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;
		case 'A':
			if (is_press)
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = -w; my_car.stop_flag = 0;
			}
			else
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;
		case 'D':
			if (is_press)
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = w; my_car.stop_flag = 0;
			}
			else
			{
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;

		case 'U':
			if (is_press)
			{
				Emm_V5_Pos_Control(USART2, 1, 8, BT_LIFT_VEL, 0, BT_LIFT_UP_CLK, 0, 0);
			}
			else
			{
				Emm_V5_Stop_Now(USART2, 1, 0);
			}
			break;
		case 'N':
			if (is_press)
			{
				Emm_V5_Pos_Control(USART2, 1, 0, BT_LIFT_VEL, 0, BT_LIFT_DOWN_CLK, 0, 0);
			}
			else
			{
				Emm_V5_Stop_Now(USART2, 1, 0);
			}
			break;
		case 'Z':
			Emm_V5_Stop_Now(USART2, 1, 0);
			break;

		case 'O':
			if (is_press) { Servo_clip_duty = bt_clip_min; bt_clip_target = bt_clip_min; }
			break;
		case 'P':
			if (is_press) { Servo_clip_duty = bt_clip_max; bt_clip_target = bt_clip_max; }
			break;

		case 'J':
			if (is_press)
			{
				Servo_turntable_duty = constrain_uint16_t((uint16_t)(Servo_turntable_duty + BT_TURNTABLE_STEP), turntable_min, turntable_max);
			}
			break;
		case 'K':
			if (is_press)
			{
				Servo_turntable_duty = constrain_uint16_t((uint16_t)(Servo_turntable_duty - BT_TURNTABLE_STEP), turntable_min, turntable_max);
			}
			break;
		case 'C':
			if (is_press) Servo_turntable_duty = turntable_mid;
			break;
		case BT_CMD_TURNTABLE_180_CW:
			if (is_press)
			{
				Servo_turntable_duty = constrain_uint16_t((uint16_t)(Servo_turntable_duty + BT_TURNTABLE_STEP_180), turntable_min, turntable_max);
			}
			break;
		case BT_CMD_TURNTABLE_180_CCW:
			if (is_press)
			{
				Servo_turntable_duty = constrain_uint16_t((uint16_t)(Servo_turntable_duty - BT_TURNTABLE_STEP_180), turntable_min, turntable_max);
			}
			break;
		case 'Q':
			if (is_press)
			{
				Servo_platform_duty = constrain_uint16_t((uint16_t)(Servo_platform_duty + BT_PLATFORM_STEP), platform_min, platform_max);
			}
			break;
		case 'E':
			if (is_press)
			{
				Servo_platform_duty = constrain_uint16_t((uint16_t)(Servo_platform_duty - BT_PLATFORM_STEP), platform_min, platform_max);
			}
			break;
		case 'V':
			if (is_press) Servo_platform_duty = platform_mid;
			break;
		case BT_CMD_PLATFORM_125_CW:
			if (is_press)
			{
				Servo_platform_duty = constrain_uint16_t((uint16_t)(Servo_platform_duty + BT_PLATFORM_STEP_125), platform_min, platform_max);
			}
			break;
		case BT_CMD_PLATFORM_125_CCW:
			if (is_press)
			{
				Servo_platform_duty = constrain_uint16_t((uint16_t)(Servo_platform_duty - BT_PLATFORM_STEP_125), platform_min, platform_max);
			}
			break;
		case BT_CMD_TASK_START:
			if (is_press)
			{
				flag_do_task = -3;
				bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1;
			}
			break;
		case 'W':
			if (is_press) { openmv_camera_test = !openmv_camera_test; bt_drive_mode = 1; }
			break;
		case 'H':
			if (is_press)
			{
				Openmv_track_start = 1;
				camera_auto_align = 1;
				openmv_parse_flag = 0;
				openmv_has_target = 0;
				openmv_new_frame = 0;
				openmv_lost_ticks = 0;
				openmv_stable_ticks = 0;

				bt_drive_mode = 0;

				bt_vx = 0.0f;
				bt_vy = 0.0f;
				bt_w  = 0.0f;

				my_car.v_x = 0.0f;
				my_car.v_y = 0.0f;
				my_car.w   = 0.0f;
				my_car.stop_flag = 0;

				uart_write_string(UART5, (uint8_t *)"\r\nALIGN START\r\n");
			}
			break;
		default:
			break;
	}
	bt_cmd = 0;
}

/* Initialize peripherals and run the foreground status display loop. */
int main(void)
{
	SystemInit();
	delay_init();
	LED_Init();
	Encoder_Init();
	#if !BT_USE_UART5
	uart1_init(9600);
	#endif
	uart2_init(115200);
	uart3_init(9600);
	uart4_init(115200);
	uart5_init(9600);
	Motor_Init();
	Servo_Init();

	LCD_Init();
	Button_Control_init();
	HWT_Init();

	Motor_parameter_Init();

	Emm_V5_En_Control(USART2, 1, 1, 0);uart2_str_T_count = 4;
	delay_ms(500);

  Timer6_Init();
	delay_ms(7);
	Timer7_Init();
	delay_ms(1000);

	while(1)
	{
		char txt[32];
		unsigned int k = 4;
    unsigned int d = 16;

		sprintf(txt, "V_FL:%d ,%f  ",Encoder_FL, my_car.motor_2.speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "TFL_V:%f  ",my_car.motor_2.target_speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "V_FR:%d ,%f  ",Encoder_FR, my_car.motor_1.speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "TFR_V:%f  ",my_car.motor_1.target_speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "V_BR:%d ,%f  ",Encoder_BR, my_car.motor_4.speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "TBR_V:%f  ",my_car.motor_4.target_speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "V_BL:%d ,%f  ",Encoder_BL, my_car.motor_3.speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "TBL_V:%f  ",my_car.motor_3.target_speed);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "YAW:%f   ",YAW);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "T:%f   ",my_car.target_yaw);
		Show_Str(120,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "v_x:%f   ",my_car.now_v_x);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "T:%f   ",my_car.v_x);
		Show_Str(120,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "v_y:%f   ",my_car.now_v_y);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "T:%f ",my_car.v_y);
		Show_Str(120,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "now_x:%f  ",my_car.now_x);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "T:%.2f ",my_car.target_x);
		Show_Str(150,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "now_y:%f   ",my_car.now_y);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "T:%.2f ",my_car.target_y);
		Show_Str(150,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "v_w:%f   ",my_car.w);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;
		sprintf(txt, "QR_code:%d, %d%d%d%d%d%d   ",QR_codeRx_Date,QR_codeRx_Date/100000,(QR_codeRx_Date/10000)%10,(QR_codeRx_Date/1000)%10,(QR_codeRx_Date/100)%10,(QR_codeRx_Date/10)%10,QR_codeRx_Date%10);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);

		k+=d;
		sprintf(txt, "mv:%c ",Openmv_flag);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "X:%d  ",opemv_X);
		Show_Str(50,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "Y:%d  ",opemv_Y);
		Show_Str(120,k,BLUE,YELLOW,(u8 *) txt,16,0);

		k+=d;
		sprintf(txt, "task:%d ",flag_do_task);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "align:%d ",camera_auto_align);
		Show_Str(80,k,BLUE,YELLOW,(u8 *) txt,16,0);

		k+=d;
		sprintf(txt, "u1:%c ",uart1_Res);
		Show_Str(2,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "u2:%c ",uart2_Res);
		Show_Str(2+5*8,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "u3:%c ",uart3_Res);
		Show_Str(2+5*8+5*8,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "u4:%c ",uart4_Res);
		Show_Str(2+5*8+5*8+5*8,k,BLUE,YELLOW,(u8 *) txt,16,0);
		sprintf(txt, "u5:%c ",uart5_Res);
		Show_Str(2+5*8+5*8+5*8+5*8,k,BLUE,YELLOW,(u8 *) txt,16,0);
		k+=d;

		if(key1_flag == 1)
			{
				k+=d;
				Show_Str(2,k,BLUE,YELLOW,(u8 *)"key1_flag",16,0);

				HWT_Init();
				Motor_parameter_Init();
				my_car.stop_flag = 0;

				key1_flag = 0;
			}
			if(key2_flag == 1)
			{
				k+=d;
				Show_Str(2,k,BLUE,YELLOW,(u8 *)"key2_flag",16,0);

				my_car.stop_flag =!my_car.stop_flag;

				key2_flag = 0;
			}

		LED1=!LED1;
		delay_ms(1);

	}
}

/* 10 Hz tick: Bluetooth heartbeat/timeout, gripper motion, auto-task sequencing. */
void TIM7_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM7, TIM_IT_Update) == SET)
	{

				Timer7_count ++;

						if ((Timer7_count - bt_last_tx_tick) >= BT_HEARTBEAT_TICKS)
						{
							#if BT_USE_UART5
							USART_SendData(UART5, 'H');
							#else
							USART_SendData(USART1, 'H');
							#endif
							bt_last_tx_tick = Timer7_count;
						}
						if (Openmv_track_start == 0 && (Timer7_count - bt_last_rx_tick) > BT_TIMEOUT_TICKS)
						{
							bt_vx = 0.0f;
							bt_vy = 0.0f;
							bt_w = 0.0f;
							my_car.stop_flag = 1;
						}

					if (Servo_clip_duty < bt_clip_target)
					{
						Servo_clip_duty = (uint16_t)constrain_uint16_t((uint16_t)(Servo_clip_duty + BT_CLIP_STEP), bt_clip_min, bt_clip_max);
					}
					else if (Servo_clip_duty > bt_clip_target)
					{
						uint16_t next_clip = (Servo_clip_duty > BT_CLIP_STEP) ? (uint16_t)(Servo_clip_duty - BT_CLIP_STEP) : bt_clip_min;
						Servo_clip_duty = constrain_uint16_t(next_clip, bt_clip_min, bt_clip_max);
					}

					if (openmv_grab_pending)
					{
						Servo_clip_duty = bt_clip_max;
						openmv_grab_pending = 0;
					}

					if (openmv_drive_timer > 0)
					{
						bt_vx = 0.0f; bt_vy = 30.0f; bt_w = 0.0f; my_car.stop_flag = 0;
						openmv_drive_timer--;
						if (openmv_drive_timer == 0) { bt_vx = 0.0f; bt_vy = 0.0f; bt_w = 0.0f; my_car.stop_flag = 1; }
					}

				if (flag_do_task == -3)
				{
					Emm_V5_Pos_Control(USART2, 1, 0, 500, 0, 500, false, false);
					Timer7_count = 0;
					flag_do_task = -2;
				}
				if (flag_do_task == -2 && Timer7_count >= 10)
				{
					Servo_clip_duty = Servo_clip_hold;
					Timer7_count = 0;
					flag_do_task = -1;
				}
				if (flag_do_task == -1 && Timer7_count >= 10)
				{
					Emm_V5_Pos_Control(USART2, 1, 8, 500, 0, 12000, false, false);
					Timer7_count = 0;
					flag_do_task = 0;
				}
				if (flag_do_task == 0 && Timer7_count >= 10)
				{
					Servo_turntable_duty = Servo_turntable_behind;
					Timer7_count = 0;
					flag_do_task = 1;
				}
				if (flag_do_task == 1 && Timer7_count >= 10)
				{
					Emm_V5_Pos_Control(USART2, 1, 0, 500, 0, 500, false, false);
					Timer7_count = 0;
					flag_do_task = 2;
				}
				if (flag_do_task == 2 && Timer7_count >= 10)
				{
					Servo_clip_duty = Servo_clip_loosen;
					Timer7_count = 0;
					flag_do_task = 3;
				}
				if (flag_do_task == 3 && Timer7_count >= 10)
				{
					Emm_V5_Pos_Control(USART2, 1, 8, 500, 0, 3500, false, false);
					Timer7_count = 0;
					flag_do_task = 4;
				}
				if (flag_do_task == 4 && Timer7_count >= 10)
				{
					Servo_turntable_duty = Servo_turntable_front;
					Timer7_count = 0;
					flag_do_task = 5;
				}
				if (flag_do_task == 5)
				{
					flag_do_task = -100;
					bt_drive_mode = 1;
				}

				LED3=!LED3;

		TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
	}
}

/* 100 Hz control tick: encoder sampling, motion control, PID loops, vision alignment. */
void TIM6_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
	{
			Encoder_FR =  +(int16_t)TIM_GetCounter(TIM4);
			Encoder_FL =  -(int16_t)TIM_GetCounter(TIM5);
			Encoder_BR =  +(int16_t)TIM_GetCounter(TIM2);
			Encoder_BL =  +(int16_t)TIM_GetCounter(TIM3);

			TIM_SetCounter(TIM2, 0);
			TIM_SetCounter(TIM3, 0);
			TIM_SetCounter(TIM4, 0);
			TIM_SetCounter(TIM5, 0);

			encoder_count_get();

			speed_translation(&my_car.motor_1);speed_translation(&my_car.motor_2);speed_translation(&my_car.motor_3);speed_translation(&my_car.motor_4);

			RobotCalculate();
			if (bt_drive_mode)
			{
				my_car.v_x = bt_vx;
				my_car.v_y = bt_vy;
				my_car.w = bt_w;
			}
			else
			{
				car_yaw_pid();
				my_car.w =  -my_car.w;

				PositionPID_Calculate(&my_car.position_pid_x, my_car.target_x, my_car.now_x);
				PositionPID_Calculate(&my_car.position_pid_y, my_car.target_y, my_car.now_y);

				my_car.v_x = my_car.position_pid_x.Output;
				my_car.v_y = my_car.position_pid_y.Output;

				if(my_car.target_yaw == 0.0f)
				{
						my_car.v_y = my_car.position_pid_y.Output;
						my_car.v_x = my_car.position_pid_x.Output;
				}
				else if(my_car.target_yaw == 90.0f)
				{
						my_car.v_x = -my_car.position_pid_y.Output;
						my_car.v_y = my_car.position_pid_x.Output;
				}
				else if(my_car.target_yaw == -90.0f)
				{
						my_car.v_x = my_car.position_pid_y.Output;
						my_car.v_y = -my_car.position_pid_x.Output;
				}
				else if(my_car.target_yaw == 180.0f||my_car.target_yaw == -180.0f)
				{
						my_car.v_x = -my_car.position_pid_x.Output;
						my_car.v_y = -my_car.position_pid_y.Output;
				}

				if (Openmv_track_start == 1)
				{
					int openmv_err_x = opemv_X - OPENMV_CENTER_X;
					int openmv_err_y = opemv_Y - OPENMV_CENTER_Y;
					uint8_t in_dead_zone;

					if (openmv_new_frame)
					{
						openmv_new_frame = 0;
						openmv_lost_ticks = 0;
					}
					else if (openmv_lost_ticks < OPENMV_ALIGN_LOST_TICKS)
					{
						openmv_lost_ticks++;
					}

					if (openmv_lost_ticks >= OPENMV_ALIGN_LOST_TICKS)
					{
						Openmv_StopAlign("ALIGN LOST\r\n");
					}
					else if (openmv_has_target)
					{
						float align_vx, align_vy;
						in_dead_zone =
							(openmv_err_x <= OPENMV_ALIGN_DEAD_X && openmv_err_x >= -OPENMV_ALIGN_DEAD_X &&
							 openmv_err_y <= OPENMV_ALIGN_DEAD_Y && openmv_err_y >= -OPENMV_ALIGN_DEAD_Y);

						if (in_dead_zone)
						{
							my_car.v_x = 0.0f;
							my_car.v_y = 0.0f;
							my_car.w = 0.0f;
							my_car.stop_flag = 1;

							if (openmv_stable_ticks < OPENMV_ALIGN_STABLE_TICKS)
							{
								openmv_stable_ticks++;
							}
							else
							{
								Openmv_StopAlign("ALIGN OK\r\n");
							}
						}
						else
						{
							openmv_stable_ticks = 0;
							align_vx = (openmv_err_x > OPENMV_ALIGN_DEAD_X || openmv_err_x < -OPENMV_ALIGN_DEAD_X) ?
								Openmv_LimitSpeed((float)openmv_err_x * OPENMV_ALIGN_KP_X) : 0.0f;
							align_vy = (openmv_err_y > OPENMV_ALIGN_DEAD_Y || openmv_err_y < -OPENMV_ALIGN_DEAD_Y) ?
								Openmv_LimitSpeed((float)openmv_err_y * OPENMV_ALIGN_KP_Y) : 0.0f;

							my_car.v_x = align_vx;
							my_car.v_y = align_vy;
							my_car.w = 0.0f;
							my_car.stop_flag = 0;
						}
					}
					else
					{
						my_car.v_x = 0.0f;
						my_car.v_y = 0.0f;
						my_car.w = 0.0f;
						my_car.stop_flag = 1;
						openmv_stable_ticks = 0;
					}
				}

				if (0 && Openmv_track_start == 1)
				{
					int openmv_err_x = opemv_X - OPENMV_CENTER_X;
					int openmv_err_y = opemv_Y - OPENMV_CENTER_Y;

					{
						static uint8_t dbg_tick = 0;
						dbg_tick++;
						if (dbg_tick >= 50)
						{
							char dbg[64];
							sprintf(dbg, "E x=%d y=%d has=%d stop=%d\r\n",
									openmv_err_x, openmv_err_y,
									openmv_has_target, my_car.stop_flag);
							uart_write_string(UART5, (uint8_t *)dbg);
							dbg_tick = 0;
						}
					}

					if (openmv_has_target)
					{
						float align_vx, align_vy;
						openmv_lost_ticks = 0;

						if (openmv_err_x <= OPENMV_ALIGN_DEAD_X && openmv_err_x >= -OPENMV_ALIGN_DEAD_X &&
							openmv_err_y <= OPENMV_ALIGN_DEAD_Y && openmv_err_y >= -OPENMV_ALIGN_DEAD_Y)
						{
							my_car.v_x = 0.0f;
							my_car.v_y = 0.0f;
							my_car.w = 0.0f;
							my_car.stop_flag = 1;

							Openmv_track_start = 0;
							camera_auto_align = 0;
							bt_drive_mode = 1;

							uart_write_string(UART5, (uint8_t *)"ALIGN OK\r\n");
						}
						else
						{

							if (openmv_err_x > OPENMV_ALIGN_DEAD_X || openmv_err_x < -OPENMV_ALIGN_DEAD_X)
							{
								align_vx = (float)openmv_err_x * OPENMV_ALIGN_KP_X;
								if (align_vx > OPENMV_ALIGN_MAX_SPEED) align_vx = OPENMV_ALIGN_MAX_SPEED;
								else if (align_vx < -OPENMV_ALIGN_MAX_SPEED) align_vx = -OPENMV_ALIGN_MAX_SPEED;
							}
							else
							{
								align_vx = 0.0f;
							}

							if (openmv_err_y > OPENMV_ALIGN_DEAD_Y || openmv_err_y < -OPENMV_ALIGN_DEAD_Y)
							{
								align_vy = (float)openmv_err_y * OPENMV_ALIGN_KP_Y;
								if (align_vy > OPENMV_ALIGN_MAX_SPEED) align_vy = OPENMV_ALIGN_MAX_SPEED;
								else if (align_vy < -OPENMV_ALIGN_MAX_SPEED) align_vy = -OPENMV_ALIGN_MAX_SPEED;
							}
							else
							{
								align_vy = 0.0f;
							}

							my_car.v_x = align_vx;
							my_car.v_y = align_vy;
							my_car.w = 0.0f;
							my_car.stop_flag = 0;
						}
					}
					else
					{
						if (openmv_lost_ticks < OPENMV_ALIGN_LOST_TICKS)
						{
							openmv_lost_ticks++;
						}

						my_car.v_x = 0.0f;
						my_car.v_y = 0.0f;
						my_car.w = 0.0f;
						my_car.stop_flag = 1;

						if (openmv_lost_ticks >= OPENMV_ALIGN_LOST_TICKS)
						{
							Openmv_track_start = 0;
							camera_auto_align = 0;
							bt_drive_mode = 1;
							uart_write_string(UART5, (uint8_t *)"ALIGN LOST\r\n");
						}
					}
				}
			}
			mecanum(my_car.v_y, my_car.v_x, my_car.w);

			IncrementalPID_Calculate(&my_car.motor_1.s_pid, my_car.motor_1.target_speed, my_car.motor_1.speed);
			IncrementalPID_Calculate(&my_car.motor_2.s_pid, my_car.motor_2.target_speed, my_car.motor_2.speed);
			IncrementalPID_Calculate(&my_car.motor_3.s_pid, my_car.motor_3.target_speed, my_car.motor_3.speed);
			IncrementalPID_Calculate(&my_car.motor_4.s_pid, my_car.motor_4.target_speed, my_car.motor_4.speed);

			if(my_car.stop_flag == 1)
				{
						my_car.motor_1.s_pid.Output = 0;
						my_car.motor_2.s_pid.Output = 0;
						my_car.motor_3.s_pid.Output = 0;
						my_car.motor_4.s_pid.Output = 0;
				}

		  my_car.motor_2.s_pid.Output = constrain_float(my_car.motor_2.s_pid.Output, -motorFL_MAX, motorFL_MAX);
			my_car.motor_1.s_pid.Output = constrain_float(my_car.motor_1.s_pid.Output, -motorFR_MAX, motorFR_MAX);
			my_car.motor_3.s_pid.Output = constrain_float(my_car.motor_3.s_pid.Output, -motorFR_MAX, motorBL_MAX);
			my_car.motor_4.s_pid.Output = constrain_float(my_car.motor_4.s_pid.Output, -motorFR_MAX, motorBR_MAX);

			my_car.motor_1.PWM = my_car.motor_1.s_pid.Output;
			my_car.motor_2.PWM = my_car.motor_2.s_pid.Output;
			my_car.motor_3.PWM = my_car.motor_3.s_pid.Output;
			my_car.motor_4.PWM = my_car.motor_4.s_pid.Output;

			my_car.motor_2.PWM = constrain_float(my_car.motor_2.PWM, -motorFL_MAX, motorFL_MAX);
			my_car.motor_1.PWM = constrain_float(my_car.motor_1.PWM, -motorFR_MAX, motorFR_MAX);
			my_car.motor_3.PWM = constrain_float(my_car.motor_3.PWM, -motorBL_MAX, motorBL_MAX);
			my_car.motor_4.PWM = constrain_float(my_car.motor_4.PWM, -motorBR_MAX, motorBR_MAX);

			mortor_TB6612Set(motorFL_PWM, motorFL_IN1, motorFL_IN2, (int32_t)my_car.motor_2.PWM, motorFL_MAX, motorFL_Die);
      mortor_TB6612Set(motorFR_PWM, motorFR_IN1, motorFR_IN2, (int32_t)my_car.motor_1.PWM, motorFR_MAX, motorFR_Die);
      mortor_TB6612Set(motorBL_PWM, motorBL_IN1, motorBL_IN2, (int32_t)my_car.motor_3.PWM, motorBL_MAX, motorBL_Die);
      mortor_TB6612Set(motorBR_PWM, motorBR_IN1, motorBR_IN2, (int32_t)my_car.motor_4.PWM, motorBR_MAX, motorBR_Die);

			Servo_clip_SetAngle(Servo_clip_duty);
			Servo_turntable_SetAngle(Servo_turntable_duty);
			Servo_platform_SetAngle(Servo_platform_duty);
			Button_Control_scan();
		LED2=!LED2;
		TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
	}
}

void USART1_IRQHandler(void)
	{

	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
		{
		   uart1_Res = USART_ReceiveData(USART1);
			#if !BT_USE_UART5
			bt_cmd = uart1_Res;
			bt_last_rx_tick = Timer7_count;
			BT_ApplyCommand(uart1_Res);
			bt_cmd = 0;
			USART_SendData(USART1, uart1_Res);
			#endif

  		 USART_ClearITPendingBit(USART1, USART_IT_RXNE);
     }
}
void USART2_IRQHandler(void)
	{

	if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
		{
		   uart2_Res = USART_ReceiveData(USART2);
				uart2_str[uart2_str_count] = uart2_Res;
				if(uart2_str_count == uart2_str_T_count)
					{
						uart2_str_flag = 1;
						uart2_str_count = 0;
					}
				uart2_str_count++;

  		 USART_ClearITPendingBit(USART2, USART_IT_RXNE);

     }

}
unsigned char Cmd_GetPkt(unsigned char byte);

uint8_t HWT_ResBuffer[22] = {0};
unsigned char HWT_ResCnt = 0;
void USART3_IRQHandler(void)
	{

	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
		{
		   uart3_Res = USART_ReceiveData(USART3);
		HWT_ResBuffer[HWT_ResCnt] = uart3_Res;
			short yaw;
		  short w;
			switch (HWT_ResCnt)
				{
					case 0:
						if (HWT_ResBuffer[HWT_ResCnt] == 0x55)
						{
							HWT_ResCnt++;
						}
						break;
					case 1:
						if (HWT_ResBuffer[HWT_ResCnt] == 0x52)
						{
							HWT_ResCnt++;
						}
						else
						{
							HWT_ResCnt = 0;
						}
						break;
		default:
						HWT_ResCnt++;
						break;
				}
				if(HWT_ResCnt ==  21)
				{
						yaw = (short)((((short)HWT_ResBuffer[18]) << 8) | HWT_ResBuffer[17]);
						YAW = (float)yaw / 32768 * 180;

						my_car.yaw = YAW;

						w = (short)((((short)HWT_ResBuffer[7]) << 8) | HWT_ResBuffer[6]);
						W_Z = (float)w / 32768 * 2000;

					HWT_ResCnt = 0;
				}
  		 USART_ClearITPendingBit(USART3, USART_IT_RXNE);

     }

}

/* OpenMV frame parser: A<cx>X<cy>Y for a target, Q when the target is lost. */
void UART4_IRQHandler(void)
{
    if (USART_GetITStatus(UART4, USART_IT_RXNE) == SET)
    {
        uart4_Res = USART_ReceiveData(UART4);

        if ((uart4_Res >= 'A' && uart4_Res <= 'G'))
        {
            Openmv_flag = uart4_Res;
            openmv_parse_flag = uart4_Res;
            OpenmvRxCnt = 0;
            memset(OpenmvBuffer, 0, sizeof(OpenmvBuffer));
            LED2 = !LED2;
        }
        else if (uart4_Res == 'Q')
        {
            Openmv_flag = 'Q';
            openmv_parse_flag = 0;
            OpenmvRxCnt = 0;
            openmv_has_target = 0;
            openmv_new_frame = 1;
            openmv_grab_pending = 0;

            memset(OpenmvBuffer, 0, sizeof(OpenmvBuffer));
            LED3 = !LED3;
        }
        else if (openmv_parse_flag != 0)
        {
            if ((uart4_Res >= '0' && uart4_Res <= '9') &&
                OpenmvRxCnt < (sizeof(OpenmvBuffer) - 1))
            {
                OpenmvBuffer[OpenmvRxCnt++] = uart4_Res;
            }
            else if (uart4_Res == 'X')
            {
                OpenmvBuffer[OpenmvRxCnt] = '\0';
                opemv_X = atoi((const char *)(OpenmvBuffer));

                OpenmvRxCnt = 0;
                memset(OpenmvBuffer, 0, sizeof(OpenmvBuffer));
            }
            else if (uart4_Res == 'Y')
            {
                OpenmvBuffer[OpenmvRxCnt] = '\0';
                opemv_Y = atoi((const char *)(OpenmvBuffer));

                OpenmvRxCnt = 0;
                openmv_parse_flag = 0;
                openmv_has_target = 1;
                openmv_new_frame = 1;
                openmv_lost_ticks = 0;

#if OPENMV_AUTO_START
                camera_auto_align = 1;
                Openmv_track_start = 1;
                bt_drive_mode = 0;
#endif

                memset(OpenmvBuffer, 0, sizeof(OpenmvBuffer));

                if (openmv_camera_test && openmv_drive_timer == 0)
                {
                    openmv_drive_timer = 10;
                }

                LED1 = !LED1;
            }
            else
            {
                openmv_parse_flag = 0;
                OpenmvRxCnt = 0;
                memset(OpenmvBuffer, 0, sizeof(OpenmvBuffer));
            }
        }

        USART_ClearITPendingBit(UART4, USART_IT_RXNE);
    }
}

void UART5_IRQHandler(void)
{

  if (USART_GetITStatus(UART5, USART_IT_RXNE) == SET)
	{
			uart5_Res = USART_ReceiveData(UART5);
			#if BT_USE_UART5
			bt_cmd = uart5_Res;
			bt_last_rx_tick = Timer7_count;
			BT_ApplyCommand(uart5_Res);
			bt_cmd = 0;
			USART_SendData(UART5, uart5_Res);
			#else
			QR_codeBuffer[QR_codeRxCnt] = uart5_Res;
			QR_codeRxCnt++;
			if(QR_codeRxCnt == 20)  QR_codeRxCnt = 0;

			if(QR_codeRxCnt == 7 && QR_codeBuffer[3] == '+')
			{
				QR_codeBuffer[3] = QR_codeBuffer[4];
				QR_codeBuffer[4] = QR_codeBuffer[5];
				QR_codeBuffer[5] = QR_codeBuffer[6];
				QR_codeBuffer[6] =  '\n';
				QR_codeRx_Date = atoi((const char *)(QR_codeBuffer));
				memset(QR_codeBuffer, '\n', QR_codeRxCnt);
				QR_codeRxCnt = 0;
			}
			else if(QR_codeRxCnt == 7)  QR_codeRxCnt = 0;
			#endif

			USART_ClearITPendingBit(UART5, USART_IT_RXNE);
	}
}
