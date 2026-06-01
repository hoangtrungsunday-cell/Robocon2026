#include "main.h"
#include "stm32f4xx_hal.h"
#include "lcd.h"
#include "adc_dma_config.h"
#include "config_system.h"
#include "config_tim.h"
#include "uart.h"
#include "line_control.h"
#include "tm_stm32_delay.h"
#include "math.h"
#include "4BanhOmni2026.h"
#include "stdio.h"
#include <stdlib.h>  // Cho atoi
#include <string.h> 
#include <stdbool.h>

float quydoi1m(float input) {
		return (input * 10000);
}


int nut_chuyen_san, retry;
//================================================================================================

#define tc_1 HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_8)//tiem can trai

int _next=1;
int check_lai;
//===================== logic sick=============================
int x,y;
//=============================================================
int num, num2, num3, num4,num5,num6,num7;
char buffer[50];

#define adc4 adc_value[0]
#define adc5 adc_value[1]
#define adc6 adc_value[2]
#define adc7 adc_value[3]

//============================= PID =========================================
float error, P, I, D, setpoint,previous_error,Out1;
//===========================================================================
int vt_1,vt_2,vt_3;
int toa_do;
int pre_toa_do;
int l1,l2;
int a=0,b=0,c=0,d=0,e=0,f=1;
//==========================================================================
int kc_cot, kc_bong, vt_bong,mau_bong;
uint8_t byte_ms[6];


uint16_t adc_value[4]={0,0,0,0};
uint16_t Lazer1=0,Lazer2=0,Lazer3, Lazer4=0;

uint8_t dulieu[2]={0,0},line=0;

int dem=0;
uint16_t dem_lcd=0;
uint8_t ps3,ps_num1;
uint8_t cmd_la_ban,cmd_line='h',reset_goc='a';
uint8_t ps2,ps_1,ps_2,ps_3;
uint8_t ps_num,gia_tri = 0;
uint8_t chay_robot;
char ps[4];
int16_t huong=1800,_goc_xe=0,time=0;
int32_t en1,en2;
uint8_t run;
int tdb=0;

//các bi?n d?c giá tr? sick
//uint16_t Lazer4=0,Lazer5=0,Lazer6=0,Lazer7=0;

//pt du?ng th?ng y=ax+b
typedef struct
{
	float a;
	float b;
	float y;
	uint16_t *x;
}SICK;

SICK _X_POS_sick , _Y_POS_sick, _F_POS_sick, _R_POS_sick;

void setupSick(SICK *X, int min_range, int max_range, uint16_t *lazerx)
{
	X->b = (float)min_range;
	X->a = ( (float)max_range - (float)min_range )/4095.0f;
	X->x = lazerx;
}
//giá tr? tr? v? theo don v? mm
float distanceSick(SICK *X)
{
	X->y = X->a * (float)(*X->x) + X->b;
	return X->y;
}
//=============================================================

//===========================================================================
//==============================================================================

void doc_en_all(void){
	en2=ReadEncoder(5);
	en1=ReadEncoder(2);
}

uint8_t hb, lb; 

uint8_t lay_dau(int input) {
    // 1 là dương (hoặc bằng 0), 2 là âm
    return (input >= 0) ? 1 : 2;
}

void Split_By_Div(int value) {
    uint16_t temp = (uint16_t)abs(value);
    hb = (uint8_t)(temp / 256);
    lb = (uint8_t)(temp % 256);
}

void send_motor1(int diachi, int goc, int maxxung, int mode) {
    Split_By_Div(goc);
    
    uint8_t byte_send[8];
    
    byte_send[0] = 245;            // Header
    byte_send[1] = (uint8_t)diachi;
    byte_send[2] = hb;             // High byte của abs(goc)
    byte_send[3] = lb;             // Low byte của abs(goc)
    byte_send[4] = lay_dau(goc);   // 1: +, 2: -
    byte_send[5] = (uint8_t)maxxung;
    byte_send[6] = (uint8_t)mode;
    byte_send[7] = 255;            
    
    HAL_UART_Transmit(&huart3, byte_send, 8, 10);
}

void send_motor2(int diachi, int goc, int maxxung) {

    Split_By_Div(goc);
    uint8_t byte_send[7];
    
    byte_send[0] = 245;            // Header
    byte_send[1] = (uint8_t)diachi;
    byte_send[2] = hb;             // High byte của abs(goc)
    byte_send[3] = lb;             // Low byte của abs(goc)
    byte_send[4] = lay_dau(goc);   // 1: +, 2: -
    byte_send[5] = (uint8_t)maxxung;
    byte_send[6] = 255;            // Footer
    
    HAL_UART_Transmit(&huart3, byte_send, 7, 10);
}
//========================= nut ps3 ========================================
//				L2 16                          R2 2
//				L1 32           PS2            R1 4
//
//		     8                             32
//				 ^                              ^
//		2 <  PS1 >1    [128]    [64] 64 []  PS1 O 16
//				 V		                          X
//         4                             128
//
//				 16      								       1
//				++++													++++
//	64  +      + 128				   		  4 +      + 8
//			+	PS3  +											+	PS3  +
//				++++													++++
//				 32                             2
//==========================================================================
// định nghĩa nút bấm 
#define PS_UP 		((ps_1>>3) & 1)
#define PS_DOWN		((ps_1>>2) & 1)
#define PS_LEFT 	((ps_1>>1) & 1)
#define PS_RIGHT 	((ps_1) & 1)

#define PS_SQUARE 	((ps_1>>6) & 1)
#define PS_TRIANGLE ((ps_1>>5) & 1)
#define PS_X 		((ps_1>>7) & 1)
#define PS_O 		((ps_1>>4) & 1)

#define PS_L1 		((ps_2>>5) & 1)
#define PS_L2 		((ps_2>>4) & 1)
#define PS_R1 		((ps_2>>2) & 1)
#define PS_R2 		((ps_2>>1) & 1)


uint8_t giao_1, giao_2;
uint8_t giao_1_vut, giao_2_vut;
uint8_t gap_phoi[2];
uint8_t bo_phoi[2];
uint8_t chien_thuat = 0;
uint8_t vi_tri[5];
uint8_t san;  // 1 la xanh // 2 la do
//============================ZONE 1=====================================
#define _cthanhtrinh_tren HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_13)//tiem can trai
#define _cthanhtrinh_duoi HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_12)//tiem can trai
#define _cambiengiao HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_11)
#define _cambiennhagiao HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_10)
#define _ctachantrinhlui 	HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_15)//tiem can trai
#define _calibblock 			HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_12)//tiem can trai
#define HANH_TRINH_END HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_15)
#define taylaygiao_i HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, 1);
#define taylaygiao_o HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, 0);

#define nangtaygapgiao_i HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, 0);
#define nangtaygapgiao_o HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, 1);

#define daytaylaygiao_i HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, 0); // Tay kep giao C13     C14 Day tay gap giao
#define daytaylaygiao_o HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, 1);
#define ctac_laygiao HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_4)//    C0 day tay gap phoi    C2 Xy lanh day tay gap giao

int rt_sick_set_point;
int8_t set_point_lap_giao(int toc, float kp, float kd, float ki) {
		turnDirection(100, 1800);
		return rt_sick_set_point = robotLock_Position(990 - distanceSick(&_X_POS_sick),500 - distanceSick(&_Y_POS_sick),60,toc,kp,kd,ki, 10);
}

//------------------------laygiao----------------------------
int current_giao = 1; 
typedef enum {
    pos_start,
    pos_y,
    pos_x,
    pos_laygiao,
    pos_finish_all // Trạng thái sau khi xong cả 5 điểm
} pos_gapgiao;

pos_gapgiao laygiao1 = pos_start;
int current_target = 1;
int zone_1_tick;
//typedef enum
//{
//		_Z1_WAIT,
//    _Z1_START,
//    _Z1_COMING,
//    _Z1_P1,
//    _Z1_P2,
//    _Z1_DONE,
//}_test_z1_tri;
//_test_z1_tri test_z1 = _Z1_WAIT;
//int tick_z1 = 0;
void quay_giao(int goc) {
	send_motor2(77, goc, 253);
}
//int sub_step_p1 = 0;
//int check_full_zone1;
//uint8_t run_test_z1_fsm(uint8_t giao, uint8_t vutgiao, uint8_t san) {
//    if(san==1) {
//        		switch (test_z1)
//        {
//						case _Z1_WAIT :
//							tick_z1 = HAL_GetTick();
//								daytaylaygiao_i;
//								taylaygiao_o;
//								nangtaygapgiao_o;
//								test_z1 = _Z1_START;
//				 
//						break;
//					
//            case _Z1_START:
//                if(HANH_TRINH_END)
//									
//                {
//										if (HAL_GetTick() - test_z1 > 900)
//										{
//											if(giao == 1){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}
//										if(giao == 2){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}	
//										if(giao == 3){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}	
//										if(giao == 4){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}	
//										if(giao == 5){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}		
//										if(giao == 6){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}											
//										}
//										else
//										{
//											robotEdge_Tracing_X(-70 , 611- distanceSick(&_X_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30);
//										}

//                }
//                else 
//                {
//                    test_z1 = _Z1_COMING;
//                    tick_z1 = HAL_GetTick();
//                    robotStop(7);
//                }
//                break;

//            case _Z1_COMING:
//                if (HAL_GetTick() - tick_z1 > 600)
//                {
//                    test_z1 = _Z1_P1;
//                    robotStop(7);
//                    tick_z1 = HAL_GetTick();
//                }
//                else
//                {
//                    robotEdge_Tracing_X(-30 , 611- distanceSick(&_X_POS_sick) , 100 , 100 , 1.25 , 0.00021 , 0.0007 , 15);
//                }
//                break;

//            case _Z1_P1:
//                //robotEdge_Tracing_X(-20 , 609- distanceSick(&_X_POS_sick) , 100 , 100 , 1.25 , 0.00021 , 0.0007 , 15);
//                HAL_Delay(500);
//                taylaygiao_i;
//                HAL_Delay(500);
//                daytaylaygiao_o;
//                HAL_Delay(500);
//                nangtaygapgiao_i;
//                test_z1 = _Z1_P2;
//                robotStop(7);
//                tick_z1 = HAL_GetTick();
//            case _Z1_P2:
//                HAL_Delay(600);
//                runDirection(70,900);
//								quay_giao(90);
//                HAL_Delay(900);
//								turnDirection(100,-1800);
//                robotStop(7);
//                test_z1 = _Z1_DONE;
//								check_full_zone1 = 1;

//                return 1;
//                break;
//		}
//        return 0;
//    }
//    else if(san == 2) {
//        switch (test_z1)
//        {
//						case _Z1_WAIT :
//							tick_z1 = HAL_GetTick();
//								daytaylaygiao_i;
//								taylaygiao_o;
//								nangtaygapgiao_o;
//								test_z1 = _Z1_START;
//				 
//						break;
//					
//            case _Z1_START:
//                if(HANH_TRINH_END)
//									
//                {
//										if (HAL_GetTick() - test_z1 > 900)
//										{
//											if(giao == 1){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}
//										if(giao == 2){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}	
//										if(giao == 3){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}	
//										if(giao == 4){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}	
//										if(giao == 5){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}		
//										if(giao == 6){
//											if (robotEdge_Tracing_X(-40 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30))
//											{
//													daytaylaygiao_i;
//											}
//											}											
//										}
//										else
//										{
//											robotEdge_Tracing_X(-70 , 611- distanceSick(&_Y_POS_sick) , 100 , 200 , 1.25 , 0.00022 , 0.00084 , 30);
//										}

//                }
//                else 
//                {
//                    test_z1 = _Z1_COMING;
//                    tick_z1 = HAL_GetTick();
//                    robotStop(7);
//                }
//                break;

//            case _Z1_COMING:
//                if (HAL_GetTick() - tick_z1 > 600)
//                {
//                    test_z1 = _Z1_P1;
//                    robotStop(7);
//                    tick_z1 = HAL_GetTick();
//                }
//                else
//                {
//                    robotEdge_Tracing_X(-30 , 611- distanceSick(&_Y_POS_sick) , 100 , 100 , 1.25 , 0.00021 , 0.0007 , 15);
//                }
//                break;

//            case _Z1_P1:
//                //robotEdge_Tracing_X(-20 , 609- distanceSick(&_X_POS_sick) , 100 , 100 , 1.25 , 0.00021 , 0.0007 , 15);
//                HAL_Delay(500);
//                taylaygiao_i;
//                HAL_Delay(500);
//                daytaylaygiao_o;
//                HAL_Delay(500);
//                nangtaygapgiao_i;
//                test_z1 = _Z1_P2;
//                robotStop(7);
//                tick_z1 = HAL_GetTick();
//            case _Z1_P2:
//                HAL_Delay(600);
//                runDirection(70,900);
//								quay_giao(90);
//                HAL_Delay(900);
//								turnDirection(100,-1800);
//                robotStop(7);
//                test_z1 = _Z1_DONE;
//								check_full_zone1 = 1;

//                return 1;
//                break;
//		}
//        return 0;
//    }
//} 

int dis_giao;


typedef enum{
	_Z1_START,
	_Z1_CALIB,
	_Z1_WAIT,
	_Z1_CHECK_GIAO,
	_Z1__CONTINUE,
	_Z1_CHECK,
  _Z1_COMING,
  _Z1_P1,
	_Z1_TURN,
  _Z1_P2,
  _Z1_DONE,
	_Z1_OK
} gap_giao1;

gap_giao1 gap_giao_z1 = _Z1_START;
int tick_z1;
int giao = 1;
int check_giao = 1;
int check_step;
uint8_t z1_test_run(uint8_t san){
	if(san == 2) {
	switch(gap_giao_z1){
			case _Z1_START:
				if(distanceSick(&_X_POS_sick) >= 500){
					send_motor1(11,180,253,1);
					send_motor1(22,180,253,1);
					send_motor1(33,-90,253,1);
					send_motor1(44,-90,253,1);
					robotStop(7);
					daytaylaygiao_i;
					HAL_Delay(1);
					taylaygiao_o;
					tick_z1 = HAL_GetTick();
					gap_giao_z1 = _Z1_CALIB;
				}
				else
				{
						runDirection(90,-1350);
					}
				break;
					
			case _Z1_CALIB:
				if(HAL_GetTick() - tick_z1 > 100)
					{
					if(robotLock_Position(0, distanceSick(&_R_POS_sick) - 289, 200, 90, 0.7111	, 0.025 , 0.5 , 30 )){
							robotStop(7);
							tick_z1 = HAL_GetTick();
							gap_giao_z1 = _Z1_WAIT;
						}
					}
				break;
					
			case _Z1_WAIT:
				if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 1) {
							if(distanceSick(&_X_POS_sick) <= 329){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;		}
							else{
								robotLock_Position(329 - distanceSick(&_X_POS_sick), distanceSick(&_R_POS_sick) - 185, 270, 120, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 100){
					if(giao_1 == 2) {
							if(distanceSick(&_X_POS_sick) <= 450 && _cambiengiao == 0){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								taylaygiao_i;
								gap_giao_z1 = _Z1_CHECK;
							}
							else{
								robotLock_Position(450 - distanceSick(&_X_POS_sick), distanceSick(&_R_POS_sick) - 220, 270, 120, 1.611	, 0.00258989, 0.388888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 100){
					if(giao_1 == 3) {
							if(distanceSick(&_X_POS_sick) >= 640){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(640 - distanceSick(&_X_POS_sick), distanceSick(&_R_POS_sick) - 215, 400, 130, 1.811	, 0.0015, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 4) {
							if(distanceSick(&_X_POS_sick) >= 840){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								taylaygiao_i;
								gap_giao_z1 = _Z1_CHECK;
							}
							else{
								robotLock_Position( 840 - distanceSick(&_X_POS_sick), distanceSick(&_R_POS_sick) - 205, 300, 150, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 5) {
							if(distanceSick(&_X_POS_sick) >= 985){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(936 - distanceSick(&_X_POS_sick), distanceSick(&_R_POS_sick) - 189, 270, 120, 2.611	, 0.00258989, 0.788888, 50);
							}
					}
				}
					if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 6) {
							if(distanceSick(&_Y_POS_sick) >= 1373){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								HAL_Delay(500);
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(1373 - distanceSick(&_X_POS_sick), distanceSick(&_R_POS_sick) - 210, 270, 120, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				break;
				
			case _Z1_CHECK_GIAO:
				if(_cambiengiao == 0 && distanceSick(&_X_POS_sick) >= 1045){
					robotStop(7);
					if(HAL_GetTick() - tick_z1 > 500){
						if(distanceSick(&_R_POS_sick) <= 189){
							robotStop(7);						
							tick_z1 = HAL_GetTick();
							HAL_Delay(500);
							taylaygiao_i;
							gap_giao_z1 = _Z1_CHECK;
						}
						else{
							runDirection(30,2700);
						}
					}
				}
				else{
					runDirection(40,1800);
				}
				break;
			case _Z1_CHECK:
					HAL_Delay(500);
					nangtaygapgiao_i;
					HAL_Delay(1500);
					send_motor2(77,90,150);
					HAL_Delay(200);
					daytaylaygiao_o;
					HAL_Delay(200);
					tick_z1 = HAL_GetTick();
					gap_giao_z1 = _Z1_P1;
				break;
	//		case _Z1_COMING:
	//			if(HAL_GetTick() - tick_z1 > 1200){
	//				daytaylaygiao_o;
	//				tick_z1 = HAL_GetTick();
	//				gap_giao_z1 = _Z1_P1;
	//			}
	//			break;
			case _Z1_P1:
				runDirection(70,900);
				HAL_Delay(800);
				gap_giao_z1 = _Z1_TURN;
				break;
			case _Z1_TURN:
				robotStop(7);
				tick_z1 = HAL_GetTick();
				gap_giao_z1 = _Z1_P2;
				break;
			case _Z1_P2:
				if(HAL_GetTick() - tick_z1 > 1000){
					turnDirection(50,-1800);
					tick_z1 = HAL_GetTick();
					gap_giao_z1 = _Z1_DONE;
				}
				robotStop(7);
				break;
			case _Z1_DONE:
				if( turnDirection_Check()){
					if(distanceSick(&_F_POS_sick) <= 180){
//						robotLock_Position( 936 - distanceSick(&_X_POS_sick), 160 - distanceSick(&_F_POS_sick), 400, 70, 2.9111	, 0.0025, 0.001, 20);
						robotStop(7);
						gap_giao_z1 = _Z1_OK;
						check_step = 2;
					}
					else{
						runDirection(30,900);
					}
				}
				break;
			case _Z1_OK:
				if(_cambiennhagiao == 0){
					taylaygiao_o;
					HAL_Delay(50);
					return 1;
				}
//					
			break;
		}
	}
	else if(san == 1) {	
		switch(gap_giao_z1){
			case _Z1_START:
				if(distanceSick(&_Y_POS_sick) >= 400){
					daytaylaygiao_i;
					HAL_Delay(1);
					taylaygiao_o;
					send_motor1(11,180,253,1);
					send_motor1(22,180,253,1);
					send_motor1(33,-90,253,1);
					send_motor1(44,-90,253,1);
					tick_z1 = HAL_GetTick();
					robotStop(7);
					gap_giao_z1 = _Z1_CALIB;
				}
				else
				{
						runDirection(90,-450);
					}
				break;
					
			case _Z1_CALIB:
				if(HAL_GetTick() - tick_z1 > 100)
					{
					if(robotLock_Position(0, distanceSick(&_R_POS_sick) - 289, 300, 70, 0.7111	, 0.025 , 0.5 , 30 )){
							robotStop(7);
							tick_z1 = HAL_GetTick();
							gap_giao_z1 = _Z1_WAIT;
						}
					}
				break;
					
			case _Z1_WAIT:
				if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 1) {
							if(distanceSick(&_Y_POS_sick) <= 329){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;		}
							else{
								robotLock_Position(distanceSick(&_Y_POS_sick) - 329, distanceSick(&_R_POS_sick) - 225, 270, 120, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 100){
					if(giao_1 == 2) {
							if(distanceSick(&_Y_POS_sick) >= 536){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(distanceSick(&_Y_POS_sick) - 536, distanceSick(&_R_POS_sick) - 189, 270, 130, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 100){
					if(giao_1 == 3) {
							if(distanceSick(&_Y_POS_sick) >= 640){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(distanceSick(&_Y_POS_sick) - 640, distanceSick(&_R_POS_sick) - 210, 400, 130, 1.811	, 0.0015, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 4) {
							if(distanceSick(&_Y_POS_sick) >= 840){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(distanceSick(&_Y_POS_sick) - 840, distanceSick(&_R_POS_sick) - 225, 300, 170, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 5) {
							if(distanceSick(&_Y_POS_sick) >= 936){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(distanceSick(&_Y_POS_sick) - 936, distanceSick(&_R_POS_sick) - 182, 270, 120, 2.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
					if(HAL_GetTick() - tick_z1 > 300){
					if(giao_1 == 6) {
							if(distanceSick(&_Y_POS_sick) >= 1373){
								robotStop(7);						
								tick_z1 = HAL_GetTick();
								HAL_Delay(500);
								gap_giao_z1 = _Z1_CHECK_GIAO;
							}
							else{
								robotLock_Position(1373 - distanceSick(&_Y_POS_sick), distanceSick(&_R_POS_sick) - 210, 270, 120, 1.611	, 0.00258989, 0.788888, 10);
							}
					}
				}
				break;
				
			case _Z1_CHECK_GIAO:
				if(_cambiengiao == 0 && distanceSick(&_Y_POS_sick) >= 1045){
					robotStop(7);
					if(HAL_GetTick() - tick_z1 > 500){
						if(distanceSick(&_R_POS_sick) <= 200){
							robotStop(7);						
							tick_z1 = HAL_GetTick();
							HAL_Delay(100);
							taylaygiao_i;
							gap_giao_z1 = _Z1_CHECK;
						}
						else{
							runDirection(30,2700);
						}
					}
				}
				else{
					runDirection(40,0);
				}
				break;
			case _Z1_CHECK:
					HAL_Delay(200);
					nangtaygapgiao_i;
					HAL_Delay(1000);
					send_motor2(77,98,150);
					HAL_Delay(200);
					daytaylaygiao_o;
					HAL_Delay(200);
					tick_z1 = HAL_GetTick();
					gap_giao_z1 = _Z1_P1;
				break;
	//		case _Z1_COMING:
	//			if(HAL_GetTick() - tick_z1 > 1200){
	//				daytaylaygiao_o;
	//				tick_z1 = HAL_GetTick();
	//				gap_giao_z1 = _Z1_P1;
	//			}
	//			break;
			case _Z1_P1:
				runDirection(70,900);
				HAL_Delay(800);
				gap_giao_z1 = _Z1_TURN;
				break;
			case _Z1_TURN:
				robotStop(7);
				tick_z1 = HAL_GetTick();
				gap_giao_z1 = _Z1_P2;
				break;
			case _Z1_P2:
				if(HAL_GetTick() - tick_z1 > 1000){
					turnDirection(70,-1800);
					tick_z1 = HAL_GetTick();
					gap_giao_z1 = _Z1_DONE;
				}
				robotStop(7);
				break;
			case _Z1_DONE:
				if( turnDirection_Check()){
					if(distanceSick(&_F_POS_sick) <= 180){
//						robotLock_Position( 936 - distanceSick(&_X_POS_sick), 160 - distanceSick(&_F_POS_sick), 400, 70, 2.9111	, 0.0025, 0.001, 20);
						robotStop(7);
						gap_giao_z1 = _Z1_OK;
						check_step = 2;
					}
					else{
						runDirection(30,900);
					}
				}
				break;
			case _Z1_OK:
				if(_cambiennhagiao == 0){
					taylaygiao_o;
					HAL_Delay(50);
					return 1;
					
				}
//					
			break;
		}
	}
	return 0;
}

//------------------------------------------------------------------
typedef enum {
	Zone1_Start,
	Zone1_runsick_laygiao,
	Zone1_laygiao,
	Zone1_keepposition
} chutrinh_zone1;
chutrinh_zone1 zone1 = Zone1_Start;

//void Run_z1() {
//	switch(zone1) {
//		case Zone1_Start:
//			zone1 = Zone1_runsick_laygiao;
//			break;
//		case Zone1_runsick_laygiao:
//			auto_run_sick();
//	}
//}

//=======================Chuyen zone============================
typedef enum {
	startz1,
	lui,
	dingang,
	tien,
	finish
} ch_zone12;
ch_zone12 start_chuyenz12 = startz1;
uint32_t tick_z12; 

void chuyen_zone12() {
    switch(start_chuyenz12){
        case startz1:
            tick_z12 = HAL_GetTick(); 
            start_chuyenz12 = lui;
            break;
        case lui:
            runDirection(100, 900);
            if (HAL_GetTick() - tick_z12 >= 1500) {
                start_chuyenz12 = dingang;
            }
            break;
        case dingang:
            if(robotLock_Position(1190 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.5, 0.0007,0.01, 10)) {					
								robotStop(7);
								HAL_Delay(1000);
								start_chuyenz12 = tien;
						}
            break;
        case tien:
            turnDirection(100, 0);
						HAL_Delay(1000);
            start_chuyenz12 = finish;
            break;
        case finish:
            break;
    }
}

//========================ZONE 2===========================================
int8_t error_xla;
void calib_pos_in_meihua(int error_x, int error_y) {
    if (robotLock_Position(error_x, error_y, 60, 80, 1.0f, 0.004f,0.000f,  20) == 1) {
				return;
		}
}
// Quy trinh chay Zone 2: Lay data tu R1, sau do tao thanh mang voi phan tu mission[i], sau do tinh toan de ra duoc goc target, 
int dem_cho;	
uint8_t rx_pc = 3;
char pc_buffer[100];
uint8_t pc_idx = 0;
int i; int b2[20] = {0};
int ctac_test;
int check1;

typedef enum {
    MOTOR_IDLE_START,
    MOTOR_IDLE,
    MOTOR_START_RUN,
    MOTOR_CHECK_TREN,
    MOTOR_CHECK_DUOI,
    MOTOR_COMPLETED,
    MOTOR_RESET,
		Check_sick,
		Delay_1,
		Pos_leo,
		MOTOR_LEO_DONE
} leobac;

int tick;
leobac current_step = MOTOR_IDLE_START;
int cambien_t;
int cambien_d;
int check_ct;
int check_mode;
int timeout_start = 0;
int use_sick = 1;
int tick_t;
void leo_bac(void) {
    cambien_t = _cthanhtrinh_duoi;
    cambien_d = _cthanhtrinh_tren;
    switch (current_step) {
        case MOTOR_IDLE_START:	
			for(int i=0;i<10;i++){
						send_motor1(11, 135, 254, 1);
						send_motor1(22, 135, 254, 1);
						send_motor1(33, -45, 254, 1);
						send_motor1(44, -45, 254, 1);		
						}
            tick = HAL_GetTick();
            current_step = MOTOR_IDLE;
						check_ct =1 ;
            break;

        case MOTOR_IDLE:
						ClearEncoder(2);ClearEncoder(5);
            if (HAL_GetTick() - tick >570)
            {
                current_step = MOTOR_START_RUN;
                tick = HAL_GetTick();
            }

            break;

        case MOTOR_START_RUN:
//						doc_en_all();
//            if (abs(en2) < quydoi1m(0.006)) runDirection(100, 900);
						if(HAL_GetTick() - tick < 150){
							runDirection(95, 900);
						}
            else{

							for(int i=0;i<10;i++) {
									send_motor1(11, 270, 254, 1);
									send_motor1(22, 270, 254, 1);
									send_motor1(33, 90, 254, 1);
									send_motor1(44, 90, 254, 1);
						}
            check_ct = 2;
            current_step = MOTOR_CHECK_TREN;
						}
						tick_t = HAL_GetTick();
            break;

        case MOTOR_CHECK_TREN:
					if(HAL_GetTick() - tick_t > 1000){//Delay khong anh huong thoi gian chay
            if (_cthanhtrinh_tren == 0 &&  _cthanhtrinh_duoi == 1 && check_ct == 2) {
                check_ct = 3;
									for(i=0;i<10;i++) {
												send_motor1(11, 355, 254, 1);
												send_motor1(22,  355, 254, 1);
									}
                current_step = MOTOR_CHECK_DUOI;
            }
					}
            break;

        case MOTOR_CHECK_DUOI:
            if (_cthanhtrinh_duoi == 0 && _cthanhtrinh_tren == 0 && check_ct == 3) {
                check_ct = 4;
								runDirection(45 , 900);
								for (int i=0;i<10;i++) {
								send_motor1(33, 5, 254, 1);
                send_motor1(44,  5, 254, 1);
								}
								tick_t = HAL_GetTick();
                current_step = MOTOR_COMPLETED;
            }
            break;

        case MOTOR_COMPLETED:
						if(HAL_GetTick() - tick_t > 900){
							runDirection(0, 900);
									for(int i=0;i<10;i++) {
											send_motor1(11, 355, 254, 3);
											send_motor1(22,  355, 254, 3);
											send_motor1(33,  5, 254, 3);
											send_motor1(44, 5, 254, 3);
									}
									
								tick_t = HAL_GetTick();
								current_step = MOTOR_RESET; 
						}
									
            break;
						
				case MOTOR_RESET:
						if(HAL_GetTick() - tick_t  > 200){
							for(int i=0;i<10;i++) {
								send_motor1(33, -45, 254, 1);
								send_motor1(44, -45, 254, 1);
							}
							check_ct = 0;
							check_mode = 1;
							current_step = MOTOR_LEO_DONE;
						}
						break;
					
				default:
            current_step = MOTOR_IDLE_START;
            break;
    }
}


typedef enum {
    MOTOR_IDLE_x,
    MOTOR_START_RUN_x,
    MOTOR_CHECK_TREN_x,
		MOTOR_CHECK_DUOI_x,
    MOTOR_WAIT_x,       
    MOTOR_COMPLETED_x,
		MOTOR_CALIB,
		MOTOR_DONE_XUONG
} xuongbac;

xuongbac current_step_x = MOTOR_IDLE_x;
uint32_t last_time_x = 0;
int check_mode_xuong = 0;
int check_ct = 0;
int dem_a = 0;
void xuong_bac(void) {
    switch (current_step_x) {
        
        case MOTOR_IDLE_x:
            doc_en_all();
						for (int i=0;i<10;i++) {
				    send_motor1(11, 180, 225, 1);
            send_motor1(22, 180, 225, 1);
            send_motor1(33, -180, 225, 1);
            send_motor1(44, -180, 225, 1);		
						}
            current_step_x = MOTOR_START_RUN_x;
            break;
        case MOTOR_START_RUN_x:
            runDirection(35, 900);            
            check_mode_xuong = 1;
            current_step_x = MOTOR_CHECK_TREN_x;
						tick = HAL_GetTick();
            break;

        case MOTOR_CHECK_TREN_x:
					if(HAL_GetTick() - tick > 1000){
            if (_cthanhtrinh_tren == 1 && check_mode_xuong == 1) 
						{
                check_ct = 1;
								for (int i=0;i<10;i++){
									  send_motor1(11, 270, 225, 1);
										send_motor1(22, 270, 225, 1);
								}
                
                check_mode_xuong = 2;
                current_step_x = MOTOR_CHECK_DUOI_x; 
            }
					}
            break;
        case MOTOR_CHECK_DUOI_x:
            if (_cthanhtrinh_duoi == 1 && check_mode_xuong == 2) {
                check_ct = 2;

                for (int i=0;i<10;i++){
								send_motor1(33, -270, 225, 1);
                send_motor1(44, -270, 225, 1);
								}
                check_mode_xuong = 3;
                last_time_x = HAL_GetTick(); 
                current_step_x = MOTOR_WAIT_x; 
            }
            break;

        case MOTOR_WAIT_x:
            dem_a = HAL_GetTick() - last_time_x;
            if (HAL_GetTick() - last_time_x > 600) {
                current_step_x = MOTOR_COMPLETED_x;
            }
            break;

        case MOTOR_COMPLETED_x:
            runDirection(0, 900);
						for(int i=0;i<6;i++) {
								send_motor1(11, 5, 150, 1);
								send_motor1(22,  5, 150, 1);
								send_motor1(33, -355, 150, 1);
								send_motor1(44, -355, 150, 1);
								runDirection(0, 900);
						}
						current_step_x = MOTOR_CALIB;
            break;
            
				case MOTOR_CALIB:
						if(HAL_GetTick() - tick > 1400){
							
									for(int i=0;i<10;i++) {
											send_motor1(11, 355, 254, 2);
											send_motor1(22, 355, 254, 2);
											send_motor1(33, 5, 254, 3);
											send_motor1(44, 5, 254, 3);
									}
						check_mode_xuong = 0;
						tick = HAL_GetTick();
						current_step_x = MOTOR_DONE_XUONG;
						}	
					
					break;
						
//				case MOTOR_RESET_x:
//					if(HAL_GetTick() - tick > 500){
//						for(int i=0;i<10;i++) {
//												send_motor1(33, -45, 254, 1);
//												send_motor1(44, -45, 254, 1);
//										}
//						check_mode_xuong = 0;
//						current_step_x = MOTOR_DONE_XUONG;
//					}
					
					break;
        default:
            current_step_x = MOTOR_IDLE_x;
            break;
    }
}
int a;
int flag_mode;
//#define GAP_CUM_1 100
//#define GAP_CUM_2 200
//#define GAP_CUM_3 300
//#define KHONG_GAP 400
#define CUM_DAY_DUOI_VAO HAL_GPIO_WritePin(GPIOC,GPIO_PIN_1,1)
#define CUM_DAY_DUOI_RA HAL_GPIO_WritePin(GPIOC,GPIO_PIN_1,0)
//#define CUM_DAY_TREN_LEN HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,1)
//#define CUM_DAY_TREN_XUONG HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,0)
#define GAP_DUOI_NHA HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,0)
#define GAP_DUOI_GAP HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,1)
#define GAP_TREN_NHA HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,0)
#define GAP_TREN_GAP HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,1)

 //Hàm 1: Gắp dưới
typedef enum {
    PREPARE_d,
    MOTOR_START_GAP_d,
    MOTOR_DUOI_GAP_d,
		MOTOR_WAIT,
    MOTOR_CHECK_GAP_d,
    GAP_COMPLETE_d
} gap_phoi_d_t;

// Hàm 2: Gắp trên
typedef enum {
    PREPARE_t,           // Thêm trạng thái chờ
    MOTOR_TREN_GAP_t,
    MOTOR_TREN_CHECK_t,
    GAP_COMPLETE_t
} gap_phoi_t_t;

// Hàm 3: Gắp dưới 2
typedef enum {
    PREPARE_d_2,
    MOTOR_START_GAP_d_2,
    MOTOR_DUOI_GAP_d_2,
		MOTOR_WAIT_2,
    MOTOR_CHECK_GAP_d_2,
    GAP_COMPLETE_d_2
} gap_phoi_d_t_2;

//// Hàm 4: Tha phoi
//typedef enum {
//    PREPARE_tha,           // Thêm trạng thái chờ
//    MOTOR_TREN_GAP_tha,
//    MOTOR_TREN_CHECK_tha,
//    GAP_COMPLETE_tha,
//		GAP_OK
//} tha_phoi;
//tha_phoi tha_phoi_1 = PREPARE_tha;

gap_phoi_d_t gap_phoi_1 = PREPARE_d;
gap_phoi_t_t gap_phoi_2 = PREPARE_t;
gap_phoi_d_t_2 gap_phoi_3 = PREPARE_d_2;

uint32_t tick1, tick2, tick3, tick4; // Tách biệt 2 biến thời gian

void gap_phoi1(int goc) {
    switch(gap_phoi_1) {
        case PREPARE_d:
            GAP_DUOI_NHA;
						GAP_TREN_NHA;
            tick1 = HAL_GetTick();
            gap_phoi_1 = MOTOR_START_GAP_d;
            break;

        case MOTOR_START_GAP_d:
            if(HAL_GetTick() - tick1 > 500) {
                CUM_DAY_DUOI_RA;
                send_motor2(55, goc, 100);
                tick1 = HAL_GetTick();
                gap_phoi_1 = MOTOR_DUOI_GAP_d;
            }
            break;

        case MOTOR_DUOI_GAP_d:
            if(HAL_GetTick() - tick1 > 500) {
                GAP_DUOI_GAP;
                tick1 = HAL_GetTick();
                gap_phoi_1 = MOTOR_WAIT;
            }
            break;
					
				case MOTOR_WAIT:
					if(HAL_GetTick() - tick1 > 500) {
								send_motor2(55, 0, 253);
                tick1 = HAL_GetTick();
                gap_phoi_1 = MOTOR_CHECK_GAP_d;
            }
					break;

        case MOTOR_CHECK_GAP_d:
            if(HAL_GetTick() - tick1 > 500) {
                CUM_DAY_DUOI_VAO;
                tick2 = HAL_GetTick();    
                gap_phoi_2 = MOTOR_TREN_GAP_t; 
                
                gap_phoi_1 = GAP_COMPLETE_d;
            }
            break;

        case GAP_COMPLETE_d:
            break;
    }
}

void gap_phoi2() {
    switch(gap_phoi_2) {
        case PREPARE_t:
            // Đứng im đợi Hàm 1 kích hoạt
            break;

        case MOTOR_TREN_GAP_t:
            if(HAL_GetTick() - tick2 > 500) {
                GAP_TREN_GAP;
                tick2 = HAL_GetTick();
                gap_phoi_2 = MOTOR_TREN_CHECK_t; // Sửa lỗi: gán cho gap_phoi_2
            }
            break;

        case MOTOR_TREN_CHECK_t:
            if(HAL_GetTick() - tick2 > 500) {
                GAP_DUOI_NHA;
                send_motor2(66, 60, 50);
                gap_phoi_2 = GAP_COMPLETE_t; // Sửa lỗi: gán cho gap_phoi_2
							
//								gap_phoi_3 = MOTOR_START_GAP_d_2;
            }
            break;

        case GAP_COMPLETE_t:
            break;
    }
}

void gap_phoi3(int goc2) {
    switch(gap_phoi_3) {
        case PREPARE_d_2:
            tick3 = HAL_GetTick();
            gap_phoi_3 = MOTOR_START_GAP_d_2;
            break;

        case MOTOR_START_GAP_d_2:
            if(HAL_GetTick() - tick3 > 750) {
								GAP_DUOI_NHA;
                CUM_DAY_DUOI_RA;
                send_motor2(55, goc2, 90);
                tick3 = HAL_GetTick();
                gap_phoi_3 = MOTOR_DUOI_GAP_d_2;
            }
            break;

        case MOTOR_DUOI_GAP_d_2:
            if(HAL_GetTick() - tick3 > 750) {
                GAP_DUOI_GAP;
                tick3 = HAL_GetTick();
                gap_phoi_3 = MOTOR_WAIT_2;
            }
            break;
					
				case MOTOR_WAIT_2:
					if(HAL_GetTick() - tick3 > 750) {
								send_motor2(55, 0, 253);
                tick3 = HAL_GetTick();
                gap_phoi_3 = MOTOR_CHECK_GAP_d_2;
            }
					break;

        case MOTOR_CHECK_GAP_d_2:
            if(HAL_GetTick() - tick3 > 750) {
                CUM_DAY_DUOI_VAO;
                
               
//                tick2 = HAL_GetTick();      // Khởi động mốc thời gian cho hàm 2
////                gap_phoi_1 = PREPARE_d; // Cho phép hàm 2 bắt đầu chạy
                
                gap_phoi_3 = GAP_COMPLETE_d_2;
            }
            break;

        case GAP_COMPLETE_d_2:
            break;
    }
}

//void tha_phoi1() {
//    switch(tha_phoi_1) {
//        case PREPARE_tha:
//            // Đứng im đợi Hàm 1 kích hoạt
//            break;

//        case MOTOR_TREN_GAP_tha:
//            if(HAL_GetTick() - tick2 > 150) {
//                send_motor2(66, 180, 90);
//                tick4 = HAL_GetTick();
//               tha_phoi_1 = MOTOR_TREN_CHECK_tha; // Sửa lỗi: gán cho gap_phoi_2
//            }
//            break;

//        case MOTOR_TREN_CHECK_tha:
//            if(HAL_GetTick() - tick4 > 150) {
//							runDirection(50,2700);
//							if (ctac_laygiao == 0)
//								{
//									robotStop(5);
//									GAP_TREN_NHA;
//									tick4 = HAL_GetTick();
//									tha_phoi_1 = GAP_COMPLETE_tha; // Sửa lỗi: gán cho gap_phoi_2
//								}
////								gap_phoi_3 = MOTOR_START_GAP_d_2;
//            }
//            break;
//						
//				case GAP_COMPLETE_tha:
//					if(HAL_GetTick() - tick4 > 150) {
//						runDirection(90, 900);
//						tick4 = HAL_GetTick();
//						tha_phoi_1 = GAP_OK;
//					}

//        case GAP_OK:
//					if(HAL_GetTick() - tick4 > 150) {
//						robotStop(5);
//					}
//            break;
//    }
//}

// 0: Phẳng (200), 1: Trung bình (400), 2: Cao (600)
const int CELL_HEIGHTS_XANH[16] = {
			 0,
    2, 1, 2,     
    3, 2, 1, 			
		2, 3, 2,     
    1, 2, 1,
		0, 0, 0
};
const int CELL_HEIGHTS_GAP_XANH[16] = {
			 0,
    2, 1, 2,     
    3, 2, 1, 			
		2, 3, 2,     
    1, 2, 1,
		0, 0, 0
};
const int CELL_HEIGHTS_DO[16] = {
		0,
    2, 1, 2,     
    3, 2, 1, 			
	2, 3, 2,     
    1, 2, 1,
	0, 0, 0
};
const int CELL_HEIGHTS_GAP_DO[16] = {
		0,
    2, 1, 2,     
    3, 2, 1, 			
	2, 3, 2,     
    1, 2, 1,
		0, 0, 0
};
int mission_data[12][3]; // Mảng nhận từ máy tính: [Vị trí][Lựa chọn A][Vi tri Phoi]
int total_steps = 0;     


void khong_gap() { }

int check_sensor_phoi() {
    return 1; 
}
//===========================Code 21/4/2026=====================================
int current_robot_angle = 0;
int x_curr;
int y_curr;
int x_targ;
int y_targ;
int target_angle;
int check_step1;
//============
int x_curr_gap;
int y_curr_gap;
int x_targ_gap;
int y_targ_gap;
int step_index = 0;
int current_cell_gap = 0; // Vị trí hiện tại của bộ phận gắp
int h_curr_gap;           // Độ cao hiện tại của bộ phận gắp
int h_targ_gap;           // Độ cao mục tiêu của bộ phận gắp
static uint32_t last_tick_fsm = 0;

int current_cell = 0;

uint32_t last_tick_move = 0; 

uint8_t total_step(int mission_data[13]) {
    uint8_t sum = 0;
    for(int i = 0; i < 13; i++) {
        if(mission_data[i] != 0) {
            sum++;
        }	
    }
    return sum;
}
void reset_en_all() {
	ClearEncoder(2);
	ClearEncoder(5);
}
uint8_t check_hanhdong(uint8_t input) {
		if(input != 0) {
			return 1;
		}
		else return 0;	
}


//================Ver3==================

int tinh_khoang_cach_o(uint8_t o_A, uint8_t o_B) {
    if (o_A == 0 || o_B == 0) return 99;
    int hang_A = (o_A - 1) / 3; int cot_A  = (o_A - 1) % 3;
    int hang_B = (o_B - 1) / 3; int cot_B  = (o_B - 1) % 3;
    return abs(hang_A - hang_B) + abs(cot_A - cot_B);
}

//=========================Ver4============================
#define GAP_CUM_1       301
#define GAP_CUM_2       302
#define GAP_CUM_3       303
#define NHA_PHOI_1      101
#define NHA_PHOI_2      102

#define KHONG_HANH_DONG   400  // Chạy lướt qua, không kích hoạt cơ cấu4

extern uint8_t vi_tri[5];    
extern uint8_t gap_phoi[2];  
extern uint8_t bo_phoi[2];   

extern int total_steps;

// Hàm tính khoảng cách Manhattan của ông
extern int tinh_khoang_cach_o(uint8_t o_A, uint8_t o_B);

//void setup_test_data(void) {
//    for (int i = 0; i < 6; i++) {
//        mission_data[i][0] = 0;
//        mission_data[i][1] = KHONG_HANH_DONG; 
//        mission_data[i][2] = 0;
//    }

//    // Nạp cố định lộ trình di chuyển 5 ô vào Cột 0 (Giữ nguyên)
//    for (int i = 0; i < 5; i++) {
//        mission_data[i][0] = vi_tri[i];        
//    }
//    total_steps = 5;

//    uint8_t gap_phoi_da_giao[2] = {0, 0};
//    uint8_t bo_phoi_da_giao[2]  = {0, 0};

//    // --- SỬA TỪ ĐÂY ---
//    for (int step = 0; step < 5; step++) {
//        uint8_t o_robot_dung = 0;

//        // Nếu là bước đầu tiên (step = 0), vị trí thực tế của robot là ô xuất phát (ô 0)
//        if (step == 0) {
//            o_robot_dung = 0; 
//        } else {
//            // Từ bước sau trở đi, vị trí robot đang đứng chính là ô đích của bước trước đó (step - 1)
//            o_robot_dung = mission_data[step - 1][0]; 
//        }

//        // Nếu robot đang ở ô 0 và chưa di chuyển, hoặc dữ liệu lỗi thì bỏ qua
//        // (Bạn có thể bỏ `if (o_robot_dung == 0) continue;` nếu ô xuất phát quy ước là 0)
//        
//        int hanh_dong_tot_nhat = KHONG_HANH_DONG;
//        uint8_t o_muc_tieu_tot_nhat = 0;
//        int khoang_cach_nho_nhat = 999; 
//        
//        int idx_gap_trung = -1;
//        int idx_bo_trung  = -1;

//        // --- QUÉT MẢNG GẮP PHÔI ---
//        if (gap_phoi[0] != 0 && gap_phoi_da_giao[0] == 0) {
//            int kc = tinh_khoang_cach_o(o_robot_dung, gap_phoi[0]);
//            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
//                khoang_cach_nho_nhat = kc;
//                hanh_dong_tot_nhat = GAP_CUM_1;
//                o_muc_tieu_tot_nhat = gap_phoi[0];
//                idx_gap_trung = 0;
//                idx_bo_trung = -1; 
//            }
//        }
//        if (gap_phoi[1] != 0 && gap_phoi_da_giao[1] == 0) {
//            int kc = tinh_khoang_cach_o(o_robot_dung, gap_phoi[1]);
//            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
//                khoang_cach_nho_nhat = kc;
//                hanh_dong_tot_nhat = GAP_CUM_2;
//                o_muc_tieu_tot_nhat = gap_phoi[1];
//                idx_gap_trung = 1;
//                idx_bo_trung = -1;
//            }
//        }

//        // --- QUÉT MẢNG BỎ PHÔI ---
//        if (bo_phoi[0] != 0 && bo_phoi_da_giao[0] == 0) {
//            int kc = tinh_khoang_cach_o(o_robot_dung, bo_phoi[0]);
//            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
//                khoang_cach_nho_nhat = kc;
//                hanh_dong_tot_nhat = NHA_PHOI_1;
//                o_muc_tieu_tot_nhat = bo_phoi[0];
//                idx_bo_trung = 0;
//                idx_gap_trung = -1; 
//            }
//        }
//        if (bo_phoi[1] != 0 && bo_phoi_da_giao[1] == 0) {
//            int kc = tinh_khoang_cach_o(o_robot_dung, bo_phoi[1]);
//            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
//                khoang_cach_nho_nhat = kc;
//                hanh_dong_tot_nhat = NHA_PHOI_2;
//                o_muc_tieu_tot_nhat = bo_phoi[1];
//                idx_bo_trung = 1;
//                idx_gap_trung = -1;
//            }
//        }

//        // Nạp hành động tìm được vào đúng step hiện tại
//        mission_data[step][1] = hanh_dong_tot_nhat;
//        mission_data[step][2] = o_muc_tieu_tot_nhat; 

//        if (idx_gap_trung != -1) {
//            gap_phoi_da_giao[idx_gap_trung] = 1;
//        }
//        if (idx_bo_trung != -1) {
//            bo_phoi_da_giao[idx_bo_trung] = 1;
//        }
//    }

//    // 4. Logic rẽ nhánh cuối lộ trình di chuyển (Giữ nguyên)
//    if (mission_data[4][0] == 12) {
//        mission_data[5][0] = 15;        mission_data[5][1] = KHONG_HANH_DONG;        mission_data[5][2] = 0;
//        total_steps = 6;
//    } 
//    else if (mission_data[4][0] == 10) {
//        mission_data[5][0] = 13;        mission_data[5][1] = KHONG_HANH_DONG;        mission_data[5][2] = 0;
//        total_steps = 6;
//    }
//}
void setup_test_data(void) {
    // 1. Reset sạch toàn bộ mảng dữ liệu nhiệm vụ (đảm bảo an toàn)
    for (int i = 0; i < 10; i++) {
        mission_data[i][0] = 0;
        mission_data[i][1] = KHONG_HANH_DONG; 
        mission_data[i][2] = 0;
    }

    // 2. Nạp cố định lộ trình di chuyển 5 ô chính vào Cột 0
    for (int i = 0; i < 5; i++) {
        mission_data[i][0] = vi_tri[i]; // {2, 5, 8, 11, 12}      
    }
    total_steps = 5;

    uint8_t gap_phoi_da_giao[2] = {0, 0};
    uint8_t bo_phoi_da_giao[2]  = {0, 0};

    // =========================================================================
    // 🌟 TRƯỜNG HỢP ĐẶC BIỆT: NẾU CÓ PHÔI Ở Ô 2 -> ÉP GẮP NGAY TỪ BƯỚC ĐẦU TIÊN (Step 0)
    // =========================================================================
    // Kiểm tra xem trong mảng gap_phoi có phần tử nào nằm ở ô 2 không
    for (int i = 0; i < 2; i++) {
        if (gap_phoi[i] == 2) { 
            // Nếu tìm thấy phôi ở ô 2, ép lệnh gắp vào ngay step 0 
            // (Khi xe chạy từ 0 lên 2, tới nơi sẽ thực hiện gắp ô 2 ngay lập tức)
            mission_data[0][1] = (i == 0) ? GAP_CUM_1 : GAP_CUM_2;
            mission_data[0][2] = 2; // target_cell_gap = 2
            gap_phoi_da_giao[i] = 1; // Đánh dấu đã xử lý xong phôi này
            break; // Chỉ gắp 1 phôi tại ô 2 ở bước xuất phát này
        }
    }

    // =========================================================================
    // 🔄 TRƯỜNG HỢP PHÔI Ở Ô KHÁC: CHẠY LOGIC QUÈT TỰ ĐỘNG (BẮT ĐẦU QUÉT TỪ STEP 0 HOẶC 1)
    // =========================================================================
    for (int step = 0; step < 5; step++) {
        
        // SỬA ĐỔI: Nếu step 0 đã bị chiếm bởi lệnh gắp ô 2 ở trên thì bỏ qua, không quét đè
        if (step == 0 && mission_data[0][1] != KHONG_HANH_DONG) {
            continue; 
        }

        uint8_t o_robot_dung = 0;
        if (step == 0) {
            o_robot_dung = 0; 
        } else {
            o_robot_dung = mission_data[step - 1][0]; 
        }
        
        int hanh_dong_tot_nhat = KHONG_HANH_DONG;
        uint8_t o_muc_tieu_tot_nhat = 0;
        int khoang_cach_nho_nhat = 999; 
        
        int idx_gap_trung = -1;
        int idx_bo_trung  = -1;

        // --- QUÉT MẢNG GẮP PHÔI ---
        if (gap_phoi[0] != 0 && gap_phoi_da_giao[0] == 0) {
            int kc = tinh_khoang_cach_o(o_robot_dung, gap_phoi[0]);
            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
                khoang_cach_nho_nhat = kc;
                hanh_dong_tot_nhat = GAP_CUM_1;
                o_muc_tieu_tot_nhat = gap_phoi[0];
                idx_gap_trung = 0;
                idx_bo_trung = -1; 
            }
        }
        if (gap_phoi[1] != 0 && gap_phoi_da_giao[1] == 0) {
            int kc = tinh_khoang_cach_o(o_robot_dung, gap_phoi[1]);
            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
                khoang_cach_nho_nhat = kc;
                hanh_dong_tot_nhat = GAP_CUM_2;
                o_muc_tieu_tot_nhat = gap_phoi[1];
                idx_gap_trung = 1;
                idx_bo_trung = -1;
            }
        }

        // --- QUÉT MẢNG BỎ PHÔI ---
        if (bo_phoi[0] != 0 && bo_phoi_da_giao[0] == 0) {
            int kc = tinh_khoang_cach_o(o_robot_dung, bo_phoi[0]);
            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
                khoang_cach_nho_nhat = kc;
                hanh_dong_tot_nhat = NHA_PHOI_1;
                o_muc_tieu_tot_nhat = bo_phoi[0];
                idx_bo_trung = 0;
                idx_gap_trung = -1; 
            }
        }
        if (bo_phoi[1] != 0 && bo_phoi_da_giao[1] == 0) {
            int kc = tinh_khoang_cach_o(o_robot_dung, bo_phoi[1]);
            if (kc <= 1 && kc < khoang_cach_nho_nhat) {
                khoang_cach_nho_nhat = kc;
                hanh_dong_tot_nhat = NHA_PHOI_2;
                o_muc_tieu_tot_nhat = bo_phoi[1];
                idx_bo_trung = 1;
                idx_gap_trung = -1;
            }
        }

        // Nạp hành động tìm được vào đúng step hiện tại
        mission_data[step][1] = hanh_dong_tot_nhat;
        mission_data[step][2] = o_muc_tieu_tot_nhat; 

        if (idx_gap_trung != -1)  gap_phoi_da_giao[idx_gap_trung] = 1;
        if (idx_bo_trung != -1)   bo_phoi_da_giao[idx_bo_trung] = 1;
    }

    // 4. Logic rẽ nhánh cuối lộ trình di chuyển (Giữ nguyên)
    if (mission_data[4][0] == 12) {
        mission_data[5][0] = 15;        mission_data[5][1] = KHONG_HANH_DONG;        mission_data[5][2] = 0;
        total_steps = 6;
    } 
    else if (mission_data[4][0] == 10) {
        mission_data[5][0] = 13;        mission_data[5][1] = KHONG_HANH_DONG;        mission_data[5][2] = 0;
        total_steps = 6;
    }
}
int check_target;
int angle = -1;


int calculate_target_angle(int current_cell, int target_cell, int san) {
    int x_curr = (current_cell - 1) % 3;
    int y_curr = (current_cell - 1) / 3;
    int x_targ = (target_cell - 1) % 3;
    int y_targ = (target_cell - 1) / 3;

    if (current_cell == 0 && target_cell == 2) {
			return 0;
			
	}

    if(san == 1) {
            if (y_targ > y_curr) {
                return 0;  
            } 
            else if (y_targ < y_curr) {
                return 1800; 
            } 
            else if (x_targ < x_curr) {
                return 900;  
            } 
            else if (x_targ > x_curr) {
                return -900; 
            }
    }
    if (san == 2) {
            if (y_targ > y_curr) {
                return 0;  
            } 
            else if (y_targ < y_curr) {
                return 1800; 
            } 
            else if (x_targ < x_curr) {
                return 900;  
            } 
            else if (x_targ > x_curr) {
                return -900; 
            }
    }
    

    return current_robot_angle; 
}
typedef enum {
    MISSION_CHECK_ACTION,    
    MISSION_EXECUTE_ACTION, 
    MISSION_DECIDE_MOVE,
		MISSION_SELECT_TURN,
    MISSION_TURN,
		TURN_CHECK,
		MISSION_TURN_NEXT,
		WAITING_CALIB,
		MISSION_CALIB_STOP,
		WAITING_CALIB_GAP,
		MISSION_CALIB_STOP_GAP,
    MISSION_EXECUTING_MOVE,  
    MISSION_WAIT_NEXT        
} MissionPhase;

static MissionPhase mission_phase = MISSION_DECIDE_MOVE; // Bắt đầu bằng việc check lệnh
void execute_auto_gap(uint8_t hanhdong) {
};
static uint8_t is_climbing_started = 0;
int tickx;
int h_targ;
int h_curr;
int goc_check;
int check_jung;
int check_calib;
int target_cell;
int action_cmd;
int target_cell_gap;
void execute_robot_action(int action_id) {
    switch (action_id) {
        case GAP_CUM_1:
            gap_phoi1(90);
            break;
        case GAP_CUM_2:
            gap_phoi2();
            break;
				case GAP_CUM_3:
						gap_phoi3(90);
        default:
            break;
    }
}
int done_action = 0;
typedef enum {
		EXEC_SUB_START,
		EXEC_CHECK_START,
    EXEC_SUB_ADJUST,  
    EXEC_SUB_WAIT,
		EXEC_SUB_STOP,
		EXEC_LOCK_RB,
		EXEC_SUB_GAP_d,
    EXEC_SUB_GAP     
} ExecSubPhase;
int exec_tick;

int s_dist;
static ExecSubPhase exec_sub = EXEC_SUB_START;
int error_x;
typedef enum{
	START_CALIB,
	WAIT_DOWN,
	DOWN_OK
} calib_xuong;

calib_xuong calib_x =  START_CALIB;
int tick_d;
int check_gap;
int tick_gap3;
int check_step;
uint8_t run_zone_2_v1(int san) {
		error_x = error_xla*5;
    if (step_index >= total_steps) {
        robotStop(7);
    }
		static int last_delayed_step = -1; 
    if ((target_cell == 10 || target_cell == 12) && last_delayed_step != step_index) {

        if (mission_phase == MISSION_WAIT_NEXT) {
            if (HAL_GetTick() - last_tick_fsm < 2000) { 
                robotStop(7); 
            } else {
                last_delayed_step = step_index;
            }
        }
    }
		if (san == 1) {
			    h_curr = CELL_HEIGHTS_XANH[current_cell ];
					h_targ = CELL_HEIGHTS_XANH[target_cell ];
					h_curr_gap = CELL_HEIGHTS_GAP_XANH[current_cell_gap];
					h_targ_gap = CELL_HEIGHTS_GAP_XANH[target_cell_gap];
		}
		if (san == 2) {
			    h_curr = CELL_HEIGHTS_DO[current_cell ];
					h_targ = CELL_HEIGHTS_DO[target_cell ];
					h_curr_gap = CELL_HEIGHTS_GAP_DO[current_cell_gap];
					h_targ_gap = CELL_HEIGHTS_GAP_DO[target_cell_gap];
		}
    switch (mission_phase) {
			 case MISSION_DECIDE_MOVE:
						done_action = 0; 
						target_cell = mission_data[step_index][0];
						action_cmd  = mission_data[step_index][1];
						target_cell_gap = mission_data[step_index][2];
						
						if (target_cell != current_cell) {
								mission_phase = MISSION_SELECT_TURN;
						} else {
								step_index++;
								mission_phase = MISSION_WAIT_NEXT;
						}
						break;

						case MISSION_SELECT_TURN:
								check_step = 1;
								if (action_cmd != KHONG_HANH_DONG && done_action == 0) {
										target_angle = calculate_target_angle(current_cell, target_cell_gap, san); 
								} 
								else {
										target_angle = calculate_target_angle(current_cell, target_cell, san);
								}
								mission_phase = MISSION_TURN;
								break;
				case MISSION_TURN:
				 if(h_curr % 2 == 0 || h_curr % 3 == 1){
						for(int i=0;i<10;i++){
							send_motor1(11,135,253,1);
							send_motor1(22,135,253,1);
//							send_motor1(33,-45,253,1);
//							send_motor1(44,-45,253,1);
						}
					}
						mission_phase = TURN_CHECK;
						tick = HAL_GetTick();
						break;
					
			 case TURN_CHECK:
					if(HAL_GetTick() - tick > 500){
						turnDirection(120, target_angle - current_robot_angle);
						mission_phase = MISSION_TURN_NEXT;
					}
						break;
					
				case MISSION_TURN_NEXT:
					if (turnDirection_Check()) {
							robotStop(7);
							current_robot_angle = target_angle;
							tick = HAL_GetTick();
							
							if (done_action == 0 && action_cmd != KHONG_HANH_DONG) {
									mission_phase = MISSION_EXECUTE_ACTION; 
							} 

							else if(check_gap == 2 || check_gap == 4){
								
									mission_phase = MISSION_EXECUTING_MOVE; 
							}
							else{
								mission_phase = WAITING_CALIB;
							}
					}
					break;
        case MISSION_CHECK_ACTION:
						
            if (action_cmd == GAP_CUM_1 || action_cmd == GAP_CUM_2 || action_cmd == GAP_CUM_3 ) {
                mission_phase = MISSION_TURN;
								tick = HAL_GetTick();
            } else {
                mission_phase = WAITING_CALIB;
            }
            break;
				case MISSION_EXECUTE_ACTION:
					check_step =2;
						if (action_cmd == GAP_CUM_1) {
								switch(exec_sub) {
									case EXEC_SUB_START:
										exec_tick = HAL_GetTick();
										exec_sub = EXEC_CHECK_START;
										break;
									case EXEC_CHECK_START:
												check_step = 11;
//												robotLock_Position(-error_xla, 0, 70, 70, 2.9f, 0.05f, 0.1f, 2);
//												if (HAL_GetTick() - exec_tick > 2800) {
													if(error_xla > 0) {
														runDirection(30, 0);
														if(error_xla > 0 && error_xla < 2) {
																robotStop(7);
																exec_sub = EXEC_SUB_ADJUST;
																exec_tick = HAL_GetTick();
														}
													} 
													if(error_xla < 0) {
														runDirection(30, 1800);
														if(error_xla < 0 && error_xla > -2) {
																robotStop(7);
																exec_sub = EXEC_SUB_ADJUST;
																exec_tick = HAL_GetTick();
														}
													} 
//														exec_sub = EXEC_SUB_ADJUST;
//														exec_tick = HAL_GetTick();
//												}

												break;
									
										case EXEC_SUB_ADJUST:
												if (h_targ_gap > h_curr_gap) {
														check_gap = 1;
														check_step = 10;
														runDirection(40, 900);
														exec_tick = HAL_GetTick();
														exec_sub = EXEC_SUB_WAIT;
												} else if (h_targ_gap < h_curr_gap) {
													check_step = 12;
														calib_pos_in_meihua(-error_x,0);
													if(HAL_GetTick() - exec_tick > 1000){
														runDirection(15, 900);
														exec_tick = HAL_GetTick();
														exec_sub = EXEC_SUB_STOP;
													}												
												}
													
												break;
												
										case EXEC_SUB_STOP:
												if(_cthanhtrinh_tren == 1 && _cthanhtrinh_duoi == 0 ){
															check_gap = 2;
															robotStop(7);
															exec_tick = HAL_GetTick();
															exec_sub = EXEC_SUB_GAP_d;
												}			
												break;
												
										case EXEC_SUB_WAIT:

												if(HAL_GetTick() - exec_tick > 1000){
													if(check_gap == 1){
														exec_sub = EXEC_SUB_GAP;
													}
												}
												break;
												
										case EXEC_SUB_GAP_d:
												gap_phoi1(180);
												HAL_Delay(500);
												gap_phoi2();
												HAL_Delay(500);
												if (gap_phoi_2 == GAP_COMPLETE_t) {
														done_action = 1;
														gap_phoi_1 = PREPARE_d;
														gap_phoi_2 = PREPARE_t;
														gap_phoi_3 = PREPARE_d_2;
														current_cell_gap = target_cell_gap;
														runDirection(30, 2700);
														HAL_Delay(200);
														exec_sub = EXEC_SUB_START; // Reset cho lần sau
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;

										case EXEC_SUB_GAP:
												gap_phoi1(90);
												HAL_Delay(500);
												gap_phoi2();
												HAL_Delay(500);
												if (gap_phoi_2 == GAP_COMPLETE_t) {
														done_action = 1;
														gap_phoi_1 = PREPARE_d;
														gap_phoi_2 = PREPARE_t;
														gap_phoi_3 = PREPARE_d_2;
														current_cell_gap = target_cell_gap;
														robotLock_Position(-error_x, 315 - distanceSick(&_F_POS_sick), 60, 50, 4.5f, 0.1f,0.01, 70);
														exec_sub = EXEC_SUB_START; // Reset cho lần sau
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
								}
						}
						else if (action_cmd == GAP_CUM_2) {
								switch(exec_sub) {
									case EXEC_SUB_START:
										tick_gap3 = HAL_GetTick();
										exec_sub = EXEC_CHECK_START;
										break;
									case EXEC_CHECK_START:
												if(error_xla > 0) {
														runDirection(30, 0);
														if(error_xla > 0 && error_xla < 2) {
																robotStop(7);
																exec_sub = EXEC_SUB_ADJUST;
																exec_tick = HAL_GetTick();
														}
													} 
													if(error_xla < 0) {
														runDirection(30, 1800);
														if(error_xla < 0 && error_xla > -2) {
																robotStop(7);
														exec_sub = EXEC_SUB_ADJUST;
														tick_gap3 = HAL_GetTick();
														}
													} 
												break;
										case EXEC_SUB_ADJUST:
												if (h_targ_gap > h_curr_gap) {
														check_gap = 3;
														runDirection(40, 900);
														tick_gap3 = HAL_GetTick();
														exec_sub = EXEC_SUB_WAIT;
												} else if (h_targ_gap < h_curr_gap) {
														check_gap = 4;
														calib_pos_in_meihua(-error_x,0);
													if(HAL_GetTick() - tick_gap3 > 1000){
														runDirection(15, 900);
														tick_gap3 = HAL_GetTick();
														exec_sub = EXEC_SUB_STOP;
													}												
												}
												break;

										case EXEC_SUB_STOP:
												if(_cthanhtrinh_tren == 1 && _cthanhtrinh_duoi == 0 ){
															robotStop(7);
															tick_gap3 = HAL_GetTick();
															exec_sub = EXEC_SUB_GAP_d;
												}		
												break;
										
										case EXEC_SUB_WAIT:

												if(HAL_GetTick() - tick_gap3 > 1000){
													if(check_gap == 3){
														exec_sub = EXEC_SUB_GAP;
													}
												}
												break;
												
										case EXEC_SUB_GAP_d:
												HAL_Delay(500);
												gap_phoi3(180);
												HAL_Delay(500);
												if (gap_phoi_3 == GAP_COMPLETE_d_2) {
														done_action = 1;
														gap_phoi_3 = PREPARE_d_2;
														exec_sub = EXEC_SUB_START; 
														runDirection(40, 2700);
														HAL_Delay(200);
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
										case EXEC_SUB_GAP:
												HAL_Delay(500);
												gap_phoi3(90);
												HAL_Delay(500);
												if (gap_phoi_3 == GAP_COMPLETE_d_2) {
														done_action = 1;
														gap_phoi_3 = PREPARE_d_2;
														exec_sub = EXEC_SUB_START;
														robotLock_Position(-error_x, 345 - distanceSick(&_F_POS_sick), 60, 80, 4.5f, 0.1f,0.01, 70);
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
								}
						}
               else if (action_cmd == NHA_PHOI_1) {
                switch(exec_sub) {
									case EXEC_SUB_START:
										tick_gap3 = HAL_GetTick();
										exec_sub = EXEC_CHECK_START;
										break;
									case EXEC_CHECK_START:
												robotLock_Position(-error_xla*2, 0, 70, 80, 3.7f, 0.2f, 0.3, 10);
												if (HAL_GetTick() - tick_gap3 > 1000) {
														exec_sub = EXEC_SUB_ADJUST;
														tick_gap3 = HAL_GetTick();
												}
												break;
										case EXEC_SUB_ADJUST:
												if (h_targ_gap > h_curr_gap) {
														check_gap = 3;
														runDirection(40, 900);
														tick_gap3 = HAL_GetTick();
														exec_sub = EXEC_SUB_WAIT;
												} else if (h_targ_gap < h_curr_gap) {
														check_gap = 4;
														calib_pos_in_meihua(-error_x,0);
													if(HAL_GetTick() - tick_gap3 > 1000){
														runDirection(15, 900);
														tick_gap3 = HAL_GetTick();
														exec_sub = EXEC_SUB_STOP;
													}												
												}
												break;

										case EXEC_SUB_STOP:
												if(_cthanhtrinh_tren == 1 && _cthanhtrinh_duoi == 0 ){
															robotStop(7);
															tick_gap3 = HAL_GetTick();
															exec_sub = EXEC_SUB_GAP_d;
												}		
												break;
										
										case EXEC_SUB_WAIT:

												if(HAL_GetTick() - tick_gap3 > 1000){
													if(check_gap == 3){
														exec_sub = EXEC_SUB_GAP;
													}
												}
												break;
												
										case EXEC_SUB_GAP_d:
												HAL_Delay(1000);
												gap_phoi3(180);
												HAL_Delay(1000);
												if (gap_phoi_3 == GAP_COMPLETE_d_2) {
														done_action = 1;
														gap_phoi_3 = PREPARE_d_2;
														exec_sub = EXEC_SUB_START; 
														runDirection(40, 2700);
														HAL_Delay(200);
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
										case EXEC_SUB_GAP:
												HAL_Delay(500);
												gap_phoi3(90);
												HAL_Delay(500);
												if (gap_phoi_3 == GAP_COMPLETE_d_2) {
														done_action = 1;
														gap_phoi_3 = PREPARE_d_2;
														exec_sub = EXEC_SUB_START;
														robotLock_Position(-error_x, 345 - distanceSick(&_F_POS_sick), 60, 80, 4.5f, 0.1f,0.01, 70);
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
								}

                        }
                        else if (action_cmd == NHA_PHOI_2) {
                            		switch(exec_sub) {
									case EXEC_SUB_START:
										tick_gap3 = HAL_GetTick();
										exec_sub = EXEC_CHECK_START;
										break;
									case EXEC_CHECK_START:
												if (HAL_GetTick() - tick > 1000) {
												if (distanceSick(&_F_POS_sick) <= 500) {
														calib_pos_in_meihua(-error_x, 345 - distanceSick(&_F_POS_sick));
														tick = HAL_GetTick(); 
														mission_phase = MISSION_CALIB_STOP;
												} else {
														robotStop(7);
														current_step = MOTOR_IDLE_START;
														current_step_x = MOTOR_IDLE_x;
														last_tick_fsm = HAL_GetTick();
														mission_phase = MISSION_EXECUTING_MOVE;
												}
										}
												break;
										case EXEC_SUB_ADJUST:
												if (h_targ_gap > h_curr_gap) {
														check_gap = 3;
														runDirection(50, 900);
														tick_gap3 = HAL_GetTick();
														exec_sub = EXEC_SUB_WAIT;
												} else if (h_targ_gap < h_curr_gap) {
														check_gap = 4;
														calib_pos_in_meihua(-error_x,0);
													if(HAL_GetTick() - tick_gap3 > 1000){
														runDirection(15, 900);
														tick_gap3 = HAL_GetTick();
														exec_sub = EXEC_SUB_STOP;
													}												
												}
												break;

										case EXEC_SUB_STOP:
												if(_cthanhtrinh_tren == 1 && _cthanhtrinh_duoi == 0 ){
															robotStop(7);
															tick_gap3 = HAL_GetTick();
															exec_sub = EXEC_SUB_GAP_d;
												}		
												break;
										
										case EXEC_SUB_WAIT:

												if(HAL_GetTick() - tick_gap3 > 1000){
													if(check_gap == 3){
														exec_sub = EXEC_SUB_GAP;
													}
												}
												break;
												
										case EXEC_SUB_GAP_d:
												HAL_Delay(1000);
												gap_phoi3(180);
												HAL_Delay(1000);
												if (gap_phoi_3 == GAP_COMPLETE_d_2) {
														done_action = 1;
														gap_phoi_3 = PREPARE_d_2;
														exec_sub = EXEC_SUB_START; 
														runDirection(40, 2700);
														HAL_Delay(200);
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
										case EXEC_SUB_GAP:
												HAL_Delay(500);
												gap_phoi3(90);
												HAL_Delay(500);
												if (gap_phoi_3 == GAP_COMPLETE_d_2) {
														done_action = 1;
														gap_phoi_3 = PREPARE_d_2;
														exec_sub = EXEC_SUB_START;
														robotLock_Position(-error_x, 345 - distanceSick(&_F_POS_sick), 60, 80, 4.5f, 0.1f,0.01, 70);
														tick = HAL_GetTick();
														mission_phase = MISSION_SELECT_TURN;
												}
												break;
								}
                        }
						else {
								mission_phase = WAITING_CALIB;
						}
						break;


				case WAITING_CALIB:
					check_step =6;
						if (HAL_GetTick() - tick > 1000) {
								if (distanceSick(&_F_POS_sick) <= 500) {
										calib_pos_in_meihua(-error_x, 345 - distanceSick(&_F_POS_sick));
										tick = HAL_GetTick(); 
										mission_phase = MISSION_CALIB_STOP;
								} else {
										robotStop(7);
										current_step = MOTOR_IDLE_START;
										current_step_x = MOTOR_IDLE_x;
										last_tick_fsm = HAL_GetTick();
										mission_phase = MISSION_EXECUTING_MOVE;
						 		}
						}
						break;
				case MISSION_CALIB_STOP:
					check_step =5;
					 s_dist = distanceSick(&_F_POS_sick);
						if (s_dist > 600) {
								robotStop(7);
								mission_phase = MISSION_EXECUTING_MOVE;
								break;
						}
						if (robotLock_Position(-error_x, 345 - distanceSick(&_F_POS_sick), 60, 80, 0.5678f, 0.0015f,0.01,  15)) {
								if (HAL_GetTick() - tick > 1000) {
										robotStop(7);
										current_step = MOTOR_IDLE_START;
										current_step_x = MOTOR_IDLE_x;
										last_tick_fsm = HAL_GetTick();
										mission_phase = MISSION_EXECUTING_MOVE;
								}
						}
						break;

				 
        case MISSION_EXECUTING_MOVE:
					check_step =4;
            if (h_targ > h_curr) {
              leo_bac();
							check_jung = 2;
                if (current_step == MOTOR_LEO_DONE) {
                    current_cell = target_cell;
										current_cell_gap = target_cell;
										mission_data[step_index][2] = current_cell;
                    current_robot_angle = target_angle; // Cập nhật hướng hiện tại
                    step_index++;
                    mission_phase = MISSION_WAIT_NEXT; 
                }
            } 
            else if (h_targ < h_curr) {
							switch(calib_x){
								case START_CALIB:
									ClearEncoder(2);ClearEncoder(5);
									if (HAL_GetTick() - tick >570)
									{
											calib_x = WAIT_DOWN;
											tick_d = HAL_GetTick();
									}
									break;
								case WAIT_DOWN:
									doc_en_all();
									if (abs(en2) < quydoi1m(0.06)) runDirection(50, 2700);
									calib_x = DOWN_OK;
									break;
								case DOWN_OK:
									xuong_bac(); 
									check_jung = 1;
									if (current_step_x == MOTOR_DONE_XUONG) {
											current_cell = target_cell;
											current_cell_gap = current_cell;
											current_robot_angle = target_angle; // Cập nhật hướng hiện tại
											step_index++;
											send_motor2(55,0,50);
											last_tick_fsm = HAL_GetTick();
											calib_x = START_CALIB;
											mission_phase = MISSION_WAIT_NEXT; 
                }
									break;
            }
					}
						break;

        case MISSION_WAIT_NEXT:
            if (HAL_GetTick() - last_tick_fsm >= 1800) {
                mission_phase = MISSION_DECIDE_MOVE;
            }
						if(current_cell == 15 || current_cell == 13) {
							return 1;
						}
            break;
			
    }

		return 0;
}

//===========================Zone3====================================

//================test===================
uint8_t last_button_state = 0; // Lưu trạng thái nút bấm trước đó

int rx_data;
int current_step1 = 0;
int target_cell ;
/* --- BIẾN TOÀN CỤC --- */
int is_mission_running = 0; // 0: Dừng, 1: Đang chạy

//===============================ZONE 3===============================

int tickz3;
	typedef enum{
		START_Z3,
		ZONE2_BREAK_X,
		ZONE2_BREAK_Y,
		Leo_doc,
		Run_to_Caro,
		check_run,
		Tha_phoi,
		WAIT_STABLE,
		Finish,
		MOTOR_TREN_GAP_tha,
    MOTOR_TREN_CHECK_tha,
    GAP_COMPLETE_tha,
		THA_OK,
		GAP_OK,
		done
} STEP_z3;
STEP_z3 stepz3 = START_Z3;
int check_return_z2;
 static uint8_t motor_started = 0;
typedef enum {
    TEST_IDLE,
    TEST_MOVE_STAGE_1, 
    TEST_MOVE_STAGE_2, 
    TEST_COMPLETED     
} TestState;

static TestState current_test_state = TEST_MOVE_STAGE_1;
int test1_fsm() {
    doc_en_all(); 

    switch (current_test_state) {
        case TEST_MOVE_STAGE_1:
            runDirection(100, 2700);
            if (abs(en2) > quydoi1m(0.7f)) {
                robotStop(7);
                if (check_return_z2 == 0) {
                    current_test_state = TEST_MOVE_STAGE_2;
                } else {
                    current_test_state = TEST_COMPLETED;
                }
            }
            break;
        case TEST_MOVE_STAGE_2:
            runDirection(100, 900);
            if (abs(en2) > quydoi1m(1.2f)) {
                robotStop(7);
                current_test_state = TEST_COMPLETED;
            }
            break;

        case TEST_COMPLETED:
						return 1;
            robotStop(7);
            break;

        default:
            robotStop(7);
            break;
    }
	}


int check_tt_zone2_break;
uint8_t code_danh_doikhang(uint8_t chien_thuat, uint8_t san, uint8_t hang) {
		if(san == 1) {
				if(chien_thuat == 1) { // Danh 2 o tang 2
						switch(stepz3) {
								case START_Z3:
										en2 = 0;
										current_test_state = TEST_MOVE_STAGE_1; 
										stepz3 = ZONE2_BREAK_X;
										break;

								case ZONE2_BREAK_X:
										if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												stepz3 = ZONE2_BREAK_Y; 
										}
										break;

								case ZONE2_BREAK_Y:
										if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												reset_en_all();
												stepz3 = Leo_doc;
												tickz3 = HAL_GetTick(); 
										}
										break;

								case Leo_doc:
										runDirection(145, 900);
										if (HAL_GetTick() - tickz3 >= 3300) {
												robotStop(7);
												tickz3 = HAL_GetTick();
												stepz3 = WAIT_STABLE;
										}
										break;

								case WAIT_STABLE:
										if (HAL_GetTick() - tickz3 >= 200) {
												tickz3 = HAL_GetTick();
												stepz3 = Run_to_Caro;
										}
										break;

								case Run_to_Caro:
										if(HAL_GetTick() - tickz3 >= 200){
												if(turnDirection_Check()){
														if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
																stepz3 = check_run;
																robotStop(7);
														}
												}
										} else {
												turnDirection(60, 900);
										}
										break;
																
								case check_run:
										if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												tickz3 = HAL_GetTick();
												stepz3 = Tha_phoi;
										}
										break;
										
								case Tha_phoi:
										if(HAL_GetTick() - tickz3 >= 1000){
												turnDirection(60, 1800);
												tick4 = HAL_GetTick(); // Khởi tạo tick cho chuỗi thả
												stepz3 = MOTOR_TREN_GAP_tha;
										}
										break;
														
								case MOTOR_TREN_GAP_tha:
										if(HAL_GetTick() - tick4 > 2000) {
												send_motor2(66, 163, 120);
												tick4 = HAL_GetTick();
												stepz3 = MOTOR_TREN_CHECK_tha;
										}
										break;

								case MOTOR_TREN_CHECK_tha:
									if(HAL_GetTick() - tick4 > 1500){
										if (ctac_laygiao != 0) {
											runDirection(40, 2700); 
										}
										else{
											robotStop(7);
										}
										
				//						if (ctac_laygiao != 0) {
												motor_started = 0;      // Reset biến static cho lần chạy sau
												tick4 = HAL_GetTick();   // Bắt đầu tính giờ cho phase tiếp theo
												stepz3 = THA_OK;
				//						}
									}
										break;
									
								case THA_OK:
										if(HAL_GetTick() - tick4 > 2000){
											GAP_TREN_NHA;
											tick4 = HAL_GetTick();  
											stepz3 = GAP_COMPLETE_tha;
										}
									break;
																
								case GAP_COMPLETE_tha:
										if(HAL_GetTick() - tick4 > 5000) { 
												runDirection(90, 900);
												tick4 = HAL_GetTick();
												stepz3 = GAP_OK;
										}
										break;

								case GAP_OK:
										if(HAL_GetTick() - tick4 > 1000) {
												robotStop(5);
												stepz3 = Finish;
										}
										break;

								case Finish:
										robotStop(7);
										return 1; // Báo hiệu hoàn thành toàn bộ chuỗi
										break;
										}
						return 0;
				}
				if(chien_thuat == 2) { // Thang tuyet doi
					
				}
				if(chien_thuat == 3) { // 2 o tang 3
					
					
				}
		}
		if(san == 2) {
					if(chien_thuat == 1) { // Danh 2 o tang 2
						switch(stepz3) {
								case START_Z3:
										en2 = 0;
										current_test_state = TEST_MOVE_STAGE_1; 
										stepz3 = ZONE2_BREAK_X;
										break;

								case ZONE2_BREAK_X:
										if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												stepz3 = ZONE2_BREAK_Y; 
										}
										break;

								case ZONE2_BREAK_Y:
										if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												reset_en_all();
												stepz3 = Leo_doc;
												tickz3 = HAL_GetTick(); // Bắt đầu tính giờ leo dốc
										}
										break;

								case Leo_doc:
										runDirection(145, 900);
										if (HAL_GetTick() - tickz3 >= 3300) {
												robotStop(7);
												tickz3 = HAL_GetTick();
												stepz3 = WAIT_STABLE;
										}
										break;

								case WAIT_STABLE:
										if (HAL_GetTick() - tickz3 >= 200) {
												tickz3 = HAL_GetTick();
												stepz3 = Run_to_Caro;
										}
										break;

								case Run_to_Caro:
										if(HAL_GetTick() - tickz3 >= 200){
												if(turnDirection_Check()){
														if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
																stepz3 = check_run;
																robotStop(7);
														}
												}
										} else {
												turnDirection(60, 900);
										}
										break;
																
								case check_run:
										if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												tickz3 = HAL_GetTick();
												stepz3 = Tha_phoi;
										}
										break;
										
								case Tha_phoi:
										if(HAL_GetTick() - tickz3 >= 1000){
												turnDirection(60, 1800);
												tick4 = HAL_GetTick(); // Khởi tạo tick cho chuỗi thả
												stepz3 = MOTOR_TREN_GAP_tha;
										}
										break;
														
								case MOTOR_TREN_GAP_tha:
										if(HAL_GetTick() - tick4 > 2000) {
												send_motor2(66, 163, 120);
												tick4 = HAL_GetTick();
												stepz3 = MOTOR_TREN_CHECK_tha;
										}
										break;

								case MOTOR_TREN_CHECK_tha:
									if(HAL_GetTick() - tick4 > 1500){
										if (ctac_laygiao != 0) {
											runDirection(40, 2700); 
										}
										else{
											robotStop(7);
										}
										
				//						if (ctac_laygiao != 0) {
												motor_started = 0;      // Reset biến static cho lần chạy sau
												tick4 = HAL_GetTick();   // Bắt đầu tính giờ cho phase tiếp theo
												stepz3 = THA_OK;
				//						}
									}
										break;
									
								case THA_OK:
										if(HAL_GetTick() - tick4 > 2000){
											GAP_TREN_NHA;
											tick4 = HAL_GetTick();  
											stepz3 = GAP_COMPLETE_tha;
										}
									break;
																
								case GAP_COMPLETE_tha:
										if(HAL_GetTick() - tick4 > 5000) { 
												runDirection(90, 900);
												tick4 = HAL_GetTick();
												stepz3 = GAP_OK;
										}
										break;

								case GAP_OK:
										if(HAL_GetTick() - tick4 > 1000) {
												robotStop(5);
												stepz3 = Finish;
										}
										break;

								case Finish:
										robotStop(7);
										return 1; // Báo hiệu hoàn thành toàn bộ chuỗi
										break;
										}
						return 0;
				}
				if(chien_thuat == 2) { // Thang tuyet doi
												switch(stepz3) {
								case START_Z3:
										en2 = 0;
										current_test_state = TEST_MOVE_STAGE_1; 
										stepz3 = ZONE2_BREAK_X;
										break;

								case ZONE2_BREAK_X:
										if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												stepz3 = ZONE2_BREAK_Y; 
										}
										break;

								case ZONE2_BREAK_Y:
										if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												reset_en_all();
												stepz3 = Leo_doc;
												tickz3 = HAL_GetTick(); // Bắt đầu tính giờ leo dốc
										}
										break;

								case Leo_doc:
										runDirection(145, 900);
										if (HAL_GetTick() - tickz3 >= 3300) {
												robotStop(7);
												tickz3 = HAL_GetTick();
												stepz3 = WAIT_STABLE;
										}
										break;

								case WAIT_STABLE:
										if (HAL_GetTick() - tickz3 >= 200) {
												tickz3 = HAL_GetTick();
												stepz3 = Run_to_Caro;
										}
										break;

								case Run_to_Caro:
										if(HAL_GetTick() - tickz3 >= 200){
												if(turnDirection_Check()){
														if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
																stepz3 = check_run;
																robotStop(7);
														}
												}
										} else {
												turnDirection(60, 900);
										}
										break;
																
								case check_run:
										if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
												robotStop(7);
												tickz3 = HAL_GetTick();
												stepz3 = Tha_phoi;
										}
										break;
										
								case Tha_phoi:
										if(HAL_GetTick() - tickz3 >= 1000){
												turnDirection(60, 1800);
												tick4 = HAL_GetTick(); // Khởi tạo tick cho chuỗi thả
												stepz3 = MOTOR_TREN_GAP_tha;
										}
										break;
														
								case MOTOR_TREN_GAP_tha:
										if(HAL_GetTick() - tick4 > 2000) {
												send_motor2(66, 163, 120);
												tick4 = HAL_GetTick();
												stepz3 = MOTOR_TREN_CHECK_tha;
										}
										break;

								case MOTOR_TREN_CHECK_tha:
									if(HAL_GetTick() - tick4 > 1500){
										if (ctac_laygiao != 0) {
											runDirection(40, 2700); 
										}
										else{
											robotStop(7);
										}
										
				//						if (ctac_laygiao != 0) {
												motor_started = 0;      // Reset biến static cho lần chạy sau
												tick4 = HAL_GetTick();   // Bắt đầu tính giờ cho phase tiếp theo
												stepz3 = THA_OK;
				//						}
									}
										break;
									
								case THA_OK:
										if(HAL_GetTick() - tick4 > 2000){
											GAP_TREN_NHA;
											tick4 = HAL_GetTick();  
											stepz3 = GAP_COMPLETE_tha;
										}
									break;
																
								case GAP_COMPLETE_tha:
										if(HAL_GetTick() - tick4 > 5000) { 
												runDirection(90, 900);
												tick4 = HAL_GetTick();
												stepz3 = GAP_OK;
										}
										break;

								case GAP_OK:
										if(HAL_GetTick() - tick4 > 1000) {
												robotStop(5);
												stepz3 = Finish;
										}
										break;

								case Finish:
										robotStop(7);
										return 1; // Báo hiệu hoàn thành toàn bộ chuỗi
										break;
										}
						return 0;
				}
				if(chien_thuat == 3) { // 2 o tang 3
						
				}
		}
}
uint8_t auto_run_block22(uint8_t chien_thuat, uint8_t san, uint8_t hang) {
    if (san == 1) {
//        if(chien_thuat == 1){
//            
//        }
//        if(chien_thuat == 2){
//            //Code chiến thuật 2 nếu cần thiết
//        }
//        if (chien_thuat == 3)
//        {
//            //Code chiến thuật 3 nếu cần thiết
//        }
        switch(stepz3) {
					
        case START_Z3:
            en2 = 0;
            current_test_state = TEST_MOVE_STAGE_1; 
            stepz3 = ZONE2_BREAK_X;
            break;

        case ZONE2_BREAK_X:
            if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
                robotStop(7);
                stepz3 = ZONE2_BREAK_Y; 
            }
            break;

        case ZONE2_BREAK_Y:
            if (robotLock_Position(0, 750 - distanceSick(&_F_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
                robotStop(7);
                reset_en_all();
                stepz3 = Leo_doc;
                tickz3 = HAL_GetTick(); // Bắt đầu tính giờ leo dốc
            }
            break;

        case Leo_doc:
            runDirection(145, 900);
            if (HAL_GetTick() - tickz3 >= 3300) {
                robotStop(7);
                tickz3 = HAL_GetTick();
                stepz3 = WAIT_STABLE;
            }
            break;

        case WAIT_STABLE:
            if (HAL_GetTick() - tickz3 >= 200) {
                tickz3 = HAL_GetTick();
                stepz3 = Run_to_Caro;
            }
            break;

        case Run_to_Caro:
            if(HAL_GetTick() - tickz3 >= 200){
                if(turnDirection_Check()){
                    if (robotLock_Position(0, 750 - distanceSick(&_F_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
                        stepz3 = check_run;
                        robotStop(7);
                    }
                }
            } else {
                turnDirection(60, 900);
            }
            break;
                        
        case check_run:
            if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
                robotStop(7);
                tickz3 = HAL_GetTick();
                stepz3 = Tha_phoi;
            }
            break;
            
        case Tha_phoi:
            if(HAL_GetTick() - tickz3 >= 1000){
                turnDirection(60, 1800);
                tick4 = HAL_GetTick(); // Khởi tạo tick cho chuỗi thả
                stepz3 = MOTOR_TREN_GAP_tha;
            }
            break;
                    
        case MOTOR_TREN_GAP_tha:
            if(HAL_GetTick() - tick4 > 2000) {
                send_motor2(66, 163, 120);
                tick4 = HAL_GetTick();
                stepz3 = MOTOR_TREN_CHECK_tha;
            }
            break;

        case MOTOR_TREN_CHECK_tha:
					if(HAL_GetTick() - tick4 > 1500){
						if (ctac_laygiao != 0) {
							runDirection(40, 2700); 
						}
						else{
							robotStop(7);
						}
						
//						if (ctac_laygiao != 0) {
								motor_started = 0;      // Reset biến static cho lần chạy sau
								tick4 = HAL_GetTick();   // Bắt đầu tính giờ cho phase tiếp theo
								stepz3 = THA_OK;
//						}
					}
						break;
					
				case THA_OK:
						if(HAL_GetTick() - tick4 > 2000){
							GAP_TREN_NHA;
							tick4 = HAL_GetTick();  
							stepz3 = GAP_COMPLETE_tha;
						}
					break;
                        
        case GAP_COMPLETE_tha:
            if(HAL_GetTick() - tick4 > 5000) { 
                runDirection(90, 900);
                tick4 = HAL_GetTick();
                stepz3 = GAP_OK;
            }
            break;

        case GAP_OK:
            if(HAL_GetTick() - tick4 > 1000) {
                robotStop(5);
                stepz3 = Finish;
            }
            break;

        case Finish:
            robotStop(7);
            return 1; // Báo hiệu hoàn thành toàn bộ chuỗi
            break;
    }
    return 0;
    }
    else if(san == 2) {
//        if(chien_thuat == 1){
//            //Code chiến thuật 1 nếu cần thiết
//        }
//        if(chien_thuat == 2){
//            //Code chiến thuật 2 nếu cần thiết
//        }
//        if (chien_thuat == 3)
//        {
//            //Code chiến thuật 3 nếu cần thiết
//        }
        switch(stepz3) {
        case START_Z3:
            en2 = 0;
            current_test_state = TEST_MOVE_STAGE_1; 
            stepz3 = ZONE2_BREAK_X;
            break;

        case ZONE2_BREAK_X:
            if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
                robotStop(7);
                stepz3 = ZONE2_BREAK_Y; 
            }
            break;

        case ZONE2_BREAK_Y:
            if (robotLock_Position(0, 750 - distanceSick(&_F_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
                robotStop(7);
                reset_en_all();
                stepz3 = Leo_doc;
                tickz3 = HAL_GetTick(); // Bắt đầu tính giờ leo dốc
            }
            break;

        case Leo_doc:
            runDirection(145, 900);
            HAL_Delay(500); 
            if(distanceSick(&_R_POS_sick) >= 4500) {
                robotStop(7);
                tickz3 = HAL_GetTick();
                stepz3 = WAIT_STABLE;
            }
            // if (HAL_GetTick() - tickz3 >= 3300) {
            //     robotStop(7);
            //     tickz3 = HAL_GetTick();
            //     stepz3 = WAIT_STABLE;
            // }
            break;

        case WAIT_STABLE:
            if (HAL_GetTick() - tickz3 >= 200) {
                tickz3 = HAL_GetTick();
                stepz3 = Run_to_Caro;
            }
            break;

        case Run_to_Caro:
            if(HAL_GetTick() - tickz3 >= 200){
                if(turnDirection_Check()){
                    if (robotLock_Position(0, 750 - distanceSick(&_Y_POS_sick), 60, 120, 1.2, 0.0001, 0.001, 10)) {
                        stepz3 = check_run;
                        robotStop(7);
                    }
                }
            } else {
                turnDirection(60, 900);
            }
            break;
        case check_run:
            if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 0, 60, 120, 1.2, 0.0001, 0.001, 10)) {
                robotStop(7);
                tickz3 = HAL_GetTick();
                stepz3 = Tha_phoi;
            }
            break;
            
        case Tha_phoi:
            if(HAL_GetTick() - tickz3 >= 1000){
                turnDirection(60, 1800);
                tick4 = HAL_GetTick(); // Khởi tạo tick cho chuỗi thả
                stepz3 = MOTOR_TREN_GAP_tha;
            }
            break;
                    
        case MOTOR_TREN_GAP_tha:
            if(HAL_GetTick() - tick4 > 2000) {
                send_motor2(66, 163, 120);
                tick4 = HAL_GetTick();
                stepz3 = MOTOR_TREN_CHECK_tha;
            }
            break;

        case MOTOR_TREN_CHECK_tha:
					if(HAL_GetTick() - tick4 > 1500){
						if (ctac_laygiao != 0) {
							runDirection(40, 2700); 
						}
						else{
							robotStop(7);
						}
						
//						if (ctac_laygiao != 0) {
								motor_started = 0;    
								tick4 = HAL_GetTick();   
								stepz3 = THA_OK;
//						}
					}
						break;
					
				case THA_OK:
						if(HAL_GetTick() - tick4 > 2000){
							GAP_TREN_NHA;
							tick4 = HAL_GetTick();  
							stepz3 = GAP_COMPLETE_tha;
						}
					break;
                        
        case GAP_COMPLETE_tha:
            if(HAL_GetTick() - tick4 > 5000) { 
                runDirection(90, 900);
                tick4 = HAL_GetTick();
                stepz3 = GAP_OK;
            }
            break;

        case GAP_OK:
            if(HAL_GetTick() - tick4 > 1000) {
                robotStop(5);
                stepz3 = Finish;
            }
            break;

        case Finish:
            robotStop(7);
            return 1; // Báo hiệu hoàn thành toàn bộ chuỗi
            break;
    }
    return 0;
    }
}
//void auto_run_block22() {
//	switch(stepz3) {
//		case(START_Z3):
//				stepz3 = Zone2_break;
//				break;
//		case(Zone2_break): //Note gia tri
//				robotLock_Position(600 - distanceSick(&_X_POS_sick),0,60,120,1.2,0.0001,0.001, 10);
//				break;
//		case(Leo_doc):
//				test1_fsm();
//				break;
////		case(Run_to_Caro): // Note gia tri
////				robotLock_Position(990 - distanceSick(&_X_POS_sick),500 - distanceSick(&_Y_POS_sick),60,120,1.572,0.005,0.01, 10);
////				check_return_z2 = robotLock_Position(990 - distanceSick(&_X_POS_sick),500 - distanceSick(&_Y_POS_sick),60,120,1.572,0.005,0.01, 10);
////				if(check_return_z2 == 1) {

////					HAL_Delay(1000);
////					stepz3 = Tha_phoi;
////				}
////				break;
////		case(Tha_phoi):
////					stepz3 = Finish;
////				break;
////		case(Finish):			
////				break;
//	}
////}

/* Trong file main.c hoặc uart.c */
//#define RX_SIZE 20              // Độ dài dãy số dài bạn muốn nhận
//uint8_t rx_buffer[RX_SIZE];     // Bộ đệm DMA
//int16_t sensor_value;           // Biến nhận giá trị liên tục (Trạng thái 1)
//uint8_t long_sequence[RX_SIZE]; // Mảng chứa dãy số dài (Trạng thái 2)
//uint8_t rx_flag = 0;            // Cờ báo hiệu đã nhận đủ dãy
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//  if(huart->Instance == UART4)
//  {
//    /* TRẠNG THÁI 1: Cập nhật biến liên tục */
//    // Giả sử 2 byte đầu tiên (index 0 và 1) luôn là giá trị cảm biến
//    sensor_value = (int16_t)((rx_buffer[0] << 8) | rx_buffer[1]);

//    /* TRẠNG THÁI 2: Xử lý dãy số dài */
//    // Copy toàn bộ bộ đệm sang mảng xử lý để không bị dữ liệu mới đè lên
//    for(int i = 0; i < RX_SIZE; i++) {
//        long_sequence[i] = rx_buffer[i];
//    }
//    rx_flag = 1; // Báo cho main() biết có dãy số mới
//  }
//}

//testuartv1
#define RX_LEN 1000
uint8_t rx_buffer[RX_LEN];
uint16_t old_pos = 0;

// Các biến lưu kết quả cuối cùng

int error_x;
int i =0;
void nha_phoi() {
}


extern UART_HandleTypeDef huart4;

// --- MÁY TRẠNG THÁI LỚN (MAIN STATES) ---
typedef enum {
    IDLE,
    INPUT_ARRAY,
    ZONE1,
    ZONE2,
    ZONE3
} MainState;

// --- CÁC TRẠNG THÁI CON (SUB-STATES) CHO TỪNG ZONE ---
typedef enum {
    Z1_RUNNING,
    Z1_FINISHED
} Zone1SubState;

typedef enum {
    Z2_LOCK_POS,   // Vừa khóa vị trí vừa nhận _c
    Z2_RUN_PATH,
		Z2_LEODOC,// Thực hiện hành trình phụ run_zone_2_v1()
		Z2_Z3,
    Z2_FINISHED, 
		Z2_TO_Z3,
		Z3_DAT_PHOI
} Zone2SubState;

typedef enum {
    Z3_RUNNING,
		Z3_RETRY,
		Z3_RUNRUN,
    Z3_FINISHED
} Zone3SubState;

MainState allzone = IDLE;
MainState last_zone = IDLE;

Zone1SubState z1_sub = Z1_RUNNING;
Zone2SubState z2_sub = Z2_LOCK_POS;
Zone3SubState z3_sub = Z3_RUNNING;


volatile uint8_t data_array[15];
int8_t _c = 0;
uint8_t start_zone = 0;
int break_zone = 0;
volatile uint8_t array_ready = 0; 
void xu_ly_data();
int checkz1, checkz3, checkz2;
void Reset_To_Idle(void) {
    start_zone = 0;
    allzone = IDLE;
    last_zone = IDLE;
    array_ready = 0;
    z1_sub = Z1_RUNNING;
    z2_sub = Z2_LOCK_POS;
    z3_sub = Z3_RUNNING;
    checkz1 = 0, checkz2 = 0, checkz3 = 0;
    HAL_UART_DMAStop(&huart4);
    HAL_UART_Receive_DMA(&huart4, &start_zone, 1); 
}

int checkz2_1;

uint8_t ok = 85;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == UART4) {
        
        if (allzone == INPUT_ARRAY) {
            array_ready = 1; 
						HAL_UART_Transmit(&huart4, &ok, 1, 100);
        }

        else if (allzone == ZONE2) {
            HAL_UART_Receive_DMA(&huart4, (uint8_t*)&_c, 1); 
						error_xla =c;
        }
    }
}

void xu_ly_data() {
    giao_1      = data_array[2];
    giao_2      = data_array[3];
		giao_1_vut  = data_array[0];
    giao_2_vut  = data_array[1];
		//=========================
    vi_tri[0]   = data_array[4];
    vi_tri[1]   = data_array[5];
    vi_tri[2]   = data_array[6];
    vi_tri[3]   = data_array[7];
    vi_tri[4]   = data_array[8];
    gap_phoi[0] = data_array[9];
    gap_phoi[1] = data_array[10];
    bo_phoi[0]  = data_array[11];
    bo_phoi[1]  = data_array[12];
	//==============================
    chien_thuat = data_array[13];
	//==============================
		san 				= data_array[14];
}
int testleo = 0;
uint32_t t_leo = 0;      // Biến lưu thời gian chạy bằng GetTick
uint8_t run_started = 0; 
//uint8_t leodoc() {
//    if (testleo == 0) {
//        if (run_started == 0) {
//            runDirection(130, 900);
//            t_leo = HAL_GetTick();
//            run_started = 1;     
//        }
//        if (HAL_GetTick() - t_leo >= 1500) {
//            if (distanceSick(&_R_POS_sick) >= 4000) {
//								HAL_Delay(300);
//                robotStop(7);
//                testleo = 1;      
//                run_started = 0;  
//            }
//        }
//				return 1;
//		}
//		return 0;
//}
typedef enum{
	_Z3_START,
	_Z3_CHECK,
	_Z3_PREPARE,
	_Z3_COMING,
	_Z3_RUN_LOCK,
	POS_Z3,
	_Z3_Done,
	_Z3_LOCK_POS,
	_Z3_OKI
} leo_doc;

leo_doc leo_doc_z3 = _Z3_START;

typedef enum{
	_Z3_POS_THA,
	_Z3_THA1,
	_Z3_LOCK_THA,
	_Z3_THA_OK,
	_Z3_CHECK_THA,
	_Z3_POS_2,
	_Z3_GAP_2,
	_Z3_OK
}tha_phoiz3;

tha_phoiz3 tha_phoi_z3 = _Z3_POS_THA;
int z3_check;
uint8_t run_calib_sequence_machine(int goc, int san);
int check_tha;
int checkz3;
int tick_doc;
uint8_t test_leo(uint8_t san){
	if(san == 1){
		switch(leo_doc_z3){
			case _Z3_START:
				if (robotLock_Position(distanceSick(&_Y_POS_sick) - 600, 750 - distanceSick(&_F_POS_sick), 60, 180, 0.5, 0.0001, 0.001, 70)) {
						robotStop(7);
					HAL_Delay(1000);
					send_motor1(33,-90,254,1);
					send_motor1(44,-90,254,1);
						tick_doc = HAL_GetTick();
						leo_doc_z3 = _Z3_CHECK; 
				}
				break;
			case _Z3_CHECK:
				if(HAL_GetTick() - tick_doc > 100){
					if (testleo == 0) {
						if (run_started == 0) {
								runDirection(140, 900);
								t_leo = HAL_GetTick();
								run_started = 1; 
								leo_doc_z3 = _Z3_PREPARE; 
						}
					}
				}
				break;
			case _Z3_PREPARE:
				if (HAL_GetTick() - t_leo >= 1500) {
							if (distanceSick(&_R_POS_sick) >= 2500) {
									HAL_Delay(250);
									robotStop(7);
									testleo = 1;      
									run_started = 0;
									tickz3 = HAL_GetTick();							
									leo_doc_z3 = _Z3_COMING; 
							}
					}
				break;
			case _Z3_COMING:
				if(HAL_GetTick() - tickz3 >= 200){
						if(turnDirection_Check()){
//							if (robotLock_Position(distanceSick(&_Y_POS_sick) - 965,1500 - distanceSick(&_F_POS_sick), 60, 120, 1, 0.0001, 0.001, 10)) {
//							if(run_calib_sequence_machine() == 1){	

									tickz3 = HAL_GetTick();									
									robotStop(7);
																	leo_doc_z3 = _Z3_RUN_LOCK;
//								}
							}
				} else {
						turnDirection(80, -900);
					}
				break;
			case _Z3_RUN_LOCK:
				if(HAL_GetTick() - tickz3 >= 200){
					if (robotLock_Position(distanceSick(&_Y_POS_sick) - 965,1500 - distanceSick(&_F_POS_sick), 60, 120, 1, 0.0001, 0.001, 10)) {
							robotStop(7);
							leo_doc_z3 = _Z3_Done;
							tickz3 = HAL_GetTick();	
					}
				}else{
					robotLock_Position(distanceSick(&_Y_POS_sick) - 965,1500 - distanceSick(&_F_POS_sick), 60, 120, 1, 0.0001, 0.001, 10);
				}
				break;
			case _Z3_Done:
				turnDirection(80, 1800);
				z3_check =8;
				HAL_Delay(1000);
				
				send_motor1(33,0,254,1);
				send_motor1(44,0,254,1);
				if(run_calib_sequence_machine(900, san) == 1){	
						tickz3= HAL_GetTick();
						leo_doc_z3 = _Z3_START;
						return 1;
				}
				break;
		}
}
	if(san == 2){
		switch(leo_doc_z3){
			case _Z3_START:
				if (robotLock_Position(600 - distanceSick(&_X_POS_sick), 750 - distanceSick(&_F_POS_sick), 60, 180, 0.5, 0.0001, 0.001, 70)) {
						robotStop(7);
					send_motor1(33,-90,254,1);
					send_motor1(44,-90,254,1);
						tick_doc = HAL_GetTick();
					checkz3 = 1;
						leo_doc_z3 = _Z3_CHECK; 
						
				}
				break;
			case _Z3_CHECK:
				if(HAL_GetTick() - tick_doc > 100){
					if (testleo == 0) {
						if (run_started == 0) {
								runDirection(120, 900);
								t_leo = HAL_GetTick();
								checkz3 = 2;
								run_started = 1; 
								leo_doc_z3 = _Z3_PREPARE; 
						}
					}
				}
				break;
			case _Z3_PREPARE:
				if (HAL_GetTick() - t_leo >= 1500) {
							if (distanceSick(&_R_POS_sick) >= 2500) {
									HAL_Delay(300);
									robotStop(7);
									checkz3 = 3;
									testleo = 1;
									run_started = 0;
									tickz3 = HAL_GetTick();							
									leo_doc_z3 = _Z3_COMING; 
							}
					}
				break;
			case _Z3_COMING:
				if(HAL_GetTick() - tickz3 >= 200){
					if(turnDirection_Check()){
						if(robotLock_Position(965 - distanceSick(&_X_POS_sick),1500 - distanceSick(&_F_POS_sick), 60, 120, 1, 0.0001, 0.001, 10)){
							robotStop(7);
							tickz3 = HAL_GetTick();	
							leo_doc_z3 = _Z3_Done;
						}
					}
						}
				else {
						turnDirection(80, 900);
					}
				break;
			case _Z3_Done:
				turnDirection(80, 1800);
				z3_check =8;
				checkz3 = 7;
				HAL_Delay(1000);
				send_motor1(33,0,254,1);
				send_motor1(44,0,254,1);
						tickz3= HAL_GetTick();
						leo_doc_z3 = _Z3_RUN_LOCK;
						
				break;
			case _Z3_RUN_LOCK:
				if(HAL_GetTick() - tickz3 >= 200){
					if (run_calib_sequence_machine(900, san) == 1) {
							robotStop(7);
							checkz3 = 6;
							tickz3 = HAL_GetTick();	
							return 1;
					}
					
				}

				break;
		}
	}
	return 0;
}

typedef enum{
	_Z3_RUN,
	_Z3_POS_CHECK,
	_Z3_TURN
}run_to_block;

run_to_block run_to_block1 = _Z3_RUN;
int tick_block;
uint8_t run_to_pos(){
	switch(run_to_block1){
		case _Z3_RUN:
			tick_block = HAL_GetTick();
			run_to_block1 = _Z3_POS_CHECK;
			break;
		case _Z3_POS_CHECK:
			if(HAL_GetTick() - tick_block >= 200){
					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),2000 - distanceSick(&_F_POS_sick), 60, 120, 1, 0.0001, 0.001, 10)) {
							run_to_block1 = _Z3_TURN;
							tick_block = HAL_GetTick();									
							robotStop(7);
						}
			}
			break;
		case _Z3_TURN:
			if(HAL_GetTick() - tick_block >= 500){
				turnDirection(90, -1800);
				z3_check =8;
				HAL_Delay(2700);
				send_motor1(33,-90,254,1);
				send_motor1(44,-90,254,1);
				return 1;
			}
			break;

	}
			return 0;
}

static int sample_count = 0;
static int sample_count_y = 0; 
int check_step_z3;
//uint8_t test_run_z3(uint8_t pos_tha, uint8_t phoi, int san){
//	if(san == 2) {
//	if(pos_tha == 1){
//		switch(tha_phoi_z3){
//			case _Z3_POS_THA: //314 1100
//    if (distanceSick(&_Y_POS_sick) <= 590 && distanceSick(&_Y_POS_sick) >= 580) {
//        // Tang bi?n d?m khi n?m trong v�ng d�ch [580 - 590]
//        sample_count_y++;
//				HAL_Delay(100);
//        // Khi d� thu th?p d? 5 l?n li�n ti?p li�n t?c
//        if (sample_count_y >= 5) {
//            robotStop(7);
//            send_motor2(66,165,50);
//            check_step_z3 = 1;
//            HAL_Delay(1000);
//            tha_phoi_z3 = _Z3_THA1;
//            tickz3 = HAL_GetTick();	
//            
//            sample_count_y = 0; // Reset bi?n d?m sau khi d� th?c thi xong
//        }
//        else {
//            // Trong l�c dang l?y m?u (chua d? 5 l?n), cho robot b� th?t ch?m 
//            // hu?ng v? ph�a tru?c ho?c gi? nguy�n d? tr�nh b? qu�n t�nh tr�i qua v?ch
//            runDirection(15, 0); 
//        }
//    }
//    else if(distanceSick(&_Y_POS_sick) <= 590) {
//        sample_count_y = 0; // Reset n?u di l?ch ra kh?i v�ng d�ch
//        runDirection(70,0);
//    }
//    else {
//        sample_count_y = 0; // Reset n?u di l?ch ra kh?i v�ng d�ch
//        runDirection(70,1800);
//    }
//    break;
//							
//			case _Z3_THA1:
//							if (distanceSick(&_R_POS_sick) <= 500 && distanceSick(&_R_POS_sick) >= 490) {
//										check_step_z3 = 2;
//										checkz3 = 1;
//										robotStop(7);
//										tickz3 = HAL_GetTick();
//										tha_phoi_z3 = _Z3_LOCK_THA;						
//							}
//							else if(distanceSick(&_R_POS_sick) <= 500) {
//								runDirection(70,900);
//							}
//							else {
//								runDirection(70,2700);
//							}
//				break;
//					
//			case _Z3_LOCK_THA:
//				if(HAL_GetTick() - tickz3 > 1500){
//					if(distanceSick(&_R_POS_sick) <= 380){
//					
//						robotStop(7);
//						HAL_Delay(200);
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_THA_OK;
//					}
//				}
//				else{
//					runDirection(30,2700);
//				}
//				break;
//						
//			case _Z3_THA_OK:
//					if(HAL_GetTick() - tickz3 >= 500){
//						check_step_z3 = 3;
//						check_tha = 1;
//						GAP_TREN_NHA;
//						CUM_DAY_DUOI_RA;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_CHECK_THA;
//					}
//				break;
//					
//			case _Z3_CHECK_THA:
//				if(HAL_GetTick() - tickz3 > 4000){
//					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//						send_motor2(66,0,80);
//						check_step_z3 = 4;
//						tickz3 = HAL_GetTick();
//						robotStop(7);
//						if(phoi == 2){
//							tha_phoi_z3 = _Z3_OK;
//						}
//						if(phoi == 1){
//							tha_phoi_z3 = _Z3_POS_2;
//						}
//								}
//							}
//				break;
//							
//			case _Z3_POS_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					check_step_z3 = 5;
//					CUM_DAY_DUOI_VAO;
//					tickz3 = HAL_GetTick();
//					tha_phoi_z3 = _Z3_GAP_2;
//				}
//				break;
//				
//			case _Z3_GAP_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					check_step_z3 = 6;
//					GAP_TREN_GAP;
//					GAP_DUOI_NHA;
//					z3_check = 1;
//					tha_phoi_z3 = _Z3_OK;
//				}
//				break;						
//			case _Z3_OK:
//					return 1;
//				break;
//		}
//	}
//	else if(pos_tha == 2){
//		switch(tha_phoi_z3){
//			case _Z3_POS_THA: //314 1100
////							if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1124,0, 250, 120,01.611	, 0.025, 0, 15)) {
////									send_motor2(66,165,70);
////									tha_phoi_z3 = _Z3_THA1;
////									tickz3 = HAL_GetTick();									
////									robotStop(7);
////							}
//							if (distanceSick(&_Y_POS_sick) <= 1120 && distanceSick(&_Y_POS_sick) >= 1100) {
//									send_motor2(66,165,70);
//									tha_phoi_z3 = _Z3_THA1;
//									tickz3 = HAL_GetTick();									
//									robotStop(7);							
//							}
//							else if(distanceSick(&_Y_POS_sick) <= 1120) {
//								runDirection(70,0);
//							}
//							else {
//								runDirection(70,1800);
//							}
//				break;
//			case _Z3_THA1:
//							if (distanceSick(&_Y_POS_sick) <= 1120 && distanceSick(&_Y_POS_sick) >= 1100) {
//									checkz3 = 1;
//									robotStop(7);
//									tickz3 = HAL_GetTick();
//									tha_phoi_z3 = _Z3_THA_OK;					
//							}
//							else if(distanceSick(&_Y_POS_sick) <= 1120) {
//									runDirection(70,0);
//							}
//							else {
//									runDirection(70,1800);
//							}
//				break;
//						
//			case _Z3_THA_OK:
//					if(HAL_GetTick() - tickz3 >= 500){
//						check_tha = 1;
//						GAP_TREN_NHA;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_CHECK_THA;
//					}
//				break;
//					
//			case _Z3_CHECK_THA:
//				if(HAL_GetTick() - tickz3 > 4000){
//					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//						send_motor2(66,0,80);
//						tickz3 = HAL_GetTick();
//						robotStop(7);
//						if(phoi == 2){
//							tha_phoi_z3 = _Z3_OK;
//						}
//						if(phoi == 1){
//							tha_phoi_z3 = _Z3_POS_2;
//						}
//								}
//							}
//				break;
//							
//			case _Z3_POS_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					CUM_DAY_DUOI_VAO;
//					tickz3 = HAL_GetTick();
//					tha_phoi_z3 = _Z3_GAP_2;
//				}
//				break;
//				
//			case _Z3_GAP_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					GAP_TREN_GAP;
//					GAP_DUOI_NHA;
//					z3_check = 1;
//					tha_phoi_z3 = _Z3_OK;
//				}
//				break;
//						
//			case _Z3_OK:
//					return 1;
//				break;
//		}
//	}
//	else if(pos_tha == 3){
//		switch(tha_phoi_z3){
//			case _Z3_POS_THA: //314 1100
////							if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1651,0, 250, 120,01.611	, 0.025, 0, 15)) {
////									send_motor2(66,150,70);
////									tha_phoi_z3 = _Z3_THA1;
////									tickz3 = HAL_GetTick();									
////									robotStop(7);
////							}
//							if (distanceSick(&_Y_POS_sick) <= 1650 && distanceSick(&_Y_POS_sick) >= 1630) {
//									send_motor2(66,150,70);
//									tha_phoi_z3 = _Z3_THA1;
//									tickz3 = HAL_GetTick();									
//									robotStop(7);			
//							}
//							else if(distanceSick(&_Y_POS_sick) <= 1650) {
//								runDirection(70,0);
//							}
//							else {
//								runDirection(70,1800);
//							}
//				break;
//			case _Z3_THA1:
////					if(robotLock_Position(distanceSick(&_Y_POS_sick) - 1651,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
////						if(HAL_GetTick() - tickz3 >= 2000){
////							checkz3 = 1;
////							robotStop(7);
////							tickz3 = HAL_GetTick();
////							tha_phoi_z3 = _Z3_THA_OK;
////							}
////					}
//							if (distanceSick(&_Y_POS_sick) <= 1650 && distanceSick(&_Y_POS_sick) >= 1630) {
//										checkz3 = 1;
//										robotStop(7);
//										tickz3 = HAL_GetTick();
//										tha_phoi_z3 = _Z3_THA_OK;
//							}
//							else if(distanceSick(&_Y_POS_sick) <= 1650) {
//								runDirection(70,0);
//							}
//							else {
//								runDirection(70,1800);
//							}
//				break;
//						
//			case _Z3_THA_OK:
//					if(HAL_GetTick() - tickz3 >= 500){
//						check_tha = 1;
//						GAP_TREN_NHA;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_CHECK_THA;
//					}
//				break;
//					
//			case _Z3_CHECK_THA:
//				if(HAL_GetTick() - tickz3 > 4000){
//					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//						send_motor2(66,0,80);
//						tickz3 = HAL_GetTick();
//						robotStop(7);
//						if(phoi == 2){
//							tha_phoi_z3 = _Z3_OK;
//						}
//						if(phoi == 1){
//							tha_phoi_z3 = _Z3_POS_2;
//						}
//								}
//							}
//				break;
//							
//			case _Z3_POS_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					CUM_DAY_DUOI_VAO;
//					tickz3 = HAL_GetTick();
//					tha_phoi_z3 = _Z3_GAP_2;
//				}
//				break;
//				
//			case _Z3_GAP_2:
//				if(HAL_GetTick() - tickz3 > 3000){
//					GAP_TREN_GAP;
//					GAP_DUOI_NHA;
//					z3_check = 1;
//					tha_phoi_z3 = _Z3_OK;
//				}
//				break;
//						
//			case _Z3_OK:
//					return 1;
//				break;
//		}
//	}
//	return 0;
//	}
//	if(san == 1) {
//			if(pos_tha == 1){
//		switch(tha_phoi_z3){
//			case _Z3_POS_THA: { // 314 1100
//                int current_dist = distanceSick(&_X_POS_sick);
//                int target_speed = 70; // T?c d? m?c d?nh khi ? xa

//                if (current_dist <= 545 && current_dist >= 540) {
//                    // 1. �� V�O V�NG ��CH -> D?NG ROBOT V� TH?C THI L?NH
//                    robotStop(7);
//                    send_motor2(66, 165, 50);
//                    check_step_z3 = 1;
//                    HAL_Delay(1000); // Luu �: HAL_Delay s? l�m d?ng to�n b? chuong tr�nh 1s
//                    tha_phoi_z3 = _Z3_THA1;
//                    tickz3 = HAL_GetTick();									
//                }
//                else if (current_dist < 540) {
//                    // 2. B? V?T L? (Kho?ng c�ch t?t xu?ng du?i 540) -> QUAY �?U L�I L?I (HU?NG 1800)
//                    int back_speed = 70;
//                    if (current_dist >= 520) {
//                        back_speed = 20; // G?n s�t v?ch 540 th� l�i c?c ch?m
//                    }
//                    runDirection(back_speed, 1800);
//                }
//                else {
//                    // 3. �ANG TI?N T?I M?C TI�U (KHO?NG C�CH > 545) -> GI?M T?C THEO B?C (HU?NG 0)
//                    if (current_dist <= 575) {
//                        target_speed = 20; // C�ch d�ch du?i 30 don v?: B� r� s�t v?ch
//                    }
//                    else if (current_dist <= 650) {
//                        target_speed = 70; // C�ch d�ch du?i 100 don v?: H�m b?t qu�n t�nh
//                    }
//                    else {
//                        target_speed = 70; // C�n ? r?t xa: Ch?y nhanh
//                    }
//                    
//                    runDirection(target_speed, 0);
//                }
//                break;
//            }
//				case _Z3_THA1: {
//                int current_dist = distanceSick(&_R_POS_sick);
//                int target_speed = 70; // T?c d? m?c d?nh khi ? xa

//                if (current_dist <= 500 && current_dist >= 495) {
//                    // 1. �� V�O V�NG ��CH -> D?NG ROBOT KH�A TR?NG TH�I
//                    check_step_z3 = 2;
//                    checkz3 = 1;
//                    robotStop(7);
//                    tickz3 = HAL_GetTick();
//                    tha_phoi_z3 = _Z3_LOCK_THA;						
//                }
//                else if (current_dist < 495) {
//                    // 2. B? V?T L? -> QUAY �?U L�I L?I (HU?NG 900)
//                    // Cho b� l�i v?i t?c d? c?c ch?m d? kh�ng b? v?t l? ngu?c ra ngo�i
//                    int back_speed = 70; 
//                    if (current_dist >= 470) {
//                        back_speed = 20; // C�ng s�t v?ch 495 c�ng l�i ch?m l?i
//                    }
//                    runDirection(back_speed, 900);
//                }
//                else {
//                    // 3. �ANG TI?N T?I M?C TI�U (KHO?NG C�CH > 500) -> GI?M T?C THEO B?C
//                    if (current_dist <= 530) {
//                        target_speed = 20; // C�ch d�ch du?i 30 don v?: B� r� s�t v?ch
//                    }
//                    else if (current_dist <= 630) {
//                        target_speed = 70; // C�ch d�ch du?i 100 don v?: H�m b?t qu�n t�nh
//                    }
//                    else {
//                        target_speed = 70; // C�n ? xa: Ch?y nhanh ti?t ki?m th?i gian
//                    }
//                    
//                    runDirection(target_speed, 2700);
//                }
//                break;
//            }
//					
//			case _Z3_LOCK_THA:
//				if(HAL_GetTick() - tickz3 > 1500){
//					if(distanceSick(&_R_POS_sick) <= 327){
//					
//						robotStop(7);
//						HAL_Delay(200);
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_THA_OK;
//					}
//				}
//				else{
//					runDirection(30,2700);
//				}
//				break;
//						
//			case _Z3_THA_OK:
//					if(HAL_GetTick() - tickz3 >= 500){
//						check_step_z3 = 3;
//						check_tha = 1;
//						GAP_TREN_NHA;
//						CUM_DAY_DUOI_RA;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_CHECK_THA;
//					}
//				break;
//					
//			case _Z3_CHECK_THA:
//				if(HAL_GetTick() - tickz3 > 4000){
//					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//						send_motor2(66,0,80);
//						check_step_z3 = 4;
//						tickz3 = HAL_GetTick();
//						robotStop(7);
//						if(phoi == 2){
//							tha_phoi_z3 = _Z3_OK;
//						}
//						if(phoi == 1){
//							tha_phoi_z3 = _Z3_POS_2;
//						}
//								}
//							}
//				break;
//							
//			case _Z3_POS_2:
//				if(HAL_GetTick() - tickz3 > 2000){
//					check_step_z3 = 5;
//					CUM_DAY_DUOI_VAO;
//					tickz3 = HAL_GetTick();
//					tha_phoi_z3 = _Z3_GAP_2;
//				}
//				break;
//				
//			case _Z3_GAP_2:
//				if(HAL_GetTick() - tickz3 > 1000){
//					check_step_z3 = 6;
//					GAP_TREN_GAP;
//					GAP_DUOI_NHA;
//					z3_check = 1;
//					tha_phoi_z3 = _Z3_OK;
//				}
//				break;						
//			case _Z3_OK:
//					return 1;
//				break;
//		}
//	}
//	else if(pos_tha == 2){
//		switch(tha_phoi_z3){
//			case _Z3_POS_THA: //314 1100
//							if (distanceSick(&_X_POS_sick) <= 1120 && distanceSick(&_X_POS_sick) >= 1110) {
//									send_motor2(66,165,70);
//									tha_phoi_z3 = _Z3_THA1;
//									tickz3 = HAL_GetTick();									
//									robotStop(7);							
//							}
//							else if(distanceSick(&_X_POS_sick) <= 1120) {
//								runDirection(70,1800);
//							}
//							else {
//								runDirection(70,0);
//							}
//				break;
//			case _Z3_THA1:
//							if (distanceSick(&_X_POS_sick) <= 1110 && distanceSick(&_X_POS_sick) >= 1100) {
//									checkz3 = 1;
//									robotStop(7);
//									tickz3 = HAL_GetTick();
//									tha_phoi_z3 = _Z3_THA_OK;					
//							}
//							else if(distanceSick(&_X_POS_sick) <= 1120) {
//									runDirection(70,900);
//							}
//							else {
//									runDirection(70,2700);
//							}
//				break;
//						
//			case _Z3_THA_OK:
//					if(HAL_GetTick() - tickz3 >= 500){
//						check_tha = 1;
//						GAP_TREN_NHA;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_CHECK_THA;
//					}
//				break;
//					
//			case _Z3_CHECK_THA:
//				if(HAL_GetTick() - tickz3 > 4000){
//					if (robotLock_Position(965 - distanceSick(&_Y_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//						send_motor2(66,0,80);
//						tickz3 = HAL_GetTick();
//						robotStop(7);
//						if(phoi == 2){
//							tha_phoi_z3 = _Z3_OK;
//						}
//						if(phoi == 1){
//							tha_phoi_z3 = _Z3_POS_2;
//							}
//						}
//					}
//				break;
//							
//			case _Z3_POS_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					CUM_DAY_DUOI_VAO;
//					tickz3 = HAL_GetTick();
//					tha_phoi_z3 = _Z3_GAP_2;
//				}
//				break;
//				
//			case _Z3_GAP_2:
//				if(HAL_GetTick() - tickz3 > 5000){
//					GAP_TREN_GAP;
//					GAP_DUOI_NHA;
//					z3_check = 1;
//					tha_phoi_z3 = _Z3_OK;
//				}
//				break;
//						
//			case _Z3_OK:
//					return 1;
//				break;
//		}
//	}
//	else if(pos_tha == 3){
//		switch(tha_phoi_z3){
//			// LUU �: Khai b�o 2 bi?n n�y ? ph�a tr�n h�m ho?c d?u file (bi?n to�n c?c / static)
//// static int sample_count = 0; 

//case _Z3_POS_THA: { // V�ng d�ch m?c ti�u: [1571 - 1581]
//    int current_dist = distanceSick(&_X_POS_sick);
//    int target_speed = 70; // T?c d? m?c d?nh khi ? xa

//    if (current_dist <= 1581 && current_dist >= 1571) {
//        // Tang bi?n d?m khi robot dang n?m trong v�ng d�ch
//        sample_count++;

//        if (sample_count >= 5) {
//            // 1. �� V�O V�NG ��CH �? 5 L?N -> PHANH V� TH?C THI L?NH
//            robotStop(7);			
//            send_motor2(66, 150, 70);
//            tha_phoi_z3 = _Z3_THA1;
//            tickz3 = HAL_GetTick();	
//            
//            sample_count = 0; // Reset l?i bi?n d?m cho l?n calib ti?p theo (n?u c�)
//        } else {
//            // N?u chua d? 5 l?n, cho robot "b�" th?t ch?m ? t?c d? th?p (v� d?: 15 ho?c 20) 
//            // d? ti?p t?c l?y m?u m� kh�ng b? qu�n t�nh lao qu� d�
//            runDirection(15, 0); 
//        }
//    }
//    else if (current_dist < 1571) {
//        // Ra kh?i v�ng d�ch (b? l?) -> Reset bi?n d?m v� l�i l?i
//        sample_count = 0; 
//        
//        int back_speed = 70;
//        if (current_dist >= 1505) {
//            back_speed = 20; // G?n s�t v?ch bi�n du?i th� b� c?c ch?m
//        }
//        runDirection(back_speed, 1800);
//    }
//    else {
//        // �ang ti?n t?i m?c ti�u (Kho?ng c�ch > 1581) -> Reset bi?n d?m
//        sample_count = 0; 

//        if (current_dist <= 1611) {
//            target_speed = 20; // C�ch bi�n tr�n du?i 30 don v?: B� r� t? t?
//        }
//        else if (current_dist <= 1761) {
//            target_speed = 60; // C�ch bi�n tr�n du?i 100 don v?: H�m b?t qu�n t�nh
//        }
//        else {
//            target_speed = 70; // C�n ? r?t xa: Ch?y nhanh
//        }
//        
//        runDirection(target_speed, 0);
//    }
//    break;
//}

//            case _Z3_THA1: { // V�ng d�ch m?c ti�u: [510 - 520]
//                int current_dist = distanceSick(&_R_POS_sick);
//                int target_speed = 70; // T?c d? m?c d?nh khi ? xa

//                if (current_dist <= 520 && current_dist >= 510) {
//                    // 1. �� V�O V�NG ��CH -> PHANH V� KH�A TR?NG TH�I
//                    robotStop(7);
//                    checkz3 = 1;
//                    tickz3 = HAL_GetTick();
//                    tha_phoi_z3 = _Z3_LOCK_THA;
//                }
//                else if (current_dist < 510) {
//                    // 2. B? V?T L? (�i?m qu�t nh? hon bi�n du?i) -> QUAY �?U L�I L?I (HU?NG 900)
//                    int back_speed = 30;
//                    if (current_dist >= 505) {
//                        back_speed = 20; // G?n s�t v?ch bi�n du?i th� l�i c?c ch?m
//                    }
//                    runDirection(back_speed, 900);
//                }
//                else {
//                    // 3. �ANG TI?N T?I M?C TI�U (KHO?NG C�CH > 520) -> GI?M T?C THEO B?C (HU?NG 2700)
//                    if (current_dist <= 550) {
//                        target_speed = 20; // C�ch bi�n tr�n du?i 30 don v?: B� r� s�t v?ch
//                    }
//                    else if (current_dist <= 620) {
//                        target_speed = 40; // C�ch bi�n tr�n du?i 100 don v?: H�m b?t qu�n t�nh
//                    }
//                    else {
//                        target_speed = 70; // C�n ? r?t xa: Ch?y nhanh
//                    }
//                    
//                    runDirection(target_speed, 2700);
//                }
//                break;
//            }
//		case _Z3_LOCK_THA: {
//                if (HAL_GetTick() - tickz3 > 1500) {
//                    int current_dist = distanceSick(&_R_POS_sick);
//                    int target_speed = 70; // T?c d? m?c d?nh khi ? xa

//                    if (current_dist <= 327) {
//                        // 1. �� CH?M HO?C VU?T QUA M?C 327 -> PHANH NGAY
//                        robotStop(7);
//                        checkz3 = 1;
//                        tickz3 = HAL_GetTick();
//                        tha_phoi_z3 = _Z3_THA_OK;
//                    }
//                    else {
//                        // 2. CHUA T?I ��CH (KHO?NG C�CH C�N > 327) -> GI?M T?C TI?M C?N
//                        // V� kho?ng c�ch gi?m d?n v? 327, ta t�nh d? l?ch (c�n c�ch d�ch bao nhi�u)
//                        int distance_to_target = current_dist - 327;

//                        if (distance_to_target <= 30) {
//                            target_speed = 20; // C�n c�ch d�ch du?i 30 don v?: B� si�u ch?m
//                        }
//                        else if (distance_to_target <= 100) {
//                            target_speed = 40; // C�n c�ch d�ch du?i 100 don v?: R� t?c d? v?a ph?i
//                        }
//                        else {
//                            target_speed = 70; // C�n ? xa: Ch?y nhanh d? ti?t ki?m th?i gian
//                        }

//                        runDirection(target_speed, 2700);
//                    }
//                }
//                break;
//            }
//						
//			case _Z3_THA_OK:
//					if(HAL_GetTick() - tickz3 >= 500){
//						check_tha = 1;
//						GAP_TREN_NHA;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_CHECK_THA;
//					}
//				break;
//					
//			case _Z3_CHECK_THA:
//				if(HAL_GetTick() - tickz3 > 4000){
//					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//						send_motor2(66,0,80);
//						tickz3 = HAL_GetTick();
//						robotStop(7);
//						if(phoi == 2){
//							tha_phoi_z3 = _Z3_OK;
//						}
//						if(phoi == 1){
//							tha_phoi_z3 = _Z3_POS_2;
//						}
//								}
//							}
//				break;
//							
//			case _Z3_POS_2:
//				if(HAL_GetTick() - tickz3 > 2000){
//					CUM_DAY_DUOI_VAO;
//					tickz3 = HAL_GetTick();
//					tha_phoi_z3 = _Z3_GAP_2;
//				}
//				break;
//				
//			case _Z3_GAP_2:
//				if(HAL_GetTick() - tickz3 > 1000){
//					GAP_TREN_GAP;
//					GAP_DUOI_NHA;
//					z3_check = 1;
//					tha_phoi_z3 = _Z3_OK;
//				}
//				break;
//						
//			case _Z3_OK:
//					return 1;
//				break;
//		}
//	}
//	return 0;
//	}
//}

uint8_t test_run_z3(uint8_t pos_tha, uint8_t phoi, int san){
	if(san == 2) {
	if(pos_tha == 1){
		switch(tha_phoi_z3){
			case _Z3_POS_THA: //314 1100
							if (distanceSick(&_Y_POS_sick) <= 545 && distanceSick(&_Y_POS_sick) >= 535) {
									send_motor2(66,160,50);
									tha_phoi_z3 = _Z3_THA1;
									tickz3 = HAL_GetTick();									
									robotStop(7);
							}
							else if(distanceSick(&_Y_POS_sick) >= 535){
								runDirection(60,1800);
							}
							else if(distanceSick(&_Y_POS_sick) <= 545){
								runDirection(60,0);
							}
				break;
			case _Z3_THA1:
					if(distanceSick(&_R_POS_sick) <= 249){
						if(HAL_GetTick() - tickz3 >= 2000){
							checkz3 = 1;
							robotStop(7);
							tickz3 = HAL_GetTick();
							tha_phoi_z3 = _Z3_THA_OK;
							}
					}
					else{
						robotLock_Position(distanceSick(&_Y_POS_sick) - 545,distanceSick(&_R_POS_sick) - 240, 100, 60,0.444	, 0.05, 0.7, 20);
					}
				break;
						
			case _Z3_THA_OK:
					if(HAL_GetTick() - tickz3 >= 500){
						check_tha = 1;
						GAP_TREN_NHA;
						send_motor2(55,60,70);
						tickz3 = HAL_GetTick();
						tha_phoi_z3 = _Z3_CHECK_THA;
					}
				break;
					
			case _Z3_CHECK_THA:
				if(HAL_GetTick() - tickz3 > 4000){
					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
						send_motor2(66,0,50);
						tickz3 = HAL_GetTick();
						robotStop(7);
						if(phoi == 2){
							tha_phoi_z3 = _Z3_OK;
						}
						if(phoi == 1){
							tha_phoi_z3 = _Z3_POS_2;
						}
								}
							}
				break;
							
			case _Z3_POS_2:
				if(HAL_GetTick() - tickz3 > 2000){
					send_motor2(55,0,70);
					tickz3 = HAL_GetTick();
					tha_phoi_z3 = _Z3_GAP_2;
				}
				break;
				
			case _Z3_GAP_2:
				if(HAL_GetTick() - tickz3 > 2000){
					GAP_TREN_GAP;
					GAP_DUOI_NHA;
					z3_check = 1;
					tha_phoi_z3 = _Z3_OK;
				}
				break;						
			case _Z3_OK:
					return 1;
				break;
		}
	}
	else if(pos_tha == 2){
		switch(tha_phoi_z3){
			case _Z3_POS_THA: //314 1100
							if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1098,0, 250, 120,01.611	, 0.025, 0, 15)) {
									send_motor2(66,60,70);
									tha_phoi_z3 = _Z3_THA1;
									tickz3 = HAL_GetTick();									
									robotStop(7);
							}
				break;
			case _Z3_THA1:
					if(robotLock_Position(distanceSick(&_Y_POS_sick) - 1098,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
						if(HAL_GetTick() - tickz3 >= 2000){
							checkz3 = 1;
							robotStop(7);
							tickz3 = HAL_GetTick();
							tha_phoi_z3 = _Z3_THA_OK;
							}
					}
				break;
						
			case _Z3_THA_OK:
					if(HAL_GetTick() - tickz3 >= 500){
						check_tha = 1;
						GAP_TREN_NHA;
						tickz3 = HAL_GetTick();
						tha_phoi_z3 = _Z3_CHECK_THA;
					}
				break;
					
			case _Z3_CHECK_THA:
				if(HAL_GetTick() - tickz3 > 4000){
					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
						send_motor2(66,-90,50);
						tickz3 = HAL_GetTick();
						robotStop(7);
						if(phoi == 2){
							tha_phoi_z3 = _Z3_OK;
						}
						if(phoi == 1){
							tha_phoi_z3 = _Z3_POS_2;
						}
								}
							}
				break;
							
			case _Z3_POS_2:
				if(HAL_GetTick() - tickz3 > 5000){
					CUM_DAY_DUOI_VAO;
					tickz3 = HAL_GetTick();
					tha_phoi_z3 = _Z3_GAP_2;
				}
				break;
				
			case _Z3_GAP_2:
				if(HAL_GetTick() - tickz3 > 5000){
					GAP_TREN_GAP;
					GAP_DUOI_NHA;
					z3_check = 1;
					tha_phoi_z3 = _Z3_OK;
				}
				break;
						
			case _Z3_OK:
					return 1;
				break;
		}
	}
	else if(pos_tha == 3){
		switch(tha_phoi_z3){
			case _Z3_POS_THA: //314 1100
							if (distanceSick(&_X_POS_sick) <= 548) {
									send_motor2(66,160,70);
									tha_phoi_z3 = _Z3_THA1;
									tickz3 = HAL_GetTick();									
									robotStop(7);
							}
							else{
								runDirection(60,0);
							}
				break;
			case _Z3_THA1:
					if(distanceSick(&_R_POS_sick) <= 309){
						if(HAL_GetTick() - tickz3 >= 2000){
							checkz3 = 1;
							robotStop(7);
							tickz3 = HAL_GetTick();
							tha_phoi_z3 = _Z3_THA_OK;
							}
					}
					else{
						robotLock_Position(548 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick) - 240, 300, 80,0.8	, 0.01, 0.2, 25);
					}
				break;
						
			case _Z3_THA_OK:
					if(HAL_GetTick() - tickz3 >= 500){
						check_tha = 1;
						GAP_TREN_NHA;
						tickz3 = HAL_GetTick();
						tha_phoi_z3 = _Z3_CHECK_THA;
					}
				break;
					
			case _Z3_CHECK_THA:
				if(HAL_GetTick() - tickz3 > 2500){
					if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
						send_motor2(66,0,50);
						tickz3 = HAL_GetTick();
						robotStop(7);
						if(phoi == 2){
							tha_phoi_z3 = _Z3_OK;
						}
						if(phoi == 1){
							tha_phoi_z3 = _Z3_POS_2;
						}
								}
							}
				break;
							
			case _Z3_POS_2:
				if(HAL_GetTick() - tickz3 > 2500){
					CUM_DAY_DUOI_VAO;
					tickz3 = HAL_GetTick();
					tha_phoi_z3 = _Z3_GAP_2;
				}
				break;
				
			case _Z3_GAP_2:
				if(HAL_GetTick() - tickz3 > 2000){
					GAP_TREN_GAP;
					GAP_DUOI_NHA;
					z3_check = 1;
					tha_phoi_z3 = _Z3_OK;
				}
				break;
						
			case _Z3_OK:
					return 1;
				break;
		}
	}
	return 0;
}

	if(san == 1) {
	if(pos_tha == 1){
		switch(tha_phoi_z3){
			case _Z3_POS_THA: //314 1100
							if (distanceSick(&_X_POS_sick) <= 545 && distanceSick(&_X_POS_sick) >= 535) {
									send_motor2(66,160,50);
									tha_phoi_z3 = _Z3_THA1;
									tickz3 = HAL_GetTick();									
									robotStop(7);
							}
							else if(distanceSick(&_X_POS_sick) >= 535){
								runDirection(60,0);
							}
							else if(distanceSick(&_X_POS_sick) <= 545){
								runDirection(60,1800);
							}
				break;
			case _Z3_THA1:
					if(distanceSick(&_R_POS_sick) <= 249){
						if(HAL_GetTick() - tickz3 >= 2000){
							checkz3 = 1;
							robotStop(7);
							tickz3 = HAL_GetTick();
							tha_phoi_z3 = _Z3_THA_OK;
							}
					}
					else{
						robotLock_Position(545 - distanceSick(&_X_POS_sick) ,distanceSick(&_R_POS_sick) - 325, 100, 60,0.444	, 0.05, 0.7, 20);
					}
				break;
						
			case _Z3_THA_OK:
					if(HAL_GetTick() - tickz3 >= 500){
						check_tha = 1;
						GAP_TREN_NHA;
						send_motor2(55,60,70);
						tickz3 = HAL_GetTick();
						tha_phoi_z3 = _Z3_CHECK_THA;
					}
				break;
					
			case _Z3_CHECK_THA:
				if(HAL_GetTick() - tickz3 > 4000){
					if (robotLock_Position( distanceSick(&_Y_POS_sick) -965 ,distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
						send_motor2(66,0,50);
						tickz3 = HAL_GetTick();
						robotStop(7);
						if(phoi == 2){
							tha_phoi_z3 = _Z3_OK;
						}
						if(phoi == 1){
							tha_phoi_z3 = _Z3_POS_2;
						}
								}
							}
				break;
							
			case _Z3_POS_2:
				if(HAL_GetTick() - tickz3 > 2000){
					send_motor2(55,0,70);
					tickz3 = HAL_GetTick();
					tha_phoi_z3 = _Z3_GAP_2;
				}
				break;
				
			case _Z3_GAP_2:
				if(HAL_GetTick() - tickz3 > 2000){
					GAP_TREN_GAP;
					GAP_DUOI_NHA;
					z3_check = 1;
					tha_phoi_z3 = _Z3_OK;
				}
				break;						
			case _Z3_OK:
					return 1;
				break;
		}
	}
	else if(pos_tha == 2){
		switch(tha_phoi_z3){
			case _Z3_POS_THA: //314 1100
							if (robotLock_Position(1098 - distanceSick(&_X_POS_sick) ,0, 250, 120,01.611	, 0.025, 0, 15)) {
									send_motor2(66,60,70);
									tha_phoi_z3 = _Z3_THA1;
									tickz3 = HAL_GetTick();									
									robotStop(7);
							}
				break;
			case _Z3_THA1:
					if(robotLock_Position(1098 - distanceSick(&_X_POS_sick) ,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
						if(HAL_GetTick() - tickz3 >= 2000){
							checkz3 = 1;
							robotStop(7);
							tickz3 = HAL_GetTick();
							tha_phoi_z3 = _Z3_THA_OK;
							}
					}
				break;
						
			case _Z3_THA_OK:
					if(HAL_GetTick() - tickz3 >= 500){
						check_tha = 1;
						GAP_TREN_NHA;
						tickz3 = HAL_GetTick();
						tha_phoi_z3 = _Z3_CHECK_THA;
					}
				break;
					
			case _Z3_CHECK_THA:
				if(HAL_GetTick() - tickz3 > 4000){
					if (robotLock_Position(distanceSick(&_Y_POS_sick) - 965 ,distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
						send_motor2(66,-90,50);
						tickz3 = HAL_GetTick();
						robotStop(7);
						if(phoi == 2){
							tha_phoi_z3 = _Z3_OK;
						}
						if(phoi == 1){
							tha_phoi_z3 = _Z3_POS_2;
						}
								}
							}
				break;
							
			case _Z3_POS_2:
				if(HAL_GetTick() - tickz3 > 5000){
					CUM_DAY_DUOI_VAO;
					tickz3 = HAL_GetTick();
					tha_phoi_z3 = _Z3_GAP_2;
				}
				break;
				
			case _Z3_GAP_2:
				if(HAL_GetTick() - tickz3 > 5000){
					GAP_TREN_GAP;
					GAP_DUOI_NHA;
					z3_check = 1;
					tha_phoi_z3 = _Z3_OK;
				}
				break;
						
			case _Z3_OK:
					return 1;
				break;
		}
	}
	else if(pos_tha == 3){
		switch(tha_phoi_z3){
			case _Z3_POS_THA: //314 1100
							if (distanceSick(&_Y_POS_sick) <= 548) {
									send_motor2(66,170,70);
									tha_phoi_z3 = _Z3_THA1;
									tickz3 = HAL_GetTick();									
									robotStop(7);
							}
							else{
								runDirection(60,1800);
							}
				break;
			case _Z3_THA1:
					if(distanceSick(&_R_POS_sick) <= 309){
						if(HAL_GetTick() - tickz3 >= 2000){
							checkz3 = 1;
							robotStop(7);
							tickz3 = HAL_GetTick();
							tha_phoi_z3 = _Z3_THA_OK;
							}
					}
					else{
						robotLock_Position( distanceSick(&_Y_POS_sick) - 548,distanceSick(&_R_POS_sick) - 325, 300, 80,0.8	, 0.01, 0.2, 25);
					}
				break;
						
			case _Z3_THA_OK:
					if(HAL_GetTick() - tickz3 >= 500){
						check_tha = 1;
						GAP_TREN_NHA;
						tickz3 = HAL_GetTick();
						tha_phoi_z3 = _Z3_CHECK_THA;
					}
				break;
					
			case _Z3_CHECK_THA:
				if(HAL_GetTick() - tickz3 > 2500){
					if (robotLock_Position( distanceSick(&_Y_POS_sick) - 965,distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
						send_motor2(66,0,50);
						tickz3 = HAL_GetTick();
						robotStop(7);
						if(phoi == 2){
							tha_phoi_z3 = _Z3_OK;
						}
						if(phoi == 1){
							tha_phoi_z3 = _Z3_POS_2;
						}
								}
							}
				break;
							
			case _Z3_POS_2:
				if(HAL_GetTick() - tickz3 > 2500){
					CUM_DAY_DUOI_VAO;
					tickz3 = HAL_GetTick();
					tha_phoi_z3 = _Z3_GAP_2;
				}
				break;
				
			case _Z3_GAP_2:
				if(HAL_GetTick() - tickz3 > 2000){
					GAP_TREN_GAP;
					GAP_DUOI_NHA;
					z3_check = 1;
					tha_phoi_z3 = _Z3_OK;
				}
				break;
						
			case _Z3_OK:
					return 1;
				break;
		}
	}
	return 0;
}
}
//uint8_t test_run_z3(uint8_t pos_tha, uint8_t phoi, uint8_t san){
//	if(san == 2){	
//		if(pos_tha == 1){
//			switch(tha_phoi_z3){
//				case _Z3_POS_THA: //314 1100
//								if (distanceSick(&_Y_POS_sick) >= 520) {
//										send_motor2(66,60,50);
//										tha_phoi_z3 = _Z3_THA1;
//										tickz3 = HAL_GetTick();									
//										robotStop(7);
//								}
//								else{
//									runDirection(70,0);
//								}
//					break;
//				case _Z3_THA1:
//						if(robotLock_Position(distanceSick(&_Y_POS_sick) - 520,distanceSick(&_R_POS_sick) - 400, 150, 110,0.01	, 0.015, 0, 25)){
//							if(HAL_GetTick() - tickz3 >= 2000){
//								checkz3 = 1;
//								robotStop(7);
//								tickz3 = HAL_GetTick();
//								tha_phoi_z3 = _Z3_LOCK_THA;
//								}
//						}
//					break;
//						
//				case _Z3_LOCK_THA:
//					if(distanceSick(&_R_POS_sick) <= 325){
//						robotStop(7);
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_THA_OK;
//						
//					}
//					else{
//						runDirection(30,2700);
//					}
//					break;
//							
//				case _Z3_THA_OK:
//						if(HAL_GetTick() - tickz3 >= 500){
//							check_tha = 1;
//							GAP_TREN_NHA;
//							CUM_DAY_DUOI_RA;
//							tickz3 = HAL_GetTick();
//							tha_phoi_z3 = _Z3_CHECK_THA;
//						}
//					break;
//						
//				case _Z3_CHECK_THA:
//					if(HAL_GetTick() - tickz3 > 4000){
//						if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//							send_motor2(66,-90,50);
//							tickz3 = HAL_GetTick();
//							robotStop(7);
//							if(phoi == 2){
//								tha_phoi_z3 = _Z3_OK;
//							}
//							if(phoi == 1){
//								tha_phoi_z3 = _Z3_POS_2;
//							}
//									}
//								}
//					break;
//								
//				case _Z3_POS_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						CUM_DAY_DUOI_VAO;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_GAP_2;
//					}
//					break;
//					
//				case _Z3_GAP_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						GAP_TREN_GAP;
//						GAP_DUOI_NHA;
//						z3_check = 1;
//						tha_phoi_z3 = _Z3_OK;
//					}
//					break;						
//				case _Z3_OK:
//						return 1;
//					break;
//			}
//		}
//		else if(pos_tha == 2){
//			switch(tha_phoi_z3){
//				case _Z3_POS_THA: //314 1100
//								if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1098,0, 250, 120,01.611	, 0.025, 0, 15)) {
//										send_motor2(66,60,70);
//										tha_phoi_z3 = _Z3_THA1;
//										tickz3 = HAL_GetTick();									
//										robotStop(7);
//								}
//					break;
//				case _Z3_THA1:
//						if(robotLock_Position(distanceSick(&_Y_POS_sick) - 1098,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
//							if(HAL_GetTick() - tickz3 >= 2000){
//								checkz3 = 1;
//								robotStop(7);
//								tickz3 = HAL_GetTick();
//								tha_phoi_z3 = _Z3_THA_OK;
//								}
//						}
//					break;
//							
//				case _Z3_THA_OK:
//						if(HAL_GetTick() - tickz3 >= 500){
//							check_tha = 1;
//							GAP_TREN_NHA;
//							tickz3 = HAL_GetTick();
//							tha_phoi_z3 = _Z3_CHECK_THA;
//						}
//					break;
//						
//				case _Z3_CHECK_THA:
//					if(HAL_GetTick() - tickz3 > 4000){
//						if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//							send_motor2(66,-90,50);
//							tickz3 = HAL_GetTick();
//							robotStop(7);
//							if(phoi == 2){
//								tha_phoi_z3 = _Z3_OK;
//							}
//							if(phoi == 1){
//								tha_phoi_z3 = _Z3_POS_2;
//							}
//									}
//								}
//					break;
//								
//				case _Z3_POS_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						CUM_DAY_DUOI_VAO;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_GAP_2;
//					}
//					break;
//					
//				case _Z3_GAP_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						GAP_TREN_GAP;
//						GAP_DUOI_NHA;
//						z3_check = 1;
//						tha_phoi_z3 = _Z3_OK;
//					}
//					break;
//							
//				case _Z3_OK:
//						return 1;
//					break;
//			}
//		}
//		else if(pos_tha == 3){
//			switch(tha_phoi_z3){
//				case _Z3_POS_THA: //314 1100
//								if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1635,0, 250, 120,01.611	, 0.025, 0, 15)) {
//										send_motor2(66,60,70);
//										tha_phoi_z3 = _Z3_THA1;
//										tickz3 = HAL_GetTick();									
//										robotStop(7);
//								}
//					break;
//				case _Z3_THA1:
//						if(robotLock_Position(distanceSick(&_Y_POS_sick) - 1635,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
//							if(HAL_GetTick() - tickz3 >= 2000){
//								checkz3 = 1;
//								robotStop(7);
//								tickz3 = HAL_GetTick();
//								tha_phoi_z3 = _Z3_THA_OK;
//								}
//						}
//					break;
//							
//				case _Z3_THA_OK:
//						if(HAL_GetTick() - tickz3 >= 500){
//							check_tha = 1;
//							GAP_TREN_NHA;
//							tickz3 = HAL_GetTick();
//							tha_phoi_z3 = _Z3_CHECK_THA;
//						}
//					break;
//						
//				case _Z3_CHECK_THA:
//					if(HAL_GetTick() - tickz3 > 4000){
//						if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//							send_motor2(66,-90,50);
//							tickz3 = HAL_GetTick();
//							robotStop(7);
//							if(phoi == 2){
//								tha_phoi_z3 = _Z3_OK;
//							}
//							if(phoi == 1){
//								tha_phoi_z3 = _Z3_POS_2;
//							}
//									}
//								}
//					break;
//								
//				case _Z3_POS_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						CUM_DAY_DUOI_VAO;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_GAP_2;
//					}
//					break;
//					
//				case _Z3_GAP_2:
//					if(HAL_GetTick() - tickz3 > 3000){
//						GAP_TREN_GAP;
//						GAP_DUOI_NHA;
//						z3_check = 1;
//						tha_phoi_z3 = _Z3_OK;
//					}
//					break;
//							
//				case _Z3_OK:
//						return 1;
//					break;
//			}
//		if(san == 1){
//			if(pos_tha == 1){
//			switch(tha_phoi_z3){
//				case _Z3_POS_THA: //314 1100
//								if (robotLock_Position(distanceSick(&_Y_POS_sick) - 520,0, 250, 120,01.611	, 0.025, 0, 15)) {
//										send_motor2(66,60,50);
//										tha_phoi_z3 = _Z3_THA1;
//										tickz3 = HAL_GetTick();									
//										robotStop(7);
//								}
//					break;
//				case _Z3_THA1:
//						if(robotLock_Position(distanceSick(&_Y_POS_sick) - 520,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
//							if(HAL_GetTick() - tickz3 >= 2000){
//								checkz3 = 1;
//								robotStop(7);
//								tickz3 = HAL_GetTick();
//								tha_phoi_z3 = _Z3_THA_OK;
//								}
//						}
//					break;
//							
//				case _Z3_THA_OK:
//						if(HAL_GetTick() - tickz3 >= 500){
//							check_tha = 1;
//							GAP_TREN_NHA;
//							CUM_DAY_DUOI_RA;
//							tickz3 = HAL_GetTick();
//							tha_phoi_z3 = _Z3_CHECK_THA;
//						}
//					break;
//						
//				case _Z3_CHECK_THA:
//					if(HAL_GetTick() - tickz3 > 4000){
//						if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//							send_motor2(66,-90,50);
//							tickz3 = HAL_GetTick();
//							robotStop(7);
//							if(phoi == 2){
//								tha_phoi_z3 = _Z3_OK;
//							}
//							if(phoi == 1){
//								tha_phoi_z3 = _Z3_POS_2;
//							}
//									}
//								}
//					break;
//								
//				case _Z3_POS_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						CUM_DAY_DUOI_VAO;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_GAP_2;
//					}
//					break;
//					
//				case _Z3_GAP_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						GAP_TREN_GAP;
//						GAP_DUOI_NHA;
//						z3_check = 1;
//						tha_phoi_z3 = _Z3_OK;
//					}
//					break;						
//				case _Z3_OK:
//						return 1;
//					break;
//			}
//		}
//		else if(pos_tha == 2){
//			switch(tha_phoi_z3){
//				case _Z3_POS_THA: //314 1100
//								if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1098,0, 250, 120,01.611	, 0.025, 0, 15)) {
//										send_motor2(66,60,70);
//										tha_phoi_z3 = _Z3_THA1;
//										tickz3 = HAL_GetTick();									
//										robotStop(7);
//								}
//					break;
//				case _Z3_THA1:
//						if(robotLock_Position(distanceSick(&_Y_POS_sick) - 1098,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
//							if(HAL_GetTick() - tickz3 >= 2000){
//								checkz3 = 1;
//								robotStop(7);
//								tickz3 = HAL_GetTick();
//								tha_phoi_z3 = _Z3_THA_OK;
//								}
//						}
//					break;
//							
//				case _Z3_THA_OK:
//						if(HAL_GetTick() - tickz3 >= 500){
//							check_tha = 1;
//							GAP_TREN_NHA;
//							tickz3 = HAL_GetTick();
//							tha_phoi_z3 = _Z3_CHECK_THA;
//						}
//					break;
//						
//				case _Z3_CHECK_THA:
//					if(HAL_GetTick() - tickz3 > 4000){
//						if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//							send_motor2(66,-90,50);
//							tickz3 = HAL_GetTick();
//							robotStop(7);
//							if(phoi == 2){
//								tha_phoi_z3 = _Z3_OK;
//							}
//							if(phoi == 1){
//								tha_phoi_z3 = _Z3_POS_2;
//							}
//									}
//								}
//					break;
//								
//				case _Z3_POS_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						CUM_DAY_DUOI_VAO;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_GAP_2;
//					}
//					break;
//					
//				case _Z3_GAP_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						GAP_TREN_GAP;
//						GAP_DUOI_NHA;
//						z3_check = 1;
//						tha_phoi_z3 = _Z3_OK;
//					}
//					break;
//							
//				case _Z3_OK:
//						return 1;
//					break;
//			}
//		}
//		else if(pos_tha == 3){
//			switch(tha_phoi_z3){
//				case _Z3_POS_THA: //314 1100
//								if (robotLock_Position(distanceSick(&_Y_POS_sick) - 1635,0, 250, 120,01.611	, 0.025, 0, 15)) {
//										send_motor2(66,60,70);
//										tha_phoi_z3 = _Z3_THA1;
//										tickz3 = HAL_GetTick();									
//										robotStop(7);
//								}
//					break;
//				case _Z3_THA1:
//						if(robotLock_Position(distanceSick(&_Y_POS_sick) - 1635,distanceSick(&_R_POS_sick) - 325, 150, 110,0.01	, 0.015, 0, 25)){
//							if(HAL_GetTick() - tickz3 >= 2000){
//								checkz3 = 1;
//								robotStop(7);
//								tickz3 = HAL_GetTick();
//								tha_phoi_z3 = _Z3_THA_OK;
//								}
//						}
//					break;
//							
//				case _Z3_THA_OK:
//						if(HAL_GetTick() - tickz3 >= 500){
//							check_tha = 1;
//							GAP_TREN_NHA;
//							tickz3 = HAL_GetTick();
//							tha_phoi_z3 = _Z3_CHECK_THA;
//						}
//					break;
//						
//				case _Z3_CHECK_THA:
//					if(HAL_GetTick() - tickz3 > 4000){
//						if (robotLock_Position(965 - distanceSick(&_X_POS_sick),distanceSick(&_R_POS_sick)- 1500, 60, 120, 0.6111	, 0.0025, 0.5, 20)) {
//							send_motor2(66,-90,50);
//							tickz3 = HAL_GetTick();
//							robotStop(7);
//							if(phoi == 2){
//								tha_phoi_z3 = _Z3_OK;
//							}
//							if(phoi == 1){
//								tha_phoi_z3 = _Z3_POS_2;
//							}
//									}
//								}
//					break;
//								
//				case _Z3_POS_2:
//					if(HAL_GetTick() - tickz3 > 5000){
//						CUM_DAY_DUOI_VAO;
//						tickz3 = HAL_GetTick();
//						tha_phoi_z3 = _Z3_GAP_2;
//					}
//					break;
//					
//				case _Z3_GAP_2:
//					if(HAL_GetTick() - tickz3 > 3000){
//						GAP_TREN_GAP;
//						GAP_DUOI_NHA;
//						z3_check = 1;
//						tha_phoi_z3 = _Z3_OK;
//					}
//					break;
//							
//				case _Z3_OK:
//						return 1;
//					break;
//			}
//		}
//		
//	}
//	return 0;
//}
//		}
//	}




volatile int _goc_compass_offset = 0;
typedef enum {
	POS_START, 
	POS_DOC,
	POS_1,
	POS_2,
	POS_DONE
}zone3;

zone3 zone_3 = POS_DOC;
int z3_tick;
int testz433;
uint8_t z3_test(uint8_t san){
	switch(zone_3){
				case POS_DOC: 
						zone_3 = POS_1;
						z3_tick = HAL_GetTick();
						tha_phoi_z3 = _Z3_POS_THA;
						testz433 = 1;
					break;
				case POS_START:
							z3_tick = HAL_GetTick();
							testz433 = 2;
							zone_3 = POS_1;
					break;
				case POS_1:
					if(test_run_z3(1,1, san) == 1){
						z3_tick = HAL_GetTick();
						tha_phoi_z3 = _Z3_POS_THA;
						testz433 =3;
						zone_3 = POS_2;
					}
					break;
				case POS_2:
					if(HAL_GetTick() - z3_tick > 1000){
							if(test_run_z3(3,2, san) == 1){ 
							testz433 =4;
							zone_3 = POS_DONE;
							}
					}
					break;
				case POS_DONE:
					tha_phoi_z3 = _Z3_POS_THA;
				testz433 = 5;
					robotStop(7);	
				
					return 1;
					break;
			}
	return 0;
		}

		


int check_z2_ok;
int next_step;
int goc_tham_chieu;
void calib_gocrobot();
void all_zone(void) {
    
    if (start_zone != 0) {
        switch (start_zone) {
            case 10:  allzone = INPUT_ARRAY;
							xu_ly_data();
							setup_test_data();
							break;
						case 122: 
              cmd_la_ban = 'a';
							HAL_Delay(500);
							cmd_la_ban = 'z';   
            break;
            case 32:  allzone = ZONE1;       break;
            case 64:  allzone = ZONE2;       break; // Vào Zone 2 lớn
            case 128: allzone = ZONE3;       break;
            default:  break;
        }
    }


    if (allzone != last_zone) {
        HAL_UART_DMAStop(&huart4); // Dừng cấu hình cũ để chuẩn bị cho chế độ mới

        switch (allzone) {
            case INPUT_ARRAY:
                array_ready = 0;
                memset((uint8_t*)data_array, 0, 15);
                HAL_UART_Receive_DMA(&huart4, (uint8_t*)data_array, 15); // Kích hoạt DMA nhận 15 bytes
                break;

            case ZONE2:
                _c = 0;
                z2_sub = Z2_LOCK_POS; // Ép bước đầu tiên của Zone 2 là Khóa vị trí
                HAL_UART_Receive_DMA(&huart4, (uint8_t*)&_c, 1); // Mở cổng DMA nhận biến _c liên tục
                break;

            case ZONE1:
                z1_sub = Z1_RUNNING;
                break;

            case ZONE3:
                z3_sub = Z3_RUNNING;
                break;

            default:
                break;
        }
        last_zone = allzone;
    }

    switch (allzone) {
        case IDLE:
            break;

        case INPUT_ARRAY:
            if (array_ready == 1) {
                Reset_To_Idle();
            }
            break;

        // ======================= ZONE 1 =======================
        case ZONE1:
            switch (z1_sub) {
                case Z1_RUNNING:
                   if (z1_test_run(san))
                    {
//										if (checkz1 == 1)
//                    {
                        z1_sub = Z1_FINISHED;
										}
 
                    break;

                case Z1_FINISHED:
                    Reset_To_Idle(); // An toàn quay về IDLE
                    break;
            }
            break;

        // ======================= ZONE 2 =======================
        case ZONE2:
            switch (z2_sub) {
                case Z2_LOCK_POS:
										check_z2_ok = 36;
								if(san == 2){
                    if (robotLock_Position(-2835 + distanceSick(&_Y_POS_sick), 
                                           350 - distanceSick(&_F_POS_sick), 
                                           60, 150, 0.35, 0.01, 0.001, 13) == 1) {
																					 
                        robotStop(7);
																						 check_z2_ok = 1;
                        z2_sub = Z2_RUN_PATH; 
                    } 
									}
								if(san == 1){
									if (robotLock_Position(2835 - distanceSick(&_X_POS_sick), 
                                           350 - distanceSick(&_F_POS_sick), 
                                           60, 150, 0.35, 0.01, 0.001, 13) == 1) {
																					 
                        robotStop(7);
																						 check_z2_ok = 1;
                        z2_sub = Z2_RUN_PATH;
								}
							}
                    break;

                case Z2_RUN_PATH:
 
									if(run_zone_2_v1(san) == 1) {
											robotStop(7); 
											z2_sub = Z2_LEODOC; 
											tick_gap3 = HAL_GetTick();
									}
									break;
							case Z2_LEODOC: 
										if(test_leo(san) == 1) {// �� bao g?m calib_gocrobot
												check_z2_ok = 2;
												exec_sub = EXEC_SUB_ADJUST;
												z2_sub = Z2_FINISHED; 
										}
										break;

                case Z2_FINISHED:
										if(z3_test(san)) {								
										check_z2_ok = 3;
										
                    Reset_To_Idle(); 
										}
		
                    break;
            }
            break;

        // ======================= ZONE 3 =======================
        case ZONE3:
            switch (z3_sub) {
							
								case Z3_RETRY:
										if(robotLock_Position(965 - distanceSick(&_X_POS_sick),1500 - distanceSick(&_F_POS_sick), 60, 120, 1, 0.0001, 0.001, 10)){
												robotStop(7);	
												z3_sub = Z3_RUNRUN;
										}
										break;
										
								case Z3_RUNRUN:
										turnDirection(80, 1800);
										HAL_Delay(1500);
										if(run_calib_sequence_machine(900, san) == 1){	
												z3_sub = Z3_RUNNING;
										}
										break;
                case Z3_RUNNING:
                    if (z3_test(san))
                    {
                        z3_sub = Z3_FINISHED;
                    } 
                    break;

                case Z3_FINISHED:
                    Reset_To_Idle();
                    break;
            }
            break;

        default:
            Reset_To_Idle();
            break;
    }
}

 void send_data_debug(int16_t *bien, uint8_t quantity){
     uint8_t bytes = quantity * 2;
		 uint8_t checksum = 0;
     uint8_t header = 0xAA;
     HAL_UART_Transmit(&huart1, &header, 1, 10);
     HAL_UART_Transmit(&huart1, &bytes, 1, 10);
     checksum ^= bytes; 

     for (int i = 0; i < quantity; i++){
         uint8_t high = (bien[i] >> 8) & 0xFF;
         HAL_UART_Transmit(&huart1, &high, 1, 10);
         checksum ^= high; 
         uint8_t low = bien[i] & 0xFF;
         HAL_UART_Transmit(&huart1, &low, 1, 10);
         checksum ^= low;
     }
     HAL_UART_Transmit(&huart1, &checksum, 1, 10);
 }
 int16_t test_debug_wifi[6];
int target_goc_turn;
int goc_tham_chieu;
int button_reset;
 
void calib_gocrobot(int goc_antheo) {
		//		__disable_irq();
				_goc_compass_offset = _goc_that - goc_antheo;
				//__enable_irq();
				check_z2_ok = 2;
}
//===testcalib===
typedef enum {
    CALIB_STATE_START = 0,   // B?t d?u l?nh ch?y hu?ng
    CALIB_STATE_WAIT_DELAY,  // Ch? h?t 3 gi�y (Thay th? cho HAL_Delay)
    CALIB_STATE_EXECUTE,     // Th?c hi?n ch?t g�c offset la b�n
    CALIB_STATE_DONE         // Ho�n th�nh, chuy?n bu?c ti?p theo
} CalibStepState;

// Khai b�o bi?n luu tr?ng th�i hi?n t?i v� bi?n d?m th?i gian
CalibStepState calib_step = CALIB_STATE_START;
uint32_t calib_timer = 0;
extern int _robotCurrentSetPointAngle;
int co_ngat_quay_goc = 0;
uint8_t run_calib_sequence_machine(int goc_input, int san) {
	if(san == 1) {
		    switch (calib_step) {
        
        case CALIB_STATE_START:
//						__disable_irq();
						co_ngat_quay_goc = 1;
						setMotor(80,	-80, 80, -80);
            calib_timer = HAL_GetTick(); 
            calib_step = CALIB_STATE_WAIT_DELAY;
            break;

        case CALIB_STATE_WAIT_DELAY:
            if (HAL_GetTick() - calib_timer >= 4000) {
								robotStop(7);
								setMotor(0, 0, 0, 0);
                calib_step = CALIB_STATE_EXECUTE;
            }
            break;
        case CALIB_STATE_EXECUTE:
            calib_gocrobot(goc_input);
            calib_step = CALIB_STATE_DONE;
            break;

        case CALIB_STATE_DONE:
						co_ngat_quay_goc = 0;
            return 1; 
            break;
    }
    
    return 0; 
	}
	if(san == 2) {
		    switch (calib_step) {
        
        case CALIB_STATE_START:
//						__disable_irq();
						co_ngat_quay_goc = 1;
            setMotor(-70,	70, -70, 70);
            calib_timer = HAL_GetTick(); 
            calib_step = CALIB_STATE_WAIT_DELAY;
            break;

        case CALIB_STATE_WAIT_DELAY:
            if (HAL_GetTick() - calib_timer >= 3000) {
								robotStop(7);
								setMotor(0, 0, 0, 0);
                calib_step = CALIB_STATE_EXECUTE;
            }
            break;
        case CALIB_STATE_EXECUTE:
            calib_gocrobot(goc_input);
            calib_step = CALIB_STATE_DONE;
            break;

        case CALIB_STATE_DONE:
						co_ngat_quay_goc = 0;
            return 1; 
            break;
    }
    
    return 0; 
	}
}

//testz3;



typedef enum {
    Z2_TEST_IDLE,
    Z2_TEST_CHECK_DOC,    // Thay cho Z2_LEODOC (Ki?m tra t�i li?u)
    Z2_TEST_RUN_EXECUTE   // Thay cho Z2_FINISHED (Ch?y th?c thi test)
} Z2_Test_State_t;

// Khai b�o c�c bi?n gi? d?nh
Z2_Test_State_t z2_test_step = Z2_TEST_CHECK_DOC; // B?t d?u t? bu?c check doc
int check_z2_ok = 0;
int next_step = 0;
void run_z2_test_machine(int san) {
    switch (z2_test_step) {
        
        case Z2_TEST_IDLE:
            break;

        case Z2_TEST_CHECK_DOC: 
            if (z3_test(san)) {
                check_z2_ok = 3;
                z2_test_step = Z2_TEST_RUN_EXECUTE; // Chuy?n sang bu?c th?c thi
            }
            break;
//        case Z2_TEST_RUN_EXECUTE:
//            if (test_run_z3(1, 1) == 1) {
//                next_step = 1;

//                
//                z2_test_step = Z2_TEST_IDLE; // K?t th�c chu tr�nh test
//            }
//						if(next_step == 1) {
//							     test_run_z3(3, 2);
//						}
//            break;

        default:
            break;
    }
}




int main(void)
{
		HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    
    MX_ADC1_Init(); 
    adc1_start((uint32_t*)adc_value, 4);
    
    UART3_Init(115200);
    UART2_Init(115200); 
    uart2_receive(dulieu, 2);
    UART1_Init(115200); 
    uart1_receive(&ps2, 1);
    UART4_Init(115200);
    config_all_encotder();
    config_tim8_pwm();
    config_tim1_pwm();
    config_tim(7);
    tim_start(&htim7); 
    /* USER CODE BEGIN PV */

		/* USER CODE END PV */
		setupSick(&_X_POS_sick,150,5000,&Lazer1);
		setupSick(&_Y_POS_sick,150,5000,&Lazer3);
		setupSick(&_F_POS_sick,150,5000,&Lazer4);
    setupSick(&_R_POS_sick,150,5000,&Lazer2);
		cmd_la_ban = 'a';
		HAL_Delay(1000);     
		cmd_la_ban = 'z';
		setupKinematics(1.06,1,1,1);
//		HAL_UART_Receive_DMA(&huart4, &error_xla, 1);
//		HAL_UART_Receive_DMA(&huart4, &_c, 1); 
		HAL_UART_Receive_DMA(&huart4, &start_zone, 1);
		setup_test_data();  // goi ham nay de khoi tao du lieu test
//			HAL_Delay(6000);
//			turnDirection(120, -1800);
//					HAL_Delay(6000);
//			turnDirection(80, -1800);
//					HAL_Delay(6000);
//			turnDirection(120, 1800);
//					HAL_Delay(6000);
//			turnDirection(80, 1800);
//					HAL_Delay(6000);
//			turnDirection(160, -1800);
//					HAL_Delay(6000);
//			turnDirection(160, 1800);
//					HAL_Delay(6000);			
//			turnDirection(120, -1800);
//					HAL_Delay(6000);
//			turnDirection(80, 1800);
//					HAL_Delay(6000);
//			turnDirection(80,1800);
//					HAL_Delay(6000);
//	
		HAL_Delay(500);
//		send_motor1(11, 135, 254, 1);
//		send_motor1(22, 135, 254, 1);
		send_motor1(33, -90, 254, 1);
		send_motor1(44, -90, 254, 1);
    while (1) 
		{ 
//ccccx
//			run_calib_sequence_machine();
//			calib_gocrobot();
			//	test_leo(1);
		//	z3_test(2);
//			test_run_z3(1,1);
//				taylaygiao_i;
////			 z1_test_run();
//			test_leo();,****
//		
//			z3_test();
//			CUM_DAY_DUOI_RA;
//			HAL_Delay(500);
//			CUM_DAY_DUOI_VAO;
//			HAL_Delay(500);n
//				leodoc();
//			run_to_pos();
				all_zone();
//			z3_test(2);
////			run_zone_2_v1(san);
				error_xla = _c;
				
				
//			robotLock_Position(-error_xla*2, 0, 80, 30, 3.7f, 0.2f, 0.3, 5);
//			UART_Handler();
	//		leodoc();
		//	all_zone();
//			doc_en_all();
//			send_motor2(55, 200`, 100);
//			
//				if(ps_2 == 32){
//					GAP_DUOI_GAP;
//					}
//				if(ps_2 == 16){
//					GAP_DUOI_NHA;
//				}
//				gap_phoi1();
//				else if(ps_1 == 4){
//					runDirection(90,2700);
//				}
//				else if(ps_1 == 1){
//					runDirection(90,0);
//				}
//				else if(ps_1 == 2){
//					runDirection(90,1800);
//				}
//				else{
//					robotStop(7);
//				}
//			test1_fsm();
//			auto_run_block22();	
//			xuong_bac();
//				all_zone();
////			tha_phoi1();
				distanceSick(&_X_POS_sick);distanceSick(&_Y_POS_sick);distanceSick(&_F_POS_sick);distanceSick(&_R_POS_sick);
//			run_test_z1_fsm();
		//x	run_zone_2_v1(2);
//	1//			calib_pos_in_meihua(-error_x, 320 - distanceSick(&_F_POS_sick));
//			leo_bac();
//			xuong_bac();

	test_debug_wifi[0] =distanceSick(&_F_POS_sick);
	test_debug_wifi[1] = distanceSick(&_R_POS_sick);
	 test_debug_wifi[2] = distanceSick(&_X_POS_sick);
	 test_debug_wifi[3] =  _robotStateAngle;
	 test_debug_wifi[4] = allzone;
	 test_debug_wifi[5] = san;
	 send_data_debug(test_debug_wifi , 6 );

    }
}




void _Error_Handler(char *file, int line)
{
  while(1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t* file, uint32_t line)
{ 
}
#endif /* USE_FULL_ASSERT */

