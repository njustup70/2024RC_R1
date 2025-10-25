#include "arm.h"
//#include "stm32f4xx_hal_uart.h"
#include "usart.h"
#include "stm32f4xx_hal_dma.h"
#include "control.h"
uint8_t recieveflag=1;
uint8_t RecieveData[15];
uint8_t SendData[15];
 __IO uint8_t ArmFlag=0;
Coordinate_u CoordinateXU;
Coordinate_u CoordinateYU;

void TransSenData(int recieve, int complete)
{
uint8_t CCRsum=0;
	SendData[0]=0xff;
	SendData[14]=0xee;
	if(recieve==1)
	{
		SendData[1]='O';
		SendData[2]='K';
	}
	else if(recieve==-1)
	{
		SendData[1]='E';
		SendData[2]='r';
//		SendData[1]='r';
//		SendData[2]='o';
	}
	else
	{
				SendData[1]=0;
		SendData[2]=0;
	}
	if(complete==1)
	{
		SendData[3]='O';
		SendData[4]='K';
	}
	else if(complete==-1)
	{
		SendData[3]='E';
		SendData[4]='r';
//		SendData[1]='r';
//		SendData[2]='o';
	}
		else
	{
				SendData[3]=0;
		SendData[4]=0;
	}
       for (int i=1; i < 13; i++)
       {
         CCRsum += SendData[i];
       }
			 SendData[13]=CCRsum;
HAL_UART_Transmit(&huart7,SendData,15,0xff);
}
void USER_UART_IRQHandler(UART_HandleTypeDef *huart)
{
    if(huart->Instance == UART7)                                 
    {
        if(RESET !=__HAL_UART_GET_FLAG(&huart7,UART_FLAG_IDLE)) 
        {
            __HAL_UART_CLEAR_IDLEFLAG(&huart7);                     
            USAR_UART_IDLECallback(huart);                          
        }
    }
}                                                  
void USAR_UART_IDLECallback(UART_HandleTypeDef *huart)
{
	// ֹͣ����DMA����
    HAL_UART_DMAStop(&huart7);  
                                                       
    // ������յ������ݳ���
    uint8_t data_length  = 30 - __HAL_DMA_GET_COUNTER(&hdma_uart7_rx);   
    
	// ���Ժ����������յ������ݴ�ӡ��ȥ
//    HAL_UART_Transmit(&huart7,RecieveData,data_length,30);                     
    
	  if (RecieveData[0] == 0xff && RecieveData[14] == 0xee)
     {
       uint8_t CCRsum=0;
//			 HAL_UART_Transmit(&huart7,&RecieveData[14],1,0xff);
       for (int i=1; i < 13; i++)
       {
         CCRsum += RecieveData[i];
       }
       if (CCRsum == RecieveData[13])
       {
//				 HAL_UART_Transmit(&huart7,&RecieveData[0],1,0xff);
         CoordinateXU.bytes[0] = RecieveData[1];
         CoordinateXU.bytes[1] = RecieveData[2];
         CoordinateXU.bytes[2] = RecieveData[3];
         CoordinateXU.bytes[3] = RecieveData[4];
         CoordinateYU.bytes[0] = RecieveData[5];
         CoordinateYU.bytes[1] = RecieveData[6];
         CoordinateYU.bytes[2] = RecieveData[7];
         CoordinateYU.bytes[3] = RecieveData[8];
//         M2006TargetPos=RecieveData[9]|(RecieveData[10]<<8)|(RecieveData[11]<<16)|(RecieveData[12]<<24);
 				ArmFlag = 1;
				   TransSenData(1,0);
// 				recieveflag=1;
       }
// 			else
// 			{
// 				recieveflag=0;
// 			}
// 			HAL_UART_Transmit(&huart7, &recieveflag, 1,0xff);
     }
	// ������ջ�����
    memset(RecieveData,0,data_length);                                            
    data_length = 0;
    
//		 	__HAL_UART_ENABLE_IT(&huart7, UART_IT_IDLE);
    // ������ʼDMA���� ÿ��255�ֽ�����
    HAL_UART_Receive_DMA(&huart7, (uint8_t*)RecieveData, 30);                    
}

//   for (int i = 0; i < 15; i++)
//   {
//     if (RecieveData[i] == 0xff && RecieveData[i + 14] == 0xee)
//     {
//       uint8_t CCRsum;
//       for (i+1; i < i + 14; i++)
//       {
//         CCRsum += RecieveData[i];
//       }
//       if (CCRsum == RecieveData[i + 13])
//       {
//         CoordinateXU.bytes[0] = RecieveData[i + 1];
//         CoordinateXU.bytes[1] = RecieveData[i + 2];
//         CoordinateXU.bytes[2] = RecieveData[i + 3];
//         CoordinateXU.bytes[3] = RecieveData[i + 4];
//         CoordinateYU.bytes[0] = RecieveData[i + 5];
//         CoordinateYU.bytes[1] = RecieveData[i + 6];
//         CoordinateYU.bytes[2] = RecieveData[i + 7];
//         CoordinateYU.bytes[3] = RecieveData[i + 8];
//         M2006TargetPos=RecieveData[i+9]+(RecieveData[i+10]<<8)+(RecieveData[i+11]<<16)+(RecieveData[i+12]<<24);
// 				ArmFlag = 1;
// 				recieveflag=1;
//       }
// 			else
// 			{
// 				recieveflag=0;
// 			}
// 			HAL_UART_Transmit(&huart7, &recieveflag, 1,0xff);
//     }
//   }
// HAL_UART_Receive_IT(&huart7, &RecieveData[i], 15);