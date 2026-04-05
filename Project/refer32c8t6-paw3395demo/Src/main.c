/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "PAW3395.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
uint8_t motion_burst_data[12] = {0};
int32_t X_Speed = 0, Y_Speed = 0;
ASCII_int x_int,y_int;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void hex_to_int(ASCII_int* a, int32_t x)
{
	uint8_t i = 0;
	uint8_t* b = a->a; 
	a->count = 0;
	*b = '0';
	if(x < 0)
	{
		*b = '-';
		x = -x; // Using unary minus instead of *= -1
		a->count++;
	}
	
	// Support up to 10 digits for 32-bit integer (max 2,147,483,647)
	// We'll use a temporary buffer to store digits and then copy to a->a
	// But to keep it simple and fit in existing structure (assuming a->a is large enough)
	// The original code was hardcoded for 5 digits (16-bit short max 32767).
	// Let's rewrite this to be more generic.
	
	uint8_t temp[12];
	int idx = 0;
	
	if (x == 0) {
	    if (a->count == 0) { // No sign
            b++;
            *b = '0';
            a->count = 1;
            a->first = b;
            return;
	    }
	}

    int32_t temp_x = x;
    while (temp_x > 0) {
        temp[idx++] = (temp_x % 10) + '0';
        temp_x /= 10;
    }
    
    // If x was 0 and we had a sign? Should not happen if x < 0 check works.
    // Wait, if x was 0, the loop above doesn't run.
    if (x == 0) {
         temp[idx++] = '0';
    }

    // Copy reversed
    for (int j = 0; j < idx; j++) {
        b++;
        *b = temp[idx - 1 - j];
    }
    a->count += idx;
    
    // Set first pointer. If negative, first points to '-'.
    a->first = a->a;
    // Null terminate
    *(b + 1) = '\0';
}
/***********************************************************
*���ܣ���λ������ת�Ƶ���ʾר�������У�Ŀǰ���Ҷ���
************************************************************/
void Display(uint8_t* display,uint8_t size,uint8_t* first,uint8_t count)
{
	uint8_t i,j;
	if(count > size)
		return;
	for(i = 0; i < (size - count - 1);i++)
	{
			display[i] = ' ';
	}
	for(j = 0;j < count;j++)
	{
			display[i + j] = first[j];
	}
}

void Display_Distance(void)
{
	// Check Motion bit (Bit 7 of Motion register at index 0)
	// Only update if motion is detected
	if (motion_burst_data[0] & 0x80)
	{
		int16_t delta_x = (int16_t)(motion_burst_data[2] | (motion_burst_data[3] << 8));
		int16_t delta_y = (int16_t)(motion_burst_data[4] | (motion_burst_data[5] << 8));
		
		X_Speed += delta_x;
		Y_Speed += delta_y;
		
		hex_to_int(&x_int,X_Speed);
		uint8_t  Screen[8]; // Max 7 chars fit on screen from x=72
		// Initialize with spaces to avoid garbage if Display() returns early
		for(int k=0; k<7; k++) Screen[k] = ' ';
		Screen[7] = '\0';
		
		// If count > 7, we might have display issues, but Display function handles it by returning early
		// Let's cap count to 7 in Display call if needed, or rely on Display check
		Display(Screen,7,x_int.first,x_int.count);
		OLED_ShowString(72,0,Screen,16);
		
		hex_to_int(&y_int,Y_Speed);
		Display(Screen,7,y_int.first,y_int.count);
		OLED_ShowString(72,3,Screen,16);
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
  

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
		__HAL_SPI_ENABLE(&hspi1);
	delay_init(72); //	��ȷ��ʱ��ʼ��
	OLED_Init();			//��ʼ��OLED  
	OLED_Clear(); 
//	OLED_ShowCHinese(0,0,0);//��
	OLED_ShowChar(4,0,'X',16);
	OLED_ShowCHinese(18,0,1);//��
	OLED_ShowCHinese(36,0,2);//԰
	OLED_ShowCHinese(54,0,3);//��
	
	OLED_ShowChar(4,3,'Y',16);
	OLED_ShowCHinese(18,3,1);//��
	OLED_ShowCHinese(36,3,2);//԰
	OLED_ShowCHinese(54,3,3);//��
//	OLED_ShowCHinese(72,0,4);//��
//	OLED_ShowCHinese(90,0,5);//��
//	OLED_ShowCHinese(108,0,6);//��
//	OLED_ShowString(6,3,"0.96' OLED TEST",16);
//	OLED_ShowNum(103,6,11,3,16);//��ʾASCII�ַ�����ֵ
	if (Power_up_sequence())
	{
		OLED_ShowString(0, 6, (uint8_t*)"Init OK  ", 16);
	}
	else
	{
		OLED_ShowString(0, 6, (uint8_t*)"Init Fail", 16);
	}
	LED1_ON;
	LED2_OFF;
	LED3_ON;
	LED4_OFF;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		Motion_Burst(motion_burst_data);//��ȡPAW3395��������X��Y�ٶ�
		Display_Distance();
//		HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin); // LED Heartbeat
//		delay_ms(100);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
