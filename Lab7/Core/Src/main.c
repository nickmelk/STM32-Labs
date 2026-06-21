/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ili9341.h"
#include "fonts.h"
#include <string.h>
#include "ili9341_touch.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BTN_MARGIN 2u
#define BTN_PAD_X 6u
#define BTN_PAD_Y 4u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
static uint8_t g_prev_pressed = 0;

static const char g_circle_btn_label[] = "Circle";
static const char g_triangle_btn_label[] = "Triangle";
static const char g_square_btn_label[] = "Square";
static const char g_time_btn_label[] = "Time";
static const char g_clear_btn_label[] = "Clear";

static uint16_t g_circle_btn_x = 0, g_circle_btn_y = 0, g_circle_btn_w = 0, g_circle_btn_h = 0;
static uint16_t g_triangle_btn_x = 0, g_triangle_btn_y = 0, g_triangle_btn_w = 0, g_triangle_btn_h = 0;
static uint16_t g_square_btn_x = 0, g_square_btn_y = 0, g_square_btn_w = 0, g_square_btn_h = 0;
static uint16_t g_time_btn_x = 0, g_time_btn_y = 0, g_time_btn_w = 0, g_time_btn_h = 0;
static uint16_t g_clear_btn_x = 0, g_clear_btn_y = 0, g_clear_btn_w = 0, g_clear_btn_h = 0;

static uint16_t g_circle_btn_text_x = 0, g_circle_btn_text_y = 0;
static uint16_t g_triangle_btn_text_x = 0, g_triangle_btn_text_y = 0;
static uint16_t g_square_btn_text_x = 0, g_square_btn_text_y = 0;
static uint16_t g_time_btn_text_x = 0, g_time_btn_text_y = 0;
static uint16_t g_clear_btn_text_x = 0, g_clear_btn_text_y = 0;

RTC_TimeTypeDef sTime;
char Time[16] = {0};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_RTC_Init(void);
/* USER CODE BEGIN PFP */
static void FillCircle(int32_t x0, int32_t y0, int32_t r, uint16_t color);
static void FillTriangle(int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t x2, int32_t y2, uint16_t color);
static void App_DrawButtons(void);
static uint8_t App_PointInCircleButton(uint16_t x, uint16_t y);
static uint8_t App_PointInTriangleButton(uint16_t x, uint16_t y);
static uint8_t App_PointInSquareButton(uint16_t x, uint16_t y);
static uint8_t App_PointInTimeButton(uint16_t x, uint16_t y);
static uint8_t App_PointInClearButton(uint16_t x, uint16_t y);
static void App_DrawCircle(void);
static void App_DrawTriangle(void);
static void App_DrawSquare(void);
static void App_ShowTime(void);
static void App_Clear(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void setTime(uint8_t hour,uint8_t min,uint8_t sec, uint32_t format)
{
	sTime.Hours = hour;
	sTime.Minutes = min;
	sTime.Seconds = sec;
	if (HAL_RTC_SetTime(&hrtc, &sTime, format) != HAL_OK)
	{
		Error_Handler();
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
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

  HAL_RTC_WaitForSynchro(&hrtc);
  setTime(0x11, 0x15, 0x00, FORMAT_BCD);

  ILI9341_Init();
  ILI9341_FillScreen(ILI9341_BLACK);

  const FontDef font = Font_11x18;

  const uint16_t text_circle_w = (uint16_t)(strlen(g_circle_btn_label) * font.width);
  const uint16_t text_triangle_w = (uint16_t)(strlen(g_triangle_btn_label) * font.width);
  const uint16_t text_square_w = (uint16_t)(strlen(g_square_btn_label) * font.width);
  const uint16_t text_time_w = (uint16_t)(strlen(g_time_btn_label) * font.width);
  const uint16_t text_clear_w = (uint16_t)(strlen(g_clear_btn_label) * font.width);
  const uint16_t text_h = font.height;

  g_circle_btn_w = (uint16_t)(text_circle_w + 2u * BTN_PAD_X);
  g_circle_btn_h = (uint16_t)(text_h + 2u * BTN_PAD_Y);
  g_circle_btn_x = (uint16_t)(ILI9341_WIDTH - BTN_MARGIN - g_circle_btn_w);
  g_circle_btn_y = (uint16_t)(BTN_MARGIN);
  g_circle_btn_text_x = (uint16_t)(g_circle_btn_x + BTN_PAD_X);
  g_circle_btn_text_y = (uint16_t)(g_circle_btn_y + BTN_PAD_Y);

  g_triangle_btn_w = (uint16_t)(text_triangle_w + 2u * BTN_PAD_X);
  g_triangle_btn_h = (uint16_t)(text_h + 2u * BTN_PAD_Y);
  g_triangle_btn_x = (uint16_t)(ILI9341_WIDTH + BTN_MARGIN - g_triangle_btn_w);
  g_triangle_btn_y = (uint16_t)(g_circle_btn_y + g_circle_btn_h + BTN_MARGIN);
  g_triangle_btn_text_x = (uint16_t)(g_triangle_btn_x + BTN_PAD_X);
  g_triangle_btn_text_y = (uint16_t)(g_triangle_btn_y + BTN_PAD_Y);

  g_square_btn_w = (uint16_t)(text_square_w + 2u * BTN_PAD_X);
  g_square_btn_h = (uint16_t)(text_h + 2u * BTN_PAD_Y);
  g_square_btn_x = (uint16_t)(ILI9341_WIDTH + BTN_MARGIN - g_square_btn_w);
  g_square_btn_y = (uint16_t)(g_triangle_btn_y + g_triangle_btn_h + BTN_MARGIN);
  g_square_btn_text_x = (uint16_t)(g_square_btn_x + BTN_PAD_X);
  g_square_btn_text_y = (uint16_t)(g_square_btn_y + BTN_PAD_Y);

  g_time_btn_w = (uint16_t)(text_time_w + 2u * BTN_PAD_X);
  g_time_btn_h = (uint16_t)(text_h + 2u * BTN_PAD_Y);
  g_time_btn_x = (uint16_t)(ILI9341_WIDTH + BTN_MARGIN - g_time_btn_w);
  g_time_btn_y = (uint16_t)(g_square_btn_y + g_square_btn_h + BTN_MARGIN);
  g_time_btn_text_x = (uint16_t)(g_time_btn_x + BTN_PAD_X);
  g_time_btn_text_y = (uint16_t)(g_time_btn_y + BTN_PAD_Y);

  g_clear_btn_w = (uint16_t)(text_clear_w + 2u * BTN_PAD_X);
  g_clear_btn_h = (uint16_t)(text_h + 2u * BTN_PAD_Y);
  g_clear_btn_x = (uint16_t)(ILI9341_WIDTH + BTN_MARGIN - g_clear_btn_w);
  g_clear_btn_y = (uint16_t)(g_time_btn_y + g_time_btn_h + BTN_MARGIN);
  g_clear_btn_text_x = (uint16_t)(g_clear_btn_x + BTN_PAD_X);
  g_clear_btn_text_y = (uint16_t)(g_clear_btn_y + BTN_PAD_Y);

  App_DrawButtons();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	const uint8_t pressed = ILI9341_TouchPressed();

	if (pressed)
	{
		uint16_t x = 0, y = 0;

		if (ILI9341_TouchGetCoordinates(&x, &y))
		{
			if (App_PointInCircleButton(x, y))
			{
				App_DrawCircle();
			}
			if (App_PointInTriangleButton(x, y))
			{
				App_DrawTriangle();
			}
			if (App_PointInSquareButton(x, y))
			{
				App_DrawSquare();
			}
			if (App_PointInTimeButton(x, y))
			{
				App_ShowTime();
			}
			if (App_PointInClearButton(x, y))
			{
				App_Clear();
			}
		}
	}

	g_prev_pressed = pressed;
	HAL_Delay(5);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.AsynchPrediv = RTC_AUTO_1_SECOND;
  hrtc.Init.OutPut = RTC_OUTPUTSOURCE_ALARM;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

  /*Configure GPIO pins : PA2 PA3 PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void FillHLineClipped(int32_t x, int32_t y, int32_t w, uint16_t color)
{
	if (w <= 0)
	{
		return;
	}
	if (y < 0 || y >= (int32_t)ILI9341_HEIGHT)
	{
		return;
	}

	int32_t x0 = x;
	int32_t x1 = x + w - 1;

	if (x1 < 0 || x0 >= (int32_t)ILI9341_WIDTH)
	{
		return;
	}
	if (x0 < 0)
	{
		x0 = 0;
	}
	if (x1 >= (int32_t)ILI9341_WIDTH)
	{
		x1 = (int32_t)ILI9341_WIDTH - 1;
	}

	ILI9341_FillRectangle((uint16_t)x0, (uint16_t)y, (uint16_t)(x1 - x0 + 1), 1, color);
}

static void FillCircle(int32_t x0, int32_t y0, int32_t r, uint16_t color)
{
	if (r <= 0)
	{
		return;
	}

	int32_t x = r;
	int32_t y = 0;
	int32_t err = 1 - x;

	while (x >= y)
	{
		FillHLineClipped(x0 - x, y0 + y, 2 * x + 1, color);
		FillHLineClipped(x0 - x, y0 - y, 2 * x + 1, color);
		FillHLineClipped(x0 - y, y0 + x, 2 * y + 1, color);
		FillHLineClipped(x0 - y, y0 - x, 2 * y + 1, color);

		y++;

		if (err < 0)
		{
			err += 2 * y + 1;
		}
		else
		{
			x--;
			err += 2 * (y - x) + 1;
		}
	}
}

static void SwapI32(int32_t *a, int32_t *b)
{
	int32_t t = *a;
	*a = *b;
	*b = t;
}

static void FillTriangle(int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t x2, int32_t y2, uint16_t color)
{
	if (y0 > y1)
	{
		SwapI32(&y0, &y1);
		SwapI32(&x0, &x1);
	}
	if (y1 > y2)
	{
		SwapI32(&y1, &y2);
		SwapI32(&x1, &x2);
	}
	if (y0 > y1)
	{
		SwapI32(&y0, &y1);
		SwapI32(&x0, &x1);
	}
	if (y0 == y2)
	{
		return;
	}

	int32_t yStart = y0;
	int32_t yEnd = y2;

	if (yStart < 0)
	{
		yStart = 0;
	}
	if (yEnd >= (int32_t)ILI9341_HEIGHT)
	{
		yEnd = (int32_t)ILI9341_HEIGHT - 1;
	}
	for (int32_t y = yStart; y <= yEnd; y++)
	{
		int32_t xA;
		if (y2 != y0)
		{
			xA = x0 + (int32_t)(((int64_t)(x2 - x0) * (int64_t)(y - y0)) / (int64_t)(y2 - y0));
		}
		else
		{
			xA = x0;
		}
		int32_t xB;
		if (y < y1)
		{
			if (y1 != y0)
			{
				xB = x0 + (int32_t)(((int64_t)(x1 - x0) * (int64_t)(y - y0)) / (int64_t)(y1 - y0));
			}
			else
			{
				xB = x0;
			}
		}
		else
		{
			if (y2 != y1)
			{
				xB = x1 + (int32_t)(((int64_t)(x2 - x1) * (int64_t)(y - y1)) / (int64_t)(y2 - y1));
			}
			else
			{
				xB = x1;
			}
		}

		int32_t xMin = (xA < xB) ? xA : xB;
		int32_t xMax = (xA > xB) ? xA : xB;
		FillHLineClipped(xMin, y, (xMax - xMin + 1), color);
	}
}

static void App_DrawButtons(void)
{
	// button bases
	ILI9341_FillRectangle(
			g_circle_btn_x, g_circle_btn_y, g_circle_btn_w, g_circle_btn_h, ILI9341_WHITE
	);
	ILI9341_FillRectangle(
			g_triangle_btn_x, g_triangle_btn_y, g_triangle_btn_w, g_triangle_btn_h, ILI9341_WHITE
	);
	ILI9341_FillRectangle(
			g_square_btn_x, g_square_btn_y, g_square_btn_w, g_square_btn_h, ILI9341_WHITE
	);
	ILI9341_FillRectangle(
			g_time_btn_x, g_time_btn_y, g_time_btn_w, g_time_btn_h, ILI9341_WHITE
	);
	ILI9341_FillRectangle(
			g_clear_btn_x, g_clear_btn_y, g_clear_btn_w, g_clear_btn_h, ILI9341_WHITE
	);

	// button labels
	ILI9341_WriteString(
			g_circle_btn_text_x, g_circle_btn_text_y, g_circle_btn_label, Font_11x18, ILI9341_BLACK, ILI9341_WHITE
	);
	ILI9341_WriteString(
			g_triangle_btn_text_x, g_triangle_btn_text_y, g_triangle_btn_label, Font_11x18, ILI9341_BLACK, ILI9341_WHITE
	);
	ILI9341_WriteString(
			g_square_btn_text_x, g_square_btn_text_y, g_square_btn_label, Font_11x18, ILI9341_BLACK, ILI9341_WHITE
	);
	ILI9341_WriteString(
			g_time_btn_text_x, g_time_btn_text_y, g_time_btn_label, Font_11x18, ILI9341_BLACK, ILI9341_WHITE
	);
	ILI9341_WriteString(
			g_clear_btn_text_x, g_clear_btn_text_y, g_clear_btn_label, Font_11x18, ILI9341_BLACK, ILI9341_WHITE
	);
}

static uint8_t App_PointInCircleButton(uint16_t x, uint16_t y)
{
	return (x >= g_circle_btn_x) && (x < (uint16_t)(g_circle_btn_x + g_circle_btn_w)) &&
		   (y >= g_circle_btn_y) && (y < (uint16_t)(g_circle_btn_y + g_circle_btn_h));
}

static uint8_t App_PointInTriangleButton(uint16_t x, uint16_t y)
{
	return (x >= g_triangle_btn_x) && (x < (uint16_t)(g_triangle_btn_x + g_triangle_btn_w)) &&
		   (y >= g_triangle_btn_y) && (y < (uint16_t)(g_triangle_btn_y + g_triangle_btn_h));
}

static uint8_t App_PointInSquareButton(uint16_t x, uint16_t y)
{
	return (x >= g_square_btn_x) && (x < (uint16_t)(g_square_btn_x + g_square_btn_w)) &&
		   (y >= g_square_btn_y) && (y < (uint16_t)(g_square_btn_y + g_square_btn_h));
}

static uint8_t App_PointInTimeButton(uint16_t x, uint16_t y)
{
	return (x >= g_time_btn_x) && (x < (uint16_t)(g_time_btn_x + g_time_btn_w)) &&
		   (y >= g_time_btn_y) && (y < (uint16_t)(g_time_btn_y + g_time_btn_h));
}

static uint8_t App_PointInClearButton(uint16_t x, uint16_t y)
{
	return (x >= g_clear_btn_x) && (x < (uint16_t)(g_clear_btn_x + g_clear_btn_w)) &&
		   (y >= g_clear_btn_y) && (y < (uint16_t)(g_clear_btn_y + g_clear_btn_h));
}

static void App_DrawCircle(void)
{
	FillCircle(180, 80, 30, ILI9341_BLUE);
}


static void App_DrawTriangle(void)
{
	FillTriangle(60, 220, 180, 220, 120, 140, ILI9341_GREEN);
}

static void App_DrawSquare(void)
{
	ILI9341_FillRectangle(20, 30, 60, 60, ILI9341_RED);
}

static void App_ShowTime(void)
{
	HAL_RTC_GetTime(&hrtc, &sTime, FORMAT_BIN);
	sprintf(Time, "%02d:%02d:%02d", sTime.Hours, sTime.Minutes, sTime.Seconds);
	// possible adjust, idk
	ILI9341_WriteString(200, 200, Time, Font_11x18, ILI9341_WHITE, ILI9341_BLACK);
}

static void App_Clear(void)
{
	ILI9341_FillScreen(ILI9341_BLACK);
	App_DrawButtons();
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
