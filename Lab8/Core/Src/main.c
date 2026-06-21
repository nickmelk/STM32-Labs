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
#include <stdio.h>
#include "fonts.h"
#include "ili9341_dma.h"
#include "mpu6050.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SCR_W ILI9341_WIDTH
#define SCR_H ILI9341_HEIGHT
#define TOP_H 24
#define BOTTOM_H 48
#define MAIN_Y (TOP_H)
#define MAIN_H (SCR_H - TOP_H - BOTTOM_H)
#define MAIN_Y0 (MAIN_Y)
#define MAIN_Y1 (MAIN_Y + MAIN_H - 1)
#define CX (SCR_W / 2)
#define CY (MAIN_Y + MAIN_H / 2)
#define HORIZON_THICK 5
#define PLANE_THICK 4
#define ROW_SET565(rowp, x, col) do \
								 { \
								 	 (rowp)[2*(x) + 0] = (uint8_t)((col) >> 8); \
								 	 (rowp)[2*(x) + 1] = (uint8_t)((col) & 0xFF); \
								 } while (0)
#define PITCH_WARNING 15
#define PITCH_CRITICAL 30
#define ROLL_WARNING 30
#define ROLL_CRITICAL 60
#define TRIANGLE_X1 ILI9341_WIDTH - 51
#define TRIANGLE_X2 ILI9341_WIDTH - 5
#define TRIANGLE_X3 (TRIANGLE_X1+TRIANGLE_X2) / 2
#define TRIANGLE_Y 27
#define TRIANGLE_H 65
#define EXL_MARK_X ILI9341_WIDTH - 36
#define EXL_MARK_Y 40

static const uint16_t COL_DARK = ILI9341_COLOR565(0x0A, 0x0A, 0x0C);
static const uint16_t COL_SKY = ILI9341_COLOR565(0x80, 0xC0, 0xFF);
static const uint16_t COL_GROUND = ILI9341_COLOR565(0x3F, 0x2A, 0x0F);
static const uint16_t COL_HORIZON = ILI9341_COLOR565(0xFF, 0xFF, 0x80);
static const uint16_t COL_PLANE = ILI9341_COLOR565(0xFF, 0xFF, 0x00);
static const uint16_t COL_TICK = ILI9341_COLOR565(0xC0, 0xC0, 0xC0);

const char *pitch_text = 0;
const char *roll_text = 0;

uint16_t text_pitch_color = ILI9341_WHITE;
uint16_t text_roll_color = ILI9341_WHITE;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_tx;

/* USER CODE BEGIN PV */
MPU6050_t MPU6050;
static float g_yaw_deg = 0.0f;
static uint32_t g_yaw_last_ms = 0;
static int16_t g_yaw_offset_deg = 0;
static int8_t g_yaw_dir_sign = -1;
static uint8_t g_yaw_show_signed_delta = 1;
static int16_t g_heading_ref_deg = 0;
static uint8_t g_heading_ref_set = 0;
static uint8_t g_swap_roll_pitch = 1;
static int8_t g_roll_sign = -1;
static int8_t g_pitch_sign = -1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
static void UI_DrawStatic(void);
static void UI_UpdateValues(const MPU6050_t *m);
static void Yaw_UpdateFromGyroZ(const MPU6050_t *m);
static void UI_DrawStatic(void);
static void UI_UpdateValues(const MPU6050_t *m);
static void Yaw_UpdateFromGyroZ(const MPU6050_t *m);
static void fmt_heading3(char *out, size_t out_sz, int heading_0_359);
static uint16_t center_x_for_text(const char *s, FontDef f);
static void draw_horizon(float pitch_deg, float roll_deg);
static void overlay_aircraft_row(uint8_t *rowp, int ys);
static void overlay_roll_scale_row(uint8_t *rowp, int ys, float roll_disp_deg);
static void map_pitch_roll(float pitch_in, float roll_in, float *pitch_out, float *roll_out);
static int16_t norm360_i16(int16_t a);
static int16_t wrap180_i16(int16_t a);
static void fmt_yaw_signed(char *out, size_t out_sz, int16_t yaw_deg);
static void FillTriangle(int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t x2, int32_t y2, uint16_t color);
static void draw_critical_sign(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  ILI9341_Init();
  ILI9341_FillScreen(ILI9341_BLACK);

  uint8_t r = MPU6050_Init(&hi2c2);
  if (r != 0)
  {
	  ILI9341_WriteString(10, 90, "MPU6050: FAIL", Font_11x18, ILI9341_RED, ILI9341_BLACK);
	  while (1)
	  {
		  HAL_Delay(1000);
	  }
  }

  UI_DrawStatic();
  g_yaw_deg = 0.0;
  g_yaw_last_ms = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	MPU6050_Read_All(&hi2c2, &MPU6050);
	UI_UpdateValues(&MPU6050);
	HAL_Delay(30);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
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
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_SET);

  /*Configure GPIO pins : PA2 PA3 PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void UI_DrawStatic(void)
{
	ILI9341_FillScreen(COL_DARK);
	ILI9341_FillRectangle(0, 0, SCR_W, TOP_H, COL_DARK);
	ILI9341_FillRectangle(0, SCR_H - BOTTOM_H, SCR_W, BOTTOM_H, COL_DARK);
}

static void UI_UpdateValues(const MPU6050_t *m)
{
	float roll_raw = m->KalmanAngleX;
	float pitch_raw = m->KalmanAngleY;
	float roll_deg, pitch_deg;

	map_pitch_roll(pitch_raw, roll_raw, &pitch_deg, &roll_deg);
	Yaw_UpdateFromGyroZ(m);

	int16_t heading_abs = (int16_t)(g_yaw_deg + (g_yaw_deg >= 0 ? 0.5f : -0.5f));
	heading_abs = norm360_i16((int16_t)(heading_abs + g_yaw_offset_deg));

	if (!g_heading_ref_set)
	{
		g_heading_ref_deg = heading_abs;
		g_heading_ref_set = 1;
	}

	char hdg[12];

	if (g_yaw_show_signed_delta)
	{
		int16_t yaw_delta = wrap180_i16((int16_t)(heading_abs - g_heading_ref_deg));
		fmt_yaw_signed(hdg, sizeof(hdg), yaw_delta);
	}
	else
	{
		fmt_heading3(hdg, sizeof(hdg), heading_abs);
	}

	uint16_t xh = center_x_for_text(hdg, Font_11x18);
	ILI9341_WriteString(xh, 3, hdg, Font_11x18, ILI9341_WHITE, COL_DARK);

	draw_horizon(pitch_deg, roll_deg);

	int pitch_int = (int)(pitch_deg + (pitch_deg >= 0 ? 0.5f : -0.5f));
	int roll_int = (int)(roll_deg + (roll_deg >= 0 ? 0.5f : -0.5f));
	char line[32];

	if (abs(pitch_int) >= PITCH_CRITICAL)
	{
		text_pitch_color = ILI9341_RED;
		pitch_text = "PITCH (CRITICAL)";
		draw_critical_sign();
	}
	else if (abs(pitch_int) >= PITCH_WARNING)
	{
		text_pitch_color = ILI9341_YELLOW;
		pitch_text = "PITCH (WARNING)";
	}
	else
	{
		text_pitch_color = ILI9341_WHITE;
		pitch_text = "PITCH (NORMAL)";
	}

	if (abs(roll_int) >= ROLL_CRITICAL)
	{
		text_roll_color = ILI9341_RED;
		roll_text = "ROLL (CRITICAL)";
		draw_critical_sign();
	}
	else if (abs(roll_int) >= ROLL_WARNING)
	{
		text_roll_color = ILI9341_YELLOW;
		roll_text = "ROLL (WARNING)";
	}
	else
	{
		text_roll_color = ILI9341_WHITE;
		roll_text = "ROLL (NORMAL)";
	}

	ILI9341_FillRectangle(0, SCR_H - BOTTOM_H, SCR_W, BOTTOM_H, COL_DARK);
	ILI9341_WriteString(10, SCR_H - BOTTOM_H + 4, pitch_text, Font_7x10, text_pitch_color, COL_DARK);
	(void)snprintf(line, sizeof(line), "%+3d deg ", pitch_int);
	ILI9341_WriteString(10, SCR_H - BOTTOM_H + 18, line, Font_11x18, text_pitch_color, COL_DARK);
	ILI9341_WriteString(210, SCR_H - BOTTOM_H + 4, roll_text, Font_7x10, text_roll_color, COL_DARK);
	(void)snprintf(line, sizeof(line), "%+3d deg ", roll_int);
	ILI9341_WriteString(210, SCR_H - BOTTOM_H + 18, line, Font_11x18, text_roll_color, COL_DARK);
}

static void Yaw_UpdateFromGyroZ(const MPU6050_t *m)
{
	uint32_t now = HAL_GetTick();

	if (g_yaw_last_ms == 0)
	{
		g_yaw_last_ms = now;
		return;
	}

	float dt = (float)(now - g_yaw_last_ms) / 1000.0f;
	g_yaw_last_ms = now;
	g_yaw_deg += (float)g_yaw_dir_sign * m->Gz * dt;

	while (g_yaw_deg >= 360.0f)
	{
		g_yaw_deg -= 360.0f;
	}
	while (g_yaw_deg < 0.0f)
	{
		g_yaw_deg += 360.0f;
	}
}

static void fmt_heading3(char *out, size_t out_sz, int heading_0_359)
{
	if (heading_0_359 < 0)
	{
		heading_0_359 = 0;
	}
	if (heading_0_359 > 359)
	{
		heading_0_359 = 359;
	}
	(void)snprintf(out, out_sz, "%03d", heading_0_359);
}

static uint16_t center_x_for_text(const char *s, FontDef f)
{
	uint16_t w = (uint16_t)(strlen(s) * f.width);

	if (w >= SCR_W)
	{
		return 0;
	}
	return (uint16_t)((SCR_W - w) / 2);
}

static void overlay_aircraft_row(uint8_t *rowp, int ys)
{
	const int wing = 96;
	const int vlen = 46;
	const int t = PLANE_THICK;
	const int t0 = (t - 1) / 2;
	const int t1 = t / 2;
	const int yv0 = CY - vlen/2;
	const int yv1 = CY + vlen/2;
	const int yh0 = CY - t0;
	const int yh1 = CY + t1;
	const int xv0 = CX - t0;
	const int xv1 = CX + t1;
	const int xw0 = CX - wing/2;
	const int xw1 = CX + wing/2;

	if (ys >= yv0 && ys <= yv1)
	{
		int xa = xv0, xb = xv1;
		if (xa < 0)
		{
			xa = 0;
		}
		if (xb > (int)SCR_W - 1)
		{
			xb = (int)SCR_W - 1;
		}
		for (int x = xa; x <= xb; x++)
		{
			ROW_SET565(rowp, x, COL_PLANE);
		}
	 }

	 if (ys >= yh0 && ys <= yh1)
	 {
		 int xa = xw0, xb = xw1;
		 if (xa < 0)
		 {
			 xa = 0;
		 }
		 if (xb > (int)SCR_W - 1)
		 {
			 xb = (int)SCR_W - 1;
		 }
		 for (int x = xa; x <= xb; x++)
		 {
			 ROW_SET565(rowp, x, COL_PLANE);
		 }
	 }
}

static void overlay_roll_scale_row(uint8_t *rowp, int ys, float roll_disp_deg)
{
	const int W = 220;
	const int H = 24;
	const int scale_y0 = MAIN_Y1 - H + 1;
	const int scale_y1 = MAIN_Y1;
	const int x0 = CX - W/2;
	const int x1 = x0 + W - 1;
	const float max_ang = 60.0f;

	if (ys < scale_y0 || ys > scale_y1)
	{
		return;
	}
	if (roll_disp_deg > 60.0f)
	{
		roll_disp_deg = 60.0f;
	}
	if (roll_disp_deg < -60.0f)
	{
		roll_disp_deg = -60.0f;
	}

	const int base_y = scale_y0 + (H/2);

	if (ys == base_y || ys == base_y + 1)
	{
		int xa = x0, xb = x1;
		if (xa < 0)
		{
			xa = 0;
		}
		if (xb > (int)SCR_W - 1)
		{
			xb = (int)SCR_W - 1;
		}
		for (int x = xa; x <= xb; x++)
		{
			ROW_SET565(rowp, x, COL_TICK);
		}
	}

	const int angles[7] = {-60, -45, -30, 0, 30, 45, 60};

	for (int i = 0; i < 7; i++)
	{
		int a = angles[i];
		int xt = CX + (int)((float)a * (float)(W/2) / max_ang);
		int th = (a == 0) ? 10 : 6;
		int y0t = base_y - th;
		int y1t = base_y - 1;

		if (ys >= y0t && ys <= y1t)
		{
			for (int x = xt - 1; x <= xt + 1; x++)
			{
				if (x >= 0 && x < (int)SCR_W)
				{
					ROW_SET565(rowp, x, COL_TICK);
				}
			}
		}
	 }

	 int xp = CX + (int)(roll_disp_deg * (float)(W/2) / max_ang);
	 int y0p = base_y - 12;
	 int y1p = base_y - 2;

	 if (ys >= y0p && ys <= y1p)
	 {
		 for (int x = xp - 2; x <= xp + 2; x++)
		 {
			 if (x >= 0 && x < (int)SCR_W)
			 {
				 ROW_SET565(rowp, x, COL_PLANE);
			 }
		 }
	 }
}


static void draw_horizon(float pitch_deg, float roll_deg)
{
	enum { BLOCK_ROWS = 16 };
	static uint8_t blkbuf[SCR_W * 2 * BLOCK_ROWS];
	const uint8_t sky_hi = (uint8_t)(COL_SKY >> 8);
	const uint8_t sky_lo = (uint8_t)(COL_SKY & 0xFF);
	const uint8_t gr_hi = (uint8_t)(COL_GROUND >> 8);
	const uint8_t gr_lo = (uint8_t)(COL_GROUND & 0xFF);
	const uint8_t hz_hi = (uint8_t)(COL_HORIZON >> 8);
	const uint8_t hz_lo = (uint8_t)(COL_HORIZON & 0xFF);

	float pitch_air = pitch_deg;
	float roll_air = roll_deg;

	if (roll_air > 90.0f)
	{
		roll_air = 90.0f;
	}
	if (roll_air < -90.0f)
	{
		roll_air = -90.0f;
	}
	if (pitch_air > 90.0f)
	{
		pitch_air = 90.0f;
	}
	if (pitch_air < -90.0f)
	{
		pitch_air = -90.0f;
	}

	float pitch_geom = -pitch_air;
	float roll_geom = -roll_air;
	float px_per_deg = (float)(MAIN_H / 2) / 90.0f;
	float y0 = (float)CY - pitch_geom * px_per_deg;
	float roll_rad = roll_geom * 0.01745329252f;
	float k = tanf(roll_rad);

	ILI9341_BeginWrite(0, MAIN_Y0, SCR_W, MAIN_H);

	int y = MAIN_Y0;

	if (fabsf(k) < 0.01f)
	{
		int yh = (int)(y0 + (y0 >= 0 ? 0.5f : -0.5f));
		int yb0 = yh - (HORIZON_THICK / 2);
		int yb1 = yb0 + (HORIZON_THICK - 1);

		while (y <= MAIN_Y1)
		{
			int rows = MAIN_Y1 - y + 1;
			if (rows > BLOCK_ROWS)
			{
				rows = BLOCK_ROWS;
			}
			for (int r = 0; r < rows; r++)
			{
				int yy = y + r;
				uint8_t *rowp = &blkbuf[r * (SCR_W * 2)];
				uint8_t hi, lo;

				if (yy >= yb0 && yy <= yb1)
				{
					hi = hz_hi;
					lo = hz_lo;
				}
				else if (yy >= yh)
				{
					hi = gr_hi;
					lo = gr_lo;
				}
				else
				{
					hi = sky_hi;
					lo = sky_lo;
				}

				for (int x = 0; x < (int)SCR_W; x++)
				{
					rowp[2 * x + 0] = hi;
					rowp[2 * x + 1] = lo;
				}

				overlay_roll_scale_row(rowp, yy, roll_air);
				overlay_aircraft_row(rowp, yy);
			}

			ILI9341_PushPixels(blkbuf, (uint32_t)(rows * (SCR_W * 2)));
			y += rows;
		}

		ILI9341_EndWrite();
		return;
	}

	float invk = 1.0f / k;
	float xf = (float)CX + ((float)MAIN_Y0 - y0) * invk;

	while (y <= MAIN_Y1)
	{
		int rows = MAIN_Y1 - y + 1;
		if (rows > BLOCK_ROWS)
		{
			rows = BLOCK_ROWS;
		}
		for (int r = 0; r < rows; r++)
		{
			int yy = y + r;
			uint8_t *rowp = &blkbuf[r * (SCR_W * 2)];

			for (int x = 0; x < (int)SCR_W; x++)
			{
				rowp[2 * x + 0] = sky_hi;
				rowp[2 * x + 1] = sky_lo;
			}

			int xb = (int)(xf + (xf >= 0 ? 0.5f : -0.5f));
			xf += invk;
			int gx0, gx1;

			if (k > 0.0f)
			{
				gx0 = 0;
				gx1 = xb - 1;
			}
			else
			{
				gx0 = xb;
				gx1 = (int)SCR_W - 1;
			}

			if (gx0 < 0)
			{
				gx0 = 0;
			}
			if (gx1 > (int)SCR_W - 1)
			{
				gx1 = (int)SCR_W - 1;
			}
			if (gx0 <= gx1)
			{
				for (int x = gx0; x <= gx1; x++)
				{
					rowp[2 * x + 0] = gr_hi;
					rowp[2 * x + 1] = gr_lo;
				}
			}

			int xh0 = xb - (HORIZON_THICK / 2);
			int xh1 = xb + (HORIZON_THICK / 2);

			if (xh0 < 0)
			{
				xh0 = 0;
			}
			if (xh1 > (int)SCR_W - 1)
			{
				xh1 = (int)SCR_W - 1;
			}
			if (xh0 <= xh1)
			{
				for (int x = xh0; x <= xh1; x++)
				{
					rowp[2 * x + 0] = hz_hi;
					rowp[2 * x + 1] = hz_lo;
				}
			}

			overlay_roll_scale_row(rowp, yy, roll_air);
			overlay_aircraft_row(rowp, yy);
		}

		ILI9341_PushPixels(blkbuf, (uint32_t)(rows * (SCR_W * 2)));
		y += rows;
	}

	ILI9341_EndWrite();
}

static void map_pitch_roll(float pitch_in, float roll_in, float *pitch_out, float *roll_out)
{
	float p = pitch_in;
	float r = roll_in;

	if (g_swap_roll_pitch)
	{
		float tmp = p;
		p = r;
		r = tmp;
	}

	*pitch_out = (float)g_pitch_sign * p;
	*roll_out = (float)g_roll_sign * r;
}

static int16_t norm360_i16(int16_t a)
{
	while (a >= 360)
	{
		a -= 360;
	}
	while (a < 0)
	{
		a += 360;
	}
	return a;
}

static int16_t wrap180_i16(int16_t a)
{
	while (a > 180)
	{
		a -= 360;
	}
	while (a < -180)
	{
		a += 360;
	}
	return a;
}

static void fmt_yaw_signed(char *out, size_t out_sz, int16_t yaw_deg)
{
	if (yaw_deg > 180)
	{
		yaw_deg = 180;
	}
	if (yaw_deg < -180)
	{
		yaw_deg = -180;
	}
	(void)snprintf(out, out_sz, "%+4d", (int)yaw_deg);
}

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

static void draw_critical_sign(void)
{
	FillTriangle(TRIANGLE_X1, TRIANGLE_H, TRIANGLE_X2, TRIANGLE_H, TRIANGLE_X3, TRIANGLE_Y, ILI9341_RED);
	ILI9341_WriteString(EXL_MARK_X, EXL_MARK_Y, "!", Font_16x26, ILI9341_WHITE, ILI9341_RED);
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
