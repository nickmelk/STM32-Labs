/* vim: set ai et ts=4 sw=4: */
#include "stm32f1xx_hal.h"
#include "ili9341_dma.h"

static volatile uint8_t ili9341_dma_tx_done = 1;
static volatile uint8_t ili9341_dma_tx_err  = 0;

/* Ці колбеки викликає HAL, коли DMA-передача завершилась або сталася помилка */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &ILI9341_SPI_PORT)
    {
        ili9341_dma_tx_done = 1;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &ILI9341_SPI_PORT)
    {
        ili9341_dma_tx_err  = 1;
        ili9341_dma_tx_done = 1;
    }
}


static void ILI9341_Select() {
    HAL_GPIO_WritePin(ILI9341_CS_GPIO_Port, ILI9341_CS_Pin, GPIO_PIN_RESET);
}

void ILI9341_Unselect() {
    HAL_GPIO_WritePin(ILI9341_CS_GPIO_Port, ILI9341_CS_Pin, GPIO_PIN_SET);
}

static void ILI9341_Reset() {
    HAL_GPIO_WritePin(ILI9341_RES_GPIO_Port, ILI9341_RES_Pin, GPIO_PIN_RESET);
    HAL_Delay(5);
    HAL_GPIO_WritePin(ILI9341_RES_GPIO_Port, ILI9341_RES_Pin, GPIO_PIN_SET);
}


static HAL_StatusTypeDef ILI9341_SPI_Transmit_DMA_Blocking(uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();

    ili9341_dma_tx_done = 0;
    ili9341_dma_tx_err  = 0;

    if (HAL_SPI_Transmit_DMA(&ILI9341_SPI_PORT, buf, len) != HAL_OK)
        return HAL_ERROR;

    /* Чекаємо, доки DMA завершиться (прапорець ставить HAL_SPI_TxCpltCallback) */
    while (!ili9341_dma_tx_done)
    {
        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            (void)HAL_SPI_DMAStop(&ILI9341_SPI_PORT);
            return HAL_TIMEOUT;
        }
    }

    /* Дочекаємось, поки SPI реально “допередасть” останні біти */
    while (__HAL_SPI_GET_FLAG(&ILI9341_SPI_PORT, SPI_FLAG_BSY))
    {
        if ((HAL_GetTick() - t0) > timeout_ms)
            return HAL_TIMEOUT;
    }

    return (ili9341_dma_tx_err != 0u) ? HAL_ERROR : HAL_OK;
}



static void ILI9341_WriteCommand(uint8_t cmd) {
    HAL_GPIO_WritePin(ILI9341_DC_GPIO_Port, ILI9341_DC_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&ILI9341_SPI_PORT, &cmd, sizeof(cmd), HAL_MAX_DELAY);
}


static void ILI9341_WriteData(uint8_t* buff, size_t buff_size)
{
    HAL_GPIO_WritePin(ILI9341_DC_GPIO_Port, ILI9341_DC_Pin, GPIO_PIN_SET);

    while (buff_size > 0)
    {
        uint16_t chunk_size = (buff_size > 32768u) ? 32768u : (uint16_t)buff_size;

        /* Поріг можна підбирати; 32..128 байт — типові значення */
        if (chunk_size < 64u)
        {
            HAL_SPI_Transmit(&ILI9341_SPI_PORT, buff, chunk_size, HAL_MAX_DELAY);
        }
        else
        {
            (void)ILI9341_SPI_Transmit_DMA_Blocking(buff, chunk_size, 200u);
        }

        buff      += chunk_size;
        buff_size -= chunk_size;
    }
}



static void ILI9341_SetAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    // column address set
    ILI9341_WriteCommand(0x2A); // CASET
    {
        uint8_t data[] = { (x0 >> 8) & 0xFF, x0 & 0xFF, (x1 >> 8) & 0xFF, x1 & 0xFF };
        ILI9341_WriteData(data, sizeof(data));
    }

    // row address set
    ILI9341_WriteCommand(0x2B); // RASET
    {
        uint8_t data[] = { (y0 >> 8) & 0xFF, y0 & 0xFF, (y1 >> 8) & 0xFF, y1 & 0xFF };
        ILI9341_WriteData(data, sizeof(data));
    }

    // write to RAM
    ILI9341_WriteCommand(0x2C); // RAMWR
}

void ILI9341_Init() {
    ILI9341_Select();
    ILI9341_Reset();

    // command list is based on https://github.com/martnak/STM32-ILI9341

    // SOFTWARE RESET
    ILI9341_WriteCommand(0x01);
    HAL_Delay(1000);
        
    // POWER CONTROL A
    ILI9341_WriteCommand(0xCB);
    {
        uint8_t data[] = { 0x39, 0x2C, 0x00, 0x34, 0x02 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // POWER CONTROL B
    ILI9341_WriteCommand(0xCF);
    {
        uint8_t data[] = { 0x00, 0xC1, 0x30 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // DRIVER TIMING CONTROL A
    ILI9341_WriteCommand(0xE8);
    {
        uint8_t data[] = { 0x85, 0x00, 0x78 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // DRIVER TIMING CONTROL B
    ILI9341_WriteCommand(0xEA);
    {
        uint8_t data[] = { 0x00, 0x00 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // POWER ON SEQUENCE CONTROL
    ILI9341_WriteCommand(0xED);
    {
        uint8_t data[] = { 0x64, 0x03, 0x12, 0x81 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // PUMP RATIO CONTROL
    ILI9341_WriteCommand(0xF7);
    {
        uint8_t data[] = { 0x20 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // POWER CONTROL,VRH[5:0]
    ILI9341_WriteCommand(0xC0);
    {
        uint8_t data[] = { 0x23 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // POWER CONTROL,SAP[2:0];BT[3:0]
    ILI9341_WriteCommand(0xC1);
    {
        uint8_t data[] = { 0x10 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // VCM CONTROL
    ILI9341_WriteCommand(0xC5);
    {
        uint8_t data[] = { 0x3E, 0x28 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // VCM CONTROL 2
    ILI9341_WriteCommand(0xC7);
    {
        uint8_t data[] = { 0x86 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // MEMORY ACCESS CONTROL
    ILI9341_WriteCommand(0x36);
    {
        uint8_t data[] = { 0x48 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // PIXEL FORMAT
    ILI9341_WriteCommand(0x3A);
    {
        uint8_t data[] = { 0x55 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // FRAME RATIO CONTROL, STANDARD RGB COLOR
    ILI9341_WriteCommand(0xB1);
    {
        uint8_t data[] = { 0x00, 0x18 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // DISPLAY FUNCTION CONTROL
    ILI9341_WriteCommand(0xB6);
    {
        uint8_t data[] = { 0x08, 0x82, 0x27 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // 3GAMMA FUNCTION DISABLE
    ILI9341_WriteCommand(0xF2);
    {
        uint8_t data[] = { 0x00 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // GAMMA CURVE SELECTED
    ILI9341_WriteCommand(0x26);
    {
        uint8_t data[] = { 0x01 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // POSITIVE GAMMA CORRECTION
    ILI9341_WriteCommand(0xE0);
    {
        uint8_t data[] = { 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
                           0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00 };
        ILI9341_WriteData(data, sizeof(data));
    }

    // NEGATIVE GAMMA CORRECTION
    ILI9341_WriteCommand(0xE1);
    {
        uint8_t data[] = { 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
                           0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F };
        ILI9341_WriteData(data, sizeof(data));
    }

    // EXIT SLEEP
    ILI9341_WriteCommand(0x11);
    HAL_Delay(120);

    // TURN ON DISPLAY
    ILI9341_WriteCommand(0x29);

    // MADCTL
    ILI9341_WriteCommand(0x36);
    {
        uint8_t data[] = { ILI9341_ROTATION };
        ILI9341_WriteData(data, sizeof(data));
    }

    ILI9341_Unselect();
}

void ILI9341_DrawPixel(uint16_t x, uint16_t y, uint16_t color) {
    if((x >= ILI9341_WIDTH) || (y >= ILI9341_HEIGHT))
        return;

    ILI9341_Select();

    ILI9341_SetAddressWindow(x, y, x+1, y+1);
    uint8_t data[] = { color >> 8, color & 0xFF };
    ILI9341_WriteData(data, sizeof(data));

    ILI9341_Unselect();
}


static char ILI9341_WriteChar(uint16_t x, uint16_t y, char ch, FontDef font, uint16_t color, uint16_t bgcolor)
{
    /* Basic clipping */
    if ((x >= ILI9341_WIDTH) || (y >= ILI9341_HEIGHT))
        return 0;

    if ((x + font.width) > ILI9341_WIDTH)
        return 0;

    if ((y + font.height) > ILI9341_HEIGHT)
        return 0;

    if (ch < 32 || ch > 126)
        return 0;

    /* One-line buffer (must fit max font width you use) */
    /* For 16px width: 16*2 = 32 bytes. Keep some margin. */
    static uint8_t linebuf[64];

    uint16_t bytes_per_line = (uint16_t)(font.width * 2u);
    if (bytes_per_line > sizeof(linebuf))
    {
        /* Fallback: if someone uses a wider font than expected */
        /* You can increase linebuf size instead of fallback. */
        bytes_per_line = (uint16_t)sizeof(linebuf);
    }

    uint8_t hi_c = (uint8_t)(color >> 8);
    uint8_t lo_c = (uint8_t)(color & 0xFF);
    uint8_t hi_b = (uint8_t)(bgcolor >> 8);
    uint8_t lo_b = (uint8_t)(bgcolor & 0xFF);

    uint32_t glyph_index = (uint32_t)(ch - 32) * (uint32_t)font.height;

//    ILI9341_Select();
    ILI9341_SetAddressWindow(x, y, (uint16_t)(x + font.width - 1), (uint16_t)(y + font.height - 1));

    /* Data mode */
    HAL_GPIO_WritePin(ILI9341_DC_GPIO_Port, ILI9341_DC_Pin, GPIO_PIN_SET);

    for (uint16_t row = 0; row < font.height; row++)
    {
        uint16_t bits = font.data[glyph_index + row];

        /* Build one scanline: [MSB,LSB][MSB,LSB]... */
        for (uint16_t col = 0; col < font.width; col++)
        {
            /* ---- BIT TEST: keep it consistent with your original implementation ----
               Typical for 16-bit packed rows: test from MSB:
               if (bits & (0x8000 >> col)) pixel=fg else bg
            */
            uint8_t is_fg = (uint8_t)((bits & (uint16_t)(0x8000u >> col)) != 0u);

            uint16_t bi = (uint16_t)(col * 2u);
            if (is_fg)
            {
                linebuf[bi + 0u] = hi_c;
                linebuf[bi + 1u] = lo_c;
            }
            else
            {
                linebuf[bi + 0u] = hi_b;
                linebuf[bi + 1u] = lo_b;
            }
        }

        HAL_SPI_Transmit(&ILI9341_SPI_PORT, linebuf, (uint16_t)(font.width * 2u), HAL_MAX_DELAY);
    }

    return ch;
}


void ILI9341_WriteString(uint16_t x, uint16_t y, const char* str, FontDef font, uint16_t color, uint16_t bgcolor) {
    ILI9341_Select();

    while(*str) {
        if(x + font.width >= ILI9341_WIDTH) {
            x = 0;
            y += font.height;
            if(y + font.height >= ILI9341_HEIGHT) {
                break;
            }

            if(*str == ' ') {
                // skip spaces in the beginning of the new line
                str++;
                continue;
            }
        }

        ILI9341_WriteChar(x, y, *str, font, color, bgcolor);
        x += font.width;
        str++;
    }

    ILI9341_Unselect();
}


void ILI9341_FillRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    // clipping
    if ((x >= ILI9341_WIDTH) || (y >= ILI9341_HEIGHT)) return;
    if ((x + w - 1) >= ILI9341_WIDTH)  w = ILI9341_WIDTH  - x;
    if ((y + h - 1) >= ILI9341_HEIGHT) h = ILI9341_HEIGHT - y;

    ILI9341_Select();
    ILI9341_SetAddressWindow(x, y, x + w - 1, y + h - 1);

    HAL_GPIO_WritePin(ILI9341_DC_GPIO_Port, ILI9341_DC_Pin, GPIO_PIN_SET);

    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);

    // буфер одного рядка (максимум 320 * 2 = 640 байт)
    static uint8_t linebuf[ILI9341_WIDTH * 2];

    // заповнити перші w пікселів у буфері
    for (uint16_t i = 0; i < w; i++)
    {
        linebuf[2u * i + 0u] = hi;
        linebuf[2u * i + 1u] = lo;
    }

    // передати h рядків великими блоками
    uint32_t bytes_per_line = (uint32_t)w * 2u;

    for (uint16_t row = 0; row < h; row++)
    {
        (void)ILI9341_SPI_Transmit_DMA_Blocking(linebuf, (uint16_t)bytes_per_line, 50u);
    }

    ILI9341_Unselect();
}


void ILI9341_FillScreen(uint16_t color) {
    ILI9341_FillRectangle(0, 0, ILI9341_WIDTH, ILI9341_HEIGHT, color);
}

void ILI9341_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t* data) {
    if((x >= ILI9341_WIDTH) || (y >= ILI9341_HEIGHT)) return;
    if((x + w - 1) >= ILI9341_WIDTH) return;
    if((y + h - 1) >= ILI9341_HEIGHT) return;

    ILI9341_Select();
    ILI9341_SetAddressWindow(x, y, x+w-1, y+h-1);
    ILI9341_WriteData((uint8_t*)data, sizeof(uint16_t)*w*h);
    ILI9341_Unselect();
}

void ILI9341_InvertColors(bool invert) {
    ILI9341_Select();
    ILI9341_WriteCommand(invert ? 0x21 /* INVON */ : 0x20 /* INVOFF */);
    ILI9341_Unselect();
}

void ILI9341_BeginWrite(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    /* clipping */
    if (w == 0 || h == 0) return;
    if (x >= ILI9341_WIDTH || y >= ILI9341_HEIGHT) return;

    if ((x + w - 1) >= ILI9341_WIDTH)  w = (uint16_t)(ILI9341_WIDTH  - x);
    if ((y + h - 1) >= ILI9341_HEIGHT) h = (uint16_t)(ILI9341_HEIGHT - y);

    ILI9341_Select();
    ILI9341_SetAddressWindow(x, y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));

    /* Далі будемо “пхати” пікселі без перевстановлення адресного вікна */
    HAL_GPIO_WritePin(ILI9341_DC_GPIO_Port, ILI9341_DC_Pin, GPIO_PIN_SET);
}

void ILI9341_PushPixels(const uint8_t *data, uint32_t size)
{
    if (data == NULL || size == 0) return;

    /* Використовуємо існуючу оптимізовану передачу (DMA для достатніх блоків) */
    ILI9341_WriteData((uint8_t*)data, (size_t)size);
}

void ILI9341_EndWrite(void)
{
    ILI9341_Unselect();
}
