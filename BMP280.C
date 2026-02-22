#include "stm32f446xx.h"
#include <stdint.h>
#include<stdio.h>
/* ================= CS Control ================= */
#define CS_LOW()   (GPIOA->BSRR = (1 << (4 + 16)))
#define CS_HIGH()  (GPIOA->BSRR = (1 << 4))
#define SCB_CPACR (*(volatile uint32_t*)0xE000ED88)
/* ================= BMP280 Registers ================= */
#define BMP280_RESET      0xE0
#define BMP280_CTRL_MEAS  0xF4
#define BMP280_CONFIG     0xF5
#define BMP280_PRESS_MSB  0xF7
#define BMP280_TEMP_MSB   0xFA
#define BMP280_CALIB00    0x88
#define SYSCLK_HZ 16000000
void dwt_delay_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
    uint32_t cycles = us * (SYSCLK_HZ / 1000000);
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles);
}

void delay_ms(uint32_t ms)
{
    while(ms--) delay_us(1000);
}
void uart2_init(void)
{
    // Enable GPIOA clock
    RCC->AHB1ENR |= (1<<0);


    // PA2, PA3 → Alternate Function
    GPIOA->MODER &= ~((3<<(2*2)) | (3<<(3*2)));
    GPIOA->MODER |=  ((2<<(2*2)) | (2<<(3*2)));

    // AF7 for USART2
    GPIOA->AFR[0] &= ~((0xF<<(2*4)) | (0xF<<(3*4)));
    GPIOA->AFR[0] |=  ((7<<(2*4)) | (7<<(3*4)));

    // Enable USART2 clock
    RCC->APB1ENR |= (1<<17);

    // Baud rate
    USART2->BRR = 0x0683;  //16MHZ 9600

    USART2->CR1 |= (1<<3);  // TE
    USART2->CR1 |= (1<<13); // UE
}
void uart2_tx_char(char c)
{
    while(!(USART2->SR & (1<<7))); // TXE
    USART2->DR = c;
}
void uart2_tx_string(char *s)
{
    while(*s)
        uart2_tx_char(*s++);
}

/* ================= Calibration Struct ================= */
typedef struct
{
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;

    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;

} BMP280_CalibData;

BMP280_CalibData bmp280_calib;
int32_t t_fine;
/* ================= SPI INIT ================= */
void SPI1_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;

    /* PA5,6,7 AF5 */
    GPIOA->MODER &= ~(3<<(5*2) | 3<<(6*2) | 3<<(7*2));
    GPIOA->MODER |=  (2<<(5*2) | 2<<(6*2) | 2<<(7*2));

    GPIOA->AFR[0] |= (5<<(5*4)) | (5<<(6*4)) | (5<<(7*4));

    /* CS pin */
    GPIOA->MODER &= ~(3<<(4*2));
    GPIOA->MODER |=  (1<<(4*2));

    GPIOA->OSPEEDR |= (3<<(5*2)) | (3<<(6*2)) | (3<<(7*2));

    SPI1->CR1 = 0;
    SPI1->CR1 |= SPI_CR1_MSTR;
    SPI1->CR1 |= SPI_CR1_BR_1; // fPCLK/8
    SPI1->CR1 |= SPI_CR1_SSM | SPI_CR1_SSI;
    SPI1->CR1 |= SPI_CR1_SPE;

    CS_HIGH();
}

/* ================= SPI Transfer ================= */
uint8_t SPI1_Transfer(uint8_t data)
{
    while(!(SPI1->SR & SPI_SR_TXE));
    *((__IO uint8_t*)&SPI1->DR) = data;//*((__IO uint8_t*) is used to convert 16 bit into 8 bit

    while(!(SPI1->SR & SPI_SR_RXNE));
    return *((__IO uint8_t*)&SPI1->DR);
}

/* ================= BMP Read / Write ================= */
void BMP280_Write(uint8_t reg, uint8_t data)
{
    CS_LOW();
    SPI1_Transfer(reg & 0x7F);
    SPI1_Transfer(data);
    CS_HIGH();
}

void BMP280_ReadBuffer(uint8_t reg, uint8_t *buffer, uint8_t len)
{
    CS_LOW();
    SPI1_Transfer(reg | 0x80);
    for(uint8_t i=0;i<len;i++)
        buffer[i] = SPI1_Transfer(0x00);
    CS_HIGH();
}

/* ================= Read Calibration ================= */
void BMP280_ReadCalibration(void)
{
    uint8_t calib[24];
    BMP280_ReadBuffer(BMP280_CALIB00, calib, 24);
    bmp280_calib.dig_T1 = (calib[1] << 8) | calib[0];
    bmp280_calib.dig_T2 = (calib[3] << 8) | calib[2];
    bmp280_calib.dig_T3 = (calib[5] << 8) | calib[4];

    bmp280_calib.dig_P1 = (calib[7] << 8) | calib[6];
    bmp280_calib.dig_P2 = (calib[9] << 8) | calib[8];
    bmp280_calib.dig_P3 = (calib[11] << 8) | calib[10];
    bmp280_calib.dig_P4 = (calib[13] << 8) | calib[12];
    bmp280_calib.dig_P5 = (calib[15] << 8) | calib[14];
    bmp280_calib.dig_P6 = (calib[17] << 8) | calib[16];
    bmp280_calib.dig_P7 = (calib[19] << 8) | calib[18];
    bmp280_calib.dig_P8 = (calib[21] << 8) | calib[20];
    bmp280_calib.dig_P9 = (calib[23] << 8) | calib[22];
}

/* ================= BMP Init ================= */
void BMP280_Init(void)
{
    BMP280_Write(BMP280_RESET, 0xB6);
    delay_ms(100);

    BMP280_Write(BMP280_CTRL_MEAS, 0x27);
    BMP280_Write(BMP280_CONFIG, 0xA0);

    BMP280_ReadCalibration();
}

/* ================= Read Raw Data ================= */
void BMP280_ReadRaw(int32_t *temp, int32_t *press)
{
    uint8_t data[6];
    BMP280_ReadBuffer(BMP280_PRESS_MSB, data, 6);

    *press = ((data[0]<<12) | (data[1]<<4) | (data[2]>>4));
    *temp  = ((data[3]<<12) | (data[4]<<4) | (data[5]>>4));
}

/* ================= Compensation ================= */
int32_t BMP280_Compensate_Temp(int32_t adc_T)
{
    int32_t var1, var2, T;

    var1 = ((((adc_T>>3) - ((int32_t)bmp280_calib.dig_T1<<1))) *
            ((int32_t)bmp280_calib.dig_T2)) >> 11;

    var2 = (((((adc_T>>4) - ((int32_t)bmp280_calib.dig_T1)) *
             ((adc_T>>4) - ((int32_t)bmp280_calib.dig_T1))) >> 12) *
             ((int32_t)bmp280_calib.dig_T3)) >> 14;

    t_fine = var1 + var2;
    T = (t_fine * 5 + 128) >> 8;

    return T; // °C x100
}

uint32_t BMP280_Compensate_Press(int32_t adc_P)
{
    int64_t var1, var2, p;

    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)bmp280_calib.dig_P6;
    var2 = var2 + ((var1*(int64_t)bmp280_calib.dig_P5)<<17);
    var2 = var2 + (((int64_t)bmp280_calib.dig_P4)<<35);
    var1 = ((var1 * var1 * (int64_t)bmp280_calib.dig_P3)>>8)
           + ((var1 * (int64_t)bmp280_calib.dig_P2)<<12);
    var1 = (((((int64_t)1)<<47)+var1)) *
           ((int64_t)bmp280_calib.dig_P1)>>33;

    if (var1 == 0) return 0;

    p = 1048576 - adc_P;
    p = (((p<<31) - var2)*3125)/var1;
    var1 = (((int64_t)bmp280_calib.dig_P9)*(p>>13)*(p>>13))>>25;
    var2 = (((int64_t)bmp280_calib.dig_P8)*p)>>19;

    p = ((p + var1 + var2)>>8) + (((int64_t)bmp280_calib.dig_P7)<<4);

    return (uint32_t)p; // Pa x256
}

/* ================= MAIN ================= */
int main(void)
{
	SCB_CPACR |= (0xF<<20);
	uart2_init();
    int32_t rawTemp, rawPress;
    int32_t temperature;
    uint32_t pressure;
    SPI1_Init();
    BMP280_Init();
    BMP280_ReadCalibration();
    char buf[64];
    while(1)
    {
        BMP280_ReadRaw(&rawTemp, &rawPress);

        int32_t temp = BMP280_Compensate_Temp(rawTemp); // °C x100
        uint32_t press = BMP280_Compensate_Press(rawPress); // Pa x256
        float temp_c = temp / 100.0f;        // Convert to °C
        float press_pa = press / 256.0f;     // Convert to Pa
        sprintf(buf,"TEMPERATURE=%.3f °C | PRESSURE=%.3f Pa\n",temp_c,press_pa);
        uart2_tx_string(buf);
        delay_ms(100);
    }
}
