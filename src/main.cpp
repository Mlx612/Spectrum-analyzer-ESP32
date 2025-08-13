#include <avr/io.h>
#include <avr/wdt.h>
#include <avr/pgmspace.h> // NACH NADO ? как-то связанно с const uint8_t front6x8[] PROGMEM 
#include <avr/interrupt.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
// #define F_CPU 16000000UL
#include <util/delay.h>
#include <util/crc16.h>
#include <math.h>
//----------------------------ADC-------------------------------------
#define AREF 5
#define inputSignal 0
//----------------------------USART-----------------------------------
#define BUFLEN 20
#define BAUD 1000000
#define UBRR F_CPU/16/BAUD-1
//---------------------------DISPLAY----------------------------------
// Макрос для установки бита в регистре
#define SET_BIT(reg, bit) ((reg) |= (1 << (bit)))
// Макрос для очистки бита в регистре
#define CLEAR_BIT(reg, bit) ((reg) &= ~(1 << (bit)))

// Адрес дисплея на шине I2C
#define OLED_ADDR 0x3C

// Команды для дисплея SSD1306
#define SSD1306_COMMAND 0x00
#define SSD1306_DATA 0x40

// Размеры дисплея OLED
#define OLED_WIDTH 128
#define OLED_HEIGHT 64

//------------------------------ECM----------------------------------
/* Define script for activate power ON of ECM*/
#define ECM_1_ON PORTB |= (1 << PB3)     // ECM for 500 - 1000 Hz
#define ECM_2_ON PORTB |= (1 << PB2)     // ECM for 1000 - 1500 Hz
#define ECM_3_ON PORTB |= (1 << PB1)     // ECM for 1500 - 2000 Hz

/* Define script for activate power OFF of ECM*/
#define ECM_1_OFF PORTB &= ~(1 << PB3)   // ECM for 500 - 1000 Hz
#define ECM_2_OFF PORTB &= ~(1 << PB2)   // ECM for 1000 - 1500 Hz
#define ECM_3_OFF PORTB &= ~(1 << PB1)   // ECM for 1500 - 2000 Hz
//------------------------------FFT----------------------------------
#define FIXFFT_H
#define PI 3.14159
#define N_WAVE  256             /* full length of Sinewave[] */
#define LOG2_N_WAVE 8           /* log2(N_WAVE) */
#define size 128              //size of array for magnitude of signal
#define samples 256             // saples 

/*--------------------------VARIABlES-------------------------------*/
//------------------------------FFT----------------------------------
const int8_t Sinewave[N_WAVE-N_WAVE/4] PROGMEM = {
0, 3, 6, 9, 12, 15, 18, 21,
24, 28, 31, 34, 37, 40, 43, 46,
48, 51, 54, 57, 60, 63, 65, 68,
71, 73, 76, 78, 81, 83, 85, 88,
90, 92, 94, 96, 98, 100, 102, 104,
106, 108, 109, 111, 112, 114, 115, 117,
118, 119, 120, 121, 122, 123, 124, 124,
125, 126, 126, 127, 127, 127, 127, 127,

127, 127, 127, 127, 127, 127, 126, 126,
125, 124, 124, 123, 122, 121, 120, 119,
118, 117, 115, 114, 112, 111, 109, 108,
106, 104, 102, 100, 98, 96, 94, 92,
90, 88, 85, 83, 81, 78, 76, 73,
71, 68, 65, 63, 60, 57, 54, 51,
48, 46, 43, 40, 37, 34, 31, 28,
24, 21, 18, 15, 12, 9, 6, 3,

0, -3, -6, -9, -12, -15, -18, -21,
-24, -28, -31, -34, -37, -40, -43, -46,
-48, -51, -54, -57, -60, -63, -65, -68,
-71, -73, -76, -78, -81, -83, -85, -88,
-90, -92, -94, -96, -98, -100, -102, -104,
-106, -108, -109, -111, -112, -114, -115, -117,
-118, -119, -120, -121, -122, -123, -124, -124,
-125, -126, -126, -127, -127, -127, -127, -127,

/*-127, -127, -127, -127, -127, -127, -126, -126,
-125, -124, -124, -123, -122, -121, -120, -119,
-118, -117, -115, -114, -112, -111, -109, -108,
-106, -104, -102, -100, -98, -96, -94, -92,
-90, -88, -85, -83, -81, -78, -76, -73,
-71, -68, -65, -63, -60, -57, -54, -51,
-48, -46, -43, -40, -37, -34, -31, -28,
-24, -21, -18, -15, -12, -9, -6, -3,*/
};
signed char *re, *im;                                 // real and imaginary FFT result arrays
typedef uint8_t byte;
byte ylim = 60;                                       // OLED y-axis drawing boundary limit
// int dat[size], sample[samples], decibel[size];        // magnitude value, max value of magnitude
int *dat, *sample;
float mag_dB;
int frequency1=0;
bool attention=false, first=true;                     // for ECM active controle
//----------------------------USART-----------------------------------
char *TxBuf;
// char RxBuf[BUFLEN];
// unsigned char	i; // nach nado ?
//------------------------------DISPLAY--------------------------------
uint8_t display_buffer[OLED_WIDTH * OLED_HEIGHT / 8];

const uint8_t front6x8[] PROGMEM = {
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // sp
0x00, 0x00, 0x00, 0x2f, 0x00, 0x00, // !
0x00, 0x00, 0x07, 0x00, 0x07, 0x00, // "
0x00, 0x14, 0x7f, 0x14, 0x7f, 0x14, // #
0x00, 0x24, 0x2a, 0x7f, 0x2a, 0x12, // $
0x00, 0x23, 0x13, 0x08, 0x64, 0x62, // %
0x00, 0x36, 0x49, 0x55, 0x22, 0x50, // &
0x00, 0x00, 0x05, 0x03, 0x00, 0x00, // '
0x00, 0x00, 0x1c, 0x22, 0x41, 0x00, // (
0x00, 0x00, 0x41, 0x22, 0x1c, 0x00, // )
0x00, 0x14, 0x08, 0x3E, 0x08, 0x14, // *
0x00, 0x08, 0x08, 0x3E, 0x08, 0x08, // +
0x00, 0x00, 0x00, 0xA0, 0x60, 0x00, // ,
0x00, 0x08, 0x08, 0x08, 0x08, 0x08, // -
0x00, 0x00, 0x60, 0x60, 0x00, 0x00, // .
0x00, 0x20, 0x10, 0x08, 0x04, 0x02, // /
0x00, 0x3E, 0x51, 0x49, 0x45, 0x3E, // 0
0x00, 0x00, 0x42, 0x7F, 0x40, 0x00, // 1
0x00, 0x42, 0x61, 0x51, 0x49, 0x46, // 2
0x00, 0x21, 0x41, 0x45, 0x4B, 0x31, // 3
0x00, 0x18, 0x14, 0x12, 0x7F, 0x10, // 4
0x00, 0x27, 0x45, 0x45, 0x45, 0x39, // 5
0x00, 0x3C, 0x4A, 0x49, 0x49, 0x30, // 6
0x00, 0x01, 0x71, 0x09, 0x05, 0x03, // 7
0x00, 0x36, 0x49, 0x49, 0x49, 0x36, // 8
0x00, 0x06, 0x49, 0x49, 0x29, 0x1E, // 9
0x00, 0x00, 0x36, 0x36, 0x00, 0x00, // :
0x00, 0x00, 0x56, 0x36, 0x00, 0x00, // ;
0x00, 0x08, 0x14, 0x22, 0x41, 0x00, // <
0x00, 0x14, 0x14, 0x14, 0x14, 0x14, // =
0x00, 0x00, 0x41, 0x22, 0x14, 0x08, // >
0x00, 0x02, 0x01, 0x51, 0x09, 0x06, // ?
0x00, 0x32, 0x49, 0x59, 0x51, 0x3E, // @
0x00, 0x7C, 0x12, 0x11, 0x12, 0x7C, // A
0x00, 0x7F, 0x49, 0x49, 0x49, 0x36, // B
0x00, 0x3E, 0x41, 0x41, 0x41, 0x22, // C
0x00, 0x7F, 0x41, 0x41, 0x22, 0x1C, // D
0x00, 0x7F, 0x49, 0x49, 0x49, 0x41, // E
0x00, 0x7F, 0x09, 0x09, 0x09, 0x01, // F
0x00, 0x3E, 0x41, 0x49, 0x49, 0x7A, // G
0x00, 0x7F, 0x08, 0x08, 0x08, 0x7F, // H
0x00, 0x00, 0x41, 0x7F, 0x41, 0x00, // I
0x00, 0x20, 0x40, 0x41, 0x3F, 0x01, // J
0x00, 0x7F, 0x08, 0x14, 0x22, 0x41, // K
0x00, 0x7F, 0x40, 0x40, 0x40, 0x40, // L
0x00, 0x7F, 0x02, 0x0C, 0x02, 0x7F, // M
0x00, 0x7F, 0x04, 0x08, 0x10, 0x7F, // N
0x00, 0x3E, 0x41, 0x41, 0x41, 0x3E, // O
0x00, 0x7F, 0x09, 0x09, 0x09, 0x06, // P
0x00, 0x3E, 0x41, 0x51, 0x21, 0x5E, // Q
0x00, 0x7F, 0x09, 0x19, 0x29, 0x46, // R
0x00, 0x46, 0x49, 0x49, 0x49, 0x31, // S
0x00, 0x01, 0x01, 0x7F, 0x01, 0x01, // T
0x00, 0x3F, 0x40, 0x40, 0x40, 0x3F, // U
0x00, 0x1F, 0x20, 0x40, 0x20, 0x1F, // V
0x00, 0x3F, 0x40, 0x38, 0x40, 0x3F, // W
0x00, 0x63, 0x14, 0x08, 0x14, 0x63, // X
0x00, 0x07, 0x08, 0x70, 0x08, 0x07, // Y
0x00, 0x61, 0x51, 0x49, 0x45, 0x43, // Z
0x00, 0x00, 0x7F, 0x41, 0x41, 0x00, // [
0x00, 0x55, 0x2A, 0x55, 0x2A, 0x55, // 55 решотка
0x00, 0x00, 0x41, 0x41, 0x7F, 0x00, // ]
0x00, 0x04, 0x02, 0x01, 0x02, 0x04, // ^
0x00, 0x40, 0x40, 0x40, 0x40, 0x40, // _
0x00, 0x00, 0x01, 0x02, 0x04, 0x00, // '
0x00, 0x20, 0x54, 0x54, 0x54, 0x78, // a
0x00, 0x7F, 0x48, 0x44, 0x44, 0x38, // b
0x00, 0x38, 0x44, 0x44, 0x44, 0x20, // c
0x00, 0x38, 0x44, 0x44, 0x48, 0x7F, // d
0x00, 0x38, 0x54, 0x54, 0x54, 0x18, // e
0x00, 0x08, 0x7E, 0x09, 0x01, 0x02, // f
0x00, 0x18, 0xA4, 0xA4, 0xA4, 0x7C, // g
0x00, 0x7F, 0x08, 0x04, 0x04, 0x78, // h
0x00, 0x00, 0x44, 0x7D, 0x40, 0x00, // i
0x00, 0x40, 0x80, 0x84, 0x7D, 0x00, // j
0x00, 0x7F, 0x10, 0x28, 0x44, 0x00, // k
0x00, 0x00, 0x41, 0x7F, 0x40, 0x00, // l
0x00, 0x7C, 0x04, 0x18, 0x04, 0x78, // m
0x00, 0x7C, 0x08, 0x04, 0x04, 0x78, // n
0x00, 0x38, 0x44, 0x44, 0x44, 0x38, // o
0x00, 0xFC, 0x24, 0x24, 0x24, 0x18, // p
0x00, 0x18, 0x24, 0x24, 0x18, 0xFC, // q
0x00, 0x7C, 0x08, 0x04, 0x04, 0x08, // r
0x00, 0x48, 0x54, 0x54, 0x54, 0x20, // s
0x00, 0x04, 0x3F, 0x44, 0x40, 0x20, // t
0x00, 0x3C, 0x40, 0x40, 0x20, 0x7C, // u
0x00, 0x1C, 0x20, 0x40, 0x20, 0x1C, // v
0x00, 0x3C, 0x40, 0x30, 0x40, 0x3C, // w
0x00, 0x44, 0x28, 0x10, 0x28, 0x44, // x
0x00, 0x1C, 0xA0, 0xA0, 0xA0, 0x7C, // y
0x00, 0x44, 0x64, 0x54, 0x4C, 0x44, // z
0x00, 0x00, 0x08, 0x77, 0x00, 0x00, // {
0x00, 0x00, 0x00, 0x7F, 0x00, 0x00, // |
0x00, 0x00, 0x77, 0x08, 0x00, 0x00, // }
0x00, 0x10, 0x08, 0x10, 0x08, 0x00, // ~
0x14, 0x14, 0x14, 0x14, 0x14, 0x14, // horiz lines // DEL
0x00 /* This byte is required for italic type of font */
};
/*--------------------------Voids & Scrips & Structur--------------------------*/
//------------------------------------FFT---------------------------------------
inline int8_t FIX_MPY(int8_t a, int8_t b)
{
  //Serial.println(a);
  //Serial.println(b);

    /* shift right one less bit (i.e. 15-1) */
    int16_t c = ((int16_t)a * (int16_t)b) >> 6;
    /* last bit shifted out = rounding-bit */
    b = c & 0x01;
    /* last shift + rounding bit */
    a = (c >> 1) + b;

      /*
      Serial.println(Sinewave[3]);
      Serial.println(c);
      Serial.println(a);
      while(1);*/

    return a;
}

#include <stdlib.h>
#include <stdint.h>

int16_t fix_fft(int8_t fr[], int8_t fi[], int16_t m, int16_t inverse)
{
    /* Scalar variables */
    int16_t mr, nn, i, j, l, k, istep, n, scale, shift;

    /* Dynamic memory allocation for the variables that need space */
    int8_t *qr = (int8_t *)malloc(sizeof(int8_t));
    int8_t *qi = (int8_t *)malloc(sizeof(int8_t));
    int8_t *tr = (int8_t *)malloc(sizeof(int8_t));
    int8_t *ti = (int8_t *)malloc(sizeof(int8_t));
    int8_t *wr = (int8_t *)malloc(sizeof(int8_t));
    int8_t *wi = (int8_t *)malloc(sizeof(int8_t));

    /* Check if memory allocation failed */
    if (qr == NULL || qi == NULL || tr == NULL || ti == NULL || wr == NULL || wi == NULL) {
        /* If allocation fails, free any allocated memory and return error */
        free(qr);
        free(qi);
        free(tr);
        free(ti);
        free(wr);
        free(wi);
        return -1;
    }

    n = 1 << m;

    /* max FFT size = N_WAVE */
    if (n > N_WAVE) {
        /* Free allocated memory before returning */
        free(qr);
        free(qi);
        free(tr);
        free(ti);
        free(wr);
        free(wi);
        return -1;
    }

    mr = 0;
    nn = n - 1;
    scale = 0;

    /* Decimation in time - re-order data */
    for (m = 1; m <= nn; ++m) {
        l = n;
        do {
            l >>= 1;
        } while (mr + l > nn);
        mr = (mr & (l - 1)) + l;

        if (mr <= m)
            continue;

        /* Reorder the real and imaginary components */
        *tr = fr[m];
        fr[m] = fr[mr];
        fr[mr] = *tr;
        *ti = fi[m];
        fi[m] = fi[mr];
        fi[mr] = *ti;
    }

    l = 1;
    k = LOG2_N_WAVE - 1;
    while (l < n) {
        if (inverse) {
            /* Variable scaling, depending upon data */
            shift = 0;
            for (i = 0; i < n; ++i) {
                j = fr[i];
                if (j < 0)
                    j = -j;
                m = fi[i];
                if (m < 0)
                    m = -m;
                if (j > 16383 || m > 16383) {
                    shift = 1;
                    break;
                }
            }
            if (shift)
                ++scale;
        } else {
            /* Fixed scaling, for proper normalization */
            shift = 1;
        }

        istep = l << 1;
        for (m = 0; m < l; ++m) {
            j = m << k;
            /* Get sine and cosine values from the table */
            *wr = pgm_read_byte_near(Sinewave + j + N_WAVE / 4);
            *wi = -pgm_read_byte_near(Sinewave + j);

            if (inverse)
                *wi = -*wi;

            if (shift) {
                *wr >>= 1;
                *wi >>= 1;
            }

            for (i = m; i < n; i += istep) {
                j = i + l;

                /* Perform complex multiplication */
                *tr = FIX_MPY(*wr, fr[j]) - FIX_MPY(*wi, fi[j]);
                *ti = FIX_MPY(*wr, fi[j]) + FIX_MPY(*wi, fr[j]);
                *qr = fr[i];
                *qi = fi[i];

                if (shift) {
                    *qr >>= 1;
                    *qi >>= 1;
                }

                /* Update the real and imaginary arrays */
                fr[j] = *qr - *tr;
                fi[j] = *qi - *ti;
                fr[i] = *qr + *tr;
                fi[i] = *qi + *ti;
            }
        }
        --k;
        l = istep;
    }

    /* Free dynamically allocated memory */
    free(qr);
    free(qi);
    free(tr);
    free(ti);
    free(wr);
    free(wi);

    return scale;
}

// Structure for storing the value and its original index
typedef struct {
  int value;
  byte originalIndex;
} Element;

// Function to compare elements by value (used in qsort)
int compareByValue(const void *a, const void *b) {
  Element *elemA = (Element *)a;
  Element *elemB = (Element *)b;
  return (elemA->value - elemB->value);
}

// Create an array of structures to store values ​​and their initial indexes
Element elements[size];

/*------------------------------------ECM-------------------------------------*/

//------------------------------------------------------------------------------
void I2C_Init() {    // Initialization of I2C  TWBR=[(CPU/SCL)-16]/2*PrescalerValue 
  TWBR = 12;        // Set I2C frequency (400 kHz)
}
//------------------------------------------------------------------------------
// Function to send a command via I2C
void OLED_SendCommand(uint8_t command) {
	TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);  //Send START condition
	while (!(TWCR & (1 << TWINT)));                    // Wait for TWINT flag set. This indicates that the START condition has been transmitted
	TWDR = 0b01111000;                                 //OLED_ADDR << 1;// 0x78; // OLED address with write bit (zero bit)
	TWCR = (1 << TWINT) | (1 << TWEN);                 // Clear TWINT bit in TWCR to start transmission of address, TWEN must be set to enable the 2-wire serial interface 
	while (!(TWCR & (1 << TWINT)));                    //Wait for TWINT flag set. T
  TWDR = SSD1306_COMMAND;                            // Send the command byte indicator
  TWCR = (1 << TWINT) | (1 << TWEN);                 // Start transmission of the command
  while (!(TWCR & (1 << TWINT)));                    // Wait for acknowledgment
  TWDR = command;                                    // Send the actual command
  TWCR = (1 << TWINT) | (1 << TWEN);                 // Start transmission of the command
  while (!(TWCR & (1 << TWINT)));                    // Wait for acknowledgment
  TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);  // Send stop condition
}
//------------------------------------------------------------------------------
// Function to send data (a byte) via I2C
void OLED_SendData(uint8_t data) {
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);       // Start condition
  while (!(TWCR & (1 << TWINT)));                         // Wait until the start condition is transmitted
  TWDR = OLED_ADDR << 1;                                  // OLED address with write bit (zero bit)
  TWCR = (1 << TWINT) | (1 << TWEN);                      // Send address
  while (!(TWCR & (1 << TWINT)));                         // Wait for acknowledgment
  TWDR = SSD1306_DATA;                                    // Send data byte
  TWCR = (1 << TWINT) | (1 << TWEN);                      // Send data
  while (!(TWCR & (1 << TWINT)));                         // Wait for acknowledgment
  TWDR = data;                                            // Send the actual data
  TWCR = (1 << TWINT) | (1 << TWEN);                      // Send data
  while (!(TWCR & (1 << TWINT)));                         // Wait for acknowledgment
  TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);       // Stop condition
}
//------------------------------------------------------------------------------
// Инициализация дисплея
void OLED_Init() {
  OLED_SendCommand(0xAE); // Display OFF (sleep mode)
  OLED_SendCommand(0xD5); // Set display clock divide ratio/oscillator frequency
  OLED_SendCommand(0x80); // Set divide ratio to the default value (0x80)
  OLED_SendCommand(0xA8); // Set multiplex ratio
  OLED_SendCommand(0x3F); // Set multiplex ratio to 63 (for 128x64 display)
  OLED_SendCommand(0xD3); // Set display offset
  OLED_SendCommand(0x00); // Set display offset to 0
  OLED_SendCommand(0x40); // Set start line address to 0 (start from the first line)
  OLED_SendCommand(0x8D); // Charge pump setting
  OLED_SendCommand(0x14); // Enable charge pump
  OLED_SendCommand(0x20); // Set memory addressing mode
  OLED_SendCommand(0x00); // Set memory addressing mode to horizontal addressing mode
  OLED_SendCommand(0xA1); // Set segment re-map (0xA0/0xA1)
  OLED_SendCommand(0xC8); // Set COM output scan direction (remapped mode)
  OLED_SendCommand(0xDA); // Set COM pins hardware configuration
  OLED_SendCommand(0x12); // Set COM pins configuration (alternative COM pin configuration, disable COM left/right remap)
  OLED_SendCommand(0x81); // Set contrast control
  OLED_SendCommand(0xCF); // Set contrast to 0xCF
  OLED_SendCommand(0xD9); // Set pre-charge period
  OLED_SendCommand(0xF1); // Set pre-charge period to 0xF1
  OLED_SendCommand(0xDB); // Set VCOMH deselect level
  OLED_SendCommand(0x40); // Set VCOMH deselect level to 0.77*Vcc
  OLED_SendCommand(0xA4); // Entire display ON (resume to RAM content display)
  OLED_SendCommand(0xA6); // Set normal display (not inverted)
  OLED_SendCommand(0xAF); // Display ON in normal mode
}
//------------------------------------------------------------------------------
void oled_clear_display()
{
  // Clear the display
  for (uint16_t i = 0; i < OLED_WIDTH * OLED_HEIGHT / 7; i++) {
      OLED_SendData(0x00);
  }
}
//------------------------------------------------------------------------------
// Function to display a character on the display
void OLED_DrawChar(uint8_t x, uint8_t y, char ch) {
  // Check if the coordinates are outside the display boundaries
  if (x >= OLED_WIDTH || y >= OLED_HEIGHT) {
    return;
  }
  // Move one byte for each character
  x += 1;
  //* Move to the corresponding row and column on the display *//
  OLED_SendCommand(0xB0 + (y / 8));       // for setting the page address / calculates the page number
  OLED_SendCommand(0x00 + (x % 16));      //calculates the lower 4 bits of the column address /calculates the lower 4 bits 
  OLED_SendCommand(0x10 + (x / 16));      //command for setting the upper nibble of the column address / calculates the upper 4 bits.

  // Convert character to index in the character table
  ch -= ' ';
  // Check if the character is within the ASCII table range
  if (ch < 0 || ch > 127) {
    ch = '?'; 
  }
  // Send the character data (bytes) to the display
  for (uint8_t i = 0; i < 6; i++) {
    OLED_SendData(pgm_read_byte(&(front6x8[ch * 6 + i])));
  }
  OLED_SendData(0x00); // Add an empty column between characters
}
//------------------------------------------------------------------------------
// Function to draw a string on the display
void OLED_DrawString(uint8_t x, uint8_t y, const char *str) {
  // Draw each character of the string
  while (*str) {
    OLED_DrawChar(x, y, *str++);
    x += 7; // Increase the X counter for the next character
  }
}
//------------------------------------------------------------------------------
// Function to send a character via USART
void USART_SendChar(char dataout) {
  while (!(UCSR0A & (1 << UDRE0))); // Wait until the transmit buffer is empty
  UDR0 = dataout;                   // Load the data into the USART data register
}
//--------------------------------------------------------------------
void USART_Init (unsigned int ubrr)	//Serial: 1Start, 8data, 0 parita, 1 stop
{
	// set baud rate
	UBRR0H = (unsigned char)(ubrr>>8);
	UBRR0L = (unsigned char)ubrr;
  // // Set baud rate to 1 Mbps with UBRR = 1 for double-speed mode
  // UBRR0H = 0;
  // UBRR0L = 1;
  UCSR0A |= (1 << U2X0);                    // Enable double-speed mode
	UCSR0B = (1 << RXEN0) | (1 << TXEN0);	    // Enable receiver and transmitter;
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);   //Set Frame format: 8data 1stop
}
//------------------------------------------------------------------------------
void USART_Transmit_Text (char *text) //Vyslanie retazca
{
	unsigned char	i;
	
	for (i=0; i<strlen(text); i++) {
		while(!(UCSR0A & (1 << UDRE0)));
		UDR0 = text[i];
	}	
}
//------------------------------------------------------------------------------
unsigned char USART_Receive( void) //Prijem znaku
{
	/* Wait for data to be received*/
	while( !(UCSR0A & (1<<RXC0)) );
	/* Get and return received data from buffer*/
	return UDR0;
}
/*=====================================ADC=====================================*/
void Init_ADC (void)				//Init A/D converter
{
	//Enable ADC, Division factor 128 16Mhz/128 = 125kHz ADC clock frequency <50kHz;200kHz>
	ADCSRA |= (1<<ADEN)|(1<<ADPS2)|(1<<ADPS1)|(1<<ADPS0);     //125 kHz freq.
  // ADCSRA |= (1<<ADEN)|(1<<ADPS2);                        // 1Mhz freq.
	// Disable Digital Input on ADC Channel 0,1,2,3,4,5 to reduce power consumption
	DIDR0 = 0x3F;											
	ADMUX |= (1<<REFS0);	                                    //AVcc Reference 					
}
//------------------------------------------------------------------------------
unsigned int ADC_read (unsigned char channel)
{
	ADMUX &= 0xF0;					
	ADMUX |= channel;
	ADCSRA |= (1<<ADSC);			        //Start single A/D
	while(!(ADCSRA & (1<<ADIF)));	    //Wait for conversion to complete
	ADCSRA &= ~(1<<ADIF);			        //Clear flag AD conversion completed
	// ADCSRA |= (1<<ADSC);			        //Start single A/D
	// while(!(ADCSRA & (1<<ADIF)));	    //Wait for conversion to complete
	// ADCSRA &= ~(1<<ADIF);			        //Clear flag AD conversion completed
	return (ADC);					            //ADC = ADCH + ADCL
}
//------------------------------------------------------------------------------
void splitFloat(float value, int *integerPart, int *fractionalPart) {
    // Extract integer part
    *integerPart = (int)value;

    // Extract fractional part by removing the integer part and scaling
    float tempFrac = value - (float)(*integerPart);
    // Scale fractional part to an integer. Adjust the multiplier (100 here) to change precision.
    *fractionalPart = (int)(tempFrac * 100); // Adding 0.2f for rounding to nearest integer
}
//------------------------------------------------------------------------------
void frequency()
{
  char freq[6];
  OLED_DrawString(0, 0, "Freq>>> ");
  freq[6]='\0';
  sprintf(freq, "%d", frequency1);
  OLED_DrawString(63, 0, freq);
  if (frequency1<10){OLED_DrawString(70, 0, "  ");}
  if (frequency1<100){OLED_DrawString(77, 0, "  ");}
  if (frequency1<1000 && frequency1>100){OLED_DrawString(85, 0, "  ");}
}
//------------------------------------------------------------------------------
void ECM_active_control()
{
  
  if (elements[size-1].value>3)
  {
    frequency1=elements[size-1].originalIndex*9000.0/(double)samples;
    if (frequency1>=450 && frequency1<=1100){
      ECM_1_ON;
      attention=false;
      OLED_DrawString(0, 8,"ECM 1");   
    }else if (attention==false && first==false){
      ECM_1_OFF;
      OLED_DrawString(0, 8,"     ");
    }

    if (frequency1>=1000 && frequency1<=1600){
      ECM_2_ON;
      attention=false;
      OLED_DrawString(42, 8, "ECM 2");
    }else if (attention==false && first==false){
      ECM_2_OFF;
      OLED_DrawString(42, 8, "     ");
    }

    if (frequency1>=1500 && frequency1<=2100){
      ECM_3_ON;   
      attention=false;   
      OLED_DrawString(84, 8,"ECM 3");
    }else if (attention==false && first==false){
      ECM_3_OFF;
      OLED_DrawString(84, 8,"     ");
    }

    if (frequency1<450 || frequency1>2100){
      attention = true;
      first=true;
      OLED_DrawString(32, 8, "ATTENTION");
      OLED_DrawString(0, 16, "DETECTED SIGNAL");
      OLED_DrawString(0, 24, "FOR WITCH THERE");
      OLED_DrawString(0, 32, "IN NO ECM !!!");
    }
    
    if (attention==false && first==true){
      OLED_DrawString(32, 8, "         ");
      OLED_DrawString(0, 16, "               ");
      OLED_DrawString(0, 24, "               ");
      OLED_DrawString(0, 32, "             ");
      first=false;
    }

  }else{
    frequency1=0;
    ECM_1_OFF;
    ECM_2_OFF;
    ECM_3_OFF;
    OLED_DrawString(0, 8,"     ");
    OLED_DrawString(42, 8, "     ");  
    OLED_DrawString(84, 8,"     ");
    OLED_DrawString(32, 8, "         ");
    OLED_DrawString(0, 16, "               ");
    OLED_DrawString(0, 24, "               ");
    OLED_DrawString(0, 32, "             ");
  }
  // sprintf(TxBuf, "Attention>>> %d   First>>> %d \n\r", attention, first);
}

// I'm do
bool trigger_ivent(){
  int was_sig=15;
  if (was_sig<12 && 800<ADC_read(inputSignal)){
    return true;
  }else{return false;}
  was_sig = ADC_read(inputSignal);
}

//------------------------------------------------------------------------------
int main()
{
  USART_Init(UBRR);
  Init_ADC();	
	I2C_Init();     
	OLED_Init();
	oled_clear_display();
  /* Set the direction of the pin as output */
  DDRB |= (1 << PB1);
  DDRB |= (1 << PB2);
  DDRB |= (1 << PB3);
  sei();
  while (1)
  {
    // Dynamically allocate memory for the array
    re = (signed char *)malloc(samples * sizeof(signed char));
    im = (signed char *)malloc(samples * sizeof(signed char));
    sample=(int*)malloc(samples * sizeof(int));
    if (trigger_ivent){
      for (int16_t i = 0; i < samples; i++)               // read 256 analog input samples from ADC
      {
        sample[i] = ADC_read(inputSignal);
        re[i] = sample[i] / 4 - 128;                      // scale the samples to fit within a char variable
        im[i] = 0;                                        // there are no imaginary samples associated with the time domain so set to 0
      };
    }
    free(sample);
    sample=NULL;
    fix_fft(re, im, 8, 0);                              // send the samples for FFT conversion, returning the real/imaginary results in the same arrays
    re[0]=0;                                            // don't touch it that's it works
    dat=(int*)malloc(size * sizeof(int));
    for (int16_t i = 0; i <size; i++)
    {
      dat[i] = sqrt(re[i] * re[i] + im[i] * im[i]);                   // frequency magnitude is the square root of the sum of the squares of the real and imaginary parts of a vector
      // display.drawLine(i * 2, ylim, i * 2, ylim - dat[i], WHITE);  // draw bars for each frequency bin from 0 Hz to 4.5 KHz
    }
    // After you're done using the array, free the allocated memory
    free(re);
    free(im);

    // Optionally, set the pointer to NULL after freeing
    re = NULL;
    im = NULL;
    for (int i = 0; i < size; ++i)
    {
      elements[i].value = dat[i];
      elements[i].originalIndex = i;
    }
    qsort(elements, size, sizeof(Element), compareByValue);
    ECM_active_control();
    frequency();
    mag_dB=20*log10(elements[size-1].value);
    TxBuf=(char*)malloc(130*sizeof(char));
    sprintf(TxBuf, "Freq>>> %4.f   OrigValue>>> %2d   Index>>> %2d   Mag>>> %3.2f\n\r", (double)frequency1, elements[size-1].value, elements[size-1].originalIndex, mag_dB);
    USART_Transmit_Text(TxBuf);
    // TxBuf=(char*)malloc(5*sizeof(char));
    // sprintf(TxBuf, "%d\n\r", ADC_read(inputSignal));
    // USART_Transmit_Text(TxBuf);
    free(TxBuf);
    TxBuf=NULL;
    free(dat);
    dat=NULL;
  }
}
