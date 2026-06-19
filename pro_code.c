/*
 * File: main.c
 * Author: boi-00110d (refactored by Grok - Senior Embedded Engineer)
 * Created: March 2026
 * 
 * PIC18F452 - Máy test LED TX/RX với TCS230
 * Version: SENIOR - Robust, Clean, No infinite loop
 */
// CONFIG1H
#pragma config OSC = HS         // Oscillator Selection bits (HS oscillator)
#pragma config OSCS = OFF       // Oscillator System Clock Switch Enable bit (Oscillator system clock switch option is disabled (main oscillator is source))

// CONFIG2L
#pragma config PWRT = OFF       // Power-up Timer Enable bit (PWRT disabled)
#pragma config BOR = OFF         // Brown-out Reset Enable bit (Brown-out Reset enabled)
#pragma config BORV = 20        // Brown-out Reset Voltage bits (VBOR set to 2.0V)

// CONFIG2H
#pragma config WDT = OFF         // Watchdog Timer Enable bit (WDT enabled)
#pragma config WDTPS = 128      // Watchdog Timer Postscale Select bits (1:128)

// CONFIG3H
#pragma config CCP2MUX = OFF     // CCP2 Mux bit (CCP2 input/output is multiplexed with RC1)

// CONFIG4L
#pragma config STVR = OFF       // Stack Full/Underflow Reset Enable bit (Stack Full/Underflow will not cause RESET)
#pragma config LVP = OFF        // Low Voltage ICSP Enable bit (Low Voltage ICSP disabled)

// CONFIG5L
#pragma config CP0 = OFF        // Code Protection bit (Block 0 (000200-001FFFh) not code protected)
#pragma config CP1 = OFF        // Code Protection bit (Block 1 (002000-003FFFh) not code protected)
#pragma config CP2 = OFF        // Code Protection bit (Block 2 (004000-005FFFh) not code protected)
#pragma config CP3 = OFF        // Code Protection bit (Block 3 (006000-007FFFh) not code protected)

// CONFIG5H
#pragma config CPB = OFF        // Boot Block Code Protection bit (Boot Block (000000-0001FFh) not code protected)
#pragma config CPD = OFF        // Data EEPROM Code Protection bit (Data EEPROM not code protected)

// CONFIG6L
#pragma config WRT0 = OFF       // Write Protection bit (Block 0 (000200-001FFFh) not write protected)
#pragma config WRT1 = OFF       // Write Protection bit (Block 1 (002000-003FFFh) not write protected)
#pragma config WRT2 = OFF       // Write Protection bit (Block 2 (004000-005FFFh) not write protected)
#pragma config WRT3 = OFF       // Write Protection bit (Block 3 (006000-007FFFh) not write protected)

// CONFIG6H
#pragma config WRTC = OFF       // Configuration Register Write Protection bit (Configuration registers (300000-3000FFh) not write protected)
#pragma config WRTB = OFF       // Boot Block Write Protection bit (Boot Block (000000-0001FFh) not write protected)
#pragma config WRTD = OFF       // Data EEPROM Write Protection bit (Data EEPROM not write protected)

// CONFIG7L
#pragma config EBTR0 = OFF      // Table Read Protection bit (Block 0 (000200-001FFFh) not protected from Table Reads executed in other blocks)
#pragma config EBTR1 = OFF      // Table Read Protection bit (Block 1 (002000-003FFFh) not protected from Table Reads executed in other blocks)
#pragma config EBTR2 = OFF      // Table Read Protection bit (Block 2 (004000-005FFFh) not protected from Table Reads executed in other blocks)
#pragma config EBTR3 = OFF      // Table Read Protection bit (Block 3 (006000-007FFFh) not protected from Table Reads executed in other blocks)

// CONFIG7H
#pragma config EBTRB = OFF      // Boot Block Table Read Protection bit (Boot Block (000000-0001FFh) not protected from Table Reads executed in other blocks)

// #pragma config statements should precede project file includes.
// Use project enums instead of #define for ON and OFF.
#include <xc.h>
#include <pic18f452.h>
#include <stdint.h>
#include <stdbool.h>
#include "stdio.h"
#include "string.h"

#define _XTAL_FREQ 4000000UL

// ====================== PIN MACRO ======================
#define Relay1      LATEbits.LATE0   // Power 12V
#define Relay2      LATEbits.LATE1   // Programming cable
#define Relay3      LATEbits.LATE2
#define Relay4      LATBbits.LATB0
#define Relay5      LATBbits.LATB1
#define Relay6      LATBbits.LATB2

#define TCSOUT      PORTCbits.RC2
#define TCS_S0      LATDbits.LATD0
#define TCS_S1      LATDbits.LATD1
#define TCS_S2      LATDbits.LATD3
#define TCS_S3      LATDbits.LATD2
#define TCSGND      LATDbits.LATD6

// ====================== HẰNG SỐ ======================
#define UART_TIMEOUT_MS     5000U
#define MAX_RETRIES         3U
#define CALIB_SAMPLES       10U
#define CHECK_TX_SAMPLES    3U
#define CHECK_RX_SAMPLES    12U
#define FREQ_TOLERANCE_LOW  70U   // 70% 
#define FREQ_TOLERANCE_HIGH 130U  // 130%

// ====================== ENUM ======================
typedef enum {
    CMD_NONE = 0,
    CMD_TX   = 'T',
    CMD_RX   = 'R',
    CMD_DONE = 'D'
} Command_t;

// ====================== BIẾN GLOBAL (chỉ dùng cho ISR) ======================
volatile unsigned int  ccp_now   = 0;
volatile unsigned int  ccp_old   = 0;
volatile unsigned int  tcs_cycle = 0;
volatile uint8_t       ccp_flag  = 0;

static unsigned long   avg_tx    = 0;
static unsigned long   avg_rx    = 0;

// ====================== PROTOTYPE ======================
void system_init(void);
void uart_init(void);
void tcs230_init(void);

void send_char(char c);
void send_string(const char* str);

char     get_uart_char(uint16_t timeout_ms);
bool     wait_for_done(uint16_t timeout_ms);

void tcs230_sel_red(void);
void tcs230_sel_green(void);

bool     tcs230_calibrate(Command_t cmd);
unsigned long tcs230_get_freq(void);

bool     check_tx_led(void);
uint8_t  check_rx_led(void);   // 0=off, 1=blink slow, 2=blink fast

void process_tx(void);
void process_rx(void);

// ====================== INTERRUPT ======================
void __interrupt() ISR(void) {
    if (PIR1bits.CCP1IF) {
        ccp_now   = CCPR1;
        tcs_cycle = ccp_now - ccp_old;
        ccp_old   = ccp_now;
        ccp_flag  = 1;
        PIR1bits.CCP1IF = 0;
    }
}

// ====================== MAIN ======================
void main(void) {
    system_init();
    uart_init();
    tcs230_init();

    send_string("=== SYSTEM READY ===\r\n");

    while (1) {
        // Reset tất cả relay & sensor
        Relay1 = 0;
        Relay2 = 0;
        Relay3 = 0;
        Relay4 = 0;
        Relay5 = 0;
        Relay6 = 0;
        TCSGND = 0;
        __delay_ms(100);

        // Bật cáp lập trình
        Relay2 = 1;

        // Nhận lệnh T hoặc R (có timeout)
        char cmd_char = get_uart_char(UART_TIMEOUT_MS);
        if (cmd_char == '\0') {
            send_string("ERROR: Timeout waiting command\r\n");
            continue;
        }

        Command_t cmd = (cmd_char == 'T') ? CMD_TX :
                        (cmd_char == 'R') ? CMD_RX : CMD_NONE;

        if (cmd == CMD_NONE) {
            send_string("ERROR: Invalid command\r\n");
            continue;
        }

        // Calibration
        if (!tcs230_calibrate(cmd)) {
            send_string("ERROR: Calibration failed\r\n");
            continue;
        }

        // Xử lý theo lệnh
        if (cmd == CMD_TX) {
            process_tx();
        } else {
            process_rx();
        }
    }
}

// ====================== UART ======================
void uart_init(void) {
    TRISCbits.TRISC6 = 0;   // TX output
    TRISCbits.TRISC7 = 1;   // RX input

    SPBRG  = 25;            // 9600 baud @ 4MHz
    TXSTA  = 0x24;          // BRGH=1, TXEN=1
    RCSTA  = 0x90;          // SPEN=1, CREN=1
}

void send_char(char c) {
    while (!PIR1bits.TXIF);
    TXREG = c;
}

void send_string(const char* str) {
    while (*str) send_char(*str++);
}

char get_uart_char(uint16_t timeout_ms) {
    for (uint16_t i = 0; i < timeout_ms; i++) {
        if (PIR1bits.RCIF) {
            // Xử lý overrun (senior practice)
            if (RCSTAbits.OERR) {
                RCSTAbits.CREN = 0;
                RCSTAbits.CREN = 1;
            }
            return RCREG;
        }
        __delay_ms(1);
    }
    return '\0';   // timeout
}

bool wait_for_done(uint16_t timeout_ms) {
    uint16_t t = 0;
    while (t < timeout_ms) {
        char c = get_uart_char(1);           // poll mỗi 1ms
        if (c == CMD_DONE) return true;
        if (c != '\0') {
            // bỏ qua ký tự lạ (nếu host gửi thừa)
        }
        __delay_ms(1);
        t++;
    }
    send_string("ERROR: Timeout waiting 'D'\r\n");
    return false;
}

// ====================== TCS230 ======================
void tcs230_init(void) {
    TRISCbits.TRISC2 = 1;     // TCSOUT input
    TRISDbits.TRISD0 = 0;     // S0
    TRISDbits.TRISD1 = 0;     // S1
    TRISDbits.TRISD2 = 0;     // S3
    TRISDbits.TRISD3 = 0;     // S2
    TRISDbits.TRISD6 = 0;     // GND control

    TCSGND = 0;

    // CCP1 Capture mode + Timer1
    CCP1CON = 0b00000101;     // Every rising edge
    T1CON   = 0x01;           // Timer1 ON, 1:1 prescale
    CCP1IE  = 1;
    PEIE    = 1;
    GIE     = 1;
}

void tcs230_sel_red(void) {
    TCS_S2 = 0;
    TCS_S3 = 0;
}

void tcs230_sel_green(void) {
    TCS_S2 = 1;
    TCS_S3 = 1;
}

unsigned long tcs230_get_freq(void) {
    uint16_t timeout = 0;
    ccp_flag = 0;

    while (ccp_flag == 0) {
        __delay_ms(1);
        if (++timeout > 5000) return 0;
    }

    if (tcs_cycle < 10) return 0;
    return (1000000UL / tcs_cycle);
}

bool tcs230_calibrate(Command_t cmd) {
    unsigned long sum = 0;
    unsigned long freq;

    if (cmd == CMD_TX) {
        tcs230_sel_green();
        send_string("Calibrating GREEN (TX)...\r\n");
    } else {
        tcs230_sel_red();
        send_string("Calibrating RED (RX)...\r\n");
    }

    for (uint8_t i = 0; i < CALIB_SAMPLES; i++) {
        freq = tcs230_get_freq();
        if (freq == 0) return false;
        sum += freq;
        __delay_ms(50);
    }

    if (cmd == CMD_TX) {
        avg_tx = sum / CALIB_SAMPLES;
    } else {
        avg_rx = sum / CALIB_SAMPLES;
    }
    return true;
}

// ====================== CHECK LED ======================
bool check_tx_led(void) {
    unsigned long min_lim = avg_tx * FREQ_TOLERANCE_LOW / 100;
    unsigned long max_lim = avg_tx * FREQ_TOLERANCE_HIGH / 100;

    tcs230_sel_green();
    __delay_ms(200);

    for (uint8_t i = 0; i < CHECK_TX_SAMPLES; i++) {
        unsigned long f = tcs230_get_freq();
        if (f >= min_lim && f <= max_lim) return true;
    }
    return false;
}

uint8_t check_rx_led(void) {
    unsigned long min_lim = avg_rx * FREQ_TOLERANCE_LOW / 100;
    unsigned long max_lim = avg_rx * FREQ_TOLERANCE_HIGH / 100;

    tcs230_sel_red();
    __delay_ms(100);

    uint8_t count = 0;
    for (uint8_t i = 0; i < CHECK_RX_SAMPLES; i++) {
        unsigned long f = tcs230_get_freq();
        if (f >= min_lim && f <= max_lim) count++;
        __delay_ms(80);
    }

    if (count > 9) return 2;   // blink fast
    if (count > 3) return 1;   // blink slow
    return 0;
}

// ====================== PROCESS ======================
void process_tx(void) {
    send_string("Programming TX...\r\n");

    if (!wait_for_done(UART_TIMEOUT_MS)) return;

    Relay2 = 0;
    Relay1 = 1;
    TCSGND = 1;
    __delay_ms(100);

    uint8_t retries = 0;
    while (retries <= MAX_RETRIES) {
        if (check_tx_led()) {
            send_string("Green LED ON solid\r\n");
            __delay_ms(200);

            Relay2 = 1;
            send_string("Activating...\r\n");
            __delay_ms(200);

            if (!wait_for_done(UART_TIMEOUT_MS)) return;

            if (check_tx_led()) {
                send_string("PASS\r\n");
            } else {
                send_string("FAIL\r\n");
            }
            return;
        }

        retries++;
        if (retries > MAX_RETRIES) {
            send_string("End Test (TX retry max)\r\n");
            return;
        }
        __delay_ms(300);
    }
}

void process_rx(void) {
    send_string("Programming RX...\r\n");

    if (!wait_for_done(UART_TIMEOUT_MS)) return;

    Relay2 = 0;
    Relay1 = 1;
    TCSGND = 1;
    __delay_ms(100);

    uint8_t retries = 0;
    while (retries <= MAX_RETRIES) {
        uint8_t status = check_rx_led();

        if (status == 2) {                     // blink fast
            send_string("Red LED blink fast\r\n");
            __delay_ms(200);

            Relay2 = 1;
            send_string("Activating...\r\n");
            __delay_ms(200);

            if (!wait_for_done(UART_TIMEOUT_MS)) return;

            if (check_rx_led() == 1) {         // sau activate phải blink slow
                send_string("PASS\r\n");
            } else {
                send_string("FAIL\r\n");
            }
            return;
        }

        retries++;
        if (retries > MAX_RETRIES) {
            send_string("End Test (RX retry max)\r\n");
            return;
        }
        __delay_ms(300);
    }
}

// ====================== SYSTEM INIT ======================
void system_init(void) {
    ADCON1 = 0x0F;     // All digital I/O
    TRISE  = 0x00;
    TRISB  = 0x00;
    LATE   = 0x00;
    LATB   = 0x00;
}