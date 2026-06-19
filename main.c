/*
 * File:   main.c
 * Author: boi-00110d
 *
 * Created on February 26, 2026, 8:26 AM
 */

// PIC18F452 Configuration Bit Settings

// 'C' source line config statements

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
#include "stdio.h"
#include "string.h"

#define _XTAL_FREQ 4000000

#define Relay1 LATEbits.LATE0 //Power 12V
#define Relay2 LATEbits.LATE1 //Programming cable
#define Relay3 LATEbits.LATE2
#define Relay4 LATBbits.LATB0
#define Relay5 LATBbits.LATB1
#define Relay6 LATBbits.LATB2

#define TCSOUT PORTCbits.RC2
#define TCS_S0 LATDbits.LATD0
#define TCS_S1 LATDbits.LATD1
#define TCS_S2 LATDbits.LATD3
#define TCS_S3 LATDbits.LATD2
#define TCSGND LATDbits.LATD6

unsigned int ccp_now;
unsigned int ccp_old;
unsigned int tcs_cycle;
unsigned char ccp_flag;
unsigned long averageTx = 0;
unsigned long averageRx = 0;
const unsigned char N = 22;
unsigned char bufData[N];
unsigned char lenBuff = 20;
unsigned char sys_states = 0;
char type;

void system_init(void) {
    ADCON1 = 0x0F;
    TRISE = 0x00;
    TRISB = 0x00;
    
    LATE = 0x00;
    LATB = 0x00;
}

void uart_init(void) {
    TRISCbits.TRISC6 = 0;
    TRISCbits.TRISC7 = 1;
    
    SPBRG = 25;
    TXSTA = 0x24;
    RCSTA = 0x90;
}

void send_uart(char text) {
    while(!PIR1bits.TXIF);
    TXREG = text;
}

void send_strUart(const char* str) {
    unsigned char i = 0;
    while(str[i] != '\0') {
        send_uart(str[i]);
        i++;
    }
}

void send_buffUart(const unsigned char* data, unsigned char lenBuff) {
    unsigned i = 0;
    if(data == NULL) {
        return;
    }
    for(i = 0; i < lenBuff; i++) {
        send_uart(data[i]);
    }
}

char recv_uart(void) {
    unsigned int time_out = 0;
    while(!PIR1bits.RCIF) {
        if(++time_out > 5000){
            return 0;
        }
        __delay_ms(1);
    }
    if(RCSTAbits.OERR) {
        RCSTAbits.CREN = 0;
        RCSTAbits.CREN = 1;
    }
    return RCREG;
}

char recv_buffUart(void) {
    unsigned int i = 0;
    memset(bufData, 0, sizeof(bufData));
    for(i = 0; i < lenBuff; i++) {
        bufData[i] = recv_uart();
    }
    if(bufData[0] != 0x41) {
        send_strUart("Buffer Fail\r\n");
        return 0;
    }
    return 1;
}

char cal_checkSum(unsigned char* buffer) {
    unsigned int i = 0;
    unsigned  char sum = 0;
    for(i = 0; i < lenBuff; i++) {
        if(i == 18) continue;
        sum += buffer[i];
    }
    buffer[18] = (unsigned )(0 - sum);
    return buffer[18];
}

char check_checkSum(const unsigned char* buffer, unsigned char len) {
    unsigned char i = 0;
    unsigned char sum = 0;
    unsigned  check = 0;
    for(i = 0; i < len; i++) {
        sum += buffer[i];
    }
    check = 0x100 - sum;
    if(check == 0) {
        return 1;
    }
    else {
        return 0;
    }
}

void tcs230_init(void) {
    TRISCbits.TRISC2 = 1;
    TRISDbits.TRISD0 = 0;
    TRISDbits.TRISD1 = 0;
    TRISDbits.TRISD2 = 0;
    TRISDbits.TRISD3 = 0;
    TRISDbits.TRISD6 = 0;
    
    TCSGND = 0;
    
    CCP1CON = 0b00000101;
    T1CON = 0x01;
    CCP1IE = 1;
    PEIE = 1;
    GIE = 1;
}

void __interrupt() ISR() {
    if(PIR1bits.CCP1IF) {
        ccp_now = CCPR1;
        tcs_cycle = ccp_now - ccp_old;
        ccp_old = ccp_now;
        ccp_flag = 1;
        PIR1bits.CCP1IF = 0;
    } 
    if(RCIF == 1) {
        if(recv_buffUart() == 1) {
            if(check_checkSum(bufData, lenBuff) != 0) {
                send_strUart("Checksum Fail\r\n");
            }
            else {
                sys_states = 1;
            }
        }
    }
}

unsigned long tcs230_getFreq() {
    unsigned int timeout = 0;
    ccp_flag = 0;
    while(ccp_flag == 0) {
        __delay_ms(1);
        if(++timeout > 5000) return 0;
    }
    if(tcs_cycle < 10) return 0;
    return (1000000UL/ tcs_cycle);
}

void tcs230_selRedled() {
    TCS_S2 = 0;
    TCS_S3 = 0;
}

void tcs230_selGreenled() {
    TCS_S2 = 1;
    TCS_S3 = 1;
}

void tcs230_calibration() {
    unsigned long freq_sample[10];
    unsigned long sum = 0;
    unsigned char i;
    
    type = recv_uart();
    __delay_ms(100);
    
    if(type == 'T') {
        tcs230_selGreenled();
        for(i = 0; i < 10; i++) {
            freq_sample[i] = tcs230_getFreq();
            sum += freq_sample[i];
        }
        averageTx = sum / 10;
    }
    else if(type == 'R') {
        tcs230_selRedled();
        for(i = 0; i < 10; i++) {
            freq_sample[i] = tcs230_getFreq();
            sum += freq_sample[i];
        }
        averageRx = sum / 10;
    }
    else {
        __delay_ms(100);
    }
}

unsigned char check_TXled() {
    unsigned long freqTx;
    unsigned long minLim;
    unsigned long maxLim;
    
    minLim = (unsigned long) (averageTx* 0.7);
    maxLim = (unsigned long) (averageTx* 1.3);
    
    tcs230_selGreenled();
    __delay_ms(200);
    
    for(unsigned char i = 0; i < 3; i++) {
        freqTx = tcs230_getFreq();
        if(minLim < freqTx && freqTx < maxLim)
            return 1;
    } 
    return 0;
}

unsigned char check_RXled() {
    unsigned long freqRx;
    unsigned long minLim;
    unsigned long maxLim;
    unsigned char sample = 12;
    unsigned char count = 0;
    unsigned char i = 0;
    
    minLim = (unsigned long) (averageRx* 0.7);
    maxLim = (unsigned long) (averageRx* 1.3);
    
    tcs230_selRedled();
    __delay_ms(100);
    
    for(i = 0; i < sample; i++) {
        freqRx = tcs230_getFreq();
        __delay_ms(100);
        
        if (minLim < freqRx && freqRx < maxLim) count++;
        __delay_ms(80);
    }
    if(count > 9) return 2;
    if(count > 3 && count < 9) return 1;
    return 0;
}

void Recv_Handle(unsigned char sys_states) {
    unsigned char recv_flag = 0;
    
    if(sys_states != 1) {
        memset(bufData, 0, sizeof(bufData));
        sys_states = 0;
    }
    else{
        send_strUart("Ready...\r\n");
        switch(bufData[1]){
            case 0x73:
            {
                bufData[5]=0x01;
                bufData[1]=0x00;
                bufData[2]=0x73;
                bufData[7]=0x07;
                bufData[8]=0x04;
                bufData[9]=0x01;
                bufData[11]=0x01;
            }break;
            case 0x30:
            {
                Relay2 = 1;
                __delay_ms(100);
                
                if(type == 'T') {
                    send_strUart("Programming TX...\r\n");
                    bufData[1] = 0x00;
                    bufData[2] = 0x30;
                    bufData[5] = 0x54;
                }
                if(type == 'R') {
                    send_strUart("Programming RX...\r\n");
                    bufData[1] = 0x00;
                    bufData[2] = 0x30;
                    bufData[5] = 0x52;
                }
                else{
                    bufData[1] = 0x00;
                    bufData[2] = 0x30;
                    break;
                }
            } break;
            case 0x31:
            {
                Relay2 = 0;
                Relay1 = 1;
                TCSGND = 1;
                __delay_ms(100);
                
                if(type == 'T') {
                    if(check_TXled() == 1) {
                        send_strUart("Green led on solid\r\n");
                        __delay_ms(100);
                        bufData[1] = 0x00;
                        bufData[2] = 0x31;
                        bufData[4] = 0x01;
                        bufData[5] = 0x54;
                    }
                    else{
                        send_strUart("Check TX led fail\r\n");
                        bufData[1] = 0x00;
                        bufData[2] = 0x31;
                        bufData[5] = 0x54;
                    }
                }
                if(type == 'R') {
                    if(check_RXled() == 2) {
                        send_strUart("Red led blink fast\r\n");
                        __delay_ms(100);
                        bufData[1] = 0x00;
                        bufData[2] = 0x31;
                        bufData[4] = 0x01;
                        bufData[5] = 0x52;
                    }
                    else {
                        send_strUart("Check RX led fail\r\n");
                        bufData[1] = 0x00;
                        bufData[2] = 0x31;
                        bufData[5] = 0x52;
                    }
                }   
            } break;
            case 0x32:
            {
                Relay2 = 1;
                Relay1 = 1;
                TCSGND = 1;
                __delay_ms(100);
                
                if(type == 'T') {
                    send_strUart("Activating TX...\r\n");
                    __delay_ms(100);
                    bufData[1] = 0x00;
                    bufData[2] = 0x32;
                    bufData[5] = 0x54;
                }
                if(type == 'R') {
                    send_strUart("Activating RX...\r\n");
                    __delay_ms(100);
                    bufData[1] = 0x00;
                    bufData[2] = 0x32;
                    bufData[5] = 0x52;
                }
            } break;
            case 0x33:
            {
                Relay2 = 1;
                Relay1 = 1;
                TCSGND = 1;
                
                if(type == 'T') {
                    if(check_TXled() == 1) {
                        send_strUart("PASS\r\n");
                        __delay_ms(100);
                        bufData[1] = 0x00;
                        bufData[2] = 0x33;
                        bufData[4] = 0x01;
                        bufData[5] = 0x54;
                    }
                    else {
                        send_strUart("FAIL\r\n");
                        __delay_ms(100);
                        bufData[1] = 0x00;
                        bufData[2] = 0x33;
                        bufData[5] = 0x54;
                     }
                }
                if(type == 'R') {
                    if(check_RXled() == 1) {
                        send_strUart("PASS\r\n");
                        __delay_ms(100);
                        bufData[1] = 0x00;
                        bufData[2] = 0x33;
                        bufData[4] = 0x01;
                        bufData[5] = 0x52;
                    }
                    else {
                        send_strUart("FAIL\r\n");
                        __delay_ms(100);
                        bufData[1] = 0x00;
                        bufData[2] = 0x33;
                        bufData[5] = 0x52;
                    }
                }
            } break;
            case 0x74:
            {
                Relay1 = 0;
                Relay2 = 0;
                TCSGND = 0;
                __delay_ms(100);
                bufData[1]=0x00;
                bufData[2]=0x74;
            } break;
            default:
            {
                recv_flag = 1;
            }break;
        }
        if(recv_flag == 0) {
            cal_checkSum(bufData);
            bufData[0] = 0x41; bufData[19] = 0x0D;
            send_buffUart(bufData, lenBuff);
        }
        
        memset(bufData, '\0', sizeof(bufData));
        sys_states = 0;
        recv_flag = 0;
    }
}

void main(void) {
    unsigned int timeout;
    unsigned int retest = 0;
    
    GIE = 1;
	PEIE = 1;
    
    system_init();
    uart_init();
    tcs230_init();
    timeout = 0;
    
    send_strUart("Ready...\r\n");
    while(1) {
        Relay1 = 0;
        Relay2 = 0;
        TCSGND = 0;
        __delay_ms(100);
        
        type = recv_uart();
        tcs230_calibration();
        
        Recv_Handle(sys_states);
    }
}
