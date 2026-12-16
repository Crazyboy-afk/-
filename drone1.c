#include <xc.h>
#include <pic18f4520.h>
#include <stdint.h>
#include <stdbool.h>
#pragma config OSC = INTIO67
#pragma config WDT = OFF
#pragma config PWRT = ON
#pragma config BOREN = ON
#pragma config PBADEN = OFF
#pragma config LVP = OFF
#pragma config MCLRE = ON
#pragma config FCMEN = OFF
#pragma config IESO = OFF
#define _XTAL_FREQ 8000000UL
#define MOTOR_COUNT 5U
// Physical PCA9685 channel for each logical motor M1..M5.
static const uint8_t motor_channel[MOTOR_COUNT] = {0U, 1U, 14U, 15U, 4U};
#define PCA_ADDR 0x40U
#define PRESCALE 3U
#define WAIT_LIMIT 2000U
static uint8_t duty[MOTOR_COUNT] = {0};
static uint8_t elapsed;
static bool ready=false;
static uint8_t retry_ticks=10;
static bool stop_warning=false;

static void system_init(void) {
    OSCTUNEbits.PLLEN=0; OSCCONbits.IRCF=7; OSCCONbits.SCS=2;
    while (!OSCCONbits.IOFS) {}
    ADCON1=0x0F; CMCON=7; TRISEbits.PSPMODE=0;
    LATDbits.LATD3=0; TRISDbits.TRISD3=0;
    CCP1CON=0; CCP2CON=0; INTCONbits.GIE=0; INTCONbits.PEIE=0;
}
static void uart_init(void) {
    TRISCbits.TRISC6=1; TRISCbits.TRISC7=1;
    RCSTA=0; TXSTA=0; BAUDCON=0;
    TXSTAbits.BRGH=1; BAUDCONbits.BRG16=1; SPBRGH=0; SPBRG=207;
    RCSTAbits.SPEN=1; TXSTAbits.TXEN=1; RCSTAbits.CREN=1;
}
static void putch_uart(char c) { while (!PIR1bits.TXIF) {} TXREG=c; }
static void text(const char *s) { while (*s) putch_uart(*s++); }
static void status(void) {
    for (uint8_t i=0;i<MOTOR_COUNT;i++) {
        uint8_t n=duty[i];
        putch_uart('M'); putch_uart('1'+i); putch_uart(':');
        if(n==100) text("100");
        else { if(n>=10) putch_uart('0'+n/10); putch_uart('0'+n%10); }
        putch_uart('%'); if(i+1<MOTOR_COUNT) text("  ");
    }
    text("\r\n");
}
static void i2c_init(void) {
    SSPCON1=0; SSPCON2=0; TRISCbits.TRISC3=1; TRISCbits.TRISC4=1;
    SSPSTAT=0x80; SSPADD=19; PIR1bits.SSPIF=0; PIR2bits.BCLIF=0;
    SSPCON1=0x28;
}
static bool idle(void) {
    for(uint16_t i=0;i<WAIT_LIMIT;i++) {
        if(PIR2bits.BCLIF) return false;
        if(!(SSPCON2&0x1F) && !(SSPSTAT&4)) return true;
        __delay_us(1);
    } return false;
}
static bool event(void) {
    for(uint16_t i=0;i<WAIT_LIMIT;i++) {
        if(PIR2bits.BCLIF) return false;
        if(PIR1bits.SSPIF) return true;
        __delay_us(1);
    } return false;
}
static bool op(uint8_t bits) {
    if(!idle()) return false;
    PIR1bits.SSPIF=0; SSPCON2=bits; return event();
}
static bool send(uint8_t v) {
    if(!idle()) return false;
    PIR1bits.SSPIF=0; SSPCON1bits.WCOL=0; SSPBUF=v;
    return !SSPCON1bits.WCOL && event() && !SSPCON2bits.ACKSTAT;
}
static bool write_regs(uint8_t reg,const uint8_t *p,uint8_t n) {
    if(!op(1)) return false;
    bool ok=send(PCA_ADDR<<1)&&send(reg);
    for(uint8_t i=0;i<n&&ok;i++) ok=send(p[i]);
    bool stop=op(4); return ok&&stop;
}
static bool wr(uint8_t reg,uint8_t v) { return write_regs(reg,&v,1); }
static bool rd(uint8_t reg,uint8_t *v) {
    if(!op(1)) return false;
    bool ok=send(PCA_ADDR<<1)&&send(reg)&&op(2)&&send((PCA_ADDR<<1)|1)&&op(8);
    if(ok) { *v=SSPBUF; ok=op(0x30); }
    bool stop=op(4); return ok&&stop;
}
static void encode(uint8_t n,uint8_t *p) {
    p[0]=p[1]=p[2]=p[3]=0;
    if(!n) p[3]=0x10;
    else if(n==100) p[1]=0x10;
    else { uint16_t x=(uint16_t)((4096UL*n+50UL)/100UL); p[2]=(uint8_t)x; p[3]=(uint8_t)(x>>8); }
}
static bool apply(const uint8_t *next) {
    uint8_t buf[4]; bool active=false;
    // Channels are not contiguous: write each motor to its own registers.
    // Stop changing outputs on the first failed transaction.
    for(uint8_t i=0;i<MOTOR_COUNT;i++) {
        encode(next[i],buf);
        if(!write_regs(0x06U+4U*motor_channel[i],buf,sizeof buf)) return false;
    }
    for(uint8_t i=0;i<MOTOR_COUNT;i++) { duty[i]=next[i]; if(duty[i]) active=true; }
    LATDbits.LATD3=active; return true;
}
static bool stop_all(void) { const uint8_t zero[MOTOR_COUNT]={0}; return apply(zero); }
static bool pca_init(void) {
    for(uint8_t i=0;i<MOTOR_COUNT;i++) if(!wr(0x09U+4U*motor_channel[i],0x10)) return false;
    if(!wr(0x00,0x30)||!wr(0x01,0x04)||!wr(0xFE,PRESCALE)) return false;
    if(!stop_all()||!wr(0x00,0x20)) return false;
    __delay_ms(5);
    return wr(0x00,0xA0)&&stop_all();
}
static void reload(void) {
    T1CONbits.TMR1ON=0; TMR1H=0x9E; TMR1L=0x58; PIR1bits.TMR1IF=0; T1CONbits.TMR1ON=1;
}
static void keep(void) { elapsed=0; reload(); }
// Do not report zero unless the write actually succeeded.
static void fault(void) {
    ready=false;
    retry_ticks=0;
    LATDbits.LATD3=0;
    i2c_init();
    // Individual FULL OFF writes do not depend on auto-increment.
    bool ok=true;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) {
        if(!wr(0x09U+4U*motor_channel[i],0x10)) ok=false;
    }
    if(ok) {
        for(uint8_t i=0;i<MOTOR_COUNT;i++) duty[i]=0;
    } else if(!stop_warning) {
        text("STOP FAILED: CUT POWER\r\n");
        stop_warning=true;
    }
}
static void service_tick(void) {
    if(!PIR1bits.TMR1IF) return;
    reload();
    if(!ready) {
        if(retry_ticks<10) retry_ticks++;
        return;
    }
    if(elapsed<40) elapsed++;
    if(elapsed>=40) for(uint8_t i=0;i<MOTOR_COUNT;i++) if(duty[i]) {
        if(stop_all()) status(); else fault();
        break;
    }
}
static uint8_t clamp(int n) { return n<0?0:n>100?100:(uint8_t)n; }
static bool command(char c) {
    const char up[]="QWERY", down[]="ASDFG", off[]="ZXCVB";
    uint8_t next[MOTOR_COUNT]; bool valid=false;
    if(c>='a'&&c<='z') c-='a'-'A';
    if(c=='K') { if(ready) keep(); return true; }
    if(c=='P') { if(ready) status(); else text("PWM NOT READY\r\n"); return true; }
    if(c=='T') { uint8_t v; text("BLUETOOTH OK\r\n");
        if(!ready) { text("PCA9685 NOT READY\r\n"); return true; }
        if(!rd(0xFE,&v)||v!=PRESCALE) { text("PCA9685 ERROR\r\n"); return false; }
        text("PCA9685 OK\r\n"); status(); return true; }
    for(uint8_t i=0;i<MOTOR_COUNT;i++) {
        next[i]=duty[i];
        if(c==up[i]) { next[i]=clamp((int)duty[i]+5); valid=true; }
        else if(c==down[i]) { next[i]=clamp((int)duty[i]-5); valid=true; }
        else if(c==off[i]) { next[i]=0; valid=true; }
        else if(c>='0'&&c<='9') { next[i]=(c-'0')*10; valid=true; }
        else if(c=='H') { next[i]=100; valid=true; }
        else if(c=='U'||c=='J'||c=='+'||c=='-') {
            next[i]=clamp((int)duty[i]+(c=='U'?5:c=='J'?-5:c=='+'?1:-1)); valid=true;
        }
    }
    if(!valid) return true;
    if(!ready) {
        if(c=='0') fault();
        text("PWM NOT READY\r\n"); return true;
    }
    if(!apply(next)) { text("PWM WRITE FAILED\r\n"); return false; }
    keep(); status(); return true;
}
// Keep UART command processing independent of PCA initialization.
void main(void) {
    system_init(); uart_init();
    __delay_ms(100);
    // Boot LED indicates PIC is running, not PWM success.
    for(uint8_t i=0;i<3;i++) {
        LATDbits.LATD3=1; __delay_ms(200);
        LATDbits.LATD3=0; __delay_ms(200);
    }
    uart_init(); T1CON=0xB0; keep();
    text("DRONE READY\r\n");
    for(;;) {
        service_tick();
        if(RCSTAbits.OERR) {
            RCSTAbits.CREN=0; RCSTAbits.CREN=1;
            if(ready) fault();
        }
        if(PIR1bits.RCIF) {
            bool bad=RCSTAbits.FERR; char c=RCREG;
            if(bad) { if(ready) fault(); }
            else if(!command(c)) fault();
        }
        if(!ready && retry_ticks>=10) {
            retry_ticks=0;
            i2c_init();
            if(pca_init()) {
                ready=true; stop_warning=false; keep();
                text("PCA9685 READY\r\n"); status();
            } else {
                fault();
            }
        }
    }
}
