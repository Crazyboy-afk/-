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
#define BTN_UP PORTBbits.RB0
#define BTN_DOWN PORTBbits.RB1
#define BTN_STOP PORTBbits.RB2
#define CMD_UP 'U'
#define CMD_DOWN 'J'
#define CMD_STOP '0'
#define CMD_KEEP 'K'
#define DEBOUNCE_TICKS 20U
#define REPEAT_TICKS 200U
#define KEEP_TICKS 1000U

// Shared between ISR and main. Single-byte flags are atomic on PIC18.
static volatile uint8_t pending_button = 0;
static volatile bool pending_stop = false;
static volatile bool pending_keep = false;
static volatile bool stop_active = false;
static volatile uint16_t keep_count = 0;

// Used only by the ISR after initialization.
static bool button_active = true;
static uint8_t previous_button = 0;
static uint8_t stable_button = 0;
static uint8_t debounce_count = 0;
static uint16_t repeat_count = 0;

static uint8_t Read_Button(void)
{
    uint8_t pins = PORTB;
    if (!(pins & 0x04U) || !(pins & 0x03U)) return CMD_STOP;
    if (!(pins & 0x01U)) return CMD_UP;
    if (!(pins & 0x02U)) return CMD_DOWN;
    return 0;
}

static void SYSTEM_Initialize(void)
{
    INTCON = 0;
    INTCON3 = 0;
    RCONbits.IPEN = 0;
    OSCTUNEbits.PLLEN = 0;
    OSCCONbits.IRCF = 7;
    OSCCONbits.SCS = 2;
    while (!OSCCONbits.IOFS) {}
    ADCON1 = 0x0F;
    CMCON = 0x07;
    TRISB |= 0x07;
    INTCON2bits.RBPU = 0;
    TRISEbits.PSPMODE = 0;
    LATDbits.LATD3 = 0;
    TRISDbits.TRISD3 = 0;
}

static void UART_Initialize(void)
{
    TRISCbits.TRISC6 = 1;
    TRISCbits.TRISC7 = 1;
    RCSTA = 0; TXSTA = 0; BAUDCON = 0;
    TXSTAbits.BRGH = 1;
    BAUDCONbits.BRG16 = 1;
    SPBRGH = 0; SPBRG = 207;
    RCSTAbits.SPEN = 1;
    TXSTAbits.TXEN = 1;
    RCSTAbits.CREN = 1;
    PIE1bits.TXIE = 0;
    PIE1bits.RCIE = 0;
}

static void UART_Write(uint8_t c)
{
    while (!PIR1bits.TXIF) {}
    TXREG = c;
}

static void Timer0_Reload(void)
{
    // 8 MHz / 4 / 8 = 250 kHz; 250 counts = 1 ms nominal.
    TMR0H = 0xFF;
    TMR0L = 0x06;
    INTCONbits.TMR0IF = 0;
}

static void Interrupt_Initialize(void)
{
    INTCON2bits.INTEDG0 = 0;
    INTCON2bits.INTEDG1 = 0;
    INTCON2bits.INTEDG2 = 0;
    INTCONbits.INT0IF = 0;
    INTCON3bits.INT1IF = 0;
    INTCON3bits.INT2IF = 0;
    INTCONbits.INT0IE = 1;
    INTCON3bits.INT1IE = 1;
    INTCON3bits.INT2IE = 1;
    T0CON = 0x02; // 16-bit, internal clock, prescale 1:8, off
    Timer0_Reload();
    INTCONbits.TMR0IE = 1;
    T0CONbits.TMR0ON = 1;
    INTCONbits.GIE = 1;
}

static void Request_Stop(void)
{
    stop_active = true;
    pending_stop = true;
    pending_button = 0;
    pending_keep = false;
    repeat_count = 0;
    keep_count = 0;
}

static void Request_Button(uint8_t c)
{
    if (!stop_active && !pending_stop) {
        pending_button = c;
        pending_keep = false;
        keep_count = 0;
    }
}

static void Button_Tick(void)
{
    uint8_t raw = Read_Button();
    LATDbits.LATD3 = (raw != 0);
    if (raw == CMD_STOP && !stop_active) Request_Stop();

    if (raw != previous_button) {
        previous_button = raw;
        debounce_count = 0;
    } else if (debounce_count < DEBOUNCE_TICKS) {
        debounce_count++;
    }

    if (debounce_count >= DEBOUNCE_TICKS) {
        if (raw != stable_button) {
            stable_button = raw;
            repeat_count = 0;
            if (raw == CMD_UP || raw == CMD_DOWN) Request_Button(raw);
        }
        if (raw == 0 && stable_button == 0) {
            stop_active = false;
            button_active = false;
            repeat_count = 0;
            return;
        }
    }

    if (stop_active) {
        if (++repeat_count >= REPEAT_TICKS) Request_Stop();
    } else if (raw == stable_button &&
               (raw == CMD_UP || raw == CMD_DOWN)) {
        if (++repeat_count >= REPEAT_TICKS) {
            repeat_count = 0;
            Request_Button(raw);
        }
    } else {
        repeat_count = 0;
    }
}

void __interrupt() ISR(void)
{
    bool edge = false;
    if (INTCONbits.INT0IE && INTCONbits.INT0IF) {
        INTCONbits.INT0IF = 0; edge = true;
    }
    if (INTCON3bits.INT1IE && INTCON3bits.INT1IF) {
        INTCON3bits.INT1IF = 0; edge = true;
    }
    if (INTCON3bits.INT2IE && INTCON3bits.INT2IF) {
        INTCON3bits.INT2IF = 0; edge = true;
    }
    if (edge) {
        button_active = true;
        if (Read_Button() == CMD_STOP && !stop_active) Request_Stop();
    }
    if (INTCONbits.TMR0IE && INTCONbits.TMR0IF) {
        Timer0_Reload();
        if (button_active) Button_Tick();
        if (!stop_active && ++keep_count >= KEEP_TICKS) {
            keep_count = 0;
            pending_keep = true;
        }
    }
}

static bool Valid_Command(uint8_t c)
{
    if (c >= '0' && c <= '9') return true;
    switch (c) {
        case 'Q': case 'A': case 'Z':
        case 'W': case 'S': case 'X':
        case 'E': case 'D': case 'C':
        case 'R': case 'F': case 'V':
        case 'Y': case 'G': case 'B':
        case 'U': case 'J': case '+': case '-': case 'H':
        case 'T': case 'P': case 'K': return true;
        default: return false;
    }
}

// Called only from main; no blocking UART operations in ISR.
static void Service_UART(void)
{
    static uint8_t key = 0;
    static bool have_key = false;
    if (RCSTAbits.OERR) {
        RCSTAbits.CREN = 0;
        RCSTAbits.CREN = 1;
        INTCONbits.GIE = 0;
        pending_stop = true;
        pending_button = 0;
        pending_keep = false;
        have_key = false;
        INTCONbits.GIE = 1;
    }
    if (!have_key && PIR1bits.RCIF) {
        bool bad = RCSTAbits.FERR;
        key = RCREG;
        if (key >= 'a' && key <= 'z') key -= 'a' - 'A';
        have_key = !bad && Valid_Command(key);
    }
    // Never wait for TX inside the critical section.
    // A pending stop takes priority over every other command.
    INTCONbits.GIE = 0;
    if (stop_active || pending_stop) have_key = false;
    if (PIR1bits.TXIF) {
        if (pending_stop) {
            TXREG = CMD_STOP;
            pending_stop = false;
            pending_button = 0;
            pending_keep = false;
            keep_count = 0;
        } else if (!stop_active) {
            if (have_key && key == CMD_STOP) {
                TXREG = key;
                have_key = false;
                pending_button = 0;
                pending_keep = false;
                keep_count = 0;
            } else if (pending_button) {
                TXREG = pending_button;
                pending_button = 0;
                pending_keep = false;
                keep_count = 0;
            } else if (have_key) {
                TXREG = key;
                have_key = false;
                pending_keep = false;
                keep_count = 0;
            } else if (pending_keep) {
                TXREG = CMD_KEEP;
                pending_keep = false;
                keep_count = 0;
            }
        }
    }
    INTCONbits.GIE = 1;
}

void main(void)
{
    SYSTEM_Initialize();
    UART_Initialize();
    for (uint8_t i = 0; i < 3U; i++) {
        LATDbits.LATD3 = 1; __delay_ms(200);
        LATDbits.LATD3 = 0; __delay_ms(200);
    }
    RCSTAbits.CREN = 0;
    RCSTAbits.CREN = 1;
    UART_Write(CMD_STOP);
    Interrupt_Initialize();
    while (1) Service_UART();
}
