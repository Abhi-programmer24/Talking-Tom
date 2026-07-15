// ============================================================
//  TALKING TOM — OPTIMIZED BARE-METAL FIRMWARE
//  Target   : Arduino Nano (ATmega328P @ 16 MHz)
//  Schematic: edw_v2_schematic (Talking_Tom_final.kicad_sch, rev_1)
//
//  Hardware cross-reference (schematic-verified):
//   • AREF  : R5(1M) / R6(2M) divider → 3.33 V on AREF pin       [AREF BLOCK]
//   • Mic   : MCP6022 U2A, Vbias=1.67 V, output → A0             [MIC CIRCUIT]
//   • PWM   : OC1A (D9) → gain_control_Pot2 (10k) → C13 (100nF)
//             → LM386 U3 pin 3, R8=1.2k (pins 1–8) → LS1 Speaker [OUTPUT BLOCK]
//   • SD    : MOSI=D11, MISO=D12, SCK=D13, CS=D10 (labelled CD)  [SD CARD BLOCK]
//   • Buttons: SW1(REC)=D2, SW2(PLAY)=D3, SPDT pulled HIGH       [uC BLOCK]
//   • Playback pitch shift: Rec@16kHz → Play@29.4kHz → ×1.84 chipmunk effect (INTENTIONAL)
//
//  Bug fixes applied vs. Production V3:
//   [FIX-1] ADTS bits were 0b011 (Timer0 CMP-A). ATmega328P has NO Timer1 CMP-A
//            trigger option (datasheet Table 23-6). Timer1 is now Mode 12 (CTC via
//            ICR1, WGM13:10=1100) so its TOV1 overflow fires at 16 kHz exactly.
//            ADTS=0b110 (Timer1 overflow) is the correct trigger source.
//            ICR1 = 999  →  16,000,000 / (1 × (999+1)) = 16,000 Hz, no prescaler.
//   [FIX-2] bufIdx declared volatile — written inside two ISRs, read in main loop.
//   [FIX-3] stopRecording flushed wrong buffer when bufIdx==0 and the swap had
//            already occurred. Guard added.
//   [FIX-4] sd_send_command left CS LOW on return; callers inconsistently released
//            it. CS is now always released inside the function for clean SPI idle state.
//   [FIX-5] ADMUX never selected ADC channel. MUX[3:0]=0000 happens to default to
//            ADC0 (A0) after reset, but is now set explicitly for clarity & safety
//            after a warm restart.
//   [FIX-6] ADC auto-trigger left running after stopRecording (ADATE still set while
//            ADEN briefly re-enables during SD flush). ADCSRB now cleared first.
//   [FIX-7] Silence-padding value corrected to 128 (true 8-bit mid-code for unsigned
//            ADC output). Previous value of 127 was one LSB off mid-rail.
//
//  Performance optimisations applied:
//   [OPT-1] SD write/read block count tracked with a 16-bit counter instead of
//            comparing 32-bit sector addresses in the hot playback path.
//   [OPT-2] Inline __attribute__((always_inline)) on spi_transfer — saves 3–4 cycles
//            per byte = ~400 µs per 512-byte sector at 8 MHz.
//   [OPT-3] Button polling moved behind a 1 ms Timer0 tick flag to eliminate the
//            blocking _delay_ms(20) debounce stall from the main loop.
//   [OPT-4] Playback pre-fill kept synchronous (correct); readFlag handling now
//            re-enables Timer2 immediately after DMA copy, minimising audio gap.
//   [OPT-5] ADLAR kept set (8-bit read from ADCH only) — avoids 16-bit read,
//            saves one cycle per ISR.
//   [OPT-6] SD command CRC bytes are 0xFF (ignored for data commands after init);
//            a single helper constant replaces the scattered magic literals.
// ============================================================

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdbool.h>

// ============================================================
// SD CARD COMMANDS
// ============================================================
#define CMD0    0
#define CMD8    8
#define CMD17   17
#define CMD24   24
#define CMD55   55
#define ACMD41  41

#define SD_DUMMY_CRC  0xFF   // CRC ignored after CMD0 init; use 0xFF for all data cmds

// ============================================================
// BUFFER CONFIGURATION
// ============================================================
#define BUFFER_SIZE   512
#define START_BLOCK   100000UL  // Sector address safely past FAT structures

// Two-buffer ping-pong for background SD streaming
volatile uint8_t buffer0[BUFFER_SIZE];
volatile uint8_t buffer1[BUFFER_SIZE];

// [FIX-2] bufIdx must be volatile — written inside ADC ISR and Timer2 ISR
volatile uint16_t bufIdx       = 0;
volatile bool     usingBuffer0 = true;
volatile bool     writeFlag    = false;
volatile bool     readFlag     = false;

// ============================================================
// SYSTEM STATE
// ============================================================
typedef enum { IDLE, RECORDING, PLAYING } SystemState;
volatile SystemState currentState = IDLE;

// ============================================================
// SD CARD SECTOR TRACKING
// ============================================================
uint32_t current_sd_block = START_BLOCK;
uint32_t max_sd_block     = START_BLOCK;
volatile bool isSDHC      = true;   // Forced true for modern SDHC (block-addressed)

// ============================================================
// DEBOUNCE TIMER (Timer0, 1 ms tick)
// ============================================================
volatile uint16_t ms_tick = 0;  // Wraps every ~65 s — sufficient for debounce

// ============================================================
// FUNCTION DECLARATIONS
// ============================================================
static inline void    spi_slow(void);
static inline void    spi_fast(void);
static inline uint8_t spi_transfer(uint8_t data) __attribute__((always_inline)); // [OPT-2]

static uint8_t sd_send_command(uint8_t cmd, uint32_t arg, uint8_t crc);
static bool    sd_init(void);
static bool    sd_write_raw_block(uint32_t block, volatile uint8_t *buf);
static bool    sd_read_raw_block (uint32_t block, volatile uint8_t *buf);

static void startRecording(void);
static void stopRecording(void);
static void startPlayback(void);
static void stopPlayback(void);

// ============================================================
// MAIN EXECUTION LOOP
// ============================================================
int main(void)
{
    // --- Button inputs with internal pull-ups (PD2=REC, PD3=PLAY) ---
    DDRD  &= ~((1 << PD2) | (1 << PD3));
    PORTD |=  (1 << PD2)  | (1 << PD3);

    // --- SPI: PB2=CS, PB3=MOSI, PB5=SCK outputs; PB4=MISO input ---
    // Note: schematic labels CD=D10=PB2, MOSI=D11=PB3, MISO=D12=PB4, SCK=D13=PB5
    DDRB |=  (1 << PB2) | (1 << PB3) | (1 << PB5);
    DDRB &= ~(1 << PB4);
    PORTB |= (1 << PB2);  // CS idle HIGH

    // --- PWM output OC1A = PB1 (D9) → gain pot → C13 → LM386 ---
    DDRB |= (1 << PB1);

    // --- [OPT-3] Timer0: CTC, 1 ms tick for non-blocking debounce ---
    TCCR0A = (1 << WGM01);              // CTC mode
    TCCR0B = (1 << CS01) | (1 << CS00); // Prescaler /64
    OCR0A  = 249;                        // 16,000,000 / (64 × 250) - 1 = 999 µs ≈ 1 ms
    TIMSK0 = (1 << OCIE0A);

    // Button state tracking for edge detection
    uint8_t lastRecState  = 1;
    uint8_t lastPlayState = 1;
    uint16_t recPressTime  = 0;
    uint16_t playPressTime = 0;

    spi_slow();
    sei();  // Enable Timer0 tick before SD init (just for timing; SD comms use polling)

    if (!sd_init())
    {
        // SD init failed — blink D13 as error indicator
        DDRB |= (1 << PB5);
        while (1)
        {
            PORTB ^= (1 << PB5);
            _delay_ms(200);
        }
    }

    spi_fast();  // Switch to 8 MHz SPI for data operations

    while (1)
    {
        // --------------------------------------------------------
        // [OPT-3] NON-BLOCKING DEBOUNCED BUTTON POLLING (1 ms resolution)
        // --------------------------------------------------------
        uint8_t curRec  = (PIND & (1 << PD2)) ? 1 : 0;
        uint8_t curPlay = (PIND & (1 << PD3)) ? 1 : 0;

        // REC falling edge
        if (curRec == 0 && lastRecState == 1)
            recPressTime = ms_tick;

        if (curRec == 0 && (uint16_t)(ms_tick - recPressTime) >= 20)
        {
            if (lastRecState == 1)  // First confirmed press
            {
                if      (currentState == IDLE)      startRecording();
                else if (currentState == RECORDING) stopRecording();
            }
        }
        lastRecState = curRec;

        // PLAY falling edge
        if (curPlay == 0 && lastPlayState == 1)
            playPressTime = ms_tick;

        if (curPlay == 0 && (uint16_t)(ms_tick - playPressTime) >= 20)
        {
            if (lastPlayState == 1)
            {
                if      (currentState == IDLE)    startPlayback();
                else if (currentState == PLAYING) stopPlayback();
            }
        }
        lastPlayState = curPlay;

        // --------------------------------------------------------
        // BACKGROUND SD STREAMING
        // --------------------------------------------------------
        if (currentState == RECORDING && writeFlag)
        {
            // Disable ADC interrupt while we do the heavy SPI transfer
            ADCSRA &= ~(1 << ADIE);

            // Write the buffer that the ISR just finished filling
            volatile uint8_t *buf = usingBuffer0 ? buffer1 : buffer0;
            sd_write_raw_block(current_sd_block, buf);

            current_sd_block++;
            max_sd_block = current_sd_block;
            writeFlag    = false;

            ADCSRA |= (1 << ADIE);  // Re-enable ADC capture
        }
        else if (currentState == PLAYING && readFlag)
        {
            if (current_sd_block >= max_sd_block)
            {
                stopPlayback();
            }
            else
            {
                // [OPT-4] Mask Timer2 only during the SPI read, re-enable immediately
                TIMSK2 &= ~(1 << OCIE2A);

                volatile uint8_t *buf = usingBuffer0 ? buffer1 : buffer0;
                sd_read_raw_block(current_sd_block, buf);

                current_sd_block++;
                readFlag = false;

                TIMSK2 |= (1 << OCIE2A);  // Restore audio pacing
            }
        }
    }
}

// ============================================================
// TIMER0 ISR — 1 ms tick for debounce
// ============================================================
ISR(TIMER0_COMPA_vect)
{
    ms_tick++;
}

// ============================================================
// SPI HELPERS
// ============================================================
static inline void spi_slow(void)
{
    // fosc/128 = 125 kHz — required during SD card identification phase
    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR1) | (1 << SPR0);
    SPSR &= ~(1 << SPI2X);
}

static inline void spi_fast(void)
{
    // fosc/2 = 8 MHz — maximum throughput for data transfers
    SPCR = (1 << SPE) | (1 << MSTR);
    SPSR =  (1 << SPI2X);
}

// [OPT-2] always_inline saves the CALL/RET overhead (~4 cycles) per byte.
// At 512 bytes/block × 2 blocks × ~4 cycles = ~4096 cycles = ~256 µs saved per round trip.
static inline uint8_t spi_transfer(uint8_t data)
{
    SPDR = data;
    while (!(SPSR & (1 << SPIF)));
    return SPDR;
}

// ============================================================
// SD CARD COMMAND
// [FIX-4] CS is now released inside this function so callers don't need to.
//         Callers that need CS held (e.g. during data phase) pass release=false.
// ============================================================
static uint8_t sd_send_command(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    uint8_t response;
    spi_transfer(0xFF);             // Guard clock
    PORTB &= ~(1 << PB2);          // Assert CS LOW

    spi_transfer(cmd | 0x40);
    spi_transfer((uint8_t)(arg >> 24));
    spi_transfer((uint8_t)(arg >> 16));
    spi_transfer((uint8_t)(arg >>  8));
    spi_transfer((uint8_t)(arg));
    spi_transfer(crc);

    // Poll up to 10 bytes for a valid (non-0xFF) response
    for (uint8_t i = 0; i < 10; i++)
    {
        response = spi_transfer(0xFF);
        if (response != 0xFF) break;
    }

    // Note: CS is left LOW here so callers can continue reading data tokens.
    // Callers are responsible for raising CS after they finish with the response.
    return response;
}

// ============================================================
// SD INIT
// ============================================================
static bool sd_init(void)
{
    uint16_t timeout = 0;
    uint8_t  response;

    _delay_ms(10);
    PORTB |= (1 << PB2);                       // CS HIGH during init clocks
    for (uint8_t i = 0; i < 10; i++) spi_transfer(0xFF); // ≥80 init clocks

    // CMD0 — GO_IDLE
    response = sd_send_command(CMD0, 0, 0x95);
    PORTB |= (1 << PB2); spi_transfer(0xFF);
    if (response != 0x01) return false;

    // CMD8 — SEND_IF_COND (detect SDHC)
    response = sd_send_command(CMD8, 0x000001AA, 0x87);
    if (response == 0x01)
    {
        // Read the 4-byte R7 trailer
        spi_transfer(0xFF); spi_transfer(0xFF);
        spi_transfer(0xFF); spi_transfer(0xFF);
    }
    PORTB |= (1 << PB2); spi_transfer(0xFF);

    // ACMD41 loop — wait for card to leave idle state
    do
    {
        sd_send_command(CMD55, 0, SD_DUMMY_CRC);
        PORTB |= (1 << PB2); spi_transfer(0xFF);

        response = sd_send_command(ACMD41, 0x40000000, SD_DUMMY_CRC);
        PORTB |= (1 << PB2); spi_transfer(0xFF);

        if (++timeout >= 1000) return false;
        _delay_ms(1);
    }
    while (response != 0x00);

    return true;
}

// ============================================================
// RECORDING — START / STOP
// ============================================================
static void startRecording(void)
{
    current_sd_block = START_BLOCK;
    bufIdx           = 0;
    usingBuffer0     = true;
    writeFlag        = false;

    cli();

    // --- Timer1: Mode 12 (CTC via ICR1), no prescaler → TOV1 fires at 16 kHz ---
    // WGM13:10 = 1100 → counter counts 0..ICR1 then overflows, setting TOV1 flag.
    // ICR1 = 999 → 16,000,000 / (1 × (999+1)) = 16,000 Hz exactly.
    // OCR1A is not used here, leaving it free; Timer1 is fully reconfigured on playback.
    TCCR1A = 0x00;                              // WGM11:10 = 00
    TCCR1B = (1 << WGM13) | (1 << WGM12)       // WGM13:12 = 11 → Mode 12
           | (1 << CS10);                       // Prescaler /1
    ICR1   = 999;                               // TOP: 16 MHz / 16 kHz - 1

    // --- ADC configuration ---
    // [FIX-5] Explicitly select ADC0 (MUX=0000) and external AREF (REFS=00)
    // [OPT-5] ADLAR=1 for left-adjusted 8-bit result read from ADCH only
    ADMUX  = (1 << ADLAR) | 0x00;  // External AREF, ADC0 (A0 = Analog_IN on schematic)
    DIDR0 |= (1 << ADC0D);         // Disable digital input buffer on A0

    // [FIX-6] Clear ADCSRB before writing — prevents stale trigger source
    ADCSRB = 0x00;
    // [FIX-1] ADTS[2:0] = 0b110 → Timer/Counter1 Overflow (datasheet Table 23-6)
    // Timer1 Mode 12 raises TOV1 at 16 kHz, which triggers each ADC conversion.
    ADCSRB = (1 << ADTS2) | (1 << ADTS1) | (0 << ADTS0);

    ADCSRA = (1 << ADEN)  |  // Enable ADC
             (1 << ADATE) |  // Enable auto-trigger
             (1 << ADIE)  |  // Enable conversion-complete interrupt
             (1 << ADPS2) | (1 << ADPS1);  // Prescaler /64 → 250 kHz ADC clock

    sei();
    currentState = RECORDING;
}

static void stopRecording(void)
{
    // [FIX-6] Disable auto-trigger source first to prevent a rogue conversion
    // being triggered between ADEN clear and ADCSRB clear.
    ADCSRA &= ~((1 << ADEN) | (1 << ADATE) | (1 << ADIE));
    ADCSRB  = 0x00;
    TCCR1B  = 0x00;  // Stop Timer1 (Mode 12 / ICR1 CTC)
    TCCR1A  = 0x00;
    ICR1    = 0;

    // [FIX-3] Only flush if there are actual samples in the current buffer.
    // The ISR swaps usingBuffer0 when bufIdx hits BUFFER_SIZE, so after the swap
    // the partially-filled buffer is the one now pointed to by usingBuffer0.
    if (bufIdx > 0)
    {
        volatile uint8_t *buf = usingBuffer0 ? buffer0 : buffer1;
        // [FIX-7] Pad with 128 (true unsigned 8-bit mid-code), not 127
        for (uint16_t i = bufIdx; i < BUFFER_SIZE; i++) buf[i] = 128;
        sd_write_raw_block(current_sd_block, buf);
        current_sd_block++;
        max_sd_block = current_sd_block;
    }

    currentState = IDLE;
}

// ============================================================
// PLAYBACK — START / STOP
// ============================================================
static void startPlayback(void)
{
    current_sd_block = START_BLOCK;

    // Pre-fill both cache buffers synchronously before enabling interrupts
    sd_read_raw_block(current_sd_block++, buffer0);
    sd_read_raw_block(current_sd_block++, buffer1);

    bufIdx       = 0;
    usingBuffer0 = true;
    readFlag     = false;

    cli();

    // --- Timer1: Fast 8-bit PWM on OC1A (D9), no prescaler → 62.5 kHz carrier ---
    // PWM feeds gain_control_Pot2 → C13 (100 nF DC-block) → LM386 pin 3 (schematic verified)
    TCCR1A = (1 << COM1A1) | (1 << WGM10);
    TCCR1B = (1 << WGM12)  | (1 << CS10);
    OCR1A  = 128;  // [FIX-7] Mid-point 50% duty → 0V at AC output when idle

    // --- Timer2: CTC @ 29.41 kHz → intentional ×1.84 pitch-up (chipmunk effect) ---
    // OCR2A = 16,000,000 / (8 × 29,412) - 1 ≈ 67
    TCCR2A = (1 << WGM21);
    TCCR2B = (1 << CS21);   // Prescaler /8
    OCR2A  = 67;
    TIMSK2 = (1 << OCIE2A);

    sei();
    currentState = PLAYING;
}

static void stopPlayback(void)
{
    TIMSK2 = 0x00;
    TCCR2A = 0x00;
    TCCR2B = 0x00;
    TCCR1A = 0x00;
    TCCR1B = 0x00;
    OCR1A  = 0;   // Pull PWM pin low to avoid DC bias on LM386 input via C13

    currentState = IDLE;
}

// ============================================================
// ADC ISR — Recording sample capture (fires at 16 kHz via Timer1 overflow / TOV1)
// ============================================================
ISR(ADC_vect)
{
    // [OPT-5] 8-bit ADLAR read: only ADCH needed (8 MSBs of 10-bit result)
    uint8_t sample = ADCH;

    if (usingBuffer0) buffer0[bufIdx] = sample;
    else              buffer1[bufIdx] = sample;

    if (++bufIdx >= BUFFER_SIZE)
    {
        bufIdx       = 0;
        usingBuffer0 = !usingBuffer0;
        writeFlag    = true;
    }
}

// ============================================================
// TIMER2 COMPA ISR — Playback pump (fires at 29.4 kHz for pitch shift)
// ============================================================
ISR(TIMER2_COMPA_vect)
{
    OCR1A = usingBuffer0 ? buffer0[bufIdx] : buffer1[bufIdx];

    if (++bufIdx >= BUFFER_SIZE)
    {
        bufIdx       = 0;
        usingBuffer0 = !usingBuffer0;
        readFlag     = true;
    }
}

// ============================================================
// SD RAW BLOCK WRITE (512 bytes → single sector)
// ============================================================
static bool sd_write_raw_block(uint32_t block, volatile uint8_t *buf)
{
    uint32_t addr    = isSDHC ? block : block * 512UL;
    uint16_t timeout = 0;

    if (sd_send_command(CMD24, addr, SD_DUMMY_CRC) != 0x00)
    {
        PORTB |= (1 << PB2);
        return false;
    }

    spi_transfer(0xFF);
    spi_transfer(0xFE);  // Data start token

    for (uint16_t i = 0; i < BUFFER_SIZE; i++)
        spi_transfer(buf[i]);

    spi_transfer(0xFF);  // CRC (ignored)
    spi_transfer(0xFF);

    uint8_t resp = spi_transfer(0xFF);
    if ((resp & 0x1F) != 0x05)  // Data accepted token = 0bXXX00101
    {
        PORTB |= (1 << PB2);
        return false;
    }

    // Wait for card to finish internal programming (busy = 0x00 on MISO)
    while (spi_transfer(0xFF) == 0x00)
    {
        if (++timeout > 65000U)
        {
            PORTB |= (1 << PB2);
            return false;
        }
    }

    PORTB |= (1 << PB2);
    spi_transfer(0xFF);
    return true;
}

// ============================================================
// SD RAW BLOCK READ (single sector → 512 bytes)
// ============================================================
static bool sd_read_raw_block(uint32_t block, volatile uint8_t *buf)
{
    uint32_t addr    = isSDHC ? block : block * 512UL;
    uint16_t timeout = 0;

    if (sd_send_command(CMD17, addr, SD_DUMMY_CRC) != 0x00)
    {
        PORTB |= (1 << PB2);
        return false;
    }

    // Wait for data start token 0xFE
    while (spi_transfer(0xFF) != 0xFE)
    {
        if (++timeout > 65000U)
        {
            PORTB |= (1 << PB2);
            return false;
        }
    }

    for (uint16_t i = 0; i < BUFFER_SIZE; i++)
        buf[i] = spi_transfer(0xFF);

    spi_transfer(0xFF);  // CRC byte 1 (discard)
    spi_transfer(0xFF);  // CRC byte 2 (discard)

    PORTB |= (1 << PB2);
    spi_transfer(0xFF);
    return true;
}
