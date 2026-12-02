#include <Arduino.h>
#include <avr/interrupt.h>

// CONFIGURATION:

const uint8_t CH1_PIN = A0;
const uint8_t CH2_PIN = A1;

const uint8_t ADC_CH1 = 0;
const uint8_t ADC_CH2 = 1;

const uint32_t SERIAL_BAUD = 250000;

const uint8_t PACKET_HEADER = 0xA5;
const uint8_t PACKET_SIZE = 8;

const uint8_t BUFFER_SIZE = 16;
const uint8_t BUFFER_MASK = BUFFER_SIZE - 1;


struct SamplePair {
    uint16_t sequence;
    uint16_t ch1;
    uint16_t ch2;
};


// GLOBAL VARs:

// Sample Buffer
volatile SamplePair sampleBuffer[BUFFER_SIZE];

volatile uint8_t bufferHead = 0; // Index For the new sample
volatile uint8_t bufferTail = 0; // Index For the out/read sample


// ADC State
volatile uint8_t adcBusy = 0; // Is the ADC Working now?
volatile uint8_t currentChannel = ADC_CH1;

volatile uint16_t activeSequence = 0; 
volatile uint16_t sequenceCounter = 0; // gen num for every EVENT 0 --> 124

uint16_t ch1Sample = 0;


// Diagnostic Counters
volatile uint16_t missedTimerTriggers = 0; // we got an event but adcBusy = 1
volatile uint16_t droppedPairs = 0;

// 4. TIMER 1 INTERRUPT:

ISR(TIMER1_COMPA_vect) {

    uint16_t currentSequence = sequenceCounter++;

    // Prevent starting a new acquisition
    // if the previous one is still running.
    if (adcBusy) {
        missedTimerTriggers++;
        return;
    }

    adcBusy = 1;

    activeSequence = currentSequence;

    currentChannel = ADC_CH1;

    // Select ADC Channel 0 (A0)
    ADMUX = (ADMUX & 0xF0) | ADC_CH1;

    // Start ADC Conversion
    ADCSRA |= _BV(ADSC);
}

// ADC INTERRUPT

ISR(ADC_vect) {

    // Read ADC result (10-bit)
    uint8_t lowByte = ADCL;
    uint8_t highByte = ADCH;

    uint16_t adcValue =
        ((uint16_t)highByte << 8) | lowByte;


    // Channel 1 completed
    if (currentChannel == ADC_CH1) {

        ch1Sample = adcValue;

        currentChannel = ADC_CH2;

        // Select ADC Channel 1 (A1)
        ADMUX = (ADMUX & 0xF0) | ADC_CH2;

        // Start second conversion
        ADCSRA |= _BV(ADSC);

    }

    // Channel 2 completed
    else {

        uint8_t nextHead =
            (bufferHead + 1) & BUFFER_MASK;

        // Check Buffer Availability
        if (nextHead != bufferTail) {

            sampleBuffer[bufferHead].sequence =
                activeSequence;

            sampleBuffer[bufferHead].ch1 =
                ch1Sample;

            sampleBuffer[bufferHead].ch2 =
                adcValue;

            // Publish completed sample pair
            bufferHead = nextHead;

        }

        else {
            // Buffer is full
            droppedPairs++;
        }

        // Acquisition completed
        adcBusy = 0;
    }
}

// ADC INITIALIZATION

void initADC() {

    // AVcc Reference, Channel A0
    ADMUX = _BV(REFS0);

    // Disable Digital Input Buffers on A0/A1
    DIDR0 |= _BV(ADC0D) | _BV(ADC1D);

    // Enable ADC
    // Enable ADC Interrupt
    // ADC Prescaler = 128

    ADCSRA =
        _BV(ADEN)  |
        _BV(ADIE)  |
        _BV(ADPS2) |
        _BV(ADPS1) |
        _BV(ADPS0);

    // Software-triggered ADC conversions
    ADCSRB = 0;
}

// TIMER 1 INITIALIZATION

void initTimer1() {

    uint8_t previousStatus = SREG; // Reg has CPU State (Global Interrupt Enable Bit)

    cli(); // Disanle CPU Interrupts

    // Reset Timer1 Configuration
    TCCR1A = 0; // Timer Settings
    TCCR1B = 0; // Mode and Prescaler Settings

    // Reset Counter
    TCNT1 = 0;

    // Compare Value
    OCR1A = 124;

    // Clear Pending Compare Flag
    TIFR1 = _BV(OCF1A);

    // Enable CPU Interrupts
    TIMSK1 = _BV(OCIE1A); // Output Compare A Match Interrupt Enable

    // CTC Mode
    // Prescaler = 64
    TCCR1B =
        _BV(WGM12) | // CTC Mode
        _BV(CS11)  | // Prescaler
        _BV(CS10);   // Prescaler

    // Restore Previous Interrupt State
    SREG = previousStatus;
}


// BUFFER READER

bool popSample(SamplePair &sample) {

    uint8_t tail = bufferTail;

    // Buffer Empty
    if (tail == bufferHead) {
        return false;
    }

    // Copy the oldest available sample pair
    sample.sequence = sampleBuffer[tail].sequence;
    sample.ch1 = sampleBuffer[tail].ch1;
    sample.ch2 = sampleBuffer[tail].ch2;

    // Move Read Index
    bufferTail = (tail + 1) & BUFFER_MASK;

    return true;
}

// 9. CHECKSUM

uint8_t calculateChecksum(const uint8_t *data) {

    uint8_t checksum = 0;

    for (uint8_t i = 0; i < 7; i++) {
        checksum ^= data[i];
    }

    return checksum;
}

// 10. PACKET BUILDER

void sendPacket(const SamplePair &sample) {

    uint8_t packet[PACKET_SIZE];

    // Header
    packet[0] = PACKET_HEADER;

    // Sequence ID
    packet[1] = sample.sequence & 0xFF;
    packet[2] = sample.sequence >> 8;

    // Channel 1
    packet[3] = sample.ch1 & 0xFF;
    packet[4] = sample.ch1 >> 8;

    // Channel 2
    packet[5] = sample.ch2 & 0xFF;
    packet[6] = sample.ch2 >> 8;

    // Checksum
    packet[7] = calculateChecksum(packet);

    // Send Binary Packet
    Serial.write(packet, PACKET_SIZE);
}


void setup() {

    pinMode(CH1_PIN, INPUT);
    pinMode(CH2_PIN, INPUT);

    Serial.begin(SERIAL_BAUD);

    initADC();

    initTimer1();
}

void loop() {

    // Check if Serial TX Buffer
    // has enough space for one packet.

    if (Serial.availableForWrite() >= PACKET_SIZE) {

        SamplePair sample;

        if (popSample(sample)) {

            sendPacket(sample);

        }
    }

}
