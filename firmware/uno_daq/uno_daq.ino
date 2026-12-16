
#include <Arduino.h>
#include <avr/interrupt.h>


const uint8_t EMG_PIN = A1;
const uint8_t EMG_ADC_CHANNEL = 1;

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


volatile SamplePair sampleBuffer[BUFFER_SIZE];

volatile uint8_t bufferHead = 0;
volatile uint8_t bufferTail = 0;


volatile uint8_t adcBusy = 0;

volatile uint16_t activeSequence = 0;
volatile uint16_t sequenceCounter = 0;


volatile uint16_t missedTimerTriggers = 0;
volatile uint16_t droppedPairs = 0;


ISR(TIMER1_COMPA_vect) {

    uint16_t currentSequence = sequenceCounter++;

    if (adcBusy) {
        missedTimerTriggers++;
        return;
    }

    adcBusy = 1;
    activeSequence = currentSequence;

    ADCSRA |= _BV(ADSC);
}


ISR(ADC_vect) {

    uint8_t lowByte = ADCL;
    uint8_t highByte = ADCH;

    uint16_t adcValue =
        ((uint16_t)highByte << 8) | lowByte;

    uint8_t nextHead =
        (bufferHead + 1) & BUFFER_MASK;

    if (nextHead != bufferTail) {

        sampleBuffer[bufferHead].sequence =
            activeSequence;

        sampleBuffer[bufferHead].ch1 =
            adcValue;

        sampleBuffer[bufferHead].ch2 = 0;

        bufferHead = nextHead;

    } else {
        droppedPairs++;
    }

    adcBusy = 0;
}


void initADC() {

    ADMUX = _BV(REFS0) | EMG_ADC_CHANNEL;

    DIDR0 |= _BV(ADC1D);

    ADCSRA =
        _BV(ADEN)  |
        _BV(ADIE)  |
        _BV(ADPS2) |
        _BV(ADPS1) |
        _BV(ADPS0);

    ADCSRB = 0;
}


void initTimer1() {

    uint8_t previousStatus = SREG;

    cli();

    TCCR1A = 0;
    TCCR1B = 0;

    TCNT1 = 0;

    OCR1A = 124;

    TIFR1 = _BV(OCF1A);

    TIMSK1 = _BV(OCIE1A);

    TCCR1B =
        _BV(WGM12) |
        _BV(CS11)  |
        _BV(CS10);

    SREG = previousStatus;
}


bool popSample(SamplePair &sample) {

    uint8_t tail = bufferTail;

    if (tail == bufferHead) {
        return false;
    }

    sample.sequence = sampleBuffer[tail].sequence;
    sample.ch1 = sampleBuffer[tail].ch1;
    sample.ch2 = sampleBuffer[tail].ch2;

    bufferTail = (tail + 1) & BUFFER_MASK;

    return true;
}


uint8_t calculateChecksum(const uint8_t *data) {

    uint8_t checksum = 0;

    for (uint8_t i = 0; i < 7; i++) {
        checksum ^= data[i];
    }

    return checksum;
}


void sendPacket(const SamplePair &sample) {

    uint8_t packet[PACKET_SIZE];

    packet[0] = PACKET_HEADER;

    packet[1] = sample.sequence & 0xFF;
    packet[2] = sample.sequence >> 8;

    packet[3] = sample.ch1 & 0xFF;
    packet[4] = sample.ch1 >> 8;

    packet[5] = sample.ch2 & 0xFF;
    packet[6] = sample.ch2 >> 8;

    packet[7] = calculateChecksum(packet);

    Serial.write(packet, PACKET_SIZE);
}


void setup() {

    pinMode(EMG_PIN, INPUT);

    Serial.begin(SERIAL_BAUD);

    initADC();

    initTimer1();
}


void loop() {

    if (Serial.availableForWrite() >= PACKET_SIZE) {

        SamplePair sample;

        if (popSample(sample)) {
            sendPacket(sample);
        }
    }
}

