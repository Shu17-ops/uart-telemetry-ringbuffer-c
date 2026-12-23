#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <time.h>

#define RING_SIZE   64
#define FRAME_LEN   8
#define NUM_PACKETS 120

// 1. Lock-Free Circular Ring Buffer (Simulates Hardware UART RX FIFO)
typedef struct {
    int16_t buf[RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    uint32_t overflow_count;
} RingBuffer;

void rb_init(RingBuffer *rb) {
    rb->head = 0; rb->tail = 0; rb->overflow_count = 0;
}

bool rb_push_isr(RingBuffer *rb, int16_t sample) {
    uint16_t next = (rb->head + 1) & (RING_SIZE - 1);
    if (next == rb->tail) {
        rb->overflow_count++;
        return false; // Buffer full
    }
    rb->buf[rb->head] = sample;
    rb->head = next;
    return true;
}

bool rb_pop(RingBuffer *rb, int16_t *out) {
    if (rb->head == rb->tail) return false; // Buffer empty
    *out = rb->buf[rb->tail];
    rb->tail = (rb->tail + 1) & (RING_SIZE - 1);
    return true;
}

// 2. Fixed-Point 1st-Order IIR Low-Pass Filter: y[n] = (3*y[n-1] + x[n]) >> 2
int16_t iir_lowpass_q(int16_t x, int16_t *state) {
    int32_t y = ((int32_t)(*state) * 3 + (int32_t)x) >> 2;
    *state = (int16_t)y;
    return *state;
}

// 3. Quantized INT8 TinyML Fault Classifier (8-sample window -> Healthy vs Fault)
int8_t run_int8_fault_detector(const int8_t window[FRAME_LEN]) {
    static const int8_t weights[FRAME_LEN] = {12, 18, 25, 30, 30, 25, 18, 12};
    int32_t acc = -1800; // Quantized bias threshold
    for (int i = 0; i < FRAME_LEN; i++) {
        acc += (int32_t)window[i] * (int32_t)weights[i];
    }
    return (acc > 0) ? 1 : 0; // 1 = FAULT DETECTED, 0 = HEALTHY
}

int main(void) {
    RingBuffer uart_rx;
    rb_init(&uart_rx);

    int16_t iir_state = 0;
    int8_t  adc_frame[FRAME_LEN];
    int     frame_idx = 0;
    int     frames_processed = 0, faults_detected = 0;

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    // Simulate 120 incoming UART ADC samples (first 60 healthy + noise, next 60 fault surge)
    for (int n = 0; n < NUM_PACKETS; n++) {
        int16_t base_signal = (n < 60) ? 10 : 45; // Fault surge starts at packet 60
        int16_t hf_noise    = (n % 2 == 0) ? 6 : -6;
        int16_t raw_adc     = base_signal + hf_noise;

        // Simulated UART RX Interrupt pushes raw sample into Ring Buffer
        rb_push_isr(&uart_rx, raw_adc);

        // Main Firmware Loop pops sample, runs IIR DSP filter, and feeds TinyML frame
        int16_t sample;
        while (rb_pop(&uart_rx, &sample)) {
            int16_t filtered = iir_lowpass_q(sample, &iir_state);
            adc_frame[frame_idx++] = (int8_t)filtered;

            if (frame_idx == FRAME_LEN) {
                int8_t status = run_int8_fault_detector(adc_frame);
                frames_processed++;
                if (status == 1) faults_detected++;
                frame_idx = 0;
            }
        }
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    double total_us = (t1.tv_sec - t0.tv_sec) * 1e6 + (t1.tv_nsec - t0.tv_nsec) / 1e3;

    printf("\n=== EMBEDDED UART RING-BUFFER + IIR DSP + INT8 TINYML FIRMWARE ===\n");
    printf("Total UART ADC Samples Ingested : %d\n", NUM_PACKETS);
    printf("Ring Buffer Overflows           : %u\n", uart_rx.overflow_count);
    printf("8-Sample DSP Frames Processed   : %d\n", frames_processed);
    printf("Hardware Fault Frames Triggered : %d / %d (Fault window: 7 frames)\n", faults_detected, frames_processed);
    printf("End-to-End Firmware Runtime     : %.2f us (%.3f us/sample)\n", total_us, total_us / NUM_PACKETS);
    return 0;
}
