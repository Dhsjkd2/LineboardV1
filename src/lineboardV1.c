#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
//#include "ws2812.pio.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/i2c_slave.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
//#include "FreeRTOS.h"
//#include "task.h" 
//#include "semphr.h"
// custom libraries
#include "multiplexer.h"

// defines
#define SLAVE_ADDR 0x34
#define MAXIMUM_NUM_NEOPIXELS 32
#define I2C_SDA 14
#define I2C_SCL 15
#define I2C_PORT i2c1
#define LINE_INPUT1 0
#define LINE_INPUT2 1
#define RX_BUFFER_MAX_SIZE 256
#define TX_BUFFER_MAX_SIZE 256
#define SS1 21
#define SS2 23
#define SS3 22
#define SS4 24
#define SS5 16
#define SS6 17
#define SS7 19
#define SS8 20
#define BLINKY_PIN 0
#define LED_FREQ 800000
#define RGB_LED_PIN 18
// data buffers
// realistically should be created dynamically, but use this for now
static uint8_t tx_buffer[TX_BUFFER_MAX_SIZE]; // TX buffer
static uint8_t rx_buffer[RX_BUFFER_MAX_SIZE]; // RX buffer
volatile uint8_t pointer_tx = 0; // Pointer for TX buffer
volatile uint8_t pointer_rx = 0; // Pointer for RX buffer
uint8_t size_tx = 0;
uint8_t size_rx = 0;

/*
SemaphoreHandle_t tx_buffer_sem = NULL;
SemaphoreHandle_t rx_buffer_sem = NULL;

// Semaphore macro functions
#define SEM_MAX_TIMEOUT_MS 50
#define TX_SEM_LOCK if(xSemaphoreTake(tx_buffer_sem, pdMS_TO_TICKS(SEM_MAX_TIMEOUT_MS))){
#define TX_SEM_UNLOCK xSemaphoreGive(tx_buffer_sem);}
#define RX_SEM_LOCK if(xSemaphoreTake(rx_buffer_sem, pdMS_TO_TICKS(SEM_MAX_TIMEOUT_MS))){
#define RX_SEM_UNLOCK xSemaphoreGive(rx_buffer_sem);}
*/
// STDIO macro functions
#define LOG(X) do{if(stdio_usb_connected()){printf(X);}}while(0);

// sensor angles
const float sense_pos[32] = {
    11.25f, 22.5f, 33.75f, 45.0f, 56.25f, 67.5f,
    78.75f, 90.0f, 101.25f, 112.5f, 123.75f, 135.0f, 
    146.25f, 157.5f, 168.75f, 180.0f, 191.25f, 202.5f,
    213.75f, 225.0f, 236.25f, 247.5f, 258.75f, 270.0f,
    281.25f, 292.5f, 303.75f, 315.0f, 326.25f, 337.5f,
    348.75f, 360.0f
};
// CRC table
static const uint8_t CRC_Table[] = {
    0x00,0x97,0xB9,0x2E,0xE5,0x72,0x5C,0xCB,
    0x5D,0xCA,0xE4,0x73,0xB8,0x2F,0x01,0x96,
    0xBA,0x2D,0x03,0x94,0x5F,0xC8,0xE6,0x71,
    0xE7,0x70,0x5E,0xC9,0x02,0x95,0xBB,0x2C,
    0xE3,0x74,0x5A,0xCD,0x06,0x91,0xBF,0x28,
    0xBE,0x29,0x07,0x90,0x5B,0xCC,0xE2,0x75,
    0x59,0xCE,0xE0,0x77,0xBC,0x2B,0x05,0x92,
    0x04,0x93,0xBD,0x2A,0xE1,0x76,0x58,0xCF,
    0x51,0xC6,0xE8,0x7F,0xB4,0x23,0x0D,0x9A,
    0x0C,0x9B,0xB5,0x22,0xE9,0x7E,0x50,0xC7,
    0xEB,0x7C,0x52,0xC5,0x0E,0x99,0xB7,0x20,
    0xB6,0x21,0x0F,0x98,0x53,0xC4,0xEA,0x7D,
    0xB2,0x25,0x0B,0x9C,0x57,0xC0,0xEE,0x79,
    0xEF,0x78,0x56,0xC1,0x0A,0x9D,0xB3,0x24,
    0x08,0x9F,0xB1,0x26,0xED,0x7A,0x54,0xC3,
    0x55,0xC2,0xEC,0x7B,0xB0,0x27,0x09,0x9E,
    0xA2,0x35,0x1B,0x8C,0x47,0xD0,0xFE,0x69,
    0xFF,0x68,0x46,0xD1,0x1A,0x8D,0xA3,0x34,
    0x18,0x8F,0xA1,0x36,0xFD,0x6A,0x44,0xD3,
    0x45,0xD2,0xFC,0x6B,0xA0,0x37,0x19,0x8E,
    0x41,0xD6,0xF8,0x6F,0xA4,0x33,0x1D,0x8A,
    0x1C,0x8B,0xA5,0x32,0xF9,0x6E,0x40,0xD7,
    0xFB,0x6C,0x42,0xD5,0x1E,0x89,0xA7,0x30,
    0xA6,0x31,0x1F,0x88,0x43,0xD4,0xFA,0x6D,
    0xF3,0x64,0x4A,0xDD,0x16,0x81,0xAF,0x38,
    0xAE,0x39,0x17,0x80,0x4B,0xDC,0xF2,0x65,
    0x49,0xDE,0xF0,0x67,0xAC,0x3B,0x15,0x82,
    0x14,0x83,0xAD,0x3A,0xF1,0x66,0x48,0xDF,
    0x10,0x87,0xA9,0x3E,0xF5,0x62,0x4C,0xDB,
    0x4D,0xDA,0xF4,0x63,0xA8,0x3F,0x11,0x86,
    0xAA,0x3D,0x13,0x84,0x4F,0xD8,0xF6,0x61,
    0xF7,0x60,0x4E,0xD9,0x12,0x85,0xAB,0x3C
};

uint8_t crc8f(uint8_t crc, size_t size, uint8_t* pBuffer){
    // the 'f' on the end doesn't mean float, it means FAST
    // taken from https://community.st.com/t5/stm32-mcus-security/calculate-crc-8/td-p/317187
    while(size--){
        crc = crc ^ *pBuffer++;
        crc = CRC_Table[crc & 0xFF];
    }
    return crc;
}

void i2c1_irq_handler(){
    uint32_t intr_stat = i2c1->hw->intr_stat; // Read the interrupt status register
    if(intr_stat & I2C_IC_INTR_STAT_R_RX_FULL_BITS){
        uint32_t value = i2c1->hw->data_cmd;
        if(value & I2C_IC_DATA_CMD_FIRST_DATA_BYTE_BITS){
            size_rx = (uint8_t) (value & I2C_IC_DATA_CMD_BITS);
        }else{
            rx_buffer[pointer_rx] = (uint8_t) (value & I2C_IC_DATA_CMD_BITS);
            pointer_rx = (pointer_rx + 1) % RX_BUFFER_MAX_SIZE; // prevent buffer overflowing here
        }
    }
    if(intr_stat & I2C_IC_INTR_STAT_R_RD_REQ_BITS){ // Need to make sure all data in the tx buffer are sent
        if(!(intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS)){
            if(size_tx > 0){
                if(pointer_tx < size_tx){ // If there is data to be sent, send the first byte and increment
                    i2c1->hw->data_cmd = (uint32_t) (tx_buffer[pointer_tx]); // Send the first byte with the length of the data
                    pointer_tx++; // reset the data buffer
                }else{
                    pointer_tx = 0;
                    i2c1->hw->clr_rd_req;
                }
            }
        }
        i2c1->hw->clr_rd_req; // clear read request interrupt
    }
    if(intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS){
        pointer_tx = 0;
        i2c1->hw->clr_tx_abrt;
    }
}

int main(){
    
    stdio_init_all();


    // initialise all peripherals needed
    // NEED THIS ORDER: Set slave mode, init i2c periph, then init GPIOs
    // bus config
    i2c_set_slave_mode(i2c1, true, SLAVE_ADDR);
    i2c_init(i2c1, 400 * 1000); // 400000 khz
    
    // i2c peripheral
    gpio_init(I2C_SDA);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_init(I2C_SCL);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SCL);
    
    
    // enable interrupts
    i2c1->hw->intr_mask = (I2C_IC_INTR_MASK_M_RD_REQ_BITS | I2C_IC_INTR_MASK_M_RX_FULL_BITS | I2C_IC_INTR_MASK_M_TX_ABRT_BITS);
    irq_set_exclusive_handler(I2C1_IRQ, i2c1_irq_handler);
    irq_set_enabled(I2C1_IRQ, true);
    irq_set_priority(I2C1_IRQ, 0); // Highest priority

    // ADC
    // Init ADC
    adc_init();
    adc_gpio_init(LINE_INPUT1);
    adc_gpio_init(LINE_INPUT2);
    // DO NOT SELECT THE INPUT HERE!!
    const float conversion_factor = 3.3f / (1 << 12); // For 3.3V vref, this will convert the ADC output to the voltage
    int linethreshold = 0;
    
    // initialise select pins
    gpio_init(SS1);
    gpio_set_dir(SS1, GPIO_OUT);
    gpio_init(SS2);
    gpio_set_dir(SS2, GPIO_OUT);
    gpio_init(SS3);
    gpio_set_dir(SS3, GPIO_OUT);
    gpio_init(SS4);
    gpio_set_dir(SS4, GPIO_OUT);
    gpio_init(SS5);
    gpio_set_dir(SS5, GPIO_OUT);
    gpio_init(SS6);
    gpio_set_dir(SS6, GPIO_OUT);
    gpio_init(SS7);
    gpio_set_dir(SS7, GPIO_OUT);
    gpio_init(SS8);
    gpio_set_dir(SS8, GPIO_OUT);

    // Data sems
    // Create them if they don't exist
    
    //if(rx_buffer_sem == NULL){rx_buffer_sem = xSemaphoreCreateMutex();}
    //if(tx_buffer_sem == NULL){tx_buffer_sem = xSemaphoreCreateMutex();}
    
    //LOG("Init complete... Starting main task!\n")

    // init RGB LEDs
    /*
    PIO pio = pio1;
    uint sm = 0;
    uint offset = pio_add_program(pio, &ws2812_program);
    ws2812_program_init(pio, sm, offset, RGB_LED_PIN, LED_FREQ, false);
    for(int i = 0; i < MAXIMUM_NUM_NEOPIXELS; i++){
        pio_sm_put_blocking(pio, sm, 0x00FF0000);
        printf("Sending PIO data!");
    }
    */
    gpio_init(BLINKY_PIN);
    gpio_set_dir(BLINKY_PIN, GPIO_OUT);
    uint32_t data_stream = 0;
    uint8_t checksum = 0;
    
    //finally, enable watchdog
    watchdog_enable(1500, 1);
    // To-do: put main loop
    uint8_t datas[4] = {'C', 'C', 'C', '\n'};
    for(;;){
        //Main Loop
        watchdog_update();
        checksum = 0;
        // Test code
        // Will echo the data sent from ESP32
        /*
        LOG("ON");
        gpio_put(BLINKY_PIN, 1);
        sleep_ms(200);
        LOG("OFF");
        gpio_put(BLINKY_PIN, 0);
        sleep_ms(200);
        */
        checksum = crc8f(0x00, 3, &datas[0]);
        datas[3] = checksum;
        if(size_tx == 0){
            memcpy(&tx_buffer[0], &datas[0], sizeof(datas)/sizeof(uint8_t));
            size_tx = sizeof(datas)/sizeof(uint8_t);
        }
        //Logic:
        //1. Toggles through all of the MUX pin configurations for BOTH multiplexers and saves them to a buffer
        //2. Process the value and copy to the dedicated RX and TX buffers
        //You don't need to manually transmit data, that is handled by the IRQ. The IRQ will just send whatever data is in the TX buffer unless it is empty, so do not partially copy data into it
        
        // contains a serialised data string where each bit corresponds to the status of a sensor unit
        // mux 1: SS1 - SS4
        adc_select_input(0); // Select the ADC pin to MUX 1
        for(uint8_t i = 0; i < 16; i++){
            gpio_put(SS1, select_configs[i][0]);
            gpio_put(SS2, select_configs[i][1]);
            gpio_put(SS3, select_configs[i][2]);
            gpio_put(SS4, select_configs[i][3]);
            // READ FUNCTION
            uint8_t detected = ((adc_read() * conversion_factor) > linethreshold) ? 1 : 0;
            data_stream |= ((uint32_t)detected << i);
        }
        
        // mux 2L SS5 - SS8
        adc_select_input(1); // Select the ADC pin to MUX 2
        for (uint8_t i = 0; i < 16; i++){
            gpio_put(SS5, select_configs[i][0]);
            gpio_put(SS6, select_configs[i][1]);
            gpio_put(SS7, select_configs[i][2]);
            gpio_put(SS8, select_configs[i][3]);
            // READ FUNC
            uint8_t detected = ((adc_read() * conversion_factor) > linethreshold) ? 1 : 0;
            data_stream |= ((uint32_t)detected << i + 15);
        }
        
        // after all processing:
        // Use memcpy() to move the data to the tx_buffer
        //TX_SEM_LOCK
        //memcpy();
        //TX_SEM_UNLOCK
        
        
    }
    return 0;
}

