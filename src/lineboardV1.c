#include <stdio.h>
#include <math.h>
#include <stdlib.h>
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
/*
void i2c1_irq_handler(){
    uint32_t intr_stat = i2c1->hw->intr_stat; // Read the interrupt status register
    uint8_t rx_size = 0;
    if(intr_stat & I2C_IC_RAW_INTR_STAT_STOP_DET_BITS){
        stop_det = true;
        pointer_tx = 0;
        tx_size = 0;
        i2c1->hw->clr_stop_det;
        return;
    }
    if(intr_stat & I2C_IC_RAW_INTR_STAT_START_DET_BITS){
        start_det = true;
        i2c1->hw->clr_start_det;
    }
    if(intr_stat & I2C_IC_INTR_STAT_R_RX_FULL_BITS){
        uint32_t value = i2c1->hw->data_cmd;
        if(value & I2C_IC_DATA_CMD_FIRST_DATA_BYTE_BITS){
            rx_size = (uint8_t) (value & I2C_IC_DATA_CMD_BITS);
        }else{
            rx_buffer[pointer_rx] = (uint8_t) (value & I2C_IC_DATA_CMD_BITS);
            pointer_rx = (pointer_rx + 1) % RX_BUFFER_MAX_SIZE; // prevent buffer overflowing here
        }
    }
    if(intr_stat & I2C_IC_INTR_STAT_R_RD_REQ_BITS){ // Need to make sure all data in the tx buffer are sent
        if(!(intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS)){
            if(pointer_tx < tx_size){ // If there is data to be sent, send the first byte and increment
                i2c1->hw->data_cmd = (uint32_t) (tx_buffer[pointer_tx]); // Send the first byte with the length of the data
                pointer_tx++; // reset the data buffer
            }else{
                i2c1->hw->data_cmd = (uint32_t) 'A'; // dummy data if there is nothing to send.
            }
        }
        i2c1->hw->clr_rd_req; // clear read request interrupt
    }
    if(intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS){
        abrt_reason = i2c1->hw->tx_abrt_source;
        pointer_tx = 0;
        i2c1->hw->clr_tx_abrt;
    }
}
*/
void i2c1_irq_handler(i2c_inst_t *i2c, i2c_slave_event_t event){
    switch(event){
        case I2C_SLAVE_RECEIVE:
            rx_buffer[pointer_rx] = i2c_read_byte_raw(i2c);
            pointer_rx = (pointer_rx + 1) % RX_BUFFER_MAX_SIZE;
            break;
        case I2C_SLAVE_REQUEST:
            if(size_tx > 0){
                i2c_write_byte_raw(i2c, tx_buffer[pointer_tx]);
                pointer_tx = (pointer_tx + 1) % TX_BUFFER_MAX_SIZE;
                size_tx--;
            }
            break;
        default:
            break;
    }
}

int main(){
    
    stdio_init_all();


    // initialise all peripherals needed
    // i2c peripheral
    i2c_init(i2c1, 400 * 1000); // 400000 khz
    gpio_init(I2C_SDA);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_init(I2C_SCL);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SCL);
    //i2c_slave_init(i2c1, SLAVE_ADDR, &i2c1_irq_handler);
    

    // ADC
    // Init ADC
    adc_init();
    adc_gpio_init(LINE_INPUT1);
    adc_gpio_init(LINE_INPUT2);
    // DO NOT SELECT THE INPUT HERE!!
    const float conversion_factor = 3.3f / (1 << 12); // For 3.3V vref, this will convert the ADC output to the voltage
    int linethreshold = 0;
    /*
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
    */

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
    
    //finally, enable watchdog
    watchdog_enable(1500, 1);
    // To-do: put main loop
    uint8_t datas[] = {'A', 'B', 'C'};
    for(;;){
        //Main Loop
        watchdog_update();
        // Test code
        // Will echo the data sent from ESP32
        LOG("ON");
        gpio_put(BLINKY_PIN, 1);
        sleep_ms(200);
        LOG("OFF");
        gpio_put(BLINKY_PIN, 0);
        sleep_ms(200);
        if(size_tx > 0){
            memcpy(&tx_buffer[0], &datas[0], sizeof(datas)/sizeof(uint8_t));
            size_tx = sizeof(datas)/sizeof(uint8_t);
        }
        //Logic:
        //1. Toggles through all of the MUX pin configurations for BOTH multiplexers and saves them to a buffer
        //2. Process the value and copy to the dedicated RX and TX buffers
        //You don't need to manually transmit data, that is handled by the IRQ. The IRQ will just send whatever data is in the TX buffer unless it is empty, so do not partially copy data into it
        
        // contains a serialised data string where each bit corresponds to the status of a sensor unit
        // mux 1: SS1 - SS4
        /*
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
        */
        // after all processing:
        // Use memcpy() to move the data to the tx_buffer
        //TX_SEM_LOCK
        //memcpy();
        //TX_SEM_UNLOCK
        
        
    }
    return 0;
}

