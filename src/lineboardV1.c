#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "lib/nanopb/pb_encode.h"
#include "lib/nanopb/pb_decode.h"
#include "lib/nanopb/pb_common.h"
// custom libraries
#include "multiplexer.h"
#include "lib/nanopb/linedatapacket.pb.h"

// defines
#define SLAVE_ADDR 0x2D
#define I2C_SDA 15
#define I2C_SCL 14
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
// Declare the bits in the registers we use
#define I2C_DATA_CMD_FIRST_BYTE 0x00000800
#define I2C_DATA_CMD_DATA       0x000000ff
#define I2C_INTR_STAT_READ_REQ  0x00000020
#define I2C_INTR_STAT_RX_FULL   0x00000004
#define I2C_INTR_MASK_READ_REQ  0x00000020
#define I2C_INTR_MASK_RX_FULL   0x00000004
#define I2C_INTR_MASK_M_START_DET 0x00000400
#define I2C_INTR_MASK_M_RESTART_DET 0x00001000
#define TEST_MODE
// I2C Hardware registers
volatile uint32_t * const I2C0_DATA_CMD = (volatile uint32_t * const) (I2C0_BASE + 0x10);
volatile uint32_t * const I2C0_INTR_STAT = (volatile uint32_t * const) (I2C0_BASE + 0x1c);
volatile uint32_t * const I2C0_INTR_MASK = (volatile uint32_t * const) (I2C0_BASE + 0x30);
volatile uint32_t * const I2C0_CLR_RD_REQ = (volatile uint32_t * const) (I2C0_BASE + 0x50);
// data buffers
// realistically should be created dynamically, but use this for now
static uint8_t* tx_buffer; // TX buffer
static uint8_t rx_buffer[RX_BUFFER_MAX_SIZE]; // RX buffer
uint8_t pointer_tx = 0; // Pointer for TX buffer
uint8_t pointer_rx = 0; // Pointer for RX buffer
uint8_t tx_size = 0;

SemaphoreHandle_t tx_buffer_sem = NULL;
SemaphoreHandle_t rx_buffer_sem = NULL;

// Semaphore macro functions
#define SEM_MAX_TIMEOUT_MS 50
#define TX_SEM_LOCK if(xSemaphoreTake(tx_buffer_sem, pdMS_TO_TICKS(SEM_MAX_TIMEOUT_MS))){
#define TX_SEM_UNLOCK xSemaphoreGive(tx_buffer_sem);}
#define RX_SEM_LOCK if(xSemaphoreTake(rx_buffer_sem, pdMS_TO_TICKS(SEM_MAX_TIMEOUT_MS))){
#define RX_SEM_UNLOCK xSemaphoreGive(rx_buffer_sem);}

// STDIO macro functions
#define LOG(X) do{if(stdio_usb_connected()){printf(X);}}while(0);

// sensor angles
const float sense_pos[] = {
    11.25f, 22.5f, 33.75f, 45.0f, 56.25f, 67.5f,
    78.75f, 90.0f, 101.25f, 112.5f, 123.75f, 135.0f, 
    146.25f, 157.5f, 168.75f, 180.0f, 191.25f, 202.5f,
    213.75f, 225.0f, 236.25f, 247.5f, 258.75f, 270.0f,
    281.25f, 292.5f, 303.75f, 315.0f, 326.25f, 337.5f,
    348.75f, 360.0f
};
/*
void i2c0_irq_handler(){
    uint32_t intr_stat = i2c0->hw->intr_stat; // Read the interrupt status register
    uint8_t size_rx;
    if(intr_stat & I2C_IC_INTR_STAT_R_RX_FULL_BITS){
        uint32_t data = i2c0->hw->data_cmd; // Read the data from the I2C register
        if(data & I2C_IC_DATA_CMD_FIRST_DATA_BYTE_BITS){
            size_rx = (uint8_t) (data & I2C_IC_DATA_CMD_DAT_BITS); // First byte is the length of the data to be sent in bytes
            rx_buffer = (uint8_t*) calloc(size_rx, sizeof(uint8_t)); // Allocate memory for the RX buffer
        }else{
            rx_buffer[pointer_rx] = (uint8_t) (data & I2C_IC_DATA_CMD_DAT_BITS); // Read the data into the RX buffer
            pointer_rx++;
        }
    }
    if(intr_stat & I2C_IC_INTR_STAT_R_RD_REQ_BITS){ // Need to make sure all data in the tx buffer are sent
        if(pointer_tx > 0){ // If there is data to be sent, send all of it
            i2c0->hw->data_cmd = tx_size;
            for(int i = 0; i < pointer_tx; i++){ // FiFo
                i2c0->hw->data_cmd = (uint8_t) (tx_buffer[pointer_tx]); // Send the first byte with the length of the data
            }
            i2c0->hw->clr_rd_req; // clear read request interrupt
            pointer_tx = 0; // reset the data buffer
        }
    }
}
*/

void i2c0_irq_handler(){
    uint32_t intr_stat = *I2C0_INTR_STAT; // Read the interrupt status register
    uint8_t size_rx;
    if(intr_stat & I2C_INTR_STAT_RX_FULL){
        uint32_t data = *I2C0_DATA_CMD; // Read the data from the I2C register
        if(data & I2C_DATA_CMD_FIRST_BYTE){
            size_rx = (uint8_t) (data & I2C_DATA_CMD_DATA); // First byte is the length of the data to be sent in bytes
        }else{
            RX_SEM_LOCK
            rx_buffer[pointer_rx] = (uint8_t) (data & I2C_DATA_CMD_DATA); // Read the data into the RX buffer
            RX_SEM_UNLOCK
            pointer_rx++;
        }
    }
    if(intr_stat & I2C_INTR_STAT_READ_REQ){ // Need to make sure all data in the tx buffer are sent
        if(pointer_tx > 0){ // If there is data to be sent, send all of it
            *I2C0_DATA_CMD = tx_size;
            TX_SEM_LOCK
            for(int i = 0; i < pointer_tx; i++){ // FiFo
                *I2C0_DATA_CMD = (uint8_t) (tx_buffer[i]); // Send the first byte with the length of the data
            }
            TX_SEM_UNLOCK
            *I2C0_CLR_RD_REQ; // clear read request interrupt
            pointer_tx = 0; // reset the data buffer
        }
    }
}

static void main_task(void* pParameters){
    // initialise all peripherals needed
    // i2c peripheral
    i2c_init(i2c0, 400000); // 400000 khz
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA); // note, there are external 10k pullups, but this can still be enabled
    gpio_pull_up(I2C_SCL);
    i2c_set_slave_mode(i2c0, true, SLAVE_ADDR); // turn to slave mode

    // Interrupts
    // Mask the interrupts we want in the intr register
    *I2C0_INTR_MASK = (uint32_t) (I2C_INTR_STAT_RX_FULL) | (I2C_INTR_MASK_READ_REQ);
    // Enable I2C IRQ
    irq_set_exclusive_handler(I2C0_IRQ, i2c0_irq_handler); // Link our ISR
    irq_set_enabled(I2C0_IRQ, true);
    
    // WDT
    // Enable watchdog timer
    //watchdog_enable(250, 1); // Needs to be fed every 250ms

    // Config settings
    LineConfig current_settings = LineConfig_init_zero;

    // ADC
    // Init ADC
    adc_init();
    adc_gpio_init(LINE_INPUT1);
    adc_gpio_init(LINE_INPUT2);
    // DO NOT SELECT THE INPUT HERE!!
    const float conversion_factor = 3.3f / (1 << 12); // For 3.3V vref, this will convert the ADC output to the voltage
    int linethreshold = 0;

    // Data sems
    // Create them if they don't exist
    if(rx_buffer_sem == NULL){
        rx_buffer_sem = xSemaphoreCreateMutex();
    }
    if(tx_buffer_sem == NULL){
        tx_buffer_sem = xSemaphoreCreateMutex();
    }
    LOG("Init complete... Starting main task!\n")
    #if defined(TEST_MODE)
    gpio_init(BLINKY_PIN);
    gpio_set_dir(BLINKY_PIN, GPIO_OUT);
    #endif
    
    // To-do: put main loop
    for(;;){
        //Main Loop
        //watchdog_update();
        LOG("Running\n")
        // Test code
        // Will echo the data sent from ESP32
        #ifndef TEST_MODE
            goto main_loop;
        #endif
        gpio_put(BLINKY_PIN, 1);
        gpio_put(BLINKY_PIN, 0);
        RX_SEM_LOCK
        TX_SEM_LOCK
        for(int i = pointer_rx; i >= 0; i--){
            printf("Recieved value: 0x%x", rx_buffer[i]);
            tx_buffer[pointer_tx] = rx_buffer[i];
            pointer_tx ++;
        }
        TX_SEM_UNLOCK
        RX_SEM_UNLOCK
        main_loop: ;
        /*
         // Feed the watch dog
        if(watchdog_caused_reboot()){
            // If last reboot cause by watch dog, error handling here
        }

        if(pointer_rx != 0){
            // Means we have read something! Most likely config files
            // Time to decode!
        }
        
        //Logic:
        //1. Toggles through all of the MUX pin configurations for BOTH multiplexers and saves them to a buffer
        //2. Process the value and copy to the dedicated RX and TX buffers
        //You don't need to manually transmit data, that is handled by the IRQ. The IRQ will just send whatever data is in the TX buffer unless it is empty, so do not partially copy data into it
        
       uint32_t data_stream = 0; // contains a serialised data string where each bit corresponds to the status of a sensor unit
        // mux 1: SS1 - SS4
        adc_select_input(0); // Select the ADC pin to MUX 1
        for(uint8_t i = 0; i < 16; i++){
            gpio_put(SS1, select_configs[i][0]);
            gpio_put(SS2, select_configs[i][1]);
            gpio_put(SS3, select_configs[i][2]);
            gpio_put(SS4, select_configs[i][3]);
            // READ FUNCTION
            uint8_t detected = ((adc_read() * conversion_factor) > linethreshold) ? 1 : 0;
            (data_stream << i) | detected; // set the ith sensor to be this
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
            (data_stream << i + 15) | detected; // set the ith sensor to be this
        }
        
        // after all processing:
        // Use memcpy() to move the data to the tx_buffer
        TX_SEM_LOCK
        //memcpy();
        TX_SEM_UNLOCK
        */
    }
}

int main(){
    stdio_init_all();
    while (!stdio_usb_connected()) {
        sleep_ms(10);
    }
    LOG("Starting main task!\n");
    xTaskCreate(main_task, "main", 4196, NULL, configMAX_PRIORITIES-1, NULL);
    vTaskStartScheduler();
    for(;;){
        tight_loop_contents();
    }
    
    return 0;
}