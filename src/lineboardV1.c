#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "ws2812.pio.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/i2c_slave.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
#include "hardware/sync.h"
//#include "FreeRTOS.h"
//#include "task.h" 
//#include "semphr.h"
#include "multiplexer.h"

/* -- DEFINES -- */
#define I2C1_PERIPHERAL_ADDR 0x30
#define MAXIMUM_NUM_NEOPIXELS 32
#define I2C_SDA 14
#define I2C_SCL 15
#define LINE_INPUT1 0
#define LINE_INPUT2 1
#define RX_BUFFER_MAX_SIZE 256
#define TX_BUFFER_MAX_SIZE 9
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
#define RED_DEFAULT 0x0000FF00
#define GREEN_DEFAULT 0x00FF0000
#define BLUE_DEFAULT 0x000000FF
#define CONFIG_PACKET_SIZE 9
#define LINE_DATA_PACKET_SIZE 9
#define MAX_BLOBS_SIZE 32

/* -- DATA BUFFERS -- */
volatile uint8_t tx_buffer[TX_BUFFER_MAX_SIZE]; // TX buffer
volatile uint8_t rx_buffer[RX_BUFFER_MAX_SIZE]; // RX buffer
volatile uint8_t pointer_tx = 0; // Pointer for TX buffer
volatile uint8_t pointer_rx = 0; // Pointer for RX buffer
volatile uint8_t size_tx = 0;
volatile uint8_t size_rx = 0;

/* -- TYPEDEFS -- */
typedef struct {
    uint8_t color[4];
    float line_threshold;
}config_settings_t;

typedef struct{
    float line[2]; // {line_dir, line_dist};
    uint8_t checksum; // CRC8
}linedata_t;

/* -- FREERTOS SHIT --  */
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

/* -- MACROS -- */

#define LOG(X) do{if(stdio_usb_connected()){printf(X);}}while(0);
#define HEX_DUMP_LINE(label, buffer, len) do {                              \
    printf("%s (%zu): ", label, (size_t)(len));                             \
    for (size_t _i = 0; _i < (size_t)(len); _i++)                           \
        printf("%02X ", ((const uint8_t *)(buffer))[_i]);                  \
    printf("| ");                                                           \
    for (size_t _i = 0; _i < (size_t)(len); _i++) {                         \
        char _c = ((const uint8_t *)(buffer))[_i];                          \
        printf("%c", (_c >= 32 && _c <= 126) ? _c : '.');                   \
    }                                                                       \
    printf("\n");                                                           \
} while (0)
#define SET_LEDS(COLOUR, CNT) do{for(int j = 0; j < CNT; j++){pio_sm_put_blocking(rgb_pio, sm, COLOUR << 8);}}while(0);

/* -- CONSTANTS -- */
static const float sense_pos[32] = {
    11.25f, 22.5f, 33.75f, 45.0f, 56.25f, 67.5f,
    78.75f, 90.0f, 101.25f, 112.5f, 123.75f, 135.0f, 
    146.25f, 157.5f, 168.75f, 180.0f, 191.25f, 202.5f,
    213.75f, 225.0f, 236.25f, 247.5f, 258.75f, 270.0f,
    281.25f, 292.5f, 303.75f, 315.0f, 326.25f, 337.5f,
    348.75f, 360.0f
};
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


/* -- FUNCTION DEFINITIONS -- */

void i2c1_irq_handler(){
    uint32_t intr_stat = i2c1->hw->intr_stat; // Read the interrupt status register

    if(intr_stat & I2C_IC_INTR_STAT_R_RX_FULL_BITS){
        while(i2c1->hw->status & I2C_IC_STATUS_RFNE_BITS){
            uint32_t value = i2c1->hw->data_cmd; // Read to clear
            rx_buffer[pointer_rx] = (uint8_t) (value & I2C_IC_DATA_CMD_BITS);
            pointer_rx = (pointer_rx + 1) % RX_BUFFER_MAX_SIZE;
            size_rx++;
        }
    }
    if(intr_stat & I2C_IC_INTR_STAT_R_RD_REQ_BITS){ // Need to make sure all data in the tx buffer are sent
        if(size_tx == LINE_DATA_PACKET_SIZE){
            i2c1->hw->data_cmd = (uint32_t) (tx_buffer[pointer_tx]); // Send the first byte with the length of the data
            pointer_tx  = (pointer_tx + 1) % TX_BUFFER_MAX_SIZE; 
            i2c1->hw->clr_rd_req; // clear read request interrupt
        }else{
            size_tx = 0;
            i2c1->hw->data_cmd = (uint32_t) 0xFF; // tx_empty
            i2c1->hw->clr_rd_req;
        }
    }
    if(intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS){
        pointer_tx = 0;
        i2c1->hw->clr_tx_abrt;
    }
}
/*
void calibrate_sensors(){

}

bool calculate_blobs(uint32_t datastream){
    int num_sens_on_line = 0;
    int cnt = 0; // essentially the num blobs found
    bool lf_start = true;
    uint32_t starts[MAX_BLOBS_SIZE];
    uint32_t ends[MAX_BLOBS_SIZE];
    for(uint32_t i = 0; i < 32; i++){
        if(datastream & (1 << i)){
            num_sens_on_line++;
        }
    }
    if(num_sens_on_line = 0){
        return false;
    }
    for(uint32_t i = 0; i < 32; i++){
        if(lf_start){
            if(datastream & (1 << i)){
                starts[cnt] = i;
                lf_start = false;
                cnt ++;
            }
        }else{
            if(!(datastream & (1 << i))){
                lf_start = true;
                ends[cnt - 1] = i - 1;
            }
        }
    }
    // INSERT CODE HERE:
    // Only take the furthest two blobs

    return true;
}

void calculate_line(uint32_t datastream, linedata_t* line_data){
    if(calculate_blobs(datastream)){

    }
}
*/

uint8_t crc8f(uint8_t crc, size_t size, void* pBuffer){
    // the 'f' on the end doesn't mean float, it means FAST
    // taken from https://community.st.com/t5/stm32-mcus-security/calculate-crc-8/td-p/317187
    uint8_t* pData = (uint8_t*) pBuffer;
    while(size--){
        crc = crc ^ *pData++;
        crc = CRC_Table[crc & 0xFF];
    }
    return crc;
}


/* -- MAIN FUNCTION -- */

int main(){
    stdio_init_all();
    memset(&rx_buffer[0], 0, RX_BUFFER_MAX_SIZE);
    memset(&tx_buffer[0], 0, TX_BUFFER_MAX_SIZE);
    size_tx = 0;
    size_rx = 0;
    pointer_tx = 0;
    pointer_rx = 0;
    // NEED THIS ORDER: Set slave mode, init i2c periph, then init GPIOs
    i2c_init(i2c1, 400 * 1000); 
    i2c_set_slave_mode(i2c1, true, I2C1_PERIPHERAL_ADDR);
    
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
    
    i2c1->hw->intr_mask = (I2C_IC_INTR_MASK_M_RD_REQ_BITS | I2C_IC_INTR_MASK_M_RX_FULL_BITS | I2C_IC_INTR_MASK_M_TX_ABRT_BITS); 
    irq_set_exclusive_handler(I2C1_IRQ, i2c1_irq_handler);
    irq_set_enabled(I2C1_IRQ, true);
    
    adc_init();
    adc_gpio_init(LINE_INPUT1);
    adc_gpio_init(LINE_INPUT2);
    const float conversion_factor = 3.3f / (1 << 12); // For 3.3V vref, this will convert the ADC output to the voltage
    float linethreshold = 0;
    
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
    
    // init RGB LEDs
    PIO rgb_pio = pio0;
    uint sm = 0;
    uint offset_pio = pio_add_program(rgb_pio, &ws2812_program);
    ws2812_program_init(rgb_pio, sm, offset_pio, RGB_LED_PIN, LED_FREQ, false);
    for(int i = 0; i <= MAXIMUM_NUM_NEOPIXELS; i++){
        // by default, set them all to red
        #ifdef FANCY_MODE
            // has a fancy startup animation :3
            SET_LEDS(RED_DEFAULT, i);
            sleep_ms(75);
        #else
            if (i == MAXIMUM_NUM_NEOPIXELS) { // only run once when i == full count
                SET_LEDS(RED_DEFAULT, MAXIMUM_NUM_NEOPIXELS);
            }
        #endif
    }

    watchdog_enable(1500, 1);
    config_settings_t current_config = {0}; // blank
    linedata_t current_data;
    uint8_t checksum = 0;
    uint32_t data_stream = 0;

    // BEFORE START, MUST CALIBRATE
    //calibrate_sensors();
    
    for(;;){
        watchdog_update();
        //memcpy(&tx_buffer[pointer_tx], &rx_buffer[0], size_rx);
        //size_tx += size_rx;
        //size_rx = 0;
        
        if(size_rx == CONFIG_PACKET_SIZE){
            // copy config settings only when all the bytes have been recieved
            memcpy(&current_config.color, &rx_buffer[0], 4);
            memcpy(&current_config.line_threshold, &rx_buffer[4], 4);
        }else{
            // erroneous data?
            memset(&rx_buffer, 0, RX_BUFFER_MAX_SIZE);
            size_rx = 0;
        }
        /* -- LOOP SETUP --*/



        /*-- START OF PROCESSING --*/

        // mux 1L SS1 - SS4
        
        adc_select_input(0); // Select the ADC pin to MUX 1
        for(uint8_t i = 0; i < 16; i++){
            gpio_put(SS1, select_configs[i][0]);
            gpio_put(SS2, select_configs[i][1]);
            gpio_put(SS3, select_configs[i][2]);
            gpio_put(SS4, select_configs[i][3]);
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
            uint8_t detected = ((adc_read() * conversion_factor) > linethreshold) ? 1 : 0;
            data_stream |= ((uint32_t)detected << i + 15);
        }
        
        /*-- END OF PROCESSING --*/
        // populate current_data
        current_data.line[0] = 0.0f; // calculated line direction
        current_data.line[1] = 11.54f;  // calculated line distance
        current_data.checksum = crc8f(0x00, 2 * sizeof(float), &(current_data.line[0])); // DON'T CHANGE THIS
        
        // copies data into TX buffer if it is empty(can only fit one)
        if(!size_tx){
            // cli();
            uint32_t restore_status = save_and_disable_interrupts();
            memcpy(&tx_buffer[pointer_tx + 0], &current_data.line[0], sizeof(float));
            memcpy(&tx_buffer[pointer_tx + 4], &current_data.line[1], sizeof(float));
            memcpy(&tx_buffer[pointer_tx + 8], &current_data.checksum, sizeof(uint8_t));
            restore_interrupts(restore_status);
            size_tx = 2*sizeof(float) + sizeof(uint8_t);
            // sei();
        }
        //printf("Checksum: 0x%02x\n", current_data.checksum);
        //HEX_DUMP_LINE("TX buffer", &tx_buffer[0], size_tx);
    }
    return 0;
}


