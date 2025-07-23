#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
#include "pb.h"
#include "pb_encode.h"
#include "pb_decode.h"
// custom libraries
#include "multiplexer.h"
#include "linedatapacket.pb.h"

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
// Declare the bits in the registers we use
#define I2C_DATA_CMD_FIRST_BYTE 0x00000800
#define I2C_DATA_CMD_DATA       0x000000ff
#define I2C_INTR_STAT_READ_REQ  0x00000020
#define I2C_INTR_STAT_RX_FULL   0x00000004
#define I2C_INTR_MASK_READ_REQ  0x00000020
#define I2C_INTR_MASK_RX_FULL   0x00000004
// I2C Hardware registers
volatile uint32_t * const I2C0_DATA_CMD = (volatile uint32_t * const) (I2C0_BASE + 0x10);
volatile uint32_t * const I2C0_INTR_STAT = (volatile uint32_t * const) (I2C0_BASE + 0x1c);
volatile uint32_t * const I2C0_INTR_MASK = (volatile uint32_t * const) (I2C0_BASE + 0x30);
volatile uint32_t * const I2C0_CLR_RD_REQ = (volatile uint32_t * const) (I2C0_BASE + 0x50);
// data buffers
// realistically should be created dynamically, but use this for now
static uint8_t* tx_buffer; // TX buffer
static uint8_t* rx_buffer; // RX buffer
uint8_t pointer_tx = 0; // Pointer for TX buffer
uint8_t pointer_rx = 0; // Pointer for RX buffer

// sensor angles
const float sense_pos[] = {
    11.25f, 22.5f, 33.75f, 45.0f, 56.25f, 67.5f,
    78.75f, 90.0f, 101.25f, 112.5f, 123.75f, 135.0f, 
    146.25f, 157.5f, 168.75f, 180.0f, 191.25f, 202.5f,
    213.75f, 225.0f, 236.25f, 247.5f, 258.75f, 270.0f,
    281.25f, 292.5f, 303.75f, 315.0f, 326.25f, 337.5f,
    348.75f, 360.0f
};


void i2c0_irq_handler(){
    uint32_t intr_stat = *I2C0_INTR_STAT; // Read the interrupt status register
    if(intr_stat & I2C_INTR_STAT_RX_FULL){
        uint32_t data = *I2C0_DATA_CMD; // Read the data from the I2C register
        if(data & I2C_DATA_CMD_FIRST_BYTE){
            uint8_t size_rx = (uint8_t) (data & I2C_DATA_CMD_DATA); // First byte is the length of the data to be sent in bytes
            rx_buffer = (uint8_t*) calloc(size_rx, sizeof(uint8_t)); // Allocate memory for the RX buffer
        }else{
            rx_buffer[pointer_rx] = (uint8_t) (data & I2C_DATA_CMD_DATA); // Read the data into the RX buffer
            pointer_rx++;
        }
    }
    if(intr_stat & I2C_INTR_STAT_READ_REQ){ // Need to make sure all data in the tx buffer are sent
        if(pointer_tx > 0){ // If there is data to be sent, send all of it
            for(int i = 0; i < pointer_tx; i++){ // FiFo
                *I2C0_DATA_CMD = (uint32_t) (tx_buffer[pointer_tx]); // Send the first byte with the length of the data
            }
            *I2C0_CLR_RD_REQ; // clear read request interrupt
            pointer_tx = 0; // reset the data buffer
        }
    }
}

uint8_t bitread(uint32_t data_stream, uint8_t selectedbit){
    if (selectedbit < 32) {
        return (data_stream >> selectedbit) & 0x01;
    }
    return 0; // Or handle invalid bit index
}


int compare(const void *a, const void *b){
    return (*(int*)a - *(int*)b);
}

void bblsort(int arr[], int n){
    bool swap = false;

    //sorting logic
    for(int i = 0; i < n - 1; i++){
        swap = false;

        for(int j = 0; j < n - 1 - i; j++){
            if(arr[j] > arr[j + 1]){
                int temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
                swap = true;

            }
        }
        if (!swap) break;
    }
}

//grouping logic
typedef struct {
    int** groups;      // array of int arrays
    int* sizes;        // size of each group
    int count;         // number of groups
} GroupResult;

GroupResult grouping(int* arr, int size) {
    if (size <= 0) {
        GroupResult empty = {NULL, NULL, 0};
        return empty;
    }

    bblsort(arr, size);  // sort input array

    // Worst-case: every element is its own group
    int** groups = (int**)malloc(size * sizeof(int*));
    int* sizes = (int*)calloc(size, sizeof(int));
    int group_count = 0;

    int* current_group = (int*)malloc(size * sizeof(int));
    int current_size = 0;

    for (int i = 0; i < size; i++) {
        if (current_size == 0) {
            current_group[current_size++] = arr[i];
        } else {
            if (arr[i] - current_group[current_size - 1] <= 1 &&
                arr[i] - current_group[current_size - 1] >= -1) {
                current_group[current_size++] = arr[i];
            } else {
                // Save previous group
                groups[group_count] = (int*)malloc(current_size * sizeof(int));
                memcpy(groups[group_count], current_group, current_size * sizeof(int));
                sizes[group_count] = current_size;
                group_count++;

                // Start new group
                current_size = 0;
                current_group[current_size++] = arr[i];
            }
        }
    }

    // Save final group
    if (current_size > 0) {
        groups[group_count] = (int*)malloc(current_size * sizeof(int));
        memcpy(groups[group_count], current_group, current_size * sizeof(int));
        sizes[group_count] = current_size;
        group_count++;
    }

    free(current_group);

    GroupResult result = {groups, sizes, group_count};
    return result;
}

int main(){
    stdio_init_all();

    // initialise all peripherals needed
    // i2c peripheral
    i2c_init(i2c0, 400000); // 400000 khz
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA); // note, there are external 10k pullups, but this can still be enabled
    gpio_pull_up(I2C_SCL);
    i2c_set_slave_mode(i2c0, true, SLAVE_ADDR); // turn to slave mode

    // Interrupts
    // Enable I2C IRQ
    irq_set_exclusive_handler(I2C0_IRQ, i2c0_irq_handler); // Link our ISR
    irq_set_enabled(I2C0_IRQ, true);
    
    // WDT
    // Enable watchdog timer
    watchdog_enable(250, 1); // Needs to be fed every 250ms

    // Config settings
    LineConfig current_settings = {};

    // ADC
    // Init ADC
    adc_init();
    adc_gpio_init(LINE_INPUT1);
    adc_gpio_init(LINE_INPUT2);
    // DO NOT SELECT THE INPUT HERE!!
    const float conversion_factor = 3.3f / (1 << 12); // For 3.3V vref, this will convert the ADC output to the voltage
    int linethreshold;
    // Data struct
    LineData current = {};

    for(;;){
        /*  Main Loop   */
        watchdog_update(); // Feed the watch dog

        if(watchdog_caused_reboot()){
            // If last reboot cause by watch dog, error handling here
        }
        /*
        Logic:
        1. Toggles through all of the MUX pin configurations for BOTH multiplexers and saves them to a buffer
        2. Process the value and copy to the dedicated RX and TX buffers
        You don't need to manually transmit data, that is handled by the IRQ. The IRQ will just send whatever data is in the TX buffer unless it is empty, so do not partially copy data into it
        */
       uint32_t data_stream = 0; // contains a serialised data string where each bit corresponds to the status of a sensor unit
       uint32_t mask = 0;
        // mux 1: SS1 - SS4
        adc_select_input(0); // Select the ADC pin to MUX 1
        for (uint8_t i = 0; i < 16; i++){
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
        
        int arr[32];
        int size = sizeof(arr) / sizeof(arr[0]);
        for (int i = 0; i < 32; i++){
            arr[i] = bitread(data_stream, i);
        }
        
        GroupResult result = grouping(arr, size);
        int average = 0;
        //group array
        int* group;
        group = (int *)malloc(1 * sizeof(int));
        float senseavg = 0;
        float linedir = 0;
        for (int i = 0; i < result.count; i++) {
            printf("Group %d: ", i + 1);
            int total = 0;
            for (int j = 0; j < result.sizes[i]; j++) {
                printf("%d ", result.groups[i][j]);
                total += (result.groups[i][j]);
                if ((j - 1) == result.sizes[i]){
                    average = total/j;
                }
            }

            group[i] = sense_pos[average];
            int *temp = (int*)realloc(group, (i + 1) * sizeof(int));


            


            printf("\n");
        }

        int glength = sizeof(group) / sizeof(group[0]);
        for (int i = 0; i < glength; i++){
            senseavg += group[i];
            linedir = senseavg/i;
        }
        

        



            

        



        
        
        // after all processing:
        // Use memcpy() to move the data to the tx_buffer
        //memcpy()
    }
    return 0;
}