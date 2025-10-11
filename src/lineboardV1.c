#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <inttypes.h>
#include <string.h>
#include "ws2812.pio.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/i2c_slave.h"
#include "pico/time.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
#include "hardware/sync.h"
#include "lib/ulog/ulog.h"
//#include "FreeRTOS.h"
//#include "task.h" 
//#include "semphr.h"
#include "multiplexer.h"

/* -- DEFINES -- */
#define I2C1_PERIPHERAL_ADDR 0x30
#define MAXIMUM_NUM_NEOPIXELS 32
#define NUMS_SENSORS MAXIMUM_NUM_NEOPIXELS
#define I2C_SDA 14
#define I2C_SCL 15
#define LINE_INPUT1 26
#define LINE_INPUT2 27
#define RX_BUFFER_MAX_SIZE 9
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
#define DIAMETER_MAX_CM 11
#define SENSOR_SAMPLE_AMT 2

/* -- DATA BUFFERS -- */
volatile uint8_t tx_buffer[TX_BUFFER_MAX_SIZE]; // TX buffer
volatile uint8_t rx_buffer[RX_BUFFER_MAX_SIZE]; // RX buffer
volatile uint8_t pointer_tx = 0; // Pointer for TX buffer
volatile uint8_t pointer_rx = 0; // Pointer for RX buffer
volatile uint8_t size_tx = 0;
volatile uint8_t size_rx = 0;

/* -- TYPEDEFS -- */

typedef struct {
    uint32_t colour; // GRB
    float line_threshold;
    float lifted_threshold; // threshold to consider when the robot is lifted
}config_settings_t;

typedef struct{
    float line[2]; // {line_dir, line_dist};
    uint8_t checksum; // CRC8
}linedata_t;

typedef struct {
    uint8_t start;
    uint8_t end;
    float angle; // average angle of the blob
}blob_t;


/* -- MACROS -- */
#define CLI uint32_t restore_status = save_and_disable_interrupts();
#define SEI restore_interrupts(restore_status);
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
static const float sensor_lookup[32][2] = {
    {1.000000f, 0.000000f}, {0.980785f, 0.195090f}, {0.923880f, 0.382683f}, {0.831470f, 0.555570f},
    {0.707107f, 0.707107f}, {0.555570f, 0.831470f}, {0.382683f, 0.923880f}, {0.195090f, 0.980785f},
    {0.000000f, 1.000000f}, {-0.195090f, 0.980785f}, {-0.382683f, 0.923880f}, {-0.555570f, 0.831470f},
    {-0.707107f, 0.707107f}, {-0.831470f, 0.555570f}, {-0.923880f, 0.382683f}, {-0.980785f, 0.195090f},
    {-1.000000f, 0.000000f}, {-0.980785f, -0.195090f}, {-0.923880f, -0.382683f}, {-0.831470f, -0.555570f},
    {-0.707107f, -0.707107f}, {-0.555570f, -0.831470f}, {-0.382683f, -0.923880f}, {-0.195090f, -0.980785f},
    {-0.000000f, -1.000000f}, {0.195090f, -0.980785f}, {0.382683f, -0.923880f}, {0.555570f, -0.831470f},
    {0.707107f, -0.707107f}, {0.831470f, -0.555570f}, {0.923880f, -0.382683f}, {0.980785f, -0.195090f}
};
static const float sense_pos[] = {
    0.00f,   11.25f, 22.50f, 33.75f, 45.00f, 56.25f, 67.50f, 78.75f,
    90.00f, 101.25f,112.50f,123.75f,135.00f,146.25f,157.50f,168.75f,
    180.00f,191.25f,202.50f,213.75f,225.00f,236.25f,247.50f,258.75f,
    270.00f,281.25f,292.50f,303.75f,315.00f,326.25f,337.50f,348.75f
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
/* -- FUNCTION DECLARATIONS -- */

static void i2c1_irq_handler();
static uint8_t crc8f(uint8_t crc, size_t size, void* pBuffer);
static void calibrate_sensors(config_settings_t* config);
static bool calculate_line(uint32_t datastream, linedata_t* output, bool filter);
static size_t find_blobs(uint32_t datastream, blob_t** output);
static bool calculate_line_blobs(uint32_t datastream, linedata_t* output, bool filter);
static int compare(const void* a, const void* b); // for qsort
static inline float circular_mean_deg(float a, float b); // circular mean of two angles in degrees
static inline float wrap_deg(float a); // wrap angle to [0, 360)
static void console_log(ulog_level_t level, char* msg);

/* -- MAIN FUNCTION -- */

int main(){
    stdio_init_all();

    ULOG_INIT();
    ULOG_SUBSCRIBE(console_log, ULOG_INFO_LEVEL);
    
    // Setup data buffers
    memset(&rx_buffer[0], 0, RX_BUFFER_MAX_SIZE);
    memset(&tx_buffer[0], 0, TX_BUFFER_MAX_SIZE);
    size_tx = 0;
    size_rx = 0;
    pointer_tx = 0;
    pointer_rx = 0;

    // Init I2C peripheral
    i2c_init(i2c1, 400 * 1000); 
    i2c_set_slave_mode(i2c1, true, I2C1_PERIPHERAL_ADDR);
    
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
    
    i2c1->hw->intr_mask = (I2C_IC_INTR_MASK_M_RD_REQ_BITS | I2C_IC_INTR_MASK_M_RX_FULL_BITS | I2C_IC_INTR_MASK_M_TX_ABRT_BITS); 
    irq_set_exclusive_handler(I2C1_IRQ, i2c1_irq_handler);
    irq_set_enabled(I2C1_IRQ, true);
    
    // Init ADC peripheral
    adc_init();
    adc_gpio_init(LINE_INPUT1);
    adc_gpio_init(LINE_INPUT2);
    const float conversion_factor = 3.3f / (1 << 12); // For 3.3V vref, this will convert the ADC output to the voltage
    
    // Init MUX pins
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
    config_settings_t current_config = {
        .colour = RED_DEFAULT << 8,
        .line_threshold = 0.15f,
        .lifted_threshold = 0.08f,
    };
    PIO rgb_pio = pio0;
    uint sm = 0;
    uint offset_pio = pio_add_program(rgb_pio, &ws2812_program);
    ws2812_program_init(rgb_pio, sm, offset_pio, RGB_LED_PIN, LED_FREQ, false);
    for(int i = 0; i <= MAXIMUM_NUM_NEOPIXELS; i++){
        // by default, set them all to red
        #ifdef FANCY_MODE
            // has a fancy startup animation :3
            SET_LEDS(RED_DEFAULT, i);
            sleep_ms(50);
        #endif
    }
    SET_LEDS(current_config.colour >> 8, MAXIMUM_NUM_NEOPIXELS);

    int nums_lifted = 0;
    uint8_t checksum = 0;
    uint32_t data_stream = 0;
    linedata_t current_data;
    float value1 = 0.0f;
    float value2 = 0.0f;
    bool colour_changed = false;


    // BEFORE START, MUST CALIBRATE
    calibrate_sensors(&current_config);

    // Init WDT
    watchdog_enable(1500, 1);

    for(;;){
        watchdog_update();
        // clear variables
        value1 = 0.0f;
        value2 = 0.0f;
        nums_lifted = 0;
        // check if any commands recieved from ESP32
        if(colour_changed){
            SET_LEDS(current_config.colour >> 8, MAXIMUM_NUM_NEOPIXELS);
            colour_changed = false;
        }
        data_stream = 0;
        if(size_rx == CONFIG_PACKET_SIZE){
            if(rx_buffer[CONFIG_PACKET_SIZE - 1] == crc8f(0x00, CONFIG_PACKET_SIZE - 1, &rx_buffer[0])){
                // copy config settings only when all the bytes have been recieved
                float new_threshold = 0.0f;
                memcpy(&new_threshold, &rx_buffer[4], sizeof(float));
                if(new_threshold != -1.0f){
                    memcpy(&current_config.line_threshold, &rx_buffer[4], sizeof(float));
                    ULOG_INFO("Recieved new threshold: %.3f V", current_config.line_threshold);
                }
                uint32_t new_colour = (rx_buffer[0] << 24 | rx_buffer[1] << 16 | rx_buffer[2] << 8 | rx_buffer[3]); 
                if(new_colour != 0xFFFFFFFF){
                    // some fields are optional
                    memcpy(&current_config.colour, &rx_buffer[0], 4);
                    colour_changed = true;
                    ULOG_INFO("Recieved new colour: 0x%06X", current_config.colour >> 8);
                }
            }
            memset(&rx_buffer, 0, RX_BUFFER_MAX_SIZE); // clear rx buffer after this
            pointer_rx = 0;
            size_rx = 0;
        }
        /* -- LOOP SETUP --*/

        

        /*-- START OF PROCESSING --*/

        // mux 1L SS1 - SS4
        adc_select_input(0); // Select the ADC pin to MUX 1
        for(uint8_t i = 0; i < 16; i++){
            value1 = 0.0f;
            gpio_put(SS1, select_configs[i][0]);
            gpio_put(SS2, select_configs[i][1]);
            gpio_put(SS3, select_configs[i][2]);
            gpio_put(SS4, select_configs[i][3]);
            sleep_us(1);
            for(uint8_t j = 0; j < SENSOR_SAMPLE_AMT; j++){
                value1 += adc_read();
            }
            value1 /= (float) SENSOR_SAMPLE_AMT;
            value1 *= conversion_factor;
            //ULOG_INFO("Sensor %d: ADC Voltage = %.3f V\n", i, value1);
            uint8_t detected = (value1 >= current_config.line_threshold) ? 1 : 0;
            if(value1 <= current_config.lifted_threshold) nums_lifted++;
            data_stream |= ((uint32_t) detected << i);
        }
        
        // mux 2L SS5 - SS8
        adc_select_input(1); // Select the ADC pin to MUX 2
        for (uint8_t i = 0; i < 16; i++){
            value2 = 0.0f;
            gpio_put(SS5, select_configs[i][0]);
            gpio_put(SS6, select_configs[i][1]);
            gpio_put(SS7, select_configs[i][2]);
            gpio_put(SS8, select_configs[i][3]);
            sleep_us(1);
            for(uint8_t j = 0; j < SENSOR_SAMPLE_AMT; j++){
                value2 += adc_read();
            }
            value2 /= SENSOR_SAMPLE_AMT;
            value2 *= conversion_factor;
            //ULOG_INFO("Sensor %d: ADC Voltage = %.3f V\n", 16 + i, value2);
            uint8_t detected = (value2 >= current_config.line_threshold) ? 1 : 0;
            if(value2 <= current_config.lifted_threshold) nums_lifted++;
            data_stream |= ((uint32_t)detected << (i + 16));
        }

        if(nums_lifted > 15){
            ULOG_INFO("Robot is lifted! (%d sensors lifted)", nums_lifted);
        }

        if(!calculate_line_blobs(data_stream, &current_data, true)){
            // so we can differentiate between line in front and no line
            current_data.line[0] = -1.0f;
            current_data.line[1] = -1.0f;
            current_data.checksum = crc8f(0x00, 2 * sizeof(float), &(current_data.line[0]));
        }
        
        /* -- END PROCESSING -- */

        // copies data into TX buffer if it is empty(can only fit one)
        if(!size_tx){
            CLI
            memcpy(&tx_buffer[pointer_tx + 0], &current_data.line[0], sizeof(float));
            memcpy(&tx_buffer[pointer_tx + 4], &current_data.line[1], sizeof(float));
            memcpy(&tx_buffer[pointer_tx + 8], &current_data.checksum, sizeof(uint8_t));
            SEI
            size_tx = 2*sizeof(float) + sizeof(uint8_t);
        }
        if(current_data.line[0] != -1.0f){
            ULOG_INFO("Line Dir: %.2f deg, Line Dist: %.2f cm", current_data.line[0], current_data.line[1]);
        }
    }
    return 0;
}


/* -- FUNCTION DEFINITIONS -- */

static void i2c1_irq_handler(){
    uint32_t intr_stat = i2c1->hw->intr_stat; // Read the interrupt status register

    if(intr_stat & I2C_IC_INTR_STAT_R_RX_FULL_BITS){
        while(i2c1->hw->status & I2C_IC_STATUS_RFNE_BITS){
            uint32_t value = i2c1->hw->data_cmd; // Read to clear
            if(size_rx == RX_BUFFER_MAX_SIZE){
                size_rx = 0;
                pointer_rx = 0;
            }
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

static uint8_t crc8f(uint8_t crc, size_t size, void* pBuffer){
    // the 'f' on the end doesn't mean float, it means FAST
    // taken from https://community.st.com/t5/stm32-mcus-security/calculate-crc-8/td-p/317187
    uint8_t* pData = (uint8_t*) pBuffer;
    while(size--){
        crc = crc ^ *pData++;
        crc = CRC_Table[crc & 0xFF];
    }
    return crc;
}

static void calibrate_sensors(config_settings_t* config){
    // To-do
    __asm__ __volatile__("nop"); // prevent compiler errors
}

static void console_log(ulog_level_t level, char* msg){
    if(!stdio_usb_connected()) return;
    printf("console :%s [%s]: %s\n",
    "",
    ulog_level_name(level),
    msg
    );
    fflush(stdout);
}

static bool calculate_line(uint32_t datastream, linedata_t* output, bool filter) {
    // Take the time between previous and current call
    static uint64_t past_time = 0; // declared only once so its okay
    uint64_t current_time = to_us_since_boot(get_absolute_time());
    uint64_t dt = current_time - past_time;

    // Store the previous line direction
    static float past_line_direction = -1.0f;

    // Output
    linedata_t ret = {0};

    // Filter stray active sensors
    if(filter){
        uint32_t initial = datastream;
        uint8_t start_index = 0;
        for (int i = 0; i < NUMS_SENSORS; i++) {
            if (!(datastream & (1u << i))) { start_index = i; break; }
        }

        for (int i = 0; i < NUMS_SENSORS; i++) {
            uint8_t idx  = (uint8_t)((i + start_index) & 31);
            uint8_t prev = (uint8_t)((idx + 31) & 31);
            uint8_t next = (uint8_t)((idx + 1)  & 31);
            if (datastream & (1u << idx)) {
                if (!((datastream & (1u << prev)) || (datastream & (1u << next)))) {
                    datastream &= ~(1u << idx);
                }
            }
        }
        uint32_t post = datastream;
        //printf("Before: %" PRIu32 ", After: %" PRIu32 "\n", initial, post);
    }

    float sum_x = 0.0f;
    float sum_y = 0.0f;

    for (int i = 0; i < NUMS_SENSORS; ++i) {
        if (datastream & (1 << i)) {
            sum_x += sensor_lookup[i][0];
            sum_y += sensor_lookup[i][1];
        }
    }
    float angle_deg = wrap_deg(atan2(sum_y, sum_x) * (180.0f / (float)M_PI));
    // To-do: Add checks for previous angle and time to ensure that the robot does not get tricked.
    if (sum_x == 0.0f && sum_y == 0.0f) {
        return false;
    } else {
        ret.line[0] = angle_deg;                  
        ret.line[1] = sqrtf(sum_x * sum_x + sum_y * sum_y) * (float)DIAMETER_MAX_CM;
    }

    // Check for sudden large changes in angle
    if (fabsf(ret.line[0] - past_line_direction) > 90.0f && dt < 200000) {
        // If the change is too large and too quick, revert to previous direction
        ret.line[0] = past_line_direction;
    }

    // Calculate CRC8 over the float values (could be customized)
    ret.checksum = crc8f(0x00,sizeof(ret.line), (uint8_t*) &ret.line[0]);

    // Finally, copy the output
    memcpy(output, &ret, sizeof(linedata_t));

    // Update the previous time
    past_time = current_time;
    
    // Update the previous line direction
    past_line_direction = angle_deg;

    return true;
}

static size_t find_blobs(uint32_t datastream, blob_t** output){
    /*
    Function to find blobs within a 32 bit bitmask
    Can define minimum blob length

    Args: 
    output -> pointer to an array of blobs (will be set by program)
    datastream -> bitmask

    Returns:
    size_t -> if != 0, number of blobs found and output is valid
              == 0, no blobs found and output is invalid

    
    Note: output pointer MUST be freed by user
    */
    
    // Find the first non-active sensor
    uint8_t start_index = 0;
    size_t num_blobs_found = 0;
    for (int i = 0; i < NUMS_SENSORS; i++) {
        if (!(datastream & (1u << i))) { start_index = i; break; }
    }
    
    // Start finding blobs 
    bool on_blob = false;
    bool lf_start = true;
    blob_t found[NUMS_SENSORS] = {0}; // worst case scenario, every sensor is a blob (blob defined as an isolated chain of active sensors)

    for(int i = 0; i < NUMS_SENSORS; i++){
        uint8_t current_idx = (uint8_t) (i + start_index) % (NUMS_SENSORS);
        if(lf_start){
            if(datastream & (1u << current_idx)){
                // found the start of a blob
                found[num_blobs_found].start = current_idx;
                on_blob = true;
                lf_start = false;
            }
        }else if(on_blob){
            if(datastream & (1u << current_idx)){
                // keep looping until we find the end
                continue;
            }else{
                // blob ended 1 sensor ago
                found[num_blobs_found].end = current_idx - 1;
                found[num_blobs_found].angle = wrap_deg(circular_mean_deg(sense_pos[found[num_blobs_found].start], sense_pos[found[num_blobs_found].end]));
                num_blobs_found ++;
            }
        }
    }
    // If we end on a blob make sure to register it
    if(on_blob){
        found[num_blobs_found].end = (start_index + NUMS_SENSORS - 1) % NUMS_SENSORS;
        found[num_blobs_found].angle = wrap_deg(circular_mean_deg(sense_pos[found[num_blobs_found].start], sense_pos[found[num_blobs_found].end]));
        num_blobs_found++;
    }
    
    /* -- END OF CALCULATIONS -- */
    blob_t* ret = NULL;

    if(num_blobs_found == 0){
        // none found, do not copy
        return 0;
    }else{
        // at least one found, assign memory and copy the ones needed
        ret = (blob_t*) calloc(num_blobs_found, sizeof(blob_t));
        if(ret == NULL){
            return 0; // failed to allocate memory
        }
        memcpy(ret, &found[0], num_blobs_found * sizeof(blob_t));
        *output = ret;
    }

    return num_blobs_found;
}

static bool calculate_line_blobs(uint32_t datastream, linedata_t* output, bool filter){
    /*
    Function to calculate line direction and distance using blobs
    Args:
    datastream -> 32 bit bitmask of active sensors
    output -> pointer to linedata_t struct to store the output
    filter -> whether to filter stray active sensors

    Returns:
    bool -> true if line found and output is valid
            false if no line found or error

    Usage note:
    Ensure the pointer to output is valid and not NULL as the output will be copied to the pointer (there are checks but function will fail)
    */

    /* -- FIRST CALL STUFF -- */
    static uint64_t past_time = 0; 
    static float past_line_direction = -1.0f;  
    uint64_t now = to_us_since_boot(get_absolute_time());   
    uint64_t dt = now - past_time;
    /* -- END FIRST CALL STUFF -- */

    if(filter){
        uint32_t initial = datastream;
        uint8_t start_index = 0;
        for (int i = 0; i < NUMS_SENSORS; i++) {
            if (!(datastream & (1u << i))) { start_index = i; break; }
        }

        for (int i = 0; i < NUMS_SENSORS; i++) {
            uint8_t idx  = (uint8_t)((i + start_index) & 31);
            uint8_t prev = (uint8_t)((idx + 31) & 31);
            uint8_t next = (uint8_t)((idx + 1)  & 31);
            if (datastream & (1u << idx)) {
                if (!((datastream & (1u << prev)) || (datastream & (1u << next)))) {
                    datastream &= ~(1u << idx);
                }
            }
        }
        uint32_t post = datastream;
        //printf("Before: %" PRIu32 ", After: %" PRIu32 "\n", initial, post);
    }

    // After filtering, find blobs and process the data
    blob_t* found_blobs = NULL;
    linedata_t ret = {0};
    size_t found_blobs_size = find_blobs(datastream, &found_blobs);

    if(found_blobs_size != 0){
        // find blobs algorithm worked successfully (< 0 blobs founds)
        if(found_blobs != NULL){
            // sort based on angle
            qsort(&found_blobs[0], found_blobs_size, sizeof(blob_t), compare);

            if(found_blobs_size == 1){
                // if only one blob, just use that angle
                ret.line[0] = found_blobs[0].angle;
            }else{
                // the true direction of the line should be the average of the two "extremities"
                // in other words, the average of the first and last blob
                // circular mean function (degrees): mean = atan2(sin(a) + sin(b), cos(a) + cos(b)) * (180/pi)
                ret.line[0] = wrap_deg(circular_mean_deg(found_blobs[0].angle, found_blobs[found_blobs_size - 1].angle));
            }

            // Calculate distance of the line
            float d_theta = fabsf(wrap_deg(found_blobs[0].angle - found_blobs[found_blobs_size - 1].angle));
            ret.line[1] = (DIAMETER_MAX_CM / 2.0f) * cosf(d_theta / 2.0f * ((float)M_PI / 180.0f)); // convert to radians

        }else{
            goto fail;
        }
    }else{
        // else algorithm failed
        // no need to jump to fail because no memory allocated
        // though free(NULL) is safe
        return false;
    }
    if(ret.line[0] == -1.0f || ret.line[1] == -1.0f){
        goto fail; // no line found
    }

    // Update the previous time
    past_time = now;
    
    // Update the previous line direction
    past_line_direction = ret.line[0];

    // Finally, calculate the CRC8 + copy to output
    // note: Must copy the value all at once rather than part by part to ensure all the data is copied over
    ret.checksum = crc8f(0x00, sizeof(ret.line), (uint8_t*) &ret.line[0]);
    if(output == NULL){
        goto fail;
    }
    memcpy(output, &ret, sizeof(linedata_t));

    goto success;
    
    success:
    // since we are done with blobs, free the memory
    free(found_blobs);
    found_blobs = NULL;

    return true;

    fail:
    // since we are done with blobs, free the memory
    free(found_blobs);
    found_blobs = NULL;

    return false;
}

static int compare(const void* a, const void* b){
    /* 
    Q-sort compare function adapted for blob_t sorting
    Return code: 
    - value: A after B
    + value: B after A
    0: equal
    */
    float angle_true_a = ((blob_t*)a)->angle > 180.0f ? fabsf(((blob_t*)a)->angle - 360.0f) : fabsf(((blob_t*)a)->angle);
    float angle_true_b = ((blob_t*)b)->angle > 180.0f ? fabsf(((blob_t*)b)->angle - 360.0f) : fabsf(((blob_t*)b)->angle);
    return (angle_true_a > angle_true_b) - (angle_true_a < angle_true_b);
}

static inline float wrap_deg(float a){
    while(a < 0.0f) a += 360.0f;
    while(a >= 360.0f) a -= 360.0f;
    return a;
}

static inline float circular_mean_deg(float a, float b){
    /*
    Function to calculate the circular mean of two angles in degrees
    Args:
    a -> angle 1 (degrees)
    b -> angle 2 (degrees)

    Returns:
    float -> circular mean of a and b (degrees) [-180, 180)
    */
    return atan2(sinf(a * (float)M_PI / 180.0f) + sinf(b * (float)M_PI / 180.0f), cosf(a * (float)M_PI / 180.0f) + cosf(b * (float)M_PI / 180.0f)) * ((float)180.0f / M_PI);
}