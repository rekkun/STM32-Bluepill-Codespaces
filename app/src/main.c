#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

LOG_MODULE_REGISTER(multi_thread_app, LOG_LEVEL_INF);

/* --- CẤU HÌNH PHẦN CỨNG --- */
#define DHT_ALIAS     DT_ALIAS(dht_sensor)
#define PWM_NODE      DT_NODELABEL(pwm1)
#define PULSE_IN_NODE DT_NODELABEL(gpioa)
#define PULSE_IN_PIN  0 
#define I2C_NODE      DT_NODELABEL(i2c1)

/* --- CẤU HÌNH STACK & PRIORITY --- */
#define STACK_SIZE    1024
#define PRIORITY      5

/* --- MESSAGE QUEUE (Hàng đợi tin nhắn) --- */
// 1. Queue chứa dữ liệu cảm biến (Sensor -> Display)
struct sensor_data_t {
    double temp;
    double hum;
    uint32_t pulses;
};
K_MSGQ_DEFINE(sensor_q, sizeof(struct sensor_data_t), 10, 4);

// 2. Queue chứa lệnh từ UART (ISR -> Main)
K_MSGQ_DEFINE(uart_cmd_q, 64, 5, 4); // Mỗi msg là 1 chuỗi 64 bytes

/* --- BIẾN TOÀN CỤC --- */
static uint32_t app_interval_ms = 2000;
static volatile uint32_t pulse_counter = 0;
static struct gpio_callback pulse_cb_data;

/* --- THƯ VIỆN LCD I2C (Rút gọn) --- */
#define LCD_ADDR 0x27
const struct device *i2c_dev = DEVICE_DT_GET(I2C_NODE);

void lcd_i2c_write(uint8_t data) {
    uint8_t buf[1] = { data | 0x08 }; // Backlight ON
    i2c_write(i2c_dev, buf, 1, LCD_ADDR);
}
void lcd_pulse_enable(uint8_t data) {
    lcd_i2c_write(data | 0x04); k_busy_wait(500);
    lcd_i2c_write(data & ~0x04); k_busy_wait(500);
}
void lcd_send_4bit(uint8_t data, uint8_t mode) {
    lcd_pulse_enable((data & 0xF0) | mode);
    lcd_pulse_enable(((data << 4) & 0xF0) | mode);
}
void lcd_cmd(uint8_t cmd) { lcd_send_4bit(cmd, 0); }
void lcd_data(uint8_t data) { lcd_send_4bit(data, 1); }
void lcd_init(void) {
    if (!device_is_ready(i2c_dev)) return;
    k_msleep(50);
    lcd_send_4bit(0x30, 0); k_msleep(5);
    lcd_send_4bit(0x30, 0); k_msleep(1);
    lcd_send_4bit(0x30, 0);
    lcd_send_4bit(0x20, 0); // 4-bit mode
    lcd_cmd(0x28); lcd_cmd(0x0C); lcd_cmd(0x01); k_msleep(2);
}
void lcd_set_cursor(uint8_t col, uint8_t row) {
    uint8_t offsets[] = {0x00, 0x40};
    lcd_cmd(0x80 | (col + offsets[row]));
}
void lcd_print(char *str) { while (*str) lcd_data(*str++); }

/* --- THREAD 1: SENSOR TASK --- */
// Chuyên đọc cảm biến và đẩy vào Queue
void sensor_thread(void)
{
    const struct device *dht = DEVICE_DT_GET(DHT_ALIAS);
    struct sensor_data_t data;

    if (!device_is_ready(dht)) LOG_ERR("DHT not ready");

    while (1) {
        // 1. Đọc cảm biến
        if (sensor_sample_fetch(dht) == 0) {
            struct sensor_value t, h;
            sensor_channel_get(dht, SENSOR_CHAN_AMBIENT_TEMP, &t);
            sensor_channel_get(dht, SENSOR_CHAN_HUMIDITY, &h);

            data.temp = sensor_value_to_double(&t);
            data.hum = sensor_value_to_double(&h);
        } else {
            data.temp = 0.0;
            data.hum = 0.0;
        }
        
        // 2. Lấy giá trị xung hiện tại
        data.pulses = pulse_counter;

        // 3. Gửi vào hàng đợi (Không chờ nếu full)
        k_msgq_put(&sensor_q, &data, K_NO_WAIT);

        // 4. Ngủ theo chu kỳ cài đặt
        k_msleep(app_interval_ms);
    }
}

/* --- THREAD 2: DISPLAY TASK --- */
// Chờ dữ liệu từ Queue và hiển thị
void display_thread(void)
{
    struct sensor_data_t data;
    char buf[17];

    lcd_init();
    lcd_set_cursor(0, 0);
    lcd_print("Multi-Thread OS");
    k_msleep(2000);
    lcd_cmd(0x01); // Clear

    while (1) {
        // Chờ dữ liệu từ sensor_q (K_FOREVER: Chờ mãi đến khi có tin)
        if (k_msgq_get(&sensor_q, &data, K_FOREVER) == 0) {
            
            // Cập nhật LCD
            snprintf(buf, sizeof(buf), "T:%.1f H:%.0f%%", data.temp, data.hum);
            lcd_set_cursor(0, 0);
            lcd_print(buf);

            snprintf(buf, sizeof(buf), "Pulses: %u", data.pulses);
            lcd_set_cursor(0, 1);
            lcd_print(buf);
            
            LOG_INF("LCD Updated: Temp=%.1f", data.temp);
        }
    }
}

/* --- ĐỊNH NGHĨA THREADS --- */
// Zephyr tự động khởi chạy các thread này khi boot
K_THREAD_DEFINE(sensor_tid, STACK_SIZE, sensor_thread, NULL, NULL, NULL, PRIORITY, 0, 0);
K_THREAD_DEFINE(display_tid, STACK_SIZE, display_thread, NULL, NULL, NULL, PRIORITY, 0, 0);


/* --- PHẦN XỬ LÝ LỆNH (MAIN THREAD) --- */
// Main thread giờ chỉ lo xử lý lệnh từ UART
static char rx_buf[64];
static int rx_pos = 0;

void serial_cb(const struct device *dev, void *user_data)
{
    uint8_t c;
    if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) return;

    while (uart_fifo_read(dev, &c, 1) == 1) {
        if ((c == '\n' || c == '\r') && rx_pos > 0) {
            rx_buf[rx_pos] = '\0';
            // Đẩy lệnh vào Queue để Main thread xử lý (tránh làm nặng ngắt)
            k_msgq_put(&uart_cmd_q, rx_buf, K_NO_WAIT);
            rx_pos = 0;
        } else if (rx_pos < 63 && c >= 32 && c <= 126) {
            rx_buf[rx_pos++] = c;
        }
    }
}

void pulse_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    pulse_counter++;
}

int main(void)
{
    char cmd_buf[64];
    const struct device *uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

    // Khởi tạo UART & GPIO
    uart_irq_callback_user_data_set(uart, serial_cb, NULL);
    uart_irq_rx_enable(uart);

    const struct device *pwm = DEVICE_DT_GET(PWM_NODE);
    if (device_is_ready(pwm)) pwm_set(pwm, 1, 1000000000, 500000000, 0);

    const struct device *gpio = DEVICE_DT_GET(PULSE_IN_NODE);
    if (device_is_ready(gpio)) {
        gpio_pin_configure(gpio, PULSE_IN_PIN, GPIO_INPUT);
        gpio_pin_interrupt_configure(gpio, PULSE_IN_PIN, GPIO_INT_EDGE_TO_ACTIVE);
        gpio_init_callback(&pulse_cb_data, pulse_callback, BIT(PULSE_IN_PIN));
        gpio_add_callback(gpio, &pulse_cb_data);
    }

    LOG_INF("System Started. Main thread waiting for commands...");

    while (1) {
        // Chờ lệnh từ UART Queue
        if (k_msgq_get(&uart_cmd_q, &cmd_buf, K_FOREVER) == 0) {
            LOG_INF("Processing CMD: %s", cmd_buf);
            
            if (strncmp(cmd_buf, "SET", 3) == 0) {
                int val = atoi(cmd_buf + 4);
                if (val >= 100) {
                    app_interval_ms = val;
                    LOG_INF("Interval changed to %d ms", val);
                }
            } else if (strcmp(cmd_buf, "RESET") == 0) {
                pulse_counter = 0;
            }
        }
    }
    return 0;
}