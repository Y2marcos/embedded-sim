/* Stock FreeRTOS kernel (RISC-V port, RV32I_CLINT_no_extensions) on the
 * embsim reference board: preemptive scheduling off the CLINT timer, a
 * queue between two producers and a consumer, a mutex around the UART,
 * and a software timer. Prints a summary and halts. */
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"
#include "board.h"

#define ITEMS_PER_PRODUCER 10u

static QueueHandle_t queue;
static SemaphoreHandle_t uart_lock;
static volatile uint32_t timer_fires;

extern void freertos_risc_v_trap_handler(void);

/* crt0's own trap entry is replaced by FreeRTOS's before the scheduler starts. */
void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; for (;;) {} }

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }
void *memcpy(void *d, const void *s, size_t n) {
    unsigned char *p = d; const unsigned char *q = s; while (n--) *p++ = *q++; return d;
}

static void halt(void) {
    __asm__ volatile("csrw mie, zero; csrci mstatus, 8");
    uart_flush();
    for (;;) __asm__ volatile("wfi");
}

void vAssertCalled(const char *file, int line) {
    taskDISABLE_INTERRUPTS();
    puts_("ASSERT "); puts_(file); putc_(':'); put_u32((uint32_t)line); putc_('\n');
    halt();
}
void vApplicationMallocFailedHook(void) { puts_("malloc failed\n"); halt(); }

static void say(const char *who, uint32_t v) {
    xSemaphoreTake(uart_lock, portMAX_DELAY);
    puts_(who); put_u32(v); putc_('\n');
    xSemaphoreGive(uart_lock);
}

static void producer(void *arg) {
    uint32_t base = (uint32_t)(uintptr_t)arg;
    for (uint32_t i = 1; i <= ITEMS_PER_PRODUCER; i++) {
        uint32_t item = base + i;
        xQueueSend(queue, &item, portMAX_DELAY);
        vTaskDelay(base == 100 ? 2 : 3);
    }
    vTaskDelete(NULL);
}

static void consumer(void *arg) {
    (void)arg;
    uint32_t sum = 0;
    for (uint32_t n = 0; n < 2 * ITEMS_PER_PRODUCER; n++) {
        uint32_t item;
        xQueueReceive(queue, &item, portMAX_DELAY);
        sum += item;
        say("got ", item);
    }
    xSemaphoreTake(uart_lock, portMAX_DELAY);
    puts_("freertos: ok sum="); put_u32(sum);
    puts_(" ticks="); put_u32((uint32_t)xTaskGetTickCount());
    puts_(" timer="); put_u32(timer_fires);
    putc_('\n');
    halt();
}

static void on_timer(TimerHandle_t t) { (void)t; timer_fires++; }

int main(void) {
    UART0_CTRL = UART_TXEN;
    __asm__ volatile("csrw mtvec, %0" ::"r"(freertos_risc_v_trap_handler));
    queue = xQueueCreate(4, sizeof(uint32_t));
    uart_lock = xSemaphoreCreateMutex();
    configASSERT(queue && uart_lock);
    xTaskCreate(producer, "prodA", configMINIMAL_STACK_SIZE, (void *)100, 2, NULL);
    xTaskCreate(producer, "prodB", configMINIMAL_STACK_SIZE, (void *)200, 2, NULL);
    xTaskCreate(consumer, "cons", configMINIMAL_STACK_SIZE, NULL, 3, NULL);
    TimerHandle_t t = xTimerCreate("tick5", 5, pdTRUE, NULL, on_timer);
    configASSERT(t);
    xTimerStart(t, 0);
    puts_("starting FreeRTOS scheduler\n");
    vTaskStartScheduler();
    puts_("scheduler returned\n");
    halt();
    return 0;
}
