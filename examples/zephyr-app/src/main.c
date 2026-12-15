/*
 * A small Zephyr application for the embsim_rv32 board: a producer thread
 * sends readings through a message queue to main, paced by a kernel timer.
 * Everything runs on the simulator's virtual clock, so the output and its
 * timing are identical on every run.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

K_MSGQ_DEFINE(readings, sizeof(uint32_t), 4, 4);
K_SEM_DEFINE(tick, 0, 1);

static void on_timer(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_sem_give(&tick);
}
K_TIMER_DEFINE(sample_timer, on_timer, NULL);

static void producer(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	uint32_t value = 2000;

	for (;;) {
		k_sem_take(&tick, K_FOREVER);
		value = value * 1103515245u + 12345u; /* fixed seed: same every run */
		uint32_t reading = 2000 + (value >> 16) % 500;

		k_msgq_put(&readings, &reading, K_FOREVER);
	}
}
K_THREAD_DEFINE(producer_tid, 1024, producer, NULL, NULL, NULL, 5, 0, 0);

int main(void)
{
	k_timer_start(&sample_timer, K_MSEC(100), K_MSEC(100));
	for (int i = 0; i < 5; i++) {
		uint32_t r;

		k_msgq_get(&readings, &r, K_FOREVER);
		printk("t=%u ms reading=%u.%02u C\n", k_uptime_get_32(), r / 100, r % 100);
	}
	k_timer_stop(&sample_timer);
	printk("done\n");
	return 0;
}
