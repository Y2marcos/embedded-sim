/* Program machine code into flash and execute it; erase and reprogram it
 * and execute again (decode cache must see the change); then program over
 * it without erasing (NOR can only clear bits). */
#include "board.h"

#define CODE_ADDR 0x08072000u
typedef int (*fn_t)(void);

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; }

static void put_code(uint32_t insn0) {
    flash_program_word(CODE_ADDR, insn0);
    flash_program_word(CODE_ADDR + 4, 0x00008067u); /* ret */
}

int main(void) {
    fn_t f = (fn_t)CODE_ADDR;
    flash_unlock();
    flash_erase_sector(CODE_ADDR);
    put_code(0x00100513u); /* li a0, 1 */
    int r1 = f();
    int r1b = f();
    flash_erase_sector(CODE_ADDR);
    put_code(0x00200513u); /* li a0, 2 */
    int r2 = f();
    put_code(0x00700513u); /* li a0, 7 programmed over li a0, 2 -> stays 2 */
    int r3 = f();
    flash_lock();
    puts_("r1="); put_u32((uint32_t)r1);
    puts_(" r1b="); put_u32((uint32_t)r1b);
    puts_(" r2="); put_u32((uint32_t)r2);
    puts_(" r3="); put_u32((uint32_t)r3);
    putc_('\n');
    uart_flush();
    return 0;
}
