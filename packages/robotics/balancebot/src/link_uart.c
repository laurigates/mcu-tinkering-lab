#include "link_uart.h"

#include "balance_control.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pack.h"
#include "pico/stdlib.h"
#include "pin_config.h"

// D2 and D1 belong to different UARTs, so each carries one direction.
#define LINK_TX_UART uart0
#define LINK_RX_UART uart1

// About 11 ms of a full line. The hardware FIFO alone holds 0.7 ms, less than
// one pass of the main loop.
#define RX_RING_SIZE 512u
// Every frame that can be due in one pass: HELLO, three EVENTs and a STATE.
#define TX_RING_SIZE 256u
_Static_assert(TX_RING_SIZE >= 5u * LINK_MAX_FRAME, "one pass's frames must fit");
_Static_assert((RX_RING_SIZE & (RX_RING_SIZE - 1u)) == 0, "indices wrap by masking");
_Static_assert((TX_RING_SIZE & (TX_RING_SIZE - 1u)) == 0, "indices wrap by masking");

static link_session_t session;
static uint32_t last_poll_ms;
static uint32_t queue_full;

// Written by the interrupt (head) and the poll (tail), both on core 0.
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head;
static volatile uint32_t rx_tail;
static volatile uint32_t line_errors;
static volatile uint32_t overflow;

static uint8_t tx_ring[TX_RING_SIZE];
static uint32_t tx_head;
static uint32_t tx_tail;

static void on_rx(void)
{
    while (uart_is_readable(LINK_RX_UART)) {
        const uint32_t dr = uart_get_hw(LINK_RX_UART)->dr;
        if (dr & (UART_UARTDR_OE_BITS | UART_UARTDR_BE_BITS | UART_UARTDR_PE_BITS |
                  UART_UARTDR_FE_BITS)) {
            line_errors++;  // the byte goes on; the frame's CRC judges it
        }
        if (rx_head - rx_tail >= RX_RING_SIZE) {
            overflow++;
            continue;
        }
        rx_ring[rx_head & (RX_RING_SIZE - 1u)] = (uint8_t)(dr & UART_UARTDR_DATA_BITS);
        __compiler_memory_barrier();
        rx_head++;
    }
}

void link_uart_init(const char *version)
{
    last_poll_ms = to_ms_since_boot(get_absolute_time());
    link_session_init(&session, version, last_poll_ms);

    uart_init(LINK_TX_UART, LINK_UART_BAUD);  // 8N1, FIFOs on
    uart_init(LINK_RX_UART, LINK_UART_BAUD);
    gpio_set_function(PIN_EXP_D2, GPIO_FUNC_UART);
    // An unplugged cable must read idle. RP2350-E9 affects pull-downs only.
    gpio_pull_up(PIN_EXP_D1);
    gpio_set_function(PIN_EXP_D1, GPIO_FUNC_UART_AUX);

    irq_set_exclusive_handler(UART_IRQ_NUM(LINK_RX_UART), on_rx);
    irq_set_enabled(UART_IRQ_NUM(LINK_RX_UART), true);
    uart_set_irqs_enabled(LINK_RX_UART, true, false);
}

static void receive(const balance_snapshot_t *snap, uint32_t now_ms, uint32_t age_ms)
{
    // Only what is there now, so a companion that never stops sending cannot
    // hold the main loop.
    const uint32_t end = rx_head;
    while (rx_tail != end) {
        const uint8_t byte = rx_ring[rx_tail & (RX_RING_SIZE - 1u)];
        __compiler_memory_barrier();
        rx_tail++;
        balance_cmd_t cmd;
        // A full queue drops the command: a DRIVE is renewed 50 ms later, and
        // the companion repeats STOP and DISARM until STATE shows them.
        if (link_session_receive(&session, byte, now_ms, age_ms, snap, &cmd) &&
            !balance_control_send_cmd(&cmd)) {
            queue_full++;
        }
    }
}

static void send(const balance_snapshot_t *snap, uint32_t now_ms)
{
    uint8_t frame[LINK_MAX_FRAME];
    while (TX_RING_SIZE - (tx_head - tx_tail) >= LINK_MAX_FRAME) {
        const size_t n = link_session_next_frame(&session, now_ms, snap, pack_get_centivolts(),
                                                 frame, sizeof frame);
        if (n == 0) {
            break;
        }
        for (size_t i = 0; i < n; i++) {
            tx_ring[tx_head++ & (TX_RING_SIZE - 1u)] = frame[i];
        }
    }
    while (tx_tail != tx_head && uart_is_writable(LINK_TX_UART)) {
        uart_get_hw(LINK_TX_UART)->dr = tx_ring[tx_tail++ & (TX_RING_SIZE - 1u)];
    }
}

void link_uart_poll(const balance_snapshot_t *snap)
{
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    const uint32_t age_ms = now_ms - last_poll_ms;
    last_poll_ms = now_ms;
    receive(snap, now_ms, age_ms);
    send(snap, now_ms);
}

void link_uart_set_enabled(bool enabled)
{
    session.enabled = enabled;
}

link_status_t link_uart_get_status(void)
{
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    return (link_status_t){
        .peer = link_session_peer(&session, now_ms),
        .enabled = session.enabled,
        .hello = session.rx.peer,
        .heard_ms = now_ms - session.last_heard_ms,
        .rx = session.rx.stats,
        .session = session.stats,
        .line_errors = line_errors,
        .overflow = overflow,
        .queue_full = queue_full,
    };
}
