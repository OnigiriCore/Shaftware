/* Protocol stimuli for real SSC -> MCU_HAL port -> real LAN9253 PDI -> SPI.
 * Only the SPI peripheral / logical ESC registers and SM handshakes are modeled.
 * This is not EtherCAT wire forwarding, a TwinCAT connection, or hardware HIL. */
#include "mcu_hal/ssc_port.h"
#include "mcu_hal/spi.h"
#include "applInterface.h"
#include "cia402appl.h"
#include "coeappl.h"
#include <assert.h>
#ifdef SHAFT_HOST_AB
#include <math.h>
#include <stdbool.h>
#endif
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum { MBX_RX = 0x1000, MBX_TX = 0x1080, MBX_BYTES = 128,
       PDO_RX = 0x1100, PDO_TX = 0x1400, ESC_BYTES = 0x2000 };
static uint8_t memory[ESC_BYTES];
static mcu_hal_tick_t now_ticks;
static uint32_t tick_us = 1;
#ifdef SHAFT_IRQ
extern void shaft_tick(uint32_t,bool);
extern volatile uint32_t shaft_expirations;
static bool masked;
static uint32_t fired, inside_spi;
uint32_t shaft_raw(void) { return now_ticks*tick_us*12u; }
void shaft_lock(void) { assert(!masked); masked=true; }
void shaft_unlock(void) { assert(masked); masked=false; }
static void interrupt_until_now(bool spi)
{
    assert(!masked);
    const uint32_t step=12000u/SHAFT_KHZ;
    static uint32_t prev;
    assert(shaft_raw()-prev < 12000000u);
    while (shaft_raw()-prev>=step) {
        prev+=step;
        shaft_tick(prev,false);
        ++fired;
        if (spi) ++inside_spi;
    }
}
#endif
static uint32_t operations, wire_bytes;
#ifdef MCU_HAL_LAB_SYNC0
static unsigned rx_frames, tx_frames;
#ifdef SHAFT_DIRECT
static unsigned fast_reads;
#endif
#endif
#ifdef MCU_HAL_LAN9253_BURST
static unsigned fifo_limit = 16;
#endif
static bool fail_io, stall_sm;
static uint8_t mailbox_counter;
static mcu_hal_lan9253_t esc;
static uint32_t csr_data;
typedef struct {
    uint32_t descriptor;
    uint16_t address, length, moved;
    bool busy;
    unsigned available;
} fifo_t;
static fifo_t read_fifo, write_fifo;

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value; p[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *p, uint32_t value)
{
    put16(p, (uint16_t)value); put16(p + 2, (uint16_t)(value >> 16));
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static uint32_t get32(const uint8_t *p)
{
    return get16(p) | (uint32_t)get16(p + 2) << 16;
}

static void event_set(uint16_t flags)
{
    put16(memory + 0x220, (uint16_t)(get16(memory + 0x220) | flags));
}

static void event_clear(uint16_t flags)
{
    put16(memory + 0x220, (uint16_t)(get16(memory + 0x220) & ~flags));
}

static bool contains(uint16_t address, size_t length, uint16_t point)
{
    return address <= point && (size_t)address + length > point;
}

static mcu_hal_tick_t test_now(void) { return now_ticks; }

static void esc_read(uint16_t address, uint8_t *data, size_t length)
{
    assert(data != NULL && length && (size_t)address + length <= ESC_BYTES);
    put32(memory + 0x910, now_ticks * (tick_us*1000u));
    memcpy(data, memory + address, length);
    if (contains(address, length, 0x98e)) event_clear(4);
    if (contains(address, length, 0x120)) event_clear(0x001u);
    if (contains(address, length, MBX_RX)) event_clear(0x100u);
    if (contains(address, length, (uint16_t)(MBX_RX + get16(memory + 0x802) - 1u)))
        memory[0x805] &= (uint8_t)~8u;
    if (contains(address, length, PDO_RX + get16(memory + 0x812) - 1u)) event_clear(0x400u);
}

static void esc_write(uint16_t address, const uint8_t *data, size_t length)
{
    assert(data != NULL && length && (size_t)address + length <= ESC_BYTES);
    if (!(stall_sm && address >= 0x800u && address < 0x820u))
        memcpy(memory + address, data, length);
    if (contains(address, length, MBX_TX)) event_clear(0x200u);
    if (contains(address, length, (uint16_t)(MBX_TX + get16(memory + 0x80a) - 1u)))
        memory[0x80d] |= 8u;
}

static void fifo_start(fifo_t *fifo)
{
    assert(!fifo->busy);
    fifo->address = (uint16_t)fifo->descriptor;
    fifo->length = (uint16_t)(fifo->descriptor >> 16);
    assert(fifo->address >= 0x1000u && fifo->length > 0u &&
           (uint32_t)fifo->address + fifo->length <= ESC_BYTES);
#ifdef MCU_HAL_LAB_SYNC0
    if (fifo->length == 26) {
        if (fifo->address == PDO_RX) ++rx_frames;
        if (fifo->address == PDO_TX) ++tx_frames;
    }
#endif
    fifo->moved = 0u; fifo->available = false; fifo->busy = true;
}

static uint32_t fifo_status(fifo_t *fifo)
{
    if (!fifo->busy) return 0u;
#ifdef MCU_HAL_LAN9253_BURST
    unsigned left = fifo->length - fifo->moved;
    if (!fifo->moved) left += fifo->address & 3u;
    unsigned count = (left+3u)/4u;
    fifo->available = count > fifo_limit ? fifo_limit : count;
#else
    fifo->available = 1;
#endif
    return 0x80000001u | (fifo->available << 8);
}

static uint32_t fifo_move(fifo_t *fifo, bool read, uint32_t value)
{
    uint8_t bytes[4] = {0};
    unsigned skip = fifo->moved == 0u ? fifo->address % 4u : 0u;
    unsigned length = 4u - skip;
    unsigned remaining = (unsigned)fifo->length - fifo->moved;
    assert(fifo->busy && fifo->available);
    if (length > remaining) length = remaining;
    if (read) esc_read((uint16_t)(fifo->address + fifo->moved), bytes + skip, length);
    else {
        put32(bytes, value);
        esc_write((uint16_t)(fifo->address + fifo->moved), bytes + skip, length);
    }
    fifo->moved = (uint16_t)(fifo->moved + length);
    --fifo->available;
    if (fifo->moved == fifo->length) fifo->busy = false;
    return get32(bytes);
}

mcu_hal_status_t mcu_hal_spi_transfer(uint8_t bus, const mcu_hal_spi_transfer_t *xfer)
{
    uint16_t address;
    uint32_t value = 0;
    assert(bus == 0u && xfer && xfer->tx && xfer->length >= 4u);
#ifdef SHAFT_IRQ
    interrupt_until_now(false);
#endif
    ++operations; ++now_ticks; wire_bytes += (uint32_t)xfer->length;
#ifdef SHAFT_IRQ
    interrupt_until_now(true);
#endif
    if (fail_io) return MCU_HAL_EIO;
    address = (uint16_t)((uint16_t)xfer->tx[1] << 8 | xfer->tx[2]);
#ifdef SHAFT_DIRECT
    if (address == 0x3064 || address == 0x3074) {
        assert(xfer->tx[0] == 3 && xfer->length == 7);
        address -= 0x3000;
    } else {
        assert(address >= 0x4000 && address < 0x6000 && xfer->length <= 34);
        address -= 0x4000;
        if (xfer->tx[0] == 11) {
#ifdef MCU_HAL_LAB_SYNC0
            ++fast_reads;
#endif
            size_t n = xfer->tx[3];
            assert(n >= 1 && n <= 26 && xfer->rx);
            assert(xfer->length == 5 + address%4u + n);
            memset(xfer->rx,0xad,xfer->length);
            esc_read(address,xfer->rx+xfer->length-n,n);
#ifdef MCU_HAL_LAB_SYNC0
            if (address == PDO_RX && n == 26) ++rx_frames;
#endif
        } else {
            assert(xfer->tx[0] == 2 && !xfer->rx && xfer->length <= 29);
            esc_write(address,xfer->tx+3,xfer->length-3);
#ifdef MCU_HAL_LAB_SYNC0
            if (address == PDO_TX && xfer->length == 29) ++tx_frames;
#endif
        }
        return MCU_HAL_OK;
    }
#endif
#ifdef MCU_HAL_LAN9253_BURST
    if (xfer->length > 7u) {
        bool rd = xfer->tx[0] == 3u;
        assert(xfer->length <= 35u && (xfer->length - 3u) % 4u == 0u);
        if (rd) {
            assert(address == 0 && xfer->rx && xfer->tx[xfer->length - 1] == 255);
            for (size_t i = 3; i < xfer->length-1; ++i) assert(!xfer->tx[i]);
        } else assert(address == 0x20 && xfer->tx[0] == 2 && !xfer->rx);
        for (size_t i = 3; i < xfer->length; i += 4) {
            if (rd) put32(xfer->rx + i, fifo_move(&read_fifo, true, 0));
            else (void)fifo_move(&write_fifo, false, get32(xfer->tx + i));
        }
        return MCU_HAL_OK;
    }
#endif
    assert(xfer->length == 7u);
    if (xfer->tx[0] == 3u) {
        assert(xfer->rx != NULL && xfer->tx[3] == 0u && xfer->tx[4] == 0u &&
               xfer->tx[5] == 0u && xfer->tx[6] == 0xffu);
        switch (address) {
        case 0x0064: value = 0x87654321u; break;
        case 0x0074: value = 1u << 27; break;
        case 0x0300: value = csr_data; break;
        case 0x0304: value = 0u; break;
        case 0x030c: value = fifo_status(&read_fifo); break;
        case 0x0314: value = fifo_status(&write_fifo); break;
        case 0x0000: value = fifo_move(&read_fifo, true, 0u); break;
        default: assert(!"unexpected direct SPI read");
        }
        memset(xfer->rx, 0, xfer->length);
        put32(xfer->rx + 3, value);
    } else {
        assert(xfer->tx[0] == 2u);
        value = get32(xfer->tx + 3);
        switch (address) {
        case 0x0300: csr_data = value; break;
        case 0x0304: {
            uint8_t bytes[4] = {0};
            unsigned length = (value >> 16) & 7u;
            uint16_t offset = (uint16_t)value;
            assert((value & 0x80000000u) && (length == 1u || length == 2u || length == 4u));
            assert(offset < 0x1000u && offset % length == 0u);
            if (value & 0x40000000u) {
                esc_read(offset, bytes, length); csr_data = get32(bytes);
            } else {
                put32(bytes, csr_data); esc_write(offset, bytes, length);
            }
            break;
        }
        case 0x0308: read_fifo.descriptor = value; break;
        case 0x0310: write_fifo.descriptor = value; break;
        case 0x030c: assert(value == 0x80000000u); fifo_start(&read_fifo); break;
        case 0x0314: assert(value == 0x80000000u); fifo_start(&write_fifo); break;
        case 0x0020: (void)fifo_move(&write_fifo, false, value); break;
        default: assert(!"unexpected direct SPI write");
        }
    }
    return MCU_HAL_OK;
}

static void configure_sm(unsigned channel, uint16_t address, uint16_t length,
                         uint8_t control)
{
    uint8_t *sm = memory + 0x800u + 8u * channel;
    put16(sm, address); put16(sm + 2, length);
    sm[4] = control; sm[5] = 0; sm[6] = 1;
}

static void prepare_model(void)
{
    mcu_hal_time_source_t source = {test_now, tick_us};
    assert(mcu_hal_time_bind(&source) == MCU_HAL_OK);
    memset(memory, 0, sizeof(memory));
    memory[5] = 4; memory[6] = 4; /* four SMs, four KiB DPRAM */
#ifdef SHAFT_DIRECT
    memory[0x140] = 0x82;
#else
    memory[0x140] = 0x80;
#endif
    put16(memory + 0x400, 2498u);
    put16(memory + 0x420, 1000u);
    put16(memory + 0x440, 1u);
    configure_sm(0, MBX_RX, MBX_BYTES, 0x26);
    configure_sm(1, MBX_TX, MBX_BYTES, 0x22);
    configure_sm(2, PDO_RX, 8, 0x64);
    configure_sm(3, PDO_TX, 8, 0x20);
    memset(&esc, 0, sizeof(esc));
    assert(mcu_hal_lan9253_pdi_open(&esc, 0u, 5000u) == MCU_HAL_OK);
}

static void service(void)
{
#ifdef SHAFT_IRQ
    interrupt_until_now(false);
#endif
    mcu_hal_status_t status = mcu_hal_ssc_service();
    if (status != MCU_HAL_OK) fprintf(stderr, "service failure %d, AL=0x%x code=0x%x\n",
                                     status, get16(memory + 0x130), get16(memory + 0x134));
    assert(status == MCU_HAL_OK);
}

static void start(void)
{
    mcu_hal_status_t status = mcu_hal_ssc_start(&esc, 50000u);
    if (status != MCU_HAL_OK) fprintf(stderr, "start failure %d at operation %" PRIu32 "\n", status, operations);
    assert(status == MCU_HAL_OK);
    assert(mcu_hal_ssc_al_state() == 1u);
    assert(get16(memory + 0x130) == 1u);
}

static void request_state(uint16_t state)
{
    put16(memory + 0x120, state);
    event_set(1u);
    service(); service();
}

static void expect_state(uint16_t state, uint16_t code)
{
    if (get16(memory + 0x130) != state || get16(memory + 0x134) != code)
        fprintf(stderr, "AL expected %x/%x got %x/%x\n", state, code,
                get16(memory + 0x130), get16(memory + 0x134));
    assert(get16(memory + 0x130) == state);
    assert(get16(memory + 0x134) == code);
}

static void mailbox_exchange(const uint8_t *request, size_t size, uint8_t *response)
{
    unsigned i;
    assert(size <= get16(memory + 0x802) && !(memory[0x805] & 8u));
    memset(memory + MBX_RX, 0, MBX_BYTES);
    memcpy(memory + MBX_RX, request, size);
    memory[0x805] |= 8u;
    event_set(0x100u);
    for (i = 0; i < 8 && !(memory[0x80d] & 8u); ++i) service();
    assert(memory[0x80d] & 8u);
    memcpy(response, memory + MBX_TX, MBX_BYTES);
    assert(get16(response) <= get16(memory + 0x80a) - 6u);
    assert((response[5] & 0xfu) == 3u);
    assert((response[5] & 0x70u) == (request[5] & 0x70u));
    memory[0x80d] &= (uint8_t)~8u;
    event_set(0x200u);
    service();
}

static void sdo_request(uint8_t command, uint16_t index, uint8_t subindex,
                        uint32_t value, uint8_t *response)
{
    uint8_t request[16] = {0};
    mailbox_counter = (uint8_t)(mailbox_counter % 7u + 1u);
    put16(request, 10u);
    request[5] = (uint8_t)(3u | mailbox_counter << 4);
    put16(request + 6, 0x2000u);
    request[8] = command;
    put16(request + 9, index);
    request[11] = subindex;
    put32(request + 12, value);
    mailbox_exchange(request, sizeof(request), response);
    assert(get16(response + 9) == index && response[11] == subindex);
}

static uint32_t upload(uint16_t index, uint8_t subindex, unsigned bytes)
{
    uint8_t response[MBX_BYTES];
    uint32_t mask = bytes == 4u ? UINT32_MAX : ((1u << (8u * bytes)) - 1u);
    sdo_request(0x40u, index, subindex, 0, response);
    if ((response[8] & 0xe3u) != 0x43u)
        fprintf(stderr, "SDO upload %04x:%02x abort %02x/%08" PRIx32 "\n", index, subindex, response[8], get32(response + 12));
    assert((response[8] & 0xe3u) == 0x43u);
    assert(((response[8] >> 2) & 3u) == 4u - bytes);
    return get32(response + 12) & mask;
}

static void download(uint16_t index, uint8_t subindex, uint32_t value, unsigned bytes)
{
    uint8_t response[MBX_BYTES];
    sdo_request((uint8_t)(0x23u | ((4u - bytes) << 2)), index, subindex, value, response);
    if (response[8] != 0x60u)
        fprintf(stderr, "SDO download %04x:%02x abort %02x/%08" PRIx32 "\n", index, subindex, response[8], get32(response + 12));
    assert(response[8] == 0x60u);
}

static void preop(void)
{
    request_state(2u);
    expect_state(2u, 0u);
}

static void two_axes(void)
{
    /* Configure actual SSC modular profile through real CoE mailbox packets. */
    download(0xf030u, 0u, 2u, 1u);
    download(0xf030u, 1u, 0x00119800u, 4u);
    download(0xf030u, 2u, 0x00119800u, 4u);
    assert(upload(0x1c12u, 0u, 1u) == 2u);
    assert(upload(0x1c12u, 1u, 2u) == 0x1600u);
    assert(upload(0x1c12u, 2u, 2u) == 0x1610u);
    assert(upload(0x1c13u, 1u, 2u) == 0x1a00u);
    assert(upload(0x1c13u, 2u, 2u) == 0x1a10u);
    assert(upload(0xf010u, 1u, 4u) == 2u);
    configure_sm(2, PDO_RX, 24, 0x64);
    configure_sm(3, PDO_TX, 24, 0x20);
}

static void pdo(uint16_t control0, uint16_t control1)
{
    memset(memory + PDO_RX, 0, 24);
    put16(memory + PDO_RX, control0);
    put32(memory + PDO_RX + 2, 0x12345678u);
    put32(memory + PDO_RX + 6, 0x33445566u);
    memory[PDO_RX + 10] = 8;
    put16(memory + PDO_RX + 12, control1);
    put32(memory + PDO_RX + 14, (uint32_t)-7654321);
    put32(memory + PDO_RX + 18, (uint32_t)-43210);
    memory[PDO_RX + 22] = 9;
    event_set(0x400u);
    service(); service(); service();
}

static void protocol(void)
{
    uint8_t response[MBX_BYTES];
    start(); preop();
    assert(upload(0x1000u, 0u, 4u) == 0x00020192u);
    assert(upload(0x1018u, 1u, 4u) == VENDOR_ID);
    assert(upload(0x1c12u, 0u, 1u) == 1u);
    assert(upload(0x1c12u, 1u, 2u) == 0x1602u);
    assert(upload(0xf000u, 2u, 2u) == 2u);
    sdo_request(0x40u, 0x1008u, 0, 0, response);
    assert(response[8] == 0x41u);
    assert(get32(response + 12) == strlen(DEVICE_NAME));
    assert(memcmp(response + 16, DEVICE_NAME, strlen(DEVICE_NAME)) == 0);
    sdo_request(0x23u, 0x1000u, 0, 123u, response);
    assert(response[8] == 0x80u && get32(response + 12) == 0x06010002u);
    sdo_request(0x40u, 0xdead, 0, 0, response);
    assert(response[8] == 0x80u && get32(response + 12) == 0x06020000u);
    two_axes();
    request_state(4u); expect_state(4u, 0u);
    assert(upload(0x6502u, 0u, 4u) == 0x180u);
    assert(upload(0x6d02u, 0u, 4u) == 0x180u);
    assert(upload(0x1c32u, 4u, 2u) == 1u); /* FreeRun only */
    /* Exercise immediate Quick Stop FSA only; ramp actions are sample TODOs. */
    download(0x605au, 0u, 0u, 2u);
    assert(upload(0x605au, 0u, 2u) == 0u);
    sdo_request(0x40u, 0x6071u, 0, 0, response);
    assert(response[8] == 0x80u && get32(response + 12) == 0x06020000u);
    pdo(0, 0); request_state(8u); expect_state(8u, 0u);
    pdo(6u, 6u); pdo(7u, 7u); pdo(15u, 15u);
    assert((get16(memory + PDO_TX) & 0x6fu) == 0x27u);
    assert((get16(memory + PDO_TX + 12) & 0x6fu) == 0x27u);
    assert(upload(0x607au, 0u, 4u) == 0x12345678u);
    assert(upload(0x687au, 0u, 4u) == (uint32_t)-7654321);
    assert(upload(0x60ffu, 0u, 4u) == 0x33445566u);
    assert(upload(0x68ffu, 0u, 4u) == (uint32_t)-43210);
    assert(upload(0x6060u, 0u, 1u) == 8u);
    assert(upload(0x6860u, 0u, 1u) == 9u);
    /* FreeRun intentionally never calls the SSC DC dummy motion controller. */
    assert(upload(0x6064u, 0u, 4u) == 0u);
    assert(upload(0x6864u, 0u, 4u) == 0u);
    assert(upload(0x6061u, 0u, 1u) == 0u);
    assert(upload(0x6861u, 0u, 1u) == 0u);
    pdo(2u, 15u);
    assert((get16(memory + PDO_TX) & 0x6fu) == 0x07u);
    assert((get16(memory + PDO_TX + 12) & 0x6fu) == 0x27u);
    put16(memory + 0x440, 0u);
    service(); service();
    expect_state(0x14u, 0x1bu);
    put16(memory + 0x440, 1u);
    request_state(0x14u); expect_state(4u, 0u);
    request_state(2u); expect_state(2u, 0u);
    request_state(1u); expect_state(1u, 0u);
    puts("PASS protocol: SSC -> port -> LAN9253 PDI -> SPI model; ESM/CoE/2-axis PDO/FSA/watchdog");
}

static void segmented_complete_access(void)
{
    uint8_t response[MBX_BYTES], request[26] = {0}, assembled[64] = {0};
    size_t first, second;
    configure_sm(0, MBX_RX, 36u, 0x26u);
    configure_sm(1, MBX_TX, 36u, 0x22u);
    start(); preop();
    /* 31-byte name cannot fit the first normal upload's 20-byte data area. */
    sdo_request(0x40u, 0x1008u, 0u, 0u, response);
    assert(response[8] == 0x41u && get32(response + 12) == strlen(DEVICE_NAME));
    first = get16(response) - 10u;
    assert(first == 20u && first < strlen(DEVICE_NAME));
    memcpy(assembled, response + 16, first);
    mailbox_counter = (uint8_t)(mailbox_counter % 7u + 1u);
    put16(request, 10u);
    request[5] = (uint8_t)(3u | mailbox_counter << 4);
    put16(request + 6, 0x2000u);
    request[8] = 0x60u; /* first upload segment request, toggle zero */
    mailbox_exchange(request, 16u, response);
    assert(response[8] == 0x01u); /* last segment, toggle zero */
    second = get16(response) - 3u;
    assert(first + second == strlen(DEVICE_NAME));
    memcpy(assembled + first, response + 9, second);
    assert(memcmp(assembled, DEVICE_NAME, first + second) == 0);

    /* CompleteAccess serializes native-aligned OD objects into packed wire data. */
    sdo_request(0x50u, 0x1018u, 0u, 0u, response);
    assert(response[8] == 0x51u && get32(response + 12) == 18u);
    assert(get16(response + 16) == 4u);
    assert(get32(response + 18) == VENDOR_ID);
    assert(get32(response + 22) == PRODUCT_CODE);
    assert(get32(response + 26) == REVISION_NUMBER);
    assert(get32(response + 30) == SERIAL_NUMBER);

    memset(request, 0, sizeof(request));
    mailbox_counter = (uint8_t)(mailbox_counter % 7u + 1u);
    put16(request, 20u);
    request[5] = (uint8_t)(3u | mailbox_counter << 4);
    put16(request + 6, 0x2000u);
    request[8] = 0x31u; /* normal download, size present, CompleteAccess */
    put16(request + 9, 0xf030u);
    put32(request + 12, 10u);
    put16(request + 16, 2u);
    put32(request + 18, 0x00119800u);
    put32(request + 22, 0x00119800u);
    mailbox_exchange(request, sizeof(request), response);
    assert(response[8] == 0x60u);
    assert(upload(0x1c12u, 0u, 1u) == 2u);
    assert(upload(0x1c12u, 1u, 2u) == 0x1600u);
    assert(upload(0x1c12u, 2u, 2u) == 0x1610u);
    puts("PASS segmented-ca: 36-byte mailbox segmented SDO upload + CompleteAccess read/write");
}

static void exhaust_pool(void)
{
    unsigned i;
    for (i = 0; i < 5u; ++i) assert(mcu_hal_ssc_alloc(128u) != NULL);
    assert(!"allocation failure must unwind stack invocation");
}

#ifdef MCU_HAL_VIRTUAL_AXES
static void send_lab(unsigned cw, unsigned cw2, unsigned m, unsigned m2,
                     int32_t target, int32_t target2)
{
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t *p = memory + PDO_RX + 13*i;
        uint32_t x = (uint32_t)(i ? target2 : target);
        put16(p, (uint16_t)(i ? cw2 : cw));
        put32(p+2, x);
        put32(p+6, x);
        put16(p+10, (uint16_t)x);
        p[12] = (uint8_t)(i ? m2 : m);
    }
    event_set(0x400u);
    service(); service(); service();
}
static int32_t feedback(const uint8_t *p, unsigned mode)
{
    if (mode == 8) return (int32_t)get32(p+2);
    if (mode == 9) return (int32_t)get32(p+6);
    return (int16_t)get16(p+10);
}

static void tracking(void)
{
    /* Both axes traverse the sequence in opposite directions, without
     * resetting the model between commands. Measure the actual TxPDO. */
    static const int steps[3][10] = {
        {1000,-1000,0,1,-1,21,-21,3500,-3500,0},
        {4000,-4000,0,1,-1,21,-21,18000,-18000,0},
        {350,-350,0,1,-1,21,-21,1000,-1000,0}
    };
    for (unsigned m = 8; m <= 10; ++m) {
        for (unsigned j = 0; j < 10; ++j) {
            int target = steps[m-8][j];
            int tol = (target < 0 ? -target : target)/100;
            if (tol < 2) tol = 2;
            int last_out = 0, tail = 0, peak = 0;
            for (int k = 1; k <= 700; ++k) {
#ifdef MCU_HAL_LAB_SYNC0
                now_ticks += 10000;
#endif
                send_lab(15,15,m,m,target,-target);
#ifdef MCU_HAL_LAB_SYNC0
                event_set(4); service();
#endif
                for (unsigned a = 0; a < 2; ++a) {
                    const uint8_t *p = memory + PDO_TX + 13*a;
                    assert((get16(p)&0x6f) == 0x27);
                    if (k > 2) assert(p[12] == m);
                    int ref = a ? -target : target;
                    int err = feedback(p, m) - ref;
                    int over = ref < 0 ? -err : err;
                    if (ref && over > peak) peak = over;
                    if (err < 0) err = -err;
                    if (err > tol) last_out = k;
                    if (k > 572 && err > tail) tail = err;
                }
            }
            printf("mode=%u step=%d tail_max=%d last_out=%d overshoot=%d\n",
                   m,target,tail,last_out,peak);
            fflush(stdout);
            assert(tail == 0);
            assert(last_out < (m == 8 ? 410 : m == 9 ? 80 : 32));
            if (j == 0 && m == 9) assert(last_out < 30 && peak <= 2);
        }
    }
    puts("PASS bipolar two-axis tracking, 700 updates per step, last 128 checked");
}

/* After SSC has enabled both axes, stress the application hooks directly.
 * This loop deliberately excludes SPI/ESC/SM time and transport coverage. */
static void sweep(void)
{
    uint32_t seed = 0x33a512;
    uint16_t in[13] = {0}, out[13] = {0};
    for (unsigned m = 8; m <= 10; ++m) {
        int limit = m == 8 ? 3500 : m == 9 ? 20000 : 1000;
        int worst = 0;
        unsigned misses = 0;
        for (unsigned n = 0; n < 2048; ++n) {
            int ref[2];
            for (unsigned a = 0; a < 2; ++a) {
                seed = seed*1664525u + 1013904223u;
                ref[a] = (int)(seed % (2*limit+1)) - limit;
                uint8_t *p = (uint8_t *)out + 13*a;
                put16(p, 15);
                put32(p+2, (uint32_t)ref[a]);
                put32(p+6, (uint32_t)ref[a]);
                put16(p+10, (uint16_t)ref[a]);
                p[12] = (uint8_t)m;
            }
            for (unsigned k = 1; k <= 700; ++k) {
                APPL_OutputMapping(out);
                APPL_Application();
                if (k <= 572) continue;
                APPL_InputMapping(in);
                for (unsigned a = 0; a < 2; ++a) {
                    uint8_t *p = (uint8_t *)in + 13*a;
                    assert(p[12] == m && (get16(p)&0x6f) == 0x27);
                    int err = feedback(p, m) - ref[a];
                    if (err < 0) err = -err;
                    misses += err != 0;
                    if (err > worst) worst = err;
                }
            }
        }
        printf("app mode=%u commands=4096 tail_max=%d nonzero=%u/524288\n",m,worst,misses);
        fflush(stdout);
        assert(worst <= 1);
    }
}

static void virtual_test(const char *scenario)
{
    bool bad = !strcmp(scenario, "bad-size");
    uint8_t *x = memory + PDO_TX, *y = x+13;
    start(); preop();
    for (unsigned i = 0; i < 2; ++i) {
        unsigned ofs = 0x800*i;
        assert(upload(0x1c12, i+1, 2) == 0x1600+16*i);
        assert(upload(0x1c13, i+1, 2) == 0x1a00+16*i);
        assert(upload(0x6502+ofs, 0, 4) == 0x380);
        assert(upload(0x1600+16*i, 4, 4) == 0x60710010u+(ofs<<16));
        assert(upload(0x1a00+16*i, 5, 4) == 0x60610008u+(ofs<<16));
        download(0x6071+ofs, 0, 0xff38, 2);
        assert(upload(0x6071+ofs, 0, 2) == 0xff38);
    }
    configure_sm(2, PDO_RX, bad ? 24 : 26, 0x64);
    configure_sm(3, PDO_TX, 26, 0x20);
    request_state(4);
    if (bad) {
        assert(get16(memory+0x130) == 0x12 && get16(memory+0x134) != 0);
        puts("PASS reject wrong SM length");
        return;
    }
    expect_state(4, 0);
    send_lab(0,0,8,9,0,0); request_state(8); expect_state(8,0);
    send_lab(6,6,8,9,0,0);
    assert((get16(x)&0x6f) == 0x21 && (get16(y)&0x6f) == 0x21);
    send_lab(7,7,8,9,0,0);
    assert((get16(x)&0x6f) == 0x23 && (get16(y)&0x6f) == 0x23);
#ifdef SHAFT_MULTIRATE
    extern uint32_t lab_steps[3];
#ifndef SHAFT_KHZ
#define SHAFT_KHZ 20
#endif
#ifdef SHAFT_HOST_AB
    if (!strncmp(scenario, "circle", 6)) {
        extern bool lab_bypass;
        lab_bypass = !strcmp(scenario, "circle-base");
        double sum = 0, xy = 0;
        for (unsigned k = 0; k < 2000; ++k) {
            double angle = 6.283185307179586*k/1000;
            uint32_t begin = now_ticks;
            int32_t a = (int32_t)lround(1000*cos(angle)), b = (int32_t)lround(1000*sin(angle));
#ifdef SHAFT_TUNED_CSP
            bool ff = !strcmp(scenario,"circle-ff");
            for (unsigned axis=0; axis<2; ++axis) {
                uint8_t *p = memory + PDO_RX + 13*axis;
                int32_t speed = (int32_t)lround(6283.18530718*(axis ? cos(angle) : -sin(angle)));
                put16(p,15);
                put32(p+2,(uint32_t)(axis ? b : a));
                put32(p+6,ff ? (uint32_t)speed : 0);
                put16(p+10,0);
                p[12] = 8;
            }
            event_set(0x400);
            service(); service(); service();
#else
            send_lab(15,15,8,8,a,b);
#endif
            assert(now_ticks-begin < 1000);
            now_ticks = begin+1000;
            if (k >= 1000) {
                double err = hypot(feedback(x,8), feedback(y,8))-1000;
                double dx = (double)feedback(x,8)-a, dy = (double)feedback(y,8)-b;
                xy += dx*dx+dy*dy;
                sum += err*err;
            }
        }
        assert(lab_steps[0] > 1950*SHAFT_KHZ && sum < 1000.0*100*100);
        printf("PASS %s radius RMS %.6f XY RMS %.6f counts\n", scenario, sqrt(sum/1000),sqrt(xy/1000));
        if (!strcmp(scenario,"circle-ff")) assert(xy < 1000.0*30*30);
        return;
    }
#endif
    for (unsigned k = 0; k < 150; ++k) {
        now_ticks += 900;
        send_lab(15,15,8,8,1000,-500);
    }
    assert(feedback(x,8) > 800 && feedback(y,8) < -400);
#ifdef SHAFT_IRQ
    assert(lab_steps[0] > 125*SHAFT_KHZ &&
           lab_steps[1]==(lab_steps[0]+SHAFT_KHZ/10-1)/(SHAFT_KHZ/10) &&
           lab_steps[2]==(lab_steps[0]+SHAFT_KHZ/4-1)/(SHAFT_KHZ/4));
    printf("timer active %u speed %u position %u, %u of %u IRQs inside SPI\n",
           lab_steps[0],lab_steps[1],lab_steps[2],inside_spi,fired);
    assert(inside_spi);
#else
    assert(lab_steps[0] > 125*SHAFT_KHZ &&
           lab_steps[1] == (lab_steps[0]+SHAFT_KHZ/4-1)/(SHAFT_KHZ/4) &&
           lab_steps[2] == (lab_steps[0]+SHAFT_KHZ/2-1)/(SHAFT_KHZ/2));
#endif
    send_lab(2,15,8,8,1000,-500);
    uint32_t held = lab_steps[0];
    now_ticks += 1000; service();
    assert(held == lab_steps[0]);
    send_lab(0,0,8,8,0,0); send_lab(0,0,8,8,0,0);
    for (unsigned k = 0; k < 8; ++k) {
        unsigned cw = k < 2 ? 6 : k < 4 ? 7 : 15;
        now_ticks += 500;
        send_lab(cw,cw,8,8,INT32_MIN,INT32_MAX);
    }
    assert(lab_steps[0] > held);
    held = lab_steps[0];
    now_ticks += 3100;
#ifdef SHAFT_IRQ
    interrupt_until_now(false);
    assert(shaft_expirations && lab_steps[0]>held);
    held=lab_steps[0];
#endif
    service();
    for (unsigned k = 0; k < 4; ++k) {
        now_ticks += 500;
        send_lab(15,15,8,8,0,0);
    }
    assert(held == lab_steps[0] && !feedback(x,9) && !feedback(y,9));
    puts("PASS multirate XY, ratios, quick stop, extreme position, stale latch");
    return;
#endif
    if (!strcmp(scenario, "tracking")) { tracking(); return; }
    if (!strcmp(scenario, "sweep")) {
        send_lab(15,15,8,8,0,0);
        send_lab(15,15,8,8,0,0);
        sweep();
        return;
    }
    for (int k = 0; k < 250; ++k) send_lab(15,15,8,9,1000,-4000);
    assert((get16(x)&0x6f) == 0x27 && (get16(y)&0x6f) == 0x27);
    assert(x[12] == 8 && y[12] == 9);
    printf("CSP pos=%d CSV vel=%d\n", (int32_t)get32(x+2), (int32_t)get32(y+6));
    assert((int32_t)get32(x+2) == 1000);
    assert((int32_t)get32(y+6) >= -4001 && (int32_t)get32(y+6) <= -3999);
    assert(upload(0x6064,0,4) == get32(x+2));
    assert(upload(0x686c,0,4) == get32(y+6));
    uint32_t before = get32(y+2);
    for (unsigned k = 0; k < 20; ++k) service();
    assert(get32(y+2) == before);
    for (int k = 0; k < 45; ++k) send_lab(15,15,10,10,350,-200);
    assert(x[12] == 10 && y[12] == 10);
    printf("CST torque=%d/%d\n",(int16_t)get16(x+10),(int16_t)get16(y+10));
    assert((int16_t)get16(x+10) == 350 && (int16_t)get16(y+10) == -200);
    assert(upload(0x6871,0,2) == (uint16_t)-200);
    assert(upload(0x6077,0,2) == get16(x+10));
    send_lab(2,15,10,10,200,-200);
    assert((get16(x)&0x6f) == 7 && get32(x+6) == 0 && get16(x+10) == 0);
    assert((get16(y)&0x6f) == 0x27 && (int32_t)get32(y+6) < 0);
    send_lab(0,15,0,255,0,INT32_MIN);
    assert(y[12] == 0 && get32(y+6) == 0 && get16(y+10) == 0);
    for (unsigned k = 0; k < 32; ++k)
        send_lab(0,15,0,8+k%3,0,k%2 ? INT32_MIN : INT32_MAX);
    put16(memory+0x440,0);
    service(); service(); service();
    expect_state(0x14,0x1b);
    assert(get32(y+6) == 0 && y[12] == 0);
    assert(upload(0x6840,0,2) == 0 && upload(0x6877,0,2) == 0);
    puts("PASS fixed PDO, real SSC/FOC, independent CST, invalid mode, watchdog");
}
#endif

int main(int argc, char **argv)
{
    uint32_t before;
    assert(argc == 2);
    if (strcmp(argv[1], "timer-wrap") == 0) now_ticks = UINT32_MAX - 5000u;
    if (!strcmp(argv[1],"dc-125") || !strcmp(argv[1],"dc-62")) tick_us = 2;
    prepare_model();
#ifdef SHAFT_DIRECT
    if (!strcmp(argv[1], "direct-check")) {
        uint8_t scratch[32];
        assert(mcu_hal_lan9253_pdi_read(&esc,0xfff,scratch,2)==MCU_HAL_ERANGE);
        assert(mcu_hal_lan9253_pdi_write(&esc,0x1fff,scratch,2)==MCU_HAL_ERANGE);
        memory[0x140] = 0x80;
        assert(mcu_hal_lan9253_pdi_open(&esc,0,5000u)==MCU_HAL_ENOTSUP);
        assert(mcu_hal_lan9253_pdi_write(&esc,0x1000,scratch,2)==MCU_HAL_ESTATE);
        memory[0x140] = 0x82;
        assert(!mcu_hal_lan9253_pdi_open(&esc,0,5000u));
        esc.csr_timeout_ticks = 2;
        assert(mcu_hal_lan9253_pdi_read(&esc,0x1000,scratch,32)==MCU_HAL_ETIMEOUT);
        assert(!esc.initialized);
        return 0;
    }
#endif
#ifdef MCU_HAL_VIRTUAL_AXES
#ifdef MCU_HAL_LAB_SYNC0
    memory[0x151] = 0x0c;
#endif
    if (!strcmp(argv[1], "wrong-sii") || !strcmp(argv[1], "emulation")) {
        if (!strcmp(argv[1], "wrong-sii")) memory[0x151] ^= 0x0c;
        else memory[0x141] |= 1;
        assert(mcu_hal_ssc_start(&esc, 50000u) == MCU_HAL_ENOTSUP);
        assert(mcu_hal_ssc_service() == MCU_HAL_ENOTSUP);
        puts("PASS reject mismatched ESC config");
        return 0;
    }
#ifdef MCU_HAL_LAN9253_BURST
    if (!strcmp(argv[1], "burst")) {
        uint8_t src[128], dst[128];
        for (unsigned i=0; i<128; ++i) src[i] = (uint8_t)(i*97);
        for (fifo_limit=1; fifo_limit<=16; ++fifo_limit) {
            for (unsigned offset=0; offset<4; ++offset) {
                for (unsigned n=1; n<=128; ++n) {
                    uint16_t a = (uint16_t)(0x1800 + offset);
                    memset(memory+a-1,0xab,n+2);
                    memset(dst,0,n);
                    wire_bytes = operations = 0;
                    assert(!mcu_hal_lan9253_pdi_write(&esc,a,src,n));
                    assert(!mcu_hal_lan9253_pdi_read(&esc,a,dst,n));
                    assert(memory[a-1] == 0xab && memory[a+n] == 0xab);
                    assert(!memcmp(src, memory+a, n) && !memcmp(dst,src,n));
                    if (n == 26 && !offset && fifo_limit == 16) {
#ifdef SHAFT_DIRECT
                        assert(operations == 2 && wire_bytes == 60);
                        puts("PASS aligned direct 26+26 B: 2 SPI transactions, 60 wire bytes");
#else
                        assert(operations == 12 && wire_bytes == 132);
                        puts("PASS aligned 26+26 B, ready FIFO: 12 SPI transactions, 132 wire bytes");
#endif
                    }
                }
            }
        }
        puts("PASS 8192 PRAM round trips");
        return 0;
    }
#endif
    if (!strcmp(argv[1], "dictionary")) {
        start(); preop();
        uint8_t reply[MBX_BYTES];
        sdo_request(0x40u, 0x1008, 0, 0, reply);
        assert(reply[8] == 0x41 && get32(reply+12) == strlen(DEVICE_NAME));
        assert(!memcmp(reply+16, DEVICE_NAME, strlen(DEVICE_NAME)));
        printf("NAME %s\n", DEVICE_NAME);
        for (unsigned j = 1; j <= 4; ++j)
            printf("ID %u %08" PRIx32 "\n",j,upload(0x1018,j,4));
        for (unsigned sm = 2; sm <= 3; ++sm) {
            assert(upload(0x1c10+sm,0,1) == 2);
            for (unsigned slot = 1; slot <= 2; ++slot) {
                unsigned map = upload(0x1c10+sm,slot,2);
                assert(upload(map,0,1) == 5);
                for (unsigned j = 1; j <= 5; ++j)
                    printf("PDO %u %04x %u %08" PRIx32 "\n",sm,map,j,upload(map,j,4));
            }
        }
        return 0;
    }
#ifdef MCU_HAL_LAB_SYNC0
    bool wire = !strcmp(argv[1], "dc-wire");
    uint32_t period = 10000000;
#if defined(SHAFT_DIRECT) && defined(SHAFT_MULTIRATE)
    if (!strcmp(argv[1],"dc-125")) period = 125000;
    if (!strcmp(argv[1],"dc-62")) period = 62500;
#endif
    if (wire || period != 10000000 || !strcmp(argv[1], "tracking") || !strcmp(argv[1], "dc-virtual") || !strcmp(argv[1], "dc-loss")) {
        start(); preop();
        configure_sm(2, PDO_RX, 26, 0x64);
        configure_sm(3, PDO_TX, 26, 0x20);
        memory[0x981] = 3;
        put32(memory + 0x9a0, period);
        request_state(4); expect_state(4,0);
        assert(upload(0x1c32,1,2) == 2);
        request_state(8);
        unsigned origin = now_ticks;
        for (unsigned j = 1; j <= 450000000u/period; ++j) {
            if (period == 10000000) now_ticks += 10000;
            else now_ticks = origin + j*period/(1000*tick_us);
            event_set(0x404);
            service();
            if (period == 10000000) service();
            assert(!(get16(memory+0x220) & 4));
        }
        expect_state(8,0);
        if (!strcmp(argv[1], "tracking")) {
            for (unsigned j = 0; j < 4; ++j) {
                unsigned cw = j < 2 ? 6 : 7;
                now_ticks += 10000;
                send_lab(cw,cw,8,8,0,0);
                event_set(4); service();
            }
            tracking();
            return 0;
        }
#if defined(SHAFT_DIRECT) && defined(SHAFT_MULTIRATE)
        if (period != 10000000) {
            /* Deliver simultaneous events at absolute timestamps with +/-1 us
             * jitter quantized to 2 us. Use one tick per SPI call for budgets.
             * ACK and state are real SSC. No CPU deadline is simulated. */
            extern uint32_t lab_steps[3];
            uint32_t count = 100000000u/period;
            uint32_t peak = 0, worst = 0, steps = 0;
            origin = now_ticks;
            for (uint32_t j=1; j<=count*2; ++j) {
                uint32_t due = origin + (j*period/1000u + j%3u - 1)/tick_us;
                assert(due >= now_ticks);
                now_ticks = due;
                unsigned cw = j < 4 ? 6 : j < 8 ? 7 : 15;
                uint8_t *rx = memory + PDO_RX;
                for (unsigned a=0; a<2; ++a,rx+=13) {
                    put16(rx,cw);
                    put16(rx+10,(uint16_t)(a ? -250 : 250));
                    rx[12] = 10;
                }
                operations = wire_bytes = rx_frames = tx_frames = fast_reads = 0;
                event_set(0x404);
                service();
                assert(get16(memory+0x130)==8 && rx_frames==1 && tx_frames==1);
                assert(!(get16(memory+0x220)&0x404));
                if (j==count) steps=lab_steps[0];
                if (j<=count) continue;
                if (wire_bytes>peak) peak=wire_bytes;
                /* Nominal full programmed waits + shifted bytes, no SW time. */
                uint32_t ns = (wire_bytes*4u + operations*5u + fast_reads*3u)*1000u;
                if ((ns+11)/12>worst) worst=(ns+11)/12;
            }
            uint32_t ran=lab_steps[0]-steps;
            assert(ran+1 >= 100*SHAFT_KHZ && ran <= 100*SHAFT_KHZ+1);
            assert((int16_t)get16(memory+PDO_TX+10)>100);
            assert((int16_t)get16(memory+PDO_TX+23)<-100);
            printf("Sync0 stimulus %u ns OP %u updates, %u inner steps/100ms, peak %u B, "
                   "wire+wait model %u ns, no CPU budget validation\n",
                   period,count,ran,peak,worst);
            /* Recovering events with both old enable words must not rearm. */
            uint32_t held = lab_steps[0];
            now_ticks += (3*period+1999u)/2000u;
#ifdef SHAFT_IRQ
            now_ticks+=500/SHAFT_KHZ+1;
            interrupt_until_now(false);
            assert(shaft_expirations && lab_steps[0]>held && inside_spi);
            held=lab_steps[0];
            printf("independent timeout, %u of %u IRQs inside SPI\n",inside_spi,fired);
#endif
            for (unsigned i=0; i<5; ++i) {
                event_set(0x404);
                service();
                now_ticks += 2;
            }
            assert(lab_steps[0]==held);
            assert(!get16(memory+PDO_TX+10) && !get16(memory+PDO_TX+23));
            puts("PASS short DC age latch, no restart with stale enable");
            return 0;
        }
#endif
        for (unsigned j = 0; j < 32; ++j) {
            unsigned cw = j < 2 ? 6 : j < 4 ? 7 : 15;
            now_ticks += 10000;
            send_lab(cw,cw,10,10,250,-250);
            event_set(4); service();
        }
        assert((int16_t)get16(memory+PDO_TX+10) > 100);
        assert((int16_t)get16(memory+PDO_TX+23) < -100);
        if (wire) {
            /* Count full service accesses under simultaneous Sync0 and PDO events.
             * This measures wire demand, not elapsed time at a new DC period. */
            unsigned peak = 0, max_ops = 0;
            uint32_t total = 0;
            for (unsigned j = 0; j < 128; ++j) {
                operations = wire_bytes = rx_frames = tx_frames = 0;
                now_ticks += 10000;
                event_set(0x404);
                service();
                assert(rx_frames == 1 && tx_frames == 1);
                assert(!(get16(memory+0x220) & 0x404));
                total += wire_bytes;
                if (wire_bytes > peak) peak = wire_bytes;
                if (operations > max_ops) max_ops = operations;
            }
            printf("DC 128 updates, total=%u bytes, peak=%u bytes, %u frames, "
                   "24 MHz wire floor=%u ns (125us=%s 62.5us=%s)\n",
                   total, peak, max_ops, (peak*1000+2)/3,
                   peak <= 375 ? "within-wire-only" : "over",
                   peak <= 187 ? "within-wire-only" : "over");
            return 0;
        }
        if (!strcmp(argv[1], "dc-loss")) {
            now_ticks += 45000;
            service(); service();
            assert(get16(memory+0x130) == 0x14);
            assert(get16(memory+0x134) == 0x2c);
            assert(upload(0x6040,0,2) == 0 && upload(0x6840,0,2) == 0);
            assert(upload(0x6077,0,2) == 0 && upload(0x6877,0,2) == 0);
            assert(upload(0x6061,0,1) == 0 && upload(0x6861,0,1) == 0);
            printf("PASS DC loss, AL code=%04x\n",get16(memory+0x134));
        } else puts("PASS simulated 10 ms Sync0, OP and 2-axis torque feedback");
        return 0;
    }
#endif
    if (!strcmp(argv[1], "tracking") || !strcmp(argv[1], "sweep") ||
#ifdef SHAFT_HOST_AB
        !strcmp(argv[1], "circle") || !strcmp(argv[1], "circle-base") ||
#ifdef SHAFT_TUNED_CSP
        !strcmp(argv[1], "circle-ff") ||
#endif
#endif
        !strcmp(argv[1], "virtual") || !strcmp(argv[1], "bad-size")) {
        virtual_test(argv[1]); return 0;
    }
#endif
    if (strcmp(argv[1], "protocol") == 0) { protocol(); return 0; }
    if (strcmp(argv[1], "segmented-ca") == 0) { segmented_complete_access(); return 0; }
    if (strcmp(argv[1], "sm-stall") == 0) {
        before = operations;
        stall_sm = true;
        assert(mcu_hal_ssc_start(&esc, 50u) == MCU_HAL_ETIMEOUT);
        assert(operations - before >= 40u && operations - before < 60u);
        assert(esc.csr_timeout_ticks == 5000u); /* inner capped budget restored */
    } else if (strcmp(argv[1], "invalid-sm") == 0) {
        start(); configure_sm(1, MBX_TX, 8u, 0x22u);
        request_state(2u); expect_state(0x11u, 0x16u);
    } else if (strcmp(argv[1], "dc-reject") == 0) {
        start(); preop(); two_axes(); memory[0x981] = 3u;
        request_state(4u); expect_state(0x12u, 0x30u);
    } else if (strcmp(argv[1], "pdi-failure") == 0) {
        start(); fail_io = true;
        assert(mcu_hal_ssc_service() == MCU_HAL_EIO);
    } else if (strcmp(argv[1], "clock-gap") == 0) {
        start(); now_ticks += 100001u;
        before = operations;
        assert(mcu_hal_ssc_service() == MCU_HAL_ETIMEOUT);
        assert(operations == before);
    } else if (strcmp(argv[1], "timer-wrap") == 0) {
        start(); now_ticks += 6000u;
        service(); assert(now_ticks < 10000u);
        preop(); assert(upload(0x1000u, 0u, 4u) == 0x00020192u);
    } else if (strcmp(argv[1], "outside-guard") == 0) {
        uint16_t value = 0;
        start(); before = operations;
        HW_EscReadWord(value, 0x130u);
        assert(mcu_hal_ssc_last_error() == MCU_HAL_ESTATE && operations == before);
    } else if (strcmp(argv[1], "allocation-exhaustion") == 0) {
        start(); pAPPL_MainLoop = exhaust_pool;
        assert(mcu_hal_ssc_service() == MCU_HAL_ERANGE);
    } else {
        fprintf(stderr, "unknown scenario %s\n", argv[1]); return 2;
    }
    if (mcu_hal_ssc_last_error() != MCU_HAL_OK) {
        mcu_hal_status_t error = mcu_hal_ssc_last_error();
        before = operations;
        assert(!esc.initialized && mcu_hal_ssc_al_state() == 0u);
        assert(mcu_hal_ssc_service() == error && operations == before);
        assert(mcu_hal_ssc_start(&esc, 50000u) == MCU_HAL_EBUSY);
    }
    printf("PASS %s: actual SSC with modeled ESC\n", argv[1]);
    return 0;
}
