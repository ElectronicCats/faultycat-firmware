// FaultyCat v3 — firmware entrypoint.
//
// F3-4: diagnostic stream migrates from the pico-sdk stdio_usb default
// (single-CDC) to CDC2 "Scanner Shell" on our composite. The banner,
// button events, HV state, crowbar transitions, and periodic snapshot
// line all appear there now — connect with `picocom /dev/ttyACM<N>`
// where N is whichever of our four CDCs is the third (iInterface
// "FaultyCat Scanner Shell").
//
// Output is gated on `usb_composite_cdc_connected(USB_CDC_SCANNER)`
// so we don't accumulate TX bytes nobody's reading. First connection
// prints the banner so you don't have to reset the device to see it.

#include <stdarg.h>
#include <stdio.h>

#include "hardware/watchdog.h"

#include "crowbar_campaign.h"
#include "crowbar_mosfet.h"
#include "crowbar_proto.h"
#include "emfi_campaign.h"
#include "emfi_capture.h"
#include "emfi_proto.h"
#include "emfi_pulse.h"
#include "buspirate_compat.h"
#include "campaign_manager.h"
#include "ext_trigger.h"
#include "flashrom_serprog.h"
#include "hal/gpio.h"
#include "hal/time.h"
#include "hal/uart.h"
#include "hv_charger.h"
#include "i2c_core.h"
#include "logic_analyzer.h"
#include "jtag_core.h"
#include "board_v2.h"
#include "pinout_scanner.h"
#include "swd_bus_lock.h"
#include "scanner_io.h"
#include "swd_dp.h"
#include "swd_mem.h"
#include "swd_phy.h"
#include "sump_ols.h"
#include "target_monitor.h"
#include "uart_passthrough.h"
#include "firmware_version.h"
#include "ui_buttons.h"
#include "ui_leds.h"
#include "usb_composite.h"

#include <stdlib.h>
#include <string.h>

#define BUTTON_POLL_PERIOD_MS 20u
#define SNAPSHOT_PERIOD_MS    500u
#define EMFI_MANUAL_WIDTH_US  5u

// F11 release: the JTAG sub-shell + direct-SWD sub-shell + `scan jtag`
// are WIP and hidden from the public surface (see `shell_help` and
// `process_shell_line` / `process_scan_subcmd`). Their cmd_* helpers
// are still compiled in — v3.1 simply re-wires the dispatcher — but
// without dispatcher entries the compiler treats them as unused, which
// becomes a hard error under `-Wunused-function -Werror`. Mark them
// `FW_WIP_UNUSED` so they survive the cut without warnings.
#define FW_WIP_UNUSED __attribute__((unused))

// Shell input modes — F8-3 introduced the dispatcher, F8-4 plugs in
// the BusPirate binary parser, F8-5 will plug in serprog. While in a
// binary mode we route every CDC2 byte through the corresponding
// service's feed_byte() and we GAG the diag snapshot stream so it
// doesn't shred the binary protocol. Declared this high in the file
// so diag_printf (just below) can see it.
typedef enum {
    SHELL_MODE_TEXT      = 0,
    SHELL_MODE_BUSPIRATE = 1,
    SHELL_MODE_SERPROG   = 2,
    SHELL_MODE_SUMP      = 3,
} shell_mode_t;

static shell_mode_t s_shell_mode = SHELL_MODE_TEXT;

// -----------------------------------------------------------------------------
// Diag log — vsnprintf into a stack buffer, shove into CDC2. Non-blocking;
// drops on a full TX FIFO, which is the right behaviour for diagnostics.
// -----------------------------------------------------------------------------

static void diag_printf(const char* fmt, ...) {
    if (!usb_composite_cdc_connected(USB_CDC_SCANNER)) {
        return;
    }
    // F8-4: while CDC2 is in a binary mode (BusPirate / serprog) the
    // shell stream is owned by the foreign protocol — emitting diag
    // text would corrupt OpenOCD / flashrom traffic. Gag.
    if (s_shell_mode != SHELL_MODE_TEXT) {
        return;
    }
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n >= (int)sizeof(buf)) {
        n = (int)sizeof(buf) - 1;
    }
    usb_composite_cdc_write(USB_CDC_SCANNER, buf, (size_t)n);
}

// Set once in main() from the watchdog scratch marker, printed by the
// banner on the next scanner-CDC connection. Survives until the first
// terminal attaches; not cleared so every new terminal sees the warning.
static bool s_wdt_reboot = false;

static void diag_banner(void) {
    diag_printf("\n========================================\n");
    diag_printf("FaultyCat v3 — F8 diag (composite scanner CDC + unified shell)\n");
    diag_printf("Firmware version: %s\n", FW_VERSION_STR);
    diag_printf("========================================\n");
    diag_printf("!! HV WARNING — plastic shield + coil MUST be installed.\n");
    diag_printf("!! Do NOT leave the SMA open with HV armed.\n\n");
    diag_printf(" ARM button   : toggle HV charger on/off (60s auto-disarm)\n");
    diag_printf(" PULSE button : FIRE EMFI pulse (%u us) — armed+charged only\n",
                EMFI_MANUAL_WIDTH_US);
    diag_printf("                auto-disarms after fire\n");
    diag_printf(" CROWBAR      : controlled via CDC1 (crowbar_proto)\n");
    diag_printf(" EMFI         : controlled via CDC0 (emfi_proto)\n");
    diag_printf(" SCANNER      : line-buffered shell on this CDC (CDC2)\n");
    diag_printf("                type `?` for the command list\n");
    diag_printf("                (JTAG / direct-SWD verbs: WIP, hidden)\n");
    diag_printf(" Snapshot every %u ms.\n\n", SNAPSHOT_PERIOD_MS);
    if (s_wdt_reboot) {
        diag_printf("WDT: recovered from a watchdog reset — the main loop had\n");
        diag_printf("WDT: stopped feeding it (hard fault or blocking wait).\n\n");
    }
}

// -----------------------------------------------------------------------------
// Top-level diagnostic shell on CDC2 (F6-5 → F8-3)
//
// Tiny line-buffered text parser shared by all the v3 debug services.
// Lets the operator drive everything from a serial terminal or from
// a host tool without needing a host-side CMSIS-DAP stack
// (that lands in F7). The shell shares CDC2 with the
// diag snapshot stream — outputs use a service prefix so the
// host-side filters can demux:
//
//   SHELL:    top-level menu / help / unknown-cmd errors
//   SWD:      F6 SWD subshell (`swd <subcmd>`)
//   JTAG:     F8-1 JTAG subshell (`jtag <subcmd>`)
//   SCAN:     F8-2 pinout scanner (`scan jtag` / `scan swd`)
//   BPIRATE:  F8-4 BusPirate binary mode entry/exit (placeholder
//             until F8-4 lands the real protocol parser).
//   SERPROG:  F8-5 flashrom serprog mode entry/exit (placeholder).
//
// Mode switches (`buspirate enter`, `serprog enter`) currently emit
// a "not_yet_implemented" error so the parser shape is stable for
// F8-4 / F8-5 to plug in without further surgery on this file.
// -----------------------------------------------------------------------------

#define SHELL_BUF_LEN 96u

static char shell_buf[SHELL_BUF_LEN];
static uint16_t shell_pos    = 0u;
static bool swd_shell_inited = false;

static void shell_print(const char* s) {
    if (!s)
        return;
    usb_composite_cdc_write(USB_CDC_SCANNER, s, strlen(s));
}

static void shell_printf(const char* fmt, ...) {
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0)
        return;
    if (n >= (int)sizeof(buf))
        n = (int)sizeof(buf) - 1;
    usb_composite_cdc_write(USB_CDC_SCANNER, buf, (size_t)n);
}

static void shell_help(void) {
    shell_print("SHELL: commands —\n");
    shell_print("SHELL:   ? | help\n");
    shell_print("SHELL:   version                                       report firmware version\n");
    shell_print(
        "SHELL:   reset <gp> [<ms>]                             pulse target reset (active-low)\n");
    shell_print("SHELL: --- Pinout scan ---\n");
    shell_print("SHELL:   scan swd  [<targetsel_hex>]                  P(8,2)=56 perms\n");
    shell_print("SHELL:   scan i2c                                    P(8,2)=56 perms\n");
    shell_print(
        "SHELL:   i2c probe <sda> <scl>                       rescan addrs on known pins\n");
    shell_print("SHELL: --- Logic analyzer (protocol-agnostic, GP0..GP7) ---\n");
    shell_print(
        "SHELL:   la <us> <n> [bin] [trig=<ch>[:<ms>]]        raw GP0..GP7 capture, hex/binary\n");
    shell_print(
        "SHELL:   la sump enter                               SUMP/OLS for PulseView/sigrok\n");
    shell_print("SHELL:                                                exit on host disconnect\n");
    shell_print("SHELL:   gpio <ch> <0|1>                             drive scanner channel out\n");
    shell_print("SHELL: --- Target ADC profile (HV-safe) ---\n");
    shell_print("SHELL:   adc start|stop|status                      8KB GP29 ring; read via emfi capture\n");
    shell_print("SHELL: --- Campaign (F9) ---\n");
    shell_print("SHELL:   campaign status                              show state + counters\n");
    shell_print("SHELL:   campaign stop                                halt running sweep\n");
    shell_print("SHELL:   campaign drain [<n>]                         pop up to N results\n");
    shell_print(
        "SHELL:   campaign demo crowbar                        6-step LP sweep (HV-safe)\n");
    shell_print("SHELL: --- Mode switches (binary protocols) ---\n");
    shell_print(
        "SHELL:   buspirate enter [<tdi> <tdo> <tms> <tck>]    OpenOCD via BPv1 binary (F8-4)\n");
    shell_print("SHELL:                                                defaults: 0 1 2 3, exit "
                "with 0x0F\n");
    shell_print("SHELL:   serprog enter [<cs> <mosi> <miso> <sck>]     flashrom serprog (F8-5)\n");
    shell_print("SHELL:                                                defaults: 0 1 2 3, exit on "
                "host disconnect\n");
    shell_print("SHELL: --- UART passthrough (Target UART CDC) ---\n");
    shell_print(
        "SHELL:   uart enter [<baud> <n|e|o> <1|2>]            CH0=TX/CH1=RX, default 115200 N1\n");
    shell_print("SHELL:   uart baud <n> | parity <n|e|o> | stopbits <1|2>   live reconfigure\n");
    shell_print("SHELL:   uart status | exit\n");
    shell_print("SHELL: NOTE: JTAG and direct-SWD verbs (jtag *, swd *, scan jtag) are\n");
    shell_print("SHELL:       WIP and disabled in this release — they will respond `ERR wip`.\n");
}

static FW_WIP_UNUSED const char* ack_label(swd_dp_ack_t a) {
    switch (a) {
        case SWD_ACK_OK:
            return "OK";
        case SWD_ACK_WAIT:
            return "WAIT";
        case SWD_ACK_FAULT:
            return "FAULT";
        case SWD_ACK_PARITY_ERR:
            return "PARITY_ERR";
        case SWD_ACK_NO_TARGET:
            return "NO_TARGET";
    }
    return "UNKNOWN";
}

// Lazy-init: any swd_* command that needs the phy auto-inits with
// the scanner-header defaults if the operator hasn't called
// `swd init` yet. Saves typing in the common case.
static FW_WIP_UNUSED bool ensure_inited(void) {
    if (swd_shell_inited)
        return true;
    if (!swd_phy_init(BOARD_GP_SWCLK_DEFAULT, BOARD_GP_SWDIO_DEFAULT, BOARD_GP_SWRST_DEFAULT)) {
        shell_print("SWD: ERR phy_init_failed\n");
        return false;
    }
    swd_shell_inited = true;
    return true;
}

// Service-layer SWD bus mutex (services/swd_bus_lock), held around
// each command's actual DP/mem transaction so a concurrent campaign
// verify hook, pinout_scanner sweep, or future daplink_usb session
// can't interleave with an interactive shell command mid-transaction.
// try_acquire: fail fast with a shell-visible error rather than
// blocking the operator's terminal.
static FW_WIP_UNUSED bool swd_shell_lock(void) {
    if (!swd_bus_try_acquire(SWD_BUS_OWNER_SHELL)) {
        shell_print("SWD: ERR bus_busy (held by another service)\n");
        return false;
    }
    return true;
}

static FW_WIP_UNUSED void swd_shell_unlock(void) {
    swd_bus_release(SWD_BUS_OWNER_SHELL);
}

static FW_WIP_UNUSED void cmd_init(int argc, char** argv) {
    // F8-1 soft-lock: SWD and JTAG share GP0..GP7. Refuse SWD init
    // while JTAG owns the bus instead of silently corrupting both.
    if (jtag_is_inited()) {
        shell_print("SWD: ERR jtag_in_use (run `jtag deinit` first)\n");
        return;
    }
    if (swd_shell_inited) {
        swd_phy_deinit();
        swd_shell_inited = false;
    }
    uint8_t swclk = (argc >= 3) ? (uint8_t)strtoul(argv[2], NULL, 0) : BOARD_GP_SWCLK_DEFAULT;
    uint8_t swdio = (argc >= 4) ? (uint8_t)strtoul(argv[3], NULL, 0) : BOARD_GP_SWDIO_DEFAULT;
    int8_t nrst   = (argc >= 5) ? (int8_t)strtol(argv[4], NULL, 0) : (int8_t)BOARD_GP_SWRST_DEFAULT;
    if (!swd_phy_init(swclk, swdio, nrst)) {
        shell_print("SWD: ERR phy_init_failed\n");
        return;
    }
    swd_shell_inited = true;
    shell_printf("SWD: OK init swclk=GP%u swdio=GP%u nrst=%d\n", swclk, swdio, nrst);
}

static FW_WIP_UNUSED void cmd_deinit(void) {
    if (!swd_shell_inited) {
        shell_print("SWD: OK deinit (was already idle)\n");
        return;
    }
    swd_phy_deinit();
    swd_shell_inited = false;
    shell_print("SWD: OK deinit\n");
}

static FW_WIP_UNUSED void cmd_freq(int argc, char** argv) {
    if (argc < 3) {
        shell_print("SWD: ERR missing_khz\n");
        return;
    }
    if (!ensure_inited())
        return;
    if (!swd_shell_lock())
        return;
    uint32_t khz = (uint32_t)strtoul(argv[2], NULL, 0);
    swd_phy_set_clk_khz(khz);
    shell_printf("SWD: OK freq %u khz (clamped to range if needed)\n", khz);
    swd_shell_unlock();
}

static FW_WIP_UNUSED void cmd_connect(void) {
    if (!ensure_inited())
        return;
    if (!swd_shell_lock())
        return;
    uint32_t dpidr   = 0u;
    swd_dp_ack_t ack = swd_dp_connect(SWD_DP_TARGETSEL_RP2040_CORE0, &dpidr);
    if (ack == SWD_ACK_OK) {
        shell_printf("SWD: OK connect dpidr=0x%08lX\n", (unsigned long)dpidr);
    } else {
        shell_printf("SWD: ERR connect ack=%s\n", ack_label(ack));
    }
    swd_shell_unlock();
}

static FW_WIP_UNUSED void cmd_bus_detect(void) {
    if (!ensure_inited())
        return;
    if (!swd_shell_lock())
        return;
    uint32_t dpidr   = 0u;
    swd_dp_ack_t ack = swd_dp_bus_detect(&dpidr);
    if (ack == SWD_ACK_OK) {
        shell_printf("SWD: OK bus-detect dpidr=0x%08lX\n", (unsigned long)dpidr);
    } else {
        shell_printf("SWD: ERR bus-detect ack=%s\n", ack_label(ack));
    }
    swd_shell_unlock();
}

static FW_WIP_UNUSED void cmd_read32(int argc, char** argv) {
    if (argc < 3) {
        shell_print("SWD: ERR missing_addr\n");
        return;
    }
    if (!ensure_inited())
        return;
    if (!swd_shell_lock())
        return;
    uint32_t addr    = (uint32_t)strtoul(argv[2], NULL, 16);
    swd_dp_ack_t ack = swd_mem_init();
    if (ack != SWD_ACK_OK) {
        shell_printf("SWD: ERR mem_init ack=%s\n", ack_label(ack));
        swd_shell_unlock();
        return;
    }
    uint32_t val = 0u;
    ack          = swd_mem_read32(addr, &val);
    if (ack == SWD_ACK_OK) {
        shell_printf("SWD: OK read32 [0x%08lX]=0x%08lX\n", (unsigned long)addr, (unsigned long)val);
    } else {
        shell_printf("SWD: ERR read32 ack=%s\n", ack_label(ack));
    }
    swd_shell_unlock();
}

static FW_WIP_UNUSED void cmd_write32(int argc, char** argv) {
    if (argc < 4) {
        shell_print("SWD: ERR missing_addr_or_val\n");
        return;
    }
    if (!ensure_inited())
        return;
    if (!swd_shell_lock())
        return;
    uint32_t addr    = (uint32_t)strtoul(argv[2], NULL, 16);
    uint32_t val     = (uint32_t)strtoul(argv[3], NULL, 16);
    swd_dp_ack_t ack = swd_mem_init();
    if (ack != SWD_ACK_OK) {
        shell_printf("SWD: ERR mem_init ack=%s\n", ack_label(ack));
        swd_shell_unlock();
        return;
    }
    ack = swd_mem_write32(addr, val);
    if (ack == SWD_ACK_OK) {
        shell_printf("SWD: OK write32 [0x%08lX]<=0x%08lX\n", (unsigned long)addr,
                     (unsigned long)val);
    } else {
        shell_printf("SWD: ERR write32 ack=%s\n", ack_label(ack));
    }
    swd_shell_unlock();
}

static FW_WIP_UNUSED void cmd_reset(int argc, char** argv) {
    if (argc < 3) {
        shell_print("SWD: ERR missing_state\n");
        return;
    }
    if (!ensure_inited())
        return;
    if (!swd_shell_lock())
        return;
    bool assert_low = (argv[2][0] == '1');
    swd_phy_assert_reset(assert_low);
    shell_printf("SWD: OK reset asserted=%d level=%d\n", assert_low ? 1 : 0, swd_phy_reset_level());
    swd_shell_unlock();
}

// -----------------------------------------------------------------------------
// F8-1 JTAG sub-shell — `jtag <subcmd>`
//
// Same dispatcher style as the SWD section above. Output prefix is
// "JTAG:" so a host-side parser can demux SWD vs JTAG replies on the
// shared CDC2 stream.
// -----------------------------------------------------------------------------

static FW_WIP_UNUSED void cmd_jtag_init(int argc, char** argv) {
    if (swd_shell_inited) {
        shell_print("JTAG: ERR swd_in_use (run `swd deinit` first)\n");
        return;
    }
    if (argc < 6) {
        shell_print("JTAG: ERR usage: jtag init <tdi> <tdo> <tms> <tck> [<trst>]\n");
        return;
    }
    if (jtag_is_inited())
        jtag_deinit();
    jtag_pinout_t p = {
        .tdi  = (uint8_t)strtoul(argv[2], NULL, 0),
        .tdo  = (uint8_t)strtoul(argv[3], NULL, 0),
        .tms  = (uint8_t)strtoul(argv[4], NULL, 0),
        .tck  = (uint8_t)strtoul(argv[5], NULL, 0),
        .trst = (argc >= 7) ? (int8_t)strtol(argv[6], NULL, 0) : (int8_t)JTAG_PIN_TRST_NONE,
    };
    if (!jtag_init(&p)) {
        shell_print("JTAG: ERR init_failed (pin range or duplicate?)\n");
        return;
    }
    shell_printf("JTAG: OK init tdi=GP%u tdo=GP%u tms=GP%u tck=GP%u trst=%d\n", p.tdi, p.tdo, p.tms,
                 p.tck, p.trst);
}

static FW_WIP_UNUSED void cmd_jtag_deinit(void) {
    if (!jtag_is_inited()) {
        shell_print("JTAG: OK deinit (was already idle)\n");
        return;
    }
    jtag_deinit();
    shell_print("JTAG: OK deinit\n");
}

static FW_WIP_UNUSED void cmd_jtag_reset(void) {
    if (!jtag_is_inited()) {
        shell_print("JTAG: ERR not_inited (run `jtag init ...` first)\n");
        return;
    }
    jtag_reset_to_run_test_idle();
    shell_print("JTAG: OK reset (TAP → Run-Test/Idle)\n");
}

static FW_WIP_UNUSED void cmd_jtag_trst(void) {
    if (!jtag_is_inited()) {
        shell_print("JTAG: ERR not_inited\n");
        return;
    }
    jtag_assert_trst(); // no-op if no TRST wired
    shell_print("JTAG: OK trst pulse (no-op if no TRST)\n");
}

static FW_WIP_UNUSED void cmd_jtag_chain(void) {
    if (!jtag_is_inited()) {
        shell_print("JTAG: ERR not_inited\n");
        return;
    }
    size_t n = jtag_detect_chain_length();
    shell_printf("JTAG: OK chain devices=%u\n", (unsigned)n);
}

static FW_WIP_UNUSED void cmd_jtag_idcode(void) {
    if (!jtag_is_inited()) {
        shell_print("JTAG: ERR not_inited\n");
        return;
    }
    uint32_t ids[JTAG_MAX_DEVICES];
    size_t n = jtag_read_idcodes(ids, JTAG_MAX_DEVICES);
    if (n == 0u) {
        shell_print("JTAG: ERR no_target (chain length 0)\n");
        return;
    }
    shell_printf("JTAG: OK idcodes count=%u\n", (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        bool valid    = jtag_idcode_is_valid(ids[i]);
        uint32_t bank = (ids[i] >> 8) & 0xFu;
        uint32_t mfg  = (ids[i] >> 1) & 0x7Fu;
        uint32_t part = (ids[i] >> 12) & 0xFFFFu;
        uint32_t ver  = (ids[i] >> 28) & 0xFu;
        shell_printf("JTAG:   [%u] 0x%08lX %s mfg_bank=0x%X mfg_id=0x%02X "
                     "part=0x%04X ver=0x%X\n",
                     (unsigned)i, (unsigned long)ids[i], valid ? "VALID" : "INVALID",
                     (unsigned)bank, (unsigned)mfg, (unsigned)part, (unsigned)ver);
    }
}

// -----------------------------------------------------------------------------
// F8-2 pinout scanner sub-shell — `scan jtag` / `scan swd`
//
// Both scans iterate hundreds of permutations; each iteration calls
// usb_composite_task + the EMFI/crowbar pumps via scan_yield_progress
// so a long scan doesn't starve TinyUSB or stall an active campaign.
// Progress is printed on CDC2 every 100 iterations.
// -----------------------------------------------------------------------------

// Forward decls of the per-CDC pumps so scan_yield_progress can call
// them without dragging the function above the SWD shell block.
static void pump_emfi_cdc(void);
static void pump_crowbar_cdc(void);

static uint32_t s_scan_last_progress_print = 0u;

static void scan_yield_progress(uint32_t cur, uint32_t total) {
    // Keep TinyUSB and the campaigns alive between candidates so the
    // host sees CDC enumeration + can interrupt; honour the memory
    // rule on never starving tud_task during a long blocking op.
    usb_composite_task();
    pump_emfi_cdc();
    pump_crowbar_cdc();
    emfi_campaign_tick();
    crowbar_campaign_tick();

    // Print progress every 10 iterations. The 0-th iteration always
    // prints so the operator sees the scan started. Reset the
    // throttle counter at scan-start (cur=0) so a back-to-back
    // `scan jtag` then `scan swd` doesn't race the 10-step throttle.
    if (cur == 0u)
        s_scan_last_progress_print = 0u;
    if (cur == 0u || (cur - s_scan_last_progress_print) >= 10u) {
        shell_printf("SCAN: progress %lu/%lu\n", (unsigned long)cur, (unsigned long)total);
        s_scan_last_progress_print = cur;
    }
}

// Mutual exclusion across every scanner-header consumer: direct-SWD
// shell, JTAG shell/scan, I2C scan/probe, BusPirate (rides on
// jtag_core, so covered by jtag_is_inited()), serprog (bit-bangs raw
// GPIO with no jtag/swd flag of its own — needs its own check), and
// UART passthrough (owns UART0 on CH0/CH1). Every entry point below
// (`scan jtag`, `scan swd`, `scan i2c`, `i2c probe`, `buspirate
// enter`, `serprog enter`, `uart enter`) must route through this
// single check so a new consumer can't silently skip a neighbour.
static bool shell_bus_busy(const char* prefix) {
    if (jtag_is_inited()) {
        shell_printf("%s: ERR jtag_in_use (run `jtag deinit` first)\n", prefix);
        return true;
    }
    if (swd_shell_inited) {
        shell_printf("%s: ERR swd_in_use (run `swd deinit` first)\n", prefix);
        return true;
    }
    if (i2c_is_inited()) {
        shell_printf("%s: ERR i2c_in_use (wait for the running scan/probe to finish)\n", prefix);
        return true;
    }
    if (s_shell_mode == SHELL_MODE_SERPROG) {
        shell_printf("%s: ERR serprog_in_use (run `serprog exit` first)\n", prefix);
        return true;
    }
    if (uart_passthrough_is_enabled()) {
        shell_printf("%s: ERR uart_in_use (run `uart exit` first)\n", prefix);
        return true;
    }
    return false;
}

static FW_WIP_UNUSED void cmd_scan_jtag(void) {
    if (shell_bus_busy("SCAN"))
        return;
    shell_printf("SCAN: starting JTAG pinout scan over %u channels (P(%u,%u)=%lu)\n",
                 PINOUT_SCANNER_CHANNELS, PINOUT_SCANNER_CHANNELS, PINOUT_SCANNER_JTAG_PINS,
                 (unsigned long)PINOUT_SCANNER_JTAG_TOTAL);
    pinout_scan_jtag_result_t r;
    bool found = pinout_scan_jtag(&r, scan_yield_progress);
    if (!found) {
        shell_print("SCAN: jtag NO_MATCH (no valid IDCODE found)\n");
        return;
    }
    shell_printf("SCAN: jtag MATCH tdi=GP%u tdo=GP%u tms=GP%u tck=GP%u\n", r.tdi, r.tdo, r.tms,
                 r.tck);
    shell_printf("SCAN:   chain=%u idcode[0]=0x%08lX\n", (unsigned)r.chain_length,
                 (unsigned long)r.idcode);
}

static void cmd_scan_swd(int argc, char** argv) {
    if (shell_bus_busy("SCAN"))
        return;

    shell_printf("SCAN: starting SWD pinout scan over %u channels "
                 "(P(%u,%u)=%u) targetsel_compat=0x%08lX\n",
                 PINOUT_SCANNER_CHANNELS, PINOUT_SCANNER_CHANNELS, PINOUT_SCANNER_SWD_PINS,
                 PINOUT_SCANNER_SWD_TOTAL);
    pinout_scan_swd_result_t r;
    pinout_scan_swd_status_t status = pinout_scan_swd(&r, scan_yield_progress);
    if (status == PINOUT_SCAN_SWD_BUS_BUSY) {
        shell_print("SCAN: ERR bus_busy (SWD bus held by another service)\n");
        return;
    }
    if (status != PINOUT_SCAN_SWD_MATCH) {
        shell_print("SCAN: swd NO_MATCH (no OK DPIDR found)\n");
        return;
    }
    shell_printf("SCAN: swd MATCH swclk=GP%u swdio=GP%u\n", r.swclk, r.swdio);
    shell_printf("SCAN:   dpidr=0x%08lX targetsel_compat=0x%08lX\n", (unsigned long)r.dpidr,
                 (unsigned long)r.targetsel);
}

static void cmd_scan_i2c(void) {
    if (shell_bus_busy("SCAN"))
        return;

    shell_printf("SCAN: starting I2C pinout scan over %u channels (P(%u,%u)=%u)\n",
                 PINOUT_SCANNER_CHANNELS, PINOUT_SCANNER_CHANNELS, PINOUT_SCANNER_I2C_PINS,
                 PINOUT_SCANNER_I2C_TOTAL);
    pinout_scan_i2c_result_t r;
    pinout_scan_i2c_status_t status = pinout_scan_i2c(&r, scan_yield_progress);
    if (status == PINOUT_SCAN_I2C_BUS_BUSY) {
        shell_print("SCAN: ERR bus_busy (I2C bus held by another service)\n");
        return;
    }
    if (status != PINOUT_SCAN_I2C_MATCH) {
        shell_print("SCAN: i2c NO_MATCH (no ACKed address found)\n");
        return;
    }
    shell_printf("SCAN: i2c MATCH sda=GP%u scl=GP%u found=%u\n", r.sda, r.scl,
                 (unsigned)r.addr_count);
    for (size_t i = 0; i < r.addr_count; i++) {
        shell_printf("SCAN:   addr=0x%02X\n", r.addrs[i]);
    }
}

static void process_scan_subcmd(int argc, char** argv) {
    if (argc < 2) {
        shell_print("SCAN: ERR scan needs subcommand: swd, i2c\n");
        return;
    }
    const char* sub = argv[1];
    if (!strcmp(sub, "swd"))
        cmd_scan_swd(argc, argv);
    else if (!strcmp(sub, "i2c"))
        cmd_scan_i2c();
    else if (!strcmp(sub, "jtag")) {
        // F11 release: `scan jtag` is WIP and hidden from the public
        // surface. The implementation (cmd_scan_jtag + service_jtag +
        // service_pinout_scanner) is still compiled in; v3.1 will
        // re-expose it once the JTAG path is validated end-to-end.
        shell_print("SCAN: ERR wip (scan jtag not available in this release)\n");
    } else {
        shell_printf("SCAN: ERR unknown_subcmd: %s (try `?`)\n", sub);
    }
}

// -----------------------------------------------------------------------------
// I2C manual probe — `i2c probe <sda> <scl>`
//
// Once `scan i2c` (or a prior probe) has told the operator which two
// channels carry SDA/SCL, re-running the full P(8,2)=56 sweep just to
// refresh the address list is wasted time — same motivation as `swd
// connect` defaulting to fixed pins instead of re-scanning. This
// reuses the bus mutex contract from pinout_scan_i2c (try_acquire as
// SWD_BUS_OWNER_I2C_SCANNER) so a probe can't interleave with a
// concurrent sweep or another service on the header.
// -----------------------------------------------------------------------------

static void cmd_i2c_probe(int argc, char** argv) {
    if (argc < 4) {
        shell_print("I2C: ERR usage: i2c probe <sda> <scl>\n");
        return;
    }
    if (shell_bus_busy("I2C"))
        return;
    uint8_t sda = (uint8_t)strtoul(argv[2], NULL, 0);
    uint8_t scl = (uint8_t)strtoul(argv[3], NULL, 0);
    if (!swd_bus_try_acquire(SWD_BUS_OWNER_I2C_SCANNER)) {
        shell_print("I2C: ERR bus_busy (held by another service)\n");
        return;
    }
    if (!i2c_init(sda, scl, 100)) {
        shell_print("I2C: ERR init_failed (pin range or duplicate?)\n");
        swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
        return;
    }
    uint8_t addrs[PINOUT_SCANNER_I2C_MAX_ADDRS];
    size_t n = i2c_bus_scan(addrs, PINOUT_SCANNER_I2C_MAX_ADDRS);
    i2c_deinit();
    swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
    if (n == 0) {
        shell_printf("I2C: NO_MATCH sda=GP%u scl=GP%u (no ACKed address)\n", sda, scl);
        return;
    }
    shell_printf("I2C: OK probe sda=GP%u scl=GP%u found=%u\n", sda, scl, (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        shell_printf("I2C:   addr=0x%02X\n", addrs[i]);
    }
}

// -----------------------------------------------------------------------------
// Passive digital logic analyzer — `la <us> <n> [bin]` (Option A from
// docs/I2C_LOGIC_ANALYZER_PLAN.md §"Salida sobre CDC2"): streams raw GP0..GP7
// samples as plain hex text (or binary) over the existing shell — no new
// protocol, no SHELL_MODE_* switch. Protocol-agnostic: decode happens
// host-side (see docs/LOGIC_ANALYZER.md). The driver captures continuously
// into a ring buffer (docs/I2C_LA_DMA_TIMER_PLAN.md); this command drains
// that ring to USB as it fills, so `n` (total samples) is no longer capped
// at the buffer size.
// -----------------------------------------------------------------------------

// Upper bound on retrying a stalled USB write (host not draining, USB
// glitch). Without this, a TX ring buffer that never frees up would
// spin cmd_la's retry loop forever and wedge the whole shell, not
// just this command — worse than the short/garbled hexdump it replaces.
// 5s gives a slow/loaded host (e.g. pyserial polling in small chunks)
// enough room to drain a full buffer's worth of samples without the
// firmware giving up mid-transfer.
#define LA_WRITE_RETRY_MAX_MS 5000u

// Default bound on cmd_la's trigger wait (`trig=<ch>`), overridable per
// call via `trig=<ch>:<timeout_ms>`. Unlike SUMP (whose trigger wait is
// bounded by the user closing PulseView / sending CMD_FORCE_EXIT), a
// shell command must hand control back to the CLI on its own — an idle
// or unresponsive target must not hang the whole CDC shell.
#define LA_TRIGGER_TIMEOUT_MS 5000u

// Write `len` bytes to the scanner CDC, retrying partial writes while
// pumping USB. tud_cdc_n_write() (behind usb_composite_cdc_write) silently
// truncates when the TX ring buffer is full instead of blocking — at full
// speed the stream fills it well before the host drains it over USB, so
// partial writes must be retried or the host sees a short, garbled hex
// stream. hal_busy_wait_us() does NOT service tud_task, so usb_composite_
// task() is pumped here or the TX FIFO completion never frees the ring.
// Returns false (and gives up) once LA_WRITE_RETRY_MAX_MS elapses.
static bool la_cdc_write_all(const char* data, size_t len) {
    size_t off           = 0;
    uint32_t write_start = hal_now_ms();
    while (off < len) {
        off += usb_composite_cdc_write(USB_CDC_SCANNER, data + off, len - off);
        if (off < len) {
            if ((uint32_t)(hal_now_ms() - write_start) >= LA_WRITE_RETRY_MAX_MS)
                return false;
            usb_composite_task();
            hal_busy_wait_us(1000);
        }
    }
    return true;
}

// Drains the logic analyzer's ring to the scanner CDC for exactly `n`
// samples starting at `start` (a la_total()-space cursor — 0 for the
// no-trigger case, or the trigger+pretrigger-adjusted cursor cmd_la
// computes via la_wait_for_trigger/la_apply_pretrigger), then
// stops/deinits the capture and releases the SWD bus owner token. Used
// by cmd_la after it prints the summary line.
//
// `binary`: false sends each sample as 2 hex chars (human-readable, safe
// over a text shell, but ~2x the bytes-on-wire of the raw samples — at fast
// sample rates this can exceed USB FS CDC throughput before the firmware's
// own ring even laps, see LA_CAPTURE_BUFFER_BYTES). true sends the raw
// sample bytes verbatim, halving the wire bytes so 1us/sample captures have
// headroom to keep up. Either way the host already knows `n` from the
// summary line it just received, so it reads exactly `n` bytes (binary) or
// `n*2` hex chars (text) — no in-band framing needed for either format.
static void la_stream_and_finish(uint32_t start, uint32_t n, bool binary) {
    const uint8_t* buf = la_buffer();
    uint32_t cursor    = start; // samples streamed so far, in la_total() space
    uint32_t end       = start + n;
    bool overflow      = false;
    bool gave_up       = false;

    // Drain the ring continuously until n samples have streamed. The PIO
    // SM paces samples regardless of bus activity, so la_total()
    // always advances and this loop always terminates at end.
    if (binary) {
        uint8_t chunk[64];
        size_t pos = 0;
        while (cursor < end && !gave_up) {
            uint32_t written = la_total();
            if (written > end)
                written = end;
            if (written - cursor > LA_CAPTURE_BUFFER_BYTES) {
                overflow = true;
                cursor   = written - LA_CAPTURE_BUFFER_BYTES;
            }
            while (cursor < written) {
                chunk[pos++] = buf[cursor % LA_CAPTURE_BUFFER_BYTES];
                cursor++;
                if (pos >= sizeof(chunk)) {
                    if (!la_cdc_write_all((const char*)chunk, pos)) {
                        gave_up = true;
                        break;
                    }
                    pos = 0;
                }
            }
            usb_composite_task();
        }
        if (pos > 0u && !gave_up)
            la_cdc_write_all((const char*)chunk, pos);
    } else {
        char line[80];
        size_t pos = 0;
        while (cursor < end && !gave_up) {
            uint32_t written = la_total();
            if (written > end)
                written = end; // don't stream past the requested count
            // If the DMA lapped the cursor, those samples are gone — skip
            // to the oldest still in the ring and flag it once.
            if (written - cursor > LA_CAPTURE_BUFFER_BYTES) {
                overflow = true;
                cursor   = written - LA_CAPTURE_BUFFER_BYTES;
            }
            while (cursor < written) {
                uint8_t b = buf[cursor % LA_CAPTURE_BUFFER_BYTES];
                pos += (size_t)snprintf(&line[pos], sizeof(line) - pos, "%02X", b);
                cursor++;
                if (pos >= sizeof(line) - 4) {
                    line[pos++] = '\n';
                    if (!la_cdc_write_all(line, pos)) {
                        gave_up = true;
                        break;
                    }
                    pos = 0;
                }
            }
            // Keep USB serviced while waiting for the timer to pace more.
            usb_composite_task();
        }
        if (pos > 0u && !gave_up) {
            line[pos++] = '\n';
            la_cdc_write_all(line, pos);
        }
    }

    la_stop();
    la_deinit();
    swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);

    if (gave_up)
        usb_composite_cdc_write_str(USB_CDC_SCANNER, "\nTRUNC\n");
    else if (overflow)
        usb_composite_cdc_write_str(USB_CDC_SCANNER, "\nOVERFLOW\n");
}

// Yield callback for la_wait_for_trigger's blocking wait — keeps USB
// serviced while cmd_la blocks for a trigger match. Minimal on purpose:
// unlike sp_yield_cb/sump_yield_cb, cmd_la doesn't interact with the
// EMFI/crowbar campaign services, so there's nothing else to pump here.
static void la_trigger_yield_cb(void* u) {
    (void)u;
    usb_composite_task();
}

// `la <us> <n> [bin] [trig=<ch>[:<timeout_ms>]]` — protocol-agnostic raw
// capture of GP0..GP7. Always samples the full 8-channel bank; which
// channel carries which signal is up to how the operator wires the
// header (see docs/LOGIC_ANALYZER.md). For host-side protocol decode use
// `la sump enter` (PulseView) instead.
//
// `trig=<ch>` blocks the capture window's start until channel `ch` goes
// low (idle-high assumed — an edge trigger would need real edge-detection
// state this doesn't have, see LA_CAPTURE_TRIGGER_IMPLEMENTATION_PLAN.md),
// then backs the window up by up to LA_PRETRIGGER_MIN samples so a
// decoder (e.g. UART) has idle history to sync on. Omitting `trig=` is
// byte-for-byte today's behavior: mask 0 matches as soon as any sample
// exists, so the window still effectively starts at sample 0.
static void cmd_la(int argc, char** argv) {
    if (argc < 3) {
        shell_print("LA: ERR usage: la <us> <n> [bin] [trig=<ch>[:<timeout_ms>]]\n");
        return;
    }
    if (shell_bus_busy("LA"))
        return;
    uint32_t us = (uint32_t)strtoul(argv[1], NULL, 0);
    uint32_t n  = (uint32_t)strtoul(argv[2], NULL, 0);

    int argi    = 3;
    bool binary = (argc > argi && !strcmp(argv[argi], "bin"));
    if (binary)
        argi++;

    if (n == 0u) {
        shell_print("LA: ERR n must be > 0\n");
        return;
    }

    uint8_t trigger_mask        = 0u;
    uint8_t trigger_value       = 0u;
    uint32_t trigger_timeout_ms = LA_TRIGGER_TIMEOUT_MS;
    if (argc > argi && !strncmp(argv[argi], "trig=", 5)) {
        const char* spec = argv[argi] + 5;
        int ch           = atoi(spec);
        if (ch < 0 || ch >= (int)LA_CHANNEL_COUNT) {
            shell_print("LA: ERR trig channel out of range (0-7)\n");
            return;
        }
        trigger_mask      = LA_SAMPLE_BIT(ch);
        trigger_value     = 0u; // fire when the channel goes low
        const char* colon = strchr(spec, ':');
        if (colon != NULL) {
            uint32_t ms = (uint32_t)strtoul(colon + 1, NULL, 0);
            if (ms != 0u)
                trigger_timeout_ms = ms;
        }
        argi++;
    }

    if (!swd_bus_try_acquire(SWD_BUS_OWNER_I2C_SCANNER)) {
        shell_print("LA: ERR bus_busy (held by another service)\n");
        return;
    }
    if (!la_init()) {
        shell_print("LA: ERR init_failed\n");
        swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
        return;
    }
    if (!la_start(us)) {
        shell_print("LA: ERR start_failed\n");
        la_deinit();
        swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
        return;
    }

    uint32_t cursor = la_wait_for_trigger(trigger_mask, trigger_value, la_trigger_yield_cb, NULL,
                                          trigger_timeout_ms);
    if (cursor == LA_NO_TRIGGER_MATCH) {
        shell_print("LA: ERR trigger_timeout\n");
        la_stop();
        la_deinit();
        swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
        return;
    }
    cursor = la_apply_pretrigger(cursor, n);

    shell_printf("LA: OK capture ch=GP0..GP7 stream n=%lu interval_us=%lu\n", (unsigned long)n,
                 (unsigned long)us);

    la_stream_and_finish(cursor, n, binary);
}

static void process_i2c_subcmd(int argc, char** argv) {
    if (argc < 2) {
        shell_print("I2C: ERR i2c needs subcommand: probe\n");
        return;
    }
    const char* sub = argv[1];
    if (!strcmp(sub, "probe"))
        cmd_i2c_probe(argc, argv);
    else
        shell_printf("I2C: ERR unknown_subcmd: %s (try `?`)\n", sub);
}

// -----------------------------------------------------------------------------
// F8-3 mode-switch placeholders for `buspirate enter` (F8-4) and
// `serprog enter` (F8-5).
//
// These emit a stable error shape today so:
//   1. The parser dispatch table is in place — F8-4 / F8-5 just
//      replace the placeholder with the real binary-mode pump.
//   2. A host-side probe can detect whether the firmware already
//      supports a given mode by sending the `enter` command and
//      inspecting the prefix.
//   3. The help text doesn't lie — operators see the planned modes
//      and a clear "not yet" status.
// -----------------------------------------------------------------------------

// -----------------------------------------------------------------------------
// F8-4 BusPirate compat — bridge callbacks + entry command
// -----------------------------------------------------------------------------

static void bp_write_byte_cb(uint8_t b, void* u) {
    (void)u;
    usb_composite_cdc_write(USB_CDC_SCANNER, &b, 1);
}

static bool bp_jtag_clock_bit_cb(bool tms, bool tdi, void* u) {
    (void)u;
    return jtag_clock_bit(tms, tdi);
}

static void bp_on_exit_cb(void* u) {
    (void)u;
    if (jtag_is_inited())
        jtag_deinit();
    s_shell_mode = SHELL_MODE_TEXT;
    shell_print("\nBPIRATE: OK exited (back to text shell)\n");
}

static const buspirate_compat_callbacks_t BP_CALLBACKS = {
    .write_byte     = bp_write_byte_cb,
    .jtag_clock_bit = bp_jtag_clock_bit_cb,
    .on_exit        = bp_on_exit_cb,
    .user           = NULL,
};

static void process_buspirate_subcmd(int argc, char** argv) {
    if (argc < 2 || strcmp(argv[1], "enter") != 0) {
        shell_print("BPIRATE: ERR usage: buspirate enter [<tdi> <tdo> <tms> <tck>]\n");
        return;
    }
    if (shell_bus_busy("BPIRATE"))
        return;
    bool explicit_pins = (argc >= 6);
    jtag_pinout_t p    = {
           .tdi  = explicit_pins ? (uint8_t)strtoul(argv[2], NULL, 0) : BOARD_GP_SCANNER_CH0,
           .tdo  = explicit_pins ? (uint8_t)strtoul(argv[3], NULL, 0) : BOARD_GP_SCANNER_CH1,
           .tms  = explicit_pins ? (uint8_t)strtoul(argv[4], NULL, 0) : BOARD_GP_SCANNER_CH2,
           .tck  = explicit_pins ? (uint8_t)strtoul(argv[5], NULL, 0) : BOARD_GP_SCANNER_CH3,
           .trst = JTAG_PIN_TRST_NONE,
    };
    if (!jtag_init(&p)) {
        shell_print("BPIRATE: ERR jtag_init_failed (pin range or duplicate?)\n");
        return;
    }
    buspirate_compat_init(&BP_CALLBACKS);
    shell_printf("BPIRATE: OK entering BBIO mode tdi=GP%u tdo=GP%u tms=GP%u tck=GP%u\n", p.tdi,
                 p.tdo, p.tms, p.tck);
    shell_print("BPIRATE: send 0x00 to handshake (BBIO1), 0x06 → OCD1, 0x0F to exit\n");
    // Set mode AFTER the prints so the diag-gate doesn't swallow them.
    s_shell_mode = SHELL_MODE_BUSPIRATE;
}

// -----------------------------------------------------------------------------
// F8-5 flashrom_serprog — bridge callbacks + SPI bit-bang + entry command
// -----------------------------------------------------------------------------

// Serprog SPI pinout — set at session start in `serprog enter`. The
// scanner header is GP0..GP7; defaults assign CS/MOSI/MISO/SCK to
// CH0..CH3 so the operator can leave the rest free for trigger
// monitoring during a flash dump.
static uint8_t s_sp_pin_cs   = BOARD_GP_SCANNER_CH0;
static uint8_t s_sp_pin_mosi = BOARD_GP_SCANNER_CH1;
static uint8_t s_sp_pin_miso = BOARD_GP_SCANNER_CH2;
static uint8_t s_sp_pin_sck  = BOARD_GP_SCANNER_CH3;
static bool s_sp_pins_owned  = false;

static void sp_write_byte_cb(uint8_t b, void* u) {
    (void)u;
    usb_composite_cdc_write(USB_CDC_SCANNER, &b, 1);
}

// SPI mode 0 (CPOL=0, CPHA=0), MSB-first per 25-series flash
// convention. Drive MOSI then pulse SCK low→high (target latches
// MOSI, presents next MISO bit) → sample MISO → high→low.
static uint8_t sp_xfer_byte_cb(uint8_t out, void* u) {
    (void)u;
    uint8_t in = 0u;
    for (int bit = 7; bit >= 0; bit--) {
        hal_gpio_put(s_sp_pin_mosi, (bool)((out >> bit) & 1u));
        hal_gpio_put(s_sp_pin_sck, true);
        if (hal_gpio_get(s_sp_pin_miso))
            in |= (uint8_t)(1u << bit);
        hal_gpio_put(s_sp_pin_sck, false);
    }
    return in;
}

static void sp_cs_set_cb(bool low, void* u) {
    (void)u;
    // CS is active-low. `low=true` means "assert" → drive low.
    hal_gpio_put(s_sp_pin_cs, !low);
}

static void sp_yield_cb(void* u) {
    (void)u;
    // Same cooperative-tasking shape as the F8-2 scan_yield_progress.
    usb_composite_task();
    pump_emfi_cdc();
    pump_crowbar_cdc();
    emfi_campaign_tick();
    crowbar_campaign_tick();
}

static void sp_release_pins(void) {
    if (!s_sp_pins_owned)
        return;
    hal_gpio_init(s_sp_pin_cs, HAL_GPIO_DIR_IN);
    hal_gpio_init(s_sp_pin_mosi, HAL_GPIO_DIR_IN);
    hal_gpio_init(s_sp_pin_miso, HAL_GPIO_DIR_IN);
    hal_gpio_init(s_sp_pin_sck, HAL_GPIO_DIR_IN);
    hal_gpio_set_pulls(s_sp_pin_cs, false, false);
    hal_gpio_set_pulls(s_sp_pin_mosi, false, false);
    hal_gpio_set_pulls(s_sp_pin_miso, false, false);
    hal_gpio_set_pulls(s_sp_pin_sck, false, false);
    s_sp_pins_owned = false;
}

static void sp_on_exit_cb(void* u) {
    (void)u;
    sp_release_pins();
    s_shell_mode = SHELL_MODE_TEXT;
    shell_print("\nSERPROG: OK exited (back to text shell)\n");
}

static const flashrom_serprog_callbacks_t SP_CALLBACKS = {
    .write_byte    = sp_write_byte_cb,
    .spi_cs_set    = sp_cs_set_cb,
    .spi_xfer_byte = sp_xfer_byte_cb,
    .yield         = sp_yield_cb,
    .on_exit       = sp_on_exit_cb,
    .user          = NULL,
};

static void process_serprog_subcmd(int argc, char** argv) {
    if (argc < 2 || strcmp(argv[1], "enter") != 0) {
        shell_print("SERPROG: ERR usage: serprog enter [<cs> <mosi> <miso> <sck>]\n");
        return;
    }
    if (shell_bus_busy("SERPROG"))
        return;
    bool explicit_pins = (argc >= 6);
    s_sp_pin_cs        = explicit_pins ? (uint8_t)strtoul(argv[2], NULL, 0) : BOARD_GP_SCANNER_CH0;
    s_sp_pin_mosi      = explicit_pins ? (uint8_t)strtoul(argv[3], NULL, 0) : BOARD_GP_SCANNER_CH1;
    s_sp_pin_miso      = explicit_pins ? (uint8_t)strtoul(argv[4], NULL, 0) : BOARD_GP_SCANNER_CH2;
    s_sp_pin_sck       = explicit_pins ? (uint8_t)strtoul(argv[5], NULL, 0) : BOARD_GP_SCANNER_CH3;

    // Drive idle states. CS high (deasserted), MOSI low, SCK low,
    // MISO input + pull-up (so a floating bus reads as 0xFF, the
    // 25-series no-chip-attached signature).
    hal_gpio_init(s_sp_pin_cs, HAL_GPIO_DIR_OUT);
    hal_gpio_init(s_sp_pin_mosi, HAL_GPIO_DIR_OUT);
    hal_gpio_init(s_sp_pin_sck, HAL_GPIO_DIR_OUT);
    hal_gpio_init(s_sp_pin_miso, HAL_GPIO_DIR_IN);
    hal_gpio_set_pulls(s_sp_pin_miso, true, false);
    hal_gpio_put(s_sp_pin_cs, true);
    hal_gpio_put(s_sp_pin_mosi, false);
    hal_gpio_put(s_sp_pin_sck, false);
    s_sp_pins_owned = true;

    flashrom_serprog_init(&SP_CALLBACKS);
    shell_printf("SERPROG: OK entering serprog mode cs=GP%u mosi=GP%u miso=GP%u sck=GP%u\n",
                 s_sp_pin_cs, s_sp_pin_mosi, s_sp_pin_miso, s_sp_pin_sck);
    shell_print("SERPROG: ready for `flashrom -p serprog:dev=/dev/ttyACM<N>`\n");
    shell_print("SERPROG: exit by closing the host port (DTR drop is detected)\n");
    s_shell_mode = SHELL_MODE_SERPROG;
}

// -----------------------------------------------------------------------------
// SUMP/OLS — the logic analyzer over the classic SUMP serial protocol,
// so PulseView/sigrok's stock "ols" driver can drive it directly (see
// docs/I2C_LA_DMA_TIMER_PLAN.md §6). Like serprog, SUMP has no in-band
// exit byte, so leaving the mode depends on the DTR-drop disconnect
// hook below. UX note (deliberate tradeoff, see plan doc): the
// operator must send `la sump enter` and then point
// PulseView/sigrok-cli at the same port before anything drops DTR —
// if it drops first, the firmware reverts to the text shell and the
// enter command has to be resent.
// -----------------------------------------------------------------------------

// sump_ols.c's do_arm() calls write_byte once per sample. Since the
// capture-then-dump rework the dump streams from a frozen buffer (the DMA
// is already stopped), so there is no producer to race — but flushing a
// single byte over USB per call would still crawl: each la_cdc_write_all
// pays TinyUSB bookkeeping and, on a full TX ring, a usb_composite_task
// pump + 1ms wait, per byte. Buffer into SUMP_WRITE_CHUNK_BYTES-sized
// chunks — same size as la_stream_and_finish's binary chunk — and flush
// with la_cdc_write_all(), which retries/gives-up once per chunk instead
// of once per byte. do_arm() calls the yield callback right after
// streaming the last sample of a capture (its trailing yield), so
// flushing the pending chunk from sump_yield_cb also guarantees the final
// partial chunk goes out without needing a dedicated "end of capture"
// hook.
//
// write_byte is also the ONLY output path emit_metadata()/CMD_ID use — it's
// shared by every SUMP reply, not just do_arm()'s sample stream. Those
// replies are short (4 bytes for CMD_ID, well under a chunk for
// CMD_METADATA) and happen outside do_arm(), so nothing ever calls
// sump_yield_cb to flush them — batching those the same way as sample bytes
// left them stuck in the buffer forever, which is why PulseView stopped
// recognizing the device (it never got an ID reply). sump_ols_is_capturing()
// is only true inside do_arm()'s streaming loop, so gate the batching on it
// and send anything else (ID, metadata, ...) straight through.
#define SUMP_WRITE_CHUNK_BYTES 64u

static uint8_t s_sump_write_chunk[SUMP_WRITE_CHUNK_BYTES];
static size_t s_sump_write_chunk_len = 0u;

static void sump_flush_write_chunk(void) {
    if (s_sump_write_chunk_len == 0u)
        return;
    la_cdc_write_all((const char*)s_sump_write_chunk, s_sump_write_chunk_len);
    s_sump_write_chunk_len = 0u;
}

static void sump_write_byte_cb(uint8_t b, void* u) {
    (void)u;
    if (!sump_ols_is_capturing()) {
        // Not a sample stream (ID reply, metadata, ...) — these are short,
        // infrequent, and have no other flush point, so send immediately.
        la_cdc_write_all((const char*)&b, 1);
        return;
    }
    s_sump_write_chunk[s_sump_write_chunk_len++] = b;
    if (s_sump_write_chunk_len >= SUMP_WRITE_CHUNK_BYTES)
        sump_flush_write_chunk();
}

static void sump_yield_cb(void* u) {
    (void)u;
    // Flush before the rest of the cooperative-tasking pump below so
    // partial chunks (including the final one at end-of-capture) go out
    // promptly instead of sitting buffered until the next full chunk.
    sump_flush_write_chunk();
    // Same cooperative-tasking shape as sp_yield_cb — keeps the rest
    // of the firmware alive during ARM's (potentially long) capture
    // stream.
    usb_composite_task();
    pump_emfi_cdc();
    pump_crowbar_cdc();
    emfi_campaign_tick();
    crowbar_campaign_tick();
}

static void sump_on_exit_cb(void* u) {
    (void)u;
    // Safety net: do_arm() always yields after its last write_byte (see
    // above), but flush here too in case that invariant ever changes.
    sump_flush_write_chunk();
    la_stop();
    la_deinit();
    swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
    s_shell_mode = SHELL_MODE_TEXT;
    shell_print("\nSUMP: OK exited (back to text shell)\n");
}

static const sump_ols_callbacks_t SUMP_CALLBACKS = {
    .write_byte = sump_write_byte_cb,
    .yield      = sump_yield_cb,
    .on_exit    = sump_on_exit_cb,
    .user       = NULL,
};

// `la sump enter` — enter SUMP/OLS mode for PulseView/sigrok. Captures
// the full GP0..GP7 bank; the operator wires whichever signals they want
// and picks the matching decoder host-side (see docs/LOGIC_ANALYZER.md).
// The session stays armed until the host sends CMD_FORCE_EXIT (0x0F,
// see sump_ols.c) — faultycmd's `force_exit_sump()` sends it once
// PulseView is done. No DTR/timing dependency, no main-loop changes
// needed for the SUMP path.
static void cmd_la_sump_enter(int argc, char** argv) {
    // argv: la sump enter
    if (argc < 3 || strcmp(argv[2], "enter") != 0) {
        shell_print("LA: ERR usage: la sump enter\n");
        return;
    }
    if (shell_bus_busy("LA"))
        return;
    if (!swd_bus_try_acquire(SWD_BUS_OWNER_I2C_SCANNER)) {
        shell_print("LA: ERR bus_busy (held by another service)\n");
        return;
    }
    if (!la_init()) {
        shell_print("LA: ERR init_failed\n");
        swd_bus_release(SWD_BUS_OWNER_I2C_SCANNER);
        return;
    }
    sump_ols_init(&SUMP_CALLBACKS);
    shell_print("LA: OK entering SUMP mode ch=GP0..GP7\n");
    shell_print("LA: point PulseView/sigrok-cli (driver 'ols') at this port NOW\n");
    // Set mode AFTER the prints, same ordering reason as buspirate/serprog.
    s_shell_mode = SHELL_MODE_SUMP;
}

// -----------------------------------------------------------------------------
// uart_passthrough — CDC3 ("Target UART") ↔ scanner-header UART0
// bridge. Unlike buspirate/serprog, control happens on CDC2's normal
// text shell (`uart enter/baud/parity/stopbits/exit/status`) while
// data flows separately on CDC3 — no shell-mode takeover needed.
// -----------------------------------------------------------------------------

// --- RX diagnostics (temporary — remove once the RX path is proven) --------
static volatile uint32_t s_dbg_fwd;     // bytes the pump handed to this cb
static volatile uint32_t s_dbg_cdc_acc; // bytes the host CDC actually accepted

static void uart_write_byte_cb(uint8_t b, void* u) {
    (void)u;
    s_dbg_fwd++;
    s_dbg_cdc_acc += (uint32_t)usb_composite_cdc_write(USB_CDC_TARGET, &b, 1);
}

static const uart_passthrough_callbacks_t UART_CALLBACKS = {
    .write_byte = uart_write_byte_cb,
    .user       = NULL,
};

static const char* uart_parity_label(hal_uart_parity_t p) {
    switch (p) {
        case HAL_UART_PARITY_EVEN:
            return "E";
        case HAL_UART_PARITY_ODD:
            return "O";
        default:
            return "N";
    }
}

static bool uart_parse_parity(const char* s, hal_uart_parity_t* out) {
    if (!strcmp(s, "n") || !strcmp(s, "N")) {
        *out = HAL_UART_PARITY_NONE;
        return true;
    }
    if (!strcmp(s, "e") || !strcmp(s, "E")) {
        *out = HAL_UART_PARITY_EVEN;
        return true;
    }
    if (!strcmp(s, "o") || !strcmp(s, "O")) {
        *out = HAL_UART_PARITY_ODD;
        return true;
    }
    return false;
}

static void process_uart_subcmd(int argc, char** argv) {
    if (argc < 2) {
        shell_print("UART: ERR uart needs subcommand (try `?`)\n");
        return;
    }
    const char* sub = argv[1];

    if (!strcmp(sub, "enter")) {
        if (shell_bus_busy("UART"))
            return;
        hal_uart_config_t cfg = {
            .baudrate  = (argc >= 3) ? strtoul(argv[2], NULL, 0) : 115200u,
            .data_bits = 8u,
            .stop_bits = (argc >= 5) ? (uint8_t)strtoul(argv[4], NULL, 0) : 1u,
            .parity    = HAL_UART_PARITY_NONE,
        };
        if (argc >= 4 && !uart_parse_parity(argv[3], &cfg.parity)) {
            shell_print("UART: ERR usage: uart enter [<baud> <n|e|o> <1|2>]\n");
            return;
        }
        if (!uart_passthrough_enable(cfg, &UART_CALLBACKS)) {
            shell_print("UART: ERR busy (scanner-header bus held by another service)\n");
            return;
        }
        shell_printf("UART: OK enabled baud=%lu parity=%s stopbits=%u on CH0(TX)/CH1(RX)\n",
                     (unsigned long)cfg.baudrate, uart_parity_label(cfg.parity), cfg.stop_bits);
        shell_print("UART: connect to the Target UART CDC for passthrough traffic\n");
        return;
    }
    if (!strcmp(sub, "exit")) {
        uart_passthrough_disable();
        shell_print("UART: OK disabled\n");
        return;
    }
    if (!strcmp(sub, "status")) {
        if (!uart_passthrough_is_enabled()) {
            shell_print("UART: disabled\n");
            return;
        }
        hal_uart_config_t cfg = uart_passthrough_get_config();
        shell_printf("UART: enabled baud=%lu parity=%s stopbits=%u\n", (unsigned long)cfg.baudrate,
                     uart_parity_label(cfg.parity), cfg.stop_bits);
        return;
    }
    if (!strcmp(sub, "baud")) {
        if (argc < 3) {
            shell_print("UART: ERR usage: uart baud <n>\n");
            return;
        }
        if (!uart_passthrough_is_enabled()) {
            shell_print("UART: ERR not_enabled (run `uart enter` first)\n");
            return;
        }
        uart_passthrough_set_baud(strtoul(argv[2], NULL, 0));
        shell_print("UART: OK baud updated\n");
        return;
    }
    if (!strcmp(sub, "parity")) {
        hal_uart_parity_t parity;
        if (argc < 3 || !uart_parse_parity(argv[2], &parity)) {
            shell_print("UART: ERR usage: uart parity <n|e|o>\n");
            return;
        }
        if (!uart_passthrough_is_enabled()) {
            shell_print("UART: ERR not_enabled (run `uart enter` first)\n");
            return;
        }
        uart_passthrough_set_parity(parity);
        shell_print("UART: OK parity updated\n");
        return;
    }
    if (!strcmp(sub, "stopbits")) {
        if (argc < 3) {
            shell_print("UART: ERR usage: uart stopbits <1|2>\n");
            return;
        }
        if (!uart_passthrough_is_enabled()) {
            shell_print("UART: ERR not_enabled (run `uart enter` first)\n");
            return;
        }
        uart_passthrough_set_stop_bits((uint8_t)strtoul(argv[2], NULL, 0));
        shell_print("UART: OK stopbits updated\n");
        return;
    }
    shell_printf("UART: ERR unknown_subcmd: %s (try `?`)\n", sub);
}

static void pump_uart_passthrough(void) {
    bool enabled = uart_passthrough_is_enabled();
    if (enabled) {
        uint8_t buf[64];
        size_t n = usb_composite_cdc_read(USB_CDC_TARGET, buf, sizeof(buf));
        uart_passthrough_pump(buf, n);
    }

    // --- temporary RX diagnostics, dumped to CDC2 once per second ----------
    // Heartbeat ALWAYS emits so `en=0` is visible. The bridge tears down
    // whenever the Target CDC (CDC3) drops DTR (see the disconnect handler
    // in the main loop), so closing the picocom on the target port disables
    // it — you'd then see nothing here on the old build. Watch on the
    // Scanner CDC (IF 0x04):
    //   IN  — did the byte reach UART0's RX FIFO at all, and was it clean?
    //         `rxpin` is the live GP1 level — a UART RX MUST idle at 1.
    //   OUT — did we forward it and did CDC3 (Target UART) accept it?
    static uint32_t last_dbg_ms;
    uint32_t now = hal_now_ms();
    if (now - last_dbg_ms < 1000u)
        return;
    last_dbg_ms = now;
    if (!enabled) {
        diag_printf("UARTDBG: en=0 (bridge disabled — run `uart enter` and keep the "
                    "Target UART CDC open; closing it tears the bridge down)\n");
        return;
    }
    hal_uart_rx_diag_t d;
    hal_uart_get_rx_diag(&d);
    diag_printf("UARTDBG-IN: en=1 rxpin=%lu fsel_tx=%lu fsel_rx=%lu cr=0x%03lX "
                "lcr=0x%02lX fr=0x%03lX rd=%lu fe=%lu pe=%lu be=%lu oe=%lu\n",
                (unsigned long)d.rx_level, (unsigned long)d.func_tx, (unsigned long)d.func_rx,
                (unsigned long)d.cr, (unsigned long)d.lcr_h, (unsigned long)d.fr,
                (unsigned long)d.bytes_read, (unsigned long)d.err_framing,
                (unsigned long)d.err_parity, (unsigned long)d.err_break,
                (unsigned long)d.err_overrun);
    diag_printf("UARTDBG-OUT: tgt_conn=%d fwd=%lu cdc_acc=%lu tx_dropped=%lu\n",
                (int)usb_composite_cdc_connected(USB_CDC_TARGET), (unsigned long)s_dbg_fwd,
                (unsigned long)s_dbg_cdc_acc, (unsigned long)uart_passthrough_get_tx_dropped());
}

// -----------------------------------------------------------------------------
// F9-3 campaign manager — engine adapters + shell sub-shell
//
// Two adapter executors bridge campaign_manager's per-step API onto
// the existing emfi_campaign / crowbar_campaign engine state
// machines. A single dispatcher picks the right one per
// `cfg->engine`. SWD bus mutex (swd_bus_lock) is acquired around the
// verify hook only — campaign_manager doesn't hold the bus during
// the fire path itself (engines don't touch SWD; only the optional
// post-fire verify hook does).
// -----------------------------------------------------------------------------

#define CAMPAIGN_FIRE_TIMEOUT_MS   10000u
#define CAMPAIGN_HV_CHARGE_WAIT_MS 3000u

// Cooperative wait — yields tud_task between checks so a long fire
// doesn't starve TinyUSB or the host.
static void campaign_yield_pump(void) {
    usb_composite_task();
    pump_emfi_cdc();
    pump_crowbar_cdc();
}

static bool campaign_executor_emfi(uint32_t step, uint32_t delay, uint32_t width, uint32_t power,
                                   uint8_t* out_fire, uint8_t* out_verify, uint32_t* out_target) {
    (void)step;
    (void)power; // F9-3: power axis unused for EMFI
                 // (HV is binary armed/charged); F10
                 // may map it to charge dwell time.
    // Preserve whatever trigger the operator last applied via the
    // engine's own CONFIGURE (e.g. the TUI's Campaign modal pins it on
    // `emfi` right before Start — see faultycmd-TUI app.py
    // `_on_configure`). Rebuilding this cfg with a hardcoded
    // EMFI_TRIG_IMMEDIATE every step silently discarded an
    // operator-selected external trigger.
    emfi_config_t prev;
    emfi_campaign_get_config(&prev);
    emfi_config_t cfg = {
        .trigger           = prev.trigger,
        .delay_us          = delay,
        .width_us          = width,
        .charge_timeout_ms = CAMPAIGN_HV_CHARGE_WAIT_MS,
        .repeat            = prev.repeat,  // preserve host multipulse setting
    };
    if (!emfi_campaign_configure(&cfg)) {
        *out_fire = CAMPAIGN_FIRE_CONFIGURE_ERR;
        return false;
    }
    if (!emfi_campaign_arm()) {
        *out_fire = CAMPAIGN_FIRE_ARM_ERR;
        return false;
    }

    // emfi_campaign_arm() is asynchronous: it only starts the HV charge
    // and sets state ARMING. The ARMING→CHARGED transition happens inside
    // emfi_campaign_tick()/tick_arming() once hv_charger_is_charged() goes
    // true. fire() rejects anything but CHARGED, so we must pump tick()
    // here until the cap is charged before calling fire(). The bound is
    // CAMPAIGN_HV_CHARGE_WAIT_MS + 500 ms so that, on a genuine charge
    // failure, the engine's own tick_arming timeout (== charge_timeout_ms)
    // wins the race and surfaces the real EMFI_ERR_HV_NOT_CHARGED cause
    // instead of this executor's generic timeout.
    uint32_t charge_start = hal_now_ms();
    while (true) {
        emfi_campaign_tick();
        emfi_status_t st;
        emfi_campaign_get_status(&st);
        if (st.state == EMFI_STATE_CHARGED) {
            break;
        }
        if (st.state == EMFI_STATE_ERROR) {
            *out_fire = (uint8_t)(CAMPAIGN_FIRE_ENGINE_ERR_FLAG | (uint8_t)st.err);
            return false;
        }
        if ((uint32_t)(hal_now_ms() - charge_start) > CAMPAIGN_HV_CHARGE_WAIT_MS + 500u) {
            *out_fire = CAMPAIGN_FIRE_CHARGE_TIMEOUT;
            return false;
        }
        campaign_yield_pump();
        hal_sleep_ms(1u);
    }

    if (!emfi_campaign_fire(CAMPAIGN_FIRE_TIMEOUT_MS)) {
        *out_fire = CAMPAIGN_FIRE_FIRE_REJECTED;
        return false;
    }

    // Wait for the engine to complete this fire. Yields cooperatively
    // every iteration so TinyUSB and the host_proto pumps stay alive.
    uint32_t start = hal_now_ms();
    while (true) {
        emfi_campaign_tick();
        emfi_status_t st;
        emfi_campaign_get_status(&st);
        if (st.state == EMFI_STATE_FIRED) {
            *out_fire   = CAMPAIGN_FIRE_OK;
            *out_target = st.delay_us_actual; // diag echo
            break;
        }
        if (st.state == EMFI_STATE_ERROR) {
            *out_fire = (uint8_t)(CAMPAIGN_FIRE_ENGINE_ERR_FLAG | (uint8_t)st.err);
            return false;
        }
        if (campaign_manager_stop_pending()) {
            // Honor a host STOP promptly instead of holding the charged
            // cap until the timeout below. disarm() bleeds the cap and
            // resets the engine; campaign_manager settles to STOPPED once
            // we return. Unlike crowbar, EMFI keeps the bounded wait — the
            // HV cap can't sit charged indefinitely (hv_charger auto-disarms
            // at 60 s), so an unbounded armed trigger wait isn't safe here.
            emfi_campaign_disarm();
            *out_fire = CAMPAIGN_FIRE_ABORTED;
            break;
        }
        if ((uint32_t)(hal_now_ms() - start) > CAMPAIGN_FIRE_TIMEOUT_MS) {
            *out_fire = CAMPAIGN_FIRE_ENGINE_STUCK; // engine-side stuck timeout
            return false;
        }
        campaign_yield_pump();
        hal_sleep_ms(1u);
    }
    return true;
}

static bool campaign_executor_crowbar(uint32_t step, uint32_t delay, uint32_t width, uint32_t power,
                                      uint8_t* out_fire, uint8_t* out_verify,
                                      uint32_t* out_target) {
    (void)step;
    crowbar_out_t output = (power == 2u) ? CROWBAR_OUT_HP : CROWBAR_OUT_LP;
    // Preserve whatever trigger the operator last applied via the
    // engine's own CONFIGURE (e.g. the TUI's Campaign modal pins it on
    // `crowbar` right before Start — see faultycmd-TUI app.py
    // `_on_configure`). Rebuilding this cfg with a hardcoded
    // CROWBAR_TRIG_IMMEDIATE every step silently discarded an
    // operator-selected external trigger.
    crowbar_config_t prev;
    crowbar_campaign_get_config(&prev);
    crowbar_config_t cfg = {
        .trigger  = prev.trigger,
        .output   = output,
        .delay_us = delay,
        .width_ns = width,
        // Preserve the operator's multipulse setting: the host applies
        // `repeat` via the engine CONFIGURE before starting the sweep,
        // and the campaign axes themselves do not carry a pulse count.
        .repeat   = prev.repeat,
    };
    if (!crowbar_campaign_configure(&cfg)) {
        *out_fire = CAMPAIGN_FIRE_CONFIGURE_ERR;
        return false;
    }
    if (!crowbar_campaign_arm()) {
        *out_fire = CAMPAIGN_FIRE_ARM_ERR;
        return false;
    }
    // trigger_timeout = 0 → the engine keeps the PIO ARMED and waits on
    // the external trigger indefinitely (crowbar_campaign tick_waiting
    // treats 0 as "wait forever"). Crowbar has no HV cap to bleed, so
    // holding the gate armed between the operator's edges is free — the
    // flanco, not a timeout, fires each step. This is what fixes "only the
    // first trigger is detected": every step now arms and waits for its
    // own edge instead of the old 10 s window that mostly fell inside the
    // post-fire settle gap. The sweep-level settle_ms handles inter-shot
    // spacing; a host STOP is the abort path (polled below).
    if (!crowbar_campaign_fire(0u)) {
        *out_fire = CAMPAIGN_FIRE_FIRE_REJECTED;
        return false;
    }

    while (true) {
        crowbar_campaign_tick();
        crowbar_status_t st;
        crowbar_campaign_get_status(&st);
        if (st.state == CROWBAR_STATE_FIRED) {
            *out_fire   = CAMPAIGN_FIRE_OK;
            *out_target = (uint32_t)output; // diag echo
            break;
        }
        if (st.state == CROWBAR_STATE_ERROR) {
            *out_fire = (uint8_t)(CAMPAIGN_FIRE_ENGINE_ERR_FLAG | (uint8_t)st.err);
            return false;
        }
        if (campaign_manager_stop_pending()) {
            // A host STOP landed on the CDC pump while we were armed,
            // waiting on the trigger. Disarm the gate now and return
            // cleanly; campaign_manager honors the pending stop and
            // settles the sweep into STOPPED once we unwind. Without this
            // the wait above would be unbounded when no edge ever comes.
            crowbar_campaign_disarm();
            *out_fire = CAMPAIGN_FIRE_ABORTED;
            break;
        }
        campaign_yield_pump();
        hal_sleep_ms(1u);
    }
    return true;
}

// Single dispatcher registered with campaign_manager. Picks the
// engine adapter, runs the post-fire verify hook (default no-op
// until F6 unblocks SWD physically), and reports per-step status.
static bool campaign_dispatch_executor(uint32_t step, const campaign_config_t* cfg, uint32_t delay,
                                       uint32_t width, uint32_t power, uint8_t* out_fire,
                                       uint8_t* out_verify, uint32_t* out_target, void* user) {
    (void)user;

    *out_fire   = 0u;
    *out_verify = 0u;
    *out_target = 0u;

    bool fire_ok = false;
    if (cfg->engine == CAMPAIGN_ENGINE_EMFI) {
        fire_ok =
            campaign_executor_emfi(step, delay, width, power, out_fire, out_verify, out_target);
    } else {
        fire_ok =
            campaign_executor_crowbar(step, delay, width, power, out_fire, out_verify, out_target);
    }
    if (!fire_ok)
        return false;

    // Post-fire verify hook. F9-3 ships with no-op verify (verify_status
    // = 0 = "skipped"). F-future will attach a real SWD read here that
    // diffs the target's PC / flag register against a baseline. The
    // SWD bus mutex is acquired around the call so any concurrent
    // daplink_usb host (F7) gets DAP_ERROR(busy) per plan §4.
    if (swd_bus_try_acquire(SWD_BUS_OWNER_CAMPAIGN)) {
        // Hook is no-op today — just leave verify_status at 0.
        // When the real hook lands (e.g. swd_dp_read32 against a
        // baseline address), it goes here.
        *out_verify = 0u;
        swd_bus_release(SWD_BUS_OWNER_CAMPAIGN);
    } else {
        // Bus held by daplink/scanner — flag verify as "busy/skipped".
        *out_verify = 0xFEu;
    }
    return true;
}

// Engine teardown on sweep stop. campaign_manager calls this whenever a
// running sweep is stopped (a host STOP over CDC, or a reentrant stop
// honored after the in-flight step unwinds). The per-step executors arm
// the EMFI HV cap / crowbar MOSFET on every fire and rely on the engine's
// own post-fire teardown to disarm — but a STOP can land mid-charge /
// mid-fire, so disarm the sweep's engine explicitly here to guarantee the
// HV cap is bled and the engine is back at IDLE once the sweep halts.
static void campaign_stop_hook(campaign_engine_t engine, void* user) {
    (void)user;
    if (engine == CAMPAIGN_ENGINE_EMFI) {
        emfi_campaign_disarm();
    } else {
        crowbar_campaign_disarm();
    }
}

// -----------------------------------------------------------------------------
// Campaign shell — minimal subset for F9-3 smoke. Real config + start
// goes through F9-4's host_proto over CDC0 (EMFI campaigns) and CDC1
// (crowbar campaigns); this text shell exposes status / stop / drain
// + a canned `campaign demo crowbar` for hardware smoke without an
// SPI flash chip or HV target.
// -----------------------------------------------------------------------------

static const char* campaign_state_label(campaign_state_t s) {
    switch (s) {
        case CAMPAIGN_STATE_IDLE:
            return "IDLE";
        case CAMPAIGN_STATE_CONFIGURING:
            return "CONFIGURING";
        case CAMPAIGN_STATE_SWEEPING:
            return "SWEEPING";
        case CAMPAIGN_STATE_DONE:
            return "DONE";
        case CAMPAIGN_STATE_STOPPED:
            return "STOPPED";
        case CAMPAIGN_STATE_ERROR:
            return "ERROR";
        default:
            return "???";
    }
}

static void cmd_campaign_status(void) {
    campaign_status_t st;
    campaign_manager_get_status(&st);
    shell_printf("CAMPAIGN: state=%s err=%u step=%u/%u pushed=%u dropped=%u\n",
                 campaign_state_label(st.state), (unsigned)st.err, (unsigned)st.step_n,
                 (unsigned)st.total_steps, (unsigned)st.results_pushed,
                 (unsigned)st.results_dropped);
}

static void cmd_campaign_stop(void) {
    campaign_manager_stop();
    shell_print("CAMPAIGN: OK stopped\n");
}

static void cmd_campaign_drain(int argc, char** argv) {
    uint32_t max = 8u;
    if (argc >= 3) {
        max = (uint32_t)strtoul(argv[2], NULL, 0);
        if (max == 0u || max > 64u)
            max = 8u;
    }
    campaign_result_t buf[64];
    if (max > sizeof(buf) / sizeof(buf[0]))
        max = sizeof(buf) / sizeof(buf[0]);
    size_t n = campaign_manager_drain_results(buf, max);
    shell_printf("CAMPAIGN: drained=%u\n", (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        shell_printf("CAMPAIGN:   step=%u d=%u w=%u p=%u fire=0x%02X verify=0x%02X target=0x%08lX "
                     "ts=%lu us\n",
                     (unsigned)buf[i].step_n, (unsigned)buf[i].delay, (unsigned)buf[i].width,
                     (unsigned)buf[i].power, buf[i].fire_status, buf[i].verify_status,
                     (unsigned long)buf[i].target_state, (unsigned long)buf[i].ts_us);
    }
}

static void cmd_campaign_demo_crowbar(void) {
    // 6-step crowbar sweep on the LP path. NO HV CAP involved.
    // delay 1000-3000 step 1000  (3 values: 1000, 2000, 3000 µs)
    // width 200-300 step 100     (2 values: 200, 300 ns)
    // power 1 (LP only)
    // → 6 steps total. settle 50 ms keeps things visibly stepped.
    campaign_config_t cfg = {
        .engine    = CAMPAIGN_ENGINE_CROWBAR,
        .delay     = {1000u, 3000u, 1000u},
        .width     = {200u, 300u, 100u},
        .power     = {1u, 1u, 0u},
        .settle_ms = 50u,
    };
    if (!campaign_manager_configure(&cfg)) {
        shell_print("CAMPAIGN: ERR demo_configure_failed\n");
        return;
    }
    if (!campaign_manager_start()) {
        shell_print("CAMPAIGN: ERR demo_start_failed\n");
        return;
    }
    shell_print("CAMPAIGN: OK demo crowbar started — 6 steps, ~300 ms total\n");
    shell_print("CAMPAIGN:   poll with `campaign status`, fetch via `campaign drain`\n");
}

static void process_campaign_subcmd(int argc, char** argv) {
    if (argc < 2) {
        shell_print("CAMPAIGN: ERR campaign needs subcommand: status | stop | drain | demo\n");
        return;
    }
    const char* sub = argv[1];
    if (!strcmp(sub, "status"))
        cmd_campaign_status();
    else if (!strcmp(sub, "stop"))
        cmd_campaign_stop();
    else if (!strcmp(sub, "drain"))
        cmd_campaign_drain(argc, argv);
    else if (!strcmp(sub, "demo")) {
        if (argc >= 3 && !strcmp(argv[2], "crowbar")) {
            cmd_campaign_demo_crowbar();
        } else {
            shell_print("CAMPAIGN: ERR demo needs target (only `crowbar` is HV-safe)\n");
        }
    } else {
        shell_printf("CAMPAIGN: ERR unknown_subcmd: %s (try `?`)\n", sub);
    }
}

static FW_WIP_UNUSED void process_jtag_subcmd(int argc, char** argv) {
    if (argc < 2) {
        shell_print("JTAG: ERR jtag needs subcommand (try `?`)\n");
        return;
    }
    const char* sub = argv[1];
    if (!strcmp(sub, "init"))
        cmd_jtag_init(argc, argv);
    else if (!strcmp(sub, "deinit"))
        cmd_jtag_deinit();
    else if (!strcmp(sub, "reset"))
        cmd_jtag_reset();
    else if (!strcmp(sub, "trst"))
        cmd_jtag_trst();
    else if (!strcmp(sub, "chain"))
        cmd_jtag_chain();
    else if (!strcmp(sub, "idcode") || !strcmp(sub, "idcodes"))
        cmd_jtag_idcode();
    else {
        shell_printf("JTAG: ERR unknown_subcmd: %s (try `?`)\n", sub);
    }
}

// Pulse a target reset line (active-low): drive GP<gp> LOW for <ms>, then
// drive it HIGH briefly before releasing to hi-Z. A plain GPIO pulse —
// deliberately independent of the WIP SWD stack, so it works with nothing but
// a wire to the target's nRST. Host drives this between glitch attempts to
// start each try from a clean state.
//
// Why drive HIGH before hi-Z: the scanner header sits behind a TXS0108 level
// shifter whose one-shot HOLDS the last driven level. If we released straight
// from LOW to hi-Z the shifter kept nRST held low and the target hung in reset.
// Driving the released (HIGH) level first latches the shifter high, so the
// target actually runs. (Needs the shifter's VREF at the target's Vcc — e.g.
// 5 V for an Arduino Uno — so the HIGH reaches the target's reset threshold.)
static void cmd_target_reset(int argc, char** argv) {
    if (argc < 2) {
        shell_print("RESET: ERR usage: reset <gp> [<ms>]\n");
        return;
    }
    uint8_t gp  = (uint8_t)strtoul(argv[1], NULL, 0);
    uint32_t ms = (argc >= 3) ? strtoul(argv[2], NULL, 0) : 10u;
    hal_gpio_init(gp, HAL_GPIO_DIR_OUT);
    hal_gpio_put(gp, false); // assert reset (active-low)
    hal_sleep_ms(ms);
    hal_gpio_put(gp, true);             // drive released HIGH — latch the shifter
    hal_sleep_ms(1);                    // high so the target leaves reset for real
    hal_gpio_init(gp, HAL_GPIO_DIR_IN); // release: hi-Z (shifter now holds HIGH)
    shell_printf("RESET: OK pulsed GP%u low %lums\n", gp, (unsigned long)ms);
}

// HV-safe ADC profiling: start/stop the 8 KB GP29 DMA ring without firing
// EMFI or crowbar. The host reads samples with the existing EMFI CAPTURE
// protocol (CMD_CAPTURE), so no new wire command is needed.
static void process_adc_subcmd(int argc, char** argv) {
    if (argc < 2) {
        shell_print("ADC: ERR usage: adc start|stop|status\n");
        return;
    }
    if (!strcmp(argv[1], "start")) {
        if (emfi_capture_is_running()) {
            shell_print("ADC: WARN already running\n");
        } else {
            emfi_capture_start();
            shell_print("ADC: OK capture started (GP29, 8-bit @ full ADC speed)\n");
        }
    } else if (!strcmp(argv[1], "stop")) {
        emfi_capture_stop();
        shell_printf("ADC: OK stopped fill=%lu\n", (unsigned long)emfi_capture_fill());
    } else if (!strcmp(argv[1], "status")) {
        shell_printf("ADC: running=%d fill=%lu\n", emfi_capture_is_running() ? 1 : 0,
                     (unsigned long)emfi_capture_fill());
    } else {
        shell_printf("ADC: ERR unknown subcmd %s\n", argv[1]);
    }
}

static void process_shell_line(char* line) {
    // Tokenize on whitespace; up to 8 tokens — `jtag init <tdi> <tdo>
    // <tms> <tck> <trst>` is the longest at 7 tokens.
    char* argv[8];
    int argc = 0;
    char* save;
    char* tok = strtok_r(line, " \t", &save);
    while (tok && argc < 8) {
        argv[argc++] = tok;
        tok          = strtok_r(NULL, " \t", &save);
    }
    if (argc == 0)
        return;

    if (!strcmp(argv[0], "?") || !strcmp(argv[0], "help")) {
        shell_help();
        return;
    }
    if (!strcmp(argv[0], "version")) {
        // Stable single-line reply the host's ScannerClient parses on
        // connect to validate firmware/CLI parity. Same shape as the
        // PING reply on CDC0/CDC1 — host treats absence as
        // pre-versioning firmware (refuse to connect).
        shell_printf("SHELL: VERSION %s\n", FW_VERSION_STR);
        return;
    }
    if (!strcmp(argv[0], "scan")) {
        process_scan_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "gpio")) {
        if (argc < 3) {
            shell_print("GPIO: ERR usage: gpio <ch> <0|1>\n");
            return;
        }
        uint8_t ch = (uint8_t)strtoul(argv[1], NULL, 0);
        if (ch >= SCANNER_IO_CHANNEL_COUNT) {
            shell_print("GPIO: ERR bad channel\n");
            return;
        }
        bool val = (strcmp(argv[2], "1") == 0);
        scanner_io_set_dir(ch, SCANNER_IO_DIR_OUT);
        scanner_io_put(ch, val);
        shell_printf("GPIO: OK ch=%u out=%d\n", (unsigned)ch, val ? 1 : 0);
        return;
    }
    if (!strcmp(argv[0], "adc")) {
        process_adc_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "campaign")) {
        process_campaign_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "buspirate")) {
        process_buspirate_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "serprog")) {
        process_serprog_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "uart")) {
        process_uart_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "i2c")) {
        process_i2c_subcmd(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "reset")) {
        cmd_target_reset(argc, argv);
        return;
    }
    if (!strcmp(argv[0], "la")) {
        // `la sump enter` (PulseView/SUMP) vs. `la <us> <n> [bin]` raw
        // hexdump — argv[1] disambiguates ("sump" vs. a number).
        if (argc >= 2 && !strcmp(argv[1], "sump"))
            cmd_la_sump_enter(argc, argv);
        else
            cmd_la(argc, argv);
        return;
    }
    // F11 release: the JTAG sub-shell and the direct-SWD sub-shell are
    // WIP and hidden from the public surface. The cmd_* implementations
    // + service_jtag + service_swd stay compiled in (so v3.1 can re-
    // expose them without re-writing anything), but the dispatcher
    // refuses both verbs with a stable `ERR wip` reply that the host
    // tooling can recognise.
    if (!strcmp(argv[0], "jtag")) {
        shell_print("JTAG: ERR wip (not available in this release)\n");
        return;
    }
    if (!strcmp(argv[0], "swd")) {
        shell_print("SWD: ERR wip (not available in this release)\n");
        return;
    }
    shell_printf("SHELL: ERR unknown_cmd: %s (try `?`)\n", argv[0]);
}

static void pump_shell_cdc(void) {
    uint8_t buf[64];
    size_t n = usb_composite_cdc_read(USB_CDC_SCANNER, buf, sizeof(buf));
    if (n == 0)
        return;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = buf[i];

        // F8-4 / F8-5: in a binary mode every byte goes through the
        // foreign protocol parser. The mode-switch back to TEXT is
        // owned by the parser (e.g. BusPirate's 0x0F invokes
        // bp_on_exit_cb which clears s_shell_mode).
        if (s_shell_mode == SHELL_MODE_BUSPIRATE) {
            buspirate_compat_feed_byte(b);
            continue;
        }
        if (s_shell_mode == SHELL_MODE_SERPROG) {
            flashrom_serprog_feed_byte(b);
            continue;
        }
        if (s_shell_mode == SHELL_MODE_SUMP) {
            sump_ols_feed_byte(b);
            continue;
        }

        if (b == '\r' || b == '\n') {
            if (shell_pos > 0u) {
                shell_buf[shell_pos] = '\0';
                usb_composite_cdc_write(USB_CDC_SCANNER, "\n", 1);
                process_shell_line(shell_buf);
                shell_pos = 0u;
                // F8-6: if `process_shell_line` flipped us into a
                // binary mode (buspirate enter / serprog enter), the
                // SECOND byte of the host's CR+LF would otherwise
                // land in the new parser as 0x0A — for BusPirate's
                // BBIO_IDLE that's "default → emit BBIO1", spurious.
                // Drop the rest of this pump batch so the next
                // iteration starts clean with the binary parser
                // owning every host byte.
                if (s_shell_mode != SHELL_MODE_TEXT) {
                    break;
                }
            } else if (b == '\n') {
                // Bare newline — quietly ignore so paired \r\n from a
                // terminal doesn't emit an empty-line error.
            }
        } else if (b == 0x7Fu || b == 0x08u) { // backspace / DEL
            if (shell_pos > 0u) {
                shell_pos--;
                usb_composite_cdc_write(USB_CDC_SCANNER, "\b \b", 3);
            }
        } else if (b >= 0x20u && b < 0x7Fu) {
            if (shell_pos + 1u < SHELL_BUF_LEN) {
                shell_buf[shell_pos++] = (char)b;
                usb_composite_cdc_write(USB_CDC_SCANNER, &b, 1);
            }
        }
        // else: ignore non-printable
    }
}

// -----------------------------------------------------------------------------
// Snapshot + helpers
// -----------------------------------------------------------------------------

static const char* crowbar_label(crowbar_path_t p) {
    switch (p) {
        case CROWBAR_PATH_NONE:
            return "NONE";
        case CROWBAR_PATH_LP:
            return "LP  ";
        case CROWBAR_PATH_HP:
            return "HP  ";
        default:
            return "???";
    }
}

static void print_snapshot(void) {
    // Skip the single-shot ADC read while emfi_capture owns the FIFO.
    // adc_read() blocks waiting for CS_READY when the ADC is in
    // continuous/FIFO/DMA mode — would wedge this loop.
    uint16_t adc        = emfi_capture_is_running() ? 0u : target_monitor_read_raw();
    uint8_t scan        = scanner_io_read_all();
    bool trigger        = ext_trigger_level();
    crowbar_path_t path = crowbar_mosfet_get_path();
    bool armed          = hv_charger_is_armed();
    bool charged        = hv_charger_is_charged();

    char bits[SCANNER_IO_CHANNEL_COUNT + 1];
    for (unsigned i = 0; i < SCANNER_IO_CHANNEL_COUNT; i++) {
        bits[i] = (scan & (1u << (SCANNER_IO_CHANNEL_COUNT - 1 - i))) ? '1' : '0';
    }
    bits[SCANNER_IO_CHANNEL_COUNT] = '\0';

    emfi_status_t es;
    emfi_campaign_get_status(&es);
    static const char* emfi_labels[] = {"IDLE", "ARMING", "CHARGED", "WAITING", "FIRED", "ERROR"};
    const char* elabel               = (es.state < 6) ? emfi_labels[es.state] : "???";

    crowbar_status_t cs;
    crowbar_campaign_get_status(&cs);
    static const char* crowbar_labels[] = {"IDLE", "ARMING", "ARMED", "WAITING", "FIRED", "ERROR"};
    const char* clabel                  = (cs.state < 6) ? crowbar_labels[cs.state] : "???";

    diag_printf("ADC=%4u SCAN=%s TRIG=%d GATE=%s HV[%s%s] EMFI=%s CROW=%s\n", adc, bits,
                trigger ? 1 : 0, crowbar_label(path), armed ? "ARM" : "---", charged ? " CHG" : "",
                elabel, clabel);
}

static void try_fire_emfi(void) {
    if (!hv_charger_is_armed()) {
        diag_printf("EMFI FIRE REJECTED: charger not ARMED\n");
        return;
    }
    if (!hv_charger_is_charged()) {
        diag_printf("EMFI FIRE REJECTED: cap not CHARGED yet\n");
        return;
    }
    diag_printf("EMFI FIRE: width=%u us\n", EMFI_MANUAL_WIDTH_US);
    if (!emfi_pulse_fire_manual(EMFI_MANUAL_WIDTH_US)) {
        diag_printf("EMFI FIRE: width rejected by driver\n");
        return;
    }
    hv_charger_disarm();
    diag_printf("EMFI FIRE: done, HV auto-disarmed\n");
}

// -----------------------------------------------------------------------------
// host_proto pumps — CDC0 = emfi, CDC1 = crowbar
// -----------------------------------------------------------------------------

// Pump CDC0 bytes through emfi_proto. Writes any reply to CDC0
// without blocking.
//
// `reply[]` is `static` rather than stack-allocated. The 768-byte
// buffer is needed for F4 CMD_CAPTURE (512 B sample window + frame
// overhead) and F9-4 CAMPAIGN_DRAIN (≤ 505 B). With F9-3's executor
// wait loops calling this through campaign_yield_pump from a deeply
// nested call stack (main → campaign_manager_tick → executor while-
// loop → campaign_yield_pump → pump_emfi_cdc), 768 B on stack would
// silently overflow the RP2040 default 2 KB main-thread stack and
// corrupt the executor frame. Single-CDC, single-pump means there's
// no re-entrance risk on the static buffer.
static void pump_emfi_cdc(void) {
    uint8_t buf[64];
    size_t n = usb_composite_cdc_read(USB_CDC_EMFI, buf, sizeof(buf));
    if (n == 0)
        return;
    for (size_t i = 0; i < n; i++) {
        if (emfi_proto_feed(buf[i], hal_now_ms())) {
            static uint8_t reply[768];
            size_t rn = emfi_proto_dispatch(reply, sizeof(reply));
            if (rn > 0) {
                usb_composite_cdc_write(USB_CDC_EMFI, reply, rn);
            }
        }
    }
}

// Pump CDC1 bytes through crowbar_proto. Replies max out at ~21 bytes
// (STATUS) was the largest reply when this was first written.
// F9-4 made CAMPAIGN_DRAIN the new max — 1 + 18×28 = 505 B payload
// + 6 B framing = 511 B. Bumped reply[] to 768 (matching pump_emfi_cdc)
// so DRAIN replies aren't silently dropped by a write_frame cap-overflow.
//
// `reply[]` is `static` for the same reason as pump_emfi_cdc — F9-3's
// executor wait loop calls this via campaign_yield_pump from a deep
// nested call stack and 768 B on stack overflows the default 2 KB
// main-thread stack on RP2040.
static void pump_crowbar_cdc(void) {
    uint8_t buf[64];
    size_t n = usb_composite_cdc_read(USB_CDC_CROWBAR, buf, sizeof(buf));
    if (n == 0)
        return;
    for (size_t i = 0; i < n; i++) {
        if (crowbar_proto_feed(buf[i], hal_now_ms())) {
            static uint8_t reply[768];
            size_t rn = crowbar_proto_dispatch(reply, sizeof(reply));
            if (rn > 0) {
                usb_composite_cdc_write(USB_CDC_CROWBAR, reply, rn);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// main
// -----------------------------------------------------------------------------

int main(void) {
    usb_composite_init();

    // Service USB SETUP packets that arrive while the rest of the
    // drivers come up. Windows hosts can fire GET_DESCRIPTOR within
    // a few ms of bus reset; if tud_task() doesn't run until after
    // all 13 driver inits below, those early SETUPs sit unanswered
    // long enough for Windows to abort enumeration with Code 43
    // (Linux retries longer and recovers).
    for (int i = 0; i < 50; i++) {
        usb_composite_task();
        hal_busy_wait_us(100);
    }

    ui_leds_init();
    ui_buttons_init();
    target_monitor_init();
    scanner_io_init();
    ext_trigger_init(EXT_TRIGGER_PULL_DOWN);
    crowbar_mosfet_init();
    hv_charger_init();
    emfi_pulse_init();
    emfi_campaign_init();
    emfi_proto_init();
    crowbar_campaign_init();
    crowbar_proto_init();

    // F9-1 / F9-3 — service-layer SWD bus mutex + sweep orchestrator.
    swd_bus_lock_init();
    campaign_manager_init();
    campaign_manager_set_step_executor(campaign_dispatch_executor, NULL);
    campaign_manager_set_stop_hook(campaign_stop_hook, NULL);

    // Hardware watchdog: 8 s is the RP2040 maximum (RP2040-E1). Every
    // long path pumps usb_composite_task(), which feeds it, so a healthy
    // board never trips it. A hard fault or a blocking wait inside the
    // crowbar/USB stack stops the feed and the chip reboots itself; the
    // host's reconnect logic then resumes the campaign from its
    // checkpoint instead of needing BOOTSEL+RESET. Read the reset cause
    // BEFORE enabling (enable writes the scratch marker).
    //
    // watchdog_enable() alone does NOT start the tick generator — without
    // watchdog_start_tick() the counter never decrements and the watchdog
    // silently never fires. That was the first version's bug: the board
    // stayed wedged forever because the tick was never running.
    watchdog_start_tick(XOSC_MHZ);
    s_wdt_reboot = watchdog_enable_caused_reboot();
    watchdog_enable(8000, true);

    bool last_arm             = false;
    bool last_pulse           = false;
    bool last_scanner_conn    = false;
    bool last_target_conn     = false;
    uint32_t last_snapshot_ms = 0;

    while (true) {
        usb_composite_task();

        pump_emfi_cdc();
        pump_crowbar_cdc();
        pump_shell_cdc();
        pump_uart_passthrough();
        emfi_campaign_tick();
        crowbar_campaign_tick();
        campaign_manager_tick();

        // Print banner on first CDC2 connection so a freshly-attached
        // terminal sees the intro without needing a board reset.
        bool conn = usb_composite_cdc_connected(USB_CDC_SCANNER);
        if (conn && !last_scanner_conn) {
            diag_banner();
        }
        // F8-4 / F8-5: host-side disconnect (DTR drop) while we're
        // mid-binary-mode → tear down whichever foreign protocol owns
        // the shell so the next session starts clean. BusPirate has
        // its own 0x0F escape but a crashed OpenOCD won't send it;
        // serprog has no protocol exit at all and depends on this.
        // SUMP has its own explicit exit byte too (CMD_FORCE_EXIT,
        // see sump_ols.c) and no longer tears down on DTR drop — see
        // faultycat-TUI/docs/WINDOWS_SUMP_DTR_ISSUE.md for why relying
        // on DTR here was unreliable in the first place.
        if (last_scanner_conn && !conn) {
            if (s_shell_mode == SHELL_MODE_BUSPIRATE) {
                bp_on_exit_cb(NULL);
            } else if (s_shell_mode == SHELL_MODE_SERPROG) {
                sp_on_exit_cb(NULL);
            }
        }
        last_scanner_conn = conn;

        // Target UART CDC disconnect (DTR drop) while passthrough is
        // live → release the scanner-header bus the same way a
        // crashed buspirate/serprog session is torn down above; the
        // operator has no in-band exit byte on this raw byte pipe.
        bool target_conn = usb_composite_cdc_connected(USB_CDC_TARGET);
        if (last_target_conn && !target_conn && uart_passthrough_is_enabled()) {
            uart_passthrough_disable();
        }
        last_target_conn = target_conn;

        bool arm   = ui_buttons_is_pressed(UI_BTN_ARM);
        bool pulse = ui_buttons_is_pressed(UI_BTN_PULSE);

        if (arm && !last_arm) {
            if (hv_charger_is_armed()) {
                diag_printf("USER: ARM pressed — disarming.\n");
                hv_charger_disarm();
            } else {
                diag_printf("USER: ARM pressed — arming (60s auto-disarm).\n");
                hv_charger_arm();
            }
        }
        if (pulse && !last_pulse) {
            try_fire_emfi();
        }

        last_arm   = arm;
        last_pulse = pulse;

        // Defense-in-depth: emfi_campaign_tick() also calls this, but
        // the button-ARM path (F2b) does not go through the service,
        // so keep the direct call so the 60s auto-disarm invariant
        // holds regardless of service state.
        hv_charger_tick();

        ui_leds_set(UI_LED_CHARGE_ON, hv_charger_is_armed());
        ui_leds_hv_detected_feed(hv_charger_is_charged());
        ui_leds_set(UI_LED_STATUS, arm || pulse);

        uint32_t now = hal_now_ms();

        if ((now - last_snapshot_ms) >= SNAPSHOT_PERIOD_MS) {
            print_snapshot();
            last_snapshot_ms = now;
        }

        // Cooperative sleep: pump usb_composite_task every 1 ms instead
        // of blocking BUTTON_POLL_PERIOD_MS straight. sleep_ms() in
        // pico-sdk is a busy-wait that does NOT service tud_task, so
        // Windows SETUPs arriving during that 20 ms window pile up
        // and trigger Code 43 / DEVICE_DESCRIPTOR_FAILURE.
        // Also pump the UART passthrough here so the 16-byte RX FIFO
        // is drained every 1 ms instead of once per 20 ms iteration —
        // at the bridge's higher baud rates a full 20 ms gap can
        // overrun the FIFO before pump_uart_passthrough() above runs again.
        for (uint32_t i = 0; i < BUTTON_POLL_PERIOD_MS; i++) {
            usb_composite_task();
            pump_uart_passthrough();
            hal_busy_wait_us(1000);
        }
    }
}
