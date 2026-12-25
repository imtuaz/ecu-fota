/*
 * Bootloader Blue Pill (0x08000000, 16KB), co TU QUAY VE BAN CU (rollback).
 *
 * Flash (xem flash_layout.h): vung A = app dang chay, vung B = ban du phong (ban cu da chay tot).
 *
 * Khi khoi dong:
 *  1. BKP_DR1 == 0xB007: app xin cap nhat -> O LAI bootloader cho firmware.
 *  2. Ban moi dang CHAY THU (BKP_DR3) ma da khoi dong 1 lan roi van chua tu xac nhan
 *     (bi treo -> watchdog reset) -> CHEP BAN DU PHONG VE vung A roi chay.
 *  3. App hop le (metadata + CRC32) -> bat watchdog, NHAY sang app.
 *  4. App hong (vd mat dien luc dang nap) ma con ban du phong -> chep ve roi chay.
 *  5. Khong con gi chay duoc -> O LAI, cho firmware.
 *
 * Nap: FW_START -> FW_DATA x N -> FW_END.
 *  - FW_START: chep app dang chay sang vung B (neu chua co) roi moi ghi de vung A.
 *  - FW_END: CRC32 sai -> chep ban du phong ve. CRC32 dung -> danh dau CHAY THU, khoi dong lai.
 *  - FW_ABORT, hoac dang nhan ma 6 giay khong co goi nao -> huy, chep ban du phong ve.
 *  - Vao bootloader ma 15 giay khong ai nap (ESP32 mat ket noi) -> chay lai app.
 *
 * Watchdog (IWDG ~1 giay) bat ngay truoc khi nhay sang app va khong tat duoc nua:
 * app phai nap lai deu dan, va chay on 3 giay moi tu xac nhan (xem app/main.c).
 *
 * LED: PC13 nhay nhanh = dang o bootloader. PB15 (den do, cung la den phanh cua app)
 * chop = dang ghi flash; nhay 3 lan = vua quay ve ban cu.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "stm32f1.h"
#include "system.h"
#include "uart1.h"
#include "ecu_link.h"
#include "flash_layout.h"
#include "flash.h"
#include "crc.h"

#define LED_HEART_PORT  GPIOC_BASE
#define LED_HEART_PIN   13u          /* LED tren board, sang khi muc 0 */
#define LED_UPD_PORT    GPIOB_BASE
#define LED_UPD_PIN     15u          /* den do: chop khi ghi flash */

#define RX_TIMEOUT_MS   6000u        /* dang nhan firmware ma im lang qua lau -> huy, quay ve ban cu */
#define IDLE_BOOT_MS    15000u       /* vao bootloader ma khong ai nap -> chay lai app */
#define WDG_RELOAD      1250u        /* LSI ~40kHz / 32 = 1250 Hz -> ~1 giay (0,67..1,33 s tuy LSI) */

typedef enum { BL_IDLE, BL_RECEIVING } bl_state_t;

static bl_state_t s_state = BL_IDLE;
static uint32_t   s_fw_size, s_fw_crc, s_next_offset;
static uint16_t   s_fw_version;
static bool       s_auto_boot;       /* het IDLE_BOOT_MS thi tu chay lai app */

static const app_meta_t *app_meta(void)    { return (const app_meta_t *)META_ADDR; }
static const app_meta_t *backup_meta(void) { return (const app_meta_t *)BACKUP_META_ADDR; }

/* Metadata dung dinh dang + con tro stack hop le + CRC32 ca image khop */
static bool image_ok(const app_meta_t *m, uint32_t addr)
{
    if (m->magic != META_MAGIC || m->magic_inv != ~META_MAGIC) return false;
    if (m->size == 0 || m->size > APP_MAX_SIZE) return false;

    uint32_t sp = *(const uint32_t *)addr;               /* con tro stack dau bang vector */
    if (sp < RAM_START || sp > RAM_END) return false;

    return crc32_update(0, (const uint8_t *)addr, m->size) == m->crc32;
}

static bool app_is_valid(void)    { return image_ok(app_meta(), APP_ADDR); }
static bool backup_is_valid(void) { return image_ok(backup_meta(), BACKUP_ADDR); }

static void bkp_enable(void)
{
    RCC_APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR_CR |= PWR_CR_DBP;                 /* cho phep ghi vung backup */
}

static void watchdog_start(void)
{
    IWDG_KR = 0xCCCCu;                    /* bat watchdog (tu bat LSI); tu day chi reset moi tat */
    IWDG_KR = 0x5555u;                    /* mo khoa PR, RLR */
    IWDG_PR = 3u;                         /* LSI / 32 */
    IWDG_RLR = WDG_RELOAD;
    for (uint32_t i = 0; i < 200000u && IWDG_SR != 0u; i++) { }   /* cho ghi xong (mien xung LSI) */
    iwdg_kick();
}

static void jump_to_app(void)
{
    uint32_t sp = *(const uint32_t *)APP_ADDR;
    uint32_t pc = *(const uint32_t *)(APP_ADDR + 4u);

    watchdog_start();       /* app treo qua ~1 giay -> reset, bootloader se biet */

    /* Tra moi thu ve gan trang thai reset, neu khong app bat ngat la treo */
    irq_disable_all();
    uart1_deinit();
    SYST_CSR = 0;
    for (uint32_t i = 0; i < 3u; i++) {
        NVIC_ICER(i) = 0xFFFFFFFFu;
        NVIC_ICPR(i) = 0xFFFFFFFFu;
    }
    clock_deinit();
    gpio_set(LED_HEART_PORT, LED_HEART_PIN);
    gpio_clear(LED_UPD_PORT, LED_UPD_PIN);

    SCB_VTOR = APP_ADDR;
    __asm volatile ("msr msp, %0" :: "r"(sp) : "memory");
    irq_enable_all();       /* app thay trang thai ngat binh thuong nhu sau reset */
    ((void (*)(void))pc)();
    for (;;) { }
}

static void led_blink(uint32_t times)
{
    for (uint32_t i = 0; i < times * 2u; i++) {
        gpio_toggle(LED_UPD_PORT, LED_UPD_PIN);
        iwdg_kick();
        delay_ms(150);
    }
    gpio_clear(LED_UPD_PORT, LED_UPD_PIN);
}

/* Chep 1 image (kem metadata) tu vung src sang vung dst. Tra ve true neu ban chep dung CRC32. */
static bool copy_image(uint32_t dst, uint32_t dst_meta, uint32_t src, const app_meta_t *src_meta)
{
    app_meta_t m = *src_meta;             /* giu ban sao trong RAM */
    flash_unlock();
    /* Xoa metadata dich TRUOC: mat dien giua chung thi vung dich bi coi la hong, khong chay nham */
    bool ok = flash_erase_page(dst_meta);
    for (uint32_t off = 0; ok && off < m.size; off += FLASH_PAGE_SIZE) {
        uint32_t n = m.size - off;
        if (n > FLASH_PAGE_SIZE) n = FLASH_PAGE_SIZE;
        iwdg_kick();
        gpio_toggle(LED_UPD_PORT, LED_UPD_PIN);
        ok = flash_erase_page(dst + off) && flash_write(dst + off, (const uint8_t *)(src + off), n);
    }
    if (ok) ok = crc32_update(0, (const uint8_t *)dst, m.size) == m.crc32;
    if (ok) ok = flash_write(dst_meta, (const uint8_t *)&m, sizeof(m));
    flash_lock();
    gpio_clear(LED_UPD_PORT, LED_UPD_PIN);
    return ok;
}

/* Truoc khi ghi de vung A: cat app dang chay sang vung B. Chi tra false khi chep bi loi flash. */
static bool backup_current_app(void)
{
    if (!app_is_valid()) return true;                   /* app hong: giu ban du phong cu */
    const app_meta_t *a = app_meta(), *b = backup_meta();
    if (backup_is_valid() && b->size == a->size && b->crc32 == a->crc32) return true;   /* da co */
    return copy_image(BACKUP_ADDR, BACKUP_META_ADDR, APP_ADDR, a);
}

/* Chep ban du phong ve vung A. Ghi ly do vao BKP_DR4 de app vua khoi phuc bao cho ESP32. */
static bool rollback(uint8_t reason, uint8_t failed_ver)
{
    if (!backup_is_valid()) return false;
    if (!copy_image(APP_ADDR, META_ADDR, BACKUP_ADDR, backup_meta())) return false;
    BKP_DR3 = 0;                                        /* ban cu da tung chay tot: khong can chay thu */
    BKP_DR4 = BKP_ROLLBACK_TAG | ((uint32_t)reason << 8) | failed_ver;
    led_blink(3);                                       /* den do nhay 3 lan: vua quay ve ban cu */
    return true;
}

/* Chon ban de chay. Chi tro ve khi khong co gi chay duoc (o lai bootloader cho nap). */
static void try_boot(uint32_t reset_flags)
{
    uint16_t trial = (uint16_t)BKP_DR3;
    bool app_ok = app_is_valid();

    if ((trial & 0xFF00u) == BKP_TRIAL_TAG && app_ok) {
        if ((trial & 0x00FFu) == 0u) {                  /* ban moi, lan khoi dong dau tien */
            BKP_DR3 = BKP_TRIAL_TAG | 1u;
            jump_to_app();
        }
        /* Da cho chay 1 lan ma chua tu xac nhan: ban moi loi -> quay ve ban cu */
        uint8_t reason = (reset_flags & RCC_CSR_IWDGRSTF) ? RB_WATCHDOG : RB_NO_CONFIRM;
        if (rollback(reason, (uint8_t)app_meta()->version)) jump_to_app();
        BKP_DR3 = 0;
        return;                                         /* khong co ban du phong: o lai cho nap */
    }
    BKP_DR3 = 0;
    if (app_ok) jump_to_app();
    if (rollback(RB_APP_INVALID, 0)) jump_to_app();
}

/* Huy lan nap dang do, chep ban cu ve roi khoi dong lai. Khong co ban cu thi o lai cho nap. */
static void abort_update(uint8_t reason)
{
    s_state = BL_IDLE;
    gpio_clear(LED_UPD_PORT, LED_UPD_PIN);
    if (rollback(reason, (uint8_t)s_fw_version)) {
        uart1_flush();
        system_reset();
    }
}

static void send_hello(void)
{
    uint8_t pl[3] = { BL_VERSION, (uint8_t)(app_is_valid() ? 1u : 0u),
                      (uint8_t)(backup_is_valid() ? backup_meta()->version : 0u) };
    link_send(T_BL_HELLO, pl, 3);
}

static void handle_fw_start(const proto_frame_t *f)
{
    if (f->len != 10u) { link_nack(f, E_BAD_PARAM); return; }
    uint32_t size = get_u32(&f->payload[0]);
    if (size == 0 || size > APP_MAX_SIZE) { link_nack(f, E_TOO_BIG); return; }

    /* Giu ban dang chay lam ban du phong truoc khi ghi de (lan dau mat khoang 0,2 giay) */
    if (!backup_current_app()) { link_nack(f, E_FLASH_ERR); return; }

    flash_unlock();
    /* Xoa metadata TRUOC: lo mat dien giua chung thi app bi coi la khong hop le */
    bool ok = flash_erase_page(META_ADDR);
    flash_lock();
    if (!ok) { link_nack(f, E_FLASH_ERR); return; }

    s_fw_size = size;
    s_fw_crc = get_u32(&f->payload[4]);
    s_fw_version = get_u16(&f->payload[8]);
    s_next_offset = 0;
    s_state = BL_RECEIVING;
    gpio_set(LED_UPD_PORT, LED_UPD_PIN);
    link_ack(f, 0, 0);
}

static void handle_fw_data(const proto_frame_t *f)
{
    if (s_state != BL_RECEIVING) { link_nack(f, E_WRONG_STATE); return; }
    if (f->len < 5u) { link_nack(f, E_BAD_PARAM); return; }

    uint32_t offset = get_u32(&f->payload[0]);
    uint32_t n = (uint32_t)f->len - 4u;
    /* Nhan dung thu tu; chunk 128B nen khong bao gio vat qua 2 trang */
    if (offset != s_next_offset || offset + n > s_fw_size || n > FW_CHUNK_SIZE) {
        link_nack(f, E_BAD_PARAM);
        return;
    }

    uint32_t addr = APP_ADDR + offset;
    bool ok = true;
    flash_unlock();
    if ((offset % FLASH_PAGE_SIZE) == 0u) {
        ok = flash_erase_page(addr);       /* dau trang moi -> xoa trang */
    }
    if (ok) {
        ok = flash_write(addr, &f->payload[4], n);
    }
    flash_lock();
    if (!ok) { link_nack(f, E_FLASH_ERR); return; }

    s_next_offset += n;
    gpio_toggle(LED_UPD_PORT, LED_UPD_PIN);
    link_ack(f, 0, 0);
}

static void handle_fw_end(const proto_frame_t *f)
{
    if (s_state != BL_RECEIVING || s_next_offset != s_fw_size) {
        link_nack(f, E_WRONG_STATE);
        return;
    }
    uint32_t crc = crc32_update(0, (const uint8_t *)APP_ADDR, s_fw_size);
    if (crc != s_fw_crc) {
        link_nack(f, E_IMAGE_CRC_FAIL);       /* image hong: khong ghi metadata */
        uart1_flush();
        abort_update(RB_CRC_FAIL);            /* chep ban cu ve va chay lai */
        return;
    }

    app_meta_t m;
    m.magic = META_MAGIC;
    m.size = s_fw_size;
    m.crc32 = s_fw_crc;
    m.version = s_fw_version;
    m.reserved = 0xFFFFu;
    m.magic_inv = ~META_MAGIC;
    flash_unlock();
    bool ok = flash_write(META_ADDR, (const uint8_t *)&m, sizeof(m));
    flash_lock();
    if (!ok) { link_nack(f, E_FLASH_ERR); return; }

    BKP_DR3 = BKP_TRIAL_TAG;                  /* ban moi: CHAY THU, chua duoc xac nhan */
    link_ack(f, 0, 0);
    uart1_flush();
    delay_ms(20);
    system_reset();          /* khoi dong lai: lan nay chay thu app moi */
}

int main(void)
{
    clock_init_64mhz();
    systick_init();
    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;
    gpio_config(LED_HEART_PORT, LED_HEART_PIN, GPIO_MODE_OUT_PP_2MHZ);
    gpio_config(LED_UPD_PORT, LED_UPD_PIN, GPIO_MODE_OUT_PP_2MHZ);
    gpio_clear(LED_UPD_PORT, LED_UPD_PIN);

    uint32_t reset_flags = RCC_CSR;
    RCC_CSR |= RCC_CSR_RMVF;              /* xoa co nguyen nhan reset cho lan sau */
    bkp_enable();

    if ((BKP_DR1 & 0xFFFFu) == BKP_UPDATE_FLAG) {
        BKP_DR1 = 0;
        BKP_DR3 = 0;                      /* app con nhan lenh duoc tuc la chay on */
        s_auto_boot = true;               /* 15 giay khong ai nap thi quay lai app */
    } else {
        try_boot(reset_flags);            /* chi tro ve khi khong co gi chay duoc */
    }

    uart1_init(115200);
    irq_enable_all();
    send_hello();

    uint32_t t_hello = millis(), t_led = millis(), t_act = millis();
    for (;;) {
        iwdg_kick();
        const proto_frame_t *f = link_poll();
        if (f) {
            switch (f->type) {
            case T_FW_START: handle_fw_start(f); break;
            case T_FW_DATA:  handle_fw_data(f);  break;
            case T_FW_END:   handle_fw_end(f);   break;
            case T_FW_ABORT:
                link_ack(f, 0, 0);
                if (s_state == BL_RECEIVING) abort_update(RB_ABORTED);
                break;
            case T_ENTER_UPDATE: {           /* da o bootloader roi: tra ACK roi chao */
                link_ack(f, 0, 0);
                send_hello();
                break;
            }
            case T_GET_VERSION: {            /* version 0 = dang o bootloader */
                uint8_t v[2] = { 0, 0 };
                link_ack(f, v, 2);
                break;
            }
            default:
                link_nack(f, E_WRONG_STATE);
                break;
            }
            t_hello = millis();
            if (f->type == T_ENTER_UPDATE || (f->type >= T_FW_START && f->type <= T_FW_ABORT)) {
                t_act = millis();            /* chi goi lien quan toi nap moi tinh la "co nguoi nap" */
            }
        }

        uint32_t now = millis();
        if (s_state == BL_RECEIVING && (uint32_t)(now - t_act) >= RX_TIMEOUT_MS) {
            abort_update(RB_ABORTED);        /* ESP32 im lang giua chung: quay ve ban cu */
            t_act = now;
        }
        if (s_auto_boot && s_state == BL_IDLE && (uint32_t)(now - t_act) >= IDLE_BOOT_MS) {
            s_auto_boot = false;
            try_boot(0);                     /* chi tro ve neu khong co app */
        }
        if (s_state == BL_IDLE && (uint32_t)(now - t_hello) >= 1000u) {
            t_hello = now;
            send_hello();
        }
        if ((uint32_t)(now - t_led) >= 100u) {   /* nhay nhanh: dang o bootloader */
            t_led = now;
            gpio_toggle(LED_HEART_PORT, LED_HEART_PIN);
        }
    }
}
