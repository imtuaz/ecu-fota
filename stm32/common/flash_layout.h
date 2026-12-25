/*
 * flash_layout.h - Chia bo nho flash Blue Pill (tinh theo 64KB, trang 1KB).
 *
 *  0x08000000 - 0x08003FFF  16KB  Bootloader
 *  0x08004000 - 0x08009BFF  23KB  Vung A: app dang chay
 *  0x08009C00 - 0x0800F7FF  23KB  Vung B: ban du phong = ban cu da chay tot,
 *                                 bootloader chep ve vung A khi ban moi bi loi
 *  0x0800F800 - 0x0800FBFF   1KB  Metadata ban du phong
 *  0x0800FC00 - 0x0800FFFF   1KB  Metadata app dang chay
 *
 * App luon chay o vung A (dia chi co dinh), vung B chi de cat giu.
 */
#ifndef FLASH_LAYOUT_H
#define FLASH_LAYOUT_H

#include <stdint.h>

#define FLASH_PAGE_SIZE   1024u
#define BL_ADDR           0x08000000u
#define APP_ADDR          0x08004000u
#define APP_MAX_SIZE      (23u * 1024u)
#define BACKUP_ADDR       0x08009C00u
#define BACKUP_META_ADDR  0x0800F800u
#define META_ADDR         0x0800FC00u

#define RAM_START         0x20000000u
#define RAM_END           0x20005000u   /* 20KB */

#define META_MAGIC        0x31554345u   /* "ECU1" */

/* Thanh ghi backup (giu qua reset, mat khi mat dien han) dung de app va bootloader nhan nhau */
#define BKP_UPDATE_FLAG   0xB007u       /* BKP_DR1: app xin cap nhat truoc khi reset */
#define BKP_TRIAL_TAG     0x7A00u       /* BKP_DR3: ban moi dang CHAY THU; byte thap = so lan da khoi dong */
#define BKP_ROLLBACK_TAG  0xC000u       /* BKP_DR4: vua quay ve ban cu = 0xC000 | ly do << 8 | version loi */
#define CONFIRM_MS        3000u         /* ban moi chay on 3 giay thi tu xac nhan (xoa BKP_DR3) */

#define BL_VERSION        2u

typedef struct {
    uint32_t magic;
    uint32_t size;      /* so byte firmware app */
    uint32_t crc32;     /* CRC32 cua toan bo app */
    uint16_t version;
    uint16_t reserved;
    uint32_t magic_inv; /* ~magic, chong doc nham flash trang */
} app_meta_t;

#endif
