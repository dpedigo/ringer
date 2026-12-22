/* Sandbox-only LD_PRELOAD shim: make /dev/mtd12 answer MEMGETINFO so the
 * stock updater and cgiserver's partition probe succeed without real flash.
 * Used only by sandbox.sh when FAKE_MTD=1. */
typedef unsigned char u8;
typedef unsigned int u32;
typedef unsigned long long u64;

struct mtd_info_user {
    u8 type;
    u8 pad[3];
    u32 flags;
    u32 size;
    u32 erasesize;
    u32 writesize;
    u32 oobsize;
    u64 padding;
};

static long sys_ioctl(long fd, unsigned long req, void *arg) {
    register long r0 __asm__("r0") = fd;
    register long r1 __asm__("r1") = (long)req;
    register long r2 __asm__("r2") = (long)arg;
    register long r7 __asm__("r7") = 54; /* __NR_ioctl on ARM EABI */
    __asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2), "r"(r7) : "memory");
    return r0;
}

long ioctl(int fd, unsigned long req, ...) {
    __builtin_va_list ap;
    __builtin_va_start(ap, req);
    void *arg = __builtin_va_arg(ap, void *);
    __builtin_va_end(ap);
    if (req == 0x80204d01UL) { /* MEMGETINFO */
        struct mtd_info_user *u = (struct mtd_info_user *)arg;
        u8 *b = (u8 *)arg;
        for (int i = 0; i < 32; i++) {
            b[i] = 0;
        }
        u->type = 3; /* MTD_NORFLASH: skip the bad-block scan */
        u->size = 59u * 1024u * 1024u; /* download partition */
        u->erasesize = 131072;
        u->writesize = 2048;
        u->oobsize = 64;
        return 0;
    }
    if (req == 0x40084d0bUL) { /* MEMGETBADBLOCK */
        *(long long *)arg = 0;
        return 0;
    }
    if (req == 0x40084d02UL) { /* MEMERASE */
        return 0;
    }
    return sys_ioctl(fd, req, arg);
}
