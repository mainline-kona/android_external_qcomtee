/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * libQSEEComAPI compatibility shim on mainline Linux:
 *  - QTEE /dev/tee0 (CONFIG_QCOMTEE + libqcomtee) via CQSEEComCompatAppLoader
 *    (UID 122) and IQSEEComCompat for dynamically loaded TAs (e.g. Goodix FP).
 *  - /dev/qseecom_bridge (CONFIG_QCOM_QSEECOM_BRIDGE) for preloaded legacy QSEE
 *    apps (e.g. keymaster64) and qseecomd listeners (RPMB, SSD, DRMFS, etc.).
 */

#define _GNU_SOURCE
#include <elf.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef __ANDROID__
#include <log/log.h>
#undef LOG_TAG
#define LOG_TAG "libQSEEComAPI"
#define QLOGE(fmt, ...) ALOGE(fmt, ##__VA_ARGS__)
#define QLOGW(fmt, ...) ALOGW(fmt, ##__VA_ARGS__)
#define QLOGI(fmt, ...) ALOGI(fmt, ##__VA_ARGS__)
#else
#define QLOGE(fmt, ...) fprintf(stderr, "E/libQSEEComAPI: " fmt "\n", ##__VA_ARGS__)
#define QLOGW(fmt, ...) fprintf(stderr, "W/libQSEEComAPI: " fmt "\n", ##__VA_ARGS__)
#define QLOGI(fmt, ...) fprintf(stderr, "I/libQSEEComAPI: " fmt "\n", ##__VA_ARGS__)
#endif

#include <qcomtee_object.h>
#include <qcomtee_object_types.h>
#include "QSEEComAPI.h"

#define DEV_TEE            "/dev/tee0"
#define DEV_QSEECOM_BRIDGE "/dev/qseecom_bridge"

/* QTEE UIDs and opcodes */
#define ICLIENTENV_OP_OPEN                    0
#define ICLIENTENV_OP_REGISTER_AS_CLIENT      2
#define CQSEECOM_COMPAT_APP_LOADER_UID        122

#define IQSEECOM_COMPAT_APPLOADER_OP_LOAD_REGION  0
#define IQSEECOM_COMPAT_APPLOADER_OP_LOAD_BUFFER  1
#define IQSEECOM_COMPAT_APPLOADER_OP_LOOKUP_TA    2
#define IQSEECOM_COMPAT_APPLOADER_ERR_ALREADY_LOADED 16

#define IQSEECOM_COMPAT_OP_SEND_REQUEST       0
#define IQSEECOM_COMPAT_OP_DISCONNECT         1
#define IQSEECOM_COMPAT_OP_UNLOAD             2

/* Must match drivers/firmware/qcom/qcom_qseecom_bridge.c */
#define QSEE_BRIDGE_MAX_BUFS 4

struct qsee_bridge_lookup {
    char name[64];
    uint32_t app_id;
};

struct qsee_bridge_buf {
    uint64_t ptr;
    uint32_t len;
    uint32_t offset;
};

struct qsee_bridge_send {
    uint32_t app_id;
    uint32_t n_bufs;
    uint64_t req;
    uint64_t rsp;
    uint32_t req_len;
    uint32_t rsp_len;
    uint32_t addr64;
    uint32_t pad;
    struct qsee_bridge_buf bufs[QSEE_BRIDGE_MAX_BUFS];
};

struct qsee_bridge_listener_reg {
    uint32_t id;
    uint32_t sb_len;
};

struct qsee_bridge_listener_buf {
    uint64_t ptr;
    uint32_t len;
    uint32_t pad;
};

#define QSEE_BRIDGE_IOC_LOOKUP        _IOWR('Q', 0x40, struct qsee_bridge_lookup)
#define QSEE_BRIDGE_IOC_SEND          _IOW('Q', 0x41, struct qsee_bridge_send)
#define QSEE_BRIDGE_IOC_LISTENER_REG  _IOW('Q', 0x42, struct qsee_bridge_listener_reg)
#define QSEE_BRIDGE_IOC_LISTENER_RECV _IOW('Q', 0x43, struct qsee_bridge_listener_buf)
#define QSEE_BRIDGE_IOC_LISTENER_RESP _IOW('Q', 0x44, struct qsee_bridge_listener_buf)

enum handle_kind {
    HANDLE_QTEE = 1,
    HANDLE_BRIDGE_APP = 2,
    HANDLE_BRIDGE_LISTENER = 3,
};

struct qseecom_smo_cache_entry {
    int fd;
    dev_t dev;
    ino_t ino;
    size_t len;
    void *mapped;
    struct qcomtee_object *smo;
};

struct qseecom_handle_impl {
    unsigned char *ion_sbuffer; /* MUST remain first field (ABI) */
    uint32_t sb_size;
    enum handle_kind kind;
    /* QTEE path */
    struct qcomtee_object *app_obj;
    pthread_mutex_t smo_lock;
    struct qseecom_smo_cache_entry smo_cache[QSEECOM_MAX_ION_FD];
    /* Bridge path */
    int bridge_fd;
    uint32_t app_id;
    uint32_t listener_id;
    char name[64];
};

/* Process-wide QTEE root + client_env + compat_loader */
static pthread_mutex_t g_qtee_lock = PTHREAD_MUTEX_INITIALIZER;
static struct qcomtee_object *g_root = QCOMTEE_OBJECT_NULL;
static struct qcomtee_object *g_client_env = QCOMTEE_OBJECT_NULL;
static struct qcomtee_object *g_compat_loader = QCOMTEE_OBJECT_NULL;
static pthread_t g_supplicant_tid;
static bool g_supplicant_started = false;

#ifdef __GLIBC__
static int qtee_ioctl_call(int fd, unsigned long op, ...)
#else
static int qtee_ioctl_call(int fd, int op, ...)
#endif
{
    va_list ap;
    void *arg;

    va_start(ap, op);
    arg = va_arg(ap, void *);
    va_end(ap);

    return ioctl(fd, op, arg);
}

static void *qtee_supplicant_worker(void *arg)
{
    struct qcomtee_object *root = (struct qcomtee_object *)arg;

    while (1) {
        if (qcomtee_object_process_one(root)) {
            if (errno == EINTR)
                continue;
            break;
        }
    }
    return NULL;
}

static int ensure_qtee_ready(void)
{
    struct qcomtee_object *creds = QCOMTEE_OBJECT_NULL;
    struct qcomtee_param params[2];
    qcomtee_result_t result = 0;
    uint32_t uid = CQSEECOM_COMPAT_APP_LOADER_UID;

    pthread_mutex_lock(&g_qtee_lock);
    if (g_compat_loader != QCOMTEE_OBJECT_NULL) {
        pthread_mutex_unlock(&g_qtee_lock);
        return 0;
    }

    if (g_root == QCOMTEE_OBJECT_NULL) {
        g_root = qcomtee_object_root_init(DEV_TEE, qtee_ioctl_call, NULL, NULL);
        if (g_root == QCOMTEE_OBJECT_NULL) {
            QLOGE("Failed to open %s (%s)", DEV_TEE, strerror(errno));
            pthread_mutex_unlock(&g_qtee_lock);
            return -1;
        }
        if (!g_supplicant_started) {
            pthread_attr_t attr;
            pthread_attr_init(&attr);
            pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
            if (pthread_create(&g_supplicant_tid, &attr, qtee_supplicant_worker, g_root) == 0) {
                g_supplicant_started = true;
            } else {
                QLOGE("Failed to start QTEE supplicant thread");
            }
            pthread_attr_destroy(&attr);
        }
    }

    if (g_client_env == QCOMTEE_OBJECT_NULL) {
        if (qcomtee_object_credentials_init(g_root, &creds)) {
            QLOGE("Failed to create QTEE credentials object");
            pthread_mutex_unlock(&g_qtee_lock);
            return -1;
        }
        memset(params, 0, sizeof(params));
        params[0].attr = QCOMTEE_OBJREF_INPUT;
        params[0].object = creds;
        params[1].attr = QCOMTEE_OBJREF_OUTPUT;
        if (qcomtee_object_invoke(g_root, ICLIENTENV_OP_REGISTER_AS_CLIENT,
                                  params, 2, &result) || result != QCOMTEE_OK) {
            QLOGE("registerAsClient failed (res=%d, errno=%d)", result, errno);
            qcomtee_object_refs_dec(creds);
            pthread_mutex_unlock(&g_qtee_lock);
            return -1;
        }
        g_client_env = params[1].object;
    }

    memset(params, 0, sizeof(params));
    params[0].attr = QCOMTEE_UBUF_INPUT;
    params[0].ubuf.addr = &uid;
    params[0].ubuf.size = sizeof(uid);
    params[1].attr = QCOMTEE_OBJREF_OUTPUT;
    if (qcomtee_object_invoke(g_client_env, ICLIENTENV_OP_OPEN,
                              params, 2, &result) || result != QCOMTEE_OK) {
        QLOGE("Failed to open CQSEEComCompatAppLoader (UID=%u, res=%d)", uid, result);
        pthread_mutex_unlock(&g_qtee_lock);
        return -1;
    }
    g_compat_loader = params[1].object;
    pthread_mutex_unlock(&g_qtee_lock);
    return 0;
}

static int read_whole_file(const char *path, uint8_t **out_buf, size_t *out_len)
{
    FILE *f = fopen(path, "rb");
    struct stat st;
    uint8_t *buf;

    if (!f)
        return -1;
    if (fstat(fileno(f), &st) < 0 || st.st_size <= 0) {
        fclose(f);
        return -1;
    }
    buf = malloc((size_t)st.st_size);
    if (!buf) {
        fclose(f);
        return -1;
    }
    if (fread(buf, 1, (size_t)st.st_size, f) != (size_t)st.st_size) {
        free(buf);
        fclose(f);
        return -1;
    }
    fclose(f);
    *out_buf = buf;
    *out_len = (size_t)st.st_size;
    return 0;
}

/*
 * Reassemble a split Qualcomm TA (.mdt + .b00..bNN) into a contiguous ELF buffer.
 * Also supports single-file .mbn / .elf images.
 */
static int load_ta_elf(const char *dir, const char *fname, uint8_t **out_buf, size_t *out_len)
{
    char p[512];
    uint8_t *mdt = NULL;
    size_t mdt_len = 0;

    /* 1. Try monolithic .mbn first */
    snprintf(p, sizeof(p), "%s/%s.mbn", dir, fname);
    if (read_whole_file(p, out_buf, out_len) == 0)
        return 0;

    /* 2. Try split .mdt + .bNN */
    snprintf(p, sizeof(p), "%s/%s.mdt", dir, fname);
    if (read_whole_file(p, &mdt, &mdt_len) != 0)
        return -1;

    if (mdt_len < sizeof(Elf32_Ehdr) || memcmp(mdt, ELFMAG, SELFMAG) != 0) {
        free(mdt);
        return -1;
    }

    bool is64 = (mdt[EI_CLASS] == ELFCLASS64);
    uint16_t phnum = 0;
    size_t phoff = 0, phentsize = 0;
    size_t max_end = mdt_len;

    if (is64) {
        if (mdt_len < sizeof(Elf64_Ehdr)) { free(mdt); return -1; }
        const Elf64_Ehdr *eh = (const Elf64_Ehdr *)mdt;
        phnum = eh->e_phnum;
        phoff = (size_t)eh->e_phoff;
        phentsize = eh->e_phentsize;
        if (phoff + (size_t)phnum * phentsize > mdt_len) { free(mdt); return -1; }
        for (uint16_t i = 0; i < phnum; i++) {
            const Elf64_Phdr *ph = (const Elf64_Phdr *)(mdt + phoff + i * phentsize);
            if (ph->p_filesz == 0) continue;
            size_t end = (size_t)ph->p_offset + (size_t)ph->p_filesz;
            if (end > max_end) max_end = end;
        }
    } else {
        const Elf32_Ehdr *eh = (const Elf32_Ehdr *)mdt;
        phnum = eh->e_phnum;
        phoff = (size_t)eh->e_phoff;
        phentsize = eh->e_phentsize;
        if (phoff + (size_t)phnum * phentsize > mdt_len) { free(mdt); return -1; }
        for (uint16_t i = 0; i < phnum; i++) {
            const Elf32_Phdr *ph = (const Elf32_Phdr *)(mdt + phoff + i * phentsize);
            if (ph->p_filesz == 0) continue;
            size_t end = (size_t)ph->p_offset + (size_t)ph->p_filesz;
            if (end > max_end) max_end = end;
        }
    }

    uint8_t *elf = calloc(1, max_end);
    if (!elf) {
        free(mdt);
        return -1;
    }
    /* Copy ELF header + program headers + hash segment from .mdt */
    memcpy(elf, mdt, mdt_len);

    for (uint16_t i = 0; i < phnum; i++) {
        size_t off = 0, filesz = 0;
        if (is64) {
            const Elf64_Phdr *ph = (const Elf64_Phdr *)(mdt + phoff + i * phentsize);
            off = (size_t)ph->p_offset;
            filesz = (size_t)ph->p_filesz;
        } else {
            const Elf32_Phdr *ph = (const Elf32_Phdr *)(mdt + phoff + i * phentsize);
            off = (size_t)ph->p_offset;
            filesz = (size_t)ph->p_filesz;
        }
        if (filesz == 0)
            continue;
        snprintf(p, sizeof(p), "%s/%s.b%02u", dir, fname, (unsigned)i);
        uint8_t *seg = NULL;
        size_t seg_len = 0;
        if (read_whole_file(p, &seg, &seg_len) == 0) {
            size_t copy_len = seg_len < filesz ? seg_len : filesz;
            memcpy(elf + off, seg, copy_len);
            free(seg);
        } else if (off + filesz > mdt_len) {
            QLOGW("Missing TA segment %s (needed %zu bytes at %zu)", p, filesz, off);
        }
    }

    free(mdt);
    *out_buf = elf;
    *out_len = max_end;
    return 0;
}

static struct qcomtee_object *qtee_lookup_ta(const char *fname)
{
    struct qcomtee_param params[2];
    qcomtee_result_t result = 0;

    memset(params, 0, sizeof(params));
    params[0].attr = QCOMTEE_UBUF_INPUT;
    params[0].ubuf.addr = (void *)fname;
    params[0].ubuf.size = strlen(fname);
    params[1].attr = QCOMTEE_OBJREF_OUTPUT;

    if (qcomtee_object_invoke(g_compat_loader, IQSEECOM_COMPAT_APPLOADER_OP_LOOKUP_TA,
                              params, 2, &result) == 0 &&
        result == QCOMTEE_OK && params[1].object != QCOMTEE_OBJECT_NULL) {
        return params[1].object;
    }
    return QCOMTEE_OBJECT_NULL;
}

static struct qcomtee_object *qtee_load_ta(const char *path, const char *fname)
{
    const char *dirs[] = {
        path,
        "/vendor/firmware",
        "/odm/vendor/firmware",
        "/vendor/firmware_mnt/image",
        "/firmware/image",
        NULL
    };
    uint8_t *elf = NULL;
    size_t elf_len = 0;
    struct qcomtee_object *mo = QCOMTEE_OBJECT_NULL;
    struct qcomtee_param params[3];
    qcomtee_result_t result = 0;

    /* Check if already loaded in QTEE first */
    struct qcomtee_object *obj = qtee_lookup_ta(fname);
    if (obj != QCOMTEE_OBJECT_NULL) {
        QLOGI("Attached to already-loaded QTEE TA '%s'", fname);
        return obj;
    }

    for (int i = 0; dirs[i] != NULL; i++) {
        if (!dirs[i][0])
            continue;
        if (load_ta_elf(dirs[i], fname, &elf, &elf_len) == 0) {
            QLOGI("Loaded TA '%s' ELF (%zu bytes) from %s", fname, elf_len, dirs[i]);
            break;
        }
    }
    if (!elf || elf_len == 0)
        return QCOMTEE_OBJECT_NULL;

    if (qcomtee_memory_object_alloc(elf_len, g_root, &mo) != 0) {
        QLOGE("qcomtee_memory_object_alloc(%zu) failed for TA '%s'", elf_len, fname);
        free(elf);
        return QCOMTEE_OBJECT_NULL;
    }
    memcpy(qcomtee_memory_object_addr(mo), elf, elf_len);
    free(elf);

    memset(params, 0, sizeof(params));
    params[0].attr = QCOMTEE_UBUF_INPUT;
    params[0].ubuf.addr = (void *)fname;
    params[0].ubuf.size = strlen(fname);
    params[1].attr = QCOMTEE_OBJREF_INPUT;
    params[1].object = mo;
    params[2].attr = QCOMTEE_OBJREF_OUTPUT;

    int ret = qcomtee_object_invoke(g_compat_loader,
                                    IQSEECOM_COMPAT_APPLOADER_OP_LOAD_REGION,
                                    params, 3, &result);
    qcomtee_memory_object_release(mo);

    if (ret == 0 && result == QCOMTEE_OK && params[2].object != QCOMTEE_OBJECT_NULL) {
        QLOGI("Loaded QTEE TA '%s' successfully", fname);
        return params[2].object;
    }
    if (ret == 0 && result == IQSEECOM_COMPAT_APPLOADER_ERR_ALREADY_LOADED) {
        return qtee_lookup_ta(fname);
    }

    QLOGE("IQSEEComCompatAppLoader_loadFromRegion('%s') failed (ret=%d, res=%d)",
          fname, ret, result);
    return QCOMTEE_OBJECT_NULL;
}

static int bridge_lookup_app(const char *fname, int *out_fd, uint32_t *out_app_id)
{
    int fd = open(DEV_QSEECOM_BRIDGE, O_RDWR | O_CLOEXEC);
    struct qsee_bridge_lookup lk;

    if (fd < 0)
        return -1;

    memset(&lk, 0, sizeof(lk));
    snprintf(lk.name, sizeof(lk.name), "%s", fname);
    if (ioctl(fd, QSEE_BRIDGE_IOC_LOOKUP, &lk) == 0 && lk.app_id != 0) {
        *out_fd = fd;
        *out_app_id = lk.app_id;
        QLOGI("Found legacy QSEE app '%s' via bridge (app_id=%u)", fname, lk.app_id);
        return 0;
    }

    close(fd);
    return -1;
}

int QSEECom_start_app(struct QSEECom_handle **clnt_handle, const char *path,
                      const char *fname, uint32_t sb_size)
{
    struct qseecom_handle_impl *h;
    size_t alloc_sz;

    if (!clnt_handle || !fname || !fname[0])
        return -1;

    h = calloc(1, sizeof(*h));
    if (!h)
        return -1;

    h->bridge_fd = -1;
    snprintf(h->name, sizeof(h->name), "%s", fname);
    alloc_sz = sb_size ? ((sb_size + 4095u) & ~4095u) : 4096u;
    h->ion_sbuffer = calloc(1, alloc_sz);
    if (!h->ion_sbuffer) {
        free(h);
        return -1;
    }
    h->sb_size = (uint32_t)alloc_sz;
    pthread_mutex_init(&h->smo_lock, NULL);
    for (int i = 0; i < QSEECOM_MAX_ION_FD; i++)
        h->smo_cache[i].fd = -1;

    /* 1. Try QTEE IQSEEComCompatAppLoader first */
    if (ensure_qtee_ready() == 0) {
        h->app_obj = qtee_load_ta(path ? path : "", fname);
        if (h->app_obj != QCOMTEE_OBJECT_NULL) {
            h->kind = HANDLE_QTEE;
            *clnt_handle = (struct QSEECom_handle *)h;
            return 0;
        }
    }

    /* 2. Fall back to /dev/qseecom_bridge (for preloaded legacy apps like keymaster64) */
    if (bridge_lookup_app(fname, &h->bridge_fd, &h->app_id) == 0) {
        h->kind = HANDLE_BRIDGE_APP;
        *clnt_handle = (struct QSEECom_handle *)h;
        return 0;
    }

    QLOGE("QSEECom_start_app('%s', path='%s') failed on both QTEE and bridge",
          fname, path ? path : "");
    free(h->ion_sbuffer);
    free(h);
    *clnt_handle = NULL;
    return -1;
}

int QSEECom_start_app_V2(struct QSEECom_handle **clnt_handle, const char *path,
                         const char *fname, uint32_t sb_size, uint32_t flags)
{
    (void)flags;
    return QSEECom_start_app(clnt_handle, path, fname, sb_size);
}

static void smo_cache_clear(struct qseecom_handle_impl *h)
{
    for (int i = 0; i < QSEECOM_MAX_ION_FD; i++) {
        struct qseecom_smo_cache_entry *e = &h->smo_cache[i];
        if (e->smo != QCOMTEE_OBJECT_NULL) {
            qcomtee_memory_object_release(e->smo);
            e->smo = QCOMTEE_OBJECT_NULL;
        }
        if (e->mapped) {
            munmap(e->mapped, e->len);
            e->mapped = NULL;
        }
        e->fd = -1;
        e->len = 0;
    }
}

int QSEECom_shutdown_app(struct QSEECom_handle **handle)
{
    struct qseecom_handle_impl *h;
    qcomtee_result_t result = 0;

    if (!handle || !*handle)
        return -1;

    h = (struct qseecom_handle_impl *)(*handle);
    if (h->kind == HANDLE_QTEE) {
        pthread_mutex_lock(&h->smo_lock);
        smo_cache_clear(h);
        pthread_mutex_unlock(&h->smo_lock);
        pthread_mutex_destroy(&h->smo_lock);
        if (h->app_obj != QCOMTEE_OBJECT_NULL) {
            qcomtee_object_invoke(h->app_obj, IQSEECOM_COMPAT_OP_DISCONNECT, NULL, 0, &result);
            qcomtee_object_refs_dec(h->app_obj);
            h->app_obj = QCOMTEE_OBJECT_NULL;
        }
    } else if (h->bridge_fd >= 0) {
        close(h->bridge_fd);
        h->bridge_fd = -1;
    }

    free(h->ion_sbuffer);
    free(h);
    *handle = NULL;
    return 0;
}

static struct qseecom_smo_cache_entry *
smo_cache_get(struct qseecom_handle_impl *h, int fd, const struct stat *st)
{
    size_t len = (size_t)st->st_size;
    int free_slot = -1;

    for (int i = 0; i < QSEECOM_MAX_ION_FD; i++) {
        struct qseecom_smo_cache_entry *e = &h->smo_cache[i];
        if (e->fd == fd && e->dev == st->st_dev &&
            e->ino == st->st_ino && e->len == len &&
            e->mapped && e->smo != QCOMTEE_OBJECT_NULL) {
            return e;
        }
        if (e->fd < 0 && free_slot < 0)
            free_slot = i;
    }

    int slot = (free_slot >= 0) ? free_slot : 0;
    struct qseecom_smo_cache_entry *e = &h->smo_cache[slot];
    if (e->smo != QCOMTEE_OBJECT_NULL) {
        qcomtee_memory_object_release(e->smo);
        e->smo = QCOMTEE_OBJECT_NULL;
    }
    if (e->mapped) {
        munmap(e->mapped, e->len);
        e->mapped = NULL;
    }
    e->fd = -1;

    void *va = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (va == MAP_FAILED) {
        QLOGE("mmap(ion_fd=%d, len=%zu) failed: %s", fd, len, strerror(errno));
        return NULL;
    }

    struct qcomtee_object *smo = QCOMTEE_OBJECT_NULL;
    if (qcomtee_memory_object_alloc(len, g_root, &smo) != 0) {
        QLOGE("qcomtee_memory_object_alloc(%zu) failed", len);
        munmap(va, len);
        return NULL;
    }

    e->fd = fd;
    e->dev = st->st_dev;
    e->ino = st->st_ino;
    e->len = len;
    e->mapped = va;
    e->smo = smo;
    return e;
}

static int send_cmd_qtee(struct qseecom_handle_impl *h, void *send_buf, uint32_t sbuf_len,
                         void *resp_buf, uint32_t rbuf_len,
                         struct QSEECom_ion_fd_info *ifd_data, uint32_t is64)
{
    struct qcomtee_param params[10];
    uint32_t offsets[QSEECOM_MAX_ION_FD] = { 0 };
    uint32_t n_offsets = 0;
    struct qseecom_smo_cache_entry *entries[QSEECOM_MAX_ION_FD] = { NULL, NULL, NULL, NULL };
    qcomtee_result_t result = 0;
    int ret = -1;

    pthread_mutex_lock(&h->smo_lock);

    if (ifd_data) {
        for (int i = 0; i < QSEECOM_MAX_ION_FD; i++) {
            int fd = ifd_data->data[i].fd;
            if (fd <= 0)
                continue;
            struct stat st;
            if (fstat(fd, &st) < 0 || st.st_size <= 0) {
                QLOGE("fstat(ion_fd=%d) failed: %s", fd, strerror(errno));
                goto cleanup;
            }
            struct qseecom_smo_cache_entry *e = smo_cache_get(h, fd, &st);
            if (!e)
                goto cleanup;

            entries[n_offsets] = e;
            memcpy(qcomtee_memory_object_addr(e->smo), e->mapped, e->len);
            offsets[n_offsets] = ifd_data->data[i].cmd_buf_offset;
            n_offsets++;
        }
    }

    /*
     * IQSEEComCompat_OP_sendRequest (ObjectCounts_pack(4, 2, 4, 0)):
     *  0: BI reqIn
     *  1: BI rspIn
     *  2: BI embeddedBufOffsets
     *  3: BI is64
     *  4: BO reqOut
     *  5: BO rspOut
     *  6..9: OI smo1..smo4
     */
    memset(params, 0, sizeof(params));
    params[0].attr = QCOMTEE_UBUF_INPUT;
    params[0].ubuf.addr = send_buf;
    params[0].ubuf.size = sbuf_len;

    params[1].attr = QCOMTEE_UBUF_INPUT;
    params[1].ubuf.addr = resp_buf;
    params[1].ubuf.size = rbuf_len;

    params[2].attr = QCOMTEE_UBUF_INPUT;
    params[2].ubuf.addr = n_offsets ? offsets : NULL;
    params[2].ubuf.size = n_offsets * sizeof(uint32_t);

    params[3].attr = QCOMTEE_UBUF_INPUT;
    params[3].ubuf.addr = &is64;
    params[3].ubuf.size = sizeof(is64);

    params[4].attr = QCOMTEE_UBUF_OUTPUT;
    params[4].ubuf.addr = send_buf;
    params[4].ubuf.size = sbuf_len;

    params[5].attr = QCOMTEE_UBUF_OUTPUT;
    params[5].ubuf.addr = resp_buf;
    params[5].ubuf.size = rbuf_len;

    for (int i = 0; i < QSEECOM_MAX_ION_FD; i++) {
        params[6 + i].attr = QCOMTEE_OBJREF_INPUT;
        params[6 + i].object = entries[i] ? entries[i]->smo : QCOMTEE_OBJECT_NULL;
    }

    if (qcomtee_object_invoke(h->app_obj, IQSEECOM_COMPAT_OP_SEND_REQUEST,
                              params, 10, &result) != 0 || result != QCOMTEE_OK) {
        QLOGE("QTEE sendRequest('%s') failed (res=%d, errno=%d)", h->name, result, errno);
        goto cleanup;
    }

    /* Copy any TA-modified shared buffer data back to caller's ION/dmabuf fd */
    for (uint32_t i = 0; i < n_offsets; i++) {
        if (entries[i])
            memcpy(entries[i]->mapped, qcomtee_memory_object_addr(entries[i]->smo),
                   entries[i]->len);
    }
    ret = 0;

cleanup:
    pthread_mutex_unlock(&h->smo_lock);
    return ret;
}

static int send_cmd_bridge(struct qseecom_handle_impl *h, void *send_buf, uint32_t sbuf_len,
                           void *resp_buf, uint32_t rbuf_len,
                           struct QSEECom_ion_fd_info *ifd_data, uint32_t is64)
{
    struct qsee_bridge_send s;
    void *mapped[QSEE_BRIDGE_MAX_BUFS] = { NULL, NULL, NULL, NULL };
    size_t mapped_len[QSEE_BRIDGE_MAX_BUFS] = { 0 };
    int ret = -1;

    memset(&s, 0, sizeof(s));
    s.app_id = h->app_id;
    s.req = (uintptr_t)send_buf;
    s.rsp = (uintptr_t)resp_buf;
    s.req_len = sbuf_len;
    s.rsp_len = rbuf_len;
    s.addr64 = is64;

    if (ifd_data) {
        for (int i = 0; i < QSEE_BRIDGE_MAX_BUFS; i++) {
            int fd = ifd_data->data[i].fd;
            if (fd <= 0)
                continue;
            struct stat st;
            if (fstat(fd, &st) < 0 || st.st_size <= 0)
                goto cleanup;
            size_t len = (size_t)st.st_size;
            void *va = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
            if (va == MAP_FAILED)
                goto cleanup;
            uint32_t idx = s.n_bufs++;
            mapped[idx] = va;
            mapped_len[idx] = len;
            s.bufs[idx].ptr = (uintptr_t)va;
            s.bufs[idx].len = (uint32_t)len;
            s.bufs[idx].offset = ifd_data->data[i].cmd_buf_offset;
        }
    }

    if (ioctl(h->bridge_fd, QSEE_BRIDGE_IOC_SEND, &s) < 0) {
        QLOGE("bridge send('%s', app_id=%u) failed: %s", h->name, h->app_id, strerror(errno));
        goto cleanup;
    }
    ret = 0;

cleanup:
    for (int i = 0; i < QSEE_BRIDGE_MAX_BUFS; i++) {
        if (mapped[i])
            munmap(mapped[i], mapped_len[i]);
    }
    return ret;
}

int QSEECom_send_cmd(struct QSEECom_handle *handle, void *send_buf,
                     uint32_t sbuf_len, void *rcv_buf, uint32_t rbuf_len)
{
    return QSEECom_send_modified_cmd_64(handle, send_buf, sbuf_len, rcv_buf, rbuf_len, NULL);
}

int QSEECom_send_modified_cmd(struct QSEECom_handle *handle, void *send_buf,
                              uint32_t sbuf_len, void *resp_buf, uint32_t rbuf_len,
                              struct QSEECom_ion_fd_info *ifd_data)
{
    struct qseecom_handle_impl *h = (struct qseecom_handle_impl *)handle;

    if (!h || !send_buf || !resp_buf || !sbuf_len || !rbuf_len)
        return -1;

    if (h->kind == HANDLE_QTEE)
        return send_cmd_qtee(h, send_buf, sbuf_len, resp_buf, rbuf_len, ifd_data, 0);
    if (h->kind == HANDLE_BRIDGE_APP)
        return send_cmd_bridge(h, send_buf, sbuf_len, resp_buf, rbuf_len, ifd_data, 0);
    return -1;
}

int QSEECom_send_modified_cmd_64(struct QSEECom_handle *handle, void *send_buf,
                                 uint32_t sbuf_len, void *resp_buf, uint32_t rbuf_len,
                                 struct QSEECom_ion_fd_info *ifd_data)
{
    struct qseecom_handle_impl *h = (struct qseecom_handle_impl *)handle;

    if (!h || !send_buf || !resp_buf || !sbuf_len || !rbuf_len)
        return -1;

    if (h->kind == HANDLE_QTEE)
        return send_cmd_qtee(h, send_buf, sbuf_len, resp_buf, rbuf_len, ifd_data, 1);
    if (h->kind == HANDLE_BRIDGE_APP)
        return send_cmd_bridge(h, send_buf, sbuf_len, resp_buf, rbuf_len, ifd_data, 1);
    return -1;
}

int QSEECom_register_listener(struct QSEECom_handle **handle, uint32_t lstnr_id,
                              uint32_t sb_length, uint32_t flags)
{
    struct qseecom_handle_impl *h;
    struct qsee_bridge_listener_reg reg;
    size_t alloc_sz;

    (void)flags;
    if (!handle || !sb_length)
        return -1;

    h = calloc(1, sizeof(*h));
    if (!h)
        return -1;

    alloc_sz = (sb_length + 4095u) & ~4095u;
    h->ion_sbuffer = calloc(1, alloc_sz);
    if (!h->ion_sbuffer) {
        free(h);
        return -1;
    }

    h->bridge_fd = open(DEV_QSEECOM_BRIDGE, O_RDWR | O_CLOEXEC);
    if (h->bridge_fd < 0) {
        QLOGE("register_listener(%#x): open(%s) failed: %s",
              lstnr_id, DEV_QSEECOM_BRIDGE, strerror(errno));
        free(h->ion_sbuffer);
        free(h);
        return -1;
    }

    reg.id = lstnr_id;
    reg.sb_len = (uint32_t)alloc_sz;
    if (ioctl(h->bridge_fd, QSEE_BRIDGE_IOC_LISTENER_REG, &reg) < 0) {
        QLOGE("register_listener(%#x) ioctl failed: %s", lstnr_id, strerror(errno));
        close(h->bridge_fd);
        free(h->ion_sbuffer);
        free(h);
        return -1;
    }

    h->kind = HANDLE_BRIDGE_LISTENER;
    h->sb_size = (uint32_t)alloc_sz;
    h->listener_id = lstnr_id;
    *handle = (struct QSEECom_handle *)h;
    QLOGI("Registered QSEE listener %#x (sb=%u)", lstnr_id, h->sb_size);
    return 0;
}

int QSEECom_unregister_listener(struct QSEECom_handle *handle)
{
    struct qseecom_handle_impl *h = (struct qseecom_handle_impl *)handle;

    if (!h)
        return -1;
    if (h->bridge_fd >= 0)
        close(h->bridge_fd);
    free(h->ion_sbuffer);
    free(h);
    return 0;
}

static bool ptr_in_sbuf(const struct qseecom_handle_impl *h, const void *ptr)
{
    uintptr_t base = (uintptr_t)h->ion_sbuffer;
    uintptr_t p = (uintptr_t)ptr;
    return p >= base && p < base + h->sb_size;
}

int QSEECom_receive_req(struct QSEECom_handle *handle, void *buf, uint32_t len)
{
    struct qseecom_handle_impl *h = (struct qseecom_handle_impl *)handle;
    struct qsee_bridge_listener_buf b;

    if (!h || h->kind != HANDLE_BRIDGE_LISTENER || h->bridge_fd < 0 || !buf || !len)
        return -1;
    if (len > h->sb_size)
        return -1;

    memset(&b, 0, sizeof(b));
    b.ptr = (uintptr_t)h->ion_sbuffer;
    b.len = h->sb_size;
    while (ioctl(h->bridge_fd, QSEE_BRIDGE_IOC_LISTENER_RECV, &b) < 0) {
        if (errno == EINTR)
            continue;
        return -1;
    }

    if (!ptr_in_sbuf(h, buf))
        memcpy(buf, h->ion_sbuffer, len);
    return 0;
}

int QSEECom_send_resp(struct QSEECom_handle *handle, void *send_buf, uint32_t len)
{
    struct qseecom_handle_impl *h = (struct qseecom_handle_impl *)handle;
    struct qsee_bridge_listener_buf b;

    if (!h || h->kind != HANDLE_BRIDGE_LISTENER || h->bridge_fd < 0 || !send_buf || !len)
        return -1;
    if (len > h->sb_size)
        return -1;

    if (!ptr_in_sbuf(h, send_buf))
        memcpy(h->ion_sbuffer, send_buf, len);

    memset(&b, 0, sizeof(b));
    b.ptr = (uintptr_t)h->ion_sbuffer;
    b.len = h->sb_size;
    if (ioctl(h->bridge_fd, QSEE_BRIDGE_IOC_LISTENER_RESP, &b) < 0)
        return -1;
    return 0;
}

int QSEECom_send_modified_resp(struct QSEECom_handle *handle, void *send_buf,
                               uint32_t sbuf_len, struct QSEECom_ion_fd_info *ifd_data)
{
    (void)ifd_data;
    return QSEECom_send_resp(handle, send_buf, sbuf_len);
}

int QSEECom_send_modified_resp_64(struct QSEECom_handle *handle, void *send_buf,
                                  uint32_t sbuf_len, struct QSEECom_ion_fd_info *ifd_data)
{
    (void)ifd_data;
    return QSEECom_send_resp(handle, send_buf, sbuf_len);
}

int QSEECom_app_load_query(struct QSEECom_handle *handle, char *app_name)
{
    int fd = -1;
    uint32_t app_id = 0;

    (void)handle;
    if (!app_name || !app_name[0])
        return -1;

    if (ensure_qtee_ready() == 0) {
        struct qcomtee_object *obj = qtee_lookup_ta(app_name);
        if (obj != QCOMTEE_OBJECT_NULL) {
            qcomtee_object_refs_dec(obj);
            return 1; /* QSEECOM_APP_QUERY_LOADED */
        }
    }
    if (bridge_lookup_app(app_name, &fd, &app_id) == 0) {
        close(fd);
        return 1;
    }
    return 0;
}

int QSEECom_set_bandwidth(struct QSEECom_handle *handle, bool high)
{
    (void)handle;
    (void)high;
    return 0;
}

int QSEECom_scale_bus_bandwidth(struct QSEECom_handle *handle, int mode)
{
    (void)handle;
    (void)mode;
    return 0;
}

int QSEECom_send_service_cmd(void *send_buf, uint32_t sbuf_len,
                             void *resp_buf, uint32_t rbuf_len, uint32_t cmd_id)
{
    (void)send_buf;
    (void)sbuf_len;
    (void)resp_buf;
    (void)rbuf_len;
    (void)cmd_id;
    return -1;
}
