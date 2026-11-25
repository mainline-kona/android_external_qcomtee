/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef _QSEECOMAPI_H_
#define _QSEECOMAPI_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QSEECOM_MAX_ION_FD 4

/*
 * ABI-compatible with Qualcomm's libQSEEComAPI.so: callers dereference
 * (*handle)->ion_sbuffer directly as the first field.
 */
struct QSEECom_handle {
    unsigned char *ion_sbuffer;
};

struct QSEECom_ion_fd_data {
    int32_t fd;
    uint32_t cmd_buf_offset;
};

struct QSEECom_ion_fd_info {
    struct QSEECom_ion_fd_data data[QSEECOM_MAX_ION_FD];
};

enum QSEECom_bandwidth_request_mode {
    INACTIVE = 0,
    LOW,
    MEDIUM,
    HIGH,
};

struct qseecom_app_info {
    char app_name[64];
    uint32_t app_id;
};

int QSEECom_start_app(struct QSEECom_handle **clnt_handle, const char *path,
                      const char *fname, uint32_t sb_size);
int QSEECom_start_app_V2(struct QSEECom_handle **clnt_handle, const char *path,
                         const char *fname, uint32_t sb_size, uint32_t flags);
int QSEECom_shutdown_app(struct QSEECom_handle **handle);

int QSEECom_send_cmd(struct QSEECom_handle *handle, void *send_buf,
                     uint32_t sbuf_len, void *rcv_buf, uint32_t rbuf_len);
int QSEECom_send_modified_cmd(struct QSEECom_handle *handle, void *send_buf,
                              uint32_t sbuf_len, void *resp_buf, uint32_t rbuf_len,
                              struct QSEECom_ion_fd_info *ifd_data);
int QSEECom_send_modified_cmd_64(struct QSEECom_handle *handle, void *send_buf,
                                 uint32_t sbuf_len, void *resp_buf, uint32_t rbuf_len,
                                 struct QSEECom_ion_fd_info *ifd_data);

int QSEECom_register_listener(struct QSEECom_handle **handle, uint32_t lstnr_id,
                              uint32_t sb_length, uint32_t flags);
int QSEECom_unregister_listener(struct QSEECom_handle *handle);
int QSEECom_receive_req(struct QSEECom_handle *handle, void *buf, uint32_t len);
int QSEECom_send_resp(struct QSEECom_handle *handle, void *send_buf, uint32_t len);
int QSEECom_send_modified_resp(struct QSEECom_handle *handle, void *send_buf,
                               uint32_t sbuf_len, struct QSEECom_ion_fd_info *ifd_data);
int QSEECom_send_modified_resp_64(struct QSEECom_handle *handle, void *send_buf,
                                  uint32_t sbuf_len, struct QSEECom_ion_fd_info *ifd_data);

int QSEECom_app_load_query(struct QSEECom_handle *handle, char *app_name);
int QSEECom_set_bandwidth(struct QSEECom_handle *handle, bool high);
int QSEECom_scale_bus_bandwidth(struct QSEECom_handle *handle, int mode);
int QSEECom_send_service_cmd(void *send_buf, uint32_t sbuf_len,
                             void *resp_buf, uint32_t rbuf_len, uint32_t cmd_id);

#ifdef __cplusplus
}
#endif

#endif /* _QSEECOMAPI_H_ */
