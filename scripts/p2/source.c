/* Board-local IMX415/VSE capture and latest-frame bridge for the X5. */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "channel_param_parser.h"
#include "common_utils.h"

extern int vin_isp_is_online;
extern int isp_vse_is_online;
static uint32_t link_port;
#include "p2_vendor.inc"
#include "raw_nv12.h"

enum {
    SENSOR_INDEX = 11, VSE_CHANNELS = 2, SDK_BUFFERS = 3, GET_WAIT_MS = 40, FEEDBACK_WAIT_MS = 1000,
    DET_W = 640, DET_H = 360, PRE_W = 1280, PRE_H = 720,
    DET_BYTES = DET_W * DET_H * 3 / 2, PRE_BYTES = PRE_W * PRE_H * 3 / 2,
    BRIDGE_HEADER_BYTES = 64, BRIDGE_BYTES = BRIDGE_HEADER_BYTES + DET_BYTES,
    STALLS = 10, STALL_MS = 300,
};
static const uint64_t NS_PER_SECOND = UINT64_C(1000000000);
static volatile sig_atomic_t stop_signal;

typedef struct {
    uint64_t rx_ns, release_ns, timestamp, sys_timestamp, size_y, size_uv, offset_y, offset_uv;
    int64_t uv_delta;
    uint32_t id;
    int width, height, stride, vstride, format, planes, contiguous, same_fd, buffer_index;
    int valid, cache_rc, release_rc;
    size_t peer;
} Frame;

typedef struct {
    hbn_vnode_image_t image;
    bool active;
} FrameLease;

typedef struct {
    const char *name;
    int channel, width, height;
    size_t bytes;
    Frame *frames;
    size_t count, capacity;
    uint64_t borrowed, returned, max_held, get_errors, invalid, valid, missing, discontinuities;
    uint64_t duplicate_returns;
    uint64_t wraps, timestamp_backsteps, interval_min, interval_max;
    uint64_t sdk_copies, snapshot_copies;
    uint64_t sample_seq[3];
    uint8_t *packed, *first, *middle;
} Branch;

typedef struct {
    uint64_t seq, rx_ns, timestamp;
    uint32_t id;
} PreviewFrame;

typedef struct {
    pthread_mutex_t lock;
    pthread_cond_t available;
    pthread_t thread;
    bool running, stop, pending, inject;
    uint8_t *ready, *working;
    PreviewFrame frame;
    FILE *events;
    uint64_t start_ns, span_ns;
    uint64_t enqueued, superseded, busy, consumed, checksum;
    unsigned stalls;
    bool error;
} Preview;

typedef struct {
    int fd;
    uint8_t *mapping;
    uint64_t published, busy;
} Bridge;

typedef struct {
    pipe_contex_t pipe;
    bool mem_open, camera_open, vin_open, isp_open, vse_open, flow_open, flow_started;
    bool soft_isp, input_allocated, vse_started;
    bool vin_bound, isp_bound, camera_attached;
    hbn_vnode_image_t input;
    Branch vin;
    FILE *vin_log;
    uint64_t submitted, completed;
    uint32_t input_width, input_height;
    FILE *events;
} Pipeline;

static uint8_t detection_storage[3][DET_BYTES];
static uint8_t preview_storage[5][PRE_BYTES];

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        perror("clock_gettime CLOCK_MONOTONIC");
        abort();
    }
    return (uint64_t)ts.tv_sec * NS_PER_SECOND + ts.tv_nsec;
}

static void sleep_ms(unsigned ms) {
    struct timespec sleep = {.tv_sec = ms / 1000, .tv_nsec = (long)(ms % 1000) * 1000000L};
    while (nanosleep(&sleep, &sleep) != 0 && errno == EINTR) {}
}

static void request_stop(int sig) {
    stop_signal = sig;
}

static int lifecycle(FILE *log, const char *stage, int rc) {
    if (fprintf(log, "%" PRIu64 ",%s,%d\n", monotonic_ns(), stage, rc) < 0 || fflush(log)) {
        perror("lifecycle.csv");
        return rc ? rc : -1;
    }
    if (rc) fprintf(stderr, "P2 %s failed rc=%d\n", stage, rc);
    return rc;
}

static bool allocate_input(Pipeline *pipeline) {
    hb_mem_graphic_buf_t *buf = &pipeline->input.buffer;
    int64_t flags = HB_MEM_USAGE_MAP_INITIALIZED | HB_MEM_USAGE_PRIV_HEAP_2_RESERVERD |
                    HB_MEM_USAGE_CPU_READ_OFTEN | HB_MEM_USAGE_CPU_WRITE_OFTEN |
                    HB_MEM_USAGE_CACHED | HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF;
    int rc = hb_mem_alloc_graph_buf(PRE_W, PRE_H, MEM_PIX_FMT_NV12, flags, PRE_W, PRE_H, buf);
    pipeline->input_allocated = rc == 0;
    if (lifecycle(pipeline->events, "input_alloc", rc)) return false;
    bool valid = buf->width == PRE_W && buf->height == PRE_H && buf->stride == PRE_W &&
                 buf->vstride == PRE_H && buf->format == MEM_PIX_FMT_NV12 && buf->plane_cnt == 2 &&
                 buf->virt_addr[0] && buf->virt_addr[1] && buf->size[0] >= PRE_W * PRE_H &&
                 buf->size[1] >= PRE_W * PRE_H / 2;
    return lifecycle(pipeline->events, "input_layout", valid ? 0 : -1) == 0;
}

static bool open_pipeline(Pipeline *pipeline, const Branch *branches, bool inject_failure) {
    pipe_contex_t *pipe = &pipeline->pipe;
    FILE *events = pipeline->events;
    if (vp_get_sensors_list_number() <= SENSOR_INDEX) {
        lifecycle(events, "sensor_index", -1);
        return false;
    }
    pipe->sensor_config = vp_sensor_config_list[SENSOR_INDEX];
    if (!pipe->sensor_config || pipe->sensor_config->sensor_type != SENSOR_TYPE_NORMAL ||
        strcmp(pipe->sensor_config->sensor_name, "imx415-30fps-4lane")) {
        lifecycle(events, "sensor_identity", -1);
        return false;
    }
    if (lifecycle(events, "sensor_probe",
                  vp_sensor_fixed_mipi_host(pipe->sensor_config, &pipe->csi_config)) ||
        lifecycle(events, "csi0", pipe->csi_config.index != 0)) return false;

    vin_isp_is_online = 0;
    isp_vse_is_online = 0;
    int rc = hb_mem_module_open();
    pipeline->mem_open = rc == 0;
    if (lifecycle(events, "memory_open", rc) || stop_signal) return false;
    rc = hbn_camera_create(pipe->sensor_config->camera_config, &pipe->cam_fd);
    pipeline->camera_open = rc == 0;
    if (lifecycle(events, "camera_open", rc) || stop_signal) return false;
    if (lifecycle(events, "vin_init", create_vin_node(pipe, &pipeline->vin_open)) || stop_signal)
        return false;
    if (inject_failure) {
        lifecycle(events, "injected_after_vin", -1);
        return false;
    }
    if (pipeline->soft_isp) {
        pipeline->input_width = PRE_W;
        pipeline->input_height = PRE_H;
        if (!allocate_input(pipeline)) return false;
    } else {
        if (lifecycle(events, "isp_init", create_isp_node(pipe, &pipeline->isp_open)) || stop_signal)
            return false;
        isp_ichn_attr_t isp_input = {0};
        if (lifecycle(events, "isp_input_attr",
                      hbn_vnode_get_ichn_attr(pipe->isp_node_handle, 0, &isp_input))) return false;
        pipeline->input_width = isp_input.width;
        pipeline->input_height = isp_input.height;
        if (lifecycle(events, "isp_input_size", isp_input.width != 3840 || isp_input.height != 2160))
            return false;
    }

    rc = hbn_vnode_open(HB_VSE, 0, AUTO_ALLOC_ID, &pipe->vse_node_handle);
    pipeline->vse_open = rc == 0;
    if (lifecycle(events, "vse_open", rc) || stop_signal) return false;
    vse_attr_t vse_attr = {0};
    vse_ichn_attr_t input = {
        .width = pipeline->input_width, .height = pipeline->input_height,
        .fmt = FRM_FMT_NV12, .bit_width = 8,
    };
    if (lifecycle(events, "vse_attr", hbn_vnode_set_attr(pipe->vse_node_handle, &vse_attr)) ||
        lifecycle(events, "vse_input", hbn_vnode_set_ichn_attr(pipe->vse_node_handle, 0, &input)))
        return false;

    hbn_buf_alloc_attr_t allocation = {
        .buffers_num = SDK_BUFFERS, .is_contig = 1,
        .flags = HB_MEM_USAGE_CPU_READ_OFTEN | HB_MEM_USAGE_CPU_WRITE_OFTEN | HB_MEM_USAGE_CACHED,
    };
    for (int channel = 0; channel < VSE_CHANNELS; ++channel) {
        vse_ochn_attr_t output = {0};
        bool enabled = channel == branches[0].channel || channel == branches[1].channel;
        const Branch *branch = channel == branches[0].channel ? &branches[0] : &branches[1];
        if (enabled) {
            output.chn_en = CAM_TRUE;
            output.roi.w = input.width;
            output.roi.h = input.height;
            output.fmt = FRM_FMT_NV12;
            output.bit_width = 8;
            output.target_w = branch->width;
            output.target_h = branch->height;
        }
        char stage[32];
        snprintf(stage, sizeof(stage), "vse_output_%d", channel);
        if (lifecycle(events, stage, hbn_vnode_set_ochn_attr(pipe->vse_node_handle, channel, &output)))
            return false;
        if (enabled) {
            snprintf(stage, sizeof(stage), "vse_pool_%d", channel);
            if (lifecycle(events, stage, hbn_vnode_set_ochn_buf_attr(pipe->vse_node_handle, channel, &allocation)))
                return false;
        }
    }

    rc = hbn_vflow_create(&pipe->vflow_fd);
    pipeline->flow_open = rc == 0;
    if (lifecycle(events, "flow_open", rc) || stop_signal) return false;
    if (lifecycle(events, "flow_add_vin", hbn_vflow_add_vnode(pipe->vflow_fd, pipe->vin_node_handle)))
        return false;
    if (pipeline->soft_isp) {
        /* VIN owns the camera flow. VSE accepts a single application-owned feedback input. */
        rc = hbn_vnode_start(pipe->vse_node_handle);
        pipeline->vse_started = rc == 0;
        if (lifecycle(events, "vse_start", rc)) return false;
    } else {
        if (lifecycle(events, "flow_add_isp", hbn_vflow_add_vnode(pipe->vflow_fd, pipe->isp_node_handle)) ||
            lifecycle(events, "flow_add_vse", hbn_vflow_add_vnode(pipe->vflow_fd, pipe->vse_node_handle)))
            return false;
        rc = hbn_vflow_bind_vnode(pipe->vflow_fd, pipe->vin_node_handle, 0, pipe->isp_node_handle, 0);
        pipeline->vin_bound = rc == 0;
        if (lifecycle(events, "vin_to_isp", rc)) return false;
        rc = hbn_vflow_bind_vnode(pipe->vflow_fd, pipe->isp_node_handle, 0, pipe->vse_node_handle, 0);
        pipeline->isp_bound = rc == 0;
        if (lifecycle(events, "isp_to_vse", rc)) return false;
    }
    rc = hbn_camera_attach_to_vin(pipe->cam_fd, pipe->vin_node_handle);
    pipeline->camera_attached = rc == 0;
    if (lifecycle(events, "attach_camera", rc) || stop_signal) return false;
    rc = hbn_vflow_start(pipe->vflow_fd);
    pipeline->flow_started = rc == 0;
    return lifecycle(events, "flow_start", rc) == 0;
}

static bool close_pipeline(Pipeline *pipeline) {
    pipe_contex_t *pipe = &pipeline->pipe;
    FILE *events = pipeline->events;
    bool ok = true;
    if (pipeline->flow_started) {
        /* The consumer has released every lease. Give the paused graph a
         * settling window before tearing down VIN/ISP/VSE on this X5 SDK.
         * A successful pause alone does not prove the hardware is idle. */
        int rc = hbn_vflow_pause(pipe->vflow_fd);
        ok &= lifecycle(events, "flow_pause", rc) == 0;
        if (!rc) sleep_ms(160);
        ok &= lifecycle(events, "flow_stop_begin", 0) == 0;
        ok &= lifecycle(events, "flow_stop", hbn_vflow_stop(pipe->vflow_fd)) == 0;
    }
    if (pipeline->isp_bound)
        ok &= lifecycle(events, "unbind_isp_vse", hbn_vflow_unbind_vnode(
            pipe->vflow_fd, pipe->isp_node_handle, 0, pipe->vse_node_handle, 0)) == 0;
    if (pipeline->vin_bound)
        ok &= lifecycle(events, "unbind_vin_isp", hbn_vflow_unbind_vnode(
            pipe->vflow_fd, pipe->vin_node_handle, 0, pipe->isp_node_handle, 0)) == 0;
    if (pipeline->camera_attached)
        ok &= lifecycle(events, "detach_camera", hbn_camera_detach_from_vin(pipe->cam_fd)) == 0;
    if (pipeline->vse_started)
        ok &= lifecycle(events, "vse_stop", hbn_vnode_stop(pipe->vse_node_handle)) == 0;
    /* These SDK functions return void. Log completion of the call, without a status code. */
    if (pipeline->vse_open) {
        hbn_vnode_close(pipe->vse_node_handle);
        ok &= fprintf(events, "%" PRIu64 ",vse_close,void\n", monotonic_ns()) >= 0;
    }
    if (pipeline->isp_open) {
        hbn_vnode_close(pipe->isp_node_handle);
        ok &= fprintf(events, "%" PRIu64 ",isp_close,void\n", monotonic_ns()) >= 0;
    }
    if (pipeline->vin_open) {
        hbn_vnode_close(pipe->vin_node_handle);
        ok &= fprintf(events, "%" PRIu64 ",vin_close,void\n", monotonic_ns()) >= 0;
    }
    if (pipeline->camera_open) ok &= lifecycle(events, "camera_close", hbn_camera_destroy(pipe->cam_fd)) == 0;
    if (pipeline->flow_open) {
        hbn_vflow_destroy(pipe->vflow_fd);
        ok &= fprintf(events, "%" PRIu64 ",flow_close,void\n", monotonic_ns()) >= 0;
    }
    if (pipeline->input_allocated)
        ok &= lifecycle(events, "input_free", hb_mem_free_buf(pipeline->input.buffer.fd[0])) == 0;
    if (pipeline->mem_open) ok &= lifecycle(events, "memory_close", hb_mem_module_close()) == 0;
    return ok;
}

static bool open_bridge(Bridge *bridge) {
    bridge->fd = open("latest.nv12", O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (bridge->fd < 0 || ftruncate(bridge->fd, BRIDGE_BYTES) != 0) {
        perror("create latest.nv12");
        return false;
    }
    void *mapping = mmap(NULL, BRIDGE_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, bridge->fd, 0);
    if (mapping == MAP_FAILED) {
        perror("mmap latest.nv12");
        return false;
    }
    bridge->mapping = mapping;
    return true;
}

static bool bridge_frame(Bridge *bridge, const Branch *branch, const Frame *frame) {
    if (flock(bridge->fd, LOCK_EX | LOCK_NB) != 0) {
        if (errno == EWOULDBLOCK || errno == EINTR) {
            ++bridge->busy;
            return true;
        }
        perror("lock latest.nv12");
        return false;
    }
    /* X5 is little-endian. The fixed-width fields map to Python <8sQQQIIIIII8x. */
    uint64_t timing[] = {branch->count, frame->rx_ns, frame->timestamp};
    uint32_t geometry[] = {frame->id, DET_W, DET_H, DET_BYTES, 0, 0};
    memcpy(bridge->mapping, "EVP2NV12", 8);
    memcpy(bridge->mapping + 8, timing, sizeof(timing));
    memcpy(bridge->mapping + 32, geometry, sizeof(geometry));
    memcpy(bridge->mapping + BRIDGE_HEADER_BYTES, branch->packed, DET_BYTES);
    if (flock(bridge->fd, LOCK_UN) != 0) {
        perror("unlock latest.nv12");
        return false;
    }
    ++bridge->published;
    return true;
}

static void *preview_worker(void *arg) {
    Preview *preview = arg;
    pthread_mutex_lock(&preview->lock);
    while (!preview->stop || preview->pending) {
        while (!preview->pending && !preview->stop) pthread_cond_wait(&preview->available, &preview->lock);
        if (!preview->pending) break;
        const PreviewFrame frame = preview->frame;
        uint8_t *swap = preview->ready;
        preview->ready = preview->working;
        preview->working = swap;
        preview->pending = false;
        const bool can_stall = preview->inject && !preview->stop && preview->stalls < STALLS;
        pthread_mutex_unlock(&preview->lock);

        uint64_t now = monotonic_ns();
        if (can_stall && now - preview->start_ns >= preview->span_ns * (preview->stalls + 1) / (STALLS + 1)) {
            sleep_ms(STALL_MS);
            uint64_t end = monotonic_ns();
            ++preview->stalls;
            if (fprintf(preview->events, "%u,%" PRIu64 ",%u,%" PRIu64 ",%" PRIu64 ",%u\n",
                        preview->stalls, frame.seq, frame.id, now, end, STALL_MS) < 0 || fflush(preview->events))
                preview->error = true;
        }
        for (size_t i = 0; i < PRE_BYTES; i += 4093) preview->checksum += preview->working[i];
        ++preview->consumed;
        pthread_mutex_lock(&preview->lock);
    }
    pthread_mutex_unlock(&preview->lock);
    return NULL;
}

static bool preview_frame(Preview *preview, const Branch *branch, const Frame *frame) {
    int rc = pthread_mutex_trylock(&preview->lock);
    if (rc == EBUSY) {
        ++preview->busy;
        return true;
    }
    if (rc) {
        fprintf(stderr, "preview mutex: %s\n", strerror(rc));
        return false;
    }
    if (preview->pending) ++preview->superseded;
    memcpy(preview->ready, branch->packed, PRE_BYTES);
    preview->frame = (PreviewFrame){branch->count, frame->rx_ns, frame->timestamp, frame->id};
    preview->pending = true;
    ++preview->enqueued;
    pthread_cond_signal(&preview->available);
    pthread_mutex_unlock(&preview->lock);
    return true;
}

static bool stop_preview(Preview *preview) {
    if (!preview->running) return true;
    pthread_mutex_lock(&preview->lock);
    preview->stop = true;
    pthread_cond_signal(&preview->available);
    pthread_mutex_unlock(&preview->lock);
    int rc = pthread_join(preview->thread, NULL);
    if (rc) {
        fprintf(stderr, "join preview: %s\n", strerror(rc));
        return false;
    }
    return !preview->error;
}
static bool pack_frame(Branch *branch, const hb_mem_graphic_buf_t *buffer, Frame *frame) {
    if (buffer->format != MEM_PIX_FMT_NV12 || buffer->plane_cnt != 2 ||
        buffer->width != branch->width || buffer->height != branch->height ||
        buffer->stride < branch->width || !buffer->virt_addr[0] || !buffer->virt_addr[1])
        return false;
    uint8_t *dst = branch->packed;
    for (int plane = 0; plane < 2; ++plane) {
        int rows = branch->height >> plane;
        uint64_t span = (uint64_t)buffer->stride * (rows - 1) + branch->width;
        if (buffer->size[plane] < span) return false;
        frame->cache_rc = hb_mem_invalidate_buf_with_vaddr(
            (uint64_t)buffer->virt_addr[plane], buffer->size[plane]);
        if (frame->cache_rc) return false;
    }
    for (int plane = 0; plane < 2; ++plane) {
        for (int y = 0; y < (branch->height >> plane); ++y) {
            memcpy(dst, buffer->virt_addr[plane] + (size_t)y * buffer->stride, branch->width);
            dst += branch->width;
        }
    }
    ++branch->sdk_copies;
    return true;
}

static void record_frame(Branch *branch, const Frame *frame, uint64_t midpoint) {
    if (branch->count) {
        const Frame *last = &branch->frames[branch->count - 1];
        uint32_t step = frame->id - last->id;
        if (step != 1) ++branch->discontinuities;
        if (step > 1 && step < UINT32_C(0x80000000)) branch->missing += step - 1;
        if (frame->id < last->id && step < UINT32_C(0x80000000)) ++branch->wraps;
        if (frame->timestamp < last->timestamp) ++branch->timestamp_backsteps;
        uint64_t interval = frame->rx_ns - last->rx_ns;
        if (branch->count == 1 || interval < branch->interval_min) branch->interval_min = interval;
        if (interval > branch->interval_max) branch->interval_max = interval;
    }
    branch->frames[branch->count++] = *frame;
    if (!frame->valid) {
        ++branch->invalid;
        return;
    }
    ++branch->valid;
    if (!branch->sample_seq[0]) {
        memcpy(branch->first, branch->packed, branch->bytes);
        branch->sample_seq[0] = branch->count;
        ++branch->snapshot_copies;
    }
    if (!branch->sample_seq[1] && frame->rx_ns >= midpoint) {
        memcpy(branch->middle, branch->packed, branch->bytes);
        branch->sample_seq[1] = branch->count;
        ++branch->snapshot_copies;
    }
    branch->sample_seq[2] = branch->count;
}

static int release_frame(hbn_vnode_handle_t node, Branch *branch, FrameLease *lease) {
    if (!lease->active) {
        ++branch->duplicate_returns;
        fprintf(stderr, "%s duplicate release attempt\n", branch->name);
        return -1;
    }
    lease->active = false;
    int rc = hbn_vnode_releaseframe(node, branch->channel, &lease->image);
    if (!rc) ++branch->returned;
    return rc;
}

static bool acquire_frame(hbn_vnode_handle_t node, Branch *branch, FrameLease *lease,
                          int timeout_ms, uint64_t *rx) {
    uint64_t started_ns = monotonic_ns();
    int rc = hbn_vnode_getframe(node, branch->channel, timeout_ms, &lease->image);
    *rx = monotonic_ns();
    if (rc) {
        ++branch->get_errors;
        fprintf(stderr, "%s getframe rc=%d mono_ns=%" PRIu64 " acquired=%" PRIu64
                " wait_ns=%" PRIu64 "\n", branch->name, rc, *rx, branch->borrowed, *rx - started_ns);
        return false;
    }
    lease->active = true;
    ++branch->borrowed;
    uint64_t held = branch->borrowed - branch->returned;
    if (held > branch->max_held) branch->max_held = held;
    return true;
}

static int get_frame(hbn_vnode_handle_t node, Branch *branch, uint64_t midpoint, int timeout_ms) {
    if (branch->count == branch->capacity) {
        fprintf(stderr, "%s exceeded frame capacity\n", branch->name);
        return -1;
    }
    FrameLease lease = {0};
    uint64_t rx;
    if (!acquire_frame(node, branch, &lease, timeout_ms, &rx)) return 0;
    const hbn_vnode_image_t *image = &lease.image;
    const hb_mem_graphic_buf_t *buf = &image->buffer;
    Frame frame = {
        .rx_ns = rx, .id = image->info.frame_id, .timestamp = image->info.timestamps,
        .sys_timestamp = image->info.sys_timestamps, .buffer_index = image->info.bufferindex,
        .width = buf->width, .height = buf->height, .stride = buf->stride,
        .vstride = buf->vstride, .format = buf->format, .planes = buf->plane_cnt,
        .size_y = buf->size[0], .size_uv = buf->size[1], .contiguous = buf->is_contig,
        .same_fd = buf->fd[0] == buf->fd[1], .offset_y = buf->offset[0], .offset_uv = buf->offset[1],
        .uv_delta = (int64_t)(uintptr_t)buf->virt_addr[1] - (int64_t)(uintptr_t)buf->virt_addr[0],
    };
    frame.valid = pack_frame(branch, buf, &frame);
    frame.release_rc = release_frame(node, branch, &lease);
    frame.release_ns = monotonic_ns();
    record_frame(branch, &frame, midpoint);
    if (frame.release_rc || !frame.valid) {
        fprintf(stderr, "%s frame=%u invalid=%d cache_rc=%d release_rc=%d\n",
                branch->name, frame.id, !frame.valid, frame.cache_rc, frame.release_rc);
        return -1;
    }
    return 1;
}

static int feedback_frame(Pipeline *pipeline, Branch *branches, uint64_t midpoint) {
    pipe_contex_t *pipe = &pipeline->pipe;
    Branch *vin = &pipeline->vin;
    FrameLease lease = {0};
    uint64_t rx;
    if (!acquire_frame(pipe->vin_node_handle, vin, &lease, GET_WAIT_MS, &rx)) return 0;
    const hb_mem_graphic_buf_t raw = lease.image.buffer;
    const hbn_frame_info_t info = lease.image.info;
    pipeline->input.info = info;
    hb_mem_graphic_buf_t *dst = &pipeline->input.buffer;
    int cache_rc = -1, convert_rc = -1, flush_rc = -1, send_rc = -1;
    if (raw.virt_addr[0] && raw.size[0])
        cache_rc = hb_mem_invalidate_buf_with_vaddr((uint64_t)raw.virt_addr[0], raw.size[0]);
    if (!cache_rc) convert_rc = raw_nv12(&raw, dst);
    int release_rc = release_frame(pipe->vin_node_handle, vin, &lease);
    uint64_t release_ns = monotonic_ns();
    uint64_t send_ns = 0;
    size_t output_seq[2] = {0};
    bool complete = false;
    if (!release_rc && !convert_rc) {
        for (int plane = 0; plane < 2; ++plane) {
            flush_rc = hb_mem_flush_buf_with_vaddr((uint64_t)dst->virt_addr[plane], dst->size[plane]);
            if (flush_rc) break;
        }
        if (!flush_rc) {
            send_ns = monotonic_ns();
            send_rc = hbn_vnode_sendframe(pipe->vse_node_handle, 0, &pipeline->input);
        }
    }
    if (!send_rc) {
        ++pipeline->submitted;
        complete = true;
        /* Drain both outputs even during SIGTERM. Never reuse an incomplete input. */
        for (int i = 0; i < 2; ++i) {
            size_t before = branches[i].count;
            int result = get_frame(pipe->vse_node_handle, &branches[i], midpoint, FEEDBACK_WAIT_MS);
            if (branches[i].count > before) output_seq[i] = branches[i].count;
            if (result != 1) complete = false;
        }
        if (complete) ++pipeline->completed;
    }
    if (fprintf(pipeline->vin_log, "%" PRIu64 ",%u,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                ",%d,%d,%d,%d,%d,%d,%d,%" PRIu64 ",%d,%d,%d,%d,%d,%" PRIu64 ",%zu,%zu,%d\n",
                vin->borrowed, (unsigned)info.frame_id, (uint64_t)info.timestamps,
                (uint64_t)info.sys_timestamps, rx, release_ns, (int)info.bufferindex, raw.width,
                raw.height, raw.stride, raw.vstride, raw.format, raw.plane_cnt, (uint64_t)raw.size[0],
                cache_rc, convert_rc, release_rc, flush_rc, send_rc, send_ns,
                output_seq[0], output_seq[1], complete) < 0) return -1;
    if (!complete) {
        fprintf(stderr, "VIN frame=%u cache=%d conversion=%d release=%d flush=%d send=%d outputs=%zu/%zu\n",
                (unsigned)info.frame_id, cache_rc, convert_rc, release_rc, flush_rc, send_rc,
                output_seq[0], output_seq[1]);
        return -1;
    }
    return 1;
}

static bool capture(Pipeline *pipeline, Branch *branches, Bridge *bridge, Preview *preview) {
    preview->start_ns = monotonic_ns();
    uint64_t deadline = preview->start_ns + preview->span_ns;
    uint64_t midpoint = preview->start_ns + preview->span_ns / 2;
    int rc = pthread_create(&preview->thread, NULL, preview_worker, preview);
    if (lifecycle(pipeline->events, "preview_start", rc)) return false;
    preview->running = true;
    while (!stop_signal && monotonic_ns() < deadline) {
        bool received = false;
        if (pipeline->soft_isp) {
            int result = feedback_frame(pipeline, branches, midpoint);
            if (result < 0) return false;
            if (!result) {
                sleep_ms(5);
                continue;
            }
        }
        for (int i = 0; i < 2 && (pipeline->soft_isp || !stop_signal); ++i) {
            Branch *branch = &branches[i];
            int result = pipeline->soft_isp ? 1 :
                         get_frame(pipeline->pipe.vse_node_handle, branch, midpoint, GET_WAIT_MS);
            if (result < 0) return false;
            if (!result) continue;
            received = true;
            const Frame *frame = &branch->frames[branch->count - 1];
            if (i == 0 && !bridge_frame(bridge, branch, frame)) return false;
            if (i == 1 && !preview_frame(preview, branch, frame)) return false;
        }
        if (!received) sleep_ms(5);
    }
    return !stop_signal && branches[0].valid && branches[1].valid && bridge->published;
}

/* Pair only equal source keys received within one second. Keep both sequences for audit. */
static void pair_frames(Branch *det, Branch *pre) {
    size_t first = 0;
    for (size_t i = 0; i < det->count; ++i) {
        Frame *a = &det->frames[i];
        if (!a->valid) continue;
        while (first < pre->count && pre->frames[first].rx_ns + NS_PER_SECOND < a->rx_ns) ++first;
        for (size_t j = first; j < pre->count; ++j) {
            Frame *b = &pre->frames[j];
            if (b->rx_ns > a->rx_ns + NS_PER_SECOND) break;
            if (b->valid && !b->peer && a->id == b->id && a->timestamp == b->timestamp) {
                a->peer = j + 1;
                b->peer = i + 1;
                break;
            }
        }
    }
}

static bool write_samples(const Branch *branch) {
    const char *names[] = {"first", "middle", "last"};
    const uint8_t *samples[] = {branch->first, branch->middle, branch->packed};
    for (int i = 0; i < 3; ++i) {
        if (!branch->sample_seq[i]) continue;
        char path[64];
        snprintf(path, sizeof(path), "%s-%s.nv12", branch->name, names[i]);
        FILE *out = fopen(path, "wbx");
        if (!out) return false;
        bool ok = fwrite(samples[i], 1, branch->bytes, out) == branch->bytes;
        if (fclose(out) || !ok) return false;
    }
    return true;
}

static bool write_frames(FILE *csv, const Branch *branch) {
    for (size_t i = 0; i < branch->count; ++i) {
        const Frame *f = &branch->frames[i];
        uint64_t interval = i ? f->rx_ns - branch->frames[i - 1].rx_ns : 0;
        const char *sample = i + 1 == branch->sample_seq[0] ? "first" :
                             i + 1 == branch->sample_seq[1] ? "middle" :
                             i + 1 == branch->sample_seq[2] ? "last" : "";
        if (fprintf(csv, "%s,%zu,%u,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                    ",%d,%d,%d,%d,%d,%d,%d,%d,%d,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                    ",%" PRId64 ",%d,%d,%d,%s,%zu,%s\n",
                    branch->name, i + 1, f->id, f->timestamp, f->sys_timestamp, f->rx_ns,
                    f->release_ns, interval, f->width, f->height, f->stride, f->vstride,
                    f->format, f->planes, f->buffer_index, f->contiguous, f->same_fd,
                    f->size_y, f->size_uv, f->offset_y, f->offset_uv, f->uv_delta,
                    f->valid, f->cache_rc, f->release_rc, f->peer ? "matched" : "unmatched",
                    f->peer, sample) < 0) return false;
    }
    return true;
}

static bool write_pool(FILE *csv, const Branch *branch, uint64_t copied, uint64_t busy,
                       uint64_t superseded, uint64_t consumed) {
    uint64_t total_copies = branch->sdk_copies + branch->snapshot_copies + copied;
    uint64_t pending = copied - superseded - consumed;
    return fprintf(csv, "%s,%d,%d,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                   ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                   ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                   ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 "\n",
                   branch->name, branch->channel, SDK_BUFFERS, branch->borrowed, branch->returned,
                   branch->max_held, branch->borrowed - branch->returned, branch->duplicate_returns, pending,
                   branch->valid, branch->invalid, branch->get_errors, branch->missing,
                   branch->discontinuities, branch->wraps, branch->timestamp_backsteps,
                   branch->interval_min, branch->interval_max, branch->sdk_copies,
                   branch->snapshot_copies, copied, total_copies * branch->bytes, busy, superseded,
                   consumed) >= 0;
}

static bool write_pipeline(const Pipeline *pipeline, const Preview *preview, int seconds) {
    FILE *out = fopen("pipeline.yaml", "wx");
    if (!out) return false;
    bool ok = fprintf(out,
        "sensor: imx415-30fps-4lane\nindex: 11\ncsi: 0\npath: %s\n"
        "input: [%u, %u]\nformat: NV12\nroi: [0, 0, %u, %u]\n"
        "detection: {channel: 0, width: 640, height: 360}\n"
        "preview: {channel: 1, width: 1280, height: 720}\n"
        "buffers_per_output: 3\nclock: CLOCK_MONOTONIC\nsource_clock: unverified\n"
        "pairing: frame_id and timestamp_raw equal within 1s host receive window\n"
        "seconds: %d\nstart_ns: %" PRIu64 "\npreview_stalls: %u\npreview_checksum: %" PRIu64 "\n"
        "signal: %d\n", pipeline->soft_isp ? "VIN-DDR-RAW10-CPU-NV12-VSE-feedback" : "VIN-DDR-ISP-DDR-VSE",
        pipeline->input_width, pipeline->input_height, pipeline->input_width,
        pipeline->input_height, seconds, preview->start_ns, preview->stalls, preview->checksum,
        (int)stop_signal) >= 0;
    if (pipeline->soft_isp) {
        const Branch *vin = &pipeline->vin;
        ok &= fprintf(out, "isp_mode: software\nhardware_isp: bypassed\nrotation_degrees: 180\nvin_input: [3840, 2160]\n"
                      "vin_format: RAW10\nvin_borrowed: %" PRIu64 "\nvin_returned: %" PRIu64
                      "\nvin_duplicate_returns: %" PRIu64 "\nvin_get_errors: %" PRIu64
                      "\nvin_max_held: %" PRIu64 "\nfeedback_submitted: %" PRIu64
                      "\nfeedback_completed: %" PRIu64 "\n",
                      vin->borrowed, vin->returned, vin->duplicate_returns, vin->get_errors,
                      vin->max_held, pipeline->submitted, pipeline->completed) >= 0;
    }
    return fclose(out) == 0 && ok;
}

int main(int argc, char **argv) {
    const char *duration = getenv("P2_SECONDS");
    const char *stall = getenv("P2_STALL_PREVIEW");
    const char *fail = getenv("P2_FAIL_AFTER");
    const char *soft = getenv("P2_SOFT_ISP");
    if (!duration) duration = "60";
    char *end;
    long seconds = strtol(duration, &end, 10);
    if (argc != 3 || strcmp(argv[1], "-s") || strcmp(argv[2], "11") ||
        *end || seconds < 5 || seconds > 600 ||
        (soft && strcmp(soft, "0") && strcmp(soft, "1")) ||
        (stall && strcmp(stall, "0") && strcmp(stall, "1")) || (fail && strcmp(fail, "vin"))) {
        fputs("usage: P2_SECONDS=5..600 P2_SOFT_ISP=0|1 P2_STALL_PREVIEW=0|1 ./source -s 11\n", stderr);
        return EXIT_FAILURE;
    }
    umask(077);
    struct sigaction action = {.sa_handler = request_stop};
    if (sigemptyset(&action.sa_mask) || sigaction(SIGTERM, &action, NULL) ||
        sigaction(SIGINT, &action, NULL)) return EXIT_FAILURE;
    Pipeline pipeline = {
        .soft_isp = soft && !strcmp(soft, "1"),
        .vin = {.name = "vin", .channel = 0},
    };
    Bridge bridge = {.fd = -1};
    Preview preview = {
        .lock = PTHREAD_MUTEX_INITIALIZER, .available = PTHREAD_COND_INITIALIZER,
        .ready = preview_storage[3], .working = preview_storage[4],
        .span_ns = (uint64_t)seconds * NS_PER_SECOND, .inject = stall && !strcmp(stall, "1"),
    };
    Branch branches[] = {
        {.name = "detection", .channel = 0, .width = DET_W, .height = DET_H, .bytes = DET_BYTES,
         .packed = detection_storage[0], .first = detection_storage[1], .middle = detection_storage[2]},
        {.name = "preview", .channel = 1, .width = PRE_W, .height = PRE_H, .bytes = PRE_BYTES,
         .packed = preview_storage[0], .first = preview_storage[1], .middle = preview_storage[2]},
    };
    FILE *frames = fopen("frames.csv", "wx");
    FILE *pool = fopen("pool.csv", "wx");
    pipeline.events = fopen("lifecycle.csv", "wx");
    preview.events = fopen("preview-stalls.csv", "wx");
    bool ok = frames && pool && pipeline.events && preview.events;
    if (pipeline.soft_isp) {
        pipeline.vin_log = fopen("vin.csv", "wx");
        ok &= pipeline.vin_log &&
              fputs("seq,frame_id,timestamp_raw,sys_timestamp_raw,rx_ns,release_ns,buffer_index,"
                    "width,height,stride,vstride,format,planes,size,cache_rc,convert_rc,release_rc,"
                    "flush_rc,send_rc,send_ns,detection_seq,preview_seq,completed\n", pipeline.vin_log) >= 0;
    }
    for (int i = 0; i < 2; ++i) {
        branches[i].capacity = (size_t)seconds * 40 + 120;
        branches[i].frames = calloc(branches[i].capacity, sizeof(Frame));
        if (!branches[i].frames) ok = false;
    }
    if (ok) {
        ok = fputs("mono_ns,stage,rc\n", pipeline.events) >= 0 &&
             fputs("stall,seq,frame_id,start_ns,end_ns,requested_ms\n", preview.events) >= 0 &&
             fputs("branch,seq,frame_id,timestamp_raw,sys_timestamp_raw,rx_ns,release_ns,interval_ns,"
                   "width,height,stride,vstride,format,planes,buffer_index,contiguous,same_fd,"
                   "size_y,size_uv,offset_y,offset_uv,uv_delta,valid,cache_rc,release_rc,match,peer_seq,sample\n",
                   frames) >= 0 &&
             fputs("branch,channel,capacity,borrowed,returned,max_held,outstanding,duplicate_returns,"
                   "pending,valid,invalid,get_errors,missing,discontinuities,wraps,timestamp_backsteps,"
                   "interval_min_ns,interval_max_ns,sdk_copies,snapshot_copies,output_copies,copy_bytes,"
                   "busy_drops,superseded,consumed\n", pool) >= 0;
    }
    if (ok) {
        ok = open_bridge(&bridge) && open_pipeline(&pipeline, branches, fail != NULL);
        if (ok) ok = capture(&pipeline, branches, &bridge, &preview);
        ok &= stop_preview(&preview);
        ok &= close_pipeline(&pipeline);
        pair_frames(&branches[0], &branches[1]);
        for (int i = 0; i < 2; ++i) {
            ok &= write_frames(frames, &branches[i]);
            ok &= write_samples(&branches[i]);
        }
        ok &= write_pool(pool, &branches[0], bridge.published, bridge.busy, 0, bridge.published);
        ok &= write_pool(pool, &branches[1], preview.enqueued, preview.busy, preview.superseded, preview.consumed);
        ok &= write_pipeline(&pipeline, &preview, (int)seconds);
        if (pipeline.soft_isp) {
            ok &= pipeline.vin.borrowed == pipeline.vin.returned &&
                  !pipeline.vin.duplicate_returns && pipeline.submitted == pipeline.completed;
            ok &= fflush(pipeline.vin_log) == 0;
        }
        if (preview.inject && preview.stalls != STALLS) ok = false;
        ok &= lifecycle(pipeline.events, "exit", stop_signal ? 128 + stop_signal : !ok) == 0;
    } else {
        perror("open evidence files");
    }
    if (bridge.mapping && munmap(bridge.mapping, BRIDGE_BYTES)) ok = false;
    if (bridge.fd >= 0 && close(bridge.fd)) ok = false;
    FILE *logs[] = {frames, pool, pipeline.events, preview.events, pipeline.vin_log};
    for (size_t i = 0; i < sizeof(logs) / sizeof(logs[0]); ++i)
        if (logs[i] && fclose(logs[i])) ok = false;
    for (int i = 0; i < 2; ++i) free(branches[i].frames);
    if (stop_signal) return 128 + stop_signal;
    if (!ok) return EXIT_FAILURE;
    puts("P2_COMPLETE");
    return EXIT_SUCCESS;
}
