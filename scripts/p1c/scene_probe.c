/* Board-local luma evidence. Reuse the installed vendor sample's ISP flow. */
#include <signal.h>
#include <stdint.h>
#include <stdlib.h>
#include <time.h>

#define main vendor_isp_main
#include "p1c_sample.inc"
#undef main

enum {
    WIDTH = 320, HEIGHT = 180, BOX = 12, READY_FRAMES = 10,
    PERIOD_NS = 100000000, MAX_WAIT_MS = 100
};

static int duration;
static int capture_ok;
static volatile sig_atomic_t interrupted;

static void stop_capture(int signum) {
    interrupted = signum;
}

static int64_t monotonic_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        perror("CLOCK_MONOTONIC");
        return -1;
    }
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static int valid_luma(const hb_mem_graphic_buf_t *buf) {
    return buf->width == WIDTH * BOX && buf->height == HEIGHT * BOX &&
           buf->format == MEM_PIX_FMT_NV12 && buf->plane_cnt == 2 &&
           buf->stride >= buf->width && buf->virt_addr[0] &&
           buf->size[0] >= (uint64_t)buf->stride * buf->height;
}

static void average_luma(const hb_mem_graphic_buf_t *buf, uint8_t *output) {
    for (int y = 0; y < HEIGHT; ++y) {
        const uint8_t *first_row = buf->virt_addr[0] + (size_t)y * BOX * buf->stride;
        for (int x = 0; x < WIDTH; ++x) {
            unsigned sum = 0;
            for (int dy = 0; dy < BOX; ++dy) {
                const uint8_t *pixel = first_row + (size_t)dy * buf->stride + x * BOX;
                for (int dx = 0; dx < BOX; ++dx) {
                    sum += pixel[dx];
                }
            }
            *output++ = (uint8_t)((sum + BOX * BOX / 2) / (BOX * BOX));
        }
    }
}

static int publish_ready(FILE *frames, FILE *csv) {
    if (fflush(frames) != 0 || fflush(csv) != 0) {
        perror("flush before ready");
        return -1;
    }
    int fd = open("ready", O_WRONLY | O_CREAT | O_EXCL, S_IRUSR | S_IWUSR);
    if (fd < 0 || close(fd) != 0) {
        perror("ready");
        return -1;
    }
    return 0;
}

static int capture(hbn_vnode_handle_t node, FILE *frames, FILE *csv) {
    if (fputs("seq,rx_ns,frame_id\n", csv) == EOF) {
        perror("scene.csv header");
        return -1;
    }
    int64_t start = monotonic_ns();
    if (start < 0) return -1;
    const int64_t deadline = start + (int64_t)duration * 1000000000LL;
    int64_t next_sample = start;
    int64_t last_sample = -1;
    uint8_t luma[WIDTH * HEIGHT];
    uint32_t last_id = 0;
    int have_last_id = 0, ready = 0;
    unsigned seq = 0, consecutive = 0, get_errors = 0, invalid = 0;
    unsigned discontinuities = 0, missed_ticks = 0;

    while (!interrupted) {
        int64_t now = monotonic_ns();
        if (now < 0) return -1;
        if (now >= deadline) break;
        int64_t remaining_ms = (deadline - now + 999999) / 1000000;
        int wait_ms = remaining_ms < MAX_WAIT_MS ? (int)remaining_ms : MAX_WAIT_MS;
        hbn_vnode_image_t image = {0};
        int rc = hbn_vnode_getframe(node, 0, wait_ms, &image);
        if (rc != 0) {
            now = monotonic_ns();
            if (now < 0) return -1;
            if (interrupted || now >= deadline) break;
            fprintf(stderr, "P1C_GETFRAME rx_ns=%lld rc=%d\n", (long long)now, rc);
            ++get_errors;
            consecutive = 0;
            /* Some errors return immediately. Avoid spinning against the driver. */
            const struct timespec backoff = {.tv_nsec = 10000000};
            nanosleep(&backoff, NULL);
            continue;
        }

        const int64_t rx = monotonic_ns();
        const uint32_t frame_id = image.info.frame_id;
        const int valid = valid_luma(&image.buffer);
        const int sample = valid && !interrupted && rx >= next_sample && rx < deadline;
        if (sample) average_luma(&image.buffer, luma);
        rc = hbn_vnode_releaseframe(node, 0, &image);
        if (rc != 0) {
            fprintf(stderr, "P1C_RELEASE frame_id=%u rc=%d\n", (unsigned)frame_id, rc);
            return -1;
        }
        if (rx < 0) return -1;
        if (rx >= deadline || interrupted) break;

        if (have_last_id && frame_id - last_id != 1u) {
            fprintf(stderr, "P1C_FRAME_GAP rx_ns=%lld prior=%u current=%u\n",
                    (long long)rx, (unsigned)last_id, (unsigned)frame_id);
            ++discontinuities;
            consecutive = 0;
        }
        last_id = frame_id;
        have_last_id = 1;
        if (!valid) {
            fprintf(stderr, "P1C_INVALID rx_ns=%lld frame_id=%u\n",
                    (long long)rx, (unsigned)frame_id);
            ++invalid;
            consecutive = 0;
        }
        if (!sample) continue;

        unsigned skipped = (unsigned)((rx - next_sample) / PERIOD_NS);
        if (skipped) {
            fprintf(stderr, "P1C_SAMPLE_GAP rx_ns=%lld missed=%u\n", (long long)rx, skipped);
            missed_ticks += skipped;
            consecutive = 0;
        }
        next_sample += (int64_t)(skipped + 1) * PERIOD_NS;
        if (fwrite(luma, 1, sizeof(luma), frames) != sizeof(luma) ||
            fprintf(csv, "%u,%lld,%u\n", seq, (long long)rx, (unsigned)frame_id) < 0) {
            perror("write scene evidence");
            return -1;
        }
        ++seq;
        last_sample = rx;
        if (!ready && ++consecutive == READY_FRAMES) {
            if (publish_ready(frames, csv) != 0) return -1;
            ready = 1;
        }
    }

    fprintf(stderr, "P1C_CAPTURE samples=%u get_errors=%u invalid=%u frame_gaps=%u missed_ticks=%u\n",
            seq, get_errors, invalid, discontinuities, missed_ticks);
    if (interrupted || !ready || deadline - last_sample > 2 * PERIOD_NS) {
        fprintf(stderr, "P1C_INCOMPLETE signal=%d ready=%d\n", (int)interrupted, ready);
        return -1;
    }
    return 0;
}

static void handle_user_command(pipe_contex_t *pipes, int count) {
    (void)command_help;
    if (count != 1 || pipes[0].csi_config.index != 0) {
        fputs("P1C requires one camera on CSI0\n", stderr);
        return;
    }
    FILE *frames = fopen("scene.y8", "wbx");
    if (!frames) {
        perror("scene.y8");
        return;
    }
    FILE *csv = fopen("scene.csv", "wx");
    if (!csv) perror("scene.csv");
    int rc = csv ? capture(pipes[0].isp_node_handle, frames, csv) : -1;
    if (fclose(frames) != 0) {
        perror("close scene.y8");
        rc = -1;
    }
    if (csv && fclose(csv) != 0) {
        perror("close scene.csv");
        rc = -1;
    }
    capture_ok = rc == 0;
}

int main(int argc, char **argv) {
    const char *seconds = getenv("P1C_SECONDS");
    if (!seconds) seconds = "30";
    char *end;
    long value = strtol(seconds, &end, 10);
    if (argc != 3 || strcmp(argv[1], "-s") != 0 || strcmp(argv[2], "11") != 0 ||
        end == seconds || *end != '\0' || value < 5 || value > 90) {
        fputs("usage: P1C_SECONDS=5..90 ./scene_probe -s 11\n", stderr);
        return EXIT_FAILURE;
    }
    duration = (int)value;
    umask(S_IRWXG | S_IRWXO);
    struct sigaction action = {.sa_handler = stop_capture};
    if (sigemptyset(&action.sa_mask) != 0 || sigaction(SIGINT, &action, NULL) != 0 ||
        sigaction(SIGTERM, &action, NULL) != 0) {
        perror("install signal handler");
        return EXIT_FAILURE;
    }
    if (vendor_isp_main(argc, argv) != 0 || !capture_ok || interrupted) {
        return EXIT_FAILURE;
    }
    if (puts("P1C_COMPLETE") == EOF || fflush(stdout) != 0) return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
