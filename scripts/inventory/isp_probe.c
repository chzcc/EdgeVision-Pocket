/* P0 only: include the installed sample's unchanged init/teardown, substitute
 * its interactive command handler at build time. One sensor, no UART. */
#include <time.h>
#include <stdint.h>
#include <stdlib.h>
#include "p0_sample.inc"

static long long monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static const int ids[] = {0, 499, 999};
static uint8_t snapshots[3][3840*2160*3/2];

static int record_frame(hbn_vnode_handle_t node, int n, int keep) {
    hbn_vnode_image_t img = {0};
    int rc = hbn_vnode_getframe(node, 0, 3000, &img);
    if (rc) {
        fprintf(stderr, "getframe[%d]=%d\n", n, rc);
        return 1;
    }
    long long rx = monotonic_ns();
    hb_mem_graphic_buf_t *b = &img.buffer;
    int ok = b->width == 3840 && b->height == 2160 && b->plane_cnt == 2 &&
             b->stride >= b->width && b->size[0] >= (uint64_t)b->stride * b->height &&
             b->size[1] >= (uint64_t)b->stride * b->height / 2 &&
             b->virt_addr[0] && b->virt_addr[1] && b->format == MEM_PIX_FMT_NV12;
    unsigned lo=255, hi=0;
    if (ok) {
        for (int y=0; y<b->height; y+=32) {
            const uint8_t *row = b->virt_addr[0]+y*b->stride;
            for (int x=0; x<b->width; x+=32) {
                unsigned v=row[x];
                if (v < lo) lo=v;
                if (v > hi) hi=v;
            }
        }
        if (keep >= 0) {
            uint8_t *dst=snapshots[keep];
            for (int plane=0; plane<2; ++plane)
                for (int y=0; y<(b->height>>plane); y++, dst+=b->width)
                    memcpy(dst,b->virt_addr[plane]+y*b->stride,b->width);
        }
    }
    printf("P0,%d,%u,%llu,%lld,%d,%d,%d,%d,%d,%d,%llu,%llu,%u,%u,%d\n",n,
        (unsigned)img.info.frame_id,(unsigned long long)img.info.timestamps,rx,
        b->width,b->height,b->stride,b->vstride,b->format,b->plane_cnt,
        (unsigned long long)b->size[0],(unsigned long long)b->size[1],lo,hi,ok);
    rc=hbn_vnode_releaseframe(node,0,&img);
    if (rc) fprintf(stderr,"release[%d]=%d\n",n,rc);
    return rc || !ok;
}

static void handle_user_command(pipe_contex_t *pipes, int count) {
    (void)command_help;
    const char *v=getenv("P0_FRAMES");
    int frames=v ? atoi(v) : 1;
    if (count!=1 || (frames!=1 && frames!=1000)) return;
    if (frames==1000) memset(snapshots,0,sizeof(snapshots));
    for (int n=0;n<frames;++n) {
        int keep=-1;
        for (int i=0;i<3;++i)
            if (frames==1000 && n==ids[i]) keep=i;
        if (record_frame(pipes[0].isp_node_handle,n,keep)) return;
    }
    if (frames==1000) for (int i=0;i<3;++i) {
        char path[64];
        snprintf(path,sizeof(path),"sample-%04d.nv12",ids[i]);
        FILE *out=fopen(path,"wbx");
        if (!out) return;
        size_t written=fwrite(snapshots[i],1,sizeof(snapshots[i]),out);
        if (fclose(out) || written!=sizeof(snapshots[i])) return;
    }
    puts("P0_COMPLETE");
}
