#!/usr/bin/env python3
"""Render registration and prewarm replay against the real cache and both build paths."""
from pathlib import Path
import subprocess
import tempfile


DRIVER = Path(__file__).resolve().parents[1] / "userland-driver"


def section(text, start, end):
    offset = text.index(start)
    return text[offset:text.index(end, offset + len(start))]


HARNESS = r'''
#import <Foundation/Foundation.h>
#include <assert.h>
#include <dispatch/dispatch.h>
#include <mach/mach_time.h>
#include <pthread.h>
#include "annibalemetal_prewarm_policy.h"

__LINKED__
#define RW_LINKED_MAX 16
struct rwa_device { int id; } first, other;
struct rwa_render { int id; } products[64];
struct rwa_render_info { unsigned slots; };
struct rwa_render_shape { unsigned id; } shape;
@interface AnnibaleMetalDevice : NSObject @end
static volatile unsigned commit_in_flight;
static dispatch_semaphore_t waiting;
static unsigned builds, destroys, sentinel_writes, publishes;
static bool threw, refused, finish_before_claim, stop_before_build, bad_sentinel, nested;
static void rw_print(const char *fmt, ...) { (void)fmt; }
static void destroy(struct rwa_render *render) { assert(render); destroys++; }
static struct rwa_render *create(struct rwa_device *, ...);
static struct {
    struct rwa_render *(*render_create)(struct rwa_device *, ...);
    struct rwa_render *(*render_create_linked)(struct rwa_device *, ...);
    void (*render_destroy)(struct rwa_render *);
} mesa = { create, NULL, destroy };
static int observe_wait(pthread_cond_t *cv, pthread_mutex_t *lock) {
    dispatch_semaphore_signal(waiting);
    return pthread_cond_wait(cv, lock);
}
#define pthread_cond_wait observe_wait
__CACHE__
#undef pthread_cond_wait

static void stop_replay(void);
/* Publish a competing result between the cache miss and the build registration. */
static bool enter(struct rw_pipe_inflight *owner, struct rwa_device *device,
                  const unsigned char key[32], bool wait) {
    if (finish_before_claim) {
        finish_before_claim = false;
        struct rw_pipe_inflight front;
        assert(rw_pipe_inflight_enter(&front, device, key, false));
        struct rwa_render *published = &products[63 - publishes++];
        rw_pipe_keep(device, key, published, &(struct rwa_render_info){0});
        rw_pipe_release(published);
        rw_pipe_inflight_leave(&front);
    }
    bool result = rw_pipe_inflight_enter(owner, device, key, wait);
    if (stop_before_build)
        stop_replay();
    return result;
}
#define rw_pipe_inflight_enter enter
#define rw_prewarm_sentinel_write(...) (++sentinel_writes, !bad_sentinel && rw_prewarm_sentinel_write(__VA_ARGS__))
#define pthread_set_qos_class_self_np(...) ((void)0)
#include "annibalemetal_prewarm.inc"

static void stop_replay(void) {
    __atomic_store_n(&rw_prewarm_stopping, 1, __ATOMIC_RELEASE);
}

static struct rwa_render *request(void) {
    struct rwa_device *_mesa = &first;
    unsigned char key[CC_SHA256_DIGEST_LENGTH];
    struct rwa_render_info info = {0};
    char why[256];
    NSData *vertex_air = nil, *fragment_air = nil;
    id fragment = nil;
    const char *vertex_name = "v", *fragment_name = NULL;
    const struct rwa_linked_function *linked = NULL;
    unsigned num_linked = 0;
    struct rwa_render *render;
    rw_pipe_key(key, vertex_air, vertex_name, fragment_air, NULL, &shape, linked, num_linked);
__REQUEST__
    return render;
}

static struct rwa_render *create(struct rwa_device *dev, ...) {
    assert(++builds < 64);
    struct rwa_render *render = &products[builds];
    if (threw)
        @throw [NSException exceptionWithName:@"compiler" reason:nil userInfo:nil];
    if (nested) {
        nested = false;
        struct rw_pipe_inflight *outer = rw_inflights;
        assert(outer && outer->device == dev);
        struct rwa_render *inner = request();
        assert(inner && inner != render && rw_inflights == outer);
        rw_pipe_release(inner);
    }
    return refused ? NULL : render;
}

static void test_owner(void) {
    const unsigned char key[32] = {11}, key2[32] = {12};
    struct rw_pipe_inflight a, b, c, d;
    assert(rw_pipe_inflight_enter(&a, &first, key, false));
    assert(!rw_pipe_inflight_enter(&b, &first, key, false));
    assert(rw_pipe_inflight_enter(&c, &other, key, false));
    assert(rw_pipe_inflight_enter(&d, &first, key2, false));
    rw_pipe_inflight_leave(&c);
    assert(rw_inflights == &d && d.next == &a && !a.next);
    rw_pipe_inflight_leave(&a);
    rw_pipe_inflight_leave(&d);
    assert(!rw_inflights);
}

static void test_client(void) {
    shape.id++;
    finish_before_claim = true;
    struct rwa_render *r = request();
    assert(r == &products[63] && !builds && !rw_inflights);
    rw_pipe_release(r);
    shape.id++;
    nested = true;
    r = request();
    assert(!rw_inflights && !rw_prewarm_fg_busy() && builds == 2);
    rw_pipe_release(r);
    assert(destroys == 1);
    shape.id++;
    refused = true;
    assert(!request() && !rw_inflights && !rw_prewarm_fg_busy());
    refused = false;
    threw = true;
    @try { request(); abort(); }
    @catch (NSException *error) { assert([error.name isEqualToString:@"compiler"]); }
    assert(!rw_inflights && !rw_prewarm_fg_busy());
    threw = false;
}

static void *replay(void *arg) {
    @autoreleasepool {
        struct rw_prewarm_job *job = calloc(1, sizeof(*job));
        assert(job);
        job->device = arg;
        return rw_prewarm_thread(job);
    }
}

static void test_replay(const char *root) {
    assert(!setenv("ANNIBALE_PREWARM_DIR", root, 1));
    unsigned char key[CC_SHA256_DIGEST_LENGTH];
    shape.id++;
    rw_pipe_key_bytes(key, NULL, 0, "v", NULL, 0, NULL, &shape, NULL, 0);
    assert(rw_prewarm_entry_write(root, getprogname(), key, NULL, 0, "v", NULL, 0,
        NULL, &shape, sizeof(shape), NULL, 0));
    unsigned before = builds;
    struct rw_pipe_inflight owner;
    assert(rw_pipe_inflight_enter(&owner, &first, key, false));
    pthread_t thread;
    assert(!pthread_create(&thread, NULL, replay, &first));
    assert(!dispatch_semaphore_wait(waiting, dispatch_time(DISPATCH_TIME_NOW, 5*NSEC_PER_SEC)));
    rw_pipe_inflight_leave(&owner);
    assert(!pthread_join(thread, NULL));
    assert(!rw_inflights && builds == before && !sentinel_writes);
    stop_before_build = true;
    replay(&first);
    assert(!rw_inflights && builds == before && !sentinel_writes);
    stop_before_build = false;
    __atomic_store_n(&rw_prewarm_stopping, 0, __ATOMIC_RELEASE);
    bad_sentinel = true;
    replay(&first);
    assert(!rw_inflights && builds == before && sentinel_writes == 1);
    bad_sentinel = false;
    finish_before_claim = true;
    replay(&first);
    assert(!rw_inflights && builds == before && sentinel_writes == 1);
    replay(&first);
    assert(builds == before && !rw_inflights);
    refused = true;
    replay(&other);
    assert(!rw_inflights && builds == before + 1 && sentinel_writes == 2);
    refused = false;
    replay(&other);
    assert(!rw_inflights && !rw_prewarm_in_compile && builds == before + 2 && sentinel_writes == 3);
    assert(rw_pipe_present(&other, key));
}

int main(int argc, char **argv) {
    assert(argc == 3);
    @autoreleasepool {
        assert(!setenv("ANNIBALE_PREWARM_DIR", argv[1], 1));
        waiting = dispatch_semaphore_create(0);
        test_owner();
        test_client();
        test_replay(argv[2]);
        dispatch_release(waiting);
        puts("PASS pipeline ownership, foreground overlap, wakeup, early exits, and replay");
    }
    return 0;
}
'''


def source():
    cache = (DRIVER / "annibalemetal_pipecache.inc").read_text()
    device = (DRIVER / "annibalemetal_device.inc").read_text()
    linked = (DRIVER / "air_metal_copy.h").read_text()
    return (HARNESS.replace("__LINKED__", section(linked, "struct rwa_stitch_node {", "/* GraphSPI"))
            .replace("__CACHE__", cache[:cache.index("/*\n * Compute pipeline cache.")])
            .replace("__REQUEST__", section(device, "\trender = rw_pipe_find(_mesa, key, &info);",
                                            "\trw_linked_free(linked_scratch);")))


def main():
    with tempfile.TemporaryDirectory(prefix="prewarm-build-") as directory:
        scratch = Path(directory)
        harness = scratch / "contracts.m"
        harness.write_text(source())
        for san in ("address,undefined", "thread"):
            exe = scratch / "contracts"
            subprocess.run(["xcrun", "--sdk", "macosx", "clang", "-O2", "-Wall", "-Werror", "-fno-objc-arc",
                            "-Wno-unused-function", "-fno-sanitize-recover=all", "-fsanitize=" + san,
                            "-framework", "Foundation", "-I", str(DRIVER), str(harness), "-o", str(exe)], check=True)
            subprocess.run([str(exe), str(scratch / (san + "-client")), str(scratch / (san + "-replay"))],
                           check=True, timeout=15)


if __name__ == "__main__":
    main()
