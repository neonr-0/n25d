// Near-INT32_MAX loader bounds regression.
#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "n25d.h"
#include "n25dfile.h"

#if defined(__unix__) || defined(__APPLE__)
#include <sys/mman.h>
#include <unistd.h>
#define N25D_TEST_HAS_MMAP 1
#else
#define N25D_TEST_HAS_MMAP 0
#endif

static void put32_at(int8_t* data, int64_t offset, uint32_t value)
{
    data[offset + 0] = (int8_t)(value & 0xffu);
    data[offset + 1] = (int8_t)((value >> 8) & 0xffu);
    data[offset + 2] = (int8_t)((value >> 16) & 0xffu);
    data[offset + 3] = (int8_t)((value >> 24) & 0xffu);
}

static int skip_test(const char* reason)
{
    printf("SKIP near-INT32_MAX truncated stream: %s\n", reason);
    return 0;
}

int main(void)
{
#if !N25D_TEST_HAS_MMAP
    return skip_test("POSIX mmap is unavailable on this platform");
#else
    long page_size = sysconf(_SC_PAGESIZE);
    size_t mapped_data_len;
    size_t mapping_len;
    int8_t* data;
    int64_t at;
    int64_t target;
    int64_t final_bytes;
    n25dModel* model;

    if (page_size <= 0)
        return skip_test("sysconf(_SC_PAGESIZE) failed");
    /* One extra mapped byte plus a guard page makes the old wrapped read
     * cross into PROT_NONE instead of being hidden by page rounding. */
    mapped_data_len = (size_t)INT32_MAX + 1u; // 2 GiB
    if (mapped_data_len > SIZE_MAX - (size_t)page_size)
        return skip_test("2 GiB mapping does not fit in size_t");
    mapping_len = mapped_data_len + (size_t)page_size;
    data = (int8_t*)mmap(NULL, mapping_len, PROT_READ | PROT_WRITE,
        MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (data == MAP_FAILED)
    {
        char reason[160];
        snprintf(reason, sizeof(reason), "mmap(2 GiB + guard page) failed: %s",
            strerror(errno));
        return skip_test(reason);
    }
    if (mprotect(data + mapped_data_len, (size_t)page_size, PROT_NONE) != 0)
    {
        char reason[160];
        snprintf(reason, sizeof(reason), "mprotect(guard page) failed: %s",
            strerror(errno));
        munmap(data, mapping_len);
        return skip_test(reason);
    }

    /* The anonymous mapping is zero-filled, so the large name payloads need
     * no memset. Each block is ModelName + name_len + 8192 zero bytes. */
    put32_at(data, 0, (uint32_t)n25dSignature);
    put32_at(data, 4, 2); // file version
    put32_at(data, 8, 0); // part count
    put32_at(data, 12, 0); // parameter count
    put32_at(data, 16, 0); // pose count
    put32_at(data, 20, (uint32_t)n25FileT_Begin);

    /* Land exactly two bytes before INT32_MAX with no EOF marker. The old
     * signed dataLen + 4 expression wraps here and performs a four-byte read
     * at INT32_MAX - 2; the wide check exits before that read. */
    target = (int64_t)INT32_MAX - 2;
    at = (int64_t)sizeof(n25dFileHeader) + 4;
    while (at + 8 + (int64_t)MAX_MODEL_NAME <= target)
    {
        put32_at(data, at, (uint32_t)n25FileT_ModelName);
        put32_at(data, at + 4, (uint32_t)MAX_MODEL_NAME);
        at += 8 + (int64_t)MAX_MODEL_NAME;
    }
    final_bytes = target - at;
    if (final_bytes < 8 || final_bytes - 8 > (int64_t)MAX_MODEL_NAME)
    {
        printf("FAIL near-INT32_MAX fixture: final block size=%lld\n",
            (long long)final_bytes);
        munmap(data, mapping_len);
        return 1;
    }
    put32_at(data, at, (uint32_t)n25FileT_ModelName);
    put32_at(data, at + 4, (uint32_t)(final_bytes - 8));
    at = target;

    model = n25dLoadFromMemory(data, INT32_MAX);
    if (model != NULL)
    {
        printf("FAIL near-INT32_MAX truncated stream: got a model at offset=%lld\n",
            (long long)at);
        n25dModelFree(model);
        munmap(data, mapping_len);
        return 1;
    }
    printf("PASS near-INT32_MAX truncated stream: offset=%lld, NULL\n",
        (long long)at);
    munmap(data, mapping_len);
    return 0;
#endif
}
