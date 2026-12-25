#include <stdio.h>
#include <stdlib.h>
#include "n25d.h"
#include "n25dfile.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS %s\n", msg); else { printf("FAIL %s\n", msg); fails++; } } while (0)

static int realloc_calls = 0;
static int fail_realloc_at = -1;

void* __real_realloc(void* ptr, size_t size);
void* __wrap_realloc(void* ptr, size_t size)
{
	int call = realloc_calls++;
	if (call == fail_realloc_at)
		return NULL;
	return __real_realloc(ptr, size);
}

int main(void)
{
	n25dModel* m = n25dModelNew(10, 10);
	n25dPartNew(m, n25dTexture_id(1), 0, 0, 10, 10);
	n25dMeshReallocateMemory(&m->nPart[0].n25dMeshOrigin, 2000);
	n25dMeshReallocateMemory(&m->nPart[0].n25dMeshTransform, 2000);
	m->nPart[0].pointcount = 2000;

	realloc_calls = 0;
	fail_realloc_at = -1;
	int32_t len = 0;
	int8_t* buf = n25dSaveToMemory(m, &len);
	CHECK(buf != NULL && len > MAX_BUFFER && realloc_calls >= 2,
		"oom: wrapped realloc forwards normal grows");
	free(buf);

	realloc_calls = 0;
	fail_realloc_at = 1;
	len = 12345;
	buf = n25dSaveToMemory(m, &len);
	fail_realloc_at = -1;
	CHECK(buf == NULL && len == 0, "oom: grow failure returns NULL and zero length");
	CHECK(realloc_calls >= 2, "oom: failure injected on a later grow");
	n25dModelFree(m);
	CHECK(1, "oom: model free after failed save");

	if (fails == 0)
	{
		printf("RESULT: ALL PASS\n");
		return 0;
	}
	printf("RESULT: %d FAILED\n", fails);
	return 1;
}
