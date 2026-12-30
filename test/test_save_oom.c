#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "n25d.h"
#include "n25dfile.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS %s\n", msg); else { printf("FAIL %s\n", msg); fails++; } } while (0)

static int malloc_calls = 0;
static int fail_malloc_at = -1;
static int realloc_calls = 0;
static int fail_realloc_at = -1;

void* __real_malloc(size_t size);
void* __wrap_malloc(size_t size)
{
	int call = malloc_calls++;
	if (call == fail_malloc_at)
		return NULL;
	return __real_malloc(size);
}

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

	{
		n25dModel* motion = n25dModelNew(10, 10);
		int32_t param = n25dModelParamNew(motion, "NPARAM_OOM", 10, 0.0f, -1.0f, 1.0f);
		int32_t mo = n25dModelMotionNew(motion, "NMOTION_OOM", 11);
		int32_t i, ok = 1;
		n25dMotionCurve* curves;
		n25dMotionKey* keys;
		n25dMotion* motions;
		CHECK(param == 0 && mo == 0, "oom: motion fixture created");
		if (param < 0 || mo < 0)
		{
			n25dModelFree(motion);
			return 1;
		}

		malloc_calls = 0;
		fail_malloc_at = 0;
		CHECK(n25dModelMotionAddCurve(motion, mo, param) == -1,
			"oom: initial curve allocation failure returned");
		fail_malloc_at = -1;
		CHECK(motion->nMotion[mo].curves == NULL && motion->nMotion[mo].curveCMAX == 0,
			"oom: failed initial allocation leaves capacity unchanged");
		CHECK(n25dModelMotionAddCurve(motion, mo, param) == 0,
			"oom: initial curve allocation retries");
		for (i = 1; i < MAX_ALLOC_N25D_MOTION_CURVES; i++)
			if (n25dModelMotionAddCurve(motion, mo, param) != i)
				ok = 0;
		CHECK(ok, "oom: curve capacity filled");
		CHECK(n25dModelMotionCurveAddKey(motion, mo, 0, 0.0f, 0.0f) == 0,
			"oom: first curve key added");
		curves = motion->nMotion[mo].curves;

		realloc_calls = 0;
		fail_realloc_at = 0;
		CHECK(n25dModelMotionAddCurve(motion, mo, param) == -1,
			"oom: curve growth failure returned");
		fail_realloc_at = -1;
		CHECK(motion->nMotion[mo].curves == curves && motion->nMotion[mo].curveC == MAX_ALLOC_N25D_MOTION_CURVES &&
			motion->nMotion[mo].curves[0].keyC == 1,
			"oom: failed curve growth preserves the old array");
		CHECK(n25dModelMotionAddCurve(motion, mo, param) == MAX_ALLOC_N25D_MOTION_CURVES,
			"oom: curve growth retries");
		curves = motion->nMotion[mo].curves;

		for (i = 1; i < MAX_ALLOC_N25D_MOTION_KEYS; i++)
			if (n25dModelMotionCurveAddKey(motion, mo, 0, (float)i, (float)i) != 0)
				ok = 0;
		CHECK(ok && motion->nMotion[mo].curves[0].keyC == MAX_ALLOC_N25D_MOTION_KEYS,
			"oom: key capacity filled");
		keys = motion->nMotion[mo].curves[0].keys;
		realloc_calls = 0;
		fail_realloc_at = 0;
		CHECK(n25dModelMotionCurveAddKey(motion, mo, 0, (float)MAX_ALLOC_N25D_MOTION_KEYS,
			(float)MAX_ALLOC_N25D_MOTION_KEYS) == -1, "oom: key growth failure returned");
		fail_realloc_at = -1;
		CHECK(motion->nMotion[mo].curves[0].keys == keys &&
			motion->nMotion[mo].curves[0].keyC == MAX_ALLOC_N25D_MOTION_KEYS &&
			keys[MAX_ALLOC_N25D_MOTION_KEYS - 1].time == (float)(MAX_ALLOC_N25D_MOTION_KEYS - 1),
			"oom: failed key growth preserves the old array");
		CHECK(n25dModelMotionCurveAddKey(motion, mo, 0, (float)MAX_ALLOC_N25D_MOTION_KEYS,
			(float)MAX_ALLOC_N25D_MOTION_KEYS) == 0, "oom: key growth retries");

		ok = 1;
		for (i = 1; i < MAX_ALLOC_N25D_MOTIONS; i++)
			if (n25dModelMotionNew(motion, "NMOTION_OOM", 11) != i)
				ok = 0;
		CHECK(ok && motion->nMotionC == MAX_ALLOC_N25D_MOTIONS &&
			motion->nMotionCMAX == MAX_ALLOC_N25D_MOTIONS,
			"oom: motion capacity filled");
		motions = motion->nMotion;
		realloc_calls = 0;
		fail_realloc_at = 0;
		CHECK(n25dModelMotionNew(motion, "NMOTION_GROW", 12) == -1,
			"oom: motion growth failure returned");
		fail_realloc_at = -1;
		CHECK(motion->nMotion != NULL && motion->nMotion == motions &&
			motion->nMotionC == MAX_ALLOC_N25D_MOTIONS &&
			motion->nMotionCMAX == MAX_ALLOC_N25D_MOTIONS &&
			n25dModelGetMotionID(motion, "NMOTION_OOM", 11) == 0 &&
			motion->nMotion[0].curves == curves &&
			motion->nMotion[0].curves[0].keyC == MAX_ALLOC_N25D_MOTION_KEYS + 1,
			"oom: failed motion growth preserves old array and motions");
		if (motion->nMotion == motions)
			CHECK(n25dModelMotionNew(motion, "NMOTION_GROW", 12) == MAX_ALLOC_N25D_MOTIONS,
				"oom: motion growth retries");
		n25dModelFree(motion);
	}

	{
		n25dModel* pwl = n25dModelNew(1.0f, 1.0f);
		int32_t part = n25dPartNew(pwl, n25dTexture_id(1), 0.0f, 0.0f, 1.0f, 1.0f);
		int32_t param = n25dModelParamNew(pwl, "NPARAM_PWL_OOM", 14, 0.0f, 0.0f, 1.0f);
		float values[2] = { 0.0f, 1.0f };
		float x[12] = { 0.0f }, y[12] = { 0.0f };
		CHECK(part == 0 && param == 0, "oom: PWL fixture created");
		realloc_calls = 0;
		fail_realloc_at = 0;
		CHECK(n25dPartSetParamVertexPosPwl(pwl, part, param, values, 2, x, y) == -1,
			"oom: PWL pointer growth failure returned");
		fail_realloc_at = -1;
		CHECK(n25dPartGetParamVertexPosPwlKeyCount(pwl, part, param) == -1,
			"oom: failed PWL growth leaves no track");
		CHECK(n25dPartSetParamVertexPosPwl(pwl, part, param, values, 2, x, y) == 0,
			"oom: PWL track retry succeeds");
		malloc_calls = 0;
		fail_malloc_at = 0;
		CHECK(n25dPartSetParamVertexPosPwl(pwl, part, param, values, 2, x, y) == -1,
			"oom: PWL replacement allocation failure returned");
		fail_malloc_at = -1;
		CHECK(n25dPartGetParamVertexPosPwlKeyCount(pwl, part, param) == 2,
			"oom: failed PWL replacement preserves old track");
		n25dModelFree(pwl);
	}

	{
		// The next 15360-element growth is exactly INT32_MAX + 1. The old
		// implementation overflows before realloc and then rolls back with
		// another signed overflow; the checked helper must not call realloc.
		int32_t capacity = INT32_MAX - (int32_t)MAX_BUFFER + 1;
		int32_t oldCapacity = capacity;
		unsigned char* old = (unsigned char*)malloc(1);
		void* grown;
		CHECK(old != NULL, "oom: boundary fixture allocated");
		if (old != NULL)
		{
			old[0] = 0x5a;
			realloc_calls = 0;
			fail_realloc_at = 0;
			grown = n25dMemoryDynHelper(old, sizeof(*old), &capacity, MAX_BUFFER);
			fail_realloc_at = -1;
			CHECK(grown == NULL && capacity == oldCapacity && realloc_calls == 0 &&
				old[0] == 0x5a,
				"oom: near-INT32_MAX growth fails before realloc and preserves state");
			free(old);
		}
	}

	{
		// 2 * (SIZE_MAX / 2 + 1) wraps to zero in size_t. Reject the
		// byte-size overflow instead of allocating a zero-sized block.
		int32_t capacity = 0;
		int oldMallocCalls = malloc_calls;
		void* result;
		fail_malloc_at = -1;
		result = n25dMemoryDynHelper(NULL, SIZE_MAX / 2 + 1, &capacity, 2);
		CHECK(result == NULL && capacity == 0 && malloc_calls == oldMallocCalls,
			"oom: helper rejects byte-size overflow before malloc");
		free(result);
	}

	if (fails == 0)
	{
		printf("RESULT: ALL PASS\n");
		return 0;
	}
	printf("RESULT: %d FAILED\n", fails);
	return 1;
}
