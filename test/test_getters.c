// Read-only model, part, param, pose, and motion getter tests.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "n25d.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS %s\n", msg); else { printf("FAIL %s\n", msg); fails++; } } while (0)

static void check_name(char* actual, int32_t actual_len, const char* expected, int32_t expected_len, const char* msg)
{
	CHECK(actual != NULL && actual_len == expected_len &&
		memcmp(actual, expected, (size_t)expected_len) == 0, msg);
}

// Each independent name assertion resets name_len to a distinct sentinel so a
// getter that leaves the out param untouched cannot pass spuriously.
#define RESET_NAME_LEN() (name_len = 123)

int main(void)
{
	// Empty models have zero counts and no names; bad ids use failure sentinels.
	{
		n25dModel* m = n25dModelNew(10, 10);
		CHECK(m != NULL, "empty: model created");
		CHECK(n25dModelGetPartCount(m) == 0 && n25dModelGetParamCount(m) == 0 &&
			n25dModelGetPoseCount(m) == 0 && n25dModelGetMotionCount(m) == 0,
			"empty: all counts are zero");
		int32_t name_len = 123;
		uint32_t tex = 77;
		RESET_NAME_LEN();
		CHECK(n25dModelGetName(m, &name_len) == NULL && name_len == 0,
			"empty: model name is null with zero length");
		RESET_NAME_LEN();
		CHECK(n25dModelGetParamName(m, 0, &name_len) == NULL && name_len == -1,
			"empty: bad param id returns null and -1 length");
		RESET_NAME_LEN();
		CHECK(n25dModelGetPoseName(m, 0, &name_len) == NULL && name_len == -1,
			"empty: bad pose id returns null and -1 length");
		RESET_NAME_LEN();
		CHECK(n25dModelGetMotionName(m, 0, &name_len) == NULL && name_len == -1,
			"empty: bad motion id returns null and -1 length");
		CHECK(n25dPartGetTextureID(m, 0, &tex) == -1 && tex == 77,
			"empty: bad part id returns -1, out untouched");
		n25dModelFree(m);
	}

	// Names are copied by length; embedded NUL bytes remain data.
	{
		n25dModel* m = n25dModelNew(10, 10);
		char model_name[11] = {'V','i','e','w','e','r','M','o','d','e','l'};
		char param0_name[12] = {'N','P','A','R','A','M','_','M','O','U','T','H'};
		char param1_name[8] = {'N','P','A','R','A','M','\0','X'}; // embedded NUL is data
		char pose_name[11] = {'N','P','O','S','E','_','H','A','\0','P','Y'};
		char motion_name[12] = {'N','M','O','T','I','O','N','_','T','A','\0','K'};
		n25dModelSetName(m, model_name, 11);
		int32_t part0 = n25dPartNew(m, n25dTexture_id(7), 0, 0, 10, 10);
		int32_t part1 = n25dPartNew(m, n25dTexture_id(99), 1, 1, 5, 5);
		int32_t param0 = n25dModelParamNew(m, param0_name, 12, 0.25f, -2.0f, 4.0f);
		int32_t param1 = n25dModelParamNew(m, param1_name, 8, 0.75f, 0.0f, 1.0f);
		int32_t pose = n25dModelPoseNew(m, pose_name, 11);
		int32_t motion = n25dModelMotionNew(m, motion_name, 12);
		CHECK(part0 == 0 && part1 == 1 && param0 == 0 && param1 == 1 && pose == 0 && motion == 0,
			"populated: fixture ids");

		int32_t name_len = -1;
		char* actual_name;
		RESET_NAME_LEN();
		actual_name = n25dModelGetName(m, &name_len);
		check_name(actual_name, name_len, model_name, 11, "model name: bytes and length");
		RESET_NAME_LEN();
		actual_name = n25dModelGetParamName(m, param0, &name_len);
		check_name(actual_name, name_len, param0_name, 12, "param0 name: bytes and length");
		RESET_NAME_LEN();
		actual_name = n25dModelGetParamName(m, param1, &name_len);
		check_name(actual_name, name_len, param1_name, 8, "param1 name: bytes and length");
		RESET_NAME_LEN();
		actual_name = n25dModelGetPoseName(m, pose, &name_len);
		check_name(actual_name, name_len, pose_name, 11, "pose name: bytes and length");
		RESET_NAME_LEN();
		actual_name = n25dModelGetMotionName(m, motion, &name_len);
		check_name(actual_name, name_len, motion_name, 12, "motion name: bytes and length");

		CHECK(n25dModelGetPartCount(m) == 2 && n25dModelGetParamCount(m) == 2 &&
			n25dModelGetPoseCount(m) == 1 && n25dModelGetMotionCount(m) == 1,
			"counts: part, param, pose, and motion");
		uint32_t tex0 = 0, tex1 = 0;
		CHECK(n25dPartGetTextureID(m, part0, &tex0) == 0 && tex0 == 7 &&
			n25dPartGetTextureID(m, part1, &tex1) == 0 && tex1 == 99,
			"texture ids: part values");

		CHECK(n25dModelGetParamDef(m, param0) == 0.25f &&
			n25dModelGetParamMin(m, param0) == -2.0f &&
			n25dModelGetParamMax(m, param0) == 4.0f,
			"param0: def, min, and max");
		CHECK(n25dModelGetParamDef(m, param1) == 0.75f &&
			n25dModelGetParamMin(m, param1) == 0.0f &&
			n25dModelGetParamMax(m, param1) == 1.0f,
			"param1: def, min, and max");
		CHECK(n25dModelGetParamValue(m, param0) == 0.25f,
			"param value: initial live value");
		n25dModelSetParam(m, param0, 3.5f);
		CHECK(n25dModelGetParamValue(m, param0) == 3.5f,
			"param value: updates after SetParam");
		n25dModelSetParam(m, param0, 99.0f);
		CHECK(n25dModelGetParamValue(m, param0) == 4.0f,
			"param value: reads clamped live value");

		// Invalid ids are safe for every getter family.
		RESET_NAME_LEN();
		CHECK(n25dModelGetParamName(m, -1, &name_len) == NULL && name_len == -1,
			"invalid param name id -1");
		RESET_NAME_LEN();
		CHECK(n25dModelGetParamName(m, 2, &name_len) == NULL && name_len == -1,
			"invalid param name id 2");
		CHECK(n25dModelGetParamDef(m, 99) == 0.0f &&
			n25dModelGetParamMin(m, -1) == 0.0f &&
			n25dModelGetParamMax(m, 99) == 0.0f &&
			n25dModelGetParamValue(m, -1) == 0.0f,
			"invalid param value ids");
		RESET_NAME_LEN();
		CHECK(n25dModelGetPoseName(m, -1, &name_len) == NULL && name_len == -1,
			"invalid pose name id -1");
		RESET_NAME_LEN();
		CHECK(n25dModelGetPoseName(m, 1, &name_len) == NULL && name_len == -1,
			"invalid pose name id 1");
		RESET_NAME_LEN();
		CHECK(n25dModelGetMotionName(m, -1, &name_len) == NULL && name_len == -1,
			"invalid motion name id -1");
		RESET_NAME_LEN();
		CHECK(n25dModelGetMotionName(m, 1, &name_len) == NULL && name_len == -1,
			"invalid motion name id 1");
		uint32_t tex = 77;
		CHECK(n25dPartGetTextureID(m, -1, &tex) == -1 && tex == 77,
			"invalid part texture id -1");
		CHECK(n25dPartGetTextureID(m, 2, &tex) == -1 && tex == 77,
			"invalid part texture id 2");

		// NULL models fail without dereferencing.
		CHECK(n25dModelGetPartCount(NULL) == -1 && n25dModelGetParamCount(NULL) == -1 &&
			n25dModelGetPoseCount(NULL) == -1 && n25dModelGetMotionCount(NULL) == -1,
			"NULL model: counts");
		RESET_NAME_LEN();
		CHECK(n25dModelGetName(NULL, &name_len) == NULL && name_len == -1,
			"NULL model: model name");
		RESET_NAME_LEN();
		CHECK(n25dModelGetParamName(NULL, 0, &name_len) == NULL && name_len == -1,
			"NULL model: param name");
		RESET_NAME_LEN();
		CHECK(n25dModelGetPoseName(NULL, 0, &name_len) == NULL && name_len == -1,
			"NULL model: pose name");
		RESET_NAME_LEN();
		CHECK(n25dModelGetMotionName(NULL, 0, &name_len) == NULL && name_len == -1,
			"NULL model: motion name");
		CHECK(n25dModelGetParamDef(NULL, 0) == 0.0f &&
			n25dModelGetParamMin(NULL, 0) == 0.0f &&
			n25dModelGetParamMax(NULL, 0) == 0.0f &&
			n25dModelGetParamValue(NULL, 0) == 0.0f,
			"NULL model: param values");
		tex = 77;
		CHECK(n25dPartGetTextureID(NULL, 0, &tex) == -1 && tex == 77,
			"NULL model: part texture");
		n25dModelFree(m);
	}

	// Valid unnamed entries return NULL with zero length, not an invalid-id error.
	{
		n25dModel* m = n25dModelNew(10, 10);
		int32_t param = n25dModelParamNew(m, NULL, 0, 0.0f, -1.0f, 1.0f);
		int32_t pose = n25dModelPoseNew(m, NULL, 0);
		int32_t motion = n25dModelMotionNew(m, NULL, 0);
		int32_t name_len = -1;
		CHECK(param == 0 && pose == 0 && motion == 0, "unnamed: entries created");
		RESET_NAME_LEN();
		CHECK(n25dModelGetParamName(m, param, &name_len) == NULL && name_len == 0,
			"unnamed: param name");
		RESET_NAME_LEN();
		CHECK(n25dModelGetPoseName(m, pose, &name_len) == NULL && name_len == 0,
			"unnamed: pose name");
		RESET_NAME_LEN();
		CHECK(n25dModelGetMotionName(m, motion, &name_len) == NULL && name_len == 0,
			"unnamed: motion name");
		n25dModelFree(m);
	}

	// Full uint32 texture ids round-trip, including the high bit.
	{
		n25dModel* m = n25dModelNew(10, 10);
		int32_t p0 = n25dPartNew(m, n25dTexture_id(0xffffffffu), 0, 0, 1, 1);
		int32_t p1 = n25dPartNew(m, n25dTexture_id(0x80000000u), 0, 0, 1, 1);
		uint32_t t0 = 0, t1 = 0;
		CHECK(p0 == 0 && p1 == 1, "high-bit texture: parts created");
		CHECK(n25dPartGetTextureID(m, p0, &t0) == 0 && t0 == 0xffffffffu &&
			n25dPartGetTextureID(m, p1, &t1) == 0 && t1 == 0x80000000u,
			"high-bit texture: full uint32 ids preserved");
		n25dModelFree(m);
	}

	printf(fails ? "RESULT: %d FAILURES\n" : "RESULT: ALL PASS\n", fails);
	return fails ? 1 : 0;
}
