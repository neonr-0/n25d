#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "n25d.h"
#include "n25dfile.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS %s\n", msg); else { printf("FAIL %s\n", msg); fails++; } } while (0)

static int nearf(float a, float b)
{
	return fabsf(a - b) < 1e-5f;
}

static int32_t put32(int8_t* p, int32_t off, int32_t val)
{
	p[off] = (int8_t)(val & 0xFF);
	p[off + 1] = (int8_t)((val >> 8) & 0xFF);
	p[off + 2] = (int8_t)((val >> 16) & 0xFF);
	p[off + 3] = (int8_t)((val >> 24) & 0xFF);
	return off + 4;
}

static int32_t putf32(int8_t* p, int32_t off, float val)
{
	union { float f; unsigned int u; } v;
	v.f = val;
	p[off] = (int8_t)(v.u & 0xFF);
	p[off + 1] = (int8_t)((v.u >> 8) & 0xFF);
	p[off + 2] = (int8_t)((v.u >> 16) & 0xFF);
	p[off + 3] = (int8_t)((v.u >> 24) & 0xFF);
	return off + 4;
}

static int32_t get32(const int8_t* p, int32_t off)
{
	uint32_t v = (uint32_t)(uint8_t)p[off] |
		((uint32_t)(uint8_t)p[off + 1] << 8) |
		((uint32_t)(uint8_t)p[off + 2] << 16) |
		((uint32_t)(uint8_t)p[off + 3] << 24);
	return (int32_t)v;
}

// One-part v2 stream. State mode 0 is the old layout without part state.
// Other modes write one state block with the supplied visibility/param id.
static int32_t write_v2_one_part(int8_t* buf, int with_state, int visible, int param_id)
{
	memset(buf, 0, 2048);
	int32_t o = 0;
	o = put32(buf, o, 0xFE0D2525);
	o = put32(buf, o, 2);
	o = put32(buf, o, 1);
	o = put32(buf, o, 0);
	o = put32(buf, o, 0);
	o = put32(buf, o, 0); // Begin
	o = put32(buf, o, 1); // ModelName
	o = put32(buf, o, 0);
	o = put32(buf, o, 4); // ModelParams
	o = put32(buf, o, 2); // ModelParts
	o = put32(buf, o, 3); // ModelPart_next
	o = put32(buf, o, 6); // part point count
	o += 40;              // draw order, rect, anchors, parent fields
	o = put32(buf, o, 6); // origin point count
	o += 20;              // mesh draw order and UV rect
	for (int v = 0; v < 6; v++)
		putf32(buf, o + v * 36 + 6 * 4, 0.25f);
	o += 6 * 9 * 4;       // six vertices with baked alpha 0.25
	o = put32(buf, o, 0); // mesh param count
	o = put32(buf, o, 0); // texture id
	o = put32(buf, o, 6);  // ModelPoses
	o = put32(buf, o, 10); // ModelMotions
	if (with_state)
	{
		o = put32(buf, o, 12); // ModelPartState
		o = put32(buf, o, 13); // ModelPartState_next
		o = put32(buf, o, 0);  // part id
		o = putf32(buf, o, 0.35f);
		o = put32(buf, o, visible);
		o = put32(buf, o, param_id);
		o = putf32(buf, o, 0.25f);
		o = putf32(buf, o, 0.1f);
	}
	o = put32(buf, o, 18); // EOF
	return o;
}

int main(void)
{
	// Defaults and invalid ids.
	{
		n25dModel* m = n25dModelNew(10, 10);
		int32_t part = n25dPartNew(m, n25dTexture_id(1), 0, 0, 10, 10);
		int32_t param = n25dModelParamNew(m, "NPARAM_ALPHA", 12, 0.0f, 0.0f, 1.0f);
		CHECK(part == 0 && param == 0, "alpha: default ids");
		CHECK(m->nPart[0].alpha_base == 1.0f && m->nPart[0].alpha_param_id == -1 &&
			m->nPart[0].alpha_scale == 0.0f && m->nPart[0].alpha_offset == 0.0f &&
			m->nPart[0].visible == 1, "alpha: defaults are opaque and visible");
		CHECK(n25dPartSetAlpha(NULL, 0, 0.5f) == -1 &&
			n25dPartSetAlpha(m, 9, 0.5f) == -1, "alpha: bad setter ids");
		CHECK(n25dPartSetAlphaParam(m, 0, 9, 1.0f, 0.0f) == -1 &&
			n25dPartSetAlphaParam(m, 0, -2, 1.0f, 0.0f) == -1, "alpha: bad binding ids");
		CHECK(n25dPartSetAlpha(m, 0, NAN) == -1 &&
			n25dPartSetAlphaParam(m, 0, param, INFINITY, 0.0f) == -1 &&
			n25dPartSetAlphaParam(m, 0, param, 1.0f, NAN) == -1, "alpha: non-finite inputs rejected");
		CHECK(n25dPartSetAlpha(m, 0, 2.0f) == 0 && m->nPart[0].alpha_base == 1.0f &&
			n25dPartSetAlpha(m, 0, -1.0f) == 0 && m->nPart[0].alpha_base == 0.0f,
			"alpha: base alpha clamps");
		CHECK(n25dPartSetVisibility(m, 9, 0) == -1 &&
			n25dPartGetVisibility(m, 9) == -1 && n25dPartGetVisibility(NULL, 0) == -1,
			"visibility: bad ids");
		n25dModelFree(m);
	}

	// Binding formula, vertex-alpha multiplication, and both clamp directions.
	{
		n25dModel* m = n25dModelNew(10, 10);
		n25dPartNew(m, n25dTexture_id(1), 0, 0, 10, 10);
		int32_t param = n25dModelParamNew(m, "NPARAM_ALPHA", 12, 0.0f, 0.0f, 1.0f);
		n25dPart* part = &m->nPart[0];
		part->n25dMeshOrigin.a[0] = 0.5f;
		part->n25dMeshOrigin.a[1] = 1.0f;
		part->n25dMeshOrigin.a[2] = -0.5f;
		part->n25dMeshOrigin.a[3] = 2.0f;
		CHECK(n25dPartSetAlpha(m, 0, 0.2f) == 0 &&
			n25dPartSetAlphaParam(m, 0, param, 0.5f, 0.5f) == 0, "alpha: set base and binding");
		n25dModelSetParam(m, param, 0.5f);
		n25dModelApplyParams(m);
		CHECK(nearf(part->n25dMeshTransform.a[0], 0.475f) &&
			nearf(part->n25dMeshTransform.a[1], 0.95f), "alpha: base + param*scale + offset");
		CHECK(part->n25dMeshTransform.a[2] == 0.0f && part->n25dMeshTransform.a[3] == 1.0f,
			"alpha: final vertex alpha clamps");
		n25dModelSetParam(m, param, 5.0f);
		n25dModelApplyParams(m);
		CHECK(m->nParam[param].param_cur == 1.0f && nearf(part->n25dMeshTransform.a[0], 0.5f) &&
			nearf(part->n25dMeshTransform.a[1], 1.0f), "alpha: upper param and opacity clamp");
		n25dModelSetParam(m, param, -5.0f);
		n25dModelApplyParams(m);
		CHECK(m->nParam[param].param_cur == 0.0f && nearf(part->n25dMeshTransform.a[0], 0.35f) &&
			nearf(part->n25dMeshTransform.a[1], 0.7f), "alpha: lower param clamp");
		CHECK(n25dPartSetAlpha(m, 0, 0.0f) == 0 &&
			n25dPartSetAlphaParam(m, 0, param, -1.0f, 0.0f) == 0, "alpha: negative scale binding");
		n25dModelSetParam(m, param, 1.0f);
		n25dModelApplyParams(m);
		CHECK(part->n25dMeshTransform.a[0] == 0.0f && part->n25dMeshTransform.a[1] == 0.0f,
			"alpha: lower opacity clamp");
		CHECK(n25dPartSetAlphaParam(m, 0, -1, 99.0f, 99.0f) == 0 &&
			n25dPartSetAlpha(m, 0, 0.3f) == 0, "alpha: disable binding");
		n25dModelApplyParams(m);
		CHECK(m->nPart[0].alpha_scale == 0.0f && m->nPart[0].alpha_offset == 0.0f &&
			nearf(m->nPart[0].n25dMeshTransform.a[0], 0.15f), "alpha: disabled binding uses base only");
		n25dModelFree(m);
	}

	// Hidden parts return no flat vertices and have zero rendered alpha.
	{
		n25dModel* m = n25dModelNew(10, 10);
		n25dPartNew(m, n25dTexture_id(1), 0, 0, 10, 10);
		n25dPartSetAlpha(m, 0, 0.5f);
		m->nPart[0].n25dMeshOrigin.a[0] = 0.8f;
		CHECK(n25dPartSetVisibility(m, 0, 0) == 0 && n25dPartGetVisibility(m, 0) == 0,
			"visibility: hide and get");
		CHECK(n25dGetTransformedVertexData(m, 0, NULL, 0) == 0,
			"visibility: hidden size query is zero");
		float data[54];
		for (int i = 0; i < 54; i++) data[i] = 123.0f;
		int32_t hidden_write = n25dGetTransformedVertexData(m, 0, data, 54);
		int untouched = 1;
		for (int i = 0; i < 54; i++)
			if (data[i] != 123.0f) untouched = 0;
		CHECK(hidden_write == 0 && untouched,
			"visibility: hidden write returns zero without output");
		int hidden_alpha_zero = 1;
		for (int i = 0; i < 6; i++)
			if (m->nPart[0].n25dMeshTransform.a[i] != 0.0f) hidden_alpha_zero = 0;
		CHECK(hidden_alpha_zero, "visibility: hidden mesh alpha is zero");
		CHECK(n25dPartSetVisibility(m, 0, 7) == 0 && n25dPartGetVisibility(m, 0) == 1,
			"visibility: nonzero shows part");
		CHECK(n25dGetTransformedVertexData(m, 0, NULL, 0) == 54 &&
			nearf(m->nPart[0].n25dMeshTransform.a[0], 0.4f), "visibility: show restores alpha");
		n25dModelFree(m);
	}

	// Old v2 layout defaults; optional state blocks load and validate.
	{
		int8_t buf[2048];
		int32_t len = write_v2_one_part(buf, 0, 0, -1);
		n25dModel* old = n25dLoadFromMemory(buf, len);
		CHECK(old != NULL && old->nPartCount == 1, "old-v2: fixture without state loads");
		CHECK(old && old->nPart[0].alpha_base == 1.0f && old->nPart[0].alpha_param_id == -1 &&
			old->nPart[0].visible == 1, "old-v2: absent state uses defaults");
		CHECK(old && old->nPart[0].n25dMeshOrigin.a[0] == 0.25f &&
			old->nPart[0].n25dMeshTransform.a[0] == 0.25f, "old-v2: nonzero baked alpha preserved");
		if (old)
		{
			n25dModelApplyParams(old);
			CHECK(old->nPart[0].n25dMeshTransform.a[0] == 0.25f,
				"old-v2: default part state preserves baked alpha");
			n25dModelFree(old);
		}
		len = write_v2_one_part(buf, 1, 0, -1);
		n25dModel* state = n25dLoadFromMemory(buf, len);
		CHECK(state && nearf(state->nPart[0].alpha_base, 0.35f) &&
			state->nPart[0].visible == 0 && n25dPartGetVisibility(state, 0) == 0,
			"state-v2: hand-crafted block loads");
		if (state) n25dModelFree(state);
		len = write_v2_one_part(buf, 1, 2, -1);
		CHECK(n25dLoadFromMemory(buf, len) == NULL, "state-v2: invalid visibility rejected");
		len = write_v2_one_part(buf, 1, 1, 0);
		CHECK(n25dLoadFromMemory(buf, len) == NULL, "state-v2: invalid param id rejected");
	}

	// Save/load preserves non-default part state and re-applies bindings.
	{
		n25dModel* m = n25dModelNew(10, 10);
		n25dPartNew(m, n25dTexture_id(1), 0, 0, 10, 10);
		n25dPartNew(m, n25dTexture_id(2), 0, 0, 10, 10);
		int32_t param = n25dModelParamNew(m, "NPARAM_ALPHA", 12, 0.0f, 0.0f, 1.0f);
		n25dPartSetAlpha(m, 0, 0.35f);
		n25dPartSetAlphaParam(m, 0, param, 0.25f, 0.1f);
		n25dPartSetAlpha(m, 1, 0.8f);
		n25dPartSetVisibility(m, 1, 0);
		m->nPart[0].n25dMeshOrigin.a[0] = 0.5f;
		int32_t len = 0;
		int8_t* buf = n25dSaveToMemory(m, &len);
		n25dModel* loaded = n25dLoadFromMemory(buf, len);
		CHECK(buf != NULL && loaded != NULL, "state-rt: save and load");
		CHECK(loaded && nearf(loaded->nPart[0].alpha_base, 0.35f) &&
			loaded->nPart[0].alpha_param_id == param && nearf(loaded->nPart[0].alpha_scale, 0.25f) &&
			nearf(loaded->nPart[0].alpha_offset, 0.1f), "state-rt: binding preserved");
		CHECK(loaded && nearf(loaded->nPart[1].alpha_base, 0.8f) &&
			loaded->nPart[1].visible == 0, "state-rt: visibility preserved");
		if (loaded)
		{
			n25dModelSetParam(loaded, param, 0.5f);
			n25dModelApplyParams(loaded);
			CHECK(nearf(loaded->nPart[0].n25dMeshTransform.a[0], 0.2875f) &&
				n25dGetTransformedVertexData(loaded, 1, NULL, 0) == 0,
				"state-rt: loaded binding drives alpha");
			n25dModelFree(loaded);
		}
		free(buf);
		n25dModelFree(m);
	}

	// Canonical order: Motions, PartState, optional PWL, optional Evaluator, EOF=18.
	{
		n25dModel* m = n25dModelNew(10, 10);
		n25dPartNew(m, n25dTexture_id(1), 0, 0, 10, 10);
		int32_t param = n25dModelParamNew(m, NULL, 0, 0.0f, 0.0f, 1.0f);
		int32_t motion = n25dModelMotionNew(m, NULL, 0);
		n25dModelMotionAddCurve(m, motion, param);
		n25dPartSetAlpha(m, 0, 0.5f);
		int32_t len = 0;
		int8_t* buf = n25dSaveToMemory(m, &len);
		CHECK(buf != NULL && len >= 36, "state-order: canonical stream saved");
		if (buf)
		{
			int32_t state_marker = len - 36;
			int32_t motion_next = state_marker - 20;
			int32_t motions = motion_next - 4;
			CHECK(get32(buf, motions) == 10 && get32(buf, motion_next) == 11 &&
				get32(buf, state_marker) == 12 && get32(buf, state_marker + 4) == 13 &&
				get32(buf, len - 4) == 18, "state-order: Motions -> PartState -> optional PWL -> optional Evaluator -> EOF=18");
			n25dModel* loaded = n25dLoadFromMemory(buf, len);
			CHECK(loaded && loaded->nMotionC == 1 && loaded->nPart[0].alpha_base == 0.5f,
				"state-order: canonical stream loads");
			if (loaded) n25dModelFree(loaded);
		}
		free(buf);
		n25dModelFree(m);
	}

	if (fails == 0)
	{
		printf("RESULT: ALL PASS\n");
		return 0;
	}
	printf("RESULT: %d FAILED\n", fails);
	return 1;
}
