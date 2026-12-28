#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

static int nearf(float a, float b)
{
	return fabsf(a - b) <= 0.001f;
}

static uint32_t get32(const int8_t* p)
{
	return (uint32_t)(uint8_t)p[0] | ((uint32_t)(uint8_t)p[1] << 8) |
		((uint32_t)(uint8_t)p[2] << 16) | ((uint32_t)(uint8_t)p[3] << 24);
}

static void put32(int8_t* p, uint32_t value)
{
	p[0] = (int8_t)(value & 0xffu);
	p[1] = (int8_t)((value >> 8) & 0xffu);
	p[2] = (int8_t)((value >> 16) & 0xffu);
	p[3] = (int8_t)((value >> 24) & 0xffu);
}

static uint32_t float_bits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static int32_t craft32(int8_t* buf, int32_t off, uint32_t value)
{
	put32(buf + off, value);
	return off + 4;
}

static int32_t craftFloat(int8_t* buf, int32_t off, float value)
{
	return craft32(buf, off, float_bits(value));
}

//Independent byte layout: no n25dSaveToMemory call participates in this fixture.
static int32_t craft_evaluator_v2(int8_t* buf, int32_t cap, int32_t* xyOffset)
{
	static const float keysA[2] = { 1.0f, 3.0f };
	static const float keysB[2] = { 2.0f, 4.0f };
	int32_t o = 0;
	if (buf == NULL || xyOffset == NULL || cap < 512)
		return -1;
	memset(buf, 0, (size_t)cap);
	o = craft32(buf, o, 0xFE0D2525u);
	o = craft32(buf, o, 2); //file version
	o = craft32(buf, o, 1); //part count
	o = craft32(buf, o, 2); //parameter count
	o = craft32(buf, o, 0); //pose count
	o = craft32(buf, o, (uint32_t)n25FileT_Begin);
	o = craft32(buf, o, (uint32_t)n25FileT_ModelName);
	o = craft32(buf, o, 0); //empty model name
	o = craft32(buf, o, (uint32_t)n25FileT_ModelParams);
	for (int32_t p = 0; p < 2; p++)
	{
		static const float defs[2] = { 2.0f, 3.0f };
		static const float mins[2] = { 1.0f, 2.0f };
		static const float maxs[2] = { 3.0f, 4.0f };
		o = craft32(buf, o, (uint32_t)n25FileT_ModelParam_next);
		o = craft32(buf, o, 8);
		memcpy(buf + o, p == 0 ? "NPARAM_P" : "NPARAM_Q", 8);
		o += 8;
		o = craftFloat(buf, o, defs[p]);
		o = craftFloat(buf, o, mins[p]);
		o = craftFloat(buf, o, maxs[p]);
	}
	o = craft32(buf, o, (uint32_t)n25FileT_ModelParts);
	o = craft32(buf, o, (uint32_t)n25FileT_ModelPart_next);
	o = craft32(buf, o, 3); //part point count
	o += 40; //zero draw order, rectangle, anchors and parent fields
	o = craft32(buf, o, 3); //mesh point count
	o += 20; //zero mesh draw order and UV rectangle
	o += 3 * 9 * 4; //three zero-initialized vertices, nine floats each
	o = craft32(buf, o, 0); //no existing per-parameter mesh tracks
	o = craft32(buf, o, 0); //v2 texture id
	o = craft32(buf, o, 16); //ModelEvaluator
	o = craft32(buf, o, 17); //ModelEvaluator_next
	o = craft32(buf, o, 0); //part id
	o = craft32(buf, o, 0); //parameter A id
	o = craft32(buf, o, 1); //parameter B id
	o = craft32(buf, o, 2); //key count A
	o = craft32(buf, o, 2); //key count B
	o = craft32(buf, o, 3); //point count
	for (int32_t k = 0; k < 2; k++)
		o = craftFloat(buf, o, keysA[k]);
	for (int32_t k = 0; k < 2; k++)
		o = craftFloat(buf, o, keysB[k]);
	*xyOffset = o;
	for (int32_t ka = 0; ka < 2; ka++)
		for (int32_t kb = 0; kb < 2; kb++)
			for (int32_t v = 0; v < 3; v++)
			{
				float x = 100.0f * keysA[ka] * keysB[kb] + v;
				float y = 10.0f * keysA[ka] * keysB[kb] - 2.0f * v;
				o = craftFloat(buf, o, x);
				o = craftFloat(buf, o, y);
			}
	o = craft32(buf, o, 18); //EOF
	return o;
}

static int32_t find_evaluator_block(const int8_t* data, int32_t len)
{
	for (int32_t off = len - 4; off >= 20; off--)
		if (get32(data + off) == (uint32_t)n25FileT_ModelEvaluator_next &&
			off + 28 <= len && get32(data + off + 4) == 0 &&
			get32(data + off + 8) == 0 && get32(data + off + 12) == 1 &&
			get32(data + off + 16) == 3 && get32(data + off + 20) == 3 &&
			get32(data + off + 24) == 6)
			return off;
	return -1;
}

static n25dModel* make_model(void)
{
	n25dModel* model = n25dModelNew(0.0f, 0.0f);
	int32_t part, p, q;
	if (model == NULL)
		return NULL;
	part = n25dPartNew(model, n25dTexture_id(1), 0.0f, 0.0f, 1.0f, 1.0f);
	p = n25dModelParamNew(model, "NPARAM_P", 8, 2.0f, 1.0f, 3.0f);
	q = n25dModelParamNew(model, "NPARAM_Q", 8, 3.0f, 2.0f, 4.0f);
	if (part != 0 || p != 0 || q != 1)
	{
		n25dModelFree(model);
		return NULL;
	}
	for (int32_t v = 0; v < 6; v++)
	{
		model->nPart[0].n25dMeshOrigin.x[v] = 10.0f + v;
		model->nPart[0].n25dMeshOrigin.y[v] = 20.0f + 2.0f * v;
		model->nPart[0].n25dMeshTransform.x[v] = model->nPart[0].n25dMeshOrigin.x[v];
		model->nPart[0].n25dMeshTransform.y[v] = model->nPart[0].n25dMeshOrigin.y[v];
		n25dPartSetParamVertexPos(model, 0, p, 1, v, 1000.0f + v, 10.0f + v);
		n25dPartSetParamVertexPos(model, 0, p, -1, v, -100.0f - v, -10.0f - v);
		n25dPartSetParamVertexPos(model, 0, q, 1, v, 2000.0f + 2.0f * v, 20.0f + 2.0f * v);
		n25dPartSetParamVertexPos(model, 0, q, -1, v, -200.0f - v, -20.0f - v);
	}
	n25dPartSetAlpha(model, 0, 0.5f);
	n25dPartSetAlphaParam(model, 0, p, 0.1f, 0.0f);
	return model;
}

static void fill_grid(float* keysA, float* keysB, float* xy)
{
	keysA[0] = 1.0f; keysA[1] = 2.0f; keysA[2] = 3.0f;
	keysB[0] = 2.0f; keysB[1] = 3.0f; keysB[2] = 4.0f;
	for (int32_t ka = 0; ka < 3; ka++)
		for (int32_t kb = 0; kb < 3; kb++)
			for (int32_t v = 0; v < 6; v++)
			{
				int64_t at = ((int64_t)ka * 3 + kb) * 6 + v;
				float p = keysA[ka], q = keysB[kb];
				xy[2 * at] = 100.0f * p * q + v;
				xy[2 * at + 1] = 10.0f * p * q - 2.0f * v;
			}
}

static int check_grid(const n25dModel* model, float p, float q)
{
	const n25dPart* part = &model->nPart[0];
	float alpha = 0.5f + 0.1f * p;
	if (alpha > 1.0f) alpha = 1.0f;
	for (int32_t v = 0; v < 6; v++)
	{
		float x = 100.0f * p * q + v;
		float y = 10.0f * p * q - 2.0f * v;
		if (!nearf(part->n25dMeshTransform.x[v], x) ||
			!nearf(part->n25dMeshTransform.y[v], y) ||
			!nearf(part->n25dMeshTransform.a[v], alpha))
			return 0;
	}
	return 1;
}

static int check_tracks(const n25dModel* model, float p, float q)
{
	const n25dPart* part = &model->nPart[0];
	float alpha = 0.5f + 0.1f * p;
	if (alpha > 1.0f) alpha = 1.0f;
	for (int32_t v = 0; v < 6; v++)
	{
		float x = 10.0f + v + p * (1000.0f + v) + q * (2000.0f + 2.0f * v);
		float y = 20.0f + 2.0f * v + p * (10.0f + v) + q * (20.0f + 2.0f * v);
		if (!nearf(part->n25dMeshTransform.x[v], x) ||
			!nearf(part->n25dMeshTransform.y[v], y) ||
			!nearf(part->n25dMeshTransform.a[v], alpha))
			return 0;
	}
	return 1;
}

int main(void)
{
	n25dModel* model = make_model();
	n25dModel* loaded = NULL;
	n25dModel* oom = NULL;
	float keysA[3], keysB[3], xy[2 * 9 * 6];
	int8_t* saved = NULL;
	int32_t savedLen = 0, block;
	int32_t p = 0, q = 1;
	CHECK(model != NULL, "evaluator: fixture created");
	if (model == NULL)
		return 1;
	fill_grid(keysA, keysB, xy);

	//No payload means the original additive position and alpha path.
	n25dModelSetParam(model, p, 2.0f);
	n25dModelSetParam(model, q, 3.0f);
	n25dModelApplyParams(model);
	CHECK(model->nEvaluatorBandC == 0 && check_tracks(model, 2.0f, 3.0f),
		"evaluator: model without payload uses existing per-parameter position path");
	{
		int32_t withoutEvaluatorLen = 0;
		int8_t* withoutEvaluatorSave = n25dSaveToMemory(model, &withoutEvaluatorLen);
		n25dModel* withoutEvaluatorLoad = withoutEvaluatorSave != NULL ? n25dLoadFromMemory(withoutEvaluatorSave, withoutEvaluatorLen) : NULL;
		CHECK(withoutEvaluatorLoad != NULL && withoutEvaluatorLoad->nEvaluatorBandC == 0,
			"evaluator: without-evaluator save/load preserves existing tracks");
		if (withoutEvaluatorLoad != NULL)
		{
			n25dModelSetParam(withoutEvaluatorLoad, p, 2.0f);
			n25dModelSetParam(withoutEvaluatorLoad, q, 3.0f);
			n25dModelApplyParams(withoutEvaluatorLoad);
			CHECK(check_tracks(withoutEvaluatorLoad, 2.0f, 3.0f),
				"evaluator: loaded without-evaluator data preserves geometry and alpha");
		}
		free(withoutEvaluatorSave);
		n25dModelFree(withoutEvaluatorLoad);
	}

	CHECK(n25dModelAddEvaluatorBand(model, 0, p, q, keysA, 3, keysB, 3, xy, 6) == 0 &&
		model->nEvaluatorBandC == 1, "evaluator: band attached with owned copy");
	CHECK(n25dModelAddEvaluatorBand(model, 0, p, q, keysA, 3, keysB, 3, xy, 6) == -1 &&
		model->nEvaluatorBandC == 1, "evaluator: duplicate part rejected");

	//Every exact key, including nonzero defaults, is absolute grid geometry.
	{
		int32_t keysOk = 1;
		for (int32_t ka = 0; ka < 3; ka++)
			for (int32_t kb = 0; kb < 3; kb++)
			{
				n25dModelSetParam(model, p, keysA[ka]);
				n25dModelSetParam(model, q, keysB[kb]);
				n25dModelApplyParams(model);
				if (!check_grid(model, keysA[ka], keysB[kb]) || !model->nEvaluatorBand[0].active)
					keysOk = 0;
			}
		CHECK(keysOk, "evaluator: exact keys and nonzero defaults evaluate jointly");
	}
	{
		static const float cases[3][2] = { { 2.5f, 3.5f }, { 1.0f, 3.5f }, { 2.5f, 2.0f } };
		int32_t intermediateOk = 1;
		for (int32_t i = 0; i < 3; i++)
		{
			n25dModelSetParam(model, p, cases[i][0]);
			n25dModelSetParam(model, q, cases[i][1]);
			n25dModelApplyParams(model);
			if (!check_grid(model, cases[i][0], cases[i][1]))
				intermediateOk = 0;
		}
		CHECK(intermediateOk, "evaluator: intermediate values use bilinear grid evaluation");
	}
	n25dModelSetParam(model, p, 0.0f);
	n25dModelSetParam(model, q, 99.0f);
	n25dModelApplyParams(model);
	CHECK(nearf(n25dModelGetParamValue(model, p), 1.0f) &&
		nearf(n25dModelGetParamValue(model, q), 4.0f) && check_grid(model, 1.0f, 4.0f),
		"evaluator: low/high clamping reaches end keys");
	n25dModelSetParam(model, p, 99.0f);
	n25dModelSetParam(model, q, 0.0f);
	n25dModelApplyParams(model);
	CHECK(check_grid(model, 3.0f, 2.0f), "evaluator: opposite clamp uses opposite end keys");

	saved = n25dSaveToMemory(model, &savedLen);
	CHECK(saved != NULL && savedLen > 0, "evaluator: payload model saves");
	CHECK(saved != NULL && savedLen >= 4 && get32(saved + savedLen - 4) == 18,
		"evaluator: saved stream ends with EOF=18");
	if (saved != NULL)
		loaded = n25dLoadFromMemory(saved, savedLen);
	CHECK(loaded != NULL && loaded->nEvaluatorBandC == 1,
		"evaluator: save/load attaches evaluator payload");
	if (loaded != NULL && loaded->nEvaluatorBandC == 1)
	{
		const n25dEvaluatorBand* a = &model->nEvaluatorBand[0];
		const n25dEvaluatorBand* b = &loaded->nEvaluatorBand[0];
		int32_t same = a->part_id == b->part_id && a->param_id[0] == b->param_id[0] &&
			a->param_id[1] == b->param_id[1] && a->key_count[0] == 3 &&
			a->key_count[1] == 3 && a->pointcount == 6;
		for (int32_t k = 0; k < 3 && same; k++)
			same = a->keys[0][k] == b->keys[0][k] && a->keys[1][k] == b->keys[1][k];
		for (int32_t k = 0; k < 2 * 9 * 6 && same; k++)
			same = a->xy[k] == b->xy[k];
		CHECK(same, "evaluator: round trip preserves every key and grid float");
		n25dModelSetParam(model, p, 2.5f);
		n25dModelSetParam(model, q, 3.5f);
		n25dModelSetParam(loaded, p, 2.5f);
		n25dModelSetParam(loaded, q, 3.5f);
		n25dModelApplyParams(model);
		n25dModelApplyParams(loaded);
		CHECK(check_grid(model, 2.5f, 3.5f) && check_grid(loaded, 2.5f, 3.5f),
			"evaluator: loaded model reproduces intermediate geometry");
	}

	block = saved != NULL ? find_evaluator_block(saved, savedLen) : -1;
	CHECK(block >= 0, "evaluator: saved block located for corruption checks");
	if (block >= 0)
	{
		int8_t* corrupt = (int8_t*)malloc((size_t)savedLen);
		CHECK(block >= 4 && get32(saved + block - 4) == 16 &&
			get32(saved + savedLen - 4) == 18,
			"evaluator: saved evaluator 16/17 payload precedes EOF=18");
		CHECK(corrupt != NULL, "evaluator: corruption buffer allocated");
		CHECK(n25dLoadFromMemory(saved, block + 32) == NULL,
			"evaluator: truncated grid payload rejected");
		if (corrupt != NULL)
		{
			memcpy(corrupt, saved, (size_t)savedLen);
			put32(corrupt + block + 16, 0);
			CHECK(n25dLoadFromMemory(corrupt, savedLen) == NULL,
				"evaluator: zero key count rejected");
			memcpy(corrupt, saved, (size_t)savedLen);
			put32(corrupt + block + 32, float_bits(keysA[0]));
			CHECK(n25dLoadFromMemory(corrupt, savedLen) == NULL,
				"evaluator: duplicate keys rejected");
			memcpy(corrupt, saved, (size_t)savedLen);
			put32(corrupt + block + 52, 0x7fc00000u);
			CHECK(n25dLoadFromMemory(corrupt, savedLen) == NULL,
				"evaluator: non-finite grid value rejected");
			memcpy(corrupt, saved, (size_t)savedLen);
			put32(corrupt + block + 8, 7);
			CHECK(n25dLoadFromMemory(corrupt, savedLen) == NULL,
				"evaluator: invalid parameter id rejected");
			free(corrupt);
		}
	}

	//Hand-crafted v2 bytes cover the public layout independently of the writer.
	{
		int8_t craft[512], corrupt[512];
		int32_t xyOffset = -1;
		int32_t craftLen = craft_evaluator_v2(craft, (int32_t)sizeof(craft), &xyOffset);
		n25dModel* hand = craftLen > 0 ? n25dLoadFromMemory(craft, craftLen) : NULL;
		CHECK(craftLen > 0 && hand != NULL && hand->nEvaluatorBandC == 1,
			"evaluator: hand-crafted v2 evaluator layout loads");
		if (hand != NULL && hand->nEvaluatorBandC == 1)
		{
			const n25dEvaluatorBand* band = &hand->nEvaluatorBand[0];
			int32_t layoutOk = band->part_id == 0 && band->param_id[0] == 0 &&
				band->param_id[1] == 1 && band->key_count[0] == 2 && band->key_count[1] == 2 &&
				band->pointcount == 3 && band->keys[0][0] == 1.0f && band->keys[0][1] == 3.0f &&
				band->keys[1][0] == 2.0f && band->keys[1][1] == 4.0f;
			n25dModelSetParam(hand, 0, 2.0f);
			n25dModelSetParam(hand, 1, 3.0f);
			n25dModelApplyParams(hand);
			for (int32_t v = 0; v < 3; v++)
				layoutOk = layoutOk && band->active &&
					nearf(hand->nPart[0].n25dMeshTransform.x[v], 600.0f + v) &&
					nearf(hand->nPart[0].n25dMeshTransform.y[v], 60.0f - 2.0f * v);
			CHECK(layoutOk, "evaluator: hand-crafted grid evaluates bilinearly");
		}
		n25dModelFree(hand);
		CHECK(craftLen >= 4 && get32(craft + craftLen - 4) == 18,
			"evaluator: hand-crafted stream ends with EOF=18");
		CHECK(xyOffset >= 0 && n25dLoadFromMemory(craft, xyOffset + 8) == NULL,
			"evaluator: hand-crafted truncated grid payload rejected");
		if (craftLen >= 4 && craftLen + 4 <= (int32_t)sizeof(corrupt))
		{
			memcpy(corrupt, craft, (size_t)craftLen);
			put32(corrupt + craftLen - 4, 16); //old draft-v2 EOF
			CHECK(n25dLoadFromMemory(corrupt, craftLen) == NULL,
				"evaluator: old draft EOF=16 is not an alias");
			memcpy(corrupt, craft, (size_t)craftLen);
			put32(corrupt + craftLen, 18); //trailing EOF after the real terminator
			CHECK(n25dLoadFromMemory(corrupt, craftLen + 4) == NULL,
				"evaluator: trailing data after EOF=18 rejected");
		}
		if (craftLen > 0 && xyOffset >= 0)
		{
			memcpy(corrupt, craft, (size_t)craftLen);
			put32(corrupt + xyOffset + 23 * 4, 0x7fc00000u); //last xy float
			CHECK(n25dLoadFromMemory(corrupt, craftLen) == NULL,
				"evaluator: hand-crafted non-finite grid payload rejected");
		}
	}

	if (saved != NULL)
	{
		int32_t nullLoads = 0, goodLoads = 0;
		for (int32_t at = 0; at < 128; at++)
		{
			n25dModel* attempt;
			malloc_calls = 0;
			fail_malloc_at = at;
			attempt = n25dLoadFromMemory(saved, savedLen);
			fail_malloc_at = -1;
			if (attempt == NULL)
				nullLoads++;
			else
			{
				goodLoads++;
				n25dModelFree(attempt);
			}
		}
		CHECK(nullLoads > 0 && goodLoads > 0,
			"evaluator: load allocation failures return safely and retries succeed");
	}

	//A non-finite value outside every selected sample disables only its own part.
	//The other part keeps its valid grid; every fallback vertex matches existing parameter tracks.
	{
		int32_t second = n25dPartNew(model, n25dTexture_id(2), 0.0f, 0.0f, 1.0f, 1.0f);
		CHECK(second == 1, "evaluator: second part created for per-part fallback");
		if (second == 1)
		{
			CHECK(n25dPartParamNew(&model->nPart[1]) == 0 &&
				n25dPartParamNew(&model->nPart[1]) == 0,
				"evaluator: second part parameter slots created");
			for (int32_t v = 0; v < 6; v++)
			{
				model->nPart[1].n25dMeshOrigin.x[v] = 50.0f + v;
				model->nPart[1].n25dMeshOrigin.y[v] = 60.0f + 2.0f * v;
				model->nPart[1].n25dMeshTransform.x[v] = 50.0f + v;
				model->nPart[1].n25dMeshTransform.y[v] = 60.0f + 2.0f * v;
				n25dPartSetParamVertexPos(model, 1, p, 1, v, 3000.0f + v, 30.0f + v);
				n25dPartSetParamVertexPos(model, 1, p, -1, v, -300.0f - v, -30.0f - v);
				n25dPartSetParamVertexPos(model, 1, q, 1, v, 4000.0f + 2.0f * v, 40.0f + 2.0f * v);
				n25dPartSetParamVertexPos(model, 1, q, -1, v, -400.0f - v, -40.0f - v);
			}
			CHECK(n25dModelAddEvaluatorBand(model, 1, p, q, keysA, 3, keysB, 3, xy, 6) == 0 &&
				model->nEvaluatorBandC == 2, "evaluator: second valid grid attached");
		}
		n25dModelSetParam(model, p, 1.0f);
		n25dModelSetParam(model, q, 2.0f);
		n25dModelApplyParams(model);
		//At (1,2), only grid cell (0,0) is selected. Poison cell (2,2), vertex 5.
		model->nEvaluatorBand[0].xy[2 * ((2 * 3 + 2) * 6 + 5)] = NAN;
		{
			int32_t invalidLen = 0;
			int8_t* invalidSave = n25dSaveToMemory(model, &invalidLen);
			CHECK(invalidSave == NULL && invalidLen == 0,
				"evaluator: save rejects unselected non-finite grid value");
			free(invalidSave);
		}
		n25dModelApplyParams(model);
		{
			int32_t otherGridOk = model->nEvaluatorBandC == 2 && model->nEvaluatorBand[1].active;
			for (int32_t v = 0; v < 6 && otherGridOk; v++)
				otherGridOk = nearf(model->nPart[1].n25dMeshTransform.x[v], 200.0f + v) &&
					nearf(model->nPart[1].n25dMeshTransform.y[v], 20.0f - 2.0f * v) &&
					nearf(model->nPart[1].n25dMeshTransform.a[v], 1.0f);
			CHECK(!model->nEvaluatorBand[0].active && check_tracks(model, 1.0f, 2.0f) && otherGridOk,
				"evaluator: unselected NaN falls back per part without partial grid writes");
		}
		model->nEvaluatorBand[0].xy[2 * ((2 * 3 + 2) * 6 + 5)] = xy[2 * ((2 * 3 + 2) * 6 + 5)];
		n25dModelApplyParams(model);
		CHECK(model->nEvaluatorBand[0].active && check_grid(model, 1.0f, 2.0f),
			"evaluator: restoring grid reactivates joint path");
	}

	//Rotation and alpha remain downstream stages, each applied once.
	n25dPartSetParamRotate(model, 0, p, 1, 0.05f);
	n25dModelSetParam(model, p, 2.0f);
	n25dModelSetParam(model, q, 3.0f);
	n25dModelApplyParams(model);
	{
		float angle = 0.1f, c = cosf(angle), s = sinf(angle);
		int32_t rotationOk = 1;
		for (int32_t v = 0; v < 6; v++)
		{
			float x = 600.0f + v, y = 60.0f - 2.0f * v;
			float rx = c * x + s * y, ry = -s * x + c * y;
			if (!nearf(model->nPart[0].n25dMeshTransform.x[v], rx) ||
				!nearf(model->nPart[0].n25dMeshTransform.y[v], ry) ||
				!nearf(model->nPart[0].n25dMeshTransform.a[v], 0.7f))
				rotationOk = 0;
		}
		CHECK(rotationOk, "evaluator: rotation and alpha run once after grid positions");
	}
	n25dPartSetParamRotate(model, 0, p, 0, 0.0f);

	//Allocation failures leave no partial band and remain freeable.
	oom = make_model();
	CHECK(oom != NULL, "evaluator: OOM fixture created");
	if (oom != NULL)
	{
		//Max key axes and INT32_MAX points overflow 2*points in int64. The
		//one-float xy payload must not be read after the size rejection.
		{
			static float largeA[N25D_MAX_MORPH_KEYS];
			static float largeB[N25D_MAX_MORPH_KEYS];
			float oneXY = 0.0f;
			int32_t oldPointCount = oom->nPart[0].pointcount;
			for (int32_t i = 0; i < N25D_MAX_MORPH_KEYS; i++)
			{
				largeA[i] = (float)i;
				largeB[i] = (float)i;
			}
			oom->nPart[0].pointcount = INT32_MAX;
			CHECK(n25dModelAddEvaluatorBand(oom, 0, p, q, largeA, N25D_MAX_MORPH_KEYS,
				largeB, N25D_MAX_MORPH_KEYS, &oneXY, INT32_MAX) == -1 &&
				oom->nEvaluatorBandC == 0,
				"evaluator: extreme public attachment rejects before signed overflow");
			oom->nPart[0].pointcount = oldPointCount;
		}
		float badXY[2 * 9 * 6];
		memcpy(badXY, xy, sizeof(badXY));
		badXY[2 * ((2 * 3 + 2) * 6 + 5)] = NAN;
		CHECK(n25dModelAddEvaluatorBand(oom, 0, p, q, keysA, 3, keysB, 3, badXY, 6) == -1 &&
			oom->nEvaluatorBandC == 0, "evaluator: attach rejects unselected non-finite grid value");
		for (int32_t at = 0; at < 4; at++)
		{
			malloc_calls = 0;
			fail_malloc_at = at;
			CHECK(n25dModelAddEvaluatorBand(oom, 0, p, q, keysA, 3, keysB, 3, xy, 6) == -1 &&
				oom->nEvaluatorBandC == 0, "evaluator: allocation failure leaves no band");
			fail_malloc_at = -1;
		}
		realloc_calls = 0;
		fail_realloc_at = 0;
		CHECK(n25dModelAddEvaluatorBand(oom, 0, p, q, keysA, 3, keysB, 3, xy, 6) == -1 &&
			oom->nEvaluatorBandC == 0 && oom->nEvaluatorBand == NULL,
			"evaluator: array growth failure leaves empty payload");
		fail_realloc_at = -1;
		CHECK(n25dModelAddEvaluatorBand(oom, 0, p, q, keysA, 3, keysB, 3, xy, 6) == 0,
			"evaluator: attachment retries after OOM");
		n25dModelClearEvaluator(oom);
		CHECK(oom->nEvaluatorBandC == 0 && oom->nEvaluatorBand == NULL,
			"evaluator: clear releases owned payload");
	}

	//Base part limits apply even without an evaluator payload. A 65538-point
	//save must fail rather than return bytes that the loader rejects.
	{
		n25dModel* over = n25dModelNew(0.0f, 0.0f);
		const int32_t overPoints = 65538;
		int32_t overLen = 123;
		int8_t* overSave = NULL;
		n25dModel* overLoaded = NULL;
		CHECK(over != NULL, "evaluator: over-cap save fixture created");
		if (over != NULL)
		{
			CHECK(n25dPartNew(over, n25dTexture_id(1), 0.0f, 0.0f, 1.0f, 1.0f) == 0,
				"evaluator: over-cap part created");
			if (over->nPartCount == 1)
			{
				n25dMeshReallocateMemory(&over->nPart[0].n25dMeshOrigin, overPoints);
				n25dMeshReallocateMemory(&over->nPart[0].n25dMeshTransform, overPoints);
				over->nPart[0].pointcount = overPoints;
				overSave = n25dSaveToMemory(over, &overLen);
				overLoaded = overSave != NULL ? n25dLoadFromMemory(overSave, overLen) : NULL;
				CHECK(overSave == NULL && overLen == 0 && overLoaded == NULL,
					"evaluator: 65538-point save rejected instead of unloadable success");
				free(overSave);
				overSave = NULL;
				n25dModelFree(overLoaded);

				over->nPart[0].pointcount = 6;
				overLen = 123;
				overSave = n25dSaveToMemory(over, &overLen);
				CHECK(overSave == NULL && overLen == 0,
					"evaluator: save rejects origin point-count mismatch");
				free(overSave);
			}
			n25dModelFree(over);
		}
	}

	free(saved);
	n25dModelFree(loaded);
	n25dModelFree(oom);
	n25dModelFree(model);
	printf(fails ? "RESULT: %d FAILED\n" : "RESULT: ALL PASS\n", fails);
	return fails ? 1 : 0;
}
