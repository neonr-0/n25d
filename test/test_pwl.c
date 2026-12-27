#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "n25d.h"
#include "n25dfile.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS %s\n", msg); else { printf("FAIL %s\n", msg); fails++; } } while (0)

static int nearf(float a, float b)
{
    return fabsf(a - b) <= 0.0002f;
}

static void set_origin(n25dPart* part, float x0, float y0)
{
    int32_t i;
    for (i = 0; i < part->pointcount; i++)
    {
        part->n25dMeshOrigin.x[i] = x0 + (float)i;
        part->n25dMeshOrigin.y[i] = y0 + 2.0f * (float)i;
        part->n25dMeshTransform.x[i] = part->n25dMeshOrigin.x[i];
        part->n25dMeshTransform.y[i] = part->n25dMeshOrigin.y[i];
    }
}

static void fill_offsets(float* x, float* y, int32_t keyC, int32_t points)
{
    int32_t k, v;
    for (k = 0; k < keyC; k++)
        for (v = 0; v < points; v++)
        {
            int32_t at = k * points + v;
            if (k == 2)
            {
                x[at] = 0.0f;
                y[at] = 0.0f;
            }
            else
            {
                x[at] = (float)(3 * k - 2 * v + 1);
                y[at] = (float)(-2 * k + 3 * v - 4);
            }
        }
}

static int check_track_vertices(const n25dPart* part, const float* values,
    const float* x, const float* y, int32_t key)
{
    int32_t i;
    for (i = 0; i < part->pointcount; i++)
    {
        float ex = 10.0f + (float)i + x[key * part->pointcount + i];
        float ey = 20.0f + 2.0f * (float)i + y[key * part->pointcount + i];
        if (!nearf(part->n25dMeshTransform.x[i], ex) ||
            !nearf(part->n25dMeshTransform.y[i], ey))
            return 0;
    }
    (void)values;
    return 1;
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

static int32_t find_pwl_block(const int8_t* data, int32_t len)
{
    int32_t off;
    for (off = len - 4; off >= 20; off--)
        if (get32(data + off) == (uint32_t)n25FileT_ModelMorphPwl_next &&
            off + 20 <= len && get32(data + off + 4) <= 1 &&
            get32(data + off + 8) == 0 && get32(data + off + 12) == 4 &&
            get32(data + off + 16) == 6)
            return off;
    return -1;
}

int main(void)
{
    static const float values[4] = { 0.25f, 0.75f, 1.0f, 1.25f };
    n25dModel* model = n25dModelNew(0.0f, 0.0f);
    n25dModel* loaded = NULL;
    n25dPart* part;
    int32_t param, second, key, i, len = 0, block;
    float x[4 * 6], y[4 * 6];
    int8_t* saved = NULL;
    int8_t* corrupt = NULL;

    CHECK(model != NULL, "pwl: model created");
    if (model == NULL)
        return 1;
    CHECK(n25dPartNew(model, n25dTexture_id(1), 0.0f, 0.0f, 10.0f, 10.0f) == 0,
        "pwl: first part created");
    param = n25dModelParamNew(model, "NPARAM_EYE_OPEN", 15, 1.0f, -1.0f, 1.5f);
    CHECK(param == 0, "pwl: nonzero default parameter created");
    part = &model->nPart[0];
    set_origin(part, 10.0f, 20.0f);
    n25dModelApplyParams(model);
    for (i = 0; i < part->pointcount; i++)
    {
        n25dPartSetParamVertexPos(model, 0, param, 1, i, 100.0f + (float)i, 200.0f + (float)i);
        n25dPartSetParamVertexPos(model, 0, param, -1, i, -100.0f - (float)i, -200.0f - (float)i);
    }
    fill_offsets(x, y, 4, 6);
    CHECK(n25dPartSetParamVertexPosPwl(model, 0, param, values, 4, x, y) == 0,
        "pwl: track installed");
    CHECK(n25dPartGetParamVertexPosPwlKeyCount(model, 0, param) == 4,
        "pwl: key count query");

    n25dModelSetParam(model, param, 1.0f);
    n25dModelApplyParams(model);
    CHECK(check_track_vertices(part, values, x, y, 2),
        "pwl: default key keeps origin despite hi/low offsets");
    {
        int32_t keysOk = 1;
        for (key = 0; key < 4; key++)
        {
            n25dModelSetParam(model, param, values[key]);
            n25dModelApplyParams(model);
            if (!check_track_vertices(part, values, x, y, key))
                keysOk = 0;
        }
        CHECK(keysOk, "pwl: exact key offsets");
    }

    n25dModelSetParam(model, param, 0.875f);
    n25dModelApplyParams(model);
    {
        int32_t ok = 1;
        for (i = 0; i < part->pointcount; i++)
        {
            float ex = 10.0f + (float)i + 0.5f * (x[6 + i] + x[12 + i]);
            float ey = 20.0f + 2.0f * (float)i + 0.5f * (y[6 + i] + y[12 + i]);
            if (!nearf(part->n25dMeshTransform.x[i], ex) ||
                !nearf(part->n25dMeshTransform.y[i], ey))
                ok = 0;
        }
        CHECK(ok, "pwl: midpoint interpolates between bracketing keys");
    }
    n25dModelSetParam(model, param, 0.0f);
    n25dModelApplyParams(model);
    CHECK(check_track_vertices(part, values, x, y, 0), "pwl: below-range value clamps to first key");
    n25dModelSetParam(model, param, 1.5f);
    n25dModelApplyParams(model);
    CHECK(check_track_vertices(part, values, x, y, 3), "pwl: above-range value clamps to last key");

    {
        float badValues[2] = { 1.0f, 1.0f };
        float badX[12] = { 0.0f }, badY[12] = { 0.0f };
        CHECK(n25dPartSetParamVertexPosPwl(model, 0, param, badValues, 2, badX, badY) == -1,
            "pwl: duplicate key rejected");
        CHECK(n25dPartGetParamVertexPosPwlKeyCount(model, 0, param) == 4,
            "pwl: failed replacement preserves old track");
    }

    // A part created after params has no hi/low slots; PWL must still apply.
    second = n25dPartNew(model, n25dTexture_id(2), 0.0f, 0.0f, 10.0f, 10.0f);
    CHECK(second == 1 && model->nPart[1].n25dMeshParam == NULL,
        "pwl: later part has no hi/low parameter slots");
    part = &model->nPart[0]; // part array may have grown
    set_origin(&model->nPart[1], 10.0f, 20.0f);
    CHECK(n25dPartSetParamVertexPosPwl(model, second, param, values, 4, x, y) == 0,
        "pwl: track works without hi/low slots");
    n25dModelSetParam(model, param, 0.75f);
    n25dModelApplyParams(model);
    CHECK(check_track_vertices(&model->nPart[1], values, x, y, 1),
        "pwl: PWL-only part transforms");

    CHECK(n25dPartClearParamVertexPosPwl(model, 0, param) == 0 &&
        n25dPartGetParamVertexPosPwlKeyCount(model, 0, param) == -1,
        "pwl: clear removes track");
    n25dModelSetParam(model, param, 0.5f);
    n25dModelApplyParams(model);
    {
        int32_t ok = 1;
        for (i = 0; i < part->pointcount; i++)
            if (!nearf(part->n25dMeshTransform.x[i], 10.0f + (float)i + (100.0f + (float)i) * 0.5f) ||
                !nearf(part->n25dMeshTransform.y[i], 20.0f + 2.0f * (float)i + (200.0f + (float)i) * 0.5f))
                ok = 0;
        CHECK(ok, "pwl: clear restores hi/low high fallback");
    }
    n25dModelSetParam(model, param, -0.5f);
    n25dModelApplyParams(model);
    {
        int32_t ok = 1;
        for (i = 0; i < part->pointcount; i++)
            if (!nearf(part->n25dMeshTransform.x[i], 10.0f + (float)i + (-100.0f - (float)i) * -0.5f) ||
                !nearf(part->n25dMeshTransform.y[i], 20.0f + 2.0f * (float)i + (-200.0f - (float)i) * -0.5f))
            {
                printf("INFO low mismatch %d got %.6f %.6f\n", i,
                    (double)part->n25dMeshTransform.x[i], (double)part->n25dMeshTransform.y[i]);
                ok = 0;
            }
        CHECK(ok, "pwl: clear restores hi/low low fallback");
    }

    // Save with both PWL-only and hi/low-capable parts, then compare after load.
    CHECK(n25dPartSetParamVertexPosPwl(model, 0, param, values, 4, x, y) == 0,
        "pwl: track reinstalled for round trip");
    n25dModelSetParam(model, param, 1.0f);
    n25dModelApplyParams(model);
    saved = n25dSaveToMemory(model, &len);
    CHECK(saved != NULL && len > 0, "pwl: save with tracks");
    if (saved != NULL)
    {
        loaded = n25dLoadFromMemory(saved, len);
        CHECK(loaded != NULL, "pwl: load with tracks");
    }
    if (loaded != NULL)
    {
        CHECK(loaded->nPartCount == 2 && loaded->nParamC == 1 &&
            n25dPartGetParamVertexPosPwlKeyCount(loaded, 0, param) == 4 &&
            n25dPartGetParamVertexPosPwlKeyCount(loaded, 1, param) == 4,
            "pwl: tracks and PWL-only part survive round trip");
        n25dModelSetParam(model, param, 0.875f);
        n25dModelSetParam(loaded, param, 0.875f);
        n25dModelApplyParams(model);
        n25dModelApplyParams(loaded);
        {
            int32_t ok = 1;
            for (i = 0; i < 2; i++)
                for (key = 0; key < 6; key++)
                    if (!nearf(model->nPart[i].n25dMeshTransform.x[key],
                               loaded->nPart[i].n25dMeshTransform.x[key]) ||
                        !nearf(model->nPart[i].n25dMeshTransform.y[key],
                               loaded->nPart[i].n25dMeshTransform.y[key]))
                        ok = 0;
            CHECK(ok, "pwl: transformed vertices survive round trip");
        }
    }

    if (saved != NULL)
    {
        block = find_pwl_block(saved, len);
        CHECK(block >= 0, "pwl: saved block located for corruption checks");
        if (block >= 0)
        {
            CHECK(n25dLoadFromMemory(saved, block + 20) == NULL,
                "pwl: truncated payload rejected");
            corrupt = (int8_t*)malloc((size_t)len);
            CHECK(corrupt != NULL, "pwl: corruption buffer allocated");
            if (corrupt != NULL)
            {
                memcpy(corrupt, saved, (size_t)len);
                put32(corrupt + block + 12, 0);
                CHECK(n25dLoadFromMemory(corrupt, len) == NULL,
                    "pwl: zero key count rejected");
                memcpy(corrupt, saved, (size_t)len);
                put32(corrupt + block + 20, 0x7fc00000u);
                CHECK(n25dLoadFromMemory(corrupt, len) == NULL,
                    "pwl: non-finite key value rejected");
            }
        }
    }

    free(corrupt);
    free(saved);
    n25dModelFree(loaded);
    n25dModelFree(model);
    printf(fails ? "RESULT: %d FAILED\n" : "RESULT: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
