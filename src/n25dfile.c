/*
// 2019 November 2
//
// The MIT License
//
// Copyright (c) 2019 NEON Software Solutions. http://neonsoftsol.com
//
//	Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
*/
//Dependencies
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>
#include <math.h>
//Internal headers
#include "byte_order.h"
#include "n25d.h"
#include "n25dfile.h"

//Definitions
int32_t n25dFileHelperAdd_int32(void* p_Data, int32_t in_long, int32_t dataLen);
int32_t n25dFileHelperAdd_f32(void* p_Data, float in_float, int32_t dataLen);
int32_t n25dFileHelperAdd_blob(void* p_Data, void* in_data, int32_t lenght, int32_t dataLen);
int32_t n25dFileHelperGet_blob(void* p_Data, void* out_data, int32_t lenght, int32_t dataLen);

//Internal: true if all 9 vertex arrays of a mesh are allocated (realloc OOM can leave a mix)
static int n25dMeshAllArraysAllocated(const n25dMesh* p_n25Mesh)
{
	return p_n25Mesh->x != NULL && p_n25Mesh->y != NULL && p_n25Mesh->z != NULL &&
		p_n25Mesh->r != NULL && p_n25Mesh->g != NULL && p_n25Mesh->b != NULL &&
		p_n25Mesh->a != NULL && p_n25Mesh->tu != NULL && p_n25Mesh->tv != NULL;
}

static int n25dSavePartsValid(const n25dModel* model)
{
	int32_t i;
	if (model == NULL || model->nPartCount < 0 ||
		(model->nPartCount > 0 && model->nPart == NULL))
		return 0;
	for (i = 0; i < model->nPartCount; i++)
	{
		const n25dPart* part = &model->nPart[i];
		//Match loader limits before vertex loops can read invalid origin storage.
		if (part->pointcount <= 0 || part->pointcount > (int32_t)N25D_FILE_MAX_POINTS ||
			part->n25dMeshOrigin.pointcount != part->pointcount ||
			!n25dMeshAllArraysAllocated(&part->n25dMeshOrigin))
			return 0;
	}
	return 1;
}

int32_t n25dFileHelperGet_int32(const void* p_Data, int32_t* out_long, int32_t dataLen);
int32_t n25dFileHelperGet_f32(const void* p_Data, float* out_float, int32_t dataLen);

//Scalar fields can follow odd-length names; memcpy avoids alignment assumptions.
//Helpers
int32_t n25dFileHelperAdd_int32(void* p_Data, int32_t in_long, int32_t dataLen)
{
	uint32_t converted = htofl((uint32_t)in_long);
	memcpy(&((int8_t*)p_Data)[dataLen], &converted, sizeof(converted));
	return dataLen += sizeof(converted);
}
int32_t n25dFileHelperAdd_f32(void* p_Data, float in_float, int32_t dataLen)
{
	float converted = htoff(in_float);
	memcpy(&((int8_t*)p_Data)[dataLen], &converted, sizeof(converted));
	return dataLen += sizeof(converted);
}
int32_t n25dFileHelperAdd_blob(void* p_Data, void* in_data, int32_t lenght, int32_t dataLen)
{
	//Endian depends!
	int8_t* p_tmp = p_Data;
	memcpy(&p_tmp[dataLen], in_data, lenght);
	return dataLen += lenght;
}
int32_t n25dFileHelperGet_int32(const void* p_Data, int32_t* out_long, int32_t dataLen)
{
	uint32_t converted;
	memcpy(&converted, &((int8_t*)p_Data)[dataLen], sizeof(converted));
	*out_long = (int32_t)ftohl(converted);
	return dataLen += sizeof(converted);
}
int32_t n25dFileHelperGet_f32(const void* p_Data, float* out_float, int32_t dataLen)
{
	float converted;
	memcpy(&converted, &((int8_t*)p_Data)[dataLen], sizeof(converted));
	*out_float = ftohf(converted);
	return dataLen += sizeof(converted);
}
int32_t n25dFileHelperGet_blob(void* p_Data, void* out_data, int32_t lenght, int32_t dataLen)
{
	//Endian depends!
	int8_t* p_tmp = p_Data;
	memcpy(out_data, &p_tmp[dataLen], lenght);
	return dataLen += lenght;
}

static int n25dPartStateIsDefault(const n25dPart* part)
{
	return part->alpha_base == 1.0f && part->visible &&
		part->alpha_param_id == -1 && part->alpha_scale == 0.0f && part->alpha_offset == 0.0f;
}

static int n25dFilePhysicsValid(const n25dModel* model)
{
	if (model == NULL)
		return 0;
	if (!model->nPhysicsPresent)
		return 1;
	return n25dPhysicsValidate(&model->nPhysics) != 0;
}

//Serialization buffer grow helper (check + realloc + OOM report)
//Fixed-field callers pass zero and retain the half-buffer margin. Exact
//reservations only grow when their requested bytes exceed the capacity.
static int32_t n25dSaveBufferGrow(int8_t** dataC, int32_t dataLen,
	int32_t* dataLenMax, int32_t bytes)
{
	int64_t required;
	int64_t margin;
	if (dataC == NULL || *dataC == NULL || dataLenMax == NULL ||
		dataLen < 0 || bytes < 0 || *dataLenMax < 0)
		return -1;
	required = (int64_t)dataLen + (int64_t)bytes;
	if (required > (int64_t)INT32_MAX)
		return -1;
	margin = bytes == 0 ? (int64_t)(MAX_BUFFER / 2) : 0;
	while (required > (int64_t)*dataLenMax - margin)
	{
		int8_t* grown = (int8_t*)n25dMemoryDynHelper(*dataC, sizeof(int8_t),
			dataLenMax, MAX_BUFFER);
		if (grown == NULL)
			return -1;
		*dataC = grown;
	}
	return 0;
}

static n25dMeshPwlTrack* n25dFilePwlAt(const n25dPart* part, int32_t paramID)
{
	if (part == NULL || part->n25dMeshPwl == NULL || paramID < 0 ||
		paramID >= part->n25dMeshPwlCMAX)
		return NULL;
	return part->n25dMeshPwl[paramID];
}

static int n25dPwlTrackValid(const n25dMeshPwlTrack* track, int32_t pointcount)
{
	int64_t points, i;
	if (track == NULL || pointcount <= 0 || track->pointcount != pointcount ||
		track->keyC <= 0 || track->keyC > N25D_MAX_MORPH_KEYS ||
		track->values == NULL || track->x == NULL || track->y == NULL)
		return 0;
	points = (int64_t)track->keyC * (int64_t)pointcount;
	if (points <= 0 || (uint64_t)points > (uint64_t)((size_t)-1) / (uint64_t)sizeof(float))
		return 0;
	for (i = 0; i < track->keyC; i++)
		if (!isfinite((double)track->values[i]) ||
			(i > 0 && !(track->values[i - 1] < track->values[i])))
			return 0;
	for (i = 0; i < points; i++)
		if (!isfinite((double)track->x[i]) || !isfinite((double)track->y[i]))
			return 0;
	return 1;
}

static int32_t n25dSavePwlReserve(int8_t** dataC, int32_t* dataLen,
	int32_t* dataLenMax, int32_t bytes)
{
	if (dataC == NULL || dataLen == NULL || dataLenMax == NULL ||
		bytes < 0 || *dataLen < 0 ||
		(int64_t)*dataLen + (int64_t)bytes > (int64_t)INT32_MAX)
		return -1;
	return n25dSaveBufferGrow(dataC, *dataLen, dataLenMax, bytes);
}

static int32_t n25dSavePwlSection(n25dModel* model, int8_t** dataC,
	int32_t* dataLen, int32_t* dataLenMax)
{
	int32_t i, p, k, t, has = 0;
	for (i = 0; i < model->nPartCount; i++)
	{
		n25dPart* part = &model->nPart[i];
		for (p = 0; part->n25dMeshPwl != NULL && p < part->n25dMeshPwlCMAX; p++)
		{
			n25dMeshPwlTrack* track = n25dFilePwlAt(part, p);
			if (track == NULL)
				continue;
			if (p >= model->nParamC || !n25dPwlTrackValid(track, part->pointcount))
				return -1;
			has = 1;
		}
	}
	if (!has)
		return 0;
	if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, (int32_t)sizeof(int32_t)) != 0)
		return -1;
	*dataLen = n25dFileHelperAdd_int32(*dataC, n25FileT_ModelMorphPwl, *dataLen);
	for (i = 0; i < model->nPartCount; i++)
	{
		n25dPart* part = &model->nPart[i];
		for (p = 0; part->n25dMeshPwl != NULL && p < part->n25dMeshPwlCMAX; p++)
		{
			n25dMeshPwlTrack* track = n25dFilePwlAt(part, p);
			if (track == NULL)
				continue;
			if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, 5 * (int32_t)sizeof(int32_t)) != 0)
				return -1;
			*dataLen = n25dFileHelperAdd_int32(*dataC, n25FileT_ModelMorphPwl_next, *dataLen);
			*dataLen = n25dFileHelperAdd_int32(*dataC, i, *dataLen);
			*dataLen = n25dFileHelperAdd_int32(*dataC, p, *dataLen);
			*dataLen = n25dFileHelperAdd_int32(*dataC, track->keyC, *dataLen);
			*dataLen = n25dFileHelperAdd_int32(*dataC, track->pointcount, *dataLen);
			for (k = 0; k < track->keyC; k++)
			{
				if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, (int32_t)sizeof(float)) != 0)
					return -1;
				*dataLen = n25dFileHelperAdd_f32(*dataC, track->values[k], *dataLen);
			}
			for (k = 0; k < track->keyC; k++)
				for (t = 0; t < track->pointcount; t++)
				{
					int64_t at = (int64_t)k * track->pointcount + t;
					if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, 2 * (int32_t)sizeof(float)) != 0)
						return -1;
					*dataLen = n25dFileHelperAdd_f32(*dataC, track->x[at], *dataLen);
					*dataLen = n25dFileHelperAdd_f32(*dataC, track->y[at], *dataLen);
				}
		}
	}
	return 0;
}

static int n25dFileEvaluatorSizeMul(int64_t a, int64_t b, int64_t* out)
{
	if (a <= 0 || b <= 0 || a > INT64_MAX / b)
		return 0;
	*out = a * b;
	return 1;
}

static int n25dFileEvaluatorSizeAdd(int64_t a, int64_t b, int64_t* out)
{
	if (a < 0 || b < 0 || a > INT64_MAX - b)
		return 0;
	*out = a + b;
	return 1;
}

static int n25dFileEvaluatorGridSize(int32_t keyCountA, int32_t keyCountB,
	int32_t pointCount, int64_t* outGrid, int64_t* outPoints,
	int64_t* outXYFloats, int64_t* outFloats)
{
	int64_t keySum;
	if (keyCountA <= 0 || keyCountB <= 0 || pointCount <= 0 ||
		!n25dFileEvaluatorSizeMul(keyCountA, keyCountB, outGrid) ||
		!n25dFileEvaluatorSizeMul(*outGrid, pointCount, outPoints) ||
		!n25dFileEvaluatorSizeMul(*outPoints, 2, outXYFloats) ||
		!n25dFileEvaluatorSizeAdd(keyCountA, keyCountB, &keySum) ||
		!n25dFileEvaluatorSizeAdd(keySum, *outXYFloats, outFloats))
		return 0;
	return 1;
}

static int n25dFileEvaluatorBandValid(const n25dModel* model, const n25dEvaluatorBand* band)
{
	int64_t grid, points, xyFloats, floats;
	if (model == NULL || band == NULL || model->nPart == NULL || model->nParam == NULL ||
		band->part_id < 0 || band->part_id >= model->nPartCount ||
		band->param_id[0] < 0 || band->param_id[0] >= model->nParamC ||
		band->param_id[1] < 0 || band->param_id[1] >= model->nParamC ||
		band->param_id[0] == band->param_id[1] ||
		band->key_count[0] <= 0 || band->key_count[1] <= 0 ||
		band->key_count[0] > (int32_t)N25D_FILE_MAX_MORPH_KEYS ||
		band->key_count[1] > (int32_t)N25D_FILE_MAX_MORPH_KEYS ||
		band->pointcount <= 0 || band->pointcount > (int32_t)N25D_FILE_MAX_POINTS ||
		band->pointcount != model->nPart[band->part_id].pointcount ||
		band->keys[0] == NULL || band->keys[1] == NULL || band->xy == NULL)
		return 0;
	for (int32_t axis = 0; axis < 2; axis++)
		for (int32_t k = 0; k < band->key_count[axis]; k++)
			if (!isfinite((double)band->keys[axis][k]) ||
				(k > 0 && !(band->keys[axis][k - 1] < band->keys[axis][k])))
				return 0;
	if (!n25dFileEvaluatorGridSize(band->key_count[0], band->key_count[1], band->pointcount,
		&grid, &points, &xyFloats, &floats) ||
		(uint64_t)floats > (uint64_t)SIZE_MAX / (uint64_t)sizeof(float) ||
		floats > (int64_t)INT32_MAX / (int64_t)sizeof(float))
		return 0;
	for (int64_t i = 0; i < xyFloats; i++)
		if (!isfinite((double)band->xy[i]))
			return 0;
	return 1;
}

static int32_t n25dSavePhysicsSection(n25dModel* model, int8_t** dataC,
	int32_t* dataLen, int32_t* dataLenMax)
{
	int32_t offset = 0;
	void* payload = NULL;
	int32_t payloadLen = 0;
	if (!model->nPhysicsPresent)
		return 0;
	if (!n25dFilePhysicsValid(model) ||
		n25dPhysicsSerialize(&model->nPhysics, &payload, &payloadLen) != 0)
		return -1;
	if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, 3 * (int32_t)sizeof(int32_t)) != 0)
	{
		free(payload);
		return -1;
	}
	*dataLen = n25dFileHelperAdd_int32(*dataC, n25FileT_ModelPhysics, *dataLen);
	*dataLen = n25dFileHelperAdd_int32(*dataC, n25FileT_ModelPhysics_next, *dataLen);
	*dataLen = n25dFileHelperAdd_int32(*dataC, payloadLen, *dataLen);
	//Grow in bounded chunks; a native definition may exceed MAX_BUFFER.
	while (offset < payloadLen)
	{
		int32_t chunk = payloadLen - offset;
		if (chunk > MAX_BUFFER / 4)
			chunk = MAX_BUFFER / 4;
		if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, chunk) != 0)
		{
			free(payload);
			return -1;
		}
		*dataLen = n25dFileHelperAdd_blob(*dataC, (int8_t*)payload + offset, chunk, *dataLen);
		offset += chunk;
	}
	free(payload);
	return 0;
}

static int32_t n25dSaveEvaluatorSection(n25dModel* model, int8_t** dataC,
	int32_t* dataLen, int32_t* dataLenMax)
{
	int32_t i;
	if (model->nEvaluatorBandC == 0)
		return 0;
	if (model->nEvaluatorBandC < 0 || model->nEvaluatorBand == NULL)
		return -1;
	if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, (int32_t)sizeof(int32_t)) != 0)
		return -1;
	*dataLen = n25dFileHelperAdd_int32(*dataC, n25FileT_ModelEvaluator, *dataLen);
	for (i = 0; i < model->nEvaluatorBandC; i++)
	{
		const n25dEvaluatorBand* band = &model->nEvaluatorBand[i];
		int32_t j;
		int64_t grid, points, xyFloats, floats, payload, bandBytes;
		if (!n25dFileEvaluatorBandValid(model, band))
			return -1;
		for (j = 0; j < i; j++)
			if (model->nEvaluatorBand[j].part_id == band->part_id)
				return -1;
		if (!n25dFileEvaluatorGridSize(band->key_count[0], band->key_count[1], band->pointcount,
			&grid, &points, &xyFloats, &floats) ||
			!n25dFileEvaluatorSizeMul(floats, (int64_t)sizeof(float), &payload) ||
			!n25dFileEvaluatorSizeAdd(7 * (int64_t)sizeof(int32_t), payload, &bandBytes) ||
			bandBytes > (int64_t)INT32_MAX - (int64_t)*dataLen)
			return -1;
		if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, 7 * (int32_t)sizeof(int32_t)) != 0)
			return -1;
		*dataLen = n25dFileHelperAdd_int32(*dataC, n25FileT_ModelEvaluator_next, *dataLen);
		*dataLen = n25dFileHelperAdd_int32(*dataC, band->part_id, *dataLen);
		*dataLen = n25dFileHelperAdd_int32(*dataC, band->param_id[0], *dataLen);
		*dataLen = n25dFileHelperAdd_int32(*dataC, band->param_id[1], *dataLen);
		*dataLen = n25dFileHelperAdd_int32(*dataC, band->key_count[0], *dataLen);
		*dataLen = n25dFileHelperAdd_int32(*dataC, band->key_count[1], *dataLen);
		*dataLen = n25dFileHelperAdd_int32(*dataC, band->pointcount, *dataLen);
		for (j = 0; j < 2; j++)
			for (int32_t k = 0; k < band->key_count[j]; k++)
			{
				if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, (int32_t)sizeof(float)) != 0)
					return -1;
				*dataLen = n25dFileHelperAdd_f32(*dataC, band->keys[j][k], *dataLen);
			}
		{
			for (int64_t k = 0; k < xyFloats; k += 2)
			{
				if (n25dSavePwlReserve(dataC, dataLen, dataLenMax, 2 * (int32_t)sizeof(float)) != 0)
					return -1;
				*dataLen = n25dFileHelperAdd_f32(*dataC, band->xy[k], *dataLen);
				*dataLen = n25dFileHelperAdd_f32(*dataC, band->xy[k + 1], *dataLen);
			}
		}
	}
	return 0;
}

//File operations
FILE* n25dFileOpenA(char* PathA, char const* modeA)
{
	FILE* f_id = NULL;
#if defined(_MSC_VER) && defined(UNICODE)
	wchar_t ModeW[32];
	wchar_t wFilename[2048];
	//65001 UTF8
	if (0 == MultiByteToWideChar(65001, 0, PathA, -1, wFilename, sizeof(wFilename)))
		return 0;
	if (0 == MultiByteToWideChar(65001, 0, modeA, -1, ModeW, sizeof(ModeW)))
		return 0;
#if _MSC_VER >= 1400
	if (0 != _wfopen_s(&f_id, wFilename, ModeW))
		f_id = 0;
#else
	f_id = _wfopen(wFilename, ModeW);
#endif
//C11 safe version
#elif (__STDC_VERSION__ >=201112L && __STDC_LIB_EXT1__ == 1) || _MSC_VER >= 1400
	if (0 != fopen_s(&f_id, PathA, modeA))
		f_id = NULL;
#else
	f_id = fopen(PathA, modeA);
#endif
	return f_id;
}
int32_t n25dFileWrite(FILE* in_file, int8_t* in_data, int32_t in_dataLen)
{
	if (fwrite(in_data, sizeof(int8_t), in_dataLen, in_file) != in_dataLen)	
		return -1;
	
	return 0;
}
int8_t* n25dFileRead(FILE* in_file, int32_t* out_dataLen)
{
	if (in_file == NULL)
	{
		*out_dataLen = 0;
		return NULL;
	}
	//get file size
	if (fseek(in_file, 0, SEEK_END) != 0)
	{
		*out_dataLen = 0;
		return NULL;
	}
	long fileSize = ftell(in_file);
	rewind(in_file);
	if (fileSize < 0 || fileSize > (long)INT32_MAX)
	{
		*out_dataLen = 0;
		return NULL;
	}
	if (fileSize == 0)
	{
		*out_dataLen = 0;
		return NULL;
	}
	//allocate memory based on file size
	int8_t* dataC = (int8_t*)malloc((size_t)fileSize * sizeof(int8_t));
	if (dataC == NULL)
	{
		*out_dataLen = 0;
		return NULL;
	}
	if (fread(dataC, sizeof(int8_t), (size_t)fileSize, in_file) != (size_t)fileSize)
	{
		free(dataC);
		*out_dataLen = 0;
		return NULL;
	}
	*out_dataLen = (int32_t)fileSize;
	return dataC;
}
int32_t n25dFileClose(FILE* in_file)
{
	return fclose(in_file);
}

//Saving
int32_t n25dSaveToFileA(n25dModel* p_n25dModel, char* PathA)
{
	int32_t dataLen = 0;
	int8_t* dataC = n25dSaveToMemory(p_n25dModel, &dataLen);
	if (dataC == NULL)
		return -1;

	FILE* f_id = n25dFileOpenA(PathA, "wb");
	if (f_id == NULL)
	{
		free(dataC);
		return -1;
	}

	if (n25dFileWrite(f_id, dataC, dataLen) != 0)
	{
		free(dataC);
		n25dFileClose(f_id);
		return -1;
	}

	int32_t rc = n25dFileClose(f_id);
	free(dataC);
	return rc;
}
int8_t* n25dSaveToMemory(n25dModel* p_n25dModel, int32_t* out_dataLen)
{
	//Serialize data
	int8_t* dataC = NULL;
	int32_t dataLen = 0;
	int32_t dataLenMax = 0;
	if (out_dataLen == NULL)
		return NULL;
	*out_dataLen = 0;
	if (!n25dSavePartsValid(p_n25dModel) || !n25dFilePhysicsValid(p_n25dModel))
		return NULL;
	if (dataC == NULL)//allocate memory
		dataC = n25dMemoryDynHelper(dataC, sizeof(int8_t), &dataLenMax, MAX_BUFFER);
	if (dataC == NULL)
		return dataC;

	//Serialize header information
	n25dFileHeader Header; 
	Header.n25dIdentify = htofl(n25dSignature);
	Header.n25dFileVersion = htofl(n25dVersionFile);
	Header.n25dModelPartCount = htofl(p_n25dModel->nPartCount);
	Header.n25dModelParamCount = htofl(p_n25dModel->nParamC);
	Header.n25dModelPoseCount = htofl(p_n25dModel->nPoseC);
	int32_t headersize = sizeof(Header);
	dataLen = n25dFileHelperAdd_blob(dataC, &Header, headersize, dataLen);

	//Begin marker: first token of the stream (symmetric with the EOF terminator)
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_Begin, dataLen);

	//Next block (ModelName)
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelName, dataLen);
	char* ModelName = p_n25dModel->nModelName;
	uint32_t ModelNameLen = p_n25dModel->nModelNameLen;
	assert(ModelNameLen < (uint32_t)MAX_MODEL_NAME); //Name it's too long
	//ModelNameLen - may be NULL if ModelName not presented
	dataLen = n25dFileHelperAdd_int32(dataC, ModelNameLen, dataLen);
	if(ModelNameLen != (uint32_t)0)
		dataLen = n25dFileHelperAdd_blob(dataC, ModelName, (int32_t)ModelNameLen, dataLen);
	//Next block (Params)
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelParams, dataLen);
	for (int i = 0; i < p_n25dModel->nParamC; i++)
	{
		if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
		dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelParam_next, dataLen);
		//v2: name_len + name + def/min/max
		int32_t name_len = p_n25dModel->nParam[i].name_len;
		dataLen = n25dFileHelperAdd_int32(dataC, name_len, dataLen);
		if (name_len > 0)
			dataLen = n25dFileHelperAdd_blob(dataC, p_n25dModel->nParam[i].name, name_len, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nParam[i].param_def, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nParam[i].param_min, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nParam[i].param_max, dataLen);
	}
	//Next block (Parts)
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelParts, dataLen);
	for (int i=0;i<p_n25dModel->nPartCount;i++)
	{
		//Next block (Part)
		dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelPart_next, dataLen);
		if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;

		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].pointcount, dataLen); //Vertex count
		//texture?
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].DrawOrder, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].x, dataLen); //x
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].y, dataLen); //y
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].z, dataLen); //z
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].width, dataLen);	//canvas width
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].height, dataLen);	//canvas height
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].anchor_x, dataLen);	
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].anchor_y, dataLen);
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].ParentPartID, dataLen); //rotation parents
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].ParentPartIDC, dataLen); //rotation parents counter

		//Mesh
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.pointcount, dataLen);
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.DrawOrder, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.u, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.v, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.u_end, dataLen);
		dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.v_end, dataLen);
		for (int i2 = 0; i2 < p_n25dModel->nPart[i].pointcount; i2++)
		{
			if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.x[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.y[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.z[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.r[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.g[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.b[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.a[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.tu[i2], dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshOrigin.tv[i2], dataLen);
		}
		//Params for mesh
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPart[i].n25dMeshParamC, dataLen);
		for (int i2 = 0; i2 < p_n25dModel->nPart[i].n25dMeshParamC; i2++)
		{
			for (int i3 = 0; i3 < p_n25dModel->nPart[i].n25dMeshOrigin.pointcount; i3++)
			{
				if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
				dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshParam[i2].x_hi[i3], dataLen);
				dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshParam[i2].x_low[i3], dataLen);
				dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshParam[i2].y_hi[i3], dataLen);
				dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshParam[i2].y_low[i3], dataLen);
			}
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshParam[i2].angle_hi, dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPart[i].n25dMeshParam[i2].angle_low, dataLen);
		}
		//Part texture id (file version 2)
		if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
		dataLen = n25dFileHelperAdd_int32(dataC, (int32_t)p_n25dModel->nPart[i].TextureID.id, dataLen);
	}

	//Next block (Poses)
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelPoses, dataLen);
	for (int i = 0; i < p_n25dModel->nPoseC; i++)
	{
		if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
		dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelPose_next, dataLen);
		int32_t name_len = p_n25dModel->nPose[i].name_len;
		dataLen = n25dFileHelperAdd_int32(dataC, name_len, dataLen);
		if (name_len > 0)
			dataLen = n25dFileHelperAdd_blob(dataC, p_n25dModel->nPose[i].name, name_len, dataLen);
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPose[i].entryC, dataLen);
		for (int i2 = 0; i2 < p_n25dModel->nPose[i].entryC; i2++)
		{
			if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
			dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nPose[i].entries[i2].param_id, dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, p_n25dModel->nPose[i].entries[i2].value, dataLen);
		}
	}

	//Next block (Motions)
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelMotions, dataLen);
	for (int i = 0; i < p_n25dModel->nMotionC; i++)
	{
		if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
		dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelMotion_next, dataLen);
		int32_t name_len = p_n25dModel->nMotion[i].name_len;
		dataLen = n25dFileHelperAdd_int32(dataC, name_len, dataLen);
		if (name_len > 0)
			dataLen = n25dFileHelperAdd_blob(dataC, p_n25dModel->nMotion[i].name, name_len, dataLen);
		dataLen = n25dFileHelperAdd_int32(dataC, p_n25dModel->nMotion[i].curveC, dataLen);
		for (int i2 = 0; i2 < p_n25dModel->nMotion[i].curveC; i2++)
		{
			n25dMotionCurve* c = &p_n25dModel->nMotion[i].curves[i2];
			if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
			dataLen = n25dFileHelperAdd_int32(dataC, c->param_id, dataLen);
			dataLen = n25dFileHelperAdd_int32(dataC, c->keyC, dataLen);
			for (int i3 = 0; i3 < c->keyC; i3++)
			{
				if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
				//Fixed 28-byte key block: time + value + ease + 4 bz floats (always stored, 0 for linear)
				dataLen = n25dFileHelperAdd_f32(dataC, c->keys[i3].time, dataLen);
				dataLen = n25dFileHelperAdd_f32(dataC, c->keys[i3].value, dataLen);
				dataLen = n25dFileHelperAdd_int32(dataC, c->keys[i3].ease, dataLen);
				for (int i4 = 0; i4 < 4; i4++)
					dataLen = n25dFileHelperAdd_f32(dataC, c->keys[i3].bz[i4], dataLen);
			}
		}
	}

	//Optional per-part render state after all motion blocks. Default parts add no bytes.
	int32_t has_part_state = 0;
	for (int i = 0; i < p_n25dModel->nPartCount; i++)
	{
		if (!n25dPartStateIsDefault(&p_n25dModel->nPart[i]))
		{
			has_part_state = 1;
			break;
		}
	}
	if (has_part_state)
	{
		if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
		dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelPartState, dataLen);
		for (int i = 0; i < p_n25dModel->nPartCount; i++)
		{
			n25dPart* part = &p_n25dModel->nPart[i];
			if (n25dPartStateIsDefault(part))
				continue;
			if (n25dSaveBufferGrow(&dataC, dataLen, &dataLenMax, 0) != 0) goto savefail;
			dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_ModelPartState_next, dataLen);
			dataLen = n25dFileHelperAdd_int32(dataC, i, dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, part->alpha_base, dataLen);
			dataLen = n25dFileHelperAdd_int32(dataC, part->visible ? 1 : 0, dataLen);
			dataLen = n25dFileHelperAdd_int32(dataC, part->alpha_param_id, dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, part->alpha_scale, dataLen);
			dataLen = n25dFileHelperAdd_f32(dataC, part->alpha_offset, dataLen);
		}
	}

	if (n25dSavePwlSection(p_n25dModel, &dataC, &dataLen, &dataLenMax) != 0)
		goto savefail;
	if (n25dSaveEvaluatorSection(p_n25dModel, &dataC, &dataLen, &dataLenMax) != 0)
		goto savefail;
	if (n25dSavePhysicsSection(p_n25dModel, &dataC, &dataLen, &dataLenMax) != 0)
		goto savefail;
	if (n25dSavePwlReserve(&dataC, &dataLen, &dataLenMax, (int32_t)sizeof(int32_t)) != 0)
		goto savefail;
	dataLen = n25dFileHelperAdd_int32(dataC, n25FileT_EOF, dataLen);
	*out_dataLen = dataLen;
	return dataC;

savefail:
	*out_dataLen = 0;
	free(dataC);
	return NULL;
}
//Loading
//Semantic marker sections (layout-independent). The on-disk marker value
//depends on the file version: v2 uses the n25FileT values (Begin first, EOF
//last); v1 uses the original numbering (no Begin, EOF == 5).
enum n25ParseSection
{
	N25PS_BEGIN = 0,
	N25PS_NAME,
	N25PS_PARTS,
	N25PS_PART_NEXT,
	N25PS_PARAMS,
	N25PS_PARAM_NEXT,
	N25PS_POSES,
	N25PS_POSE_NEXT,
	N25PS_PART_STATE,
	N25PS_PART_STATE_NEXT,
	N25PS_GROUPS, // reserved section start (no payload yet)
	N25PS_MOTIONS,// section start (no payload); motion blocks follow as N25PS_MOTION_NEXT
	N25PS_MOTION_NEXT,
	N25PS_MORPH_PWL,
	N25PS_MORPH_PWL_NEXT,
	N25PS_EVALUATOR,
	N25PS_EVALUATOR_NEXT,
	N25PS_PHYSICS,
	N25PS_PHYSICS_NEXT,
	N25PS_EOF,
};
static int32_t n25dMarkerToSection(int32_t raw, int8_t isV2)
{
	if (isV2)
	{
		switch (raw)
		{
		case (int32_t)n25FileT_Begin:          return N25PS_BEGIN;
		case (int32_t)n25FileT_ModelName:      return N25PS_NAME;
		case (int32_t)n25FileT_ModelParts:     return N25PS_PARTS;
		case (int32_t)n25FileT_ModelPart_next: return N25PS_PART_NEXT;
		case (int32_t)n25FileT_ModelParams:    return N25PS_PARAMS;
		case (int32_t)n25FileT_ModelParam_next:return N25PS_PARAM_NEXT;
		case (int32_t)n25FileT_ModelPoses:     return N25PS_POSES;
		case (int32_t)n25FileT_ModelPose_next: return N25PS_POSE_NEXT;
		case (int32_t)n25FileT_ModelPartState:      return N25PS_PART_STATE;
		case (int32_t)n25FileT_ModelPartState_next: return N25PS_PART_STATE_NEXT;
		case (int32_t)n25FileT_ModelGroups:    return N25PS_GROUPS;
		case (int32_t)n25FileT_ModelMotions:   return N25PS_MOTIONS;
		case (int32_t)n25FileT_ModelMotion_next: return N25PS_MOTION_NEXT;
		case (int32_t)n25FileT_ModelMorphPwl:      return N25PS_MORPH_PWL;
		case (int32_t)n25FileT_ModelMorphPwl_next: return N25PS_MORPH_PWL_NEXT;
		case (int32_t)n25FileT_ModelEvaluator:      return N25PS_EVALUATOR;
		case (int32_t)n25FileT_ModelEvaluator_next: return N25PS_EVALUATOR_NEXT;
		case (int32_t)n25FileT_ModelPhysics:      return N25PS_PHYSICS;
		case (int32_t)n25FileT_ModelPhysics_next: return N25PS_PHYSICS_NEXT;
		case (int32_t)n25FileT_EOF:            return N25PS_EOF;
		default:                               return -1; // unknown marker
		}
	}
	// v1 (original numbering)
	switch (raw)
	{
	case 0: return N25PS_NAME;
	case 1: return N25PS_PARTS;
	case 2: return N25PS_PART_NEXT;
	case 3: return N25PS_PARAMS;
	case 4: return N25PS_PARAM_NEXT;
	case 5: return N25PS_EOF;
	default: return -1;
	}
}
int32_t n25dLoadFromFileA(n25dModel** p_n25dModel, char* PathA)
{
	if (p_n25dModel == NULL)
		return -1;
	*p_n25dModel = NULL;

	int32_t dataLen = 0;
	FILE* f_id = n25dFileOpenA(PathA, "rb");
	if (f_id == NULL)
		return -1;

	int8_t* dataC = n25dFileRead(f_id, &dataLen);
	n25dFileClose(f_id);
	if (dataC == NULL)
		return -1;

	*p_n25dModel = n25dLoadFromMemory(dataC, dataLen);
	free(dataC);
	return (*p_n25dModel != NULL) ? 0 : -1;
}

static int32_t n25dLoadPwlBlock(n25dModel* model, int8_t* dataC,
	int32_t* dataLen, int32_t dataLenMax)
{
	int32_t part_id = 0, param_id = 0, keyC = 0, pointcount = 0;
	int32_t k, t, rc = -1;
	n25dPart* part;
	float* storage = NULL;
	float* values;
	float* x;
	float* y;
	int64_t points, total, payload;
	if ((int64_t)*dataLen + 4 * (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
		return -1;
	*dataLen = n25dFileHelperGet_int32(dataC, &part_id, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &param_id, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &keyC, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &pointcount, *dataLen);
	if (part_id < 0 || part_id >= model->nPartCount)
		return -1;
	part = &model->nPart[part_id];
	if (param_id < 0 || param_id >= model->nParamC ||
		keyC <= 0 || keyC > (int32_t)N25D_FILE_MAX_MORPH_KEYS ||
		pointcount <= 0 || pointcount > (int32_t)N25D_FILE_MAX_POINTS ||
		pointcount != part->pointcount)
		return -1;
	if (part->n25dMeshPwl != NULL && param_id < part->n25dMeshPwlCMAX &&
		part->n25dMeshPwl[param_id] != NULL)
		return -1;
	points = (int64_t)keyC * (int64_t)pointcount;
	total = (int64_t)keyC + 2 * points;
	payload = total * (int64_t)sizeof(float);
	if ((int64_t)*dataLen + payload > (int64_t)dataLenMax || total <= 0 ||
		(uint64_t)total > (uint64_t)((size_t)-1) / (uint64_t)sizeof(float))
		return -1;
	storage = (float*)malloc((size_t)total * sizeof(float));
	if (storage == NULL)
		return -1;
	values = storage;
	x = values + keyC;
	y = x + points;
	for (k = 0; k < keyC; k++)
	{
		*dataLen = n25dFileHelperGet_f32(dataC, &values[k], *dataLen);
		if (!isfinite((double)values[k]) ||
			(k > 0 && !(values[k - 1] < values[k])))
			goto done;
	}
	for (k = 0; k < keyC; k++)
		for (t = 0; t < pointcount; t++)
		{
			int64_t at = (int64_t)k * pointcount + t;
			*dataLen = n25dFileHelperGet_f32(dataC, &x[at], *dataLen);
			*dataLen = n25dFileHelperGet_f32(dataC, &y[at], *dataLen);
			if (!isfinite((double)x[at]) || !isfinite((double)y[at]))
				goto done;
		}
	if (n25dPartSetParamVertexPosPwl(model, part_id, param_id,
		values, keyC, x, y) != 0)
		goto done;
	rc = 0;
done:
	free(storage);
	return rc;
}

static int32_t n25dLoadEvaluatorBlock(n25dModel* model, int8_t* dataC,
	int32_t* dataLen, int32_t dataLenMax)
{
	int32_t part_id = 0, param_a = 0, param_b = 0;
	int32_t key_count_a = 0, key_count_b = 0, pointcount = 0;
	int32_t rc = -1;
	int64_t grid, points, xyFloats, floats, payload;
	float* storage = NULL;
	float* keys_a;
	float* keys_b;
	float* xy;
	if ((int64_t)*dataLen + 6 * (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
		return -1;
	*dataLen = n25dFileHelperGet_int32(dataC, &part_id, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &param_a, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &param_b, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &key_count_a, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &key_count_b, *dataLen);
	*dataLen = n25dFileHelperGet_int32(dataC, &pointcount, *dataLen);
	if (part_id < 0 || part_id >= model->nPartCount || model->nPart == NULL ||
		param_a < 0 || param_a >= model->nParamC || param_b < 0 || param_b >= model->nParamC ||
		param_a == param_b || key_count_a <= 0 || key_count_b <= 0 ||
		key_count_a > (int32_t)N25D_FILE_MAX_MORPH_KEYS ||
		key_count_b > (int32_t)N25D_FILE_MAX_MORPH_KEYS ||
		pointcount <= 0 || pointcount > (int32_t)N25D_FILE_MAX_POINTS ||
		pointcount != model->nPart[part_id].pointcount)
		return -1;
	if (!n25dFileEvaluatorGridSize(key_count_a, key_count_b, pointcount,
		&grid, &points, &xyFloats, &floats) ||
		!n25dFileEvaluatorSizeMul(floats, (int64_t)sizeof(float), &payload) ||
		payload <= 0 || (uint64_t)floats > (uint64_t)SIZE_MAX / (uint64_t)sizeof(float) ||
		(int64_t)*dataLen > (int64_t)dataLenMax ||
		payload > (int64_t)dataLenMax - (int64_t)*dataLen)
		return -1;
	storage = (float*)malloc((size_t)floats * sizeof(float));
	if (storage == NULL)
		return -1;
	keys_a = storage;
	keys_b = keys_a + key_count_a;
	xy = keys_b + key_count_b;
	for (int32_t k = 0; k < key_count_a; k++)
		*dataLen = n25dFileHelperGet_f32(dataC, &keys_a[k], *dataLen);
	for (int32_t k = 0; k < key_count_b; k++)
		*dataLen = n25dFileHelperGet_f32(dataC, &keys_b[k], *dataLen);
	for (int64_t k = 0; k < xyFloats; k++)
		*dataLen = n25dFileHelperGet_f32(dataC, &xy[k], *dataLen);
	if (n25dModelAddEvaluatorBand(model, part_id, param_a, param_b,
		keys_a, key_count_a, keys_b, key_count_b, xy, pointcount) == 0)
		rc = 0;
	free(storage);
	return rc;
}

n25dModel* n25dLoadFromMemory(int8_t* dataC, int32_t dataLenMax)
{
	int32_t dataLen = 0;
	n25dModel* p_n25dModel = NULL;

	if (dataC == NULL || dataLenMax < (int32_t)sizeof(n25dFileHeader))
		return NULL;

	//Get Header information
	n25dFileHeader Header;
	memset(&Header, 0, sizeof(n25dFileHeader));
	dataLen = n25dFileHelperGet_blob(dataC, &Header, sizeof(Header), dataLen);
	Header.n25dIdentify = (int32_t)ftohl((uint32_t)Header.n25dIdentify);
	Header.n25dFileVersion = (int32_t)ftohl((uint32_t)Header.n25dFileVersion);
	Header.n25dModelPartCount = (int32_t)ftohl((uint32_t)Header.n25dModelPartCount);
	Header.n25dModelParamCount = (int32_t)ftohl((uint32_t)Header.n25dModelParamCount);
	Header.n25dModelPoseCount = (int32_t)ftohl((uint32_t)Header.n25dModelPoseCount);

	//Verify signature and file version (v1 files are still readable, they just have no texture ids)
	if (Header.n25dIdentify != (int32_t)n25dSignature)
		return NULL;
	if (Header.n25dFileVersion < 1 || Header.n25dFileVersion > (int32_t)n25dVersionFile)
		return NULL;

	//Create new model
	p_n25dModel = n25dModelNew((float)0.0f, (float)0.0f);
	if (p_n25dModel == NULL)
		return NULL;

	//Get blocks
	int8_t isV2 = (Header.n25dFileVersion == 2);
	int8_t firstMarker = 1;
	int8_t sawBegin = 0;
	int8_t sawEOF = 0;
	int32_t part_state_blocks = 0;
	int64_t pwl_blocks = 0;
	int8_t saw_pwl_start = 0;
	int64_t evaluator_blocks = 0;
	int8_t saw_evaluator_start = 0;
	int8_t saw_physics_start = 0;
	int8_t saw_physics_payload = 0;

	while ((int64_t)dataLen + (int64_t)sizeof(int32_t) <= (int64_t)dataLenMax)
	{
		int32_t raw_marker = 0;
		dataLen = n25dFileHelperGet_int32(dataC, &raw_marker, dataLen);
		int32_t sec = n25dMarkerToSection(raw_marker, isV2);
		if (sec == N25PS_BEGIN)
		{
			//Begin must be the very first marker of the stream, exactly once
			if (!firstMarker || sawBegin)
				goto fail;
			sawBegin = 1;
			firstMarker = 0;
			continue;
		}
		firstMarker = 0;
		if (sec == N25PS_EOF)
		{
			//EOF must be the last token of the stream (trailing data is rejected after the loop)
			sawEOF = 1;
			break;
		}
		switch (sec)
		{
			case N25PS_NAME: //ModelName block
			{
				//Check string length
				if ((int64_t)dataLen + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nModelNameLen, dataLen);
				if (p_n25dModel->nModelNameLen < 0 || p_n25dModel->nModelNameLen > (int32_t)MAX_MODEL_NAME ||
					(int64_t)dataLen + p_n25dModel->nModelNameLen > (int64_t)dataLenMax)
					goto fail;
				if (p_n25dModel->nModelNameLen != 0)
				{
					//Get name
					char ModelName[MAX_MODEL_NAME + 1];
					dataLen = n25dFileHelperGet_blob(dataC, ModelName, p_n25dModel->nModelNameLen, dataLen);
					n25dModelSetName(p_n25dModel, ModelName, p_n25dModel->nModelNameLen);
				}
				else
				{
					//No name present
					free(p_n25dModel->nModelName);
					p_n25dModel->nModelName = NULL;
					p_n25dModel->nModelNameLen = (int32_t)0;
				}
				break;
			}
			case N25PS_PARAM_NEXT: //ModelParam block
			{
				if (Header.n25dFileVersion == 1)
				{
					//v1: cur + min + max (unnamed)
					if ((int64_t)dataLen + 3 * (int32_t)sizeof(float) > (int64_t)dataLenMax)
						goto fail;
					float param_cur, param_min, param_max;
					dataLen = n25dFileHelperGet_f32(dataC, &param_cur, dataLen);
					dataLen = n25dFileHelperGet_f32(dataC, &param_min, dataLen);
					dataLen = n25dFileHelperGet_f32(dataC, &param_max, dataLen);
					if (n25dModelParamNew(p_n25dModel, NULL, 0, param_cur, param_min, param_max) < 0)
						goto fail;
				}
				else
				{
					//v2: name_len + name + def + min + max
					if ((int64_t)dataLen + (int32_t)sizeof(int32_t) > (int64_t)dataLenMax)
						goto fail;
					int32_t name_len = 0;
					dataLen = n25dFileHelperGet_int32(dataC, &name_len, dataLen);
					if (name_len < 0 || name_len > (int32_t)MAX_PARAM_NAME)
						goto fail;
					if ((int64_t)dataLen + name_len + 3 * (int32_t)sizeof(float) > (int64_t)dataLenMax)
						goto fail;
					char name_buf[MAX_PARAM_NAME + 1];
					if (name_len > 0)
					{
						dataLen = n25dFileHelperGet_blob(dataC, name_buf, name_len, dataLen);
						name_buf[name_len] = '\0';
					}
					float param_def, param_min, param_max;
					dataLen = n25dFileHelperGet_f32(dataC, &param_def, dataLen);
					dataLen = n25dFileHelperGet_f32(dataC, &param_min, dataLen);
					dataLen = n25dFileHelperGet_f32(dataC, &param_max, dataLen);
					if (n25dModelParamNew(p_n25dModel, name_buf, name_len, param_def, param_min, param_max) < 0)
						goto fail;
				}
				break;
			}
			case N25PS_PART_NEXT: //ModelParts block
			{
				if ((int64_t)dataLen + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				int32_t tmp_id = n25dPartNew(p_n25dModel, n25dTexture_id((uint32_t)0), 0.0f, 0.0f, 0.0f, 0.0f); // fill with default values
				if (tmp_id < 0)
					goto fail;
				int32_t cur_part = p_n25dModel->nPartCount-1;
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nPart[cur_part].pointcount, dataLen); //Vertex count
				int32_t part_points = p_n25dModel->nPart[cur_part].pointcount;
				if (part_points <= 0 || part_points > (int32_t)N25D_FILE_MAX_POINTS)
					goto fail;
				//Remaining fixed fields (16 ints) + vertex payload must fit (int64 to avoid wrap on big buffers)
				if ((int64_t)dataLen + 16 * (int64_t)sizeof(int32_t) + (int64_t)part_points * 9 * (int64_t)sizeof(float) > (int64_t)dataLenMax)
					goto fail;
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nPart[cur_part].DrawOrder, dataLen);
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].x, dataLen); //x
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].y, dataLen); //y
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].z, dataLen); //z
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].width, dataLen);	//canvas width
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].height, dataLen);	//canvas height
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].anchor_x, dataLen);
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].anchor_y, dataLen);
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nPart[cur_part].ParentPartID, dataLen); //rotation parents
				if (p_n25dModel->nPart[cur_part].ParentPartID < 0 || p_n25dModel->nPart[cur_part].ParentPartID >= p_n25dModel->nPartCount)
					goto fail;
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nPart[cur_part].ParentPartIDC, dataLen); //rotation parents counter

				//Mesh (Copy data also to transform mesh)
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.pointcount, dataLen);
				if (p_n25dModel->nPart[cur_part].n25dMeshOrigin.pointcount != part_points)
					goto fail;
				p_n25dModel->nPart[cur_part].n25dMeshTransform.pointcount = p_n25dModel->nPart[cur_part].n25dMeshOrigin.pointcount;
				dataLen = n25dFileHelperGet_int32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.DrawOrder, dataLen);
				p_n25dModel->nPart[cur_part].n25dMeshTransform.DrawOrder = p_n25dModel->nPart[cur_part].n25dMeshOrigin.DrawOrder;
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.u, dataLen);
				p_n25dModel->nPart[cur_part].n25dMeshTransform.u = p_n25dModel->nPart[cur_part].n25dMeshOrigin.u;
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.v, dataLen);
				p_n25dModel->nPart[cur_part].n25dMeshTransform.v = p_n25dModel->nPart[cur_part].n25dMeshOrigin.v;
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.u_end, dataLen);
				p_n25dModel->nPart[cur_part].n25dMeshTransform.u_end = p_n25dModel->nPart[cur_part].n25dMeshOrigin.u_end;
				dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.v_end, dataLen);
				p_n25dModel->nPart[cur_part].n25dMeshTransform.v_end = p_n25dModel->nPart[cur_part].n25dMeshOrigin.v_end;
				//reallocate memory for all meshes
				n25dMeshReallocateMemory(&p_n25dModel->nPart[cur_part].n25dMeshOrigin, p_n25dModel->nPart[cur_part].n25dMeshOrigin.pointcount);
				n25dMeshReallocateMemory(&p_n25dModel->nPart[cur_part].n25dMeshTransform, p_n25dModel->nPart[cur_part].n25dMeshTransform.pointcount);
				if (!n25dMeshAllArraysAllocated(&p_n25dModel->nPart[cur_part].n25dMeshOrigin) ||
					!n25dMeshAllArraysAllocated(&p_n25dModel->nPart[cur_part].n25dMeshTransform))
					goto fail;
				//Get vertex data
				for (int i2 = 0; i2 < p_n25dModel->nPart[cur_part].pointcount; i2++)
				{
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.x[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.x[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.x[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.y[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.y[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.y[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.z[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.z[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.z[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.r[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.r[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.r[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.g[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.g[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.g[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.b[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.b[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.b[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.a[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.a[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.a[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.tu[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.tu[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.tu[i2];
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshOrigin.tv[i2], dataLen);
					p_n25dModel->nPart[cur_part].n25dMeshTransform.tv[i2] = p_n25dModel->nPart[cur_part].n25dMeshOrigin.tv[i2];
				}
				//Params for mesh
				int32_t MeshParamCount = 0;
				if ((int64_t)dataLen + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				dataLen = n25dFileHelperGet_int32(dataC, &MeshParamCount, dataLen);
				if (MeshParamCount < 0 || MeshParamCount > (int32_t)N25D_FILE_MAX_PART_PARAMS)
					goto fail;
				//Each param: 4 floats per vertex + 2 angle floats, plus texture id on version 2 (int64 to avoid wrap)
				if ((int64_t)dataLen + (int64_t)MeshParamCount * ((int64_t)part_points * 4 * (int64_t)sizeof(float) + 2 * (int64_t)sizeof(float)) +
					(Header.n25dFileVersion >= 2 ? (int64_t)sizeof(int32_t) : 0) > (int64_t)dataLenMax)
					goto fail;
				for (int i2 = 0; i2 < MeshParamCount; i2++)
				{
					if (n25dPartParamNew(&p_n25dModel->nPart[cur_part]) != 0)
						goto fail;
					for (int i3 = 0; i3 < p_n25dModel->nPart[cur_part].n25dMeshOrigin.pointcount; i3++)
					{
						dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshParam[i2].x_hi[i3], dataLen);
						dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshParam[i2].x_low[i3], dataLen);
						dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshParam[i2].y_hi[i3], dataLen);
						dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshParam[i2].y_low[i3], dataLen);
					}
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshParam[i2].angle_hi, dataLen);
					dataLen = n25dFileHelperGet_f32(dataC, &p_n25dModel->nPart[cur_part].n25dMeshParam[i2].angle_low, dataLen);
				}
				//Part texture id (file version 2)
				if (Header.n25dFileVersion >= 2)
				{
					if ((int64_t)dataLen + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
						goto fail;
					int32_t tex = 0;
					dataLen = n25dFileHelperGet_int32(dataC, &tex, dataLen);
					p_n25dModel->nPart[cur_part].TextureID = n25dTexture_id((uint32_t)tex);
				}
				break;
			}

			case N25PS_MORPH_PWL: //Optional PWL section start (no payload)
				if (saw_pwl_start)
					goto fail;
				saw_pwl_start = 1;
				break;

			case N25PS_MORPH_PWL_NEXT: //One part/parameter PWL track
				if (!saw_pwl_start ||
					pwl_blocks >= (int64_t)p_n25dModel->nPartCount * p_n25dModel->nParamC)
					goto fail;
				if (n25dLoadPwlBlock(p_n25dModel, dataC, &dataLen, dataLenMax) != 0)
					goto fail;
				pwl_blocks++;
				break;

			case N25PS_EVALUATOR: //Optional two-parameter evaluator section start
				if (saw_evaluator_start)
					goto fail;
				saw_evaluator_start = 1;
				break;

			case N25PS_EVALUATOR_NEXT: //One part/two-parameter evaluator grid
				if (!saw_evaluator_start || evaluator_blocks >= p_n25dModel->nPartCount)
					goto fail;
				if (n25dLoadEvaluatorBlock(p_n25dModel, dataC, &dataLen, dataLenMax) != 0)
					goto fail;
				evaluator_blocks++;
				break;

			case N25PS_PHYSICS: //Optional self-contained definition section
				if (saw_physics_start)
					goto fail;
				saw_physics_start = 1;
				break;

			case N25PS_PHYSICS_NEXT: //One length-prefixed native definition payload
			{
				int32_t physicsLen = 0;
				if (!saw_physics_start || saw_physics_payload || p_n25dModel->nPhysicsPresent ||
					(int64_t)dataLen + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				dataLen = n25dFileHelperGet_int32(dataC, &physicsLen, dataLen);
				if (physicsLen <= 0 || physicsLen > N25D_MAX_PHYSICS_BYTES ||
					(int64_t)dataLen + (int64_t)physicsLen > (int64_t)dataLenMax)
					goto fail;
				//The native decoder checks the envelope, every count, every scalar,
				//string bounds, exact payload consumption, and semantic invariants.
				if (n25dModelSetPhysicsBinary(p_n25dModel, dataC + dataLen, physicsLen) != 0)
					goto fail;
				dataLen += physicsLen;
				saw_physics_payload = 1;
				break;
			}

			case N25PS_PART_STATE_NEXT: //Optional per-part render state (v2)
			{
				//Bound streaming state blocks by part count to limit hostile allocations.
				if (part_state_blocks >= p_n25dModel->nPartCount)
					goto fail;
				if ((int64_t)dataLen + 6 * (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				int32_t part_id = 0, visible = 0, alpha_param_id = -1;
				float base_alpha = 1.0f, alpha_scale = 0.0f, alpha_offset = 0.0f;
				dataLen = n25dFileHelperGet_int32(dataC, &part_id, dataLen);
				dataLen = n25dFileHelperGet_f32(dataC, &base_alpha, dataLen);
				dataLen = n25dFileHelperGet_int32(dataC, &visible, dataLen);
				dataLen = n25dFileHelperGet_int32(dataC, &alpha_param_id, dataLen);
				dataLen = n25dFileHelperGet_f32(dataC, &alpha_scale, dataLen);
				dataLen = n25dFileHelperGet_f32(dataC, &alpha_offset, dataLen);
				if (part_id < 0 || part_id >= p_n25dModel->nPartCount ||
					(visible != 0 && visible != 1) ||
					alpha_param_id < -1 || alpha_param_id >= p_n25dModel->nParamC ||
					!isfinite(base_alpha) || !isfinite(alpha_scale) || !isfinite(alpha_offset))
					goto fail;
				if (n25dPartSetAlpha(p_n25dModel, part_id, base_alpha) < 0 ||
					n25dPartSetAlphaParam(p_n25dModel, part_id, alpha_param_id, alpha_scale, alpha_offset) < 0 ||
					n25dPartSetVisibility(p_n25dModel, part_id, visible) < 0)
					goto fail;
				part_state_blocks++;
				break;
			}

			case N25PS_POSE_NEXT: //ModelPose block (v2)
			{
				//Bound streaming pose count by the header: reject an extra pose marker
				//before it allocates (v1 files have count 0 and no pose markers by design)
				if (Header.n25dModelPoseCount >= 0 && p_n25dModel->nPoseC >= Header.n25dModelPoseCount)
					goto fail;
				if ((int64_t)dataLen + (int32_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				int32_t name_len = 0;
				dataLen = n25dFileHelperGet_int32(dataC, &name_len, dataLen);
				if (name_len < 0 || name_len > (int32_t)MAX_POSE_NAME)
					goto fail;
				if ((int64_t)dataLen + name_len + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				char name_buf[MAX_POSE_NAME + 1];
				if (name_len > 0)
				{
					dataLen = n25dFileHelperGet_blob(dataC, name_buf, name_len, dataLen);
					name_buf[name_len] = '\0';
				}
				int32_t entry_count = 0;
				dataLen = n25dFileHelperGet_int32(dataC, &entry_count, dataLen);
				if (entry_count < 0 || entry_count > (int32_t)N25D_FILE_MAX_POSE_ENTRIES)
					goto fail;
				//Each entry: param_id (i32) + value (f32) (int64 to avoid wrap on big buffers)
				if ((int64_t)dataLen + (int64_t)entry_count * ((int64_t)sizeof(int32_t) + (int64_t)sizeof(float)) > (int64_t)dataLenMax)
					goto fail;
				int32_t pose_id = n25dModelPoseNew(p_n25dModel, name_buf, name_len);
				if (pose_id < 0)
					goto fail;
				for (int i2 = 0; i2 < entry_count; i2++)
				{
					int32_t param_id = 0;
					float value = 0.0f;
					dataLen = n25dFileHelperGet_int32(dataC, &param_id, dataLen);
					dataLen = n25dFileHelperGet_f32(dataC, &value, dataLen);
					//n25dModelPoseAddParam validates param_id < nParamC (params load before poses)
					if (n25dModelPoseAddParam(p_n25dModel, pose_id, param_id, value) < 0)
						goto fail;
				}
				break;
			}

			case N25PS_MOTION_NEXT: //ModelMotion block (v2)
			{
				//No motion count in the header: cap the streaming count at the file
				//limit before it allocates (prevents allocation amplification from a
				//hostile stream, mirrors the pose early-bound)
				if (p_n25dModel->nMotionC >= (int32_t)N25D_FILE_MAX_MOTIONS)
					goto fail;
				if ((int64_t)dataLen + (int32_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				int32_t name_len = 0;
				dataLen = n25dFileHelperGet_int32(dataC, &name_len, dataLen);
				if (name_len < 0 || name_len > (int32_t)MAX_MOTION_NAME)
					goto fail;
				if ((int64_t)dataLen + name_len + (int64_t)sizeof(int32_t) > (int64_t)dataLenMax)
					goto fail;
				char name_buf[MAX_MOTION_NAME + 1];
				if (name_len > 0)
				{
					dataLen = n25dFileHelperGet_blob(dataC, name_buf, name_len, dataLen);
					name_buf[name_len] = '\0';
				}
				int32_t curve_count = 0;
				dataLen = n25dFileHelperGet_int32(dataC, &curve_count, dataLen);
				if (curve_count < 0 || curve_count > (int32_t)N25D_FILE_MAX_MOTION_CURVES)
					goto fail;
				int32_t motion_id = n25dModelMotionNew(p_n25dModel, name_buf, name_len);
				if (motion_id < 0)
					goto fail;
				for (int i2 = 0; i2 < curve_count; i2++)
				{
					if ((int64_t)dataLen + 2 * (int32_t)sizeof(int32_t) > (int64_t)dataLenMax)
						goto fail;
					int32_t param_id = 0, key_count = 0;
					dataLen = n25dFileHelperGet_int32(dataC, &param_id, dataLen);
					dataLen = n25dFileHelperGet_int32(dataC, &key_count, dataLen);
					if (key_count < 0 || key_count > (int32_t)N25D_FILE_MAX_MOTION_KEYS)
						goto fail;
					//Each key: time(f32) + value(f32) + ease(i32) + 4 bz floats(f32) = 6 floats + 1 int32
					//= 28 bytes (int64 to avoid wrap on big buffers). Must match the read count exactly.
					if ((int64_t)dataLen + (int64_t)key_count * ((int64_t)(6 * (int64_t)sizeof(float) + (int64_t)sizeof(int32_t))) > (int64_t)dataLenMax)
						goto fail;
					//n25dModelMotionAddCurve validates param_id < nParamC. Save writes params
					//before motions (round-trip well-defined); a hostile stream with a motion
					//before its params is safely rejected here.
					int32_t curve_index = n25dModelMotionAddCurve(p_n25dModel, motion_id, param_id);
					if (curve_index < 0)
						goto fail;
					float prev_time = 0.0f;
					int32_t first_key = 1;
					for (int i3 = 0; i3 < key_count; i3++)
					{
						float time = 0.0f, value = 0.0f;
						int32_t ease = 0;
						float bz[4];
						dataLen = n25dFileHelperGet_f32(dataC, &time, dataLen);
						dataLen = n25dFileHelperGet_f32(dataC, &value, dataLen);
						dataLen = n25dFileHelperGet_int32(dataC, &ease, dataLen);
						for (int i4 = 0; i4 < 4; i4++)
						{
							bz[i4] = 0.0f;
							dataLen = n25dFileHelperGet_f32(dataC, &bz[i4], dataLen);
						}
						//Only the two known easing tags are valid (a hostile stream
						//could otherwise plant an unknown easing tag)
						if (ease != (int32_t)N25EASE_LINEAR && ease != (int32_t)N25EASE_BEZIER)
							goto fail;
						//Reject a non-finite key time: NaN slips past the sorted check below
						//(NaN compares false both ways) and would break the sampler's binary search
						if (time != time)
							goto fail;
						//Keys must be non-decreasing in time (sorted invariant)
						if (!first_key && time < prev_time)
							goto fail;
						if (n25dModelMotionCurveAddKey(p_n25dModel, motion_id, curve_index, time, value) < 0)
							goto fail;
						n25dModelMotionCurveKeySetEase(p_n25dModel, motion_id, curve_index, i3, ease, bz[0], bz[1], bz[2], bz[3]);
						prev_time = time;
						first_key = 0;
					}
				}
				break;
			}

			case N25PS_PARTS:
			case N25PS_PARAMS:
			case N25PS_POSES:
			case N25PS_PART_STATE: // optional section start (no payload)
			case N25PS_GROUPS: // reserved section start (no payload yet)
			case N25PS_MOTIONS:// section start (no payload); motion blocks follow
				break;

			default:
				goto fail; // unknown marker value
		}
	}

	//A well-formed stream starts with the Begin marker (v2), ends with the EOF
	//marker, and has nothing after it: reject truncated/desynced streams and trailing data
	if (!sawEOF || (isV2 && !sawBegin) || dataLen != dataLenMax ||
		(saw_physics_start && !saw_physics_payload))
		goto fail;

	//Cross-check parsed counts against header (catches stream desync)
	if (p_n25dModel->nPartCount != Header.n25dModelPartCount ||
		p_n25dModel->nParamC != Header.n25dModelParamCount ||
		p_n25dModel->nPoseC != Header.n25dModelPoseCount)
		goto fail;

	return p_n25dModel;

fail:
	n25dModelFree(p_n25dModel);
	return NULL;
}