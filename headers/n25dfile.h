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
#pragma once
#ifndef N25D_FILE_H
#define N25D_FILE_H

#include <stdint.h>
#include <stdio.h>

#include "n25d.h"

//Definitions
#define n25dSignature 0xFE0D2525
#define n25dVersionFile 2UL //v2: texture ids + named params/poses/motions + render state + PWL morph + evaluator grids + native physics; Begin..EOF marker stream
#define MAX_BUFFER 15360 //15Kb initial buffer
#define MAX_MODEL_NAME 8192

//File format limits
#define N25D_FILE_MAX_POINTS 65536
#define N25D_FILE_MAX_PART_PARAMS 4096
#define N25D_FILE_MAX_POSE_ENTRIES 4096
#define N25D_FILE_MAX_MOTIONS        4096
#define N25D_FILE_MAX_MOTION_CURVES  4096
#define N25D_FILE_MAX_MOTION_KEYS    65536
#define N25D_FILE_MAX_MORPH_KEYS     N25D_MAX_MORPH_KEYS

struct n25dFileHeader
{
	//file identify
	int32_t n25dIdentify;
	int32_t n25dFileVersion;
	//Part count
	int32_t n25dModelPartCount;
	//Parameters count
	int32_t n25dModelParamCount;
	//Pose count (v2; 0 in v1 / no-pose files)
	int32_t n25dModelPoseCount;
};
typedef struct n25dFileHeader n25dFileHeader;

//Marker stream layout (v2): Begin is the first token after the header; EOF is
//the last token of the file. (v1 files use the original numbering: ModelName=0,
//ModelParts=1, ModelPart_next=2, ModelParams=3, ModelParam_next=4, EOF=5.)
enum n25FileT
{
	n25FileT_Begin = 0,
	n25FileT_ModelName = 1,
	n25FileT_ModelParts = 2,
	n25FileT_ModelPart_next = 3,
	n25FileT_ModelParams = 4,
	n25FileT_ModelParam_next = 5,
	n25FileT_ModelPoses = 6,
	n25FileT_ModelPose_next = 7,
	// reserved (not written by n25dSaveToMemory yet)
	n25FileT_ModelGroups = 8,
	n25FileT_ModelGroup_next = 9,
	n25FileT_ModelMotions = 10,   // section start (no payload) - always written
	n25FileT_ModelMotion_next = 11, // one per motion block
	// Optional v2 extension after motions, before EOF, for non-default render state.
	// Omitted parts use base alpha 1, visible, no binding; baked vertex alpha is unchanged.
	// Each block:
	// part_id, base_alpha, visible, alpha_param_id, alpha_scale, alpha_offset.
	n25FileT_ModelPartState = 12,
	n25FileT_ModelPartState_next = 13,
	// Optional PWL section follows PartState and precedes evaluator/EOF.
	// Each block: part_id, param_id, keyC, pointcount, values[keyC], then
	// key-major x/y offset pairs for every vertex.
	n25FileT_ModelMorphPwl = 14,
	n25FileT_ModelMorphPwl_next = 15,
	// Additive v2 evaluator extension. These markers follow PWL and precede EOF.
	// Each next block: part_id, param_a, param_b, key_count_a, key_count_b,
	// pointcount, keys_a[key_count_a], keys_b[key_count_b], then absolute x/y
	// pairs indexed by ((key_a * key_count_b + key_b) * pointcount + vertex).
	// v1 has no evaluator markers and remains readable with its original mapping.
	n25FileT_ModelEvaluator = 16,
	n25FileT_ModelEvaluator_next = 17,
	//Optional self-contained native physics extension. ModelPhysics is a section
	//start; ModelPhysics_next carries payload_len + native binary definition bytes.
	//The payload has an N25DPHY1 envelope, binary schema version, exact body length,
	//and little-endian scalar fields for the complete definition. Runtime spring
	//positions/velocities are not serialized. Embedded NUL bytes are data, not text.
	n25FileT_ModelPhysics = 18,
	n25FileT_ModelPhysics_next = 19,
	n25FileT_EOF = 20,
};

//////////////////////////////////////////////////////////////////////////
// n25dFileOpenA(char* PathA, char const* modeA);
// return pointer of allocated memory for file save
//	parameters:
//				PathA - UTF8 path to open file descriptor
//				modeA - file access mode (stdio format rb - read, wb - write)
//////////////////////////////////////////////////////////////////////////
FILE* n25dFileOpenA(char* PathA, char const* modeA);
//////////////////////////////////////////////////////////////////////////
// n25dFileRead(FILE* in_file, int32_t* out_dataLen);
// return pointer of allocated memory with file content, NULL on error
//	parameters:
//				in_file - Opened file descriptor
//				out_dataLen - out, size in bytes of the read data
//////////////////////////////////////////////////////////////////////////
int8_t* n25dFileRead(FILE* in_file, int32_t* out_dataLen);
//////////////////////////////////////////////////////////////////////////
// n25dFileWrite(FILE* in_file, int8_t* in_data, int32_t in_dataLen);
// return zero on success or -1 on failed
//	parameters:
//				in_file - Opened file descriptor
//				in_data - pointer to data
//				in_dataLen - size in bytes to be written 
//////////////////////////////////////////////////////////////////////////
int32_t n25dFileWrite(FILE* in_file, int8_t* in_data, int32_t in_dataLen);
//////////////////////////////////////////////////////////////////////////
// n25dFileClose(FILE* in_file);
// return zero on success or stdio EOF (-1) on failed; unrelated to n25FileT_EOF
//	parameters:
//				in_file - Opened file descriptor
//////////////////////////////////////////////////////////////////////////
int32_t n25dFileClose(FILE* in_file);
//////////////////////////////////////////////////////////////////////////
// n25dSaveToMemory(n25dModel* p_n25dModel);
// return pointer of allocated memory for file save
//	parameters:
//				p_n25dModel - pointer to model
//				out_dataLen - Length data in bytes
//////////////////////////////////////////////////////////////////////////
int8_t* n25dSaveToMemory(n25dModel* p_n25dModel, int32_t* out_dataLen);
//////////////////////////////////////////////////////////////////////////
// n25dSaveToFileA(n25dModel* p_n25dModel, char* PathA);
// return zero if success or -1 (int32_t) on error
//	parameters:
//				p_n25dModel - pointer to model
//				PathA - UTF8 path for saving file
//	notes:
//	need call free() after used
//////////////////////////////////////////////////////////////////////////
int32_t n25dSaveToFileA(n25dModel* p_n25dModel, char* PathA);
//////////////////////////////////////////////////////////////////////////
// n25dLoadFromMemory(int8_t* dataC, int32_t dataLenMax);
// return pointer to n25dModel
//	parameters:
//				dataC - pointer to data
//				dataLenMax - data size
//////////////////////////////////////////////////////////////////////////
n25dModel* n25dLoadFromMemory(int8_t* dataC, int32_t dataLenMax);
//////////////////////////////////////////////////////////////////////////
// n25dLoadFromFileA(n25dModel** p_n25dModel, char* PathA);
// return zero if success or -1 (int32_t) on error
//	parameters:
//				p_n25dModel - double pointer to model (return allocated model)
//				PathA - UTF8 path for reading file
//////////////////////////////////////////////////////////////////////////
int32_t n25dLoadFromFileA(n25dModel** p_n25dModel, char* PathA);

#endif /* N25D_FILE_H */