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
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "n25d.h"

//Macros
#ifndef min
#define min(a,b)            (((a) < (b)) ? (a) : (b))
#endif
#ifndef max
#define max(a,b)			(((a) > (b)) ? (a) : (b))
#endif

//Definitions
n25dModel* n25dModelInit(n25dModel* p_n25dmodel, float width, float height);
void n25dMeshNew(n25dPart* p_n25dPart, n25dMesh* p_n25Mesh, float x, float y, float width, float height);
void n25dPartParamTransitionTransform(n25dPart* pPart, int32_t ParamID, float f_param);
void n25dPartParamRotationTransform(n25dPart* pPart, n25dAffine* mRotation, float f_angle);
static n25dMeshPwlTrack* n25dPartPwlGet(const n25dPart* pPart, int32_t ParamID);
static void n25dPwlTrackFree(n25dMeshPwlTrack* track);
static int32_t n25dPartPwlTransform(n25dPart* pPart, const n25dMeshPwlTrack* track, float value);
static float n25dClamp01(float value);
static void n25dPartApplyAlpha(n25dModel* p_n25dModel, int32_t partID);
static void n25dEvaluatorBandClear(n25dEvaluatorBand* band);
static void n25dEvaluatorBandFree(n25dEvaluatorBand* band);
static int32_t n25dEvaluatorBandValid(const n25dModel* model, const n25dEvaluatorBand* band);
static int32_t n25dEvaluatorBandDataValid(const n25dEvaluatorBand* band);
static int32_t n25dEvaluatorApplyBand(n25dModel* model, n25dEvaluatorBand* band);
static int32_t n25dEvaluatorPositionOwned(const n25dModel* model, int32_t partID, int32_t paramID);

struct n25dInstance
{
	n25dModel* model;
	int32_t active;
	float time;
	int32_t outgoing;
	float outgoing_time;
	int32_t transition; // 0 none, 1 fade in, 2 crossfade, 3 fade out
	double transition_elapsed;
	double transition_duration;
	int32_t playing;
	int32_t paused; // explicit pause survives Stop/StartNext
	int32_t loop;
	float* base_values;
	int32_t base_capacity;
	int32_t base_count;
	int32_t base_valid;
	int32_t queue[N25D_INSTANCE_MAX_QUEUE];
	int32_t queue_head;
	int32_t queue_count;
	//Automatic physics is runtime-only. The model owns the native definition;
	//this instance owns springs and the non-physics/published bus snapshots.
	n25dPhysicsState physics_state;
	//Instance-level configuration survives StateFree so removal/replacement and
	//reset retries do not silently restore enabled defaults.
	n25dPhysicsDeadzoneConfig physics_deadzone;
	int32_t physics_active;
	float* physics_base_values;
	float* physics_published_values;
	unsigned char* physics_output_owned;
	int32_t physics_param_count;
	int32_t physics_param_capacity;
	double physics_accumulator;
	int32_t physics_dirty;
	n25dPhysicsVec physics_gravity;
	n25dPhysicsVec physics_wind;
	int32_t physics_force_valid;
};

//Internal 2D affine helpers (file-local).
//Convention: n25dAffineMul(out, a, b) computes out = a * b, meaning b is applied
//first, then a, so (a*b)*p == a*(b*p).
static void n25dAffineSetIdentity(n25dAffine* a)
{
	a->m00 = 1.0f; a->m01 = 0.0f; a->m02 = 0.0f;
	a->m10 = 0.0f; a->m11 = 1.0f; a->m12 = 0.0f;
}
static void n25dAffineSetPivotRotate(n25dAffine* a, float cx, float cy, float angle)
{
	//Rotation about pivot (cx,cy) by angle (radians), rotation about the -Z axis:
	//a relative vector (dx,dy) maps to (dx*cos+dy*sin, -dx*sin+dy*cos), so +90 deg
	//maps (dx,dy) -> (dy,-dx). A point at the pivot maps to itself.
	float s = sinf(angle);
	float c = cosf(angle);
	a->m00 = c;   a->m01 = s;  a->m02 = cx*(1.0f - c) - cy*s;
	a->m10 = -s;  a->m11 = c;  a->m12 = cx*s + cy*(1.0f - c);
}
static void n25dAffineMul(n25dAffine* out, const n25dAffine* a, const n25dAffine* b)
{
	n25dAffine r;
	r.m00 = a->m00*b->m00 + a->m01*b->m10;
	r.m01 = a->m00*b->m01 + a->m01*b->m11;
	r.m02 = a->m00*b->m02 + a->m01*b->m12 + a->m02;
	r.m10 = a->m10*b->m00 + a->m11*b->m10;
	r.m11 = a->m10*b->m01 + a->m11*b->m11;
	r.m12 = a->m10*b->m02 + a->m11*b->m12 + a->m12;
	*out = r;
}
static void n25dAffineTransformPoint(const n25dAffine* a, float x, float y, float* out_x, float* out_y)
{
	*out_x = a->m00*x + a->m01*y + a->m02;
	*out_y = a->m10*x + a->m11*y + a->m12;
}

n25dModel* n25dModelInit(n25dModel* p_n25dmodel, float width, float height)
{
	p_n25dmodel->nPartCount_max = (int32_t)0;
	p_n25dmodel->nPartCount = (int32_t)0;
	p_n25dmodel->nPart = (void*)0;
	p_n25dmodel->x = (float)0.0f;
	p_n25dmodel->y = (float)0.0f;
	p_n25dmodel->z = (float)0.0f;
	p_n25dmodel->width = width;
	p_n25dmodel->height = height;
	//params new
	p_n25dmodel->nParam = (void*)0;
	p_n25dmodel->nParamC = (int32_t)0;
	p_n25dmodel->nParamCMAX = (int32_t)0;
	p_n25dmodel->nModelName = (void*)0;
	p_n25dmodel->nModelNameLen = (int32_t)0;
	//poses
	p_n25dmodel->nPose = (void*)0;
	p_n25dmodel->nPoseC = (int32_t)0;
	p_n25dmodel->nPoseCMAX = (int32_t)0;
	//motions
	p_n25dmodel->nMotion = (void*)0;
	p_n25dmodel->nMotionC = (int32_t)0;
	p_n25dmodel->nMotionCMAX = (int32_t)0;
	//evaluator grids
	p_n25dmodel->nEvaluatorBand = (void*)0;
	p_n25dmodel->nEvaluatorBandC = (int32_t)0;
	p_n25dmodel->nEvaluatorBandCMAX = (int32_t)0;
	//embedded native physics definition
	memset(&p_n25dmodel->nPhysics, 0, sizeof(p_n25dmodel->nPhysics));
	p_n25dmodel->nPhysicsPresent = (int32_t)0;
	return p_n25dmodel;
}
n25dModel* n25dModelNew(float width, float height)
{
	n25dModel* p_n25dmodel = (n25dModel*)malloc(sizeof(n25dModel));
	if (p_n25dmodel == NULL)
		return NULL;
	return n25dModelInit(p_n25dmodel, width, height);
}
void n25dModelSetName(n25dModel* p_n25dmodel, char* charA, int32_t charLen)
{
	if (p_n25dmodel == NULL || charLen < 0 || (charLen > 0 && charA == NULL))
		return;
	free(p_n25dmodel->nModelName);
	if (charLen == 0)
	{
		p_n25dmodel->nModelName = NULL;
		p_n25dmodel->nModelNameLen = (int32_t)0;
		return;
	}
	//+1 for the null terminator
	p_n25dmodel->nModelName = (char*)malloc((size_t)charLen + 1);
	if (p_n25dmodel->nModelName == NULL)
	{
		p_n25dmodel->nModelNameLen = (int32_t)0;
		return;
	}
	memcpy(p_n25dmodel->nModelName, charA, (size_t)charLen);
	p_n25dmodel->nModelName[charLen] = '\0';
	p_n25dmodel->nModelNameLen = charLen;
}
char* n25dModelGetName(n25dModel* p_n25dModel, int32_t* name_len)
{
	if (name_len != NULL)
		*name_len = -1;
	if (p_n25dModel == NULL)
		return NULL;
	if (name_len != NULL)
		*name_len = p_n25dModel->nModelNameLen;
	return p_n25dModel->nModelName;
}

int32_t n25dModelSetPhysics(n25dModel* p_n25dModel, const n25dPhysics* physics)
{
	n25dPhysics copy = { 0 };
	if (p_n25dModel == NULL)
		return -1;
	if (physics == NULL)
	{
		n25dPhysicsFree(&p_n25dModel->nPhysics);
		p_n25dModel->nPhysicsPresent = 0;
		return 0;
	}
	if (n25dPhysicsClone(&copy, physics) != 0)
		return -1;
	n25dPhysicsFree(&p_n25dModel->nPhysics);
	p_n25dModel->nPhysics = copy;
	p_n25dModel->nPhysicsPresent = 1;
	return 0;
}

int32_t n25dModelSetPhysicsBinary(n25dModel* p_n25dModel, const void* data, int32_t dataLen)
{
	n25dPhysics parsed = { 0 };
	if (p_n25dModel == NULL)
		return -1;
	if (dataLen == 0)
	{
		n25dPhysicsFree(&p_n25dModel->nPhysics);
		p_n25dModel->nPhysicsPresent = 0;
		return 0;
	}
	if (data == NULL || dataLen < 0 ||
		n25dPhysicsDeserialize(data, dataLen, &parsed) != 0)
		return -1;
	n25dPhysicsFree(&p_n25dModel->nPhysics);
	p_n25dModel->nPhysics = parsed;
	p_n25dModel->nPhysicsPresent = 1;
	return 0;
}

const n25dPhysics* n25dModelGetPhysics(const n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL || !p_n25dModel->nPhysicsPresent)
		return NULL;
	return &p_n25dModel->nPhysics;
}
//Parts section
int32_t n25dPartNew(n25dModel* p_n25dModel, n25dTexture in_texture, float x, float y, float width, float height)
{
	if (p_n25dModel->nPart == NULL)//allocate memory
	{
		n25dPart* grown = n25dMemoryDynHelper(p_n25dModel->nPart, sizeof(n25dPart),
			&p_n25dModel->nPartCount_max, MAX_ALLOC_N25D_PARTS);
		if (grown == NULL)
			return -1;
		p_n25dModel->nPart = grown;
	}
	if (p_n25dModel->nPartCount == p_n25dModel->nPartCount_max)//Allocate more memory if need
	{
		n25dPart* grown = n25dMemoryDynHelper(p_n25dModel->nPart, sizeof(n25dPart),
			&p_n25dModel->nPartCount_max, MAX_ALLOC_N25D_PARTS);
		if (grown == NULL)
			return -1;
		p_n25dModel->nPart = grown;
	}

	assert(p_n25dModel->nPart != NULL);//Part is not initialized or out of memory
	if (p_n25dModel->nPart == NULL) return -1;//release check: negative return means out of memory
	assert(p_n25dModel->nPartCount < p_n25dModel->nPartCount_max); //Part counter overflow

	p_n25dModel->nPart[p_n25dModel->nPartCount].DrawOrder = 0; // default
	p_n25dModel->nPart[p_n25dModel->nPartCount].alpha_base = 1.0f;
	p_n25dModel->nPart[p_n25dModel->nPartCount].alpha_param_id = -1;
	p_n25dModel->nPart[p_n25dModel->nPartCount].alpha_scale = 0.0f;
	p_n25dModel->nPart[p_n25dModel->nPartCount].alpha_offset = 0.0f;
	p_n25dModel->nPart[p_n25dModel->nPartCount].visible = 1;
	p_n25dModel->nPart[p_n25dModel->nPartCount].TextureID = in_texture; // not assigned
	p_n25dModel->nPart[p_n25dModel->nPartCount].pointcount = 6; //default 2 triangle sprite
	p_n25dModel->nPart[p_n25dModel->nPartCount].x = p_n25dModel->x + x; //relative
	p_n25dModel->nPart[p_n25dModel->nPartCount].y = p_n25dModel->y + y; //relative
	p_n25dModel->nPart[p_n25dModel->nPartCount].z = 0.0f; // for 2d always zero (don't need use any zbuffer?)
	p_n25dModel->nPart[p_n25dModel->nPartCount].width = width;
	p_n25dModel->nPart[p_n25dModel->nPartCount].height = height;
	p_n25dModel->nPart[p_n25dModel->nPartCount].anchor_x = 0.0f; // anchor point for rotation
	p_n25dModel->nPart[p_n25dModel->nPartCount].anchor_y = 0.0f;
	p_n25dModel->nPart[p_n25dModel->nPartCount].angle = 0.0f;
	p_n25dModel->nPart[p_n25dModel->nPartCount].ParentPartID = 0; //also used for rotation tree
	p_n25dModel->nPart[p_n25dModel->nPartCount].ParentPartIDC = 0;
	n25dAffineSetIdentity(&p_n25dModel->nPart[p_n25dModel->nPartCount].RotationMatrix);//identity matrix for rotation tree
	//Params
	p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshParam = NULL;
	p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshParamC = 0;
	p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshParamCMAX = 0;
	p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshPwl = NULL;
	p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshPwlCMAX = 0;
	//Init Origin mesh
	n25dMeshNew(&p_n25dModel->nPart[p_n25dModel->nPartCount], &p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshOrigin,
		p_n25dModel->nPart[p_n25dModel->nPartCount].x, p_n25dModel->nPart[p_n25dModel->nPartCount].y,
		p_n25dModel->nPart[p_n25dModel->nPartCount].width, p_n25dModel->nPart[p_n25dModel->nPartCount].height);
	//Init Transformation mesh
	n25dMeshNew(&p_n25dModel->nPart[p_n25dModel->nPartCount], &p_n25dModel->nPart[p_n25dModel->nPartCount].n25dMeshTransform,
		p_n25dModel->nPart[p_n25dModel->nPartCount].x, p_n25dModel->nPart[p_n25dModel->nPartCount].y,
		p_n25dModel->nPart[p_n25dModel->nPartCount].width, p_n25dModel->nPart[p_n25dModel->nPartCount].height);

	p_n25dModel->nPartCount++;
	return p_n25dModel->nPartCount - 1;
}
int32_t n25dModelGetPartCount(n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL)
		return -1;
	return p_n25dModel->nPartCount;
}
int32_t n25dPartSetAlpha(n25dModel* p_n25dModel, int32_t n25dPartID, float base_alpha)
{
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount || base_alpha != base_alpha)
		return -1;
	n25dPart* part = &p_n25dModel->nPart[n25dPartID];
	part->alpha_base = n25dClamp01(base_alpha);
	n25dPartApplyAlpha(p_n25dModel, n25dPartID);
	return 0;
}
int32_t n25dPartSetAlphaParam(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t paramID, float scale, float offset)
{
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount ||
		!isfinite(scale) || !isfinite(offset))
		return -1;
	if (paramID != -1 && (paramID < 0 || paramID >= p_n25dModel->nParamC || p_n25dModel->nParam == NULL))
		return -1;
	n25dPart* part = &p_n25dModel->nPart[n25dPartID];
	part->alpha_param_id = paramID;
	part->alpha_scale = (paramID == -1) ? 0.0f : scale;
	part->alpha_offset = (paramID == -1) ? 0.0f : offset;
	n25dPartApplyAlpha(p_n25dModel, n25dPartID);
	return 0;
}
int32_t n25dPartSetVisibility(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t visible)
{
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount)
		return -1;
	n25dPart* part = &p_n25dModel->nPart[n25dPartID];
	part->visible = visible ? 1 : 0;
	n25dPartApplyAlpha(p_n25dModel, n25dPartID);
	return 0;
}
int32_t n25dPartGetVisibility(n25dModel* p_n25dModel, int32_t n25dPartID)
{
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount)
		return -1;
	return p_n25dModel->nPart[n25dPartID].visible ? 1 : 0;
}
int32_t n25dPartGetTextureID(n25dModel* p_n25dModel, int32_t n25dPartID, uint32_t* outTextureID)
{
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount)
		return -1;
	if (outTextureID != NULL)
		*outTextureID = p_n25dModel->nPart[n25dPartID].TextureID.id;
	return 0;
}
void n25dPartSetUVTexture(n25dModel* p_n25dModel, int32_t n25dPartID, float u, float v, float u_end, float v_end)
{
	//
	//u = (x - a) / w and v = (z - b) / h 
	//maybe?

	assert(p_n25dModel->nPartCount > n25dPartID); //Heap corrupted or wrong ID
	//setup mesh on default points (sprite -> 2 triangle)
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.u = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.v = v;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.u_end = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.v_end = v_end;
	//1 1 triangle
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tu[0] = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tv[0] = v;
	//2
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tu[1] = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tv[1] = v;
	//3
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tu[2] = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tv[2] = v_end;
	//4 2 triangle
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tu[3] = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tv[3] = v_end;
	//5 
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tu[4] = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tv[4] = v;
	//6
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tu[5] = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshTransform.tv[5] = v_end;
	//Set also origin mesh
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.u = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.v = v;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.u_end = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.v_end = v_end;
	//1 1 triangle
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tu[0] = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tv[0] = v;
	//2
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tu[1] = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tv[1] = v;
	//3
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tu[2] = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tv[2] = v_end;
	//4 2 triangle
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tu[3] = u;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tv[3] = v_end;
	//5 
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tu[4] = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tv[4] = v;
	//6
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tu[5] = u_end;
	p_n25dModel->nPart[n25dPartID].n25dMeshOrigin.tv[5] = v_end;
}
//Mesh section
void n25dMeshNew(n25dPart* p_n25dPart, n25dMesh* p_n25Mesh, float x, float y, float width, float height)
{
	//two triangle
	p_n25Mesh->pointcount = p_n25dPart->pointcount;
	p_n25Mesh->TextureID = p_n25dPart->TextureID;
	p_n25Mesh->DrawOrder = p_n25dPart->DrawOrder;
	p_n25Mesh->u = 0.0f;
	p_n25Mesh->v = 0.0f;
	p_n25Mesh->u_end = 1.0f;
	p_n25Mesh->v_end = 1.0f;
	p_n25Mesh->texture_param[0] = 0.0f;
	p_n25Mesh->texture_param[1] = 0.0f;
	p_n25Mesh->texture_param[2] = 0.0f;
	p_n25Mesh->texture_param[3] = 0.0f;
	//allocate two triangle
	p_n25Mesh->x = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->y = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->z = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->r = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->g = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->b = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->a = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->tu = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	p_n25Mesh->tv = (float*)malloc(p_n25Mesh->pointcount * sizeof(float));
	//out of memory check (the default box writes below assume 6 allocated vertices)
	if (p_n25Mesh->x == NULL || p_n25Mesh->y == NULL || p_n25Mesh->z == NULL ||
		p_n25Mesh->r == NULL || p_n25Mesh->g == NULL || p_n25Mesh->b == NULL ||
		p_n25Mesh->a == NULL || p_n25Mesh->tu == NULL || p_n25Mesh->tv == NULL ||
		p_n25Mesh->pointcount < 6)
		return;
	//default box sprite
	for (int i = 0; i < p_n25Mesh->pointcount; i++)
	{
		p_n25Mesh->r[i] = 1.0f;
		p_n25Mesh->g[i] = 1.0f;
		p_n25Mesh->b[i] = 1.0f;
		p_n25Mesh->a[i] = 1.0f;
	}
	//1 1 triangle
	p_n25Mesh->x[0] = x;
	p_n25Mesh->y[0] = y + height;
	p_n25Mesh->z[0] = 0.0f;
	p_n25Mesh->tu[0] = 0.0f;
	p_n25Mesh->tv[0] = 0.0f;
	//2
	p_n25Mesh->x[1] = x + width;
	p_n25Mesh->y[1] = y + height;
	p_n25Mesh->z[1] = 0.0f;
	p_n25Mesh->tu[1] = 1.0f;
	p_n25Mesh->tv[1] = 0.0f;
	//3
	p_n25Mesh->x[2] = x;
	p_n25Mesh->y[2] = y;
	p_n25Mesh->z[2] = 0.0f;
	p_n25Mesh->tu[2] = 0.0f;
	p_n25Mesh->tv[2] = 1.0f;
	//4 2 triangle
	p_n25Mesh->x[3] = x;
	p_n25Mesh->y[3] = y;
	p_n25Mesh->z[3] = 0.0f;
	p_n25Mesh->tu[3] = 0.0f;
	p_n25Mesh->tv[3] = 1.0f;
	//5 
	p_n25Mesh->x[4] = x + width;
	p_n25Mesh->y[4] = y + height;
	p_n25Mesh->z[4] = 0.0f;
	p_n25Mesh->tu[4] = 1.0f;
	p_n25Mesh->tv[4] = 0.0f;
	//6
	p_n25Mesh->x[5] = x + width;
	p_n25Mesh->y[5] = y;
	p_n25Mesh->z[5] = 0.0f;
	p_n25Mesh->tu[5] = 1.0f;
	p_n25Mesh->tv[5] = 1.0f;
}
void n25dMeshCopy(n25dMesh* p_n25dMeshIn, n25dMesh* p_n25dMeshOut)
{	
	assert(p_n25dMeshIn->pointcount == p_n25dMeshOut->pointcount);//It's two identical meshes
	p_n25dMeshOut->TextureID = p_n25dMeshIn->TextureID;
	p_n25dMeshOut->DrawOrder = p_n25dMeshIn->DrawOrder;
	p_n25dMeshOut->u = p_n25dMeshIn->u;
	p_n25dMeshOut->v = p_n25dMeshIn->v;
	p_n25dMeshOut->u_end = p_n25dMeshIn->u_end;
	p_n25dMeshOut->v_end = p_n25dMeshIn->v_end;
	memcpy(p_n25dMeshOut->texture_param, p_n25dMeshIn->texture_param,sizeof(p_n25dMeshOut->texture_param));
	for (int i = 0; i < p_n25dMeshIn->pointcount; i++)
	{
		p_n25dMeshOut->x[i] = p_n25dMeshIn->x[i];
		p_n25dMeshOut->y[i] = p_n25dMeshIn->y[i];
		p_n25dMeshOut->z[i] = p_n25dMeshIn->z[i];
		p_n25dMeshOut->tu[i] = p_n25dMeshIn->tu[i];
		p_n25dMeshOut->tv[i] = p_n25dMeshIn->tv[i];
		p_n25dMeshOut->r[i] = p_n25dMeshIn->r[i];
		p_n25dMeshOut->g[i] = p_n25dMeshIn->g[i];
		p_n25dMeshOut->b[i] = p_n25dMeshIn->b[i];
		p_n25dMeshOut->a[i] = p_n25dMeshIn->a[i];
	}
}
//Clean all vertex (if changed vertex count)
void n25dMeshReallocateMemory(n25dMesh* p_n25Mesh, int32_t point_count)
{
	if (p_n25Mesh == NULL || point_count <= 0)
		return;
	p_n25Mesh->pointcount = point_count;
	if (p_n25Mesh->x != NULL)
	{
		free(p_n25Mesh->x);
		p_n25Mesh->x = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->y != NULL)
	{
		free(p_n25Mesh->y);
		p_n25Mesh->y = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->z != NULL)
	{
		free(p_n25Mesh->z);
		p_n25Mesh->z = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->r != NULL)
	{
		free(p_n25Mesh->r);
		p_n25Mesh->r = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->g != NULL)
	{
		free(p_n25Mesh->g);
		p_n25Mesh->g = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->b != NULL)
	{
		free(p_n25Mesh->b);
		p_n25Mesh->b = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->a != NULL)
	{
		free(p_n25Mesh->a);
		p_n25Mesh->a = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->tu != NULL)
	{
		free(p_n25Mesh->tu);
		p_n25Mesh->tu = (float*)malloc(point_count * sizeof(float));
	}
	if (p_n25Mesh->tv != NULL)
	{
		free(p_n25Mesh->tv);
		p_n25Mesh->tv = (float*)malloc(point_count * sizeof(float));
	}

	//out of memory check
	if (p_n25Mesh->x == NULL || p_n25Mesh->y == NULL || p_n25Mesh->z == NULL ||
		p_n25Mesh->r == NULL || p_n25Mesh->g == NULL || p_n25Mesh->b == NULL ||
		p_n25Mesh->a == NULL || p_n25Mesh->tu == NULL || p_n25Mesh->tv == NULL)
		return;

	//Default values
	for (int i = 0; i < p_n25Mesh->pointcount; i++)
	{
		p_n25Mesh->x[i] = 0.0f;
		p_n25Mesh->y[i] = 0.0f;
		p_n25Mesh->z[i] = 0.0f;
		p_n25Mesh->r[i] = 1.0f;
		p_n25Mesh->g[i] = 1.0f;
		p_n25Mesh->b[i] = 1.0f;
		p_n25Mesh->a[i] = 1.0f;
		p_n25Mesh->tu[i] = 0.0f;
		p_n25Mesh->tv[i] = 0.0f;
	}
}
//Free mesh vertex arrays
void n25dMeshFree(n25dMesh* p_n25Mesh)
{
	if (p_n25Mesh == NULL)
		return;
	free(p_n25Mesh->x); p_n25Mesh->x = NULL;
	free(p_n25Mesh->y); p_n25Mesh->y = NULL;
	free(p_n25Mesh->z); p_n25Mesh->z = NULL;
	free(p_n25Mesh->r); p_n25Mesh->r = NULL;
	free(p_n25Mesh->g); p_n25Mesh->g = NULL;
	free(p_n25Mesh->b); p_n25Mesh->b = NULL;
	free(p_n25Mesh->a); p_n25Mesh->a = NULL;
	free(p_n25Mesh->tu); p_n25Mesh->tu = NULL;
	free(p_n25Mesh->tv); p_n25Mesh->tv = NULL;
}
//Free entire model (parts, meshes, params, name)
void n25dModelFree(n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL)
		return;
	n25dModelClearEvaluator(p_n25dModel);
	for (int32_t i = 0; i < p_n25dModel->nPartCount; i++)
	{
		n25dPart* pPart = &p_n25dModel->nPart[i];
		if (pPart->n25dMeshPwl != NULL)
		{
			for (int32_t j = 0; j < pPart->n25dMeshPwlCMAX; j++)
				n25dPwlTrackFree(pPart->n25dMeshPwl[j]);
			free(pPart->n25dMeshPwl);
			pPart->n25dMeshPwl = NULL;
			pPart->n25dMeshPwlCMAX = 0;
		}
		if (pPart->n25dMeshParam != NULL)
		{
			for (int32_t j = 0; j < pPart->n25dMeshParamC; j++)
			{
				free(pPart->n25dMeshParam[j].x_hi);
				free(pPart->n25dMeshParam[j].y_hi);
				free(pPart->n25dMeshParam[j].x_low);
				free(pPart->n25dMeshParam[j].y_low);
			}
			free(pPart->n25dMeshParam);
			pPart->n25dMeshParam = NULL;
		}
		n25dMeshFree(&pPart->n25dMeshOrigin);
		n25dMeshFree(&pPart->n25dMeshTransform);
	}
	//nParam may be NULL with nParamC > 0 after a grow OOM; guard the deref
	if (p_n25dModel->nParam != NULL)
	{
		for (int32_t i = 0; i < p_n25dModel->nParamC; i++)
			free(p_n25dModel->nParam[i].name);
	}
	//nPose may be NULL with nPoseC > 0 after a grow OOM; guard the deref
	if (p_n25dModel->nPose != NULL)
	{
		for (int32_t i = 0; i < p_n25dModel->nPoseC; i++)
		{
			free(p_n25dModel->nPose[i].name);
			free(p_n25dModel->nPose[i].entries);
		}
	}
	//nMotion may be NULL with nMotionC > 0 after a grow OOM; guard the deref
	if (p_n25dModel->nMotion != NULL)
	{
		for (int32_t i = 0; i < p_n25dModel->nMotionC; i++)
		{
			if (p_n25dModel->nMotion[i].curves != NULL)
			{
				for (int32_t j = 0; j < p_n25dModel->nMotion[i].curveC; j++)
					free(p_n25dModel->nMotion[i].curves[j].keys);
				free(p_n25dModel->nMotion[i].curves);
			}
			free(p_n25dModel->nMotion[i].name);
		}
	}
	free(p_n25dModel->nPart);
	free(p_n25dModel->nParam);
	free(p_n25dModel->nPose);
	free(p_n25dModel->nMotion);
	n25dPhysicsFree(&p_n25dModel->nPhysics);
	free(p_n25dModel->nModelName);
	free(p_n25dModel);
}
//Get transformed mesh vertex data as a flat array (x,y,z,r,g,b,a,tu,tv per vertex).
//out_data == NULL: returns the required size in floats. Returns -1 on error.
int32_t n25dGetTransformedVertexData(n25dModel* p_n25dModel, int32_t partID, float* out_data, int32_t max_size)
{
	if (p_n25dModel == NULL || partID < 0 || partID >= p_n25dModel->nPartCount)
		return -1;
	if (!p_n25dModel->nPart[partID].visible)
		return 0;
	n25dMesh* pMesh = &p_n25dModel->nPart[partID].n25dMeshTransform;
	int32_t needed = pMesh->pointcount * 9;
	if (out_data == NULL)
		return needed;
	if (max_size < needed)
		return -1;
	for (int32_t i = 0; i < pMesh->pointcount; i++)
	{
		out_data[i * 9 + 0] = pMesh->x[i];
		out_data[i * 9 + 1] = pMesh->y[i];
		out_data[i * 9 + 2] = pMesh->z[i];
		out_data[i * 9 + 3] = pMesh->r[i];
		out_data[i * 9 + 4] = pMesh->g[i];
		out_data[i * 9 + 5] = pMesh->b[i];
		out_data[i * 9 + 6] = pMesh->a[i];
		out_data[i * 9 + 7] = pMesh->tu[i];
		out_data[i * 9 + 8] = pMesh->tv[i];
	}
	return needed;
}
//Helpers
void* n25dMemoryDynHelper(void* MemPointer, size_t MemorySize, int32_t* MaximumMemory, int32_t MemoryStep)
{
	int64_t newMaximum;
	size_t byteSize;
	void* tmp;

	if (MaximumMemory == NULL || MemorySize == 0 || MemoryStep <= 0)
		return NULL;
	if (MemPointer == NULL)
		newMaximum = MemoryStep;
	else
	{
		if (*MaximumMemory < 0)
			return NULL;
		newMaximum = (int64_t)*MaximumMemory + (int64_t)MemoryStep;
	}
	if (newMaximum <= 0 || newMaximum > (int64_t)INT32_MAX ||
		(uint64_t)newMaximum > (uint64_t)SIZE_MAX / (uint64_t)MemorySize)
		return NULL;
	byteSize = (size_t)newMaximum * MemorySize;

	if (MemPointer == NULL)
		tmp = malloc(byteSize);
	else
		tmp = realloc(MemPointer, byteSize);
	if (tmp != NULL)
		*MaximumMemory = (int32_t)newMaximum;
	// On failure the old allocation and capacity remain unchanged.
	return tmp;
}
static float n25dClamp01(float value)
{
	if (value != value || value <= 0.0f)
		return 0.0f;
	if (value >= 1.0f)
		return 1.0f;
	return value;
}
static void n25dPartApplyAlpha(n25dModel* p_n25dModel, int32_t partID)
{
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		partID < 0 || partID >= p_n25dModel->nPartCount)
		return;
	n25dPart* part = &p_n25dModel->nPart[partID];
	float opacity = part->alpha_base;
	if (part->alpha_param_id >= 0 && part->alpha_param_id < p_n25dModel->nParamC &&
		p_n25dModel->nParam != NULL)
		opacity += p_n25dModel->nParam[part->alpha_param_id].param_cur * part->alpha_scale + part->alpha_offset;
	opacity = part->visible ? n25dClamp01(opacity) : 0.0f;
	n25dMesh* origin = &part->n25dMeshOrigin;
	n25dMesh* transformed = &part->n25dMeshTransform;
	if (origin->pointcount != transformed->pointcount || origin->a == NULL || transformed->a == NULL)
		return;
	for (int32_t i = 0; i < origin->pointcount; i++)
		transformed->a[i] = n25dClamp01(origin->a[i] * opacity);
}
n25dTexture n25dTexture_ptr(void *ptr)
{
	n25dTexture tex;
	memset(&tex, 0, sizeof(n25dTexture));
	tex.ptr = ptr;
	return tex;
}
n25dTexture n25dTexture_id(uint32_t id)
{
	n25dTexture tex;
	memset(&tex, 0, sizeof(n25dTexture));
	tex.id = id;
	return tex;
}

#pragma region RotationControl
void n25dPartSetAnchor(n25dModel* p_n25dModel, int32_t n25dPartID, float x, float y)
{
	assert(p_n25dModel->nPartCount > n25dPartID); //Heap corrupted or wrong ID
	p_n25dModel->nPart[n25dPartID].anchor_x = x;
	p_n25dModel->nPart[n25dPartID].anchor_y = y;
}
void n25dPartAddRotaryParent(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t n25dPartParentID)
{
	assert(p_n25dModel->nPartCount > n25dPartID); //Heap corrupted or wrong ID
	p_n25dModel->nPart[n25dPartID].ParentPartID = n25dPartParentID;
	p_n25dModel->nPart[n25dPartID].ParentPartIDC = p_n25dModel->nPart[n25dPartParentID].ParentPartIDC + 1;
}
#pragma endregion RotationControl
#pragma region ParamsModifier
int32_t n25dModelParamNew(n25dModel* p_n25dModel, char* name, int32_t name_len, float default_param, float min_param, float max_param)
{
	if (p_n25dModel == NULL)
		return -1;
	if (name_len < 0 || name_len > (int32_t)MAX_PARAM_NAME || (name_len > 0 && name == NULL))
		return -1;
	if (p_n25dModel->nParam == NULL)//allocate memory
	{
		n25dParam* grown = n25dMemoryDynHelper(p_n25dModel->nParam, sizeof(n25dParam),
			&p_n25dModel->nParamCMAX, MAX_ALLOC_N25D_PARAMS);
		if (grown == NULL)
			return -1;
		p_n25dModel->nParam = grown;
	}
	if (p_n25dModel->nParamC == p_n25dModel->nParamCMAX)//Allocate more memory if need
	{
		n25dParam* grown = n25dMemoryDynHelper(p_n25dModel->nParam, sizeof(n25dParam),
			&p_n25dModel->nParamCMAX, MAX_ALLOC_N25D_PARAMS);
		if (grown == NULL)
			return -1;
		p_n25dModel->nParam = grown;
	}

	assert(p_n25dModel->nParam != NULL);//Param is not initialized or out of memory

	if (p_n25dModel->nParam == NULL) return -1;//this section need error handling

	assert(p_n25dModel->nParamC < p_n25dModel->nParamCMAX); //Param counter overflow

	//Initialize the new param slot (append-only: index nParamC is never reused)
	n25dParam* p = &p_n25dModel->nParam[p_n25dModel->nParamC];
	p->param_min = min_param;
	p->param_max = max_param;
	//Clamp the default into range so param_cur == param_def at creation
	if (default_param < min_param) default_param = min_param;
	if (default_param > max_param) default_param = max_param;
	p->param_cur = default_param;
	p->param_def = default_param;
	//Name: length is authoritative, NUL terminator is for debug convenience
	p->name = NULL;
	p->name_len = 0;
	if (name_len > 0)
	{
		p->name = (char*)malloc((size_t)name_len + 1);
		if (p->name == NULL)
			return -1;//slot not counted, no part slots added yet
		memcpy(p->name, name, (size_t)name_len);
		p->name[name_len] = '\0';
		p->name_len = name_len;
	}
	//Add params to all parts
	for (int i = 0; i < p_n25dModel->nPartCount; i++)
		n25dPartParamNew(&p_n25dModel->nPart[i]);
	p_n25dModel->nParamC++;
	return p_n25dModel->nParamC - 1;
}

int32_t n25dModelGetParamID(n25dModel* p_n25dModel, char* name, int32_t name_len)
{
	if (p_n25dModel == NULL || name_len <= 0 || name == NULL)
		return -1;
	for (int32_t i = 0; i < p_n25dModel->nParamC; i++)
	{
		if (p_n25dModel->nParam[i].name_len == name_len &&
			memcmp(p_n25dModel->nParam[i].name, name, (size_t)name_len) == 0)
			return i;
	}
	return -1;
}

int32_t n25dModelGetParamCount(n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL)
		return -1;
	return p_n25dModel->nParamC;
}
char* n25dModelGetParamName(n25dModel* p_n25dModel, int32_t paramID, int32_t* name_len)
{
	if (name_len != NULL)
		*name_len = -1;
	if (p_n25dModel == NULL || p_n25dModel->nParam == NULL ||
		paramID < 0 || paramID >= p_n25dModel->nParamC)
		return NULL;
	if (name_len != NULL)
		*name_len = p_n25dModel->nParam[paramID].name_len;
	return p_n25dModel->nParam[paramID].name;
}
float n25dModelGetParamDef(n25dModel* p_n25dModel, int32_t paramID)
{
	if (p_n25dModel == NULL || p_n25dModel->nParam == NULL ||
		paramID < 0 || paramID >= p_n25dModel->nParamC)
		return 0.0f;
	return p_n25dModel->nParam[paramID].param_def;
}
float n25dModelGetParamMin(n25dModel* p_n25dModel, int32_t paramID)
{
	if (p_n25dModel == NULL || p_n25dModel->nParam == NULL ||
		paramID < 0 || paramID >= p_n25dModel->nParamC)
		return 0.0f;
	return p_n25dModel->nParam[paramID].param_min;
}
float n25dModelGetParamMax(n25dModel* p_n25dModel, int32_t paramID)
{
	if (p_n25dModel == NULL || p_n25dModel->nParam == NULL ||
		paramID < 0 || paramID >= p_n25dModel->nParamC)
		return 0.0f;
	return p_n25dModel->nParam[paramID].param_max;
}
float n25dModelGetParamValue(n25dModel* p_n25dModel, int32_t paramID)
{
	if (p_n25dModel == NULL || p_n25dModel->nParam == NULL ||
		paramID < 0 || paramID >= p_n25dModel->nParamC)
		return 0.0f;
	return p_n25dModel->nParam[paramID].param_cur;
}

void n25dModelSetParam(n25dModel* p_n25dModel, int32_t ParamID, float value)
{
	if (p_n25dModel == NULL || ParamID < 0 || ParamID >= p_n25dModel->nParamC)
		return;
	n25dParam* p = &p_n25dModel->nParam[ParamID];
	if (value >= p->param_max)
		value = p->param_max;
	if (value <= p->param_min)
		value = p->param_min;
	p->param_cur = value;
}

void n25dModelApplyParams(n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL)
		return;
	n25dModelTransformationBegin(p_n25dModel);
	//A valid grid replaces position offsets for its two parameters on one part.
	//If evaluation fails, that band stays inactive and the existing per-parameter
	//hi/low/PWL position path is used.
	//Rotation, parent and alpha stages below still run exactly once.
	if (p_n25dModel->nEvaluatorBand != NULL)
		for (int32_t i = 0; i < p_n25dModel->nEvaluatorBandC; i++)
			p_n25dModel->nEvaluatorBand[i].active =
				n25dEvaluatorApplyBand(p_n25dModel, &p_n25dModel->nEvaluatorBand[i]);
	for (int32_t i = 0; i < p_n25dModel->nParamC; i++)
		n25dModelTransformation(p_n25dModel, i, p_n25dModel->nParam[i].param_cur);
	n25dModelTransformationEnd(p_n25dModel);
	for (int32_t i = 0; i < p_n25dModel->nPartCount; i++)
		n25dPartApplyAlpha(p_n25dModel, i);
}

int32_t n25dModelPoseNew(n25dModel* p_n25dModel, char* name, int32_t name_len)
{
	if (p_n25dModel == NULL)
		return -1;
	if (name_len < 0 || name_len > (int32_t)MAX_POSE_NAME || (name_len > 0 && name == NULL))
		return -1;
	if (p_n25dModel->nPose == NULL)//allocate memory
	{
		n25dPose* grown = n25dMemoryDynHelper(p_n25dModel->nPose, sizeof(n25dPose),
			&p_n25dModel->nPoseCMAX, MAX_ALLOC_N25D_POSES);
		if (grown == NULL)
			return -1;
		p_n25dModel->nPose = grown;
	}
	if (p_n25dModel->nPoseC == p_n25dModel->nPoseCMAX)//Allocate more memory if need
	{
		n25dPose* grown = n25dMemoryDynHelper(p_n25dModel->nPose, sizeof(n25dPose),
			&p_n25dModel->nPoseCMAX, MAX_ALLOC_N25D_POSES);
		if (grown == NULL)
			return -1;
		p_n25dModel->nPose = grown;
	}
	if (p_n25dModel->nPose == NULL) return -1;

	//Initialize the new pose slot (append-only: index nPoseC is never reused)
	n25dPose* p = &p_n25dModel->nPose[p_n25dModel->nPoseC];
	p->name = NULL;
	p->name_len = 0;
	p->entries = NULL;
	p->entryC = 0;
	p->entryCMAX = 0;
	if (name_len > 0)
	{
		//Name: length is authoritative, NUL terminator is for debug convenience
		p->name = (char*)malloc((size_t)name_len + 1);
		if (p->name == NULL)
			return -1;
		memcpy(p->name, name, (size_t)name_len);
		p->name[name_len] = '\0';
		p->name_len = name_len;
	}
	p_n25dModel->nPoseC++;
	return p_n25dModel->nPoseC - 1;
}

int32_t n25dModelPoseAddParam(n25dModel* p_n25dModel, int32_t poseID, int32_t paramID, float value)
{
	if (p_n25dModel == NULL || p_n25dModel->nPose == NULL)
		return -1;
	if (poseID < 0 || poseID >= p_n25dModel->nPoseC)
		return -1;
	if (paramID < 0 || paramID >= p_n25dModel->nParamC)
		return -1;
	n25dPose* p = &p_n25dModel->nPose[poseID];
	if (p->entryC == p->entryCMAX)//Allocate more memory if need
	{
		n25dPoseParam* grown = n25dMemoryDynHelper(p->entries, sizeof(n25dPoseParam),
			&p->entryCMAX, MAX_ALLOC_N25D_POSE_ENTRIES);
		if (grown == NULL)
			return -1;
		p->entries = grown;
	}
	if (p->entries == NULL)
		return -1;
	p->entries[p->entryC].param_id = paramID;
	p->entries[p->entryC].value = value;
	p->entryC++;
	return 0;
}

int32_t n25dModelGetPoseID(n25dModel* p_n25dModel, char* name, int32_t name_len)
{
	if (p_n25dModel == NULL || name_len <= 0 || name == NULL)
		return -1;
	for (int32_t i = 0; i < p_n25dModel->nPoseC; i++)
	{
		if (p_n25dModel->nPose[i].name_len == name_len &&
			memcmp(p_n25dModel->nPose[i].name, name, (size_t)name_len) == 0)
			return i;
	}
	return -1;
}

int32_t n25dModelGetPoseCount(n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL)
		return -1;
	return p_n25dModel->nPoseC;
}
char* n25dModelGetPoseName(n25dModel* p_n25dModel, int32_t poseID, int32_t* name_len)
{
	if (name_len != NULL)
		*name_len = -1;
	if (p_n25dModel == NULL || p_n25dModel->nPose == NULL ||
		poseID < 0 || poseID >= p_n25dModel->nPoseC)
		return NULL;
	if (name_len != NULL)
		*name_len = p_n25dModel->nPose[poseID].name_len;
	return p_n25dModel->nPose[poseID].name;
}

void n25dModelApplyPose(n25dModel* p_n25dModel, int32_t poseID)
{
	if (p_n25dModel == NULL || p_n25dModel->nPose == NULL)
		return;
	if (poseID < 0 || poseID >= p_n25dModel->nPoseC)
		return;
	n25dPose* p = &p_n25dModel->nPose[poseID];
	for (int32_t i = 0; i < p->entryC; i++)
		n25dModelSetParam(p_n25dModel, p->entries[i].param_id, p->entries[i].value);
	n25dModelApplyParams(p_n25dModel);
}
//////////////////////////////////////////////////////////////////////////
// Motion (keyframed param curves) section
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionNew(n25dModel* p_n25dModel, char* name, int32_t name_len)
{
	if (p_n25dModel == NULL)
		return -1;
	if (name_len < 0 || name_len > (int32_t)MAX_MOTION_NAME || (name_len > 0 && name == NULL))
		return -1;
	if (p_n25dModel->nMotion == NULL)//allocate memory
	{
		n25dMotion* grown = n25dMemoryDynHelper(p_n25dModel->nMotion, sizeof(n25dMotion),
			&p_n25dModel->nMotionCMAX, MAX_ALLOC_N25D_MOTIONS);
		if (grown == NULL)
			return -1;
		p_n25dModel->nMotion = grown;
	}
	if (p_n25dModel->nMotionC == p_n25dModel->nMotionCMAX)//Allocate more memory if need
	{
		n25dMotion* grown = n25dMemoryDynHelper(p_n25dModel->nMotion, sizeof(n25dMotion),
			&p_n25dModel->nMotionCMAX, MAX_ALLOC_N25D_MOTIONS);
		if (grown == NULL)
			return -1;
		p_n25dModel->nMotion = grown;
	}
	if (p_n25dModel->nMotion == NULL) return -1;

	//Initialize the new motion slot (append-only: index nMotionC is never reused)
	n25dMotion* mo = &p_n25dModel->nMotion[p_n25dModel->nMotionC];
	mo->name = NULL;
	mo->name_len = 0;
	mo->curves = NULL;
	mo->curveC = 0;
	mo->curveCMAX = 0;
	if (name_len > 0)
	{
		//Name: length is authoritative, NUL terminator is for debug convenience
		mo->name = (char*)malloc((size_t)name_len + 1);
		if (mo->name == NULL)
			return -1;
		memcpy(mo->name, name, (size_t)name_len);
		mo->name[name_len] = '\0';
		mo->name_len = name_len;
	}
	p_n25dModel->nMotionC++;
	return p_n25dModel->nMotionC - 1;
}

int32_t n25dModelMotionAddCurve(n25dModel* p_n25dModel, int32_t motionID, int32_t paramID)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return -1;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return -1;
	if (paramID < 0 || paramID >= p_n25dModel->nParamC)
		return -1;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	if (mo->curveC == mo->curveCMAX)//Allocate more memory if need
	{
		n25dMotionCurve* grown = n25dMemoryDynHelper(mo->curves, sizeof(n25dMotionCurve),
			&mo->curveCMAX, MAX_ALLOC_N25D_MOTION_CURVES);
		if (grown == NULL)
			return -1;
		mo->curves = grown;
	}
	if (mo->curves == NULL)
		return -1;
	n25dMotionCurve* c = &mo->curves[mo->curveC];
	c->param_id = paramID;
	c->keys = NULL;
	c->keyC = 0;
	c->keyCMAX = 0;
	mo->curveC++;
	return mo->curveC - 1;
}

int32_t n25dModelMotionCurveAddKey(n25dModel* p_n25dModel, int32_t motionID,
									   int32_t curveIndex, float time, float value)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return -1;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return -1;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	if (curveIndex < 0 || curveIndex >= mo->curveC)
		return -1;
	n25dMotionCurve* c = &mo->curves[curveIndex];
	//Reject NaN and infinities: both break sorted keys and interpolation.
	if (!isfinite((double)time))
		return -1;
	//Keys stay sorted: reject a key earlier than the current last key
	if (c->keyC > 0 && time < c->keys[c->keyC - 1].time)
		return -1;
	if (c->keyC == c->keyCMAX)//Allocate more memory if need
	{
		n25dMotionKey* grown = n25dMemoryDynHelper(c->keys, sizeof(n25dMotionKey),
			&c->keyCMAX, MAX_ALLOC_N25D_MOTION_KEYS);
		if (grown == NULL)
			return -1;
		c->keys = grown;
	}
	if (c->keys == NULL)
		return -1;
	c->keys[c->keyC].time = time;
	c->keys[c->keyC].value = value;
	c->keys[c->keyC].ease = (int32_t)N25EASE_LINEAR;
	c->keys[c->keyC].bz[0] = 0.0f;
	c->keys[c->keyC].bz[1] = 0.0f;
	c->keys[c->keyC].bz[2] = 0.0f;
	c->keys[c->keyC].bz[3] = 0.0f;
	c->keyC++;
	return 0;
}

int32_t n25dModelMotionCurveKeySetEase(n25dModel* p_n25dModel, int32_t motionID,
										   int32_t curveIndex, int32_t keyIndex,
										   int32_t ease,
										   float bz0, float bz1, float bz2, float bz3)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return -1;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return -1;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	if (curveIndex < 0 || curveIndex >= mo->curveC)
		return -1;
	n25dMotionCurve* c = &mo->curves[curveIndex];
	if (keyIndex < 0 || keyIndex >= c->keyC)
		return -1;
	if (ease != (int32_t)N25EASE_LINEAR && ease != (int32_t)N25EASE_BEZIER)
		return -1;
	c->keys[keyIndex].ease = ease;
	c->keys[keyIndex].bz[0] = bz0;
	c->keys[keyIndex].bz[1] = bz1;
	c->keys[keyIndex].bz[2] = bz2;
	c->keys[keyIndex].bz[3] = bz3;
	return 0;
}

int32_t n25dModelGetMotionID(n25dModel* p_n25dModel, char* name, int32_t name_len)
{
	if (p_n25dModel == NULL || name_len <= 0 || name == NULL)
		return -1;
	for (int32_t i = 0; i < p_n25dModel->nMotionC; i++)
	{
		if (p_n25dModel->nMotion[i].name_len == name_len &&
			memcmp(p_n25dModel->nMotion[i].name, name, (size_t)name_len) == 0)
			return i;
	}
	return -1;
}

int32_t n25dModelGetMotionCount(n25dModel* p_n25dModel)
{
	if (p_n25dModel == NULL)
		return -1;
	return p_n25dModel->nMotionC;
}
char* n25dModelGetMotionName(n25dModel* p_n25dModel, int32_t motionID, int32_t* name_len)
{
	if (name_len != NULL)
		*name_len = -1;
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL ||
		motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return NULL;
	if (name_len != NULL)
		*name_len = p_n25dModel->nMotion[motionID].name_len;
	return p_n25dModel->nMotion[motionID].name;
}

int32_t n25dModelMotionGetCurveCount(n25dModel* p_n25dModel, int32_t motionID)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return -1;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return -1;
	return p_n25dModel->nMotion[motionID].curveC;
}

int32_t n25dModelMotionCurveGetParamID(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return -1;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return -1;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	if (curveIndex < 0 || curveIndex >= mo->curveC)
		return -1;
	return mo->curves[curveIndex].param_id;
}

int32_t n25dModelMotionCurveGetKeyCount(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return -1;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return -1;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	if (curveIndex < 0 || curveIndex >= mo->curveC)
		return -1;
	return mo->curves[curveIndex].keyC;
}

float n25dMotionGetDuration(n25dModel* p_n25dModel, int32_t motionID)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return 0.0f;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return 0.0f;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	//Duration = max key time. Seed from the first key (not 0.0f) so it is
	//correct when every key time is negative; 0.0f when the motion has no keys.
	int have = 0;
	float duration = 0.0f;
	for (int32_t i = 0; i < mo->curveC; i++)
	{
		n25dMotionCurve* c = &mo->curves[i];
		for (int32_t j = 0; j < c->keyC; j++)
		{
			if (!have || c->keys[j].time > duration)
			{
				duration = c->keys[j].time;
				have = 1;
			}
		}
	}
	return duration;
}

//Cubic Bezier solve with P0=(0,0), P3=(1,1), control points
//(x1,y1),(x2,y2). Newton iteration on x(u) == t with a bisection fallback.
//Double intermediates keep finite float controls from overflowing to NaN.
static double n25dBezierSolveU(double x1, double x2, double t)
{
	double Ax = 3.0 * x1;
	double Bx = 3.0 * (x2 - x1) - Ax;
	double Cx = 1.0 - Ax - Bx;
	double u = t;
	int converged = 0;
	for (int i = 0; i < 8; i++)
	{
		double bx = ((Cx * u + Bx) * u + Ax) * u - t;
		if (fabs(bx) < 1e-6) { converged = 1; break; } // converged
		double dx = (3.0 * Cx * u + 2.0 * Bx) * u + Ax;
		if (fabs(dx) < 1e-6) break; // flat slope -> bisection fallback
		u -= bx / dx;
		if (u < 0.0) u = 0.0;
		else if (u > 1.0) u = 1.0;
	}
	if (!converged) // Newton did not converge (slope break or 8 iters) -> bisect
	{
		double lo = 0.0, hi = 1.0;
		for (int i = 0; i < 32; i++)
		{
			u = (lo + hi) * 0.5;
			double bx = ((Cx * u + Bx) * u + Ax) * u;
			if (fabs(bx - t) < 1e-6) break;
			if (bx < t) lo = u; else hi = u;
		}
	}
	return u;
}

static double n25dBezierEase(double x1, double y1, double x2, double y2, double t)
{
	if (t <= 0.0) return 0.0;
	if (t >= 1.0) return 1.0;
	double u = n25dBezierSolveU(x1, x2, t);
	double Ay = 3.0 * y1;
	double By = 3.0 * (y2 - y1) - Ay;
	double Cy = 1.0 - Ay - By;
	return ((Cy * u + By) * u + Ay) * u;
}

float n25dMotionCurveValueAt(n25dModel* p_n25dModel, int32_t motionID,
							   int32_t curveIndex, float time)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return 0.0f;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return 0.0f;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	if (curveIndex < 0 || curveIndex >= mo->curveC)
		return 0.0f;
	n25dMotionCurve* c = &mo->curves[curveIndex];
	int32_t n = c->keyC;
	if (n == 0)
		return 0.0f;
	if (n == 1)
		return c->keys[0].value;
	//Hold at the ends of the key range
	if (time <= c->keys[0].time)
		return c->keys[0].value;
	if (time >= c->keys[n - 1].time)
		return c->keys[n - 1].value;
	//Binary search: largest lo with keys[lo].time <= time (ends in [0, n-2])
	int32_t lo = 0, hi = n - 2;
	while (lo < hi)
	{
		int32_t mid = (lo + hi + 1) / 2;
		if (c->keys[mid].time <= time)
			lo = mid;
		else
			hi = mid - 1;
	}
	float t0 = c->keys[lo].time;
	float v0 = c->keys[lo].value;
	float t1 = c->keys[lo + 1].time;
	float v1 = c->keys[lo + 1].value;
	double span = (double)t1 - (double)t0;
	double frac = (span <= 0.0) ? 1.0 : ((double)time - (double)t0) / span;
	double eased = (c->keys[lo].ease == (int32_t)N25EASE_BEZIER)
		? n25dBezierEase(c->keys[lo].bz[0], c->keys[lo].bz[1], c->keys[lo].bz[2], c->keys[lo].bz[3], frac)
		: frac;
	return (float)((double)v0 + ((double)v1 - (double)v0) * eased);
}

void n25dModelSampleMotion(n25dModel* p_n25dModel, int32_t motionID, float time)
{
	if (p_n25dModel == NULL || p_n25dModel->nMotion == NULL)
		return;
	if (motionID < 0 || motionID >= p_n25dModel->nMotionC)
		return;
	n25dMotion* mo = &p_n25dModel->nMotion[motionID];
	for (int32_t c = 0; c < mo->curveC; c++)
	{
		float v = n25dMotionCurveValueAt(p_n25dModel, motionID, c, time);
		n25dModelSetParam(p_n25dModel, mo->curves[c].param_id, v);
	}
	n25dModelApplyParams(p_n25dModel);
}

// Automatic native physics for one instance. The definition remains model-owned;
// springs and both bus snapshots are instance-owned and are not serialized.
static void n25dInstancePhysicsFreeState(n25dInstance* instance)
{
	if (instance == NULL)
		return;
	n25dPhysicsStateFree(&instance->physics_state);
	free(instance->physics_base_values);
	free(instance->physics_published_values);
	free(instance->physics_output_owned);
	instance->physics_base_values = NULL;
	instance->physics_published_values = NULL;
	instance->physics_output_owned = NULL;
	instance->physics_param_count = 0;
	instance->physics_param_capacity = 0;
	instance->physics_accumulator = 0.0;
	instance->physics_dirty = 0;
	memset(&instance->physics_gravity, 0, sizeof(instance->physics_gravity));
	memset(&instance->physics_wind, 0, sizeof(instance->physics_wind));
	instance->physics_force_valid = 0;
	instance->physics_active = 0;
}

static void n25dInstancePhysicsMarkOutputs(n25dInstance* instance)
{
	int32_t i, s, j;
	if (instance == NULL || instance->physics_param_count <= 0 ||
		instance->physics_output_owned == NULL)
		return;
	for (i = 0; i < instance->physics_param_count; i++)
		instance->physics_output_owned[i] = 0;
	for (s = 0; s < instance->model->nPhysics.settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &instance->model->nPhysics.settings[s];
		for (j = 0; j < setting->outputCount; j++)
		{
			const char* id = setting->outputs[j].id;
			int32_t paramID = n25dModelGetParamID(instance->model, (char*)id,
				(int32_t)strlen(id));
			if (paramID >= 0 && paramID < instance->physics_param_count)
				instance->physics_output_owned[paramID] = 1;
		}
	}
}

static int32_t n25dInstancePhysicsValueEqual(double a, double b)
{
	return a == b || (isnan(a) && isnan(b));
}

static int32_t n25dInstancePhysicsParamReferenced(const n25dInstance* instance, int32_t paramID)
{
	const n25dPhysics* definition;
	int32_t s, i;
	if (instance == NULL || instance->model == NULL || paramID < 0 ||
		paramID >= instance->model->nParamC)
		return 0;
	definition = n25dModelGetPhysics(instance->model);
	if (definition == NULL)
		return 0;
	for (s = 0; s < definition->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &definition->settings[s];
		for (i = 0; i < setting->inputCount; i++)
			if (n25dModelGetParamID(instance->model, (char*)setting->inputs[i].id,
				(int32_t)strlen(setting->inputs[i].id)) == paramID)
				return 1;
		for (i = 0; i < setting->outputCount; i++)
			if (n25dModelGetParamID(instance->model, (char*)setting->outputs[i].id,
				(int32_t)strlen(setting->outputs[i].id)) == paramID)
				return 1;
	}
	return 0;
}

//Unreferenced NaNs compare equal in snapshots. A referenced NaN remains dirty
//so the fast path cannot skip the validator that rejects it.
static int32_t n25dInstancePhysicsSnapshotEqual(const n25dInstance* instance,
	int32_t paramID, double a, double b)
{
	if (a == b)
		return 1;
	if (!isnan(a) || !isnan(b))
		return 0;
	return !n25dInstancePhysicsParamReferenced(instance, paramID);
}

//Raw writers do not call back into the instance. A changed value requests
//publication; the next update observes it against the wake thresholds.
static void n25dInstancePhysicsNoteWrites(n25dInstance* instance)
{
	int32_t i;
	if (instance == NULL || !instance->physics_active || instance->model == NULL ||
		instance->physics_published_values == NULL)
		return;
	for (i = 0; i < instance->physics_param_count; i++)
	{
		float current = instance->model->nParam[i].param_cur;
		if (!n25dInstancePhysicsSnapshotEqual(instance, i, current,
			instance->physics_published_values[i]))
			instance->physics_dirty = 1;
	}
}

static int32_t n25dInstancePhysicsForcesChanged(const n25dInstance* instance)
{
	const n25dPhysics* definition;
	if (instance == NULL || instance->model == NULL)
		return 0;
	definition = n25dModelGetPhysics(instance->model);
	if (definition == NULL)
		return 0;
	if (!instance->physics_force_valid)
		return 1;
	return !n25dInstancePhysicsValueEqual(definition->gravity.x, instance->physics_gravity.x) ||
		!n25dInstancePhysicsValueEqual(definition->gravity.y, instance->physics_gravity.y) ||
		!n25dInstancePhysicsValueEqual(definition->wind.x, instance->physics_wind.x) ||
		!n25dInstancePhysicsValueEqual(definition->wind.y, instance->physics_wind.y);
}

static int32_t n25dInstancePhysicsAllCalm(const n25dInstance* instance)
{
	int32_t s;
	if (instance == NULL || !instance->physics_active || instance->model == NULL)
		return 0;
	for (s = 0; s < instance->model->nPhysics.settingCount; s++)
		if (n25dPhysicsStateChainCalm(&instance->physics_state, s) != 1)
			return 0;
	return 1;
}

static int32_t n25dInstancePhysicsReserve(n25dInstance* instance, int32_t count)
{
	float* base;
	float* published;
	unsigned char* owned;
	size_t allocationCount;
	int32_t oldCount = instance->physics_param_count;
	if (count < 0 || count > N25D_PHYSICS_MAX_PARAMS)
		return 0;
	if (count == 0)
	{
		instance->physics_param_count = 0;
		return 1;
	}
	if (count <= instance->physics_param_capacity)
		return 1;
	allocationCount = (size_t)count;
	base = (float*)malloc(allocationCount * sizeof(*base));
	published = (float*)malloc(allocationCount * sizeof(*published));
	owned = (unsigned char*)calloc(allocationCount, sizeof(*owned));
	if (base == NULL || published == NULL || owned == NULL)
	{
		free(base);
		free(published);
		free(owned);
		return 0;
	}
	if (oldCount > 0)
	{
		memcpy(base, instance->physics_base_values, (size_t)oldCount * sizeof(*base));
		memcpy(published, instance->physics_published_values,
			(size_t)oldCount * sizeof(*published));
		memcpy(owned, instance->physics_output_owned, (size_t)oldCount * sizeof(*owned));
	}
	free(instance->physics_base_values);
	free(instance->physics_published_values);
	free(instance->physics_output_owned);
	instance->physics_base_values = base;
	instance->physics_published_values = published;
	instance->physics_output_owned = owned;
	instance->physics_param_capacity = count;
	return 1;
}

//Keep the snapshots in step with append-only model parameters. New entries
//start at their current values; existing base/published entries are retained.
static int32_t n25dInstancePhysicsPrepare(n25dInstance* instance)
{
	int32_t count;
	int32_t oldCount;
	int32_t i;
	if (instance == NULL || instance->model == NULL)
		return 0;
	count = instance->model->nParamC;
	oldCount = instance->physics_param_count;
	if (count < 0 || (count > 0 && instance->model->nParam == NULL) ||
		!n25dInstancePhysicsReserve(instance, count))
		return 0;
	if (count != oldCount)
	{
		instance->physics_dirty = 1;
		n25dPhysicsStateWake(&instance->physics_state);
		if (count > oldCount)
			for (i = oldCount; i < count; i++)
			{
				float value = instance->model->nParam[i].param_cur;
				instance->physics_base_values[i] = value;
				instance->physics_published_values[i] = value;
				instance->physics_output_owned[i] = 0;
			}
		instance->physics_param_count = count;
	}
	return 1;
}

//Raw core writers do not notify the instance. Non-output values always become
//base values; an output becomes a new base only when it differs from the last
//publication. RestoreBase/CaptureBase disambiguate a same-value raw write.
static int32_t n25dInstancePhysicsSyncBase(n25dInstance* instance)
{
	int32_t i;
	if (!n25dInstancePhysicsPrepare(instance))
		return 0;
	n25dInstancePhysicsNoteWrites(instance);
	for (i = 0; i < instance->physics_param_count; i++)
	{
		float current = instance->model->nParam[i].param_cur;
		float previous = instance->physics_base_values[i];
		if (!instance->physics_output_owned[i] ||
			!n25dInstancePhysicsSnapshotEqual(instance, i, current,
				instance->physics_published_values[i]))
			instance->physics_base_values[i] = current;
		if (!n25dInstancePhysicsSnapshotEqual(instance, i, previous,
			instance->physics_base_values[i]))
			instance->physics_dirty = 1;
	}
	return 1;
}

static int32_t n25dInstancePhysicsCaptureBase(n25dInstance* instance)
{
	int32_t i;
	if (!n25dInstancePhysicsPrepare(instance))
		return 0;
	n25dInstancePhysicsNoteWrites(instance);
	for (i = 0; i < instance->physics_param_count; i++)
	{
		float value = instance->model->nParam[i].param_cur;
		//Capture can change either snapshot even when a raw write repeated the
		//published value. Request publication before the calm fast path can skip.
		if (!n25dInstancePhysicsSnapshotEqual(instance, i, instance->physics_base_values[i], value) ||
			!n25dInstancePhysicsSnapshotEqual(instance, i, instance->physics_published_values[i], value))
			instance->physics_dirty = 1;
		instance->physics_base_values[i] = value;
		instance->physics_published_values[i] = value;
	}
	return 1;
}

static int32_t n25dInstancePhysicsRestoreBase(n25dInstance* instance)
{
	int32_t i;
	if (!n25dInstancePhysicsPrepare(instance))
		return 0;
	for (i = 0; i < instance->physics_param_count; i++)
		n25dModelSetParam(instance->model, i, instance->physics_base_values[i]);
	n25dModelApplyParams(instance->model);
	for (i = 0; i < instance->physics_param_count; i++)
		instance->physics_published_values[i] = instance->model->nParam[i].param_cur;
	//RestoreBase changes the visible bus back to non-physics values. The next
	//update must publish the calm springs' outputs before the fast path can skip.
	instance->physics_dirty = 1;
	return 1;
}

static n25dPhysicsParam* n25dInstancePhysicsParams(n25dModel* model)
{
	n25dPhysicsParam* params;
	int32_t count = n25dModelGetParamCount(model);
	int32_t i;
	if (count < 0 || count > N25D_PHYSICS_MAX_PARAMS)
		return NULL;
	params = (n25dPhysicsParam*)calloc((size_t)(count > 0 ? count : 1), sizeof(*params));
	if (params == NULL)
		return NULL;
	for (i = 0; i < count; i++)
	{
		params[i].id = n25dModelGetParamName(model, i, &params[i].idLen);
		params[i].value = n25dModelGetParamValue(model, i);
		params[i].minimum = n25dModelGetParamMin(model, i);
		params[i].maximum = n25dModelGetParamMax(model, i);
		params[i].defaultValue = n25dModelGetParamDef(model, i);
		if (params[i].idLen < 0 || params[i].idLen >= N25D_PHYSICS_ID_LEN ||
			(params[i].id == NULL && params[i].idLen != 0))
		{
			free(params);
			return NULL;
		}
		if (params[i].idLen == 0)
			params[i].id = NULL;
	}
	return params;
}

static void n25dInstancePhysicsPublish(n25dInstance* instance,
	const n25dPhysicsParam* params)
{
	int32_t i;
	for (i = 0; i < instance->physics_param_count; i++)
		n25dModelSetParam(instance->model, i, params[i].value);
	//One recompute publishes the complete composed bus; position, rotation,
	//parent, and alpha stages are not applied again by a separate physics pass.
	n25dModelApplyParams(instance->model);
	for (i = 0; i < instance->physics_param_count; i++)
		instance->physics_published_values[i] = instance->model->nParam[i].param_cur;
	instance->physics_dirty = 0;
}

static int32_t n25dInstancePhysicsInit(n25dInstance* instance)
{
	const n25dPhysics* definition;
	n25dPhysicsParam* params = NULL;
	char msg[256];
	int32_t count;
	if (instance == NULL || instance->model == NULL)
		return 0;
	definition = n25dModelGetPhysics(instance->model);
	if (definition == NULL)
		return 1; //No definition: motion-only instance, no physics allocation.
	msg[0] = 0;
	if (n25dPhysicsStateInit(&instance->physics_state, definition, msg, sizeof(msg)) != 0)
		goto fail;
	if (n25dPhysicsStateSetDeadzone(&instance->physics_state,
		&instance->physics_deadzone) != 0)
		goto fail;
	instance->physics_active = 1;
	if (!n25dInstancePhysicsPrepare(instance))
		goto fail;
	//Snapshot growth retains the active definition's map so ResetPhysics can
	//synchronize its old base. Refresh ownership only for the new definition.
	n25dInstancePhysicsMarkOutputs(instance);
	count = instance->model->nParamC;
	params = n25dInstancePhysicsParams(instance->model);
	if (params == NULL)
		goto fail;
	//A zero-dt evaluation validates every referenced input/output ID without
	//advancing the newly initialized springs.
	if (n25dPhysicsEvaluate(definition, &instance->physics_state, params, count,
		0.0, msg, sizeof(msg)) != 0)
	{
		free(params);
		params = NULL;
		goto fail;
	}
	free(params);
	params = NULL;
	if (!n25dInstancePhysicsCaptureBase(instance))
		goto fail;
	instance->physics_gravity = definition->gravity;
	instance->physics_wind = definition->wind;
	instance->physics_force_valid = 1;
	instance->physics_dirty = 1;
	return 1;

fail:
	free(params);
	n25dInstancePhysicsFreeState(instance);
	return 0;
}

//Internal motion writers run against the saved non-physics bus. This prevents
//a previous physics publication from becoming the next motion/blend base.
static int32_t n25dInstancePhysicsBeforeMotion(n25dInstance* instance)
{
	if (instance == NULL || !instance->physics_active)
		return 1;
	return n25dInstancePhysicsSyncBase(instance) &&
		n25dInstancePhysicsRestoreBase(instance);
}

static int32_t n25dInstancePhysicsAfterMotion(n25dInstance* instance)
{
	if (instance == NULL || !instance->physics_active)
		return 1;
	return n25dInstancePhysicsCaptureBase(instance);
}

int32_t n25dInstanceCapturePhysicsBase(n25dInstance* instance)
{
	if (instance == NULL)
		return -1;
	if (!instance->physics_active)
		return 0;
	return n25dInstancePhysicsCaptureBase(instance) ? 0 : -1;
}

int32_t n25dInstanceRestorePhysicsBase(n25dInstance* instance)
{
	if (instance == NULL)
		return -1;
	if (!instance->physics_active)
		return 0;
	return n25dInstancePhysicsRestoreBase(instance) ? 0 : -1;
}

int32_t n25dInstanceResetPhysics(n25dInstance* instance)
{
	n25dInstance next;
	float* published = NULL;
	int32_t count, i;
	if (instance == NULL || instance->model == NULL)
		return -1;
	count = instance->model->nParamC;
	if (count < 0 || (count > 0 && instance->model->nParam == NULL))
		return -1;
	//Removing the definition cannot fail during re-init. Keep the original
	//removal path allocation-free after a successful base synchronization.
	if (n25dModelGetPhysics(instance->model) == NULL)
	{
		if (!n25dInstancePhysicsBeforeMotion(instance))
			return -1;
		n25dInstancePhysicsFreeState(instance);
		return 0;
	}
	//Save the visible bus before restoring the base. The replacement instance
	//is initialized separately so the old state remains available on failure.
	published = (float*)malloc((size_t)(count > 0 ? count : 1) * sizeof(*published));
	if (published == NULL)
		return -1;
	for (i = 0; i < count; i++)
		published[i] = instance->model->nParam[i].param_cur;
	if (!n25dInstancePhysicsBeforeMotion(instance))
	{
		free(published);
		return -1;
	}
	memset(&next, 0, sizeof(next));
	next.model = instance->model;
	next.physics_deadzone = instance->physics_deadzone;
	if (!n25dInstancePhysicsInit(&next))
	{
		//Re-init failed after the base restore. Put the visible publication back
		//and retain the old springs/snapshots for RestoreBase and a later retry.
		for (i = 0; i < count; i++)
			n25dModelSetParam(instance->model, i, published[i]);
		n25dModelApplyParams(instance->model);
		if (instance->physics_active && instance->physics_published_values != NULL &&
			instance->physics_param_count == count)
			for (i = 0; i < count; i++)
				instance->physics_published_values[i] = instance->model->nParam[i].param_cur;
		free(published);
		return -1;
	}
	//Commit only after the replacement definition and all of its runtime state
	//have initialized successfully. Ownership of next's allocations moves here;
	//next is stack storage and must not be freed separately.
	n25dInstancePhysicsFreeState(instance);
	instance->physics_state = next.physics_state;
	instance->physics_deadzone = next.physics_deadzone;
	instance->physics_active = next.physics_active;
	instance->physics_base_values = next.physics_base_values;
	instance->physics_published_values = next.physics_published_values;
	instance->physics_output_owned = next.physics_output_owned;
	instance->physics_param_count = next.physics_param_count;
	instance->physics_param_capacity = next.physics_param_capacity;
	instance->physics_accumulator = next.physics_accumulator;
	instance->physics_dirty = next.physics_dirty;
	instance->physics_gravity = next.physics_gravity;
	instance->physics_wind = next.physics_wind;
	instance->physics_force_valid = next.physics_force_valid;
	free(published);
	return 0;
}

int32_t n25dInstanceUpdatePhysics(n25dInstance* instance, double dt)
{
	const n25dPhysics* definition;
	n25dPhysicsParam* params = NULL;
	n25dPhysicsState nextState;
	n25dPhysicsSpring* nextSprings = NULL;
	float* nextBase = NULL;
	double accumulator;
	int32_t count;
	int32_t i;
	int32_t steps;
	int32_t dueSteps = 0;
	int32_t rc = -1;
	int32_t forceChanged;
	const double step = N25D_INSTANCE_PHYSICS_STEP;
	if (instance == NULL || instance->model == NULL || !instance->physics_active ||
		!isfinite(dt) || dt < 0.0)
		return -1;
	definition = n25dModelGetPhysics(instance->model);
	if (definition == NULL || !n25dInstancePhysicsSyncBase(instance))
		return -1;
	forceChanged = n25dInstancePhysicsForcesChanged(instance);
	if (forceChanged)
	{
		//Force changes are live inputs, not a new serialized layout. The base-bus
		//observation below wakes them even on the output-only path.
		instance->physics_dirty = 1;
	}
	accumulator = instance->physics_accumulator + dt;
	if (accumulator > N25D_INSTANCE_PHYSICS_MAX_ACCUMULATOR)
		accumulator = N25D_INSTANCE_PHYSICS_MAX_ACCUMULATOR;
	while (accumulator + 1e-9 >= step && dueSteps < N25D_INSTANCE_PHYSICS_MAX_STEPS)
	{
		accumulator -= step;
		if (accumulator < 0.0 && accumulator > -1e-9)
			accumulator = 0.0;
		dueSteps++;
	}
	if (dueSteps == N25D_INSTANCE_PHYSICS_MAX_STEPS)
		accumulator = 0.0;
	//With every chain calm and no bus write pending, fixed steps only consume
	//the accumulator. Avoid all temporary arrays and another transform pass.
	if (!forceChanged && !instance->physics_dirty &&
		n25dInstancePhysicsAllCalm(instance))
	{
		//Equal snapshots do not prove that raw ID or metadata writes are valid.
		//Validate the saved base values with current metadata without allocating.
		if (n25dPhysicsValidateState(definition, &instance->physics_state, NULL, 0) != 0 ||
			n25dPhysicsValidateModelParams(definition, instance->model,
				instance->physics_base_values, NULL, 0) != 0)
			return -1;
		instance->physics_accumulator = accumulator;
		return 0;
	}
	count = instance->model->nParamC;
	params = n25dInstancePhysicsParams(instance->model);
	nextBase = (float*)malloc((size_t)(count > 0 ? count : 1) * sizeof(*nextBase));
	if (params == NULL || nextBase == NULL)
		goto done;
	if (count > 0)
		memcpy(nextBase, instance->physics_base_values, (size_t)count * sizeof(*nextBase));
	nextState = instance->physics_state;
	nextState.springs = instance->physics_state.springs;
	for (i = 0; i < count; i++)
		params[i].value = nextBase[i];
	if (n25dPhysicsStateWakeForParams(definition, &nextState, params, count, NULL, 0) != 0)
		goto done;
	//No spring copy is needed for a render-only call or when observation leaves
	//every chain calm. Otherwise copy once for transactional fixed-step updates.
	if (dueSteps > 0)
	{
		//Multiple settings can share a parameter through an earlier output, so
		//observation alone cannot prove that all springs will remain untouched.
		int32_t needCopy = definition->settingCount > 1;
		for (i = 0; i < definition->settingCount && !needCopy; i++)
			if (!nextState.chains[i].calm)
			{
				needCopy = 1;
				break;
			}
		if (needCopy && instance->physics_state.count > 0)
		{
			nextSprings = (n25dPhysicsSpring*)malloc((size_t)instance->physics_state.count *
				sizeof(*nextSprings));
			if (nextSprings == NULL)
				goto done;
			memcpy(nextSprings, instance->physics_state.springs,
				(size_t)instance->physics_state.count * sizeof(*nextSprings));
			nextState.springs = nextSprings;
		}
	}
	for (steps = 0; steps < dueSteps; steps++)
	{
		//Each step starts from the saved base bus. Non-output values follow the
		//published bus; output bases stay untouched so Weight<100 cannot feed
		//back a previous physics result into the next step.
		for (i = 0; i < count; i++)
			params[i].value = nextBase[i];
		rc = n25dPhysicsEvaluate(definition, &nextState, params, count, step, NULL, 0);
		if (rc != 0)
			goto done;
		for (i = 0; i < count; i++)
			if (!instance->physics_output_owned[i])
				nextBase[i] = params[i].value;
	}
	//Publish once after all due steps. A render-only call takes this same path
	//with zero steps, so position/rotation/alpha are recomputed only once.
	for (i = 0; i < count; i++)
		params[i].value = nextBase[i];
	rc = n25dPhysicsEvaluateOutputs(definition, &nextState, params, count, NULL, 0);
	if (rc != 0)
		goto done;
	n25dInstancePhysicsPublish(instance, params);
	if (count > 0)
		memcpy(instance->physics_base_values, nextBase, (size_t)count * sizeof(*nextBase));
	if (nextSprings != NULL)
		memcpy(instance->physics_state.springs, nextSprings,
			(size_t)instance->physics_state.count * sizeof(*nextSprings));
	memcpy(instance->physics_state.chains, nextState.chains,
		sizeof(instance->physics_state.chains));
	instance->physics_state.chainCount = nextState.chainCount;
	instance->physics_state.layoutHash = nextState.layoutHash;
	instance->physics_state.deadzone = nextState.deadzone;
	instance->physics_accumulator = accumulator;
	instance->physics_gravity = definition->gravity;
	instance->physics_wind = definition->wind;
	instance->physics_force_valid = 1;
	rc = 0;

 done:
	free(nextSprings);
	free(nextBase);
	free(params);
	return rc;
}

int32_t n25dInstancePhysicsSettingCount(const n25dInstance* instance)
{
	if (instance == NULL || !instance->physics_active || instance->model == NULL ||
		!instance->model->nPhysicsPresent)
		return 0;
	return instance->model->nPhysics.settingCount;
}

int32_t n25dInstancePhysicsVertexCount(const n25dInstance* instance)
{
	if (instance == NULL || !instance->physics_active || instance->model == NULL ||
		!instance->model->nPhysicsPresent)
		return 0;
	return instance->model->nPhysics.vertexCount;
}

int32_t n25dInstanceSetPhysicsDeadzone(n25dInstance* instance,
	const n25dPhysicsDeadzoneConfig* config)
{
	if (instance == NULL || !instance->physics_active ||
		n25dPhysicsStateSetDeadzone(&instance->physics_state, config) != 0)
		return -1;
	instance->physics_deadzone = instance->physics_state.deadzone;
	instance->physics_dirty = 1;
	return 0;
}

int32_t n25dInstancePhysicsChainCalm(const n25dInstance* instance, int32_t settingIndex)
{
	if (instance == NULL || !instance->physics_active || instance->model == NULL)
		return -1;
	return n25dPhysicsStateChainCalm(&instance->physics_state, settingIndex);
}


// Independent playback instance section. Each instance owns one model and all clocks.
static int32_t n25dInstanceMotionValid(n25dInstance* instance, int32_t motionID)
{
	return instance != NULL && instance->model != NULL &&
		instance->model->nMotion != NULL && motionID >= 0 &&
		motionID < instance->model->nMotionC;
}

static float n25dInstanceDuration(n25dInstance* instance, int32_t motionID)
{
	if (!n25dInstanceMotionValid(instance, motionID))
		return 0.0f;
	float duration = n25dMotionGetDuration(instance->model, motionID);
	if (!isfinite((double)duration) || duration <= 0.0f)
		return 0.0f;
	return duration;
}

static int32_t n25dInstanceReserveBase(n25dInstance* instance)
{
	int32_t count = instance->model->nParamC;
	if (count < 0 || (count > 0 && instance->model->nParam == NULL))
		return 0;
	if (count <= instance->base_capacity)
		return 1;
	if ((size_t)count > SIZE_MAX / sizeof(float))
		return 0;
	float* grown = (float*)realloc(instance->base_values, (size_t)count * sizeof(float));
	if (grown == NULL)
		return 0;
	instance->base_values = grown;
	instance->base_capacity = count;
	return 1;
}

static int32_t n25dInstanceCaptureBase(n25dInstance* instance)
{
	//Reserve before restoring the published physics bus. If this realloc fails,
	//the caller still sees the prior publication rather than a restored base.
	if (!n25dInstanceReserveBase(instance))
		return 0;
	if (!n25dInstancePhysicsBeforeMotion(instance))
		return 0;
	for (int32_t i = 0; i < instance->model->nParamC; i++)
		instance->base_values[i] = instance->model->nParam[i].param_cur;
	instance->base_count = instance->model->nParamC;
	instance->base_valid = 1;
	return 1;
}

static int32_t n25dInstanceExtendBase(n25dInstance* instance)
{
	int32_t old_count = instance->base_count;
	if (!n25dInstanceReserveBase(instance))
		return 0;
	if (instance->base_valid && instance->model->nParamC > old_count)
	{
		for (int32_t i = old_count; i < instance->model->nParamC; i++)
			instance->base_values[i] = instance->model->nParam[i].param_cur;
	}
	if (instance->base_valid)
		instance->base_count = instance->model->nParamC;
	return 1;
}

// Blend from a snapshot for params missing from either side. Params owned by
// neither side are not written. Curve order matches n25dModelSampleMotion.
static int32_t n25dInstanceWriteBlend(n25dInstance* instance, double weight)
{
	if (instance == NULL || !instance->base_valid ||
		!n25dInstanceMotionValid(instance, instance->active))
		return 0;
	//Preflight the motion-base grow before restoring physics. ExtendBase then
	//only fills the snapshot and cannot fail on a second realloc.
	if (!n25dInstanceReserveBase(instance))
		return 0;
	if (!n25dInstancePhysicsBeforeMotion(instance))
		return 0;
	if (!n25dInstanceExtendBase(instance))
		return 0;
	if (!(weight >= 0.0))
		weight = 0.0;
	if (weight > 1.0)
		weight = 1.0;
	double old_weight = 1.0 - weight;
	int32_t old_id = instance->outgoing;
	int32_t new_id = instance->active;
	float old_time = instance->outgoing_time;
	float new_time = instance->time;
	if (instance->transition == 3)
	{
		old_id = instance->active;
		old_time = instance->time;
		new_id = -1;
	}
	n25dMotion* old_motion = NULL;
	if (n25dInstanceMotionValid(instance, old_id))
		old_motion = &instance->model->nMotion[old_id];
	n25dMotion* new_motion = NULL;
	if (n25dInstanceMotionValid(instance, new_id))
		new_motion = &instance->model->nMotion[new_id];
	for (int32_t i = 0; i < instance->model->nParamC; i++)
	{
		float old_value = instance->base_values[i];
		float new_value = instance->base_values[i];
		int32_t old_owned = 0;
		int32_t new_owned = 0;
		if (old_motion != NULL)
		{
			for (int32_t c = 0; c < old_motion->curveC; c++)
			{
				n25dMotionCurve* curve = &old_motion->curves[c];
				if (curve->param_id == i)
				{
					old_value = n25dMotionCurveValueAt(instance->model, old_id, c, old_time);
					old_owned = 1;
				}
			}
		}
		if (new_motion != NULL)
		{
			for (int32_t c = 0; c < new_motion->curveC; c++)
			{
				n25dMotionCurve* curve = &new_motion->curves[c];
				if (curve->param_id == i)
				{
					new_value = n25dMotionCurveValueAt(instance->model, new_id, c, new_time);
					new_owned = 1;
				}
			}
		}
		if (!old_owned && !new_owned)
			continue;
		double value;
		if (weight <= 0.0)
			value = (double)old_value;
		else if (weight >= 1.0)
			value = (double)new_value;
		else
			value = old_weight * (double)old_value + weight * (double)new_value;
		n25dModelSetParam(instance->model, i, (float)value);
	}
	n25dModelApplyParams(instance->model);
	return n25dInstancePhysicsAfterMotion(instance);
}

static int32_t n25dInstanceSampleActive(n25dInstance* instance)
{
	if (!n25dInstanceMotionValid(instance, instance->active) ||
		!n25dInstancePhysicsBeforeMotion(instance))
		return 0;
	n25dModelSampleMotion(instance->model, instance->active, instance->time);
	return n25dInstancePhysicsAfterMotion(instance);
}

static void n25dInstanceStop(n25dInstance* instance)
{
	instance->active = -1;
	instance->time = 0.0f;
	instance->outgoing = -1;
	instance->outgoing_time = 0.0f;
	instance->transition = 0;
	instance->transition_elapsed = 0.0;
	instance->transition_duration = 0.0;
	instance->base_count = 0;
	instance->base_valid = 0;
	instance->playing = 0;
}

static int32_t n25dInstanceStartNext(n25dInstance* instance)
{
	while (instance->queue_count > 0)
	{
		int32_t id = instance->queue[instance->queue_head];
		instance->queue_head = (instance->queue_head + 1) % N25D_INSTANCE_MAX_QUEUE;
		instance->queue_count--;
		if (!n25dInstanceMotionValid(instance, id))
			continue;
		instance->active = id;
		instance->time = 0.0f;
		instance->outgoing = -1;
		instance->outgoing_time = 0.0f;
		instance->transition = 0;
		instance->transition_elapsed = 0.0;
		instance->transition_duration = 0.0;
		instance->base_valid = 0;
		instance->playing = instance->paused ? 0 : 1;
		return 1;
	}
	n25dInstanceStop(instance);
	return 0;
}

// Advance one clock. Positive durations alone wrap. Non-looping clocks hold at
// duration and return the unused dt; zero/negative durations complete at time 0.
static double n25dInstanceAdvanceClock(n25dInstance* instance, int32_t motionID,
	float* clock, double dt, int32_t* completed)
{
	float duration = n25dInstanceDuration(instance, motionID);
	*completed = 0;
	if (dt < 0.0)
		dt = 0.0;
	if (duration <= 0.0f)
	{
		*clock = 0.0f;
		*completed = 1;
		return dt;
	}
	if (instance->loop)
	{
		double next = (double)*clock + dt;
		*clock = (float)fmod(next, (double)duration);
		return 0.0;
	}
	double left = (double)duration - (double)*clock;
	if (left <= 0.0)
	{
		*clock = duration;
		*completed = 1;
		return dt;
	}
	if (dt >= left)
	{
		*clock = duration;
		*completed = 1;
		return dt - left;
	}
	*clock = (float)((double)*clock + dt);
	return 0.0;
}

static void n25dInstanceProcessActive(n25dInstance* instance, double dt)
{
	while (instance->active >= 0)
	{
		if (!n25dInstanceMotionValid(instance, instance->active))
		{
			n25dInstanceStop(instance);
			return;
		}
		int32_t completed = 0;
		float previous_time = instance->time;
		double left = n25dInstanceAdvanceClock(instance, instance->active, &instance->time,
			dt, &completed);
		if (!n25dInstanceSampleActive(instance))
		{
			instance->time = previous_time;
			return;
		}
		if (!completed)
			return;
		dt = left;
		if (!n25dInstanceStartNext(instance))
			return;
	}
}

n25dInstance* n25dInstanceNew(n25dModel* model)
{
	if (model == NULL)
		return NULL;
	n25dInstance* instance = (n25dInstance*)calloc(1, sizeof(n25dInstance));
	if (instance == NULL)
		return NULL;
	instance->model = model;
	n25dPhysicsDeadzoneDefault(&instance->physics_deadzone);
	instance->active = -1;
	instance->outgoing = -1;
	if (!n25dInstancePhysicsInit(instance))
	{
		n25dInstancePhysicsFreeState(instance);
		free(instance);
		return NULL; //Ownership remains with the caller on construction failure.
	}
	return instance;
}

void n25dInstanceFree(n25dInstance* instance)
{
	if (instance == NULL)
		return;
	//Springs and snapshots do not retain the definition; release them before
	//the owned model (and therefore its native definition) is freed.
	n25dInstancePhysicsFreeState(instance);
	free(instance->base_values);
	n25dModelFree(instance->model);
	free(instance);
}

n25dModel* n25dInstanceGetModel(n25dInstance* instance)
{
	return instance == NULL ? NULL : instance->model;
}

int32_t n25dInstancePlay(n25dInstance* instance, int32_t motionID)
{
	if (!n25dInstanceMotionValid(instance, motionID))
		return -1;
	n25dInstanceStop(instance);
	instance->active = motionID;
	instance->paused = 0;
	instance->playing = 1;
	return n25dInstanceSampleActive(instance) ? 0 : -1;
}

void n25dInstancePause(n25dInstance* instance)
{
	if (instance != NULL)
	{
		instance->paused = 1;
		instance->playing = 0;
	}
}

void n25dInstanceResume(n25dInstance* instance)
{
	if (instance == NULL)
		return;
	instance->paused = 0;
	if (n25dInstanceMotionValid(instance, instance->active))
		instance->playing = 1;
}

int32_t n25dInstanceSeek(n25dInstance* instance, float time)
{
	if (instance == NULL || !n25dInstanceMotionValid(instance, instance->active) ||
		!isfinite((double)time))
		return -1;
	float previous_time = instance->time;
	float duration = n25dInstanceDuration(instance, instance->active);
	if (duration <= 0.0f || time <= 0.0f)
		instance->time = 0.0f;
	else if (instance->loop && time >= duration)
		instance->time = (float)fmod((double)time, (double)duration);
	else if (time >= duration)
		instance->time = duration;
	else
		instance->time = time;
	if (instance->transition != 0)
	{
		double weight = instance->transition_duration > 0.0
			? instance->transition_elapsed / instance->transition_duration : 1.0;
		if (!n25dInstanceWriteBlend(instance, weight))
		{
			instance->time = previous_time;
			return -1;
		}
	}
	else if (!n25dInstanceSampleActive(instance))
	{
		instance->time = previous_time;
		return -1;
	}
	return 0;
}

void n25dInstanceSetLoop(n25dInstance* instance, int32_t loop)
{
	if (instance != NULL)
		instance->loop = loop != 0;
}

int32_t n25dInstanceFade(n25dInstance* instance, float duration)
{
	if (instance == NULL || !n25dInstanceMotionValid(instance, instance->active) ||
		instance->transition != 0 || !isfinite((double)duration) || duration < 0.0f)
		return -1;
	if (duration == 0.0f)
		return n25dInstanceSampleActive(instance) ? 0 : -1;
	if (!n25dInstanceCaptureBase(instance))
		return -1;
	instance->outgoing = -1;
	instance->outgoing_time = 0.0f;
	instance->transition = 1;
	instance->transition_elapsed = 0.0;
	instance->transition_duration = (double)duration;
	return n25dInstanceWriteBlend(instance, 0.0) ? 0 : -1;
}

int32_t n25dInstanceFadeOut(n25dInstance* instance, float duration)
{
	if (instance == NULL || !n25dInstanceMotionValid(instance, instance->active) ||
		instance->transition != 0 || !isfinite((double)duration) || duration < 0.0f)
		return -1;
	if (!n25dInstanceCaptureBase(instance))
		return -1;
	instance->outgoing = -1;
	instance->outgoing_time = 0.0f;
	instance->transition = 3;
	instance->transition_elapsed = 0.0;
	instance->transition_duration = (double)duration;
	if (duration == 0.0f)
	{
		if (!n25dInstanceWriteBlend(instance, 1.0))
			return -1;
		instance->transition = 0;
		instance->transition_elapsed = 0.0;
		instance->transition_duration = 0.0;
		instance->base_valid = 0;
		if (instance->queue_count > 0)
		{
			if (n25dInstanceStartNext(instance) && !n25dInstanceSampleActive(instance))
				return -1;
		}
		else
			n25dInstanceStop(instance);
		return 0;
	}
	return n25dInstanceWriteBlend(instance, 0.0) ? 0 : -1;
}

int32_t n25dInstanceCrossfade(n25dInstance* instance, int32_t motionID, float duration)
{
	if (instance == NULL || !n25dInstanceMotionValid(instance, instance->active) ||
		!n25dInstanceMotionValid(instance, motionID) || instance->transition != 0 ||
		!isfinite((double)duration) || duration < 0.0f)
		return -1;
	int32_t old_motion = instance->active;
	float old_time = instance->time;
	if (!n25dInstanceCaptureBase(instance))
		return -1;
	instance->outgoing = old_motion;
	instance->outgoing_time = old_time;
	instance->active = motionID;
	instance->time = 0.0f;
	instance->transition = 2;
	instance->transition_elapsed = 0.0;
	instance->transition_duration = (double)duration;
	if (duration == 0.0f)
	{
		if (!n25dInstanceWriteBlend(instance, 1.0))
			return -1;
		instance->outgoing = -1;
		instance->outgoing_time = 0.0f;
		instance->transition = 0;
		instance->transition_duration = 0.0;
		instance->base_valid = 0;
		return 0;
	}
	return n25dInstanceWriteBlend(instance, 0.0) ? 0 : -1;
}

int32_t n25dInstanceQueue(n25dInstance* instance, int32_t motionID)
{
	if (!n25dInstanceMotionValid(instance, motionID) ||
		instance->queue_count >= N25D_INSTANCE_MAX_QUEUE)
		return -1;
	//An idle start samples after consuming the queue entry. Reserve the physics
	//snapshots first so an allocation failure leaves queue and transport intact.
	if (instance->active < 0 && instance->physics_active &&
		!n25dInstancePhysicsPrepare(instance))
		return -1;
	int32_t tail = (instance->queue_head + instance->queue_count) % N25D_INSTANCE_MAX_QUEUE;
	instance->queue[tail] = motionID;
	instance->queue_count++;
	if (instance->active < 0 && n25dInstanceStartNext(instance))
		return n25dInstanceSampleActive(instance) ? 0 : -1;
	return 0;
}

void n25dInstanceUpdateMotion(n25dInstance* instance, float dt)
{
	if (instance == NULL || !n25dInstanceMotionValid(instance, instance->active) ||
		!instance->playing || !isfinite((double)dt) || dt < 0.0f)
		return;
	double remaining = (double)dt;
	if (instance->transition != 0)
	{
		float previous_time = instance->time;
		float previous_outgoing_time = instance->outgoing_time;
		double previous_elapsed = instance->transition_elapsed;
		int32_t fade_out = instance->transition == 3;
		double duration = instance->transition_duration;
		double left = duration > instance->transition_elapsed
			? duration - instance->transition_elapsed : 0.0;
		int32_t ends = remaining >= left;
		double step = ends ? left : remaining;
		int32_t completed = 0;
		double overflow = n25dInstanceAdvanceClock(instance, instance->active,
			&instance->time, step, &completed);
		if (n25dInstanceMotionValid(instance, instance->outgoing))
		{
			int32_t outgoing_completed = 0;
			n25dInstanceAdvanceClock(instance, instance->outgoing, &instance->outgoing_time,
				step, &outgoing_completed);
		}
		remaining -= step;
		if (completed || ends)
		{
			if (ends)
				instance->transition_elapsed = duration;
			if (!n25dInstanceWriteBlend(instance, 1.0))
			{
				instance->time = previous_time;
				instance->outgoing_time = previous_outgoing_time;
				instance->transition_elapsed = previous_elapsed;
				return;
			}
			instance->outgoing = -1;
			instance->outgoing_time = 0.0f;
			instance->transition = 0;
			instance->transition_elapsed = 0.0;
			instance->transition_duration = 0.0;
			instance->base_valid = 0;
			if (fade_out)
			{
				double carry = completed ? remaining + overflow : remaining;
				if (instance->queue_count > 0)
				{
					if (n25dInstanceStartNext(instance))
						n25dInstanceProcessActive(instance, carry);
				}
				else
					n25dInstanceStop(instance);
			}
			else if (completed)
			{
				double carry = remaining + overflow;
				if (!n25dInstanceSampleActive(instance))
					return;
				if (instance->queue_count > 0)
				{
					if (n25dInstanceStartNext(instance))
						n25dInstanceProcessActive(instance, carry);
				}
				else
					n25dInstanceStop(instance);
			}
			else
				n25dInstanceProcessActive(instance, remaining);
		}
		else
		{
			instance->transition_elapsed += step;
			if (!n25dInstanceWriteBlend(instance,
				instance->transition_elapsed / instance->transition_duration))
			{
				instance->time = previous_time;
				instance->outgoing_time = previous_outgoing_time;
				instance->transition_elapsed = previous_elapsed;
				return;
			}
		}
		return;
	}
	n25dInstanceProcessActive(instance, remaining);
}

void n25dInstanceUpdate(n25dInstance* instance, float dt)
{
	if (instance == NULL || !isfinite((double)dt) || dt < 0.0f)
		return;
	n25dInstanceUpdateMotion(instance, dt);
	(void)n25dInstanceUpdatePhysics(instance, (double)dt);
}

int32_t n25dPartParamNew(n25dPart* pPart)
{
	if (pPart->n25dMeshParam == NULL)//allocate memory
	{
		n25dMatrixTransform* grown = n25dMemoryDynHelper(pPart->n25dMeshParam, sizeof(n25dMatrixTransform),
			&pPart->n25dMeshParamCMAX, MAX_ALLOC_N25D_PARAMS);
		if (grown == NULL)
			return -1;
		pPart->n25dMeshParam = grown;
	}
	if (pPart->n25dMeshParamC == pPart->n25dMeshParamCMAX)//Allocate more memory if need
	{
		n25dMatrixTransform* grown = n25dMemoryDynHelper(pPart->n25dMeshParam, sizeof(n25dMatrixTransform),
			&pPart->n25dMeshParamCMAX, MAX_ALLOC_N25D_PARAMS);
		if (grown == NULL)
			return -1;
		pPart->n25dMeshParam = grown;
	}
	if (pPart->n25dMeshParam == NULL || pPart->n25dMeshParamC >= pPart->n25dMeshParamCMAX)
		return -1;//Part is not initialized or out of memory

															  //rotation
	pPart->n25dMeshParam[pPart->n25dMeshParamC].angle_hi = 0.0f;
	pPart->n25dMeshParam[pPart->n25dMeshParamC].angle_low = 0.0f;
	pPart->n25dMeshParam[pPart->n25dMeshParamC].x_hi = (float*)malloc(pPart->pointcount * sizeof(float));
	pPart->n25dMeshParam[pPart->n25dMeshParamC].y_hi = (float*)malloc(pPart->pointcount * sizeof(float));
	pPart->n25dMeshParam[pPart->n25dMeshParamC].x_low = (float*)malloc(pPart->pointcount * sizeof(float));
	pPart->n25dMeshParam[pPart->n25dMeshParamC].y_low = (float*)malloc(pPart->pointcount * sizeof(float));
	//out of memory check
	if (pPart->n25dMeshParam[pPart->n25dMeshParamC].x_hi == NULL ||
		pPart->n25dMeshParam[pPart->n25dMeshParamC].y_hi == NULL ||
		pPart->n25dMeshParam[pPart->n25dMeshParamC].x_low == NULL ||
		pPart->n25dMeshParam[pPart->n25dMeshParamC].y_low == NULL)
	{
		free(pPart->n25dMeshParam[pPart->n25dMeshParamC].x_hi);
		free(pPart->n25dMeshParam[pPart->n25dMeshParamC].y_hi);
		free(pPart->n25dMeshParam[pPart->n25dMeshParamC].x_low);
		free(pPart->n25dMeshParam[pPart->n25dMeshParamC].y_low);
		return -1;
	}
	for (int i = 0; i < pPart->pointcount; i++)
	{
		pPart->n25dMeshParam[pPart->n25dMeshParamC].x_hi[i] = 0.0f;
		pPart->n25dMeshParam[pPart->n25dMeshParamC].y_hi[i] = 0.0f;
		pPart->n25dMeshParam[pPart->n25dMeshParamC].x_low[i] = 0.0f;
		pPart->n25dMeshParam[pPart->n25dMeshParamC].y_low[i] = 0.0f;
	}

	pPart->n25dMeshParamC++;
	return 0;
}
//Assign control
void n25dPartSetParamVertexPos(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID, int32_t Key, int32_t v, float x, float y)
{
	//Part is not initialized
	assert(p_n25dModel->nPart != NULL);

	//Part counter overflow
	assert(p_n25dModel->nPartCount > n25dPartID);

	//Mesh parameter is not initialized (do you use n25dModelParamNew() first?)
	assert(p_n25dModel->nPart[n25dPartID].n25dMeshParam != NULL);

	//Param counter overflow
	assert(p_n25dModel->nParamC > ParamID);
	if (Key >= 1)
	{
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].x_hi[v] = x;
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].y_hi[v] = y;
	}
	else if (Key <= -1)
	{
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].x_low[v] = x;
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].y_low[v] = y;
	}
	else //zero
	{
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].x_low[v] = 0.0f;
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].y_low[v] = 0.0f;
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].x_hi[v] = 0.0f;
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].y_hi[v] = 0.0f;
	}
}

static void n25dPwlTrackFree(n25dMeshPwlTrack* track)
{
	if (track == NULL)
		return;
	free(track->values);
	free(track->x);
	free(track->y);
	free(track);
}

static n25dMeshPwlTrack* n25dPartPwlGet(const n25dPart* pPart, int32_t ParamID)
{
	if (pPart == NULL || ParamID < 0 || pPart->n25dMeshPwl == NULL ||
		ParamID >= pPart->n25dMeshPwlCMAX)
		return NULL;
	return pPart->n25dMeshPwl[ParamID];
}

static n25dMeshPwlTrack* n25dPwlTrackAlloc(int32_t keyC, int32_t pointcount)
{
	int64_t points;
	n25dMeshPwlTrack* track;
	if (keyC <= 0 || keyC > N25D_MAX_MORPH_KEYS || pointcount <= 0)
		return NULL;
	points = (int64_t)keyC * (int64_t)pointcount;
	if (points <= 0 || (uint64_t)points > (uint64_t)((size_t)-1) / (uint64_t)sizeof(float))
		return NULL;
	track = (n25dMeshPwlTrack*)calloc(1, sizeof(n25dMeshPwlTrack));
	if (track == NULL)
		return NULL;
	track->keyC = keyC;
	track->pointcount = pointcount;
	track->values = (float*)malloc((size_t)keyC * sizeof(float));
	track->x = (float*)malloc((size_t)points * sizeof(float));
	track->y = (float*)malloc((size_t)points * sizeof(float));
	if (track->values == NULL || track->x == NULL || track->y == NULL)
	{
		n25dPwlTrackFree(track);
		return NULL;
	}
	return track;
}

static int32_t n25dPartPwlEnsure(n25dPart* pPart, int32_t ParamID)
{
	int32_t oldCap, newCap, i;
	n25dMeshPwlTrack** grown;
	if (pPart->n25dMeshPwl != NULL && ParamID < pPart->n25dMeshPwlCMAX)
		return 0;
	oldCap = (pPart->n25dMeshPwl != NULL) ? pPart->n25dMeshPwlCMAX : 0;
	newCap = ParamID + 1;
	if (newCap < MAX_ALLOC_N25D_PARAMS)
		newCap = MAX_ALLOC_N25D_PARAMS;
	if (newCap <= oldCap || (size_t)newCap > (size_t)-1 / sizeof(*grown))
		return -1;
	grown = (n25dMeshPwlTrack**)realloc(pPart->n25dMeshPwl,
		(size_t)newCap * sizeof(*grown));
	if (grown == NULL)
		return -1;
	for (i = oldCap; i < newCap; i++)
		grown[i] = NULL;
	pPart->n25dMeshPwl = grown;
	pPart->n25dMeshPwlCMAX = newCap;
	return 0;
}

int32_t n25dPartSetParamVertexPosPwl(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID,
	const float* values, int32_t keyC, const float* x, const float* y)
{
	n25dPart* part;
	n25dMeshPwlTrack* track;
	int64_t points, i;
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount ||
		ParamID < 0 || ParamID >= p_n25dModel->nParamC ||
		values == NULL || x == NULL || y == NULL ||
		keyC <= 0 || keyC > N25D_MAX_MORPH_KEYS)
		return -1;
	part = &p_n25dModel->nPart[n25dPartID];
	if (part->pointcount <= 0)
		return -1;
	for (i = 0; i < keyC; i++)
		if (!isfinite((double)values[i]) ||
			(i > 0 && !(values[i - 1] < values[i])))
			return -1;
	points = (int64_t)keyC * (int64_t)part->pointcount;
	if (points <= 0 || (uint64_t)points > (uint64_t)((size_t)-1) / (uint64_t)sizeof(float))
		return -1;
	for (i = 0; i < points; i++)
		if (!isfinite((double)x[i]) || !isfinite((double)y[i]))
			return -1;
	track = n25dPwlTrackAlloc(keyC, part->pointcount);
	if (track == NULL)
		return -1;
	memcpy(track->values, values, (size_t)keyC * sizeof(float));
	memcpy(track->x, x, (size_t)points * sizeof(float));
	memcpy(track->y, y, (size_t)points * sizeof(float));
	if (n25dPartPwlEnsure(part, ParamID) != 0)
	{
		n25dPwlTrackFree(track);
		return -1;
	}
	n25dPwlTrackFree(part->n25dMeshPwl[ParamID]);
	part->n25dMeshPwl[ParamID] = track;
	return 0;
}

int32_t n25dPartClearParamVertexPosPwl(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID)
{
	n25dPart* part;
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount ||
		ParamID < 0 || ParamID >= p_n25dModel->nParamC)
		return -1;
	part = &p_n25dModel->nPart[n25dPartID];
	if (part->n25dMeshPwl != NULL && ParamID < part->n25dMeshPwlCMAX)
	{
		n25dPwlTrackFree(part->n25dMeshPwl[ParamID]);
		part->n25dMeshPwl[ParamID] = NULL;
	}
	return 0;
}

int32_t n25dPartGetParamVertexPosPwlKeyCount(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID)
{
	n25dMeshPwlTrack* track;
	if (p_n25dModel == NULL || p_n25dModel->nPart == NULL ||
		n25dPartID < 0 || n25dPartID >= p_n25dModel->nPartCount ||
		ParamID < 0 || ParamID >= p_n25dModel->nParamC)
		return -1;
	track = n25dPartPwlGet(&p_n25dModel->nPart[n25dPartID], ParamID);
	return (track != NULL) ? track->keyC : -1;
}

void n25dPartSetParamRotate(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID, int32_t Key, float angle_rad)
{
	//Part is not initialized
	assert(p_n25dModel->nPart != NULL);

	//Part counter overflow
	assert(p_n25dModel->nPartCount > n25dPartID);

	//Mesh parameter is not initialized (do you use n25dModelParamNew() first?)
	assert(p_n25dModel->nPart[n25dPartID].n25dMeshParam != NULL);

	//Param counter overflow
	assert(p_n25dModel->nParamC > ParamID);

	if (Key >= 1)
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].angle_hi = angle_rad;
	else if (Key <= -1)
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].angle_low = angle_rad;
	else //zero
	{
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].angle_hi = 0.0f;
		p_n25dModel->nPart[n25dPartID].n25dMeshParam[ParamID].angle_low = 0.0f;
	}
}
//Two-parameter evaluator payload. Grids are absolute positions before the
//runtime rotation/parent stages; existing per-parameter position tracks for
//their two params are suppressed only while the grid is active.
static void n25dEvaluatorBandClear(n25dEvaluatorBand* band)
{
	if (band == NULL)
		return;
	free(band->keys[0]);
	free(band->keys[1]);
	free(band->xy);
	band->keys[0] = NULL;
	band->keys[1] = NULL;
	band->xy = NULL;
}

static void n25dEvaluatorBandFree(n25dEvaluatorBand* band)
{
	if (band == NULL)
		return;
	n25dEvaluatorBandClear(band);
	free(band);
}

void n25dModelClearEvaluator(n25dModel* model)
{
	if (model == NULL)
		return;
	if (model->nEvaluatorBand != NULL)
	{
		for (int32_t i = 0; i < model->nEvaluatorBandC; i++)
			n25dEvaluatorBandClear(&model->nEvaluatorBand[i]);
		free(model->nEvaluatorBand);
	}
	model->nEvaluatorBand = NULL;
	model->nEvaluatorBandC = 0;
	model->nEvaluatorBandCMAX = 0;
}

static int n25dEvaluatorSizeMul(int64_t a, int64_t b, int64_t* out)
{
	if (a <= 0 || b <= 0 || a > INT64_MAX / b)
		return 0;
	*out = a * b;
	return 1;
}

static int n25dEvaluatorSizeAdd(int64_t a, int64_t b, int64_t* out)
{
	if (a < 0 || b < 0 || a > INT64_MAX - b)
		return 0;
	*out = a + b;
	return 1;
}

static int n25dEvaluatorGridSize(int32_t keyCountA, int32_t keyCountB,
	int32_t pointCount, int64_t* outGrid, int64_t* outPoints,
	int64_t* outXYFloats, int64_t* outFloats)
{
	int64_t keySum;
	if (keyCountA <= 0 || keyCountB <= 0 || pointCount <= 0 ||
		!n25dEvaluatorSizeMul(keyCountA, keyCountB, outGrid) ||
		!n25dEvaluatorSizeMul(*outGrid, pointCount, outPoints) ||
		!n25dEvaluatorSizeMul(*outPoints, 2, outXYFloats) ||
		!n25dEvaluatorSizeAdd(keyCountA, keyCountB, &keySum) ||
		!n25dEvaluatorSizeAdd(keySum, *outXYFloats, outFloats))
		return 0;
	return 1;
}

static int32_t n25dEvaluatorBandValid(const n25dModel* model, const n25dEvaluatorBand* band)
{
	int64_t grid, points, xyFloats, floats;
	if (model == NULL || band == NULL || model->nPart == NULL || model->nParam == NULL ||
		band->part_id < 0 || band->part_id >= model->nPartCount ||
		band->param_id[0] < 0 || band->param_id[0] >= model->nParamC ||
		band->param_id[1] < 0 || band->param_id[1] >= model->nParamC ||
		band->param_id[0] == band->param_id[1] ||
		band->key_count[0] <= 0 || band->key_count[1] <= 0 ||
		band->key_count[0] > N25D_MAX_MORPH_KEYS || band->key_count[1] > N25D_MAX_MORPH_KEYS ||
		band->pointcount <= 0 || band->pointcount != model->nPart[band->part_id].pointcount ||
		band->keys[0] == NULL || band->keys[1] == NULL || band->xy == NULL)
		return 0;
	for (int32_t axis = 0; axis < 2; axis++)
		for (int32_t k = 0; k < band->key_count[axis]; k++)
			if (!isfinite((double)band->keys[axis][k]) ||
				(k > 0 && !(band->keys[axis][k - 1] < band->keys[axis][k])))
				return 0;
	if (!n25dEvaluatorGridSize(band->key_count[0], band->key_count[1], band->pointcount,
		&grid, &points, &xyFloats, &floats) ||
		(uint64_t)floats > (uint64_t)SIZE_MAX / (uint64_t)sizeof(float) ||
		floats > (int64_t)INT32_MAX / (int64_t)sizeof(float))
		return 0;
	return 1;
}

static int32_t n25dEvaluatorBandDataValid(const n25dEvaluatorBand* band)
{
	int64_t grid, points, xyFloats, floats;
	if (band == NULL || band->xy == NULL || band->key_count[0] <= 0 ||
		band->key_count[1] <= 0 || band->pointcount <= 0)
		return 0;
	if (!n25dEvaluatorGridSize(band->key_count[0], band->key_count[1], band->pointcount,
		&grid, &points, &xyFloats, &floats) ||
		(uint64_t)xyFloats > (uint64_t)SIZE_MAX / (uint64_t)sizeof(float))
		return 0;
	for (int64_t i = 0; i < xyFloats; i++)
		if (!isfinite((double)band->xy[i]))
			return 0;
	return 1;
}

int32_t n25dModelAddEvaluatorBand(n25dModel* model, int32_t partID,
	int32_t paramA, int32_t paramB, const float* keysA, int32_t keyCountA,
	const float* keysB, int32_t keyCountB, const float* xy, int32_t pointcount)
{
	n25dEvaluatorBand temp;
	n25dEvaluatorBand* band = NULL;
	n25dEvaluatorBand* grown;
	int64_t grid, points, xyFloats, floats;
	int32_t oldMax, newCap;
	if (model == NULL || model->nPart == NULL || model->nParam == NULL ||
		model->nEvaluatorBandC < 0 || model->nEvaluatorBandCMAX < 0 ||
		model->nEvaluatorBandC > model->nEvaluatorBandCMAX ||
		((model->nEvaluatorBandC > 0 || model->nEvaluatorBandCMAX > 0) &&
			model->nEvaluatorBand == NULL))
		return -1;
	memset(&temp, 0, sizeof(temp));
	temp.part_id = partID;
	temp.param_id[0] = paramA;
	temp.param_id[1] = paramB;
	temp.key_count[0] = keyCountA;
	temp.key_count[1] = keyCountB;
	temp.pointcount = pointcount;
	temp.keys[0] = (float*)keysA;
	temp.keys[1] = (float*)keysB;
	temp.xy = (float*)xy;
	if (!n25dEvaluatorBandValid(model, &temp) || !n25dEvaluatorBandDataValid(&temp))
		return -1;
	if (!n25dEvaluatorGridSize(keyCountA, keyCountB, pointcount,
		&grid, &points, &xyFloats, &floats) ||
		(uint64_t)xyFloats > (uint64_t)SIZE_MAX / (uint64_t)sizeof(float))
		return -1;
	for (int32_t i = 0; i < model->nEvaluatorBandC; i++)
		if (model->nEvaluatorBand[i].part_id == partID)
			return -1;
	band = (n25dEvaluatorBand*)malloc(sizeof(*band));
	if (band == NULL)
		return -1;
	memcpy(band, &temp, sizeof(*band));
	band->keys[0] = NULL;
	band->keys[1] = NULL;
	band->xy = NULL;
	band->active = 0;
	band->keys[0] = (float*)malloc((size_t)keyCountA * sizeof(float));
	band->keys[1] = (float*)malloc((size_t)keyCountB * sizeof(float));
	band->xy = (float*)malloc((size_t)xyFloats * sizeof(float));
	if (band->keys[0] == NULL || band->keys[1] == NULL || band->xy == NULL)
		goto fail;
	memcpy(band->keys[0], keysA, (size_t)keyCountA * sizeof(float));
	memcpy(band->keys[1], keysB, (size_t)keyCountB * sizeof(float));
	memcpy(band->xy, xy, (size_t)xyFloats * sizeof(float));
	if (model->nEvaluatorBandC == model->nEvaluatorBandCMAX)
	{
		oldMax = model->nEvaluatorBandCMAX;
		if (oldMax > INT32_MAX - MAX_ALLOC_N25D_PARAMS)
			goto fail;
		newCap = (oldMax == 0) ? MAX_ALLOC_N25D_PARAMS : oldMax + MAX_ALLOC_N25D_PARAMS;
		if ((size_t)newCap > (size_t)SIZE_MAX / sizeof(*grown))
			goto fail;
		grown = (n25dEvaluatorBand*)realloc(model->nEvaluatorBand,
			(size_t)newCap * sizeof(*grown));
		if (grown == NULL)
			goto fail;
		model->nEvaluatorBand = grown;
		model->nEvaluatorBandCMAX = newCap;
	}
	model->nEvaluatorBand[model->nEvaluatorBandC++] = *band;
	free(band); //array storage is now owned by the model copy
	return 0;
fail:
	n25dEvaluatorBandFree(band);
	return -1;
}

static int32_t n25dEvaluatorPositionOwned(const n25dModel* model, int32_t partID, int32_t paramID)
{
	if (model == NULL || model->nEvaluatorBand == NULL)
		return 0;
	for (int32_t i = 0; i < model->nEvaluatorBandC; i++)
	{
		const n25dEvaluatorBand* band = &model->nEvaluatorBand[i];
		if (band->active && band->part_id == partID &&
			(band->param_id[0] == paramID || band->param_id[1] == paramID))
			return 1;
	}
	return 0;
}

static int32_t n25dEvaluatorBracket(const float* keys, int32_t count, float value,
	int32_t* outLo, int32_t* outHi, double* outFraction)
{
	int32_t lo, hi;
	if (keys == NULL || count <= 0 || !isfinite((double)value))
		return 0;
	if (value <= keys[0])
	{
		*outLo = *outHi = 0;
		*outFraction = 0.0;
		return 1;
	}
	if (value >= keys[count - 1])
	{
		*outLo = *outHi = count - 1;
		*outFraction = 0.0;
		return 1;
	}
	lo = 0;
	hi = count - 1;
	while (hi - lo > 1)
	{
		int32_t mid = lo + (hi - lo) / 2;
		if (keys[mid] <= value)
			lo = mid;
		else
			hi = mid;
	}
	if (value == keys[lo])
	{
		*outLo = *outHi = lo;
		*outFraction = 0.0;
	}
	else
	{
		*outLo = lo;
		*outHi = lo + 1;
		*outFraction = ((double)value - (double)keys[lo]) /
			((double)keys[lo + 1] - (double)keys[lo]);
	}
	return isfinite(*outFraction) && *outFraction >= 0.0 && *outFraction <= 1.0;
}

static int32_t n25dEvaluatorSample(const n25dEvaluatorBand* band,
	int32_t loA, int32_t hiA, int32_t loB, int32_t hiB,
	double fractionA, double fractionB, int32_t vertex, float* outX, float* outY)
{
	int64_t points = band->pointcount;
	int64_t rowB = band->key_count[1];
	int64_t i00 = ((int64_t)loA * rowB + loB) * points + vertex;
	int64_t i01 = ((int64_t)loA * rowB + hiB) * points + vertex;
	int64_t i10 = ((int64_t)hiA * rowB + loB) * points + vertex;
	int64_t i11 = ((int64_t)hiA * rowB + hiB) * points + vertex;
	double w00 = (1.0 - fractionA) * (1.0 - fractionB);
	double w01 = (1.0 - fractionA) * fractionB;
	double w10 = fractionA * (1.0 - fractionB);
	double w11 = fractionA * fractionB;
	double x = w00 * band->xy[2 * i00] + w01 * band->xy[2 * i01] +
		w10 * band->xy[2 * i10] + w11 * band->xy[2 * i11];
	double y = w00 * band->xy[2 * i00 + 1] + w01 * band->xy[2 * i01 + 1] +
		w10 * band->xy[2 * i10 + 1] + w11 * band->xy[2 * i11 + 1];
	if (!isfinite(x) || !isfinite(y))
		return 0;
	*outX = (float)x;
	*outY = (float)y;
	return isfinite((double)*outX) && isfinite((double)*outY);
}

static int32_t n25dEvaluatorApplyBand(n25dModel* model, n25dEvaluatorBand* band)
{
	n25dPart* part;
	int32_t lo[2], hi[2];
	double fraction[2];
	if (!n25dEvaluatorBandValid(model, band) || !n25dEvaluatorBandDataValid(band))
		return 0;
	for (int32_t axis = 0; axis < 2; axis++)
	{
		const n25dParam* param = &model->nParam[band->param_id[axis]];
		float value = param->param_cur;
		if (value >= param->param_max)
			value = param->param_max;
		if (value <= param->param_min)
			value = param->param_min;
		if (!n25dEvaluatorBracket(band->keys[axis], band->key_count[axis], value,
			&lo[axis], &hi[axis], &fraction[axis]))
			return 0;
	}
	part = &model->nPart[band->part_id];
	if (part->n25dMeshTransform.x == NULL || part->n25dMeshTransform.y == NULL ||
		part->n25dMeshTransform.pointcount != band->pointcount)
		return 0;
	//Validate every selected sample before writing, so failure leaves the
	//existing parameter-track path with untouched geometry rather than a partial grid result.
	for (int32_t v = 0; v < band->pointcount; v++)
	{
		float x, y;
		if (!n25dEvaluatorSample(band, lo[0], hi[0], lo[1], hi[1],
			fraction[0], fraction[1], v, &x, &y))
			return 0;
	}
	for (int32_t v = 0; v < band->pointcount; v++)
	{
		float x, y;
		if (!n25dEvaluatorSample(band, lo[0], hi[0], lo[1], hi[1],
			fraction[0], fraction[1], v, &x, &y))
			return 0;
		part->n25dMeshTransform.x[v] = x;
		part->n25dMeshTransform.y[v] = y;
	}
	return 1;
}

//Transformation by params
void n25dModelTransformationBegin(n25dModel* p_n25dModel)
{
	//Model is not initialized
	assert(p_n25dModel != NULL);

	//Manual Begin/Transformation/End use the existing parameter-track path until
	//ApplyParams explicitly evaluates an attached grid.
	if (p_n25dModel->nEvaluatorBand != NULL)
		for (int32_t i = 0; i < p_n25dModel->nEvaluatorBandC; i++)
			p_n25dModel->nEvaluatorBand[i].active = 0;
	for (int i = 0; i < p_n25dModel->nPartCount; i++)
	{
		//reset all matrix
		n25dAffineSetIdentity(&p_n25dModel->nPart[i].RotationMatrix);
		for (int i2 = 0; i2 < p_n25dModel->nPart[i].pointcount; i2++)
		{
			//Reset Transform array
			p_n25dModel->nPart[i].n25dMeshTransform.x[i2] = p_n25dModel->nPart[i].n25dMeshOrigin.x[i2];
			p_n25dModel->nPart[i].n25dMeshTransform.y[i2] = p_n25dModel->nPart[i].n25dMeshOrigin.y[i2];
		}
		//Reset angle
		p_n25dModel->nPart[i].angle = 0.0f;
	}
}
void n25dModelTransformation(n25dModel* p_n25dModel, int32_t ParamID, float f_param) //not completed
{
	//Model is not initialized
	assert(p_n25dModel != NULL);

	//Param counter overflow
	assert(p_n25dModel->nParamC > ParamID);

	if (f_param >= p_n25dModel->nParam[ParamID].param_max)
		f_param = p_n25dModel->nParam[ParamID].param_max;
	if (f_param <= p_n25dModel->nParam[ParamID].param_min)
		f_param = p_n25dModel->nParam[ParamID].param_min;

	//Ignored parameter entries may carry NaN defaults. Do not let 0 * NaN
	//contaminate angle or vertex data; leave the previous bus value unchanged.
	if (!isfinite((double)f_param))
		return;

	p_n25dModel->nParam[ParamID].param_cur = f_param;
	//Calculate transformation for each part of this parameter
	for (int i = 0; i < p_n25dModel->nPartCount; i++)
	{
		n25dPart* part = &p_n25dModel->nPart[i];
		n25dMeshPwlTrack* pwl = n25dPartPwlGet(part, ParamID);
		int32_t hasHiLow = part->n25dMeshParam != NULL && part->n25dMeshParamC > ParamID;
		// PWL replaces position offsets; hi/low slots supply angle and fallback.
		if (!hasHiLow && pwl == NULL)
			continue;
		if (hasHiLow)
		{
			float tangle = 0.0f;
			if (f_param > 0.0f)
				tangle = part->n25dMeshParam[ParamID].angle_hi;
			else if (f_param < 0.0f)
				tangle = part->n25dMeshParam[ParamID].angle_low;
			part->angle += tangle * f_param;
		}
		if (!n25dEvaluatorPositionOwned(p_n25dModel, i, ParamID))
			n25dPartParamTransitionTransform(part, ParamID, f_param);
	}
}
void n25dModelTransformationEnd(n25dModel* p_n25dModel)
{
	//Rotation control
	int32_t MaxRotateEntry = 0;
	for (int i = 0; i < p_n25dModel->nPartCount; i++)
	{
		if (p_n25dModel->nPart[i].ParentPartIDC == 0)
		{
			if (p_n25dModel->nPart[i].angle != 0.0f)
			{
				//Rotate only parents
				n25dAffine model;
				n25dAffineSetIdentity(&model);
				n25dPartParamRotationTransform(&p_n25dModel->nPart[i], &model, p_n25dModel->nPart[i].angle);
				//Store rotation matrix
				p_n25dModel->nPart[i].RotationMatrix = model;
			}
		}
		//Collect maximum child count
		MaxRotateEntry = max(MaxRotateEntry, p_n25dModel->nPart[i].ParentPartIDC);
	}

	for (int i2 = 1; MaxRotateEntry >= i2; i2++)
		for (int i = 0; i < p_n25dModel->nPartCount; i++)
		{
			if (p_n25dModel->nPart[i].ParentPartIDC == i2)
			{
				//Rotate to each part of the parent's pivot point
				n25dAffine model;
				//Get rotation matrix from parent
				model = p_n25dModel->nPart[p_n25dModel->nPart[i].ParentPartID].RotationMatrix;
				n25dPartParamRotationTransform(&p_n25dModel->nPart[i], &model, p_n25dModel->nPart[i].angle);
				//Store rotation matrix
				p_n25dModel->nPart[i].RotationMatrix = model;
			}
		}
}
static int32_t n25dPartPwlTransform(n25dPart* pPart, const n25dMeshPwlTrack* track, float value)
{
	int32_t keyC, pointCount, key, lo, hi, t;
	const float* values;
	const float* x;
	const float* y;
	float* outX;
	float* outY;
	double frac = 0.0;
	if (pPart == NULL || track == NULL || !isfinite((double)value))
		return 0;
	keyC = track->keyC;
	pointCount = pPart->pointcount;
	if (keyC <= 0 || keyC > N25D_MAX_MORPH_KEYS || pointCount <= 0 ||
		track->pointcount != pointCount || track->values == NULL ||
		track->x == NULL || track->y == NULL ||
		pPart->n25dMeshTransform.x == NULL || pPart->n25dMeshTransform.y == NULL)
		return 0;
	values = track->values;
	x = track->x;
	y = track->y;
	for (t = 0; t < keyC; t++)
		if (!isfinite((double)values[t]) || (t > 0 && !(values[t - 1] < values[t])))
			return 0;
	if (value <= values[0])
		key = 0;
	else if (value >= values[keyC - 1])
		key = keyC - 1;
	else
	{
		lo = 0;
		hi = keyC - 1;
		while (hi - lo > 1)
		{
			int32_t mid = lo + (hi - lo) / 2;
			if (values[mid] <= value)
				lo = mid;
			else
				hi = mid;
		}
		key = lo;
		frac = ((double)value - (double)values[lo]) /
			((double)values[lo + 1] - (double)values[lo]);
	}
	outX = pPart->n25dMeshTransform.x;
	outY = pPart->n25dMeshTransform.y;
	for (t = 0; t < pointCount; t++)
	{
		int32_t next = (frac > 0.0) ? key + 1 : key;
		int64_t at = (int64_t)key * pointCount + t;
		int64_t nextAt = (int64_t)next * pointCount + t;
		double dx = (double)x[at];
		double dy = (double)y[at];
		if (next != key)
		{
			dx += ((double)x[nextAt] - dx) * frac;
			dy += ((double)y[nextAt] - dy) * frac;
		}
		outX[t] = (float)((double)outX[t] + dx);
		outY[t] = (float)((double)outY[t] + dy);
	}
	return 1;
}

//Mesh transformation
void n25dPartParamTransitionTransform(n25dPart* pPart, int32_t ParamID, float f_param)
{
	n25dMeshPwlTrack* pwl = n25dPartPwlGet(pPart, ParamID);
	if (pwl != NULL && n25dPartPwlTransform(pPart, pwl, f_param) != 0)
		return;
	if (f_param == 0.0f || pPart->n25dMeshParam == NULL || pPart->n25dMeshParamC <= ParamID)
		return;
	if (f_param != 0.0f)
	{
		//The hi/low choice depends only on f_param (the caller guarantees f_param != 0),
		//so pick the offset arrays once, outside the vertex loop.
		const float* ox;
		const float* oy;
		if (f_param > 0.0f)
		{
			//Translate coordinates by params (offset for this vertex, scaled by param)
			ox = pPart->n25dMeshParam[ParamID].x_hi;
			oy = pPart->n25dMeshParam[ParamID].y_hi;
		}
		else //f_param < 0.0f
		{
			ox = pPart->n25dMeshParam[ParamID].x_low;
			oy = pPart->n25dMeshParam[ParamID].y_low;
		}
		//Vertex transforming (Translation)
		for (int i = 0; i < pPart->pointcount; i++)
		{
			//Update vertex transition (identity+translate matrix applied to the vertex = plain add)
			pPart->n25dMeshTransform.x[i] += ox[i] * f_param;
			pPart->n25dMeshTransform.y[i] += oy[i] * f_param;
		}
	}
}
void n25dPartParamRotationTransform(n25dPart* pPart, n25dAffine* mRotation, float f_angle)
{
	//Effective rotation center is (-anchor_x, +anchor_y) (the x negation is deliberate).
	//Prepend the pivot rotation: mNew = P * (*mRotation), so the existing transform is
	//applied first, then the rotation about the pivot.
	n25dAffine mNew;
	n25dAffineSetPivotRotate(&mNew, -pPart->anchor_x, pPart->anchor_y, f_angle);
	n25dAffineMul(&mNew, &mNew, mRotation);
	//Vertex transforming
	for (int i = 0; i < pPart->pointcount; i++)
	{
		float x;
		float y;
		n25dAffineTransformPoint(&mNew, pPart->n25dMeshTransform.x[i], pPart->n25dMeshTransform.y[i], &x, &y);
		//Send to transform
		pPart->n25dMeshTransform.x[i] = x;
		pPart->n25dMeshTransform.y[i] = y;
	}
	//Save rotation matrix
	*mRotation = mNew;
}
#pragma endregion ParamsModifier


