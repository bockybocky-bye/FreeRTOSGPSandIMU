#pragma once
#include <Arduino.h>

typedef struct {
  uint8_t ix, iy, iz;   // index mapping 0..2
  int8_t  sx, sy, sz;   // sign +1/-1
} axis_map3_t;

static inline void apply_axis_map3(const axis_map3_t* m, float *x, float *y, float *z)
{
  float s[3] = {*x, *y, *z};
  float bx = (float)m->sx * s[m->ix];
  float by = (float)m->sy * s[m->iy];
  float bz = (float)m->sz * s[m->iz];
  *x = bx; *y = by; *z = bz;
}
