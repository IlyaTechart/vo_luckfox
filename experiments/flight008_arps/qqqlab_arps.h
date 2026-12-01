/** @file qqqlab_arps.h
 * @brief Одноблочный целочисленный ARPS и сумма абсолютных разностей qqqlab.
 * Из ESP32-Optical-Flow, ревизия 41ae1522e9f183df25119789b667c2b1c549fdc3.
 * Лицензия MIT и сведения об авторе в LICENSE.qqqlab.
 */
#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#define BM_PMAX 15
uint32_t bm_SAD(uint16_t w, uint8_t* buf1, uint8_t* buf2, uint16_t bx, uint16_t by, uint8_t bw, uint8_t bh, uint8_t bstep, int8_t dx, int8_t dy) ;
bool bm_done[2*(BM_PMAX)+1][2*(BM_PMAX)+1];

//helper macro to check dx,dy: marks point as done in bm_done, and updates minimum
#define BM_CHECK(dx, dy) \
if(-p<=dx && dx<=p && -p<=dy && dy<=p && !bm_done[p+dx][p+dy]) { \
  bm_done[p+dx][p+dy] = true; \
  sum = bm_SAD(w, buf1, buf2, bx, by, bw, bh, bstep, dx, dy); \
  /*Serial.printf("\nSAD:%d %d %d %c\t",dx,dy,sum,(min_sum > sum ? '*' : ' '));*/ \
  if(min_sum > sum) { \
    min_sum = sum; \
    min_dx = dx; \
    min_dy = dy; \
  } \
}

//Adaptive Rood Pattern Search - dx_io,dy_io is input of intinial guess, and output of found dx,dy
void bm_ARPS(uint16_t w, uint8_t* buf1, uint8_t* buf2, uint16_t bx, uint16_t by, uint8_t bw, uint8_t bh, uint8_t bstep, int8_t p, int8_t* dx_io, int8_t* dy_io) {
  memset(bm_done,0,sizeof(bm_done));

	int8_t min_dx = 0;
	int8_t min_dy = 0;
  uint32_t min_sum = 4000000000;
  uint32_t sum;
  int8_t current_dx;
  int8_t current_dy; 

  //limit p to pmax
  if(p > BM_PMAX) p = BM_PMAX;

  //constrain dx_io,dy_io
  if(*dx_io < -p) *dx_io = -p;
  if(*dx_io > p) *dx_io = p;
  if(*dy_io < -p) *dy_io = -p;
  if(*dy_io > p) *dy_io = p;

  //initial guess S = max(abs(dx,dy))
  int S = abs(*dx_io);
  if(S < abs(*dy_io)) S = abs(*dy_io);
  //if(S > p) S = p; //this is already done

  //start with minimum step 2
  if(S<2) S=2;

  //check previous minimum (addition to ARPS)
  BM_CHECK( *dx_io, *dy_io);

  //check center
  BM_CHECK( 0, 0);

  //4 point "+" at S from center
  BM_CHECK(+S, 0);
  BM_CHECK(-S, 0);
  BM_CHECK( 0,+S);
  BM_CHECK( 0,-S);
 
  //4 point "x" at S from center (addition to ARPS)
  //BM_CHECK(-S, -S);
  //BM_CHECK(-S, +S);
  //BM_CHECK(+S, -S);
  //BM_CHECK(+S, +S);

  //search with S=1 around minimum until center stays minimum
  do {
    current_dx = min_dx;
    current_dy = min_dy;

    //4 point "+" around current minimum
    BM_CHECK(current_dx + 1, current_dy);
    BM_CHECK(current_dx - 1, current_dy);
    BM_CHECK(current_dx    , current_dy + 1);
    BM_CHECK(current_dx    , current_dy - 1);

    //4 point "x" around current minimum (addition to ARPS)
    //BM_CHECK(current_dx - 1, current_dy - 1);
    //BM_CHECK(current_dx - 1, current_dy + 1);
    //BM_CHECK(current_dx + 1, current_dy - 1);
    //BM_CHECK(current_dx + 1, current_dy + 1);
  } while(current_dx != min_dx || current_dy != min_dy);

	*dx_io = min_dx;
	*dy_io = min_dy;

  //Serial.printf("min:%d\t",min_sum);  
}


//Sum Absolute Differences, b..,dx,dy relative to buf1
uint32_t bm_SAD(uint16_t w, uint8_t* buf1, uint8_t* buf2, uint16_t bx, uint16_t by, uint8_t bw, uint8_t bh, uint8_t bstep, int8_t dx, int8_t dy) {	
  uint32_t sum = 0;
  for(int y=by; y<by+bh; y+=bstep) {
    int i1 = y*w + bx;
    int i2 = (y+dy)*w + bx+dx;
    for(int x=0; x<bw; x+=bstep) {
      sum += abs((int16_t)buf1[i1] - (int16_t)buf2[i2]);
      i1 += bstep;
      i2 += bstep;   
    }
  }
  return sum;
}
