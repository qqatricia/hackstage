#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>

// DEMO: hand-digitized schematic of the embedded 240x320 map.
// Weights are pixel lengths, NOT metres or verified pedestrian access.
namespace OrbitNav {
struct Point { int16_t x, y; };
struct Edge { uint8_t a, b; uint16_t weight; };
struct Destination { const char* name; uint8_t node; };
static constexpr Point nodes[] = {
 {15,101},{36,92},{61,100},{78,116},{103,130},{126,130},
 {151,132},{174,145},{183,155},{179,179},{171,207},{175,242},
 {181,276},{198,283},{103,158},{103,190},{103,224},{104,250},
 {115,254},{145,220},{137,193},{44,151},{61,162},{82,173},
 {53,215},{82,244},{32,174},{33,134},{67,115},{181,132}
};
static constexpr size_t N = sizeof(nodes)/sizeof(nodes[0]);
static constexpr Destination destinations[] = {
 {"Scena A",18},{"Scena B",29},{"Scena C",27},{"Scena D",19},
 {"Acces Camping",0},{"Acces principal",13},{"Coca-Cola",26},{"BT Lounge",28}
};
static constexpr size_t D = sizeof(destinations)/sizeof(destinations[0]);
static constexpr Edge edges[] = {
 {0,1,23},
 {1,2,26},
 {2,3,23},
 {3,4,29},
 {4,5,23},
 {5,6,25},
 {6,7,26},
 {7,8,13},
 {8,9,24},
 {9,10,29},
 {10,11,35},
 {11,12,35},
 {12,13,18},
 {4,14,28},
 {14,15,32},
 {15,16,34},
 {16,17,26},
 {17,18,12},
 {17,12,81},
 {10,19,29},
 {19,20,28},
 {20,15,34},
 {14,23,26},
 {23,22,24},
 {22,21,20},
 {21,27,20},
 {21,26,26},
 {22,24,54},
 {24,25,41},
 {25,17,23},
 {23,24,51},
 {3,28,11},
 {28,2,16},
 {7,29,15},
 {29,8,23},
 {21,3,49},
 {15,23,27},
 {16,19,42}
};
struct Route { uint8_t ids[N]; uint8_t count = 0; uint16_t length = 0; };
inline uint8_t nearest(int x, int y) {
 uint8_t best=0; int32_t bestD=INT32_MAX;
 for (uint8_t i=0;i<N;++i) {
  const int32_t dx=x-nodes[i].x, dy=y-nodes[i].y, d=dx*dx+dy*dy;
  if(d<bestD){bestD=d;best=i;}
 }
 return best;
}
inline uint16_t offsetLength(int x,int y,uint8_t id){
 const int32_t dx=x-nodes[id].x,dy=y-nodes[id].y;
 return (uint16_t)lroundf(sqrtf((float)(dx*dx+dy*dy)));
}
inline bool shortest(uint8_t start,uint8_t end,Route& out){
 out.count=0;out.length=0;
 if(start>=N||end>=N)return false;
 constexpr uint16_t INF=UINT16_MAX;
 uint16_t dist[N];int8_t prev[N];bool used[N]={};
 for(size_t i=0;i<N;++i){dist[i]=INF;prev[i]=-1;}
 dist[start]=0;
 for(size_t iter=0;iter<N;++iter){
  int u=-1;
  for(size_t i=0;i<N;++i)if(!used[i]&&dist[i]!=INF&&(u<0||dist[i]<dist[u]))u=(int)i;
  if(u<0||u==end)break;
  used[u]=true;
  for(const Edge& e:edges){
   int v=e.a==u?e.b:(e.b==u?e.a:-1);
   if(v<0||used[v])continue;
   const uint32_t candidate=(uint32_t)dist[u]+e.weight;
   if(candidate<dist[v]){dist[v]=(uint16_t)candidate;prev[v]=(int8_t)u;}
  }
 }
 if(dist[end]==INF)return false;
 uint8_t reverse[N];size_t count=0;
 for(int v=end;v>=0&&count<N;v=prev[v]){reverse[count++]=(uint8_t)v;if(v==start)break;}
 if(!count||reverse[count-1]!=start)return false;
 for(size_t i=0;i<count;++i)out.ids[i]=reverse[count-1-i];
 out.count=(uint8_t)count;out.length=dist[end];return true;
}
}
