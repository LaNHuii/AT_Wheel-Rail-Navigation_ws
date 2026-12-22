// Offline Nav2 algorithm cores. Input is a pre-expanded cost grid, row-major y,x.
#include <nav2_smac_planner/a_star.hpp>
#include <nav2_navfn_planner/navfn.hpp>
#include <algorithm>
#include <cstdio>

extern "C" int wr_plan(int algo, unsigned char *data, int w, int h,
                       int sx, int sy, int gx, int gy, float *out, int cap) {
  if (!data || !out || w<3 || h<3 || cap<1) return -1;
  for(auto x:{sx,gx}) if(x<=0 || x>=w-1) return -1;
  for(auto y:{sy,gy}) if(y<=0 || y>=h-1) return -1;
  if (data[sy*w+sx]>=253 || data[gy*w+gx]>=253) return 0;
  try {
    if (algo==0) {
      using namespace nav2_smac_planner;
      nav2_costmap_2d::Costmap2D map(w,h,0.10,0.,0.,0);
      std::copy(data,data+w*h,map.getCharMap());
      GridCollisionChecker checker(&map,1,nullptr);
      checker.setFootprint({},true,0.);
      SearchInfo info{};
      info.cost_penalty=2.f;
      AStarAlgorithm<Node2D> planner(MotionModel::TWOD,info);
      int budget=1000000, iterations=0;
      planner.initialize(false,budget,1000,2.,0.f,1);
      planner.setCollisionChecker(&checker);
      planner.setStart(sx,sy,0);
      planner.setGoal(gx,gy,0);
      Node2D::CoordinateVector path;
      if (!planner.createPath(path,iterations,0.f)) return 0;
      if (path.size()>static_cast<size_t>(cap)) return -2;
      int n=0;
      for(auto p=path.rbegin();p!=path.rend();++p) {
        out[2*n]=p->x; out[2*n+1]=p->y; ++n;
      }
      return n;
    }
    nav2_navfn_planner::NavFn nav(w,h);
    int s[]={sx,sy},g[]={gx,gy};
    nav.setCostmap(data,true,false);
    nav.setStart(s); nav.setGoal(g);
    nav.calcNavFnDijkstra(true);
    int n=nav.calcPath(cap);
    if(n<0 || n>cap) return -2;
    for(int i=0;i<n;++i) {out[2*i]=nav.getPathX()[i]; out[2*i+1]=nav.getPathY()[i];}
    return n;
  } catch (const std::exception &e) {std::fprintf(stderr,"%s\n",e.what()); return -3;}
}
