// Offline adapter. No ROS or TF publishing. XYZ inputs are packed doubles.
#include "vendor/agt_polar/polar_context.hpp"
#include <pcl/registration/gicp.h>

using namespace agt_relocalization;
extern "C" int describe(const double *xyz, int n, double *out) {
  try {
    std::vector<Eigen::Vector3d> cloud;
    for (int i=0;i<n;++i) cloud.emplace_back(xyz[3*i],xyz[3*i+1],xyz[3*i+2]);
    PolarContextParams params;
    params.max_radius=18.;
    const auto d=make_polar_context(cloud,params);
    std::copy(d.ring_key.begin(),d.ring_key.end(),out);
    std::copy(d.sector_key.begin(),d.sector_key.end(),out+20);
    return 1;
  } catch (...) {return 0;}
}
static PolarContext decode(const double *data) {
  return {{data,data+20},{data+20,data+80}};
}
extern "C" int rank_candidates(const double *query,const double *db,int n,double *out) {
  try {
    auto q=decode(query);
    for(int i=0;i<n;++i) {
      auto d=decode(db+i*80);
      auto [s,shift]=best_sector_shift(q,d);
      out[i*3]=ring_key_distance(q,d);
      out[i*3+1]=s;
      out[i*3+2]=shift*M_PI/30.;
    }
    return 1;
  } catch (...) {return 0;}
}
using Cloud=pcl::PointCloud<pcl::PointXYZ>;
static Cloud::Ptr points(const double *p,int n) {
  Cloud::Ptr c(new Cloud);
  c->reserve(n);
  for(int i=0;i<n;++i)c->push_back(pcl::PointXYZ(p[3*i],p[3*i+1],p[3*i+2]));
  return c;
}
extern "C" int refine(const double *src,int n,const double *dst,int m,double *out) {
  if(n<40||m<40) return 0;
  try {
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> g;
    g.setInputSource(points(src,n));
    g.setInputTarget(points(dst,m));
    g.setMaxCorrespondenceDistance(0.65);
    g.setMaximumIterations(30);
    g.setTransformationEpsilon(1e-5);
    Cloud result;
    g.align(result);
    const auto transform=g.getFinalTransformation();
    if(!g.hasConverged()||!transform.allFinite()) return 0;
    for(int i=0;i<4;++i) for(int j=0;j<4;++j) out[i*4+j]=transform(i,j);
    return 1;
  } catch (...) {return 0;}
}
