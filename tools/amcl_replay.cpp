// Offline scan and odometry replay through installed Nav2 AMCL classes.
#include <nav2_amcl/sensors/laser/laser.hpp>
#include <nav2_amcl/motion_model/omni_motion_model.hpp>
#include <cstdlib>
#include <cmath>
#include <algorithm>
static pf_vector_t unused(void*) {return pf_vector_zero();}
extern "C" int wr_amcl(int width,int height,double ox,double oy,unsigned char *grid,
                       int n,double *scans,double *odom,double *initial,int seed,double alpha,double *out){
  if(width<1||height<1||n<2)return -1;
  map_t *map=map_alloc();
  map->size_x=width;map->size_y=height;map->scale=.1;
  map->origin_x=ox+(width/2+.5)*.1;
  map->origin_y=oy+(height/2+.5)*.1;
  map->cells=static_cast<map_cell_t*>(calloc(width*height,sizeof(map_cell_t)));
  for(int k=0;k<width*height;k++)
    map->cells[k].occ_state=grid[k]==0?1:grid[k]==254?-1:0;
  pf_t* pf=pf_alloc(500,2000,0.,0.,unused);
  srand48(seed);
  pf->pop_err=.05;pf->pop_z=.99;
  pf_vector_t prior=pf_vector_zero();
  pf_matrix_t cov=pf_matrix_zero();
  for(int j=0;j<3;j++){prior.v[j]=initial[j];cov.m[j][j]=j==2?.01:.04;}
  pf_init(pf,prior,cov);
  nav2_amcl::OmniMotionModel model;
  model.initialize(alpha,alpha,alpha,alpha,alpha);
  nav2_amcl::LikelihoodFieldModel laser(.5,.5,.2,2.,80,map);
  pf_vector_t zero=pf_vector_zero();
  laser.SetLaserPose(zero);
  nav2_amcl::LaserData data;
  data.laser=&laser;data.range_count=720;data.range_max=20.;
  data.ranges=new double[720][2];
  int status=0;
  for(int i=0;i<n;i++){
    pf_vector_t pose,delta;
    for(int j=0;j<3;j++){
      pose.v[j]=odom[3*i+j];
      delta.v[j]=pose.v[j]-odom[3*std::max(0,i-1)+j];
    }
    delta.v[2]=std::remainder(delta.v[2],2*M_PI);
    if(i)model.odometryUpdate(pf,pose,delta);
    for(int j=0;j<720;j++){
      data.ranges[j][0]=scans[i*720+j];
      data.ranges[j][1]=(j+.5)*M_PI/360-M_PI;
    }
    if(!laser.sensorUpdate(pf,&data)){status=-2;break;}
    pf_update_resample(pf,nullptr);
    auto &set=pf->sets[pf->current_set];
    double best=-1;
    for(int k=0;k<set.cluster_count;k++){
      double weight;pf_vector_t mean;pf_matrix_t var;
      if(pf_get_cluster_stats(pf,k,&weight,&mean,&var)&&weight>best){
        best=weight;
        for(int j=0;j<3;j++){out[7*i+j]=mean.v[j];out[7*i+3+j]=set.cov.m[j][j];}
        out[7*i+6]=weight;
      }
    }
    if(best<0){status=-3;break;}
  }
  pf_free(pf);map_free(map);return status;
}
