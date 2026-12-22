// 单舵轮离线夹轨试验。固定转向轴承和轮心高度，不模拟整车平动/横滚及轮胎。
#include <ode/ode.h>
#include <algorithm>
#include <cmath>
struct Bench {
  dWorldID w=dWorldCreate();
  dJointGroupID group=dJointGroupCreate(0);
  dBodyID body=dBodyCreate(w);
  dJointID hinge=dJointCreateHinge(w,nullptr);
  dGeomID disk=dCreateCylinder(nullptr,.075,.006);
  dGeomID rail=dCreateCylinder(nullptr,.025,5.);
  Bench(double pivot,double x,double y,double side){
    dWorldSetQuickStepNumIterations(w,100);
    dWorldSetCFM(w,1e-8);
    dBodySetPosition(body,0,pivot,.065);
    dMass mass;
    dMassSetBoxTotal(&mass,2.76,.18,.18,.16);
    dBodySetMass(body,&mass);
    dJointAttach(hinge,body,nullptr);
    dJointSetHingeAnchor(hinge,0,pivot,.065);
    dJointSetHingeAxis(hinge,0,0,1);
    dGeomSetBody(disk,body);
    dGeomSetOffsetPosition(disk,x,y,0);
    dMatrix3 mat;
    dRFromAxisAndAngle(mat,1,0,0,M_PI/2);
    dGeomSetOffsetRotation(disk,mat);
    dRFromAxisAndAngle(mat,0,1,0,M_PI/2);
    dGeomSetRotation(rail,mat);
    dGeomSetPosition(rail,0,side*.30,0);
  }
  ~Bench(){
    dJointGroupDestroy(group); dGeomDestroy(disk); dGeomDestroy(rail); dWorldDestroy(w);
  }
};
extern "C" void* new_axis(double p,double x,double y,double side){
  static const int init=dInitODE2(0);
  return init ? new Bench(p,x,y,side) : nullptr;
}
extern "C" void dispose(Bench* b){delete b;}
extern "C" void advance(Bench* b,double target,double* state){
  double torque=0;
  int count=0;
  for(int i=0;i<20;i++){
    double angle=dJointGetHingeAngle(b->hinge), rate=dJointGetHingeAngleRate(b->hinge);
    torque=std::clamp(120*(target-angle)-6*rate,-36.,36.);
    dJointAddHingeTorque(b->hinge,torque-.2*rate);
    dContact ct[8]{};
    int n=dCollide(b->disk,b->rail,8,&ct[0].geom,sizeof(dContact));
    count+=n>0;
    for(int j=0;j<n;j++){
      ct[j].surface.mode=dContactApprox1;
      ct[j].surface.mu=.65;
      dJointID joint=dJointCreateContact(b->w,b->group,&ct[j]);
      dJointAttach(joint,b->body,nullptr);
    }
    dWorldQuickStep(b->w,.001);
    dJointGroupEmpty(b->group);
  }
  state[0]=dJointGetHingeAngle(b->hinge);state[1]=dJointGetHingeAngleRate(b->hinge);
  state[2]=torque;state[3]=count;
}
