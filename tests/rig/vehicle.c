/* Independent ODE test rig: dimensions and joints from ParkingRobot.proto. */
#include <ode/ode.h>
#include <math.h>
#include <stdlib.h>
static dWorldID w;
static dSpaceID space;
static dJointGroupID group;
static dBodyID mainbody;
static dGeomID floorgeom, ballgeom;
static dJointID hinges[2];
static int strikes;
static int hit, previous_hit;
static dBodyID bodies[4];
static double angles[2];
static dGeomID objects[100];
static int object_count;
static void contact(void *data, dGeomID a, dGeomID b) {
  dBodyID ba=dGeomGetBody(a), bb=dGeomGetBody(b);
  if ((!ba && !bb) || (ba && bb)) return;
  dContact cs[10]={0};
  int n=dCollide(a,b,10,&cs[0].geom,sizeof(dContact));
  if (n && a!=floorgeom && b!=floorgeom) hit=1;
  for(int i=0;i<n;i++) {
    cs[i].surface.mode=dContactSoftCFM|dContactApprox1;
    cs[i].surface.mu=(a==ballgeom||b==ballgeom) ? 0.12 : 1.15;
    cs[i].surface.soft_cfm=.0001;
    dJointID j=dJointCreateContact(w,group,cs+i); dJointAttach(j,ba,bb);
  }
}
void obstacle(double x,double y,double z,double a,double b,double c) {dGeomID g=dCreateBox(space,a,b,c); dGeomSetPosition(g,x,y,z);objects[object_count++]=g;}
void setup(double dy, double yaw, double tread) {
 dInitODE(); w=dWorldCreate();space=dSimpleSpaceCreate(NULL);group=dJointGroupCreate(0);
 dWorldSetGravity(w,0,0,-9.81);dWorldSetCFM(w,1e-5); dWorldSetERP(w,.2);
 floorgeom=dCreateBox(space,10.8,8.2,.2);dGeomSetPosition(floorgeom,0,0,-.1);
 bodies[0]=mainbody=dBodyCreate(w);dMass m;dMassSetBoxTotal(&m,2.9,.575,.365,.184);dBodySetMass(mainbody,&m);
 double x=-4.68,z=.002;
 dBodySetPosition(mainbody,x-.05,dy,z+.125);dGeomID g=dCreateBox(space,.575,.365,.184);dGeomSetBody(g,mainbody);dGeomSetOffsetPosition(g,.042,0,.041);
 for(int i=0;i<2;i++) {
  double y=dy+(i==0?.21:-.21);
  dBodyID b=bodies[i+1]=dBodyCreate(w);dMassSetCylinderTotal(&m,.13,3,.095,.043);dBodySetMass(b,&m);dBodySetPosition(b,x,y,z+.095);
  dMatrix3 R;dRFromAxisAndAngle(R,1,0,0,M_PI/2);dBodySetRotation(b,R);
  g=dCreateCylinder(space,.095,tread);dGeomSetBody(g,b);
  dJointID j=dJointCreateHinge(w,0);dJointAttach(j,b,mainbody);dJointSetHingeAnchor(j,x,y,z+.095);dJointSetHingeAxis(j,0,1,0);
  dJointSetHingeParam(j,dParamFMax,1.2);hinges[i]=j;
 }
 dBodyID ball=bodies[3]=dBodyCreate(w);dMassSetSphereTotal(&m,.04,.042);dBodySetMass(ball,&m);dBodySetPosition(ball,x-.203,dy,z+.042);
 ballgeom=dCreateSphere(space,.042);dGeomSetBody(ballgeom,ball);dJointID j=dJointCreateBall(w,0);
 dJointAttach(j,ball,mainbody);dJointSetBallAnchor(j,x-.203,dy,z+.042);
 dQuaternion turn; dQFromAxisAndAngle(turn,0,0,1,yaw);
 for(int i=0;i<4;i++) {
   dBodyID body=bodies[i]; const double *pos=dBodyGetPosition(body);
   double a=pos[0]-x,b=pos[1]-dy;
   dBodySetPosition(body,x+cos(yaw)*a-sin(yaw)*b,dy+sin(yaw)*a+cos(yaw)*b,pos[2]);
   dQuaternion q; dQMultiply0(q,turn,dBodyGetQuaternion(body));dBodySetQuaternion(body,q);
 }
}
void state(double *v) {
 dVector3 origin;dBodyGetRelPointPos(mainbody,.05,0,-.125,origin);const double *r=dBodyGetRotation(mainbody);
 v[0]=origin[0];v[1]=origin[1];v[2]=atan2(r[4],r[0]);v[3]=acos(fmax(-1.,fmin(1.,r[10])));
 v[4]=dJointGetHingeAngleRate(hinges[0]);v[5]=dJointGetHingeAngleRate(hinges[1]);v[6]=strikes;v[7]=angles[0];v[8]=angles[1];
 const double *vel=dBodyGetLinearVel(mainbody),*ang=dBodyGetAngularVel(mainbody);
 v[9]=sqrt(vel[0]*vel[0]+vel[1]*vel[1]+vel[2]*vel[2]);
 v[10]=sqrt(ang[0]*ang[0]+ang[1]*ang[1]+ang[2]*ang[2]);
}
void simstep(double l,double r) {
 dJointSetHingeParam(hinges[0],dParamVel,l);dJointSetHingeParam(hinges[1],dParamVel,r);
 hit=0;dSpaceCollide(space,0,contact);
 if(hit && !previous_hit) strikes++;
 previous_hit=hit;dWorldStep(w,.016);dJointGroupEmpty(group);
 for(int i=0;i<2;i++) angles[i]+=.016*dJointGetHingeAngleRate(hinges[i]);
}

/* One ideal planar laser ray per degree against the rig's static box geometry.
   Return sensor-local Cartesian hits, like the Webots point cloud adapter. */
int scan(double *out) {
 dVector3 origin;dBodyGetRelPointPos(mainbody,.05-.072,0,.376-.125,origin);
 const double *r=dBodyGetRotation(mainbody);double yaw=atan2(r[4],r[0]);
 int count=0;
 for(int i=0;i<360;i++) {
   double angle=i*M_PI/180., dx=cos(yaw+angle),dy=sin(yaw+angle),best=8.;
   for(int k=0;k<object_count;k++) {
     dReal box[6];dGeomGetAABB(objects[k],box);
     if(origin[2]<box[4] || origin[2]>box[5]) continue;
     double near=0.,far=best;
     for(int axis=0;axis<2;axis++){
       double dir=axis?dy:dx;
       if(fabs(dir)<1e-12){if(origin[axis]<box[axis*2] || origin[axis]>box[axis*2+1]) far=-1.;continue;}
       double a=(box[axis*2]-origin[axis])/dir,b=(box[axis*2+1]-origin[axis])/dir;
       near=fmax(near,fmin(a,b));far=fmin(far,fmax(a,b));
     }
     if(near<=far && near>=.06 && near<best) best=near;
   }
   if(best<8.) {out[3*count]=best*cos(angle);out[3*count+1]=best*sin(angle);out[3*count+2]=0.;count++;}
 }
 return count;
}
