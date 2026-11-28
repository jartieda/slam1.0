#ifndef CELEMPUNTO_H
#define CELEMPUNTO_H
#include "opencv.h"
#include <list>
namespace SLAM{
using namespace std;




enum st_enum {
        st_empty,
        st_1st_point,
        st_ready_to_init,
        st_inited,
        st_no_view
};






class CElempunto{
public:
   CElempunto();
   ~CElempunto();
   CvPoint pto;
   CvPoint old_pto;
   int ID;

   double wx,wy,wz;
   double theta,phi,rho;

   double wx_s,wy_s,wz_s;
   double projx, projy;

   CvMat *dpdr;
   CvMat *dpdt;
   CvMat *dpdw;
   st_enum state ;
   unsigned char *key;
   int count;
   bool projectionValid;
};
}
#endif
