#include "elempunto.h"
#include <iostream>
namespace SLAM{



CElempunto::CElempunto():count(0),projectionValid(false)
{
   //visible=true;
   dpdr= cvCreateMat(2,3,CV_32FC1);
   dpdt= cvCreateMat(2,3,CV_32FC1);
   dpdw= cvCreateMat(2,6,CV_32FC1);
}





CElempunto::~CElempunto()
{
   cvReleaseMat(&dpdr);
   cvReleaseMat(&dpdt);
   cvReleaseMat(&dpdw);
}
}
