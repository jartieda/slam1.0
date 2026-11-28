#include "datacam.h"
namespace SLAM{
using namespace std;













CDataCam::CDataCam()
{

rotation=cvCreateMat(3,1,CV_32FC1);
rotMat=cvCreateMat(3,3,CV_32FC1);

translation=cvCreateMat(3,1,CV_32FC1);

calibration=cvCreateMat(3,3,CV_32FC1);
distortion=cvCreateMat(4,1,CV_32FC1);
cvSetIdentity( calibration, cvRealScalar(1) );

}

CDataCam::~CDataCam()
{
cvReleaseMat(&rotation);
cvReleaseMat(&rotMat);
cvReleaseMat(&translation);
cvReleaseMat(&calibration);
cvReleaseMat(&distortion);

}
void CDataCam::SetFx(double v)
{
   cvmSet(calibration,0,0,v);
}
void CDataCam::SetFy(double v)
{
   cvmSet(calibration,1,1,v);
}
void CDataCam::SetCx(double v)
{
   cvmSet(calibration,0,2,v);
}
void CDataCam::SetCy(double v)
{
   cvmSet(calibration,1,2,v);
}

void CDataCam::SetRotation(CvMat *v)
{
   cvCopy(v,rotation);
   cv::Mat result = cv::cvarrToMat(rotMat);
   cv::Rodrigues(cv::cvarrToMat(rotation), result);
}





void CDataCam::SetTranslation(CvMat *v)
{
   cvCopy(v,translation);

}
}
