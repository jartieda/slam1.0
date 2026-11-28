#include "freecam.h"
namespace SLAM{








CFreeCam::CFreeCam()
{
    StateNum=12;
    TransitionMatrix=cvCreateMat(12,12,CV_32FC1);
    ProcessNoiseCov=cvCreateMat(12,12,CV_32FC1);
    MeasurementNum=0;
    InputNum=0;
    MeasurementVector=cvCreateMat(6,1,CV_32FC1);

        cvSetIdentity( TransitionMatrix);

        for (int i=0;i<6;i++){
                cvmSet(TransitionMatrix,2*i,2*i,2);
                cvmSet(TransitionMatrix,2*i,2*i+1,-1);
                cvmSet(TransitionMatrix,2*i+1,2*i,1);
                cvmSet(TransitionMatrix,2*i+1,2*i+1,0);
        }

        cvSetIdentity( ProcessNoiseCov, cvRealScalar(1) );

//covarianzas de las posicion
   for (int i=0;i<3;i++){
      cvmSet(ProcessNoiseCov,2*i,2*i,10);
      cvmSet(ProcessNoiseCov,2*i+1,2*i+1,0.05);
   }
//covarianzas del angulo
   for (int i=3;i<6;i++){
      cvmSet(ProcessNoiseCov,2*i,2*i,20);
      cvmSet(ProcessNoiseCov,2*i+1,2*i+1,0.05);
   }
}


CFreeCam::~CFreeCam()
{
    cvReleaseMat(&TransitionMatrix);
    cvReleaseMat(&ProcessNoiseCov);
    cvReleaseMat(&MeasurementVector);
}


CvMat* CFreeCam:: getMeasurementVector()
{
        return MeasurementVector;
}
}
