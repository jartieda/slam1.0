#ifndef CMODEL_H
#define CMODEL_H
#include "opencv.h"
#include "modelcam.h"
#include "map.h"

#include <list>
namespace SLAM{
using namespace std;





class CModel{
public:
       CModel();
virtual ~CModel();
        CvMat* getTransitionMatrix();
        int getStateNum();
        CvMat* getProcessNoiseCov();
        CvMat* getMeasurementMatrix();
        CvMat* getMeasurementNoiseCov();
        int getMeasurementNum();
        CvMat* getInputMatrix();
        CvMat* getInputCov();
        int getInputNum();
        void setModelCam(CModelCam *p);
        void setDataCam(CDataCam *p);
        void setMap(CMap *p);
        virtual CvMat* getMeasurementVector()=0;

protected:
        int StateNum;
        CvMat* TransitionMatrix;
        CvMat* ProcessNoiseCov;
        CvMat* MeasurementMatrix;
        CvMat* MeasurementNoiseCov;
        int MeasurementNum;
        CvMat* InputMatrix;
        CvMat* InputCov;
        int InputNum;
        CvMat* MeasurementVector;
        CModelCam *pModelCam;
        CDataCam *pDataCam;
        CMap *pMap;

};
}
#endif
