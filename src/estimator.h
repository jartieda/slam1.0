#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include "modelcam.h"
#include "map.h"
#include "model.h"
#include "opencv.h"
namespace SLAM{





class CEstimator {

public:

virtual void Predict()=0;
virtual void Correct()=0;
virtual void Test()=0;
virtual void initState()=0;
virtual void UpdateMatrixSize()=0;

CModelCam *pModelCam;
void setModelCam(CModelCam *p);

CDataCam *pDataCam;
void setDataCam(CDataCam *p);

CModel *pModel;
virtual void setModel(CModel *p)=0;

CMap *pMap;
void setMap(CMap *p);

};
}
#endif
