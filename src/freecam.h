#ifndef CFreeCam_H
#define CFreeCam_H

#include "opencv.h"
#include <list>
#include "model.h"
namespace SLAM{
using namespace std;






class CFreeCam:public CModel{
public:
    CFreeCam();
    virtual ~CFreeCam();
    CvMat* getMeasurementVector();

protected:

};
}
#endif
