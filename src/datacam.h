#ifndef DATACAM_H
#define DATACAM_H

#include "opencv.h"
#include <iostream>

namespace SLAM{






class CDataCam {
public:

CDataCam();
~CDataCam();

void SetFx(double v);
void SetFy(double v);
void SetCx(double v);
void SetCy(double v);
void SetRotation(CvMat *v);
void SetTranslation(CvMat *v);

CvMat *rotation;
CvMat *rotMat;
CvMat *translation;

CvMat *calibration;
CvMat *distortion;
//CvMat *abs_pos;
int frame_width;
int frame_height;

};
}
#endif
