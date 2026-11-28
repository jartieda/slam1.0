#ifndef TRACKER_HARRIS_H
#define TRACKER_HARRIS_H

#include "opencv.h"
#include <iostream>
#include "datacam.h"
#include "map.h"
#include "tracker.h"
namespace SLAM{





class CTracker_harris:public SLAM::CTracker {
public:

CTracker_harris();
virtual ~CTracker_harris();

/* ImplementaciÃ³n de funciones virtuales */

void Match(IplImage *f);
void Descriptor(IplImage *img, CvPoint *point,int s, int *key);

int getFeatDim();

int Init(IplImage *img,int **keys,CvMat **points);

private:
IplImage *zonabusca;
IplImage *corr;
double minVal;
double maxVal;
CvPoint minLoc;
CvPoint maxLoc;

};

}
#endif
