#ifndef TRACKER_SURF_H
#define TRACKER_SURF_H

#include "opencv.h"
#include <iostream>
#include "datacam.h"
#include "map.h"

#include "surf.h"
#include "tracker.h"

namespace SLAM{







class CTracker_surf: public CTracker {
public:

CTracker_surf();
~CTracker_surf();

void Match(IplImage *f);
int Init(IplImage *img,int **keys,CvMat **points);

void Descriptor(IplImage *img, CvPoint *point,int s, int *key);

int getFeatDim();
private:

IplImage *img;
IplImage *fImg;

CSurf surf;
int levels;
};
}
#endif
