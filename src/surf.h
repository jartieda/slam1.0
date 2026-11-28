#ifndef CSURF_H
#define CSURF_H

#include "opencv.h"
#include "opencv.h"
#include <cstdlib>
#include <iostream>

namespace SLAM{















class CSurf
{
      public:

      CSurf();
      ~CSurf();
double block(int x, int y, int h, int w,IplImage *I);
double wl_vert(int x, int y,int s);
double wl_horz(int x, int y,int s);
float orientation(int x, int y, int s);
int *descriptor(int x, int y, int s,float dir);

float horiz(int x, int y,int s, IplImage* region);
float vert(int x, int y,int s, IplImage* region);

void non_max_sup(double *det, IplImage **max, CvSeq* feat,int levels);
void find_features(IplImage* img,CvSeq*feat,int levels);
int nearest_neighbor_classify(int *query, int *example_pairs,int n_examples) ;
int nearest_neighbor_2(int *query, int *example_pairs,int n_examples,CvPoint p,CvMat *newmat,float dist) ;
void gaussian(IplImage* img);
IplImage  *img;
IplImage *integral;
int det_thres;
double cur_thres;
};
}
#endif
