#ifndef PARTICLEFILTER_H
#define PARTICLEFILTER_H

#include "modelcam.h"
#include "map.h"
#include "model.h"
#include "opencv.h"
#include "estimator.h"
namespace SLAM{





class CParticleFilter: public CEstimator {
public:
CParticleFilter();
~CParticleFilter();

void Predict();
void Correct();
void Test();
void initState();
void setModel(CModel *p);
void UpdateMatrixSize();

double **pred_measure;
int num_particles;
int num_variables;
int num_measurements;
double *weights;
double **particles;

protected:
void ProjectParticle(int n_part);

void initParticle(int part);
int num_max_variables;
int num_max_particles;
int num_max_measurements;
double **A;
/*int n_var;
int n_meas;
int n_feat;*/
int *indx_part_feat;
bool *reject;
void noise(double *v, double *s, int l);
double *rand_num;
double *var_modelo;
double threshold;
double *measure;
double *state;

double Random(double min, double max);
     double ERF[200];
int inited_vis;
int inited_no_vis;
int fdims;
  CvMat *rotation;
CvMat *trans;

};
}

#endif
