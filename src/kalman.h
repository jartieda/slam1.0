#ifndef KALMAN_H
#define KALMAN_H

#include "modelcam.h"
#include "map.h"
#include "model.h"
#include "opencv.h"
#include "estimator.h"
#include "opencv.h"
#include <string>

namespace SLAM{

struct KalmanMatrices {
    int DP, MP, CP;
    CvMat *state_pre, *state_post, *transition_matrix, *control_matrix;
    CvMat *measurement_matrix, *process_noise_cov, *measurement_noise_cov;
    CvMat *error_cov_pre, *error_cov_post, *gain;
    CvMat *temp1, *temp2, *temp3, *temp4, *temp5;

    KalmanMatrices();
    ~KalmanMatrices();
    KalmanMatrices(const KalmanMatrices&) = delete;
    KalmanMatrices& operator=(const KalmanMatrices&) = delete;
    void release();
};




class CKalman: public CEstimator {

public:
CKalman();
~CKalman();

void Predict();
void Correct();
void Test();
void initState();
KalmanMatrices *pKalman;
KalmanMatrices *pKalmanMem;

CvMat *rotation;
CvMat *trans;

CvMat *measurement;
//int dim_measurement;
//int dim_state;
static const int fdims=6;
void UpdateJacob();
void UpdateMatrixSize();
void transMat(CvMat* o_mat, CvMat* d_mat);
void SetKalman(int state, int meas, int input);
void Print(const std::string &filename);
float xi[31];
void setModel(CModel *p);
void Predict_FAST();
void Correct_FAST();
void NewPointCov(int old_state,int xpix,int ypix);

private:
void ProjectPrediction();
};
}
#endif
