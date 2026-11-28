#include "kalman.h"

namespace SLAM{
KalmanMatrices::KalmanMatrices()
    : DP(0), MP(0), CP(0), state_pre(0), state_post(0),
      transition_matrix(0), control_matrix(0), measurement_matrix(0),
      process_noise_cov(0), measurement_noise_cov(0), error_cov_pre(0),
      error_cov_post(0), gain(0), temp1(0), temp2(0), temp3(0),
      temp4(0), temp5(0) {}

KalmanMatrices::~KalmanMatrices() { release(); }

void KalmanMatrices::release()
{
    CvMat **matrices[] = {&state_pre, &state_post, &transition_matrix,
        &control_matrix, &measurement_matrix, &process_noise_cov,
        &measurement_noise_cov, &error_cov_pre, &error_cov_post, &gain,
        &temp1, &temp2, &temp3, &temp4, &temp5};
    for (CvMat **matrix : matrices)
        if (*matrix) cvReleaseMat(matrix);
}
//covarianzas de las features solo
#define MEAS_COV 1
//error_cov_pre inicializacion completa. no importante.
#define ERROR_COV 0.0
//error_cov_post y  superior izquierda (camara)
#define MODEL_ERROR_COV 0.000

void printMat(CvMat *m)
{
  cout<<"------------------------------------------------"<<endl;
  if(m!=0){
    for (int i= 0;i <m->rows;i++)
      {
        for(int j =0; j<m->cols;j++)
          {
            cout<<" "<<cvmGet(m,i,j);
          }
        cout<<endl;
      }
  }
  cout<<"------------------------------------------------"<<endl;
}




CKalman::CKalman()
{
   //fdim = 6;
   trans=cvCreateMat(3,1,CV_32FC1);

   rotation=cvCreateMat(3,1,CV_32FC1);
   pKalmanMem = new KalmanMatrices;
   pKalman = new KalmanMatrices;
   pKalmanMem->DP = 3000;
   pKalmanMem->MP = 2000;
   pKalmanMem->CP = 10;
   pKalmanMem->state_pre = cvCreateMat(3000, 1, CV_32FC1);
   pKalmanMem->state_post = cvCreateMat(3000, 1, CV_32FC1);
   pKalmanMem->transition_matrix = cvCreateMat(3000, 3000, CV_32FC1);
   pKalmanMem->control_matrix = cvCreateMat(3000, 10, CV_32FC1);
   pKalmanMem->measurement_matrix = cvCreateMat(2000, 3000, CV_32FC1);
   pKalmanMem->process_noise_cov = cvCreateMat(3000, 3000, CV_32FC1);
   pKalmanMem->measurement_noise_cov = cvCreateMat(2000, 2000, CV_32FC1);
   pKalmanMem->error_cov_pre = cvCreateMat(3000, 3000, CV_32FC1);
   pKalmanMem->error_cov_post = cvCreateMat(3000, 3000, CV_32FC1);
   pKalmanMem->gain = cvCreateMat(3000, 2000, CV_32FC1);
   pKalmanMem->temp1 = cvCreateMat(3000, 3000, CV_32FC1);
   pKalmanMem->temp2 = cvCreateMat(2000, 3000, CV_32FC1);
   pKalmanMem->temp3 = cvCreateMat(2000, 2000, CV_32FC1);
   pKalmanMem->temp4 = cvCreateMat(2000, 3000, CV_32FC1);
   pKalmanMem->temp5 = cvCreateMat(2000, 1, CV_32FC1);
   CvMat *matrices[] = {pKalmanMem->state_pre, pKalmanMem->state_post,
       pKalmanMem->transition_matrix, pKalmanMem->control_matrix,
       pKalmanMem->measurement_matrix, pKalmanMem->process_noise_cov,
       pKalmanMem->measurement_noise_cov, pKalmanMem->error_cov_pre,
       pKalmanMem->error_cov_post, pKalmanMem->gain, pKalmanMem->temp1,
       pKalmanMem->temp2, pKalmanMem->temp3, pKalmanMem->temp4,
       pKalmanMem->temp5};
   for (CvMat *matrix : matrices)
       cvSetZero(matrix);
   measurement = 0;
   xi[1]=0.015790;
   xi[2]=0.210720;
   xi[3]=0.584370;
   xi[4]=1.063620;
   xi[5]=1.610310;
   xi[6]=2.204130;
   xi[7]=2.833110;
   xi[8]=3.489540;
   xi[9]=4.168160;
   xi[10]=4.865180;
   xi[11]=5.577780;
   xi[12]=6.303800;
   xi[13]=7.041500;
   xi[14]=7.789530;
   xi[15]=8.546760;
   xi[16]=9.312240;
   xi[17]=10.085190;
   xi[18]=10.864940;
   xi[19]=11.650910;
   xi[20]=12.442610;
   xi[21]=13.239600;
   xi[22]=14.041490;
   xi[23]=14.847960;
   xi[24]=15.658680;
   xi[25]=16.473410;
   xi[26]=17.291880;
   xi[27]=18.113900;
   xi[28]=18.939240;
   xi[29]=19.767740;
   xi[30]=0.1;//20.599230;
   xi[0]=0.000000;
    pKalman->measurement_matrix=0;
    pKalman->measurement_noise_cov=0;
    pKalman->gain=0;
}

CKalman::~CKalman()
{
   delete pKalman;
   delete pKalmanMem;
   if (measurement) cvReleaseMat(&measurement);
   cvReleaseMat(&rotation);
   cvReleaseMat(&trans);
}









void CKalman::Predict()
{
     //FIXME cambiar para anadir el control
  CvMat* control=0;
  /* update the state */
  /* x'(k) = A*x(k) */

  cvMatMulAdd( pKalman->transition_matrix, pKalman->state_post, 0, pKalman->state_pre );

  if( control && pKalman->CP > 0 )
    {
      /* x'(k) = x'(k) + B*u(k) */
      cvMatMulAdd( pKalman->control_matrix, control, pKalman->state_pre, pKalman->state_pre );
    }
  /* update error covariance matrices */

  /* temp1 = A*P(k) */
  cvMatMulAdd( pKalman->transition_matrix, pKalman->error_cov_post, 0, pKalman->temp1 );

  /* P'(k) = temp1*At + Q */

  cvGEMM( pKalman->temp1, pKalman->transition_matrix, 1, pKalman->process_noise_cov, 1,
                   pKalman->error_cov_pre, CV_GEMM_B_T );

}
void CKalman::Predict_FAST()
{
  //FIXME cambiar para anadir el control
  CvMat* control=0;
  /* update the state */
  /* x'(k) = A*x(k) */
  CvMat *A_, *post, *pre;
  A_=cvCreateMatHeader(pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  post=cvCreateMatHeader(pModel->getStateNum(),1,CV_32FC1);
  pre=cvCreateMatHeader(pModel->getStateNum(),1,CV_32FC1);

  cvGetSubRect( pKalman->transition_matrix,A_,cvRect(0,0,pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->state_post,post,cvRect(0,0,1,pModel->getStateNum()));
  cvGetSubRect( pKalman->state_pre,pre,cvRect(0,0,1,pModel->getStateNum()));

  cout<<"he llegado a en medio"<<endl;
  //  cvMatMulAdd( pKalman->transition_matrix, pKalman->state_post, 0, pKalman->state_pre );
  cvCopy(pKalman->state_post,pKalman->state_pre);
  cvMatMul( A_, post, pre);
  cout<<"he llegado a en medio2"<<endl;
  cvReleaseMat(&A_);
  cvReleaseMat(&post);
  cvReleaseMat(&pre);

  if( control && pKalman->CP > 0 )
    {
      /* x'(k) = x'(k) + B*u(k) */
      cvMatMulAdd( pKalman->control_matrix, control, pKalman->state_pre, pKalman->state_pre );
    }
  /* update error covariance matrices */

  /* temp1 = A*P(k) */
  CvMat  *P_ ,*temp1_,*Q_,*P_pre,*P_21,*P_12,*P_21_pre,*P_12_pre;
  A_=cvCreateMatHeader(pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  P_=cvCreateMatHeader(pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  temp1_=cvCreateMatHeader(pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  Q_=cvCreateMatHeader(pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  P_pre=cvCreateMatHeader(pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  P_21=cvCreateMatHeader(pModel->getStateNum(),pKalman->DP-pModel->getStateNum(),CV_32FC1);
  P_12=cvCreateMatHeader(pKalman->DP-pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);
  P_21_pre=cvCreateMatHeader(pModel->getStateNum(),pKalman->DP-pModel->getStateNum(),CV_32FC1);
  P_12_pre=cvCreateMatHeader(pKalman->DP-pModel->getStateNum(),pModel->getStateNum(),CV_32FC1);

  cvGetSubRect( pKalman->transition_matrix,A_,cvRect(0,0,pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->error_cov_post,P_,cvRect(0,0,pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->process_noise_cov,Q_,cvRect(0,0,pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->temp1,temp1_,cvRect(0,0,pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->error_cov_pre,P_pre,cvRect(0,0,pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->error_cov_post,P_21,cvRect(pModel->getStateNum(),0,pKalman->DP-pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->error_cov_post,P_12,cvRect(0,pModel->getStateNum(),pModel->getStateNum(),pKalman->DP-pModel->getStateNum()));
  cvGetSubRect( pKalman->error_cov_pre,P_21_pre,cvRect(pModel->getStateNum(),0,pKalman->DP-pModel->getStateNum(),pModel->getStateNum()));
  cvGetSubRect( pKalman->error_cov_pre,P_12_pre,cvRect(0,pModel->getStateNum(),pModel->getStateNum(),pKalman->DP-pModel->getStateNum()));

  cout<<"he llegado a en medio3"<<endl;
  //cvMatMulAdd( pKalman->transition_matrix, pKalman->error_cov_post, 0, pKalman->temp1 );
  cvMatMulAdd( A_, P_, 0,temp1_ );
  cvMatMul(A_,P_21,P_21_pre);
  cvGEMM(P_12,A_,1,NULL,0,P_12_pre,CV_GEMM_B_T);

  /* P'(k) = temp1*At + Q */

  //cvGEMM( pKalman->temp1, pKalman->transition_matrix, 1, pKalman->process_noise_cov, 1,
  //                 pKalman->error_cov_pre, CV_GEMM_B_T );
  cvGEMM( temp1_,A_, 1, Q_, 1, P_pre, CV_GEMM_B_T );

  cvReleaseMat(&A_);
  cvReleaseMat(&P_);
  cvReleaseMat(&Q_);
  cvReleaseMat(&temp1_);
  cvReleaseMat(&P_pre);
  cvReleaseMat(&P_21);
  cvReleaseMat(&P_12);
  cvReleaseMat(&P_21_pre);
  cvReleaseMat(&P_12_pre);

}







void CKalman::initState()
{
  int kstate=0;
  //fixme esto puede tener otro orden
  for(int i =0; i<3;i++){
    cvmSet(pKalman->state_post,kstate++,0,cvmGet(pDataCam->translation,i,0));
    cvmSet(pKalman->state_post,kstate++,0,cvmGet(pDataCam->translation,i,0));
  }
  for(int i =0; i<3;i++){
    cvmSet(pKalman->state_post,kstate++,0,cvmGet(pDataCam->rotation,i,0));
    cvmSet(pKalman->state_post,kstate++,0,cvmGet(pDataCam->rotation,i,0));
  }
  cout<<"Before updateMatrizSize init_state"<<endl;

  UpdateMatrixSize();

  //grow(pMap->bbdd.size()-10);
  cout<<"after updateMatrizSize " <<endl;

  // inicializaciÃ³n primeros puntos vistos
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        cvmSet(pKalman->state_post,kstate++,0,(*It)->wx);
        cvmSet(pKalman->state_post,kstate++,0,(*It)->wy);
        cvmSet(pKalman->state_post,kstate++,0,(*It)->wz);
        cvmSet(pKalman->state_post,kstate++,0,(*It)->theta);
        cvmSet(pKalman->state_post,kstate++,0,(*It)->phi);
        cvmSet(pKalman->state_post,kstate++,0,(*It)->rho);
      }
    }
}






void CKalman::setModel(CModel *p)
{

  pModel = p;

  cout<<"getStateNum"<<pModel->getStateNum()<<endl;
  cout<<"getMeasurementNum"<<pModel->getMeasurementNum()<<endl;
  //fdims=6;//FIXME WARNING ERROR
  SetKalman(pModel->getStateNum(),
            pModel->getMeasurementNum(),
            pModel->getInputNum());

  cout<<"mp "<<pKalman->MP<<" dp "<<pKalman->DP<<endl;
  if(pModel->getMeasurementNum()>0){
    measurement=cvCreateMat(pModel->getMeasurementNum(),1,CV_32FC1);
  }
  //    dim_measurement=2*10+pModel->getMeasurementNum();
  //    dim_state=3*10+pModel->getStateNum();
  cvSetIdentity( pKalman->transition_matrix);//, cvRealScalar(pptosBBDD->bbdd.size()*3+12) );
  transMat(pModel->getTransitionMatrix(),pKalman->transition_matrix);

  cvSetZero(pKalman->process_noise_cov);
  transMat(pModel->getProcessNoiseCov(),pKalman->process_noise_cov);

  if(pKalman->MP>0){
    cvSetIdentity( pKalman->measurement_matrix,cvRealScalar(0) );
      cvSetIdentity( pKalman->measurement_noise_cov, cvRealScalar(MEAS_COV) );
  }
  if(pModel->getMeasurementNum()!=0)
    {
      transMat(pModel->getMeasurementMatrix(),pKalman->measurement_matrix );
      transMat(pModel->getMeasurementNoiseCov(),pKalman->measurement_noise_cov );
    }
  //covarianza de la medida

  cvSetIdentity( pKalman->error_cov_post, cvRealScalar(MODEL_ERROR_COV));
  cvSetIdentity( pKalman->error_cov_pre, cvRealScalar(MODEL_ERROR_COV));
  //cvSetIdentity( pKalman->state_post, cvRealScalar(0));
  cout<<"end set param kalman"<<endl;

}

void CKalman::Test()
{
  if (pKalman->MP == 0)
    return;
  UpdateJacob();
  const double threshold = 9.210340371976184; // 99% chi-square, two dimensions.
  cv::Mat H = cv::cvarrToMat(pKalman->measurement_matrix);
  cv::Mat P = cv::cvarrToMat(pKalman->error_cov_pre);
  cv::Mat R = cv::cvarrToMat(pKalman->measurement_noise_cov);
  int row = pModel->getMeasurementNum();
  for (list<CElempunto*>::iterator it=pMap->bbdd.begin(); it!=pMap->bbdd.end(); ++it) {
    CElempunto *point = *it;
    if (point->state != st_inited)
      continue;
    if (!point->projectionValid || point->projx < 0 || point->projy < 0 ||
        point->projx >= pDataCam->frame_width || point->projy >= pDataCam->frame_height) {
      cout << "Rejected feature " << point->ID << ", projection outside camera view" << endl;
      point->state = st_no_view;
      pMap->visible--;
      row += 2;
      continue;
    }
    cv::Mat h = H.rowRange(row, row+2);
    cv::Mat innovation = (cv::Mat_<float>(2,1) <<
        point->pto.x - point->projx, point->pto.y - point->projy);
    cv::Mat covariance = h * P * h.t() + R(cv::Rect(row,row,2,2));
    cv::Mat solved;
    if (!cv::checkRange(innovation) || !cv::checkRange(covariance) ||
        !cv::solve(covariance, innovation, solved, cv::DECOMP_CHOLESKY))
      CV_Error(cv::Error::StsError, "Invalid innovation or covariance in feature gate");
    const double distance = innovation.dot(solved);
    if (!std::isfinite(distance) || distance < 0)
      CV_Error(cv::Error::StsError, "Invalid Mahalanobis distance in feature gate");
    const double pixelDistance = cv::norm(innovation);
    if (distance > threshold || pixelDistance > 150) {
      cout << "Rejected feature " << point->ID << ", squared Mahalanobis distance "
           << distance << ", pixel distance " << pixelDistance << endl;
      point->state = st_no_view;
      pMap->visible--;
    }
    row += 2;
  }
}


void CKalman::ProjectPrediction()
{
  int kstate=0;
  for(int i =0; i<3;i++){
    cvmSet(trans,i,0,cvmGet(pKalman->state_pre,kstate,0));
    kstate++;
    kstate++;
  }
  for(int i =0; i<3;i++){
    cvmSet(rotation,i,0,cvmGet(pKalman->state_pre,kstate,0));
    kstate++;
    kstate++;
  }

  pDataCam->SetRotation(rotation);
  pDataCam->SetTranslation(trans);
  pModelCam->ProjectPoints();
}

void CKalman::UpdateJacob()
{
  ProjectPrediction();
  cout<<"pmodel->getMeasNum()"<<pModel->getMeasurementNum()<<endl;
  int i=0;
  int j=0;

  cvSetIdentity(pKalman->measurement_matrix,cvRealScalar(0));
  if(pModel->getMeasurementNum()){
    transMat(pModel->getMeasurementMatrix(),pKalman->measurement_matrix);
  }

  for (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        if (!(*It)->projectionValid) {
          i += 2;
          j += fdims;
          continue;
        }
        //cout<<j<<" "<<(*It)->wx<<" "<<(*It)->wy<<" "<<(*It)->wz<<" "<<(*It)->projx<<" "<<(*It)->projy<<" "<<cvmGet((*It)->dpdw,0,0)<<endl;
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),0,cvmGet((*It)->dpdt,0,0));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),2,cvmGet((*It)->dpdt,0,1));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),4,cvmGet((*It)->dpdt,0,2));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),6,cvmGet((*It)->dpdr,0,0));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),8,cvmGet((*It)->dpdr,0,1));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),10,cvmGet((*It)->dpdr,0,2));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum(),cvmGet((*It)->dpdw,0,0));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+1,cvmGet((*It)->dpdw,0,1));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+2,cvmGet((*It)->dpdw,0,2));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+3,cvmGet((*It)->dpdw,0,3));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+4,cvmGet((*It)->dpdw,0,4));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+5,cvmGet((*It)->dpdw,0,5));
        i++;

        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),0,cvmGet((*It)->dpdt,1,0));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),2,cvmGet((*It)->dpdt,1,1));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),4,cvmGet((*It)->dpdt,1,2));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),6,cvmGet((*It)->dpdr,1,0));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),8,cvmGet((*It)->dpdr,1,1));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),10,cvmGet((*It)->dpdr,1,2));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum(),cvmGet((*It)->dpdw,1,0));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+1,cvmGet((*It)->dpdw,1,1));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+2,cvmGet((*It)->dpdw,1,2));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+3,cvmGet((*It)->dpdw,1,3));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+4,cvmGet((*It)->dpdw,1,4));
        cvmSet(pKalman->measurement_matrix,i+pModel->getMeasurementNum(),j+pModel->getStateNum()+5,cvmGet((*It)->dpdw,1,5));
        i++;
        j+=fdims;

      }//end if inited
      else if((*It)->state==st_no_view){
        j+=fdims;

      }
    }

}












void CKalman::Correct()
{
  int ii;
  if (pKalman->MP == 0) {
    cvCopy(pKalman->state_pre, pKalman->state_post);
    cvCopy(pKalman->error_cov_pre, pKalman->error_cov_post);
    cout << "No measurements; using predicted state" << endl;
  } else {
  UpdateJacob();
  cout<<"correction"<<endl;

//  cout<<"1"<<endl;
  /* temp2 = H*P'(k) */
  cvMatMulAdd( pKalman->measurement_matrix,
               pKalman->error_cov_pre, 0, pKalman->temp2 );
  /* temp3 = temp2*Ht + R */
     cvGEMM( pKalman->temp2, pKalman->measurement_matrix, 1,
        pKalman->measurement_noise_cov, 1, pKalman->temp3, CV_GEMM_B_T );

    /* temp4 = inv(temp3)*temp2 = Kt(k) */
  cvSolve(pKalman->temp3, pKalman->temp2, pKalman->temp4, CV_SVD );
//  cout<<"8"<<endl;
  /* K(k) */
  cvTranspose( pKalman->temp4, pKalman->gain );

  /* temp5 = z(k) - H*x'(k) */

  if(pModel->getMeasurementNum()!=0)
    {
      CvMat *tempmeas;
      tempmeas=pModel->getMeasurementVector();
      for(int kk=0;kk<pModel->getMeasurementNum();kk++)
        {
          cvmSet(measurement,kk,0,cvmGet(tempmeas,kk,0));
        }
          //            cvReleaseMat(&tempmeas);
    }
  ii=pModel->getMeasurementNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        cvmSet(measurement,ii,0,(*It)->pto.x);
        ii++;
        cvmSet(measurement,ii,0,(*It)->pto.y);
        ii++;
      }
    }

  //FIXME esta parte se ejecuta pero solo tiene efecto cuando hay medida de movimiento de camara.
  if(pModel->getMeasurementNum()!=0)
    {
      cvGEMM( pKalman->measurement_matrix, pKalman->state_pre, -1, measurement, 1, pKalman->temp5 );
    }

  ii=pModel->getMeasurementNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        cout<<"linearidad--> "<<" Jacob x:"<< cvmGet(pKalman->temp5,ii,0)<<" y: ";
        cout<<cvmGet(pKalman->temp5,ii+1,0)<< " modelo x: "<<(*It)->pto.x-(*It)->projx;
        cout<<" y: "<<(*It)->pto.y-(*It)->projy<<endl;
        cvmSet(pKalman->temp5,ii,0,(*It)->pto.x-(*It)->projx);
        ii++;
        cvmSet(pKalman->temp5,ii,0,(*It)->pto.y-(*It)->projy);
        ii++;
      }
    }

  /* x(k) = x'(k) + K(k)*temp5 */
  cvMatMulAdd( pKalman->gain, pKalman->temp5, pKalman->state_pre, pKalman->state_post );

  cv::Mat priorCovariance = cv::cvarrToMat(pKalman->error_cov_pre);
  cv::Mat observation = cv::cvarrToMat(pKalman->measurement_matrix);
  cv::Mat measurementNoise = cv::cvarrToMat(pKalman->measurement_noise_cov);
  cv::Mat gain = cv::cvarrToMat(pKalman->gain);
  cv::Mat identity = cv::Mat::eye(priorCovariance.rows, priorCovariance.cols,
                                  priorCovariance.type());
  cv::Mat residualTransform = identity - gain*observation;
  cv::Mat posteriorCovariance =
      residualTransform*priorCovariance*residualTransform.t() +
      gain*measurementNoise*gain.t();
  posteriorCovariance = (posteriorCovariance + posteriorCovariance.t())*0.5;
  cv::Mat posteriorTarget = cv::cvarrToMat(pKalman->error_cov_post);
  posteriorCovariance.copyTo(posteriorTarget);
  }

  int kstate=0;
  for(int i =0; i<3;i++){
    cvmSet(trans,i,0,cvmGet(pKalman->state_post,kstate++,0));
    kstate++;
  }
  for(int i =0; i<3;i++){
    cvmSet(rotation,i,0,cvmGet(pKalman->state_post,kstate++,0));
    kstate++;
  }

  pDataCam->SetRotation(rotation);
  pDataCam->SetTranslation(trans);
  cout<<"_trans "<<cvmGet(trans,0,0)<<" "<<cvmGet(trans,1,0)<<" "<<cvmGet(trans,1,0)<<endl;
  cout<<"translation "<<cvmGet(pDataCam->translation,0,0)<<" ";
  cout<< cvmGet(pDataCam->translation,1,0)<<" ";
  cout<< cvmGet(pDataCam->translation,2,0)<<" "<<endl;

  ii=pModel->getStateNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited||(*It)->state==st_no_view)
        {
          (*It)->wx=cvmGet(pKalman->state_post,ii,0);
          (*It)->wx_s=cvmGet(pKalman->error_cov_post,ii,ii);
          ii++;
          (*It)->wy=cvmGet(pKalman->state_post,ii,0);
          (*It)->wy_s=cvmGet(pKalman->error_cov_post,ii,ii);
          ii++;
          (*It)->wz=cvmGet(pKalman->state_post,ii,0);
          (*It)->wz_s=cvmGet(pKalman->error_cov_post,ii,ii);
          ii++;
          (*It)->theta=cvmGet(pKalman->state_post,ii,0);
          ii++;
          (*It)->phi=cvmGet(pKalman->state_post,ii,0);
          ii++;
          (*It)->rho=cvmGet(pKalman->state_post,ii,0);
          ii++;
        }
    }


}
void CKalman::Correct_FAST()
{

  UpdateJacob();
  cout<<"correction"<<endl;
  CvMat *Paa, *Haa;
  Paa = cvCreateMat((pKalman->MP/2)*fdims+pModel->getStateNum(),
                    (pKalman->MP/2)*fdims+pModel->getStateNum(),CV_32FC1);
  Haa = cvCreateMat(pKalman->MP,(pKalman->MP/2)*fdims+pModel->getStateNum(),CV_32FC1);//num_medidas/2*6
  int i_aa=0;
  int j_aa=0;
  bool cols[pKalman->DP];
  int i_c=0;
//  cout<<"1"<<endl;

  for (int j=0 ; j<pModel->getStateNum();j++)
    {
      cols[i_c]=1;
      i_c++;
    }
//  cout<<"2"<<endl;
  for (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        for (int j=0;j<fdims; j++)
          {
            cols[i_c]=1;
            i_c++;
          }
      }else if((*It)->state==st_no_view)
        {
          for (int j=0;j<fdims;j++)
            {
              cols[i_c]=0;
              i_c++;
            }
        }

    }
//  cout<<"3"<<endl;

  for (int j=0;j< i_c; j++)
    {
      if (cols[j]==1)
        {
          for (int i=0; i<pKalman->MP;i++)
            {
              cvmSet(Haa,i,i_aa,cvmGet(pKalman->measurement_matrix,i,j));
            }

          i_aa++;
        }
    }
//  cout<<"4"<<endl;
  i_aa=0;
  j_aa=0;
  for (int i=0; i<i_c; i++)
    {
      if(cols[i]==1)
        {
          j_aa=0;
          for (int j=0; j<i_c; j++)
            {
              if(cols[j]==1)
                {
                  cvmSet(Paa,i_aa,j_aa,cvmGet(pKalman->error_cov_pre,i,j));
                  j_aa++;
                }
            }
          i_aa++;
        }
    }
//  cout<<"5"<<endl;
  /* t2 = Haa*Paa'(k) */
  CvMat *t2;
  t2=cvCreateMat(pKalman->MP,(pKalman->MP/2)*fdims+pModel->getStateNum(),CV_32FC1);//num_medidas/2*6
  cvMatMulAdd(Haa,Paa,0,t2);
//  cout<<"6"<<endl;
  /* t3 = t2*Haa^t + R = Haa*Paa*Haa^t + R*/
  CvMat *t3;
  t3=cvCreateMat(pKalman->MP,pKalman->MP,CV_32FC1);
  cvGEMM(t2,Haa,1,pKalman->measurement_noise_cov,1,t3,CV_GEMM_B_T);
  //cout<<"7"<<endl;
  /* temp2 = H*P'(k) */
  cvMatMulAdd( pKalman->measurement_matrix,
               pKalman->error_cov_pre, 0, pKalman->temp2 );
  /* temp3 = temp2*Ht + R */
  /*    cvGEMM( pKalman->temp2, pKalman->measurement_matrix, 1,
        pKalman->measurement_noise_cov, 1, pKalman->temp3, CV_GEMM_B_T );*/

    /* temp4 = inv(temp3)*temp2 = Kt(k) */
  cvSolve( t3, pKalman->temp2, pKalman->temp4, CV_SVD );
//  cout<<"8"<<endl;
  /* K(k) */
  cvTranspose( pKalman->temp4, pKalman->gain );

  /* temp5 = z(k) - H*x'(k) */

  if(pModel->getMeasurementNum()!=0)
    {
      CvMat *tempmeas;
      tempmeas=pModel->getMeasurementVector();
      for(int kk=0;kk<pModel->getMeasurementNum();kk++)
        {
          cvmSet(measurement,kk,0,cvmGet(tempmeas,kk,0));
        }
      //                cvReleaseMat(&tempmeas);
    }
  int ii=pModel->getMeasurementNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        cvmSet(measurement,ii,0,(*It)->pto.x);
        ii++;
        cvmSet(measurement,ii,0,(*It)->pto.y);
        ii++;
      }
    }

  //FIXME esta parte se ejecuta pero solo tiene efecto cuando hay medida de movimiento de camara.
  if(pModel->getMeasurementNum()!=0)
    {
      cvGEMM( pKalman->measurement_matrix, pKalman->state_pre, -1, measurement, 1, pKalman->temp5 );
    }

  ii=pModel->getMeasurementNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited){
        cvmSet(pKalman->temp5,ii,0,(*It)->pto.x-(*It)->projx);
        ii++;
        cvmSet(pKalman->temp5,ii,0,(*It)->pto.y-(*It)->projy);
        ii++;
      }
    }
  cout<<"pto.x - projx "<<endl;
  for (int i=0 ; i<(pKalman->MP); i++)
    {
      for (int j=0;j<1;j++)
        {
          cout << cvmGet(pKalman->temp5, i,j)<<" ";
        }
      cout <<endl;
    }

  /*cout<<"measurement: "<<endl;
    for (int i=0; i<(pKalman->MP);i++)
    {
    cout<<" "<<cvmGet(measurement,i,0);
    }
    cout<<endl;*/

  /* x(k) = x'(k) + K(k)*temp5 */
  cvMatMulAdd( pKalman->gain, pKalman->temp5, pKalman->state_pre, pKalman->state_post );

  cv::Mat priorCovariance = cv::cvarrToMat(pKalman->error_cov_pre);
  cv::Mat observation = cv::cvarrToMat(pKalman->measurement_matrix);
  cv::Mat measurementNoise = cv::cvarrToMat(pKalman->measurement_noise_cov);
  cv::Mat gain = cv::cvarrToMat(pKalman->gain);
  cv::Mat identity = cv::Mat::eye(priorCovariance.rows, priorCovariance.cols,
                                  priorCovariance.type());
  cv::Mat residualTransform = identity - gain*observation;
  cv::Mat posteriorCovariance =
      residualTransform*priorCovariance*residualTransform.t() +
      gain*measurementNoise*gain.t();
  posteriorCovariance = (posteriorCovariance + posteriorCovariance.t())*0.5;
  cv::Mat posteriorTarget = cv::cvarrToMat(pKalman->error_cov_post);
  posteriorCovariance.copyTo(posteriorTarget);


  int kstate=0;
  for(int i =0; i<3;i++){
    cvmSet(trans,i,0,cvmGet(pKalman->state_post,kstate++,0));
    kstate++;
  }
  for(int i =0; i<3;i++){
    cvmSet(rotation,i,0,cvmGet(pKalman->state_post,kstate++,0));
    kstate++;
  }

  pDataCam->SetRotation(rotation);
  pDataCam->SetTranslation(trans);
  cout<<"_trans "<<cvmGet(trans,0,0)<<" "<<cvmGet(trans,1,0)<<" "<<cvmGet(trans,1,0)<<endl;
  cout<<"translation "<<cvmGet(pDataCam->translation,0,0)<<" ";
  cout<< cvmGet(pDataCam->translation,1,0)<<" ";
  cout<< cvmGet(pDataCam->translation,2,0)<<" "<<endl;

  ii=pModel->getStateNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited||(*It)->state==st_no_view)
        {
          (*It)->wx=cvmGet(pKalman->state_post,ii,0);
          (*It)->wx_s=cvmGet(pKalman->error_cov_post,ii,ii);
          ii++;
          (*It)->wy=cvmGet(pKalman->state_post,ii,0);
          (*It)->wy_s=cvmGet(pKalman->error_cov_post,ii,ii);
          ii++;
          (*It)->wz=cvmGet(pKalman->state_post,ii,0);
          (*It)->wz_s=cvmGet(pKalman->error_cov_post,ii,ii);
          ii++;
          (*It)->theta=cvmGet(pKalman->state_post,ii,0);
          ii++;
          (*It)->phi=cvmGet(pKalman->state_post,ii,0);
          ii++;
          (*It)->rho=cvmGet(pKalman->state_post,ii,0);
          ii++;
        }
    }
  cvReleaseMat(&Paa);
  cvReleaseMat(&Haa);
  cvReleaseMat(&t2);
  cvReleaseMat(&t3);

  //    cvReleaseMat(&rotation);
  //    cvReleaseMat(&trans);

}




void CKalman::UpdateMatrixSize()
{

  int inited_vis=0;
  int inited_no_vis=0;

  for ( list<CElempunto*>::iterator It=pMap->bbdd.begin();
        It != pMap->bbdd.end(); It++ )
    {
      if ((*It)->state==st_inited){
        inited_vis++;
      }
      if ((*It)->state==st_no_view){
        inited_no_vis++;
      }
    }

  int n=inited_vis*2+pModel->getMeasurementNum();
  int s=(inited_no_vis+inited_vis)*fdims+pModel->getStateNum();
  int oldDP,oldMP,oldCP;
  if (pKalman!=0){
    oldDP=pKalman->DP;
    oldMP=pKalman->MP;
    oldCP=pKalman->CP;
  }else {
    oldDP=0;//FIXME Quizas sea get estate num
    oldCP=0;
    oldMP=0;
  }
  //    int npoints=inited_vis-((oldDP-pModel->getStateNum())/fdims);
  int npoints=(s-oldDP)/fdims;

  SetKalman(s,n,oldCP);

  cout<<"updateMatrixSize("<<n<<") "<<npoints<<endl;

  if (n > 0)
    cvSetIdentity( pKalman->measurement_noise_cov, cvRealScalar(MEAS_COV) );
  if(pModel->getMeasurementNum()>0)
    {
            transMat(pModel->getMeasurementNoiseCov(),pKalman->measurement_noise_cov );
    }

  pKalman->MP=n;
  if (measurement) cvReleaseMat(&measurement);
  measurement=n > 0 ? cvCreateMat(n,1,CV_32FC1) : 0;

  //anada datos nuevo parametro
  //FIXME COMPROBAR LO DE NUMERO DE PUNTOS >0 SE PUEDE REDUCIR LA MEDIDA Y QUE NO ME ENTER
  if (npoints>0){
    //transition_matrix
    //cout<<"0"<<endl;

    CvMat *submat;
    submat=cvCreateMatHeader(fdims*npoints,fdims*npoints,CV_32FC1 );
    if(oldDP==0)
    {
//      cout<<"debate 2 oldDP "<<oldDP<<" getmeasnum "<<pModel->getStateNum()<<endl;
//      cvGetSubRect(pKalman->transition_matrix, submat,
//      cvRect(pModel->getStateNum(),pModel->getStateNum(),fdims*npoints,fdims*npoints));
    }else{
        cout<<"debate 1 oldDP "<<oldDP<<" getmeasnum "<<pModel->getMeasurementNum()<<endl;
        cvGetSubRect(pKalman->transition_matrix, submat,
                    cvRect(oldDP,oldDP,fdims*npoints,fdims*npoints));
        cvSetIdentity(submat,cvRealScalar(1));
        cvReleaseMat(&submat);
    }
    //  cout<<"1"<<endl;

    //measurement_matrix

    if (n > 0)
      cvSetIdentity(pKalman->measurement_matrix,cvRealScalar(0));

    if(pModel->getMeasurementNum()){
      transMat(pModel->getMeasurementMatrix(),pKalman->measurement_matrix);
    }

//    cout<<"2"<<endl;


    //cvSetIdentity(pKalman->process_noise_cov,cvRealScalar(PROC_COV));

    submat=cvCreateMatHeader(fdims*npoints,fdims*npoints,CV_32FC1 );
    cvGetSubRect(pKalman->process_noise_cov, submat, cvRect(oldDP,oldDP,fdims*npoints,fdims*npoints));
    cvSetZero(submat);
    cvReleaseMat(&submat);

//    for (int i =0; i<6; i++) cvmSet(pKalman->process_noise_cov,i,i,0.01);///FIXME NO LO PILLA DEL MODELO
//    for (int i =17;i<fdims*npoints+pModel->getStateNum(); i+=6) cvmSet(pKalman->process_noise_cov,i,i,1);
//    cout<<"3"<<endl;







    int startpoint=(oldDP-pModel->getStateNum())/fdims;
/*
    submat=cvCreateMatHeader(fdims*npoints,fdims*npoints,CV_32FC1 );
    CvMat *submat2;
    CvMat *submat3;
    CvMat *jPos, *jPix,*jBig;
    CvMat *ptemp;
    CvMat *temp2;
    CvMat *ptemp2;

    submat2=cvCreateMatHeader(fdims*npoints,12,CV_32FC1 );
    submat3=cvCreateMatHeader(12,fdims*npoints,CV_32FC1 );

    cvGetSubRect(pKalman->error_cov_post, submat, cvRect(oldDP,oldDP,fdims*npoints,fdims*npoints));
    cvGetSubRect(pKalman->error_cov_post, submat2, cvRect(0,oldDP,12,fdims*npoints));
    cvGetSubRect(pKalman->error_cov_post, submat3, cvRect(oldDP,0,fdims*npoints,12));

    cvSetIdentity(submat,cvRealScalar(ERROR_COV));

    jPos=cvCreateMat(6,6,CV_32FC1);
    jPix=cvCreateMat(6,2,CV_32FC1);
    jBig=cvCreateMat(12,9,CV_32FC1);
    ptemp=cvCreateMat(9,9,CV_32FC1);
    temp2=cvCreateMat(12,9,CV_32FC1);
    ptemp2=cvCreateMat(12,12,CV_32FC1);

    cvSetIdentity(ptemp,cvRealScalar(0));
    cvSetIdentity(jBig,cvRealScalar(0));


    for(int i=0; i<6; i++)
      for(int j=0; j<6;j++)
        cvmSet(ptemp,i,j,cvmGet(pKalman->error_cov_post,2*i,2*j));

    cvmSet(ptemp,6,6,4);//covarianza del error de localización de un pixel
    cvmSet(ptemp,7,7,4);//covarianza del error de localización de un pixel
    cvmSet(ptemp,8,8,0.5);//covarianza de rho

    int id=0;
    int start=0;
    for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
      {
        if ((*It)->state>=st_inited){
          if (start<startpoint) start++;
          else {
            pModelCam->getJInit(jPos,jPix,(*It)->pto);
            cvSetIdentity(jBig,cvRealScalar(1));

            for(int i=0; i<6; i++)
              for(int j=0; j<6;j++)
                cvmSet(jBig,6+i,j,cvmGet(jPos,i,j));//derivada de feature respecto pos

            for(int i=0; i<6; i++)
              for(int j=0; j<2;j++)
                cvmSet(jBig,6+i,6+j,cvmGet(jPix,i,j));//derivada de feature respecto de pix

            cvmSet(jBig,11,8,1);//derivada de rho respecto de rho

            cvMatMul(jBig,ptemp,temp2);
            cvGEMM(temp2,jBig,1,NULL,0,ptemp2,CV_GEMM_B_T);
            for(int i=0; i<6; i++)
              for(int j=0; j<6;j++){
                cvmSet(submat,id*fdims+i,id*fdims+j,cvmGet(ptemp2,6+i,6+j));
                cvmSet(submat2,id*fdims+i,j*2,cvmGet(ptemp2,6+i,j));
                cvmSet(submat3,i*2,id*fdims+j,cvmGet(ptemp2,i,6+j));
              }
            id++;
          }//end else if star>start
        }//end if >inited
      }//end iter


    cvReleaseMat(&submat);
    cvReleaseMat(&submat2);
    cvReleaseMat(&submat3);
    cvReleaseMat(&jPos);
    cvReleaseMat(&jPix);
    cvReleaseMat(&jBig);
    cvReleaseMat(&ptemp);
    cvReleaseMat(&temp2);
    cvReleaseMat(&ptemp2);*/


    int estado_recorrido=oldDP;
    int start=0;
    for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
        if ((*It)->state>=st_inited){
          if (start<startpoint) start++;
          else {
                NewPointCov(estado_recorrido,(*It)->pto.x,(*It)->pto.y);
                estado_recorrido+=6;
          }
        }
    }
    //error_cov_pre


    submat=cvCreateMatHeader(fdims*npoints,fdims*npoints,CV_32FC1 );
    cvGetSubRect(pKalman->error_cov_pre, submat, cvRect(oldDP,oldDP,fdims*npoints,fdims*npoints));
    cvSetIdentity(submat,cvRealScalar(ERROR_COV));
    cvReleaseMat(&submat);
//    cout<<"5"<<endl;


  }//end if npoints >0

  //    state_post=wx wy wz
  int kstate=pModel->getStateNum();
  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {
      if((*It)->state==st_inited||(*It)->state==st_no_view){
        cvmSet(pKalman->state_post,kstate,0,(*It)->wx);
        kstate++;
        cvmSet(pKalman->state_post,kstate,0,(*It)->wy);
        kstate++;
        cvmSet(pKalman->state_post,kstate,0,(*It)->wz);
        kstate++;
        cvmSet(pKalman->state_post,kstate,0,(*It)->theta);
        kstate++;
        cvmSet(pKalman->state_post,kstate,0,(*It)->phi);
        kstate++;
        cvmSet(pKalman->state_post,kstate,0,(*It)->rho);
        kstate++;
      }
    }
}






void CKalman::transMat(CvMat* o_mat, CvMat* d_mat)
{
  CvMat *submat;
  submat=cvCreateMatHeader( o_mat->rows,o_mat->cols,CV_32FC1 );
  cvGetSubRect( d_mat, submat, cvRect(0, 0, o_mat->cols, o_mat->rows));
  cvCopy( o_mat, submat );
  cvReleaseMat(&submat);
}





void CKalman::SetKalman(int state, int meas, int input)
{
  CV_Assert(state > 0 && state <= pKalmanMem->DP &&
            meas >= 0 && meas <= pKalmanMem->MP &&
            input >= 0 && input <= pKalmanMem->CP);
  pKalman->release();

  pKalman->DP = state;
  pKalman->MP = meas;
  pKalman->CP = input;
  cout<<"state "<<state<<" meas "<<meas<<" input "<<input<<endl;


  /*    CV_CALL( kalman->state_pre = cvCreateMat( DP, 1, CV_32FC1 ));
        cvZero( kalman->state_pre );*/
  pKalman->state_pre = cvCreateMatHeader( state, 1, CV_32FC1 );
  cvGetSubRect(pKalmanMem->state_pre,pKalman->state_pre,
               cvRect(0, 0, 1,state));
  //    CV_CALL( kalman->state_post = cvCreateMat( DP, 1, CV_32FC1 ));
  pKalman->state_post = cvCreateMatHeader( state, 1, CV_32FC1 );
  cvGetSubRect(pKalmanMem->state_post,pKalman->state_post,
               cvRect(0, 0, 1,state));
  //    CV_CALL( kalman->transition_matrix = cvCreateMat( DP, DP, CV_32FC1 ));
  pKalman->transition_matrix = cvCreateMatHeader( state, state, CV_32FC1 );
  cvGetSubRect(pKalmanMem->transition_matrix,pKalman->transition_matrix,
               cvRect(0, 0, state,state));
  //    if( CP > 0 )
  //    {
  //        CV_CALL( kalman->control_matrix = cvCreateMat( DP, CP, CV_32FC1 ));
  if(input>0){
    pKalman->control_matrix = cvCreateMatHeader( state,input, CV_32FC1 );
    cvGetSubRect(pKalmanMem->control_matrix,pKalman->control_matrix,
                 cvRect(0, 0, input,state));
  }else{
      pKalman->control_matrix=0;
  }
  //  CV_CALL( kalman->measurement_matrix = cvCreateMat( MP, DP, CV_32FC1 ));
  if (meas>0){
    pKalman->measurement_matrix = cvCreateMatHeader(  meas,state, CV_32FC1 );
    cvGetSubRect(pKalmanMem->measurement_matrix,pKalman->measurement_matrix,
                 cvRect(0, 0, state,meas));
  }
  //    CV_CALL( kalman->process_noise_cov = cvCreateMat( DP, DP, CV_32FC1 ));
  pKalman->process_noise_cov = cvCreateMatHeader( state, state, CV_32FC1 );
  cvGetSubRect(pKalmanMem->process_noise_cov,pKalman->process_noise_cov,
               cvRect(0, 0, state,state));
  //        CV_CALL( kalman->measurement_noise_cov = cvCreateMat( MP, MP, CV_32FC1 ));
  if (meas>0){
    pKalman->measurement_noise_cov = cvCreateMatHeader( meas,meas, CV_32FC1 );
    cvGetSubRect(pKalmanMem->measurement_noise_cov,pKalman->measurement_noise_cov,
                 cvRect(0, 0, meas,meas));
  }
  //            CV_CALL( kalman->error_cov_pre = cvCreateMat( DP, DP, CV_32FC1 ));
  pKalman->error_cov_pre = cvCreateMatHeader( state, state, CV_32FC1 );
  cvGetSubRect(pKalmanMem->error_cov_pre,pKalman->error_cov_pre,
               cvRect(0, 0, state,state));
  //            CV_CALL( kalman->error_cov_post = cvCreateMat( DP, DP, CV_32FC1 ));
  pKalman->error_cov_post = cvCreateMatHeader( state, state, CV_32FC1 );
  cvGetSubRect(pKalmanMem->error_cov_post,pKalman->error_cov_post,
               cvRect(0, 0, state,state));
  //    CV_CALL( kalman->gain = cvCreateMat( DP, MP, CV_32FC1 ));
  if (meas>0){
    pKalman->gain = cvCreateMatHeader(  state,meas, CV_32FC1 );
    cvGetSubRect(pKalmanMem->gain,pKalman->gain,
                 cvRect(0, 0, meas,state));
  }
  //  CV_CALL( kalman->temp1 = cvCreateMat( DP, DP, CV_32FC1 ));
  pKalman->temp1 = cvCreateMatHeader( state, state, CV_32FC1 );
  cvGetSubRect(pKalmanMem->temp1,pKalman->temp1,//fixme
               cvRect(0, 0, state,state));
  //  CV_CALL( kalman->temp2 = cvCreateMat( MP, DP, CV_32FC1 ));
  if (meas>0){
    pKalman->temp2 = cvCreateMatHeader(  meas,state, CV_32FC1 );
    cvGetSubRect(pKalmanMem->temp2,pKalman->temp2,
                 cvRect(0, 0, state,meas));
  }
  //    CV_CALL( kalman->temp3 = cvCreateMat( MP, MP, CV_32FC1 ));
  if (meas>0){
    pKalman->temp3 = cvCreateMatHeader( meas,meas, CV_32FC1 );
    cvGetSubRect(pKalmanMem->temp3,pKalman->temp3,
                 cvRect(0, 0, meas,meas));
  }
  //    CV_CALL( kalman->temp4 = cvCreateMat( MP, DP, CV_32FC1 ));
  if (meas>0){
    pKalman->temp4 = cvCreateMatHeader( meas,state, CV_32FC1 );
    cvGetSubRect(pKalmanMem->temp4,pKalman->temp4,
                 cvRect(0, 0, state,meas));
  }
  //    CV_CALL( kalman->temp5 = cvCreateMat( MP, 1, CV_32FC1 ));
  if (meas>0){
    pKalman->temp5 = cvCreateMatHeader(meas,1, CV_32FC1 );
    cvGetSubRect(pKalmanMem->temp5,pKalman->temp5,
                 cvRect(0, 0, 1,meas));
  }
}
void CKalman::NewPointCov(int old_state,int xpix,int ypix)
{
    cv::Mat rotation, rotationJacobian, inverseCalibration;
    cv::Mat rotationVector;
    cv::cvarrToMat(pDataCam->rotation).convertTo(rotationVector, CV_64F);
    cv::Rodrigues(rotationVector, rotation, rotationJacobian);
    cv::Mat calibration;
    cv::cvarrToMat(pDataCam->calibration).convertTo(calibration, CV_64F);
    if (!cv::invert(calibration, inverseCalibration, cv::DECOMP_LU))
        CV_Error(cv::Error::StsBadArg, "Camera calibration matrix is singular");

    cv::Mat pixel = (cv::Mat_<double>(3,1) << xpix, ypix, 1);
    cv::Mat cameraRay = inverseCalibration * pixel;
    cv::Mat ray = rotation.t() * cameraRay;
    const double x = ray.at<double>(0), y = ray.at<double>(1), z = ray.at<double>(2);
    const double horizontal2 = x*x + z*z;
    const double length2 = horizontal2 + y*y;
    if (horizontal2 < 1e-12 || !std::isfinite(length2))
        CV_Error(cv::Error::StsBadArg, "Cannot initialize landmark at a singular ray");
    const double horizontal = std::sqrt(horizontal2);
    cv::Mat angleRay = (cv::Mat_<double>(2,3) <<
        y*x/(horizontal*length2), -horizontal/length2, y*z/(horizontal*length2),
        z/horizontal2, 0, -x/horizontal2);

    cv::Mat rayRotation(3,3,CV_64F);
    for (int i=0; i<3; ++i) {
        cv::Mat derivative = rotationJacobian.row(i).reshape(1,3);
        cv::Mat column = derivative.t() * cameraRay;
        column.copyTo(rayRotation.col(i));
    }
    cv::Mat angleRotation = angleRay * rayRotation;
    cv::Mat rayPixel = rotation.t() * inverseCalibration.colRange(0,2);
    cv::Mat anglePixel = angleRay * rayPixel;

    cv::Mat jacobian = cv::Mat::zeros(old_state+fdims, old_state+3, CV_64F);
    for (int i=0; i<old_state; ++i)
        jacobian.at<double>(i,i) = 1;
    for (int i=0; i<3; ++i) {
        jacobian.at<double>(old_state+i,2*i) = 1;
        jacobian.at<double>(old_state+3,6+2*i) = angleRotation.at<double>(0,i);
        jacobian.at<double>(old_state+4,6+2*i) = angleRotation.at<double>(1,i);
    }
    for (int i=0; i<2; ++i) {
        jacobian.at<double>(old_state+3,old_state+i) = anglePixel.at<double>(0,i);
        jacobian.at<double>(old_state+4,old_state+i) = anglePixel.at<double>(1,i);
    }
    jacobian.at<double>(old_state+5,old_state+2) = 1;

    cv::Mat covariance = cv::Mat::zeros(old_state+3, old_state+3, CV_64F);
    cv::Mat destination = cv::cvarrToMat(pKalman->error_cov_post);
    destination(cv::Rect(0,0,old_state,old_state))
        .convertTo(covariance(cv::Rect(0,0,old_state,old_state)), CV_64F);
    covariance.at<double>(old_state,old_state) = 4;
    covariance.at<double>(old_state+1,old_state+1) = 4;
    covariance.at<double>(old_state+2,old_state+2) = 0.3;
    cv::Mat augmented = jacobian * covariance * jacobian.t();
    cv::Mat destinationBlock = destination(cv::Rect(0,0,old_state+fdims,old_state+fdims));
    augmented.convertTo(destinationBlock, destinationBlock.type());
}

void CKalman::Print(const std::string &filename)
{
 /* cout<<"--------------------Kalman-----------------------"<<endl;
  cout<<"Estados: "<<pKalman->DP<<" Medidas: "<<pKalman->MP<<" Control: "<<pKalman->DP<<endl;
  cout<<"------------------------------------------------"<<endl;
  cout<<"state_pre"<<endl;
  printMat(pKalman->state_pre);
  cout<<"state_post"<<endl;
  printMat(pKalman->state_post);
  cout<<"transition_matrix"<<endl;
  printMat(pKalman->transition_matrix);
  cout<<"control_matrix"<<endl;
  printMat(pKalman->control_matrix);
  cout<<"measurement_matrix"<<endl;
  printMat(pKalman->measurement_matrix);
  cout<<"process_noise_cov"<<endl;
  printMat(pKalman->process_noise_cov);
  cout<<"measurement_noise_cov"<<endl;
  printMat(pKalman->measurement_noise_cov);
  cout<<"error_cov_pre"<<endl;
  printMat(pKalman->error_cov_pre);
  cout<<"error_cov_post"<<endl;
  printMat(pKalman->error_cov_post);
  cout<<"kalman gain"<<endl;
  printMat(pKalman->gain);*/
  cvNamedWindow( "kalman", 1 );
  IplImage *im;
  IplImage *im2;
  im=cvCreateImageHeader(cvSize(pKalman->error_cov_post->height,pKalman->error_cov_post->width),IPL_DEPTH_32F,1);
  im2=cvCreateImageHeader(cvSize(pKalman->error_cov_post->height,pKalman->error_cov_post->width),IPL_DEPTH_32F,1);
  im2=cvGetImage(pKalman->error_cov_post,im);
  IplImage *im3;
  im3=cvCreateImage(cvSize(pKalman->error_cov_post->height,pKalman->error_cov_post->width),IPL_DEPTH_8U,1);
  cout<<"hola"<<endl;
  cvConvertScale(im2, im3,555);
  cout<<"adios"<<endl;
  if (!cv::imwrite(filename, cv::cvarrToMat(im3)))
    CV_Error(cv::Error::StsError, "Failed to write Kalman image");
  cvShowImage("kalman",im3);
  cvNamedWindow( "kalman_cov_pre", 1 );

  im2=cvGetImage(pKalman->error_cov_post,im);
  cvShowImage("kalman_cov_pre",im);

}
}
