#include "dataout.h"
#include <opencv2/core/utils/filesystem.hpp>
#include <algorithm>
#include <cmath>

namespace {
bool hasLandmarkState(const SLAM::CElempunto *point)
{
  return point->state == SLAM::st_inited || point->state == SLAM::st_no_view;
}

int countLandmarkStates(const SLAM::CMap *map)
{
  int count = 0;
  for (std::list<SLAM::CElempunto*>::const_iterator it=map->bbdd.begin();
       it!=map->bbdd.end(); ++it) {
    if (hasLandmarkState(*it))
      ++count;
  }
  return count;
}

int landmarkCovarianceOffset(const cv::Mat &covariance,
                             const SLAM::CKalman *kalman,
                             int landmarkCount)
{
  if (!kalman || !kalman->pModel || covariance.rows != covariance.cols)
    CV_Error(cv::Error::StsBadSize, "Kalman covariance does not match map landmarks");

  const int landmarkOffset = kalman->pModel->getStateNum();
  if (covariance.rows != landmarkOffset + landmarkCount*SLAM::CKalman::fdims)
    CV_Error(cv::Error::StsBadSize, "Kalman covariance does not match map landmarks");
  return landmarkOffset;
}

cv::Mat covarianceSquareRoot(const cv::Mat &input)
{
  if (input.rows != SLAM::CKalman::fdims || input.cols != SLAM::CKalman::fdims)
    CV_Error(cv::Error::StsBadSize, "Landmark covariance block must be 6x6");

  cv::Mat covariance;
  input.convertTo(covariance, CV_64F);
  covariance = (covariance + covariance.t()) * 0.5;
  if (!cv::checkRange(covariance))
    CV_Error(cv::Error::StsBadArg, "Landmark covariance contains invalid values");

  cv::Mat eigenvalues, eigenvectors;
  if (!cv::eigen(covariance, eigenvalues, eigenvectors))
    CV_Error(cv::Error::StsNoConv, "Cannot decompose landmark covariance");

  const double tolerance =
      std::max(1e-12, cv::norm(covariance, cv::NORM_INF)) * 1e-6;
  cv::Mat root = cv::Mat::zeros(SLAM::CKalman::fdims, SLAM::CKalman::fdims, CV_64F);
  for (int i=0; i<SLAM::CKalman::fdims; ++i) {
    const double value = eigenvalues.at<double>(i);
    if (value < -tolerance)
      CV_Error(cv::Error::StsBadArg, "Landmark covariance is not positive semidefinite");
    root.at<double>(i,i) = std::sqrt(std::max(0.0, value));
  }
  return eigenvectors.t() * root;
}
}

namespace SLAM{
CDataOut::CDataOut():iter(0),hScale(0.5),vScale(0.5),lineWidth(2)
{
  cvInitFont(&font,CV_FONT_HERSHEY_SIMPLEX|CV_FONT_ITALIC, hScale,vScale,0,lineWidth);
}
CDataOut::~CDataOut()
{

}
void CDataOut::InitOutput(const std::string &directory)
{
  if (!cv::utils::fs::isDirectory(directory) &&
      (!cv::utils::fs::createDirectories(directory) || !cv::utils::fs::isDirectory(directory)))
    CV_Error(cv::Error::StsError, "Cannot create output directory: " + directory);
  outputDirectory = directory;
  FeatFile.exceptions(std::ios::failbit | std::ios::badbit);
  RFile.exceptions(std::ios::failbit | std::ios::badbit);
  CamFile.exceptions(std::ios::failbit | std::ios::badbit);
  DispFile.exceptions(std::ios::failbit | std::ios::badbit);
  FrameFile.exceptions(std::ios::failbit | std::ios::badbit);
  FeatFile.open(OutputPath("feat.txt").c_str());
  RFile.open(OutputPath("plot.r").c_str());
  CamFile.open(OutputPath("cam.txt").c_str());
}

std::string CDataOut::OutputPath(const std::string &name) const
{
  return cv::utils::fs::join(outputDirectory, name);
}

void CDataOut::Draw(IplImage *framecopy)
{
       //int rvis=0;
  for ( list<CElempunto*>::iterator It=pMap->bbdd.begin();
        It != pMap->bbdd.end(); It++ )
    {
      if ((*It)->state!=st_empty){
        sprintf(strID,"%d",(*It)->ID);
        if((*It)->state==3)
          {
            cvPutText (framecopy,strID,(*It)->pto, &font, cvScalar(0,255,0));
          }else if((*It)->state==4)
          {
            cvPutText (framecopy,strID,(*It)->pto, &font, cvScalar(255,0,0));
          }else
          {
            cvPutText (framecopy,strID,(*It)->pto, &font, cvScalar(0,0,255));
          }
        if ((*It)->projectionValid)
          cvPutText (framecopy,strID,cvPoint((int)(*It)->projx,(int)(*It)->projy), &font, cvScalar(0,255,255));
      }
    }

}
void CDataOut::R_Out()
{
  const int landmarkCount = countLandmarkStates(pMap);
  cv::Mat covariance = cv::cvarrToMat(pKalman->pKalman->error_cov_post);
  const int landmarkOffset = landmarkCovarianceOffset(covariance,pKalman,landmarkCount);
  int mapIndex=0;
  int stateIndex=0;
  RFile<<"library(rgl) "<<endl;
  RFile<<"rgl.clear(\"all\")"<<endl;
  RFile<<"rgl.bg(sphere = TRUE, color = c(\"black\", \"green\"), lit = FALSE, size=2, alpha=0.2, back = \"lines\")"<<endl;
  RFile<<"rgl.light()"<<endl;
  RFile<<"rgl.bbox()"<<endl;
  CvMat *temp2,*temp3;
  temp2=cvCreateMat(3,6,CV_32FC1);
  temp3=cvCreateMat(3,3,CV_32FC1);
  CvMat *temp,*jtemp;
  temp=cvCreateMatHeader(6,6,CV_32FC1);
  jtemp=cvCreateMat(3,6,CV_32FC1);
  for ( list<CElempunto*>::iterator It=pMap->bbdd.begin();
        It != pMap->bbdd.end(); It++ )
    {
      if(hasLandmarkState(*It))
        {
          if (!std::isfinite((*It)->rho) || (*It)->rho == 0)
            CV_Error(cv::Error::StsBadArg, "Invalid inverse depth in covariance projection");
          float s_th=sin((*It)->theta);
          float c_th=cos((*It)->theta);
          float s_ph=sin((*It)->phi);
          float c_ph=cos((*It)->phi);

          const float dx=c_th*s_ph;
          const float dy=-s_th;
          const float dz=c_th*c_ph;
          const float xreal=(*It)->wx +dx/(*It)->rho;
          const float yreal=(*It)->wy +dy/(*It)->rho;
          const float zreal=(*It)->wz +dz/(*It)->rho;


          cvZero(jtemp);
          cvmSet(jtemp,0,0,1);
          cvmSet(jtemp,1,1,1);
          cvmSet(jtemp,2,2,1);

          cvmSet(jtemp,0,3,(-s_th*s_ph)/(*It)->rho);
          cvmSet(jtemp,1,3,(-c_th     )/(*It)->rho);
          cvmSet(jtemp,2,3,(-s_th*c_ph)/(*It)->rho);

          cvmSet(jtemp,0,4,(c_th*c_ph)/(*It)->rho);
          cvmSet(jtemp,1,4,(0    )/(*It)->rho);
          cvmSet(jtemp,2,4,(-c_th*s_ph)/(*It)->rho);

          cvmSet(jtemp,0,5,(-c_th*s_ph)/((*It)->rho*(*It)->rho));
          cvmSet(jtemp,1,5,(s_th     )/((*It)->rho*(*It)->rho));
          cvmSet(jtemp,2,5,(-c_th*c_ph)/((*It)->rho*(*It)->rho));

          const int block = landmarkOffset + stateIndex*CKalman::fdims;
          if (block+CKalman::fdims > covariance.rows)
            CV_Error(cv::Error::StsBadSize, "Landmark covariance block is out of bounds");
          cvGetSubRect(pKalman->pKalman->error_cov_post,temp,
                       cvRect(block,block,CKalman::fdims,CKalman::fdims));
          cvMatMul(jtemp,temp,temp2);
          cvGEMM(temp2,jtemp,1,NULL,0,temp3,CV_GEMM_B_T);

          RFile<<"p"<<mapIndex<< " <- matrix(c(" ;
          for (int i=0; i<2 ; i++)
            for (int j=0; j<3;j++)
              RFile<<cvmGet(temp3,i,j)<<",";
          RFile<<cvmGet(temp3,2,0)<<",";
          RFile<<cvmGet(temp3,2,1)<<",";
          RFile<<cvmGet(temp3,2,2);
          RFile<<"),3,3)"<<endl;
          RFile<<"pos <- c("<<xreal<<", ";
          RFile<<yreal<<", ";
          RFile<<zreal<<")"<<endl;
          RFile<<"try(plot3d( ellipse3d(p"<<mapIndex<<",centre=";
          RFile<<"pos), col=\"blue\", alpha=0.5, add = TRUE) )"<<endl;
          ++stateIndex;
        }
      ++mapIndex;
    }
  RFile<<"p"<<mapIndex<< " <- matrix(c(" ;
  for (int i=0; i<2 ; i++)
    for (int j=0; j<3;j++)
      {
        RFile<<cvmGet(pKalman->pKalman->error_cov_post,2*i,2*j)<<",";
      }
   RFile<<cvmGet(pKalman->pKalman->error_cov_post,4,0)<<",";
   RFile<<cvmGet(pKalman->pKalman->error_cov_post,4,2)<<",";
   RFile<<cvmGet(pKalman->pKalman->error_cov_post,4,4);
   RFile<<"),3,3)"<<endl;
   RFile<<"pos <- c("<< cvmGet(pDataCam->translation,0,0)<<", ";
   RFile<< cvmGet(pDataCam->translation,1,0)<<", ";
   RFile<< cvmGet(pDataCam->translation,2,0)<<") "<<endl;
   RFile<<"plot3d( ellipse3d(p"<<mapIndex<<",centre=";
   RFile<<"pos), col=\"red\", alpha=0.5, add = TRUE) "<<endl;
   RFile<<"rgl.viewpoint(45,30)"<<endl;
   RFile<<"rgl.snapshot(\""<<OutputPath("out"+std::to_string(iter)+".png")<<"\")"<<endl;
   //RFile.close();

   cvReleaseMat(&temp);
   cvReleaseMat(&temp2);
   cvReleaseMat(&temp3);
   cvReleaseMat(&jtemp);

}
void CDataOut::Particle(IplImage *framecopy)
{
    char ndisp[100];
  CvMat* vect2=cvCreateMat(1,6,CV_32FC1);
  CvMat* m = cvCreateMat(3,1,CV_32FC1);

    sprintf(ndisp,"disp%d.txt",iter++);
    DispFile.open(OutputPath(ndisp).c_str());
    int s;
    CvScalar c[pMap->bbdd.size()];
    for (int j =0; j<pMap->bbdd.size();j++)
    {
        c[j]=cvScalar(rand()*255.0/RAND_MAX,rand()*255.0/RAND_MAX,rand()*255.0/RAND_MAX);
    }
    for (int p=0; p<pParticleFilter->num_particles;p++)
    {
        int i=0;
        s=12;
        for ( list<CElempunto*>::iterator It=pMap->bbdd.begin();
            It != pMap->bbdd.end(); It++ )
        {

          if (framecopy != NULL){
                /*  cvCircle (framecopy,cvPoint(pParticleFilter->pred_measure[i][p],
                                                pParticleFilter->pred_measure[i+1][p]),
                            1,c[i/2],1 );*/
                   cvCircle (framecopy,cvPoint(pParticleFilter->pred_measure[i][p],
                                                pParticleFilter->pred_measure[i+1][p]),
                            1,cvScalar(0,0,pParticleFilter->weights[p]*10001.0),1 );
          }
          i+=2;
          cvmSet(m,0,0,cos(pParticleFilter->particles[s+3][p])*sin(pParticleFilter->particles[s+4][p]));
          cvmSet(m,1,0,-sin(pParticleFilter->particles[s+3][p]));
          cvmSet(m,2,0,cos(pParticleFilter->particles[s+3][p])*cos(pParticleFilter->particles[s+4][p]));
          cvNormalize( m, m);
          cvmSet(vect2,0,0,((pParticleFilter->particles[s][p])+cvmGet(m,0,0)/(pParticleFilter->particles[s+5][p])));
          cvmSet(vect2,0,1,((pParticleFilter->particles[s+1][p])+cvmGet(m,1,0)/(pParticleFilter->particles[s+5][p])));
          cvmSet(vect2,0,2,((pParticleFilter->particles[s+2][p])+cvmGet(m,2,0)/(pParticleFilter->particles[s+5][p])));
          s+=6;
          DispFile<<cvmGet(vect2,0,0)<<" ";
          DispFile<<cvmGet(vect2,0,1)<<" ";
          DispFile<<cvmGet(vect2,0,2)<<" ";
          DispFile<< s/6<<endl;

        }
          DispFile<<pParticleFilter->particles[0][p]<<" ";
          DispFile<<pParticleFilter->particles[2][p]<<" ";
          DispFile<<pParticleFilter->particles[4][p]<<" ";
          DispFile<<"0";
          DispFile<<endl;
    }
    cvReleaseMat(&m);
    cvReleaseMat(&vect2);
    DispFile.close();

}
void CDataOut::Disp_out(IplImage *framecopy)
{
  char ndisp[100];
  sprintf(ndisp,"disp%d.txt",iter++);
  DispFile.open(OutputPath(ndisp).c_str());
  const int landmarkCount = countLandmarkStates(pMap);
  cv::Mat covariance = cv::cvarrToMat(pKalman->pKalman->error_cov_post);
  const int landmarkOffset = landmarkCovarianceOffset(covariance,pKalman,landmarkCount);
  int mapIndex=0;
  int stateIndex=0;
  cv::Mat normal(CKalman::fdims,1,CV_64F);
  CvMat* vect2=cvCreateMat(1,6,CV_32FC1);
  CvMat* proj = cvCreateMat(4,2,CV_32FC1);

  for ( list<CElempunto*>::iterator It=pMap->bbdd.begin();
            It != pMap->bbdd.end(); It++ )
    {
      if(hasLandmarkState(*It))
          {
            const int block = landmarkOffset + stateIndex*CKalman::fdims;
            if (block+CKalman::fdims > covariance.rows)
              CV_Error(cv::Error::StsBadSize, "Landmark covariance block is out of bounds");
            const cv::Mat factor = covarianceSquareRoot(
                covariance(cv::Rect(block,block,CKalman::fdims,CKalman::fdims)));
            for (int part=0; part<40; ++part) {
              cv::randn(normal,cv::Scalar::all(0),cv::Scalar::all(1));
              const cv::Mat perturbation = factor*normal;
              const double theta=(*It)->theta+perturbation.at<double>(3);
              const double phi=(*It)->phi+perturbation.at<double>(4);
              const double rho=(*It)->rho+perturbation.at<double>(5);
              if (!std::isfinite(rho) || rho <= 0)
                continue;

              const double dx=std::cos(theta)*std::sin(phi);
              const double dy=-std::sin(theta);
              const double dz=std::cos(theta)*std::cos(phi);
              const double x=(*It)->wx+perturbation.at<double>(0)+dx/rho;
              const double y=(*It)->wy+perturbation.at<double>(1)+dy/rho;
              const double z=(*It)->wz+perturbation.at<double>(2)+dz/rho;
              if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
                continue;

              DispFile<<x<<" "<<y<<" "<<z<<" "<<mapIndex<<endl;
              cvmSet(vect2,0,0,(*It)->wx+perturbation.at<double>(0));
              cvmSet(vect2,0,1,(*It)->wy+perturbation.at<double>(1));
              cvmSet(vect2,0,2,(*It)->wz+perturbation.at<double>(2));
              cvmSet(vect2,0,3,theta);
              cvmSet(vect2,0,4,phi);
              cvmSet(vect2,0,5,rho);
              pModelCam->cvProject_1_pto(vect2,proj,NULL,NULL,NULL);
              if (framecopy != NULL) {
                const double px=cvmGet(proj,0,0), py=cvmGet(proj,0,1);
                if (std::isfinite(px) && std::isfinite(py) &&
                    px >= 0 && py >= 0 &&
                    px < framecopy->width && py < framecopy->height)
                  cvCircle(framecopy,cvPoint(cvRound(px),cvRound(py)),1,
                           cvScalar(0,0,255),1);
              }
            }
            ++stateIndex;
          }
      ++mapIndex;
    }
    cvReleaseMat(&vect2);
    cvReleaseMat(&proj);
    DispFile.close();
}
void CDataOut::Cam()
{
  CamFile<< cvmGet(pDataCam->translation,0,0)<<" ";
  CamFile<< cvmGet(pDataCam->translation,1,0)<<" ";
  CamFile<< cvmGet(pDataCam->translation,2,0)<<" ";
  CamFile<<"65000 ";
  CamFile<<"65000 ";
  CamFile<<endl;
}
void CDataOut::Feat()
{

  CvMat *m;
  m=cvCreateMat(3,1,CV_32FC1);

  for   (list<CElempunto*>::iterator It=pMap->bbdd.begin();It != pMap->bbdd.end();It++)
    {

      cvmSet(m,0,0,cos((*It)->theta)*sin((*It)->phi));
      cvmSet(m,1,0,-sin((*It)->theta));
      cvmSet(m,2,0,cos((*It)->theta)*cos((*It)->phi));
      cvNormalize( m, m);
      FeatFile<<(*It)->wx +cvmGet(m,0,0)/(*It)->rho<<" ";
      FeatFile<<(*It)->wy +cvmGet(m,1,0)/(*It)->rho<<" ";
      FeatFile<<(*It)->wz +cvmGet(m,2,0)/(*It)->rho<<" ";
      FeatFile<<(*It)->ID<<" ";
      FeatFile<<(*It)->count;
      FeatFile<<endl;
    }
  cvReleaseMat(&m);

}
void CDataOut::Frame()
{
  char nombre[100];
  sprintf(nombre,"frame%.2d.txt",iter);
  FrameFile.open(OutputPath(nombre).c_str());
    for ( list<CElempunto*>::iterator It=pMap->bbdd.begin();
        It != pMap->bbdd.end(); It++ )
    {
      if ((*It)->state==st_inited){
        FrameFile<<(*It)->ID<<" "<< (*It)->pto.x<<" "<<(*It)->pto.y<<" "<<(*It)->state<<endl;
      }
    }
  FrameFile.close();
}
void CDataOut::setMap(CMap *p)
{
  pMap=p;
}
void CDataOut::setDataCam(CDataCam *p)
{
  pDataCam=p;
}
void CDataOut::setModelCam(CModelCam *p)
{
  pModelCam=p;
}

void CDataOut::setTracker(CTracker *p)
{
  pTracker=p;
}
void CDataOut::setKalman(CKalman *p)
{
  pKalman=p;
}
void CDataOut::setParticle(CParticleFilter *p){
  pParticleFilter = p;
}

float CDataOut::randomVector(float max,float min)
{
  return min + (max-min)*rand()/(RAND_MAX+1.0);
}

}
