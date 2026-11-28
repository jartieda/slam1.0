#include "../src/kalman.h"
#include "../src/freecam.h"
#include "../src/tracker_harris.h"
#include "../src/tracker_surf.h"
#include "../src/dataout.h"
#include "../src/updater.h"
#include <cmath>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <unistd.h>
#include <vector>

namespace {
void require_close(double actual, double expected, double tolerance)
{
    if (std::abs(actual - expected) > tolerance || !std::isfinite(actual)) {
        std::cerr << "Expected " << expected << ", got " << actual << '\n';
        std::exit(1);
    }
}

cv::Vec2d landmark_angles(const cv::Vec3d &r, const cv::Mat &calibration,
                          double x, double y)
{
    cv::Mat rotation;
    cv::Rodrigues(r, rotation);
    cv::Mat pixel = (cv::Mat_<double>(3,1) << x, y, 1);
    cv::Mat ray = rotation.t() * calibration.inv() * pixel;
    double a = ray.at<double>(0), b = ray.at<double>(1), c = ray.at<double>(2);
    return cv::Vec2d(std::atan2(-b, std::sqrt(a*a+c*c)), std::atan2(a,c));
}

class ReplacementTracker : public SLAM::CTracker {
public:
    void Match(IplImage *) {}
    int getFeatDim() { return 1; }
    void Descriptor(IplImage *, CvPoint *, int, int *) {}
    int Init(IplImage *, int **keys, CvMat **points)
    {
        *keys = new int[4];
        *points = cvCreateMat(4, 4, CV_32FC1);
        for (int i=0; i<4; ++i) {
            (*keys)[i] = i*50;
            cvmSet(*points,i,0,100+i*100);
            cvmSet(*points,i,1,100);
            cvmSet(*points,i,2,10);
            cvmSet(*points,i,3,0);
        }
        return 4;
    }
};

class QuadrantTracker : public SLAM::CTracker {
public:
    std::vector<cv::Vec3i> candidates;
    int calls = 0;
    void Match(IplImage *) {}
    int getFeatDim() { return 1; }
    void Descriptor(IplImage *, CvPoint *, int, int *) {}
    int Init(IplImage *, int **keys, CvMat **points)
    {
        ++calls;
        int count = static_cast<int>(candidates.size());
        *keys = count ? new int[count] : 0;
        *points = count ? cvCreateMat(count, 4, CV_32FC1) : 0;
        for (int i=0; i<count; ++i) {
            (*keys)[i] = i*30;
            for (int j=0; j<3; ++j)
                cvmSet(*points, i, j, candidates[i][j]);
            cvmSet(*points, i, 3, 0);
        }
        return count;
    }
};
}

int main()
{
    char temporaryDirectory[] = "/tmp/slam-output-XXXXXX";
    if (!mkdtemp(temporaryDirectory)) {
        std::cerr << "Cannot create output test directory\n";
        return 1;
    }
    std::string temporary(temporaryDirectory);
    std::string outputPath = temporary + "/results";
    {
        SLAM::CDataOut output;
        output.InitOutput(outputPath);
        SLAM::CMap map;
        unsigned char key[] = {0};
        for (int i=0; i<2; ++i) {
            map.add_key(cvPoint(100+i, 200+i), key, 1);
            map.bbdd.back()->state = SLAM::st_inited;
        }
        output.setMap(&map);
        output.iter = 1;
        output.Frame();
        output.iter = 2;
        output.Frame();
        for (int i=1; i<=2; ++i) {
            std::ifstream frame(outputPath + "/frame0" + std::to_string(i) + ".txt");
            std::string line;
            int lines = 0;
            while (std::getline(frame, line)) ++lines;
            if (lines != 2) {
                std::cerr << "Frame output should contain both points on each iteration\n";
                return 1;
            }
        }
    }
    std::string blockedPath = temporary + "/blocked";
    { std::ofstream blocked(blockedPath.c_str()); blocked << "not a directory"; }
    bool rejected = false;
    try {
        SLAM::CDataOut output;
        output.InitOutput(blockedPath);
    } catch (const cv::Exception &) {
        rejected = true;
    }
    if (!rejected) {
        std::cerr << "A file must not be accepted as an output directory\n";
        return 1;
    }
    const char *files[] = {"feat.txt", "plot.r", "cam.txt", "frame01.txt", "frame02.txt"};
    for (const char *file : files) {
        if (std::remove((outputPath + "/" + file).c_str()) != 0) {
            std::cerr << "Cannot remove output test file\n";
            return 1;
        }
    }
    if (rmdir(outputPath.c_str()) != 0 || std::remove(blockedPath.c_str()) != 0 ||
        rmdir(temporary.c_str()) != 0) {
        std::cerr << "Cannot remove output test directories\n";
        return 1;
    }

    SLAM::CDataCam camera;
    camera.frame_width = 640;
    camera.frame_height = 480;
    ReplacementTracker replacementTracker;
    SLAM::CMap replacementMap;
    unsigned char replacementKey[] = {0};
    replacementMap.add_key(cvPoint(100,100), replacementKey, 1);
    replacementMap.bbdd.front()->state = SLAM::st_no_view;
    replacementMap.visible = 0;
    SLAM::CUpdater updater;
    updater.setMap(&replacementMap);
    updater.setDataCam(&camera);
    updater.setTracker(&replacementTracker);
    if (updater.busca_posibles_para_anadir(0, 0, 2) != 2 ||
        replacementMap.bbdd.size() != 3 ||
        replacementMap.bbdd.back()->pto.x != 200) {
        std::cerr << "Replacement must respect capacity and ignore stale invisible positions\n";
        return 1;
    }

    QuadrantTracker quadrantTracker;
    quadrantTracker.candidates = {
        cv::Vec3i(200, 150, 10), cv::Vec3i(400, 100, 1),
        cv::Vec3i(400, 100, 10), cv::Vec3i(100, 300, 10),
        cv::Vec3i(400, 300, 10), cv::Vec3i(500, 300, 10)
    };
    SLAM::CMap quadrantMap;
    for (int i=0; i<30; ++i) {
        quadrantMap.add_key(cvPoint(40+i*5, 50), replacementKey, 1);
        quadrantMap.bbdd.back()->state = SLAM::st_inited;
    }
    quadrantMap.add_key(cvPoint(400,100), replacementKey, 1);
    quadrantMap.bbdd.back()->state = SLAM::st_no_view;
    --quadrantMap.visible;
    SLAM::CUpdater quadrantUpdater;
    quadrantUpdater.setMap(&quadrantMap);
    quadrantUpdater.setDataCam(&camera);
    quadrantUpdater.setTracker(&quadrantTracker);
    if (quadrantUpdater.Add(0, 0) != 3 || quadrantMap.visible != 33) {
        std::cerr << "Empty quadrants should be filled even at the global limit\n";
        return 1;
    }
    int calls = quadrantTracker.calls;
    if (quadrantUpdater.Add(0, 0) != 0 || quadrantTracker.calls != calls) {
        std::cerr << "Pending points should prevent repeated quadrant additions\n";
        return 1;
    }

    SLAM::CMap priorityMap;
    QuadrantTracker priorityTracker;
    priorityTracker.candidates = {
        cv::Vec3i(100,100,10), cv::Vec3i(200,100,10),
        cv::Vec3i(320,100,10), cv::Vec3i(100,240,10),
        cv::Vec3i(320,240,10)
    };
    SLAM::CUpdater priorityUpdater;
    priorityUpdater.setMap(&priorityMap);
    priorityUpdater.setDataCam(&camera);
    priorityUpdater.setTracker(&priorityTracker);
    priorityUpdater.num_feat_max = 4;
    if (priorityUpdater.Add(0, 0) != 4 || priorityMap.visible != 4) {
        std::cerr << "Quadrants should be prioritized before ordinary replenishment\n";
        return 1;
    }
    bool quadrants[4] = {};
    for (std::list<SLAM::CElempunto*>::iterator it=priorityMap.bbdd.begin();
         it!=priorityMap.bbdd.end(); ++it)
        quadrants[((*it)->pto.x>=320 ? 1 : 0) + ((*it)->pto.y>=240 ? 2 : 0)] = true;
    if (!quadrants[0] || !quadrants[1] || !quadrants[2] || !quadrants[3]) {
        std::cerr << "Expected one point in each quadrant, including midpoint boundaries\n";
        return 1;
    }

    SLAM::CMap unavailableMap;
    QuadrantTracker unavailableTracker;
    unavailableTracker.candidates = {cv::Vec3i(400,100,1), cv::Vec3i(100,100,10)};
    for (int i=0; i<8; ++i) {
        unavailableMap.add_key(cvPoint(40+i*5,50), replacementKey, 1);
        unavailableMap.bbdd.back()->state = SLAM::st_inited;
    }
    SLAM::CUpdater unavailableUpdater;
    unavailableUpdater.setMap(&unavailableMap);
    unavailableUpdater.setDataCam(&camera);
    unavailableUpdater.setTracker(&unavailableTracker);
    if (unavailableUpdater.Add(0, 0) != 0 || unavailableTracker.calls != 2 ||
        unavailableMap.visible != 8) {
        std::cerr << "Unavailable or low-quality candidates must not fill a quadrant\n";
        return 1;
    }

    SLAM::CMap refillMap;
    for (int i=0; i<4; ++i) {
        refillMap.add_key(cvPoint(50+(i%2)*320,50+(i/2)*240), replacementKey, 1);
        refillMap.bbdd.back()->state = SLAM::st_inited;
    }
    QuadrantTracker refillTracker;
    refillTracker.candidates = {
        cv::Vec3i(200,100,10), cv::Vec3i(200,180,10), cv::Vec3i(500,100,10)
    };
    SLAM::CUpdater refillUpdater;
    refillUpdater.setMap(&refillMap);
    refillUpdater.setDataCam(&camera);
    refillUpdater.setTracker(&refillTracker);
    refillUpdater.num_feat_max = 6;
    if (refillUpdater.Add(0, 0) != 2 || refillMap.visible != 6) {
        std::cerr << "Ordinary replenishment must still respect the global limit\n";
        return 1;
    }

    SLAM::CMap cappedMap;
    for (int i=0; i<8; ++i) {
        cappedMap.add_key(cvPoint(40+i*5,50), replacementKey, 1);
        cappedMap.bbdd.back()->state = SLAM::st_inited;
    }
    SLAM::CUpdater cappedUpdater;
    cappedUpdater.setMap(&cappedMap);
    cappedUpdater.setDataCam(&camera);
    cappedUpdater.setTracker(&priorityTracker);
    cappedUpdater.num_feat_max = 4;
    calls = priorityTracker.calls;
    if (cappedUpdater.Add(0, 0) != 0 || cappedMap.visible != 8 ||
        priorityTracker.calls != calls) {
        std::cerr << "Quadrant replenishment must respect the bounded excess\n";
        return 1;
    }
    float rotation[] = {0.1f, -0.2f, 0.05f};
    CvMat rotation_mat = cvMat(3, 1, CV_32F, rotation);
    camera.SetRotation(&rotation_mat);

    cv::Mat expected_rotation;
    cv::Rodrigues(cv::cvarrToMat(&rotation_mat), expected_rotation);
    require_close(cv::norm(cv::cvarrToMat(camera.rotMat), expected_rotation), 0, 1e-6);

    float points[] = {1, 2, 8, 2, 1, 9, -1, 1, 7, 0, -2, 6};
    float translation[] = {0.3f, -0.2f, 0.4f};
    float calibration[] = {500, 0, 320, 0, 510, 240, 0, 0, 1};
    float distortion[] = {0.01f, -0.005f, 0.001f, -0.002f};
    float projected[8] = {};
    float dr[24] = {}, dt[24] = {}, df[16] = {}, dc[16] = {};
    float dk[32] = {}, dw[96] = {};
    CvMat obj = cvMat(4, 3, CV_32F, points);
    CvMat trans = cvMat(3, 1, CV_32F, translation);
    CvMat intrinsics = cvMat(3, 3, CV_32F, calibration);
    CvMat dist = cvMat(4, 1, CV_32F, distortion);
    CvMat image = cvMat(4, 2, CV_32F, projected);
    CvMat d_rotation = cvMat(8, 3, CV_32F, dr);
    CvMat d_translation = cvMat(8, 3, CV_32F, dt);
    CvMat d_focal = cvMat(8, 2, CV_32F, df);
    CvMat d_center = cvMat(8, 2, CV_32F, dc);
    CvMat d_distortion = cvMat(8, 4, CV_32F, dk);
    CvMat d_world = cvMat(8, 12, CV_32F, dw);
    SLAM::CModelCam model;
    model.cvProjectPoints3(&obj, &rotation_mat, &trans, &intrinsics, &dist,
                           &image, &d_rotation, &d_translation, &d_focal,
                           &d_center, &d_distortion, &d_world);

    cv::Mat cv_translation = -expected_rotation * cv::cvarrToMat(&trans);
    std::vector<cv::Point2f> expected;
    cv::projectPoints(cv::cvarrToMat(&obj).reshape(3), cv::cvarrToMat(&rotation_mat),
                      cv_translation, cv::cvarrToMat(&intrinsics),
                      cv::cvarrToMat(&dist), expected);
    for (int i = 0; i < 4; ++i) {
        require_close(projected[2*i], expected[i].x, 1e-3);
        require_close(projected[2*i+1], expected[i].y, 1e-3);
    }
    for (float &coefficient : distortion)
        coefficient = 0;
    model.cvProjectPoints3(&obj, &rotation_mat, &trans, &intrinsics, &dist,
                           &image, &d_rotation, &d_translation, &d_focal,
                           &d_center, &d_distortion, &d_world);
    for (int axis = 0; axis < 3; ++axis) {
        float saved = rotation[axis];
        float plus[8], minus[8];
        CvMat image_plus = cvMat(4, 2, CV_32F, plus);
        CvMat image_minus = cvMat(4, 2, CV_32F, minus);
        rotation[axis] = saved + 0.001f;
        model.cvProjectPoints3(&obj, &rotation_mat, &trans, &intrinsics, &dist,
                               &image_plus, 0, 0, 0, 0, 0, 0);
        rotation[axis] = saved - 0.001f;
        model.cvProjectPoints3(&obj, &rotation_mat, &trans, &intrinsics, &dist,
                               &image_minus, 0, 0, 0, 0, 0, 0);
        rotation[axis] = saved;
        for (int component = 0; component < 2; ++component)
            require_close(dr[component * 3 + axis],
                          (plus[component] - minus[component]) / 0.002, 0.05);
    }

    SLAM::CTracker_harris tracker;
    IplImage *blank = cvCreateImage(cvSize(100, 100), IPL_DEPTH_8U, 3);
    cvSetZero(blank);
    int *keys = 0;
    CvMat *features = 0;
    if (tracker.Init(blank, &keys, &features) != 0 || keys || features) {
        std::cerr << "A blank image should not produce Harris features\n";
        return 1;
    }
    cvRectangle(blank, cvPoint(20, 20), cvPoint(70, 70), cvScalar(255, 255, 255), -1);
    int count = tracker.Init(blank, &keys, &features);
    if (count <= 0 || !keys || !features || features->rows != count) {
        std::cerr << "Expected Harris features for a contrasting rectangle\n";
        return 1;
    }
    delete[] keys;
    cvReleaseMat(&features);
    cvReleaseImage(&blank);

    cv::Mat texture(220, 220, CV_8UC3);
    cv::RNG rng(42);
    rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
    IplImage textureHeader = cvIplImage(texture);
    count = tracker.Init(&textureHeader, &keys, &features);
    int selected = -1;
    for (int i=0; i<count; ++i) {
        double x = cvmGet(features,i,0), y = cvmGet(features,i,1);
        if (x >= 55 && x < 165 && y >= 55 && y < 165) {
            selected = i;
            break;
        }
    }
    if (selected < 0) {
        std::cerr << "No interior Harris feature found\n";
        return 1;
    }
    unsigned char descriptor[100];
    for (int i=0; i<100; ++i)
        descriptor[i] = static_cast<unsigned char>(keys[selected*100+i]);
    CvPoint original = cvPoint(cvmGet(features,selected,0), cvmGet(features,selected,1));
    SLAM::CMap trackedMap;
    trackedMap.add_key(original, descriptor, 100);
    trackedMap.bbdd.front()->state = SLAM::st_no_view;
    trackedMap.visible = 0;
    tracker.setMap(&trackedMap);
    tracker.Match(&textureHeader);
    SLAM::CElempunto *tracked = trackedMap.bbdd.front();
    if (tracked->state != SLAM::st_inited || trackedMap.visible != 1 ||
        std::abs(tracked->pto.x-original.x) > 1 || std::abs(tracked->pto.y-original.y) > 1) {
        std::cerr << "Harris template did not match its original image\n";
        return 1;
    }
    delete[] keys;
    cvReleaseMat(&features);

    SLAM::CSurf surf;
    cv::Mat source = (cv::Mat_<unsigned char>(3,4) << 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12);
    cv::Mat integral(4, 5, CV_32S);
    IplImage sourceHeader = cvIplImage(source);
    IplImage integralHeader = cvIplImage(integral);
    cvIntegral(&sourceHeader, &integralHeader);
    require_close(surf.block(1, 1, 2, 2, &integralHeader), 34, 0);

    if (!std::getenv("DISPLAY") && !std::getenv("QT_QPA_PLATFORM"))
        setenv("QT_QPA_PLATFORM", "offscreen", 1);
    SLAM::CTracker_surf surfTracker;
    cv::Mat surfBlank = cv::Mat::zeros(220, 220, CV_8UC3);
    IplImage surfBlankHeader = cvIplImage(surfBlank);
    cv::Mat flat = cv::Mat::zeros(220, 220, CV_8UC1);
    IplImage flatHeader = cvIplImage(flat);
    surf.img = &flatHeader;
    int *emptyDescriptor = surf.descriptor(110, 110, 1, 0);
    if (emptyDescriptor) {
        delete[] emptyDescriptor;
        std::cerr << "A flat patch should not produce a SURF descriptor\n";
        return 1;
    }
    if (surfTracker.Init(&surfBlankHeader, &keys, &features) != 0 || keys || features) {
        std::cerr << "A blank image should not produce SURF features\n";
        return 1;
    }
    count = surfTracker.Init(&textureHeader, &keys, &features);
    if (count <= 0 || !keys || !features || features->rows != count) {
        std::cerr << "Expected valid SURF features for textured image\n";
        return 1;
    }
    for (int i=0; i<count; ++i) {
        if (cvmGet(features,i,0) <= 55 || cvmGet(features,i,0) >= 165 ||
            cvmGet(features,i,1) <= 55 || cvmGet(features,i,1) >= 165 ||
            cvmGet(features,i,2) < 1 || cvmGet(features,i,2) > 6) {
            std::cerr << "SURF returned an invalid feature\n";
            return 1;
        }
    }
    unsigned char surfDescriptor[64];
    for (int i=0; i<64; ++i)
        surfDescriptor[i] = static_cast<unsigned char>(keys[i]);
    CvPoint surfPoint = cvPoint(cvmGet(features,0,0), cvmGet(features,0,1));
    SLAM::CMap surfMap;
    surfMap.add_key(surfPoint, surfDescriptor, 64);
    SLAM::CElempunto *surfPointState = surfMap.bbdd.back();
    surfPointState->state = SLAM::st_inited;
    surfPointState->projx = surfPoint.x;
    surfPointState->projy = surfPoint.y;
    surfPointState->projectionValid = true;
    surfMap.add_key(surfPoint, surfDescriptor, 64);
    SLAM::CElempunto *alreadyLost = surfMap.bbdd.back();
    alreadyLost->state = SLAM::st_no_view;
    alreadyLost->projx = alreadyLost->projy = 0;
    alreadyLost->projectionValid = true;
    surfMap.add_key(surfPoint, surfDescriptor, 64);
    SLAM::CElempunto *pending = surfMap.bbdd.back();
    surfMap.visible = 2;
    surfTracker.setMap(&surfMap);
    surfTracker.Match(&surfBlankHeader);
    if (surfMap.visible != 1 || surfPointState->state != SLAM::st_no_view ||
        alreadyLost->state != SLAM::st_no_view || pending->state != SLAM::st_empty) {
        std::cerr << "SURF mishandled visibility without matching features\n";
        return 1;
    }
    surfTracker.Match(&textureHeader);
    if (surfMap.visible != 2 || surfPointState->state != SLAM::st_inited ||
        std::abs(surfPointState->pto.x-surfPoint.x) > 1 ||
        std::abs(surfPointState->pto.y-surfPoint.y) > 1) {
        std::cerr << "SURF did not recover its original feature\n";
        return 1;
    }
    surfPointState->projectionValid = false;
    surfTracker.Match(&textureHeader);
    if (surfMap.visible != 1 || surfPointState->state != SLAM::st_no_view) {
        std::cerr << "SURF matched a landmark with an invalid projection\n";
        return 1;
    }
    surfPointState->projectionValid = true;
    surfTracker.Match(&textureHeader);
    if (surfMap.visible != 2 || surfPointState->state != SLAM::st_inited) {
        std::cerr << "SURF did not recover a landmark with a valid projection\n";
        return 1;
    }
    delete[] keys;
    cvReleaseMat(&features);

    SLAM::CKalman kalman;
    kalman.SetKalman(12, 2, 0);
    cvmSet(kalman.pKalman->state_post, 0, 0, 42);
    kalman.SetKalman(18, 4, 0);
    require_close(cvmGet(kalman.pKalman->state_post, 0, 0), 42, 0);
    kalman.SetKalman(12, 0, 0);
    require_close(cvmGet(kalman.pKalman->state_post, 0, 0), 42, 0);

    cvCopy(&intrinsics, camera.calibration);
    camera.SetRotation(&rotation_mat);
    kalman.setDataCam(&camera);
    kalman.SetKalman(18, 0, 0);
    cvSetIdentity(kalman.pKalman->error_cov_post);
    kalman.NewPointCov(12, 420, 290);
    cv::Mat calibration64;
    cv::cvarrToMat(camera.calibration).convertTo(calibration64, CV_64F);
    cv::Vec3d r(rotation[0],rotation[1],rotation[2]);
    for (int i=0; i<3; ++i) {
        cv::Vec3d plus = r, minus = r;
        plus[i] += 1e-5;
        minus[i] -= 1e-5;
        cv::Vec2d numerical = (landmark_angles(plus,calibration64,420,290)
                            - landmark_angles(minus,calibration64,420,290)) * (1.0/2e-5);
        require_close(cvmGet(kalman.pKalman->error_cov_post,6+2*i,15), numerical[0], 1e-5);
        require_close(cvmGet(kalman.pKalman->error_cov_post,6+2*i,16), numerical[1], 1e-5);
    }
    cvSetZero(kalman.pKalman->error_cov_post);
    kalman.NewPointCov(12, 420, 290);
    cv::Vec2d dx = (landmark_angles(r,calibration64,420.01,290)
                  - landmark_angles(r,calibration64,419.99,290)) * 50;
    cv::Vec2d dy = (landmark_angles(r,calibration64,420,290.01)
                  - landmark_angles(r,calibration64,420,289.99)) * 50;
    require_close(cvmGet(kalman.pKalman->error_cov_post,15,15),
                  4*(dx[0]*dx[0]+dy[0]*dy[0]), 1e-9);
    require_close(cvmGet(kalman.pKalman->error_cov_post,16,16),
                  4*(dx[1]*dx[1]+dy[1]*dy[1]), 1e-9);
    require_close(cvmGet(kalman.pKalman->error_cov_post,17,17), 0.3, 1e-6);

    SLAM::CMap pendingMap;
    pendingMap.add_key(cvPoint(320,240), descriptor, 100);
    pendingMap.bbdd.front()->theta = pendingMap.bbdd.front()->phi = 0;
    pendingMap.bbdd.front()->rho = 0;
    pendingMap.bbdd.front()->projx = 123;
    model.setMap(&pendingMap);
    model.setDataCam(&camera);
    model.ProjectPoints();
    require_close(pendingMap.bbdd.front()->projx, 123, 0);

    SLAM::CMap gateMap;
    for (int i=0; i<3; ++i) {
        const int observedX = i == 0 ? 323 : (i == 2 ? 324 : 320);
        gateMap.add_key(cvPoint(observedX,240), descriptor, 100);
        SLAM::CElempunto *point = gateMap.bbdd.back();
        point->state = i == 1 ? SLAM::st_no_view : SLAM::st_inited;
        point->theta = point->phi = 0;
        point->rho = 1;
        point->wx = point->wy = point->wz = 0;
    }
    gateMap.visible = 2;
    cvSetZero(&rotation_mat);
    camera.SetRotation(&rotation_mat);
    cvSetZero(camera.translation);
    cvSetZero(camera.distortion);
    model.setMap(&gateMap);
    model.setDataCam(&camera);
    SLAM::CFreeCam vehicle;
    CvMat *freeCameraNoise = vehicle.getProcessNoiseCov();
    for (int i=0; i<3; ++i) {
        if (cvmGet(freeCameraNoise,2*i,2*i) > 0.07 ||
            cvmGet(freeCameraNoise,2*i+1,2*i+1) != 0) {
            std::cerr << "Free-camera translation noise exceeds observed frame motion\n";
            return 1;
        }
    }
    for (int i=3; i<6; ++i) {
        if (cvmGet(freeCameraNoise,2*i,2*i) > 0.01 ||
            cvmGet(freeCameraNoise,2*i+1,2*i+1) != 0) {
            std::cerr << "Free-camera rotation noise exceeds the configured bound\n";
            return 1;
        }
    }
    kalman.setModelCam(&model);
    kalman.setMap(&gateMap);
    kalman.setModel(&vehicle);
    kalman.UpdateMatrixSize();
    for (int i=0; i<12; ++i)
        cvmSet(kalman.pKalman->state_post,i,0,0);
    kalman.Predict();
    cvSetZero(kalman.pKalman->error_cov_pre);
    kalman.Test();
    if (gateMap.bbdd.front()->state != SLAM::st_inited ||
        gateMap.bbdd.back()->state != SLAM::st_no_view || gateMap.visible != 1) {
        std::cerr << "Innovation gate did not retain the inlier and reject the outlier\n";
        return 1;
    }
    require_close(gateMap.bbdd.front()->projx, 320, 1e-4);
    require_close(gateMap.bbdd.front()->projy, 240, 1e-4);
    kalman.UpdateMatrixSize();
    cvSetIdentity(kalman.pKalman->error_cov_pre, cvRealScalar(1e-6));
    kalman.Correct();
    cv::Mat posterior = cv::cvarrToMat(kalman.pKalman->error_cov_post);
    if (!cv::checkRange(posterior) ||
        cv::norm(posterior-posterior.t(),cv::NORM_INF) > 1e-6) {
        std::cerr << "Corrected covariance must remain finite and symmetric\n";
        return 1;
    }
    cv::Mat posteriorEigenvalues;
    if (!cv::eigen(posterior,posteriorEigenvalues) ||
        posteriorEigenvalues.at<float>(posteriorEigenvalues.rows-1) < -1e-7) {
        std::cerr << "Corrected covariance must remain positive semidefinite\n";
        return 1;
    }
    gateMap.bbdd.front()->pto.x += 200;
    kalman.UpdateMatrixSize();
    cvSetIdentity(kalman.pKalman->error_cov_pre, cvRealScalar(100000000));
    kalman.Test();
    if (gateMap.visible != 0) {
        std::cerr << "Extreme pixel residual survived the innovation gate\n";
        return 1;
    }
    kalman.UpdateMatrixSize();
    double predicted = cvmGet(kalman.pKalman->state_pre,0,0);
    kalman.Correct();
    require_close(cvmGet(kalman.pKalman->state_post,0,0), predicted, 0);

    SLAM::CMap boundaryMap;
    for (int i=0; i<3; ++i) {
        boundaryMap.add_key(cvPoint(320,240), descriptor, 100);
        SLAM::CElempunto *point = boundaryMap.bbdd.back();
        point->state = SLAM::st_inited;
        point->wx = point->wy = point->wz = point->theta = 0;
        point->rho = 1;
        point->phi = i == 0 ? 3.141592653589793 : (i == 1 ? std::atan(0.7) : 0);
    }
    model.setMap(&boundaryMap);
    kalman.setMap(&boundaryMap);
    kalman.UpdateMatrixSize();
    for (int i=0; i<12; ++i)
        cvmSet(kalman.pKalman->state_post,i,0,0);
    kalman.Predict();
    kalman.Test();
    if (boundaryMap.bbdd.front()->projectionValid || !boundaryMap.bbdd.back()->projectionValid) {
        std::cerr << "Landmarks behind the camera must not be projected as visible\n";
        return 1;
    }
    if (boundaryMap.visible != 1 || boundaryMap.bbdd.front()->state != SLAM::st_no_view ||
        boundaryMap.bbdd.back()->state != SLAM::st_inited) {
        std::cerr << "Only the in-frame landmark should remain visible\n";
        return 1;
    }
    kalman.UpdateMatrixSize();
    cvmSet(kalman.pKalman->state_pre,0,0,0.1);
    kalman.Test();
    require_close(cvmGet(camera.translation,0,0), 0.1, 1e-6);
    if (!boundaryMap.bbdd.back()->projectionValid ||
        boundaryMap.bbdd.back()->projx >= 320) {
        std::cerr << "Projection did not use the predicted camera position\n";
        return 1;
    }

    char covarianceDirectory[] = "/tmp/slam-covariance-XXXXXX";
    if (!mkdtemp(covarianceDirectory)) {
        std::cerr << "Cannot create covariance output test directory\n";
        return 1;
    }
    const std::string covariancePath = std::string(covarianceDirectory) + "/results";
    SLAM::CMap samplingMap;
    samplingMap.add_key(cvPoint(320,240), descriptor, 100);
    SLAM::CElempunto *samplePoint = samplingMap.bbdd.back();
    samplePoint->state = SLAM::st_inited;
    samplePoint->wx = 1.2;
    samplePoint->wy = -0.4;
    samplePoint->wz = 0.7;
    samplePoint->theta = 0.4;
    samplePoint->phi = 0.7;
    samplePoint->rho = 1.5;
    model.setMap(&samplingMap);
    camera.SetRotation(&rotation_mat);
    cvSetZero(camera.translation);
    kalman.SetKalman(18, 0, 0);
    cvSetZero(kalman.pKalman->error_cov_post);
    cvmSet(kalman.pKalman->error_cov_post,12,12,0.01);
    cvmSet(kalman.pKalman->error_cov_post,13,13,0.04);
    cvmSet(kalman.pKalman->error_cov_post,14,14,0.09);

    const unsigned long long savedRandomState = cv::theRNG().state;
    cv::theRNG().state = 0x5eed;
    {
        SLAM::CDataOut output;
        output.InitOutput(covariancePath);
        output.setMap(&samplingMap);
        output.setDataCam(&camera);
        output.setModelCam(&model);
        output.setKalman(&kalman);
        output.Disp_out();
    }
    cv::theRNG().state = savedRandomState;

    std::ifstream samples(covariancePath + "/disp0.txt");
    std::vector<cv::Vec3d> sampledPoints;
    double x, y, z;
    int pointIndex;
    while (samples >> x >> y >> z >> pointIndex) {
        if (pointIndex != 0) {
            std::cerr << "Sample output used the wrong landmark index\n";
            return 1;
        }
        sampledPoints.push_back(cv::Vec3d(x,y,z));
    }
    samples.close();
    if (sampledPoints.size() != 40) {
        std::cerr << "Expected 40 samples from the landmark covariance\n";
        return 1;
    }
    const double expectedCenter[] = {
        samplePoint->wx + std::cos(samplePoint->theta)*std::sin(samplePoint->phi)/samplePoint->rho,
        samplePoint->wy - std::sin(samplePoint->theta)/samplePoint->rho,
        samplePoint->wz + std::cos(samplePoint->theta)*std::cos(samplePoint->phi)/samplePoint->rho
    };
    const double expectedVariance[] = {0.01,0.04,0.09};
    for (int axis=0; axis<3; ++axis) {
        double mean = 0;
        for (const cv::Vec3d &sample : sampledPoints)
            mean += sample[axis];
        mean /= sampledPoints.size();
        double variance = 0;
        for (const cv::Vec3d &sample : sampledPoints)
            variance += (sample[axis]-mean)*(sample[axis]-mean);
        variance /= sampledPoints.size()-1;
        if (std::abs(mean-expectedCenter[axis]) > 5*std::sqrt(expectedVariance[axis]/40) ||
            variance < expectedVariance[axis]*0.2 ||
            variance > expectedVariance[axis]*2.5) {
            std::cerr << "Displayed landmark samples do not reflect their covariance\n";
            return 1;
        }
    }

    SLAM::CMap indexedMap;
    indexedMap.add_key(cvPoint(1,1), descriptor, 100);
    indexedMap.add_key(cvPoint(320,240), descriptor, 100);
    SLAM::CElempunto *indexedPoint = indexedMap.bbdd.back();
    indexedPoint->state = SLAM::st_inited;
    indexedPoint->wx = samplePoint->wx;
    indexedPoint->wy = samplePoint->wy;
    indexedPoint->wz = samplePoint->wz;
    indexedPoint->theta = samplePoint->theta;
    indexedPoint->phi = samplePoint->phi;
    indexedPoint->rho = samplePoint->rho;
    model.setMap(&indexedMap);
    kalman.SetKalman(18, 0, 0);
    cvSetZero(kalman.pKalman->error_cov_post);
    cvmSet(kalman.pKalman->error_cov_post,12,12,0.01);
    cvmSet(kalman.pKalman->error_cov_post,13,13,0.04);
    cvmSet(kalman.pKalman->error_cov_post,14,14,0.09);
    {
        SLAM::CDataOut output;
        output.InitOutput(covariancePath);
        output.setMap(&indexedMap);
        output.setDataCam(&camera);
        output.setModelCam(&model);
        output.setKalman(&kalman);
        output.Disp_out();
        output.R_Out();
    }
    std::ifstream indexedSamples(covariancePath + "/disp0.txt");
    int indexedSampleCount = 0;
    while (indexedSamples >> x >> y >> z >> pointIndex) {
        if (pointIndex != 1) {
            std::cerr << "Empty map entries shifted the covariance sample index\n";
            return 1;
        }
        ++indexedSampleCount;
    }
    indexedSamples.close();
    if (indexedSampleCount != 40) {
        std::cerr << "Covariance block was not found after an empty map entry\n";
        return 1;
    }
    std::ifstream projectedCovariance(covariancePath + "/plot.r");
    std::string line;
    bool foundProjectedEllipse = false;
    bool foundProjectedCenter = false;
    while (std::getline(projectedCovariance,line)) {
        if (line.find("plot3d( ellipse3d(p1,centre=") != std::string::npos)
            foundProjectedEllipse = true;
        const std::string prefix = "pos <- c(";
        if (!foundProjectedCenter && line.find(prefix) == 0) {
            std::istringstream values(line.substr(prefix.size()));
            double centerX, centerY, centerZ;
            char separator;
            if (values >> centerX >> separator >> centerY >> separator >> centerZ &&
                std::abs(centerX-expectedCenter[0]) < 1e-5 &&
                std::abs(centerY-expectedCenter[1]) < 1e-5 &&
                std::abs(centerZ-expectedCenter[2]) < 1e-5)
                foundProjectedCenter = true;
        }
    }
    if (!foundProjectedEllipse || !foundProjectedCenter) {
        std::cerr << "Projected covariance must use the active block and matching world center\n";
        return 1;
    }
    projectedCovariance.close();

    SLAM::CMap unsynchronizedMap;
    for (int i=0; i<2; ++i) {
        unsynchronizedMap.add_key(cvPoint(320+i*20,240+i*10), descriptor, 100);
        SLAM::CElempunto *point = unsynchronizedMap.bbdd.back();
        point->state = SLAM::st_inited;
        point->wx = point->wy = point->wz = 0;
        point->theta = point->phi = 0;
        point->rho = i == 0 ? 1.5 : 5;
    }
    model.setMap(&unsynchronizedMap);
    kalman.setMap(&unsynchronizedMap);
    kalman.SetKalman(18, 0, 0);
    cvSetIdentity(kalman.pKalman->error_cov_post, cvRealScalar(0.01));

    bool rejectedUnsynchronizedMap = false;
    {
        SLAM::CDataOut output;
        output.InitOutput(covariancePath);
        output.setMap(&unsynchronizedMap);
        output.setDataCam(&camera);
        output.setModelCam(&model);
        output.setKalman(&kalman);
        try {
            output.Disp_out();
        } catch (const cv::Exception &) {
            rejectedUnsynchronizedMap = true;
        }
    }
    if (!rejectedUnsynchronizedMap) {
        std::cerr << "Covariance output must reject an unsynchronized landmark map\n";
        return 1;
    }

    kalman.UpdateMatrixSize();
    for (int i=18; i<24; ++i)
        require_close(cvmGet(kalman.pKalman->process_noise_cov,i,i), 0, 0);
    {
        SLAM::CDataOut output;
        output.InitOutput(covariancePath);
        output.setMap(&unsynchronizedMap);
        output.setDataCam(&camera);
        output.setModelCam(&model);
        output.setKalman(&kalman);
        output.Disp_out();
    }
    std::ifstream synchronizedSamples(covariancePath + "/disp0.txt");
    int synchronizedCount = 0;
    while (synchronizedSamples >> x >> y >> z >> pointIndex) ++synchronizedCount;
    if (synchronizedCount != 80) {
        std::cerr << "Synchronized covariance output should sample both landmarks\n";
        return 1;
    }

    const char *covarianceFiles[] = {"feat.txt","plot.r","cam.txt","disp0.txt"};
    for (const char *file : covarianceFiles) {
        if (std::remove((covariancePath + "/" + file).c_str()) != 0) {
            std::cerr << "Cannot remove covariance test output\n";
            return 1;
        }
    }
    if (rmdir(covariancePath.c_str()) != 0 || rmdir(covarianceDirectory) != 0) {
        std::cerr << "Cannot remove covariance test directories\n";
        return 1;
    }

    std::cout << "OpenCV 4 compatibility checks passed\n";
}
