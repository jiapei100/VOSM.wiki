# OpenCV Tutorial on POSIT

[https://github.com/opencv/opencv/wiki/Posit](https://github.com/opencv/opencv/wiki/Posit)

# Current Errors

## File: VO_Algs_Recognition.cpp

## Function CalcAbsoluteOrientations()
```
/**
 * @brief   Calculate object's absolute orientations
 * @param   iShape2D
 * @param   iShape3D
 * @param   oShape2D
 * @return  std::vector<float>
 */
std::vector<float> CRecognitionAlgs::CalcAbsoluteOrientations(  const VO_Shape& iShape2D,
                                                                const VO_Shape& iShape3D,
                                                                VO_Shape& oShape2D)
{
    assert (iShape2D.GetNbOfPoints() == iShape3D.GetNbOfPoints() );
    unsigned int NbOfPoints = iShape3D.GetNbOfPoints();
    cv::Point3f pt3d;
    cv::Point2f pt2d;
    float height1 = iShape2D.GetHeight();
    float height2 = iShape3D.GetHeight();
    VO_Shape tempShape2D = iShape2D;
    tempShape2D.Scale(height2/height1);

    //Create the model points
    std::vector<CvPoint3D32f> modelPoints;
    for(unsigned int i = 0; i < NbOfPoints; ++i)
    {
        pt3d = iShape3D.GetA3DPoint(i);
        modelPoints.push_back(cvPoint3D32f(pt3d.x, pt3d.y, pt3d.z));
    }

    //Create the image points
    std::vector<CvPoint2D32f> srcImagePoints;
    for(unsigned int i = 0; i < NbOfPoints; ++i)
    {
        pt2d = tempShape2D.GetA2DPoint(i);
        srcImagePoints.push_back(cvPoint2D32f(pt2d.x, pt2d.y));
    }

    //Create the POSIT object with the model points
    CvPOSITObject *positObject = cvCreatePOSITObject( &modelPoints[0], NbOfPoints );

    //Estimate the pose
    //CvMatr32f rotation_matrix = new float[9];
    float* rotation_matrix = new float[9];
    //CvVect32f translation_vector = new float[3];
    float* translation_vector = new float[3];
    CvTermCriteria criteria = cvTermCriteria(CV_TERMCRIT_EPS | CV_TERMCRIT_ITER, 100, 1.0e-4f);
    cvPOSIT( positObject, &srcImagePoints[0], FOCAL_LENGTH, criteria, rotation_matrix, translation_vector );

    //rotation_matrix to Euler angles, refer to VO_Shape::GetRotation
    float sin_beta  = -rotation_matrix[0 * 3 + 2];
    float tan_alpha = rotation_matrix[1 * 3 + 2] / rotation_matrix[2 * 3 + 2];
    float tan_gamma = rotation_matrix[0 * 3 + 1] / rotation_matrix[0 * 3 + 0];

    //Project the model points with the estimated pose
    oShape2D = tempShape2D;
    for ( unsigned int i=0; i < NbOfPoints; ++i )
    {
        pt3d.x = rotation_matrix[0] * modelPoints[i].x +
            rotation_matrix[1] * modelPoints[i].y +
            rotation_matrix[2] * modelPoints[i].z +
            translation_vector[0];
        pt3d.y = rotation_matrix[3] * modelPoints[i].x +
            rotation_matrix[4] * modelPoints[i].y +
            rotation_matrix[5] * modelPoints[i].z +
            translation_vector[1];
        pt3d.z = rotation_matrix[6] * modelPoints[i].x +
            rotation_matrix[7] * modelPoints[i].y +
            rotation_matrix[8] * modelPoints[i].z +
            translation_vector[2];
        if ( pt3d.z != 0 )
        {
            pt2d.x = FOCAL_LENGTH * pt3d.x / pt3d.z;
            pt2d.y = FOCAL_LENGTH * pt3d.y / pt3d.z;
        }
        oShape2D.SetA2DPoint(pt2d, i);
    }
    delete(rotation_matrix);
    delete(translation_vector);

    //return Euler angles
    std::vector<float> pos(3);
    pos[0] = (float)atan(tan_alpha);    // yaw
    pos[1] = (float)asin(sin_beta);        // pitch
    pos[2] = (float)atan(tan_gamma);    // roll
    return pos;
}
```

## Errors:

> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp: In static member function ‘static std::vector<float> CRecognitionAlgs::CalcAbsoluteOrientations(const VO_Shape&, const VO_Shape&, VO_Shape&)’:
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:451:17: error: ‘CvPoint3D32f’ was not declared in this scope
>      std::vector<CvPoint3D32f> modelPoints;
>                  ^~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:451:29: error: template argument 1 is invalid
>      std::vector<CvPoint3D32f> modelPoints;
>                              ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:451:29: error: template argument 2 is invalid
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:455:21: error: request for member ‘push_back’ in ‘modelPoints’, which is of non-class type ‘int’
>          modelPoints.push_back(cvPoint3D32f(pt3d.x, pt3d.y, pt3d.z));
>                      ^~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:455:31: error: ‘cvPoint3D32f’ was not declared in this scope
>          modelPoints.push_back(cvPoint3D32f(pt3d.x, pt3d.y, pt3d.z));
>                                ^~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:459:17: error: ‘CvPoint2D32f’ was not declared in this scope
>      std::vector<CvPoint2D32f> srcImagePoints;
>                  ^~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:459:29: error: template argument 1 is invalid
>      std::vector<CvPoint2D32f> srcImagePoints;
>                              ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:459:29: error: template argument 2 is invalid
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:463:24: error: request for member ‘push_back’ in ‘srcImagePoints’, which is of non-class type ‘int’
>          srcImagePoints.push_back(cvPoint2D32f(pt2d.x, pt2d.y));
>                         ^~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:463:34: error: ‘cvPoint2D32f’ was not declared in this scope
>          srcImagePoints.push_back(cvPoint2D32f(pt2d.x, pt2d.y));
>                                   ^~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:467:5: error: ‘CvPOSITObject’ was not declared in this scope
>      CvPOSITObject *positObject = cvCreatePOSITObject( &modelPoints[0], NbOfPoints );
>      ^~~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:467:20: error: ‘positObject’ was not declared in this scope
>      CvPOSITObject *positObject = cvCreatePOSITObject( &modelPoints[0], NbOfPoints );
>                     ^~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:467:20: note: suggested alternative: ‘posix_openpt’
>      CvPOSITObject *positObject = cvCreatePOSITObject( &modelPoints[0], NbOfPoints );
>                     ^~~~~~~~~~~
>                     posix_openpt
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:467:69: error: invalid types ‘int[int]’ for array subscript
>      CvPOSITObject *positObject = cvCreatePOSITObject( &modelPoints[0], NbOfPoints );
>                                                                      ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:467:34: error: ‘cvCreatePOSITObject’ was not declared in this scope
>      CvPOSITObject *positObject = cvCreatePOSITObject( &modelPoints[0], NbOfPoints );
>                                   ^~~~~~~~~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:474:5: error: ‘CvTermCriteria’ was not declared in this scope
>      CvTermCriteria criteria = cvTermCriteria(CV_TERMCRIT_EPS | CV_TERMCRIT_ITER, 100, 1.0e-4f);
>      ^~~~~~~~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:475:44: error: invalid types ‘int[int]’ for array subscript
>      cvPOSIT( positObject, &srcImagePoints[0], FOCAL_LENGTH, criteria, rotation_matrix, translation_vector );
>                                             ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:475:61: error: ‘criteria’ was not declared in this scope
>      cvPOSIT( positObject, &srcImagePoints[0], FOCAL_LENGTH, criteria, rotation_matrix, translation_vector );
>                                                              ^~~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:475:61: note: suggested alternative: ‘write’
>      cvPOSIT( positObject, &srcImagePoints[0], FOCAL_LENGTH, criteria, rotation_matrix, translation_vector );
>                                                              ^~~~~~~~
>                                                              write
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:475:5: error: ‘cvPOSIT’ was not declared in this scope
>      cvPOSIT( positObject, &srcImagePoints[0], FOCAL_LENGTH, criteria, rotation_matrix, translation_vector );
>      ^~~~~~~
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:486:52: error: invalid types ‘int[unsigned int]’ for array subscript
>          pt3d.x = rotation_matrix[0] * modelPoints[i].x +
>                                                     ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:487:47: error: invalid types ‘int[unsigned int]’ for array subscript
>              rotation_matrix[1] * modelPoints[i].y +
>                                                ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:488:47: error: invalid types ‘int[unsigned int]’ for array subscript
>              rotation_matrix[2] * modelPoints[i].z +
>                                                ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:490:52: error: invalid types ‘int[unsigned int]’ for array subscript
>          pt3d.y = rotation_matrix[3] * modelPoints[i].x +
>                                                     ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:491:47: error: invalid types ‘int[unsigned int]’ for array subscript
>              rotation_matrix[4] * modelPoints[i].y +
>                                                ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:492:47: error: invalid types ‘int[unsigned int]’ for array subscript
>              rotation_matrix[5] * modelPoints[i].z +
>                                                ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:494:52: error: invalid types ‘int[unsigned int]’ for array subscript
>          pt3d.z = rotation_matrix[6] * modelPoints[i].x +
>                                                     ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:495:47: error: invalid types ‘int[unsigned int]’ for array subscript
>              rotation_matrix[7] * modelPoints[i].y +
>                                                ^
> .../VOSM/modules/comalgs/src/VO_Algs_Recognition.cpp:496:47: error: invalid types ‘int[unsigned int]’ for array subscript
>              rotation_matrix[8] * modelPoints[i].z +
>                                                ^
> modules/comalgs/CMakeFiles/comalgs_shared.dir/build.make:209: recipe for target 'modules/comalgs/CMakeFiles/comalgs_shared.dir/src/VO_Algs_Recognition.cpp.o' failed


... To be debugged.

